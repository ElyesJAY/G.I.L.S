#include <Arduino.h>
#ifdef ARDUINO_ARCH_ESP32
#include <esp_random.h>
#endif

#include "differential.h"
#include "tracking.h"

namespace {

constexpr uint8_t KEY_UP_BIT = 1 << 0;
constexpr uint8_t KEY_DOWN_BIT = 1 << 1;
constexpr uint8_t KEY_RIGHT_BIT = 1 << 2;
constexpr uint8_t KEY_LEFT_BIT = 1 << 3;
constexpr uint8_t KEY_MASK = KEY_UP_BIT | KEY_DOWN_BIT | KEY_RIGHT_BIT | KEY_LEFT_BIT;
constexpr uint8_t CONTROL_FRAME_START = 0xFF;
constexpr uint8_t CONTROL_STATE_PREFIX = 0xA0;
constexpr uint8_t CONTROL_TIMING_PREFIX = 0xB0;
constexpr uint8_t CONTROL_ZERO = 0xC0; // "zero here" (G.I.L.S): the current position becomes 0 / 0
constexpr uint8_t CONTROL_GOTO = 0xD0;
constexpr uint8_t CONTROL_AUTO_OFF = 0xE0;
constexpr uint8_t CONTROL_AUTO_ON = 0xE1;
// Target detected by the Jetson (G.I.L.S, sent over USB), handled like a Jetson line on
// Serial2: F0 + x, y (14 bits each, 0..VISION_SCALE from the top-left corner), or F1 for no target.
constexpr uint8_t CONTROL_VISION_TARGET = 0xF0;
constexpr uint8_t CONTROL_VISION_NONE = 0xF1;
constexpr float VISION_SCALE = 16383.0f;
// While targets arrive over USB, the lines on Serial2 are ignored for this long.
constexpr uint32_t VIRTUAL_TARGET_PRIORITY_MS = 1000;
constexpr uint8_t MAX_PAYLOAD_BYTES = 8;
constexpr uint32_t CONTROL_TIMEOUT_MS = 250;
constexpr uint32_t POSITION_REPORT_MS = 100;
constexpr unsigned long SERIAL_BAUD = 115200;

// Jetson running YOLOv11, on Serial2. One text line per frame, about 10 per second:
//   "T <x> <y>"  target centre, YOLO's xywhn (0..1 from the top-left corner of the image)
//   "N"          no target
constexpr unsigned long JETSON_BAUD = 115200;
constexpr int JETSON_RX_PIN = 16;
constexpr int JETSON_TX_PIN = 17;
// =======================================================================================
//  RÉGLAGES DE LA TOURELLE
//  Tout ce qui dépend de la mécanique ou du banc se règle dans les blocs « À MODIFIER »
//  ci-dessous. Le reste du fichier n'a normalement pas besoin d'être touché.
//    1. RAPPORTS PAS / ANGLES     : pas par tour de pan, pas de l'horizon au zénith
//    2. LIMITES DE DÉPLACEMENT    : où la tourelle a le droit d'aller
//    3. DIFFÉRENTIEL              : quelle combinaison des deux moteurs fait chaque axe
//    4. MOTEURS ET DRIVERS        : broches, sens, maintien du couple, temps des drivers
//    5. VITESSES                  : rampes d'accélération et de freinage
//    6. SUIVI AUTOMATIQUE         : latence caméra, filtre de Kalman, avance
//  Après une modification du bloc 1, reporter les mêmes valeurs dans web_ui/settings.py
//  (PAN_STEPS_PER_TURN, TILT_MAX_STEPS), et la caméra du bloc 6 dans CAMERA_HFOV_DEG.
// =======================================================================================

// ---------------------------------------------------------------------------------------
// 1. À MODIFIER : RAPPORTS PAS / ANGLES
// ---------------------------------------------------------------------------------------
// Nombre de pas d'AXE (pas après le mixage du différentiel, voir bloc 3) pour un angle
// donné. À mesurer sur la tourelle : compter les pas pour un tour complet de pan et pour
// aller de l'horizon au zénith. Avec le MIX par défaut, un pas de pan = un pas du moteur
// de la fourche, un pas de tilt = un pas du moteur du pignon central par rapport à la fourche.
// Si la démultiplication change (poulie, réducteur, micro-pas du driver), ces valeurs
// changent dans la même proportion : passer le driver de 1/8 à 1/16 de pas les double.
// Les deux côtés du pan ont chacun leur valeur, au cas où la mécanique ne serait pas
// symétrique ; en général, ce sont les mêmes au signe près.
// Pan : moteur 200 pas/tour x micro-pas 1/32 x couronne 36 / pignon 18 = 200 x 32 x 2 = 12 800
// (mesuré sur les drivers : 6400 impulsions par tour d'arbre).
constexpr int32_t PAN_TURN_CCW_STEPS = -12800; // pas pour -360° (vers la gauche), négatif (1/16 : -6400)
constexpr int32_t PAN_TURN_CW_STEPS = 12800;   // pas pour +360° (vers la droite), positif (1/16 : 6400)
// Tilt : en 1/4, 400 pas = 90° (vérifié), soit 3200 en 1/32. Valeur prudente en attendant la
// vérification aux flèches : si la caméra n'est qu'à 45° quand la page affiche 90°, mettre 3200.
constexpr int32_t TILT_MAX_STEPS = 1600;       // pas pour 90° (de l'horizon au zénith) (était 800)

// ---------------------------------------------------------------------------------------
// 2. À MODIFIER : LIMITES DE DÉPLACEMENT
// ---------------------------------------------------------------------------------------
// Où la tourelle a le droit d'aller, en degrés. Les flèches, les clics de la page et le
// suivi automatique respectent tous ces limites : un axe freine pour s'arrêter pile dessus,
// une consigne au-delà est ramenée sur la limite la plus proche.
//
// Position de départ : la tourelle est mise à la main sur l'horizon, pan 0, avant la mise
// sous tension. Si cette position est hors des limites (par exemple TILT_LIMIT_MIN_DEG à
// 10°), l'axe peut seulement revenir vers la zone autorisée, et le retour au repos du
// suivi auto s'arrête sur la limite la plus proche de 0.
//
// Pan (horizontal) :
//   PAN_LIMITED = false : rotation sans fin (le compteur revient à 0 après un tour dans
//                         chaque sens). Les deux valeurs en degrés sont alors ignorées.
//   PAN_LIMITED = true  : le pan reste entre PAN_LIMIT_MIN_DEG et PAN_LIMIT_MAX_DEG, par
//                         exemple pour ne pas enrouler un câble ou heurter un obstacle.
//                         Valeurs strictement entre -360° et +360°, MIN < MAX.
constexpr bool PAN_LIMITED = false;
constexpr float PAN_LIMIT_MIN_DEG = -170.0f; // limite gauche (négatif = à gauche du départ)
constexpr float PAN_LIMIT_MAX_DEG = 170.0f;  // limite droite (positif = à droite du départ)
// Tilt (vertical) : 0° = horizon, 90° = zénith. Valeurs entre 0° et 90°, MIN < MAX.
constexpr float TILT_LIMIT_MIN_DEG = 0.0f;   // ne pas descendre sous cet angle
constexpr float TILT_LIMIT_MAX_DEG = 90.0f;  // ne pas monter au-dessus de cet angle

static_assert(PAN_TURN_CCW_STEPS < 0 && PAN_TURN_CW_STEPS > 0 && TILT_MAX_STEPS > 0,
              "Bloc 1 : PAN_TURN_CCW_STEPS doit être négatif, PAN_TURN_CW_STEPS et TILT_MAX_STEPS positifs");
static_assert(!PAN_LIMITED || (PAN_LIMIT_MIN_DEG > -360.0f && PAN_LIMIT_MIN_DEG < PAN_LIMIT_MAX_DEG
                               && PAN_LIMIT_MAX_DEG < 360.0f),
              "Bloc 2 : il faut -360 < PAN_LIMIT_MIN_DEG < PAN_LIMIT_MAX_DEG < 360");
static_assert(TILT_LIMIT_MIN_DEG >= 0.0f && TILT_LIMIT_MIN_DEG < TILT_LIMIT_MAX_DEG && TILT_LIMIT_MAX_DEG <= 90.0f,
              "Bloc 2 : il faut 0 <= TILT_LIMIT_MIN_DEG < TILT_LIMIT_MAX_DEG <= 90");

// Limits converted to axis steps (rounded to the nearest step). Nothing to change here.
constexpr int32_t roundToSteps(float steps) { return static_cast<int32_t>(steps < 0.0f ? steps - 0.5f : steps + 0.5f); }
constexpr int32_t panStepsForDegrees(float degrees)
{
    return roundToSteps(degrees / 360.0f * static_cast<float>(degrees < 0.0f ? -PAN_TURN_CCW_STEPS : PAN_TURN_CW_STEPS));
}
constexpr int32_t TILT_LOW_STEPS = roundToSteps(TILT_LIMIT_MIN_DEG / 90.0f * static_cast<float>(TILT_MAX_STEPS));
constexpr int32_t TILT_HIGH_STEPS = roundToSteps(TILT_LIMIT_MAX_DEG / 90.0f * static_cast<float>(TILT_MAX_STEPS));
// Endless pan: the axis "limits" are the two ends of the turn, where the counter resets.
constexpr int32_t PAN_LOW_STEPS = PAN_LIMITED ? panStepsForDegrees(PAN_LIMIT_MIN_DEG) : PAN_TURN_CCW_STEPS;
constexpr int32_t PAN_HIGH_STEPS = PAN_LIMITED ? panStepsForDegrees(PAN_LIMIT_MAX_DEG) : PAN_TURN_CW_STEPS;

// ---------------------------------------------------------------------------------------
// 3. À MODIFIER SI LA MÉCANIQUE CHANGE : DIFFÉRENTIEL (include/differential.h)
// ---------------------------------------------------------------------------------------
// Les mouvements sont calculés par axe, en pas d'axe, puis convertis en pas moteur :
//   pas moteur A = (MIX[0][0] x pas de tilt + MIX[0][1] x pas de pan) / MIX_DENOMINATOR
//   pas moteur B = (MIX[1][0] x pas de tilt + MIX[1][1] x pas de pan) / MIX_DENOMINATOR
//
// Par défaut : le moteur B fait tourner la fourche, le moteur A le pignon conique central
// (arbre dans la colonne de la fourche) ; le pignon de l'axe de tilt engrène dessus.
//   1 pas de pan  = 1 pas de A + 1 pas de B (les deux ensemble, sinon la caméra bascule)
//   1 pas de tilt = 1 pas de A seul
// Autre montage courant, deux pignons coniques entraînés (haut et bas) :
//   { {1, 1}, {-1, 1} }   (tilt = A et B en sens opposés, pan = A et B ensemble)
// Si un moteur n'a pas la même démultiplication que l'autre, utiliser le dénominateur.
// Exemple : A démultiplié 3:2 par rapport à B -> MIX = { {3, 3}, {0, 2} }, dénominateur 2.
// Vérification aux flèches : horizontal à l'envers, changer le signe de la colonne pan ;
// vertical à l'envers, celui de la colonne tilt.
constexpr int32_t MIX[differential::MOTORS][differential::AXES] = {
    // tilt  pan
    // Colonne pan à -1 (au lieu de +1) : le pan tournait à l'envers sur la tourelle.
    // Inverser le signe de la colonne pan inverse le pan sans toucher au tilt.
    {1, -1}, // moteur A : pignon conique central (arbre intérieur)
    {0, -1}, // moteur B : fourche (colonne extérieure)
};
constexpr int32_t MIX_DENOMINATOR = 1;
static_assert(MIX[0][0] * MIX[1][1] - MIX[0][1] * MIX[1][0] != 0,
              "Bloc 3 : MIX doit être inversible, chaque axe doit être une combinaison différente des deux moteurs");
static_assert(MIX_DENOMINATOR > 0, "Bloc 3 : MIX_DENOMINATOR doit être positif");

// ---------------------------------------------------------------------------------------
// 4. À MODIFIER SELON LES DRIVERS : MOTEURS ET DRIVERS
// ---------------------------------------------------------------------------------------
// Les broches et le sens de chaque moteur sont dans le tableau motors[], plus bas
// (chercher « StepperMotor motors »).
// Signal STEP. Un moteur peut recevoir les pas des deux axes à la fois et tourner plus
// vite qu'un axe : jusqu'à (|coef. tilt| x vitesse tilt + |coef. pan| x vitesse pan) /
// dénominateur. MIN_STEP_PERIOD_US plafonne sa cadence ; au-delà, il prend un peu de
// retard puis le rattrape.
constexpr uint32_t STEP_PULSE_US = 5;        // durée de STEP à l'état haut (A4988 1 µs, DRV8825 2 µs, TB6600 ~3 µs)
constexpr uint32_t STEP_LOW_US = 5;          // durée minimale de STEP à l'état bas
constexpr uint32_t MIN_STEP_PERIOD_US = 50; // 10 000 pas/s au plus par moteur
constexpr uint32_t DIRECTION_SETUP_US = 20;  // attente entre un changement de DIR et le pas suivant
// La plupart des drivers (A4988, DRV8825, TB6600...) sont actifs quand ENABLE est à LOW.
constexpr bool ENABLE_ACTIVE_LOW = true;
constexpr uint32_t ENABLE_SETUP_US = 1000;   // attente après l'activation d'un driver
constexpr uint32_t IDLE_DISABLE_MS = 1000;   // driver sans maintien coupé après ce temps d'arrêt

// ---------------------------------------------------------------------------------------
// 5. À MODIFIER SI UN MOTEUR DÉCROCHE : VITESSES (en pas d'axe)
// ---------------------------------------------------------------------------------------
// Profil à accélération constante, à l'accélération comme au freinage.
constexpr float START_SPEED_STEPS_PER_S = 400.0f;    // vitesse de démarrage et d'arrêt, sans rampe (était 250)
constexpr float ACCELERATION_STEPS_PER_S2 =32000.0f; // à baisser si un moteur décroche
// Freinage au relâchement d'une flèche ou si la liaison coupe : arrêt quasi immédiat.
// Les clics et les limites gardent la rampe ci-dessus pour s'arrêter pile.
constexpr float MANUAL_STOP_DECELERATION_STEPS_PER_S2 = 160000.0f;
// Vitesse de croisière = 500 000 / demi-période. La page envoie la sienne ; celle-ci sert
// au suivi auto (1 000 µs = 500 pas/s). Bornes acceptées pour la demi-période :
constexpr uint32_t DEFAULT_HALF_PERIOD_US = 125;
constexpr uint32_t MIN_HALF_PERIOD_US = 25;
constexpr uint32_t MAX_HALF_PERIOD_US = 10000;
// Vitesse maximale de chaque axe, en pas d'axe par seconde, quoi que demandent la page, un
// clic ou le suivi auto. C'est le garde-fou des premiers essais : avec 200 à 300, tout
// mouvement est lent et une erreur (mauvais sens, mauvais MIX) se voit avant de casser
// quelque chose. 1 000 laisse passer les vitesses normales (500 pas/s par défaut) et coupe
// les demandes très rapides de la page (jusqu'à 5 000 pas/s) ; 5 000 = aucun plafond.
constexpr float AXIS_MAX_SPEED_STEPS_PER_S = 8000.0f;
static_assert(AXIS_MAX_SPEED_STEPS_PER_S > 0.0f, "Bloc 5 : AXIS_MAX_SPEED_STEPS_PER_S doit être positif");

// ---------------------------------------------------------------------------------------
// 6. À RÉGLER SUR LE BANC : SUIVI AUTOMATIQUE
// ---------------------------------------------------------------------------------------
// Le suivi est actif à la mise sous tension ; la page peut le couper, et toute commande
// manuelle (flèche, clic) le coupe.
constexpr uint32_t DETECTION_TIMEOUT_MS = 300; // sans détection pendant ce temps : cible perdue
constexpr uint32_t COAST_MS = 500;             // retour après ce délai depuis la DERNIÈRE détection
constexpr uint32_t AIM_UPDATE_MS = 10;         // recalcul de la visée
// Délai entre la prise de vue et l'arrivée de la ligne « T x y » sur l'ESP32 (exposition,
// USB, YOLO, liaison série). À MESURER : suivi coupé, cible immobile, balayer aux flèches.
// Si le marqueur « détection » de la page bouge dans le sens de la tourelle, augmenter ;
// en sens inverse, diminuer.
constexpr uint32_t CAMERA_LATENCY_MS = 80;
// Même délai pour les cibles que G.I.L.S envoie par USB (trames F0) : caméra, DeepStream,
// serveur web, USB. À MESURER de la même façon. En simulation, le centrage en vitesse
// (bloc 6 ter) reste à moins de 2° d'une cible à 30°/s pour une latence réelle de 30 à 300 ms
// avec 200 ; au-delà de 300 ms réels, il oscille autour de la cible : monter cette valeur.
constexpr uint32_t VIRTUAL_TARGET_LATENCY_MS = 200;
// Avance pour compenser le freinage des moteurs sur la consigne. 20 ms était le meilleur
// réglage en simulation (test/host) ; au-delà de 50 ms, c'est pire.
constexpr float AIM_LEAD_S = 0.02f;
// Logitech C920 en 1920 x 1080, champ diagonal de 78°. À changer avec la caméra.
constexpr float CAMERA_WIDTH = 1920.0f, CAMERA_HEIGHT = 1080.0f, CAMERA_DIAGONAL_FOV = 78.0f;

// ---- 6 ter. MODE DE SUIVI ----
// 1 = CENTRAGE EN VITESSE : chaque axe tourne à la vitesse de la cible (estimée par le filtre
//     de Kalman à partir des dernières détections, CENTER_FEEDFORWARD), plus une correction
//     proportionnelle à l'écart restant (CENTER_GAIN_PER_S). La tourelle accompagne la cible au
//     lieu de la poursuivre avec un retard permanent. Cible quasi immobile (hystérésis entre
//     CENTER_STATIC_DEG_PER_S et CENTER_MOVING_DEG_PER_S) : centrage simple sur la dernière
//     détection, avec la zone morte à hystérésis, sans anticipation (pas de tremblement).
//     Pas de retour au repos : cible perdue, la tourelle suit encore la prédiction pendant
//     COAST_MS, finit son mouvement vers le dernier point estimé puis s'arrête sur place.
//     La détection est replacée avec la position de la tourelle au moment de la prise de vue
//     (CAMERA_LATENCY_MS / VIRTUAL_TARGET_LATENCY_MS).
//     CENTER_FEEDFORWARD = 0 redonne le centrage proportionnel simple.
// 0 = suivi avec filtre de Kalman, anticipation et retour au repos (réglages 6 et 6 bis).
#ifndef GILS_SIMPLE_CENTERING
#define GILS_SIMPLE_CENTERING 1
#endif
constexpr bool SIMPLE_CENTERING = GILS_SIMPLE_CENTERING != 0;
constexpr float CENTER_GAIN_PER_S = 3.0f;        // vitesse (°/s) par degré d'écart. Oscille : baisser ; traîne : monter
constexpr float CENTER_DEADBAND_DEG = 0.5f;      // l'axe s'arrête quand l'écart passe sous cette valeur...
constexpr float CENTER_RESTART_DEG = 1.5f;       // ...et ne repart que s'il dépasse celle-ci (pas de tremblement)
constexpr float CENTER_MAX_DEG_PER_S = 150.0f;   // vitesse maximale de chaque axe en suivi
constexpr float CENTER_START_DEG_PER_S = 3.0f;   // vitesse de démarrage, sans rampe (petite = départ doux)
// Rampes d'accélération et de freinage du suivi. Pas plus de 200 : une erreur de latence fait
// passer l'accélération de la tourelle pour un mouvement de la cible (erreur × accélération),
// que l'anticipation amplifierait ; à 400, le suivi oscille dès 100 ms d'erreur.
constexpr float CENTER_ACCELERATION_DEG_PER_S2 = 200.0f;
constexpr uint32_t CENTER_HOLD_MS = 1000;        // sans détection depuis ce temps : arrêt sur place
constexpr float CENTER_FEEDFORWARD = 1.0f;       // part de la vitesse de la cible reprise (1 = toute ; 0 = aucune)
constexpr float CENTER_MOVING_DEG_PER_S = 4.0f;  // cible plus rapide que ça : suivie en vitesse, avec anticipation...
constexpr float CENTER_STATIC_DEG_PER_S = 2.0f;  // ...jusqu'à redescendre sous celle-ci : centrage simple, zone morte
// Nervosité de la cible pour le filtre en centrage (manœuvre, °/s²) : plus calme que le mode
// Kalman (30), pour que la vitesse estimée ne suive pas le propre mouvement de la tourelle
// quand la latence est mal réglée. À monter si la tourelle traîne dans les virages de la cible.
constexpr float CENTER_MANEUVER_DEG_PER_S2 = 10.0f;
static_assert(CENTER_MOVING_DEG_PER_S >= CENTER_STATIC_DEG_PER_S, "Bloc 6 ter : il faut CENTER_STATIC <= CENTER_MOVING");
static_assert(CENTER_DEADBAND_DEG > 0.0f && CENTER_RESTART_DEG >= CENTER_DEADBAND_DEG,
              "Bloc 6 ter : il faut 0 < CENTER_DEADBAND_DEG <= CENTER_RESTART_DEG");
// Les réglages du filtre de Kalman sont dans la structure AutoTracking, plus bas
// (chercher « KalmanPredictor predictor »).

struct ControlState {
    uint8_t heldKeys = 0;
    uint32_t halfPeriodUs = DEFAULT_HALF_PERIOD_US;
    // When set, motors drive to targets[] instead of following the keys.
    bool gotoActive = false;
    int32_t targets[2] = {0, 0};
};

enum class Direction : uint8_t {
    Stopped,
    Clockwise,
    Counterclockwise,
};

// One axis of the turret (pitch or yaw). Plans its own speed profile and counts its
// position in axis steps; the motors follow through the differential mix.
struct Axis {
    uint8_t clockwiseKey;
    uint8_t counterclockwiseKey;
    // false: limited axis that stays within [minPosition, maxPosition].
    // true: endless axis whose counter resets to 0 on reaching minPosition or maxPosition.
    bool wraps;
    int32_t minPosition;
    int32_t maxPosition;

    Direction direction = Direction::Stopped;
    uint32_t lastStepUs = 0;
    uint32_t periodUs = 0;
    float speedStepsPerS = 0.0f;
    int32_t position = 0;
};

// One stepper motor and its driver. Steps towards the position the mix asks of it.
struct StepperMotor {
    uint8_t stepPin;
    uint8_t directionPin;
    uint8_t enablePin;
    bool forwardHigh; // DIR level for positive steps; flip it to reverse the motor
    // Keep the driver enabled when idle. In a differential, both motors hold the tilt
    // against gravity: releasing either one lets the plate drop.
    bool holdTorque;

    bool enabled = false;
    int8_t direction = 0; // +1, -1, or 0 before the first step
    bool stepHigh = false;
    bool idle = true;
    uint32_t idleSinceMs = 0;
    uint32_t lastEdgeUs = 0;
    uint32_t holdOffUs = 0; // wait after lastEdgeUs before the next step
    uint32_t lastRiseUs = 0;
    int32_t position = 0;
};

// Automatic tracking state, reported to the page as a letter.
enum class AutoState : char {
    Disabled = 'D',  // switched off: the page drives the turret
    Idle = 'I',      // waiting for a target, at rest
    Tracking = 'T',  // following the predicted target
    Coasting = 'C',  // target lost: still following the prediction for COAST_MS
    Returning = 'R', // back to the horizon, yaw 0
};

struct AutoTracking {
    bool enabled = true;
    AutoState state = AutoState::Idle;
    // ---- 6 bis. À RÉGLER SUR LE BANC : FILTRE DE KALMAN (include/tracking.h) ----
    // Dans l'ordre : {bruit de mesure (°), manœuvre (°/s²), vitesse max (°/s),
    //                 trou avant nouvelle piste (ms), portillon (sigmas), écart min (°),
    //                 rejets d'affilée avant redémarrage}
    //  - bruit de mesure : écart-type des détections d'une cible immobile. 0,3° ~ 7 px avec
    //    la C920 ; à augmenter si la visée tremble sur une cible immobile.
    //  - manœuvre : nervosité de la cible. À augmenter (50-80) si la visée traîne dans les
    //    virages, à baisser (15-20) si elle oscille sur une trajectoire régulière.
    //  - en centrage (mode 1, bloc 6 ter), la manœuvre vaut CENTER_MANEUVER_DEG_PER_S2.
    tracking::KalmanPredictor predictor{{0.3f, SIMPLE_CENTERING ? CENTER_MANEUVER_DEG_PER_S2 : 30.0f, 180.0f, 600, 5.0f, 4.0f, 3}};
    tracking::PoseHistory poses;
    uint32_t lastDetectionMs = 0;
    bool hasDetection = false;
    tracking::Direction detection{0.0f, 0.0f}; // last detection, in world angles
    bool hasAim = false;
    tracking::Direction aim{0.0f, 0.0f};       // where the turret is heading
    int32_t targets[2] = {0, 0};               // aim in steps: pitch, yaw
    uint32_t lastAimUpdateMs = 0;
    // Simple centering (SIMPLE_CENTERING): last detection, in world angles, and per axis
    // (pitch, yaw) whether the axis is moving towards it (dead-band hysteresis).
    bool hasCenterTarget = false;
    tracking::Direction centerTarget{0.0f, 0.0f};
    bool centering[2] = {false, false};
    bool targetMoving[2] = {false, false}; // per axis: followed in speed, with anticipation
};

AutoTracking autoTracking;

// Axis travel comes from blocks 1 and 2 above: nothing to change here.
Axis axes[differential::AXES] = {
    // Vertical (pitch): always limited.
    {KEY_UP_BIT, KEY_DOWN_BIT, false, TILT_LOW_STEPS, TILT_HIGH_STEPS},
    // Horizontal (yaw): endless (counter reset at each end of a turn) unless PAN_LIMITED.
    {KEY_RIGHT_BIT, KEY_LEFT_BIT, !PAN_LIMITED, PAN_LOW_STEPS, PAN_HIGH_STEPS},
};

// ---- 4 bis. À MODIFIER SELON LE CÂBLAGE : BROCHES ET SENS DES MOTEURS ----
// {STEP, DIR, ENABLE, forwardHigh, holdTorque}
//  - forwardHigh : niveau de DIR pour un pas positif. Inverser (true <-> false) si le
//    moteur tourne à l'envers (caméra qui bascule pendant un mouvement horizontal : moteur A).
//  - holdTorque : driver alimenté à l'arrêt. Laisser true pour les deux : dans le
//    différentiel, chaque moteur retient le tilt contre la gravité.
StepperMotor motors[differential::MOTORS] = {
    {25, 26, 23, true, true}, // moteur A : pignon central
    {27, 14, 22, true, true}, // moteur B : fourche
};

differential::Mixer mixer(MIX, MIX_DENOMINATOR);

// ---- Deux cœurs : les pas d'un côté, tout le reste de l'autre ----
// Sur l'ESP32, move() tourne seul sur le cœur 1 : rampes des axes, mixage et impulsions STEP,
// sans être retardé par l'USB, la Jetson, les calculs du suivi ni l'envoi des positions, qui
// tournent sur le cœur 0 (communicate()). Les impulsions restent ainsi régulières à haute vitesse.
// communicate() publie ce que move() doit faire (MotionRequest), move() le recopie : une copie
// sous un verrou très court, dans un sens. Les compteurs des axes, écrits par move() seul, sont
// lus tels quels par communicate() (entiers 32 bits : lecture atomique).
// Sur PC (tests, simulateur), loop() appelle les deux à la suite, avec le même code.

// What one axis must do in simple centering: computed by communicate(), applied by move().
struct AxisVelocity {
    Direction direction = Direction::Stopped;
    float cruise = 0.0f;       // steps/s
    float acceleration = 0.0f; // steps/s²
    float startSpeed = 0.0f;   // steps/s
};

// Everything move() needs, published by communicate().
struct MotionRequest {
    ControlState control;          // keys or click move from the page
    bool autoEnabled = true;       // auto tracking on (as at power-up)
    bool autoDrives = false;       // Kalman mode: auto tracking drives towards autoTargets
    int32_t autoTargets[2] = {0, 0};
    AxisVelocity centering[2];     // simple centering: per axis (pitch, yaw)
    uint32_t zeroRequests = 0;     // "zero here" frames received so far
};

MotionRequest publishedRequest;     // written by communicate(), read by move(), under the lock
uint32_t zeroRequests = 0;          // "zero here" frames received (communicate() side)
volatile uint32_t zeroApplied = 0;  // of which move() has applied

#ifdef ARDUINO_ARCH_ESP32
portMUX_TYPE motionLock = portMUX_INITIALIZER_UNLOCKED;
struct MotionLockGuard {
    MotionLockGuard() { portENTER_CRITICAL(&motionLock); }
    ~MotionLockGuard() { portEXIT_CRITICAL(&motionLock); }
};
#else
struct MotionLockGuard {}; // one thread on the PC: nothing to lock
#endif

void setEnabled(StepperMotor& motor, bool enabled)
{
    digitalWrite(motor.enablePin, enabled != ENABLE_ACTIVE_LOW ? HIGH : LOW);
    motor.enabled = enabled;
}

// Number of seven-bit payload bytes following a header byte, or -1 if unknown.
int payloadLength(uint8_t header)
{
    if ((header & 0xF0) == CONTROL_STATE_PREFIX || header == CONTROL_ZERO
        || header == CONTROL_AUTO_OFF || header == CONTROL_AUTO_ON || header == CONTROL_VISION_NONE) {
        return 0;
    }
    if (header == CONTROL_VISION_TARGET) {
        return 4;
    }
    if ((header & 0xF0) == CONTROL_TIMING_PREFIX) {
        return 2;
    }
    if (header == CONTROL_GOTO) {
        return 8;
    }
    return -1;
}

uint32_t decodeHalfPeriod(const uint8_t* bytes)
{
    return (static_cast<uint32_t>(bytes[0]) << 7) | bytes[1];
}

bool validHalfPeriod(uint32_t halfPeriodUs)
{
    return halfPeriodUs >= MIN_HALF_PERIOD_US && halfPeriodUs <= MAX_HALF_PERIOD_US;
}

// Three seven-bit bytes holding a 21-bit two's complement value.
int32_t decodePosition(const uint8_t* bytes)
{
    int32_t value = (static_cast<int32_t>(bytes[0]) << 14) | (bytes[1] << 7) | bytes[2];
    if (value & (1 << 20)) {
        value -= 1 << 21;
    }
    return value;
}

void onDetection(float x, float y, uint32_t nowMs, uint32_t latencyMs);
void onNoTarget();
uint32_t lastVirtualTargetMs = 0;
bool virtualTargetSeen = false;
uint32_t lastUsbHeartbeatMs = 0; // dernière commande valide, hors mesures F0/F1
bool usbTargetSource = false;   // les cibles viennent de l'USB, pas de Serial2
bool usbStopLatched = true;     // au démarrage ou après coupure, exiger E0 avant de piloter par USB
uint32_t bootId = 0;            // identifie ce démarrage dans chaque ligne P

void setAutoTracking(bool enabled)
{
    autoTracking.enabled = enabled;
    autoTracking.state = enabled ? AutoState::Idle : AutoState::Disabled;
    autoTracking.predictor.reset();
    autoTracking.hasAim = false;
    autoTracking.hasCenterTarget = false;
    autoTracking.centering[0] = autoTracking.centering[1] = false;
    autoTracking.targetMoving[0] = autoTracking.targetMoving[1] = false;
}

// Returns true when the frame refreshes the control timeout.
bool applyFrame(ControlState& state, uint8_t header, const uint8_t* payload)
{
    // A held arrow key or a click move from the page takes over from auto tracking.
    const bool manual = (((header & 0xF0) == CONTROL_STATE_PREFIX || (header & 0xF0) == CONTROL_TIMING_PREFIX)
                         && (header & KEY_MASK) != 0)
                        || header == CONTROL_GOTO;
    if (manual && usbStopLatched) {
        return false;
    }
    if (manual && autoTracking.enabled) {
        setAutoTracking(false);
    }
    if (header == CONTROL_AUTO_OFF || header == CONTROL_AUTO_ON) {
        lastUsbHeartbeatMs = millis();
        if (header == CONTROL_AUTO_OFF) {
            usbStopLatched = false;
        } else if (usbStopLatched) {
            return false;
        }
        // Sent again with every command by G.I.L.S: only a change resets the tracking.
        if ((header == CONTROL_AUTO_ON) != autoTracking.enabled) {
            setAutoTracking(header == CONTROL_AUTO_ON);
        }
        return false;
    }
    if (header == CONTROL_ZERO) {
        // Where the turret points becomes the horizon and pan 0, without moving: move() stops
        // the axes and restarts their counters from 0 (zeroAxes()); the tracking forgets poses
        // taken in the old frame, and records none until move() has applied the zero.
        ++zeroRequests;
        state.heldKeys = 0;
        state.gotoActive = false;
        autoTracking.poses.clear();
        setAutoTracking(autoTracking.enabled);
        return false;
    }
    if (header == CONTROL_VISION_TARGET || header == CONTROL_VISION_NONE) {
        if (usbStopLatched) {
            setAutoTracking(false); // pas de reprise USB avant l'arrêt confirmé par le serveur
        }
        lastVirtualTargetMs = millis();
        virtualTargetSeen = true;
        usbTargetSource = true;
        if (header == CONTROL_VISION_NONE) {
            onNoTarget();
        } else {
            const float x = static_cast<float>((payload[0] << 7) | payload[1]) / VISION_SCALE;
            const float y = static_cast<float>((payload[2] << 7) | payload[3]) / VISION_SCALE;
            onDetection(min(x, 1.0f), min(y, 1.0f), lastVirtualTargetMs, VIRTUAL_TARGET_LATENCY_MS);
        }
        return false;
    }
    if ((header & 0xF0) == CONTROL_STATE_PREFIX) {
        state.heldKeys = header & KEY_MASK;
        state.gotoActive = false;
        return true;
    }
    if ((header & 0xF0) == CONTROL_TIMING_PREFIX) {
        const uint32_t halfPeriodUs = decodeHalfPeriod(payload);
        if (!validHalfPeriod(halfPeriodUs)) {
            return false;
        }
        state.heldKeys = header & KEY_MASK;
        state.halfPeriodUs = halfPeriodUs;
        state.gotoActive = false;
        return true;
    }
    if (header == CONTROL_GOTO) {
        const uint32_t halfPeriodUs = decodeHalfPeriod(payload + 6);
        if (!validHalfPeriod(halfPeriodUs)) {
            return false;
        }
        state.heldKeys = 0;
        state.halfPeriodUs = halfPeriodUs;
        state.gotoActive = true;
        state.targets[0] = decodePosition(payload);
        state.targets[1] = decodePosition(payload + 3);
        return true;
    }
    return false;
}

ControlState readControlState()
{
    static ControlState state;
    static bool inFrame = false;
    static uint8_t header = 0;
    static int expected = 0;
    static uint8_t payload[MAX_PAYLOAD_BYTES];
    static int count = 0;
    static uint32_t lastFrameMs = 0;

    for (int received = Serial.read(); received >= 0; received = Serial.read()) {
        if (received == CONTROL_FRAME_START) {
            inFrame = true;
            header = 0;
            count = 0;
            continue;
        }
        if (!inFrame) {
            continue;
        }

        if (header == 0) {
            header = received;
            expected = payloadLength(header);
            if (expected < 0) {
                inFrame = false;
                continue;
            }
        } else if (received > 0x7F) {
            inFrame = false;
            continue;
        } else {
            payload[count++] = received;
        }

        if (count == expected) {
            inFrame = false;
            if (applyFrame(state, header, payload)) {
                lastFrameMs = lastUsbHeartbeatMs = millis();
            }
        }
    }

    if (millis() - lastFrameMs >= CONTROL_TIMEOUT_MS) {
        state.heldKeys = 0;
        state.gotoActive = false;
    }
    // Perdre une cible permet la prédiction ; perdre les commandes USB impose l'arrêt.
    // Les mesures seules et les trames invalides ne maintiennent pas l'autorisation de bouger.
    if (autoTracking.enabled && usbTargetSource && millis() - lastUsbHeartbeatMs >= CONTROL_TIMEOUT_MS) {
        setAutoTracking(false);
        usbStopLatched = true;
    }
    return state;
}

// Where the motor should actually stop for a requested target, in the current
// counter's frame. Limited axes are clamped to their travel. Endless axes pick the
// cheapest of: straight there, or out through either end (where the counter resets
// to 0) and on from 0 to the target. Through an end, the stop position lies beyond
// that end when the target is on the far side of 0 in the same direction; otherwise
// the motor stops on the end itself and heads for the target once the counter is 0.
int32_t stopPositionFor(const Axis& axis, int32_t target)
{
    if (!axis.wraps) {
        return constrain(target, axis.minPosition, axis.maxPosition);
    }
    target = constrain(target, axis.minPosition + 1, axis.maxPosition - 1);
    const int32_t position = axis.position;

    int32_t best = target;
    int32_t bestCost = abs(target - position);
    const int32_t throughMaxCost = (axis.maxPosition - position) + abs(target);
    if (throughMaxCost < bestCost) {
        best = target >= 0 ? axis.maxPosition + target : axis.maxPosition;
        bestCost = throughMaxCost;
    }
    const int32_t throughMinCost = (position - axis.minPosition) + abs(target);
    if (throughMinCost < bestCost) {
        best = target <= 0 ? axis.minPosition + target : axis.minPosition;
    }
    return best;
}

Direction directionForKeys(const Axis& axis, uint8_t heldKeys)
{
    const bool clockwise = (heldKeys & axis.clockwiseKey) != 0;
    const bool counterclockwise = (heldKeys & axis.counterclockwiseKey) != 0;
    if (clockwise == counterclockwise) {
        return Direction::Stopped;
    }
    return clockwise ? Direction::Clockwise : Direction::Counterclockwise;
}

Direction directionForTarget(const Axis& axis, int32_t target)
{
    if (axis.position == target) {
        return Direction::Stopped;
    }
    return target > axis.position ? Direction::Clockwise : Direction::Counterclockwise;
}

// Advances an axis's speed profile. Returns the step it takes now: +1, -1 or 0.
// stopAt: position the axis must brake for and land on exactly (target or travel limit).
// manual: releasing the request brakes hard instead of following the gentle profile.
// cruiseSpeed: steps/s to reach and hold. acceleration: ramp up and down (steps/s²).
// startSpeedCap: highest speed taken at once from rest, without a ramp.
int32_t updateAxisAtSpeed(Axis& axis, Direction requestedDirection, float cruiseSpeedRequested,
                          const int32_t* stopAt, bool manual,
                          float acceleration = ACCELERATION_STEPS_PER_S2,
                          float startSpeedCap = START_SPEED_STEPS_PER_S)
{
    if (axis.direction == Direction::Stopped) {
        if (requestedDirection != Direction::Stopped) {
            axis.direction = requestedDirection;
            axis.speedStepsPerS = 0.0f;
            axis.lastStepUs = micros();
            axis.periodUs = 0; // first step right away; the motors handle DIR/ENABLE setup
        }
        return 0;
    }

    if (micros() - axis.lastStepUs < axis.periodUs) {
        return 0;
    }

    const float cruiseSpeed = min(cruiseSpeedRequested, AXIS_MAX_SPEED_STEPS_PER_S);
    const float startSpeed = min(startSpeedCap, cruiseSpeed);
    const bool keepGoing = requestedDirection == axis.direction;
    float targetSpeed = keepGoing ? cruiseSpeed : startSpeed;
    const float speed = axis.speedStepsPerS;

    // Near stopAt, cap the speed so the axis can still brake to the start speed
    // within the remaining steps (v² = v0² + 2a·d), then stop exactly on it.
    if (keepGoing && stopAt != nullptr) {
        const float stepsAfterThis = static_cast<float>(abs(*stopAt - axis.position) - 1);
        targetSpeed = min(targetSpeed, sqrtf(startSpeed * startSpeed + 2.0f * acceleration * stepsAfterThis));
    }

    // Slow down to the start speed before stopping or reversing.
    // The tolerance absorbs float rounding so a target is never overshot.
    if (!keepGoing && speed <= startSpeed + 1.0f) {
        axis.direction = Direction::Stopped;
        axis.speedStepsPerS = 0.0f;
        return 0;
    }

    const float deceleration = (!keepGoing && manual) ? MANUAL_STOP_DECELERATION_STEPS_PER_S2 : acceleration;

    // v² = v0² ± 2a for each step travelled.
    float nextSpeed;
    if (speed < startSpeed) {
        nextSpeed = startSpeed;
    } else if (speed < targetSpeed) {
        nextSpeed = min(sqrtf(speed * speed + 2.0f * acceleration), targetSpeed);
    } else {
        nextSpeed = max(sqrtf(max(speed * speed - 2.0f * deceleration, 0.0f)), targetSpeed);
    }

    // Braking must never carry a limited axis past its travel limits. An axis that starts
    // outside them (power-on position outside the limits) may only move back towards them.
    const int32_t step = axis.direction == Direction::Clockwise ? 1 : -1;
    const int32_t nextPosition = axis.position + step;
    if (!axis.wraps && ((step < 0 && nextPosition < axis.minPosition) || (step > 0 && nextPosition > axis.maxPosition))) {
        axis.direction = Direction::Stopped;
        axis.speedStepsPerS = 0.0f;
        return 0;
    }

    axis.speedStepsPerS = nextSpeed;
    axis.periodUs = static_cast<uint32_t>(1000000.0f / nextSpeed);
    axis.lastStepUs = micros();
    axis.position = nextPosition;
    // Counter reset only: the mixer has already counted the step, the motors do not move.
    if (axis.wraps && (axis.position >= axis.maxPosition || axis.position <= axis.minPosition)) {
        axis.position = 0;
    }
    return step;
}

// Same, with the cruise speed given as a half-period of the step signal (the page's unit).
int32_t updateAxis(Axis& axis, Direction requestedDirection, uint32_t cruiseHalfPeriodUs,
                   const int32_t* stopAt, bool manual)
{
    return updateAxisAtSpeed(axis, requestedDirection, 500000.0f / cruiseHalfPeriodUs, stopAt, manual);
}

// Sends one step pulse at a time until the motor reaches target, never faster than
// MIN_STEP_PERIOD_US, waiting for the driver after enabling it or changing direction.
void updateStepper(StepperMotor& motor, int32_t target)
{
    const uint32_t nowUs = micros();
    if (motor.stepHigh) {
        if (nowUs - motor.lastEdgeUs >= STEP_PULSE_US) {
            digitalWrite(motor.stepPin, LOW);
            motor.stepHigh = false;
            motor.lastEdgeUs = nowUs;
            motor.holdOffUs = STEP_LOW_US;
        }
        return;
    }

    const int32_t remaining = target - motor.position;
    if (remaining == 0) {
        if (!motor.idle) {
            motor.idle = true;
            motor.idleSinceMs = millis();
        } else if (motor.enabled && !motor.holdTorque && millis() - motor.idleSinceMs >= IDLE_DISABLE_MS) {
            setEnabled(motor, false);
        }
        return;
    }
    motor.idle = false;

    if (!motor.enabled) {
        setEnabled(motor, true);
        motor.lastEdgeUs = nowUs;
        motor.holdOffUs = ENABLE_SETUP_US;
        return;
    }
    const int8_t direction = remaining > 0 ? 1 : -1;
    if (direction != motor.direction) {
        digitalWrite(motor.directionPin, (direction > 0) == motor.forwardHigh ? HIGH : LOW);
        motor.direction = direction;
        motor.lastEdgeUs = nowUs;
        motor.holdOffUs = max(motor.holdOffUs, DIRECTION_SETUP_US);
        return;
    }
    if (nowUs - motor.lastEdgeUs < motor.holdOffUs || nowUs - motor.lastRiseUs < MIN_STEP_PERIOD_US) {
        return;
    }

    digitalWrite(motor.stepPin, HIGH);
    motor.stepHigh = true;
    motor.lastEdgeUs = nowUs;
    motor.lastRiseUs = nowUs;
    motor.position += direction;
}

const tracking::Geometry& rigGeometry()
{
    static const tracking::Geometry geometry = {PAN_TURN_CCW_STEPS, PAN_TURN_CW_STEPS, TILT_MAX_STEPS};
    return geometry;
}

const tracking::CameraModel& cameraModel()
{
    static const tracking::CameraModel model = {
        CAMERA_WIDTH, CAMERA_HEIGHT, tracking::focalFromDiagonalFov(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_DIAGONAL_FOV)};
    return model;
}

// Rest position of an axis: 0 (horizon, yaw 0), or the limit closest to it when 0 is
// outside the limits of block 2.
int32_t homeSteps(const Axis& axis)
{
    return axis.wraps ? 0 : constrain(static_cast<int32_t>(0), axis.minPosition, axis.maxPosition);
}

// Yaw counter value for an aim direction. Endless pan: the closest counter value pointing
// that way. Limited pan (PAN_LIMITED): of the values pointing that way, the one inside the
// limits closest to the turret; when the direction lies in the forbidden sector, the
// limit closer to it around the circle. The limits are read from the yaw axis itself.
int32_t yawAimSteps(float yawDegrees)
{
    const Axis& yaw = axes[1];
    if (yaw.wraps) {
        return tracking::yawStepsToward(yawDegrees, yaw.position, rigGeometry());
    }
    const float low = tracking::yawDegreesFromSteps(yaw.minPosition, rigGeometry());
    const float high = tracking::yawDegreesFromSteps(yaw.maxPosition, rigGeometry());
    const float current = tracking::yawDegreesFromSteps(yaw.position, rigGeometry());
    const float base = tracking::wrap180(yawDegrees);
    const float candidates[3] = {base - 360.0f, base, base + 360.0f};
    bool found = false;
    float best = 0.0f;
    for (const float candidate : candidates) {
        if (candidate >= low && candidate <= high && (!found || fabsf(candidate - current) < fabsf(best - current))) {
            best = candidate;
            found = true;
        }
    }
    if (!found) {
        best = fabsf(tracking::wrap180(base - low)) < fabsf(tracking::wrap180(base - high)) ? low : high;
    }
    return constrain(panStepsForDegrees(best), yaw.minPosition, yaw.maxPosition);
}

// Where the camera points now, from the motor counters.
tracking::Direction cameraDirection()
{
    return {tracking::yawDegreesFromSteps(axes[1].position, rigGeometry()),
            tracking::pitchDegreesFromSteps(axes[0].position, rigGeometry())};
}

void onDetection(float x, float y, uint32_t nowMs, uint32_t latencyMs)
{
    // Converted with the pose the turret had when the frame was taken.
    const uint32_t takenMs = nowMs - latencyMs;
    autoTracking.detection = tracking::directionInImage(x, y, autoTracking.poses.at(takenMs), cameraModel());
    autoTracking.hasDetection = true;
    autoTracking.lastDetectionMs = nowMs;
    if (autoTracking.enabled) {
        if (SIMPLE_CENTERING) {
            autoTracking.centerTarget = autoTracking.detection;
            autoTracking.hasCenterTarget = true;
        }
        autoTracking.predictor.addDetection(autoTracking.detection, takenMs); // position + vitesse de la cible
        autoTracking.state = AutoState::Tracking;
    }
}

void onNoTarget()
{
    autoTracking.hasDetection = false;
    // Simple centering: a missed frame changes nothing; the state follows the time since the
    // last detection (updateAutoTracking), so one missed frame does not stop the turret.
    if (!SIMPLE_CENTERING && autoTracking.state == AutoState::Tracking) {
        autoTracking.state = AutoState::Coasting;
    }
}

void handleJetsonLine(const char* line, uint32_t nowMs)
{
    if (virtualTargetSeen && nowMs - lastVirtualTargetMs < VIRTUAL_TARGET_PRIORITY_MS) {
        return; // the targets sent over USB have priority
    }
    usbTargetSource = false;
    if (line[0] == 'N' && (line[1] == '\0' || line[1] == ' ')) {
        onNoTarget();
        return;
    }
    float x = 0.0f, y = 0.0f;
    if (line[0] == 'T' && sscanf(line + 1, "%f %f", &x, &y) == 2
        && x >= 0.0f && x <= 1.0f && y >= 0.0f && y <= 1.0f) {
        onDetection(x, y, nowMs, CAMERA_LATENCY_MS);
    }
}

void readJetson()
{
    static char line[64];
    static size_t length = 0;
    static bool discarding = false; // an over-long line is dropped up to its end
    for (int received = Serial2.read(); received >= 0; received = Serial2.read()) {
        if (received == '\r') {
            continue;
        }
        if (received == '\n') {
            if (!discarding) {
                line[length] = '\0';
                handleJetsonLine(line, millis());
            }
            length = 0;
            discarding = false;
        } else if (length < sizeof(line) - 1) {
            line[length++] = static_cast<char>(received);
        } else {
            discarding = true;
        }
    }
}

// Advances the tracking state and refreshes the aim (in steps) the motors head for.
void updateAutoTracking(uint32_t nowMs)
{
    AutoTracking& a = autoTracking;
    if (a.hasDetection && nowMs - a.lastDetectionMs > DETECTION_TIMEOUT_MS) {
        a.hasDetection = false; // stale: hide it from the page
    }
    if (!a.enabled) {
        return;
    }
    const uint32_t sinceDetection = nowMs - a.lastDetectionMs;
    if (a.state == AutoState::Tracking && sinceDetection > DETECTION_TIMEOUT_MS) {
        a.state = AutoState::Coasting;
    }
    if (SIMPLE_CENTERING) {
        // Lost: follow the prediction for COAST_MS, finish the move, then stop on the spot.
        if (a.state == AutoState::Coasting && sinceDetection > CENTER_HOLD_MS) {
            a.state = AutoState::Idle;
            a.hasCenterTarget = false;
            a.predictor.reset();
        }
        // Shown on the page: where the turret is heading (prediction included).
        const bool predicting = a.predictor.valid() && sinceDetection <= COAST_MS;
        a.hasAim = a.hasCenterTarget;
        a.aim = predicting ? a.predictor.predict(nowMs, AIM_LEAD_S) : a.centerTarget;
        return;
    }
    if (a.state == AutoState::Coasting && sinceDetection > COAST_MS) {
        a.state = AutoState::Returning;
        a.predictor.reset();
        a.hasAim = true;
        a.targets[0] = homeSteps(axes[0]);
        a.targets[1] = homeSteps(axes[1]);
        a.aim = {tracking::yawDegreesFromSteps(a.targets[1], rigGeometry()),
                 tracking::pitchDegreesFromSteps(a.targets[0], rigGeometry())};
    }
    if (a.state == AutoState::Returning && axes[0].position == homeSteps(axes[0])
        && axes[1].position == homeSteps(axes[1])
        && axes[0].direction == Direction::Stopped && axes[1].direction == Direction::Stopped) {
        a.state = AutoState::Idle;
        a.hasAim = false;
    }
    if ((a.state == AutoState::Tracking || a.state == AutoState::Coasting) && a.predictor.valid()
        && nowMs - a.lastAimUpdateMs >= AIM_UPDATE_MS) {
        a.lastAimUpdateMs = nowMs;
        a.aim = a.predictor.predict(nowMs, AIM_LEAD_S);
        a.hasAim = true;
        a.targets[0] = tracking::pitchStepsFor(a.aim.pitchDegrees, rigGeometry());
        a.targets[1] = yawAimSteps(a.aim.yawDegrees);
    }
}

// Simple centering, communicate() side: what axis i (0 = pitch, 1 = yaw) must do now.
// Moving target: speed = the target's own angular speed (Kalman filter, CENTER_FEEDFORWARD)
// + CENTER_GAIN_PER_S x the angle left to the target estimated now (latency and AIM_LEAD_S
// included). Still target (hysteresis on its speed): plain centering on the last detection,
// with the dead band, exactly as before, so detection noise never makes it tremble.
AxisVelocity centeringVelocity(int i, uint32_t nowMs)
{
    AutoTracking& a = autoTracking;
    float degreesPerS = 0.0f;
    if (a.hasCenterTarget && (a.state == AutoState::Tracking || a.state == AutoState::Coasting)) {
        // The target's speed on this axis, while the filter is fresh (prediction included).
        const bool predicting = a.predictor.valid() && nowMs - a.lastDetectionMs <= COAST_MS;
        const float speed = predicting ? (i == 1 ? a.predictor.yawSpeed() : a.predictor.pitchSpeed()) : 0.0f;
        if (a.targetMoving[i] ? fabsf(speed) < CENTER_STATIC_DEG_PER_S : fabsf(speed) >= CENTER_MOVING_DEG_PER_S) {
            a.targetMoving[i] = !a.targetMoving[i];
        }
        const bool moving = predicting && a.targetMoving[i];
        // Where the target is now: predicted if it moves, else where it was last seen. Beyond the
        // tilt travel the prediction is held at 0° / 90°: aim at the detection, to reach the limit.
        tracking::Direction target = moving ? a.predictor.predict(nowMs, AIM_LEAD_S) : a.centerTarget;
        if (i == 0 && (a.centerTarget.pitchDegrees < 0.0f || a.centerTarget.pitchDegrees > 90.0f)) {
            target.pitchDegrees = a.centerTarget.pitchDegrees;
        }
        const tracking::Direction camera = cameraDirection();
        const float error = i == 1 ? tracking::wrap180(target.yawDegrees - camera.yawDegrees)
                                   : target.pitchDegrees - camera.pitchDegrees;
        const float size = fabsf(error);
        const float targetSpeed = moving ? CENTER_FEEDFORWARD * speed : 0.0f;
        if (moving) {
            a.centering[i] = true; // moving target: follow it continuously, no dead band
        } else if (a.centering[i] ? size < CENTER_DEADBAND_DEG : size > CENTER_RESTART_DEG) {
            a.centering[i] = !a.centering[i];
        }
        if (a.centering[i]) {
            degreesPerS = constrain(targetSpeed + CENTER_GAIN_PER_S * error, -CENTER_MAX_DEG_PER_S, CENTER_MAX_DEG_PER_S);
        }
    } else {
        a.centering[i] = false;
    }
    // Axis steps per degree; the yaw side follows the direction of travel.
    const float stepsPerDegree = i == 0 ? static_cast<float>(TILT_MAX_STEPS) / 90.0f
                                        : static_cast<float>(degreesPerS >= 0.0f ? PAN_TURN_CW_STEPS : -PAN_TURN_CCW_STEPS) / 360.0f;
    AxisVelocity velocity;
    velocity.startSpeed = CENTER_START_DEG_PER_S * stepsPerDegree;
    velocity.acceleration = CENTER_ACCELERATION_DEG_PER_S2 * stepsPerDegree;
    if (degreesPerS != 0.0f) {
        velocity.direction = degreesPerS > 0.0f ? Direction::Clockwise : Direction::Counterclockwise;
        velocity.cruise = max(fabsf(degreesPerS) * stepsPerDegree, 1.0f);
    } else {
        velocity.cruise = velocity.startSpeed; // stopping: brake down to the start speed, then stop
    }
    return velocity;
}

// Simple centering, move() side: one step of axis i at the speed communicate() asked for.
int32_t centerAxis(int i, const AxisVelocity& velocity)
{
    Axis& axis = axes[i];
    Direction direction = velocity.direction;
    // A slow step (down to 1 step/s near a zero speed) must not hold the axis for its whole period
    // when the request then speeds up, stops or turns back: wait no longer than the speed now
    // requested allows (the start speed's period for a stop or a reversal).
    if (axis.direction != Direction::Stopped) {
        const float soonest = direction == axis.direction ? max(velocity.cruise, 1.0f) : velocity.startSpeed;
        axis.periodUs = min(axis.periodUs, static_cast<uint32_t>(1000000.0f / soonest));
    }
    if (!axis.wraps && direction != Direction::Stopped) {
        // Limited axis: brake onto the travel limit, never past it.
        const int32_t limit = direction == Direction::Clockwise ? axis.maxPosition : axis.minPosition;
        if (directionForTarget(axis, limit) != direction) {
            direction = Direction::Stopped;
        }
        return updateAxisAtSpeed(axis, direction, velocity.cruise, &limit, false, velocity.acceleration, velocity.startSpeed);
    }
    return updateAxisAtSpeed(axis, direction, velocity.cruise, nullptr, false, velocity.acceleration, velocity.startSpeed);
}

bool autoDrivesMotors()
{
    const AutoState state = autoTracking.state;
    return autoTracking.enabled
           && (state == AutoState::Tracking || state == AutoState::Coasting || state == AutoState::Returning);
}

// Appends " <tenths of a degree>" or " -" when there is no value.
int appendTenths(char* out, size_t size, bool present, float degrees)
{
    return present ? snprintf(out, size, " %ld", static_cast<long>(lroundf(degrees * 10.0f)))
                   : snprintf(out, size, " -");
}

// "P <pitch steps> <yaw steps> <auto state> <detection yaw> <detection pitch> <aim yaw> <aim pitch> G1 <boot id>"
// Angles in tenths of a degree, "-" when absent.
void reportPositions()
{
    static uint32_t lastReportMs = 0;
    const uint32_t nowMs = millis();
    char report[96];
    if (nowMs - lastReportMs < POSITION_REPORT_MS || Serial.availableForWrite() < static_cast<int>(sizeof(report))) {
        return;
    }

    const AutoTracking& a = autoTracking;
    int length = snprintf(report, sizeof(report), "P %ld %ld %c",
                          static_cast<long>(axes[0].position), static_cast<long>(axes[1].position),
                          static_cast<char>(a.state));
    length += appendTenths(report + length, sizeof(report) - length, a.hasDetection, tracking::wrap180(a.detection.yawDegrees));
    length += appendTenths(report + length, sizeof(report) - length, a.hasDetection, a.detection.pitchDegrees);
    length += appendTenths(report + length, sizeof(report) - length, a.hasAim, tracking::wrap180(a.aim.yawDegrees));
    length += appendTenths(report + length, sizeof(report) - length, a.hasAim, a.aim.pitchDegrees);
    length += snprintf(report + length, sizeof(report) - length, " G1 %lu\n", static_cast<unsigned long>(bootId));
    Serial.write(reinterpret_cast<const uint8_t*>(report), length);
    lastReportMs = nowMs;
}

// "Zero here", applied by move(), which owns the axes: they stop where they are and their
// counters restart from 0. The motors do not move (the mixer keeps its own targets).
void zeroAxes()
{
    for (Axis& axis : axes) {
        axis.direction = Direction::Stopped;
        axis.speedStepsPerS = 0.0f;
        axis.periodUs = 0;
        axis.position = 0;
    }
}

// Communication side (core 0 on the ESP32): USB frames, Jetson lines, auto tracking, what the
// axes must do, position reports. Never steps a motor.
void communicate()
{
    if (zeroApplied == zeroRequests) {
        autoTracking.poses.record(cameraDirection(), millis()); // not while a zero is pending
    }
    const ControlState control = readControlState(); // may switch auto tracking off
    readJetson();
    const uint32_t nowMs = millis();
    updateAutoTracking(nowMs);

    MotionRequest request;
    request.control = control;
    request.autoEnabled = autoTracking.enabled;
    request.autoDrives = autoDrivesMotors();
    request.autoTargets[0] = autoTracking.targets[0];
    request.autoTargets[1] = autoTracking.targets[1];
    if (SIMPLE_CENTERING && autoTracking.enabled) {
        for (int i = 0; i < differential::AXES; ++i) {
            request.centering[i] = centeringVelocity(i, nowMs);
        }
    }
    request.zeroRequests = zeroRequests;
    {
        MotionLockGuard guard;
        publishedRequest = request;
    }
    reportPositions();
}

// Motion side (core 1 on the ESP32, alone): speed profiles of the axes, differential mix and
// STEP pulses, from the last request of communicate(). Returns whether anything is moving.
bool move()
{
    MotionRequest request;
    {
        MotionLockGuard guard;
        request = publishedRequest;
    }
    if (request.zeroRequests != zeroApplied) {
        zeroAxes();
        zeroApplied = request.zeroRequests;
    }
    const ControlState& state = request.control;

    // Each axis plans its own movement, in axis steps, exactly as with one motor per axis.
    // On a click move or in auto tracking, each axis heads for its own target independently.
    for (int i = 0; i < differential::AXES; ++i) {
        Axis& axis = axes[i];
        int32_t step = 0;
        if (SIMPLE_CENTERING && request.autoEnabled) {
            step = centerAxis(i, request.centering[i]); // also brakes gently to a stop when there is nothing to follow
        } else if (request.autoDrives) {
            const int32_t stopAt = stopPositionFor(axis, request.autoTargets[i]);
            step = updateAxis(axis, directionForTarget(axis, stopAt), DEFAULT_HALF_PERIOD_US, &stopAt, false);
        } else if (request.autoEnabled) {
            step = updateAxis(axis, Direction::Stopped, DEFAULT_HALF_PERIOD_US, nullptr, true); // idle, waiting for a target
        } else if (state.gotoActive) {
            // Limited pan: the page sends a yaw counter value as if the pan were endless;
            // it is a direction, so aim at that direction from inside the limits.
            const bool limitedYaw = i == 1 && !axis.wraps;
            const int32_t target = limitedYaw ? yawAimSteps(tracking::yawDegreesFromSteps(state.targets[i], rigGeometry()))
                                              : state.targets[i];
            const int32_t stopAt = stopPositionFor(axis, target);
            step = updateAxis(axis, directionForTarget(axis, stopAt), state.halfPeriodUs, &stopAt, false);
        } else {
            Direction direction = directionForKeys(axis, state.heldKeys);
            if (!axis.wraps && direction != Direction::Stopped) {
                // Keys on a limited axis drive towards the travel limit and brake onto it.
                const int32_t limit = direction == Direction::Clockwise ? axis.maxPosition : axis.minPosition;
                if (directionForTarget(axis, limit) != direction) {
                    direction = Direction::Stopped;
                }
                step = updateAxis(axis, direction, state.halfPeriodUs, &limit, true);
            } else {
                step = updateAxis(axis, direction, state.halfPeriodUs, nullptr, true);
            }
        }
        if (step != 0) {
            mixer.addAxisSteps(i, step);
        }
    }

    // The motors follow the mix of both axes.
    bool moving = false;
    for (int m = 0; m < differential::MOTORS; ++m) {
        updateStepper(motors[m], mixer.motorTarget(m));
        moving |= motors[m].stepHigh || motors[m].position != mixer.motorTarget(m);
    }
    for (const Axis& axis : axes) {
        moving |= axis.direction != Direction::Stopped;
    }
    return moving;
}

void beginSerialPorts()
{
    Serial.begin(SERIAL_BAUD);
    Serial2.begin(JETSON_BAUD, SERIAL_8N1, JETSON_RX_PIN, JETSON_TX_PIN);
}

#ifdef ARDUINO_ARCH_ESP32
// Core 0: the serial ports are opened here, so their interrupts run on this core, away from
// the step pulses. About 1000 rounds a second (frames every 50 ms, detections 30 times a second).
void communicationTask(void*)
{
    beginSerialPorts();
    for (;;) {
        communicate();
        vTaskDelay(1); // also lets the idle task of core 0 run (watchdog)
    }
}
#endif

} // namespace

void setup()
{
    bootId = esp_random();
    for (StepperMotor& motor : motors) {
        pinMode(motor.enablePin, OUTPUT);
        setEnabled(motor, motor.holdTorque);
        pinMode(motor.stepPin, OUTPUT);
        pinMode(motor.directionPin, OUTPUT);
        digitalWrite(motor.stepPin, LOW);
        digitalWrite(motor.directionPin, LOW);
        if (motor.enabled) {
            motor.lastEdgeUs = micros();
            motor.holdOffUs = ENABLE_SETUP_US;
        }
    }
#ifdef ARDUINO_ARCH_ESP32
    // Communication on core 0; loop() (core 1) keeps only the motors.
    xTaskCreatePinnedToCore(communicationTask, "communication", 8192, nullptr, 2, nullptr, 0);
#else
    beginSerialPorts();
#endif
}

// ESP32: core 1, the motors only. PC (tests, simulator): both sides in turn, same code.
void loop()
{
#ifndef ARDUINO_ARCH_ESP32
    communicate();
#endif
    if (!move()) {
        delay(1);
    }
}
