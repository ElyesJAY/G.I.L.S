// Tests unitaires des ordres de la tourelle, sur PC, sans ESP32.
//
// Le vrai firmware (src/main.cpp) tourne ici avec un faux Arduino (test/host/fake_arduino) :
// le temps est simulé, les broches STEP / DIR / ENABLE sont espionnées, et le test envoie
// les mêmes trames que la page web et les mêmes lignes que la Jetson.
//
// Compiler et lancer :
//   Linux / macOS : ./tester_hote.sh
//                   (ou c++ -std=c++17 -O2 -I test/host/fake_arduino -I include test/host/test_ordres.cpp -o /tmp/test_ordres && /tmp/test_ordres)
//   Windows       : tester_hote.bat
//
// Chaque test affiche « ok » ou « ÉCHEC » ligne par ligne. Le programme finit par
// « TOUS LES TESTS PASSENT » ou par le nombre d'échecs (code de sortie 1).
//
// Les tests lisent les réglages des blocs 1 à 6 de main.cpp (vitesses, limites, rapports) :
// ils restent valables si vous changez ces réglages. Les limites de déplacement sont aussi
// testées avec d'autres valeurs que celles du bloc 2, réglées le temps du test.
#include "../../src/main.cpp"

#include <cstdio>
#include <string>
#include <vector>

namespace {

// ---------------------------------------------------------------------------------------
// Outils de test
// ---------------------------------------------------------------------------------------

int echecs = 0;
int verifications = 0;

void verifier(bool condition, const std::string& quoi)
{
    ++verifications;
    std::printf("  %s %s\n", condition ? "ok    " : "ÉCHEC ", quoi.c_str());
    if (!condition) {
        ++echecs;
    }
}

void titre(const char* nom) { std::printf("\n== %s ==\n", nom); }

// Vitesse qu'un axe doit atteindre pour une vitesse demandée : plafonnée par
// AXIS_MAX_SPEED_STEPS_PER_S (bloc 5).
double attendue(double demandee) { return std::min<double>(demandee, AXIS_MAX_SPEED_STEPS_PER_S); }

// Durée d'un déplacement prévu à 500 pas/s, allongée si le plafond du bloc 5 est plus bas.
uint32_t etire(uint32_t dureeMs)
{
    return static_cast<uint32_t>(dureeMs * std::max(1.0, 500.0 / AXIS_MAX_SPEED_STEPS_PER_S));
}

// Idem pour une course de tilt prévue avec 1000 pas au plus, allongée si elle en compte plus (bloc 1).
uint32_t etireTilt(uint32_t dureeMs)
{
    return static_cast<uint32_t>(etire(dureeMs) * std::max(1.0, TILT_MAX_STEPS / 1000.0));
}

// Idem pour un déplacement de pan prévu avec 1680 pas par tour, allongé si le tour en compte plus (bloc 1).
uint32_t etirePan(uint32_t dureeMs)
{
    return static_cast<uint32_t>(etire(dureeMs) * std::max(1.0, PAN_TURN_CW_STEPS / 1680.0));
}

std::string nombre(double valeur, int decimales = 1)
{
    char texte[32];
    std::snprintf(texte, sizeof(texte), "%.*f", decimales, valeur);
    return texte;
}

// Ce que chaque driver reçoit sur ses broches.
struct Sonde {
    uint8_t stepPin, directionPin, enablePin;
    bool forwardHigh;
    int32_t pas = 0; // pas nets reçus
    uint64_t dernierFrontUs = 0, dernierChangementDirUs = 0;
    uint32_t periodeMinUs = UINT32_MAX, impulsionMinUs = UINT32_MAX, attenteDirMinUs = UINT32_MAX;
    int pasDriverCoupe = 0;
    bool haut = false, premier = true;
};

Sonde sondes[2] = {{25, 26, 23, true}, {27, 14, 22, true}};

void surEcriture(uint8_t broche, uint8_t niveau, uint64_t t)
{
    for (Sonde& s : sondes) {
        if (broche == s.directionPin) {
            s.dernierChangementDirUs = t;
        }
        if (broche != s.stepPin) {
            continue;
        }
        if (niveau == HIGH && !s.haut) {
            if (!s.premier) {
                s.periodeMinUs = std::min<uint32_t>(s.periodeMinUs, static_cast<uint32_t>(t - s.dernierFrontUs));
            }
            s.attenteDirMinUs = std::min<uint32_t>(s.attenteDirMinUs, static_cast<uint32_t>(t - s.dernierChangementDirUs));
            if ((fake::pins[s.enablePin] == LOW) != ENABLE_ACTIVE_LOW) {
                ++s.pasDriverCoupe;
            }
            s.pas += ((fake::pins[s.directionPin] == HIGH) == s.forwardHigh) ? 1 : -1;
            s.dernierFrontUs = t;
            s.premier = false;
        } else if (niveau == LOW && s.haut) {
            s.impulsionMinUs = std::min<uint32_t>(s.impulsionMinUs, static_cast<uint32_t>(t - s.dernierFrontUs));
        }
        s.haut = niveau == HIGH;
    }
}

// Pas de chaque axe, datés, et position « déroulée » du pan (sans la remise à 0 du compteur).
std::vector<uint64_t> datesPas[2];
int32_t positionPrecedente[2] = {0, 0};
int64_t parcours[2] = {0, 0}; // pas nets depuis la mise sous tension
int32_t extremes[2][2] = {{0, 0}, {0, 0}}; // [axe][0 = min, 1 = max] vus depuis le dernier remiseAZeroExtremes()

void remiseAZeroExtremes()
{
    for (int i = 0; i < 2; ++i) {
        extremes[i][0] = extremes[i][1] = axes[i].position;
        datesPas[i].clear();
    }
}

void suivrePas()
{
    for (int i = 0; i < 2; ++i) {
        const int32_t position = axes[i].position;
        int32_t delta = position - positionPrecedente[i];
        if (delta == 0) {
            continue;
        }
        if (delta > 1 || delta < -1) { // remise à 0 du compteur de pan en bout de tour
            delta = positionPrecedente[i] > 0 ? 1 : -1;
        }
        parcours[i] += delta;
        datesPas[i].push_back(fake::nowUs);
        extremes[i][0] = std::min(extremes[i][0], position);
        extremes[i][1] = std::max(extremes[i][1], position);
        positionPrecedente[i] = position;
    }
}

// --- Ce que la page envoie ---------------------------------------------------------------
void envoyer(std::initializer_list<uint8_t> octets)
{
    for (const uint8_t b : octets) {
        Serial.input.push_back(b);
    }
}

// Flèches tenues, à la vitesse par défaut de la trame A0 (dernière demi-période reçue).
void trameFleches(uint8_t touches) { envoyer({CONTROL_FRAME_START, static_cast<uint8_t>(CONTROL_STATE_PREFIX | touches)}); }

// Flèches tenues avec une demi-période (vitesse de croisière = 500 000 / demi-période pas/s).
void trameFlechesVitesse(uint8_t touches, uint32_t demiPeriodeUs)
{
    envoyer({CONTROL_FRAME_START, static_cast<uint8_t>(CONTROL_TIMING_PREFIX | touches),
             static_cast<uint8_t>((demiPeriodeUs >> 7) & 0x7F), static_cast<uint8_t>(demiPeriodeUs & 0x7F)});
}

void trameAller(int32_t tilt, int32_t pan, uint32_t demiPeriodeUs)
{
    auto sur21bits = [](int32_t v) {
        const uint32_t u = static_cast<uint32_t>(v) & 0x1FFFFF;
        Serial.input.push_back((u >> 14) & 0x7F);
        Serial.input.push_back((u >> 7) & 0x7F);
        Serial.input.push_back(u & 0x7F);
    };
    envoyer({CONTROL_FRAME_START, CONTROL_GOTO});
    sur21bits(tilt);
    sur21bits(pan);
    Serial.input.push_back((demiPeriodeUs >> 7) & 0x7F);
    Serial.input.push_back(demiPeriodeUs & 0x7F);
}

// --- Ce que la Jetson envoie --------------------------------------------------------------
void ligneJetson(const std::string& ligne)
{
    for (const char c : ligne) {
        Serial2.input.push_back(static_cast<uint8_t>(c));
    }
}

// Une vraie cible dans le ciel, vue par la caméra au moment de la prise de vue (il y a
// CAMERA_LATENCY_MS), comme le ferait la Jetson. Rien n'est envoyé si elle est hors image.
void detecterCible(tracking::Direction cible)
{
    const uint32_t prise = millis() - CAMERA_LATENCY_MS;
    float x = 0.0f, y = 0.0f;
    if (tracking::imagePointOf(cible, autoTracking.poses.at(prise), cameraModel(), x, y) && x >= 0.0f && x <= 1.0f
        && y >= 0.0f && y <= 1.0f) {
        char ligne[48];
        std::snprintf(ligne, sizeof(ligne), "T %.5f %.5f\n", x, y);
        ligneJetson(ligne);
    } else {
        ligneJetson("N\n");
    }
}

// --- Faire tourner le firmware ------------------------------------------------------------
// Fait tourner le firmware dureeMs ; chaqueCentMs() est appelé toutes les 100 ms (comme la
// page, qui renvoie ses ordres en continu, ou la Jetson, à 10 images par seconde).
void tourner(uint32_t dureeMs, const std::function<void()>& chaqueCentMs = nullptr)
{
    const uint64_t fin = fake::nowUs + dureeMs * 1000ULL;
    uint64_t prochain = fake::nowUs;
    while (fake::nowUs < fin) {
        if (chaqueCentMs && fake::nowUs >= prochain) {
            chaqueCentMs();
            prochain += 100000;
        }
        loop();
        suivrePas();
        fake::nowUs += 3; // un passage de loop() sur l'ESP32 prend quelques µs
    }
}

// Côté du pan qui a le plus de place depuis le repos (utile si les limites sont asymétriques).
uint8_t flecheVersLaPlace() { return axes[1].wraps || axes[1].maxPosition >= -axes[1].minPosition ? KEY_RIGHT_BIT : KEY_LEFT_BIT; }
int32_t signeVersLaPlace() { return flecheVersLaPlace() == KEY_RIGHT_BIT ? 1 : -1; }

bool immobile() { return axes[0].direction == Direction::Stopped && axes[1].direction == Direction::Stopped; }

// Coupe le suivi auto et ramène la tourelle au repos (horizon, pan 0, ou limites).
void ramenerAuRepos()
{
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    for (int essai = 0; essai < 150; ++essai) {
        tourner(100, [] { trameAller(homeSteps(axes[0]), homeSteps(axes[1]), 1000); });
        if (axes[0].position == homeSteps(axes[0]) && axes[1].position == homeSteps(axes[1]) && immobile()) {
            break;
        }
    }
    tourner(400); // plus de trame : la consigne expire
}

// Vitesse moyenne d'un axe entre deux instants, en pas par seconde.
double vitesseMesuree(int axe, uint64_t debutUs, uint64_t finUs)
{
    int n = 0;
    for (const uint64_t t : datesPas[axe]) {
        n += (t >= debutUs && t < finUs) ? 1 : 0;
    }
    return n / ((finUs - debutUs) / 1e6);
}

// Plus petit intervalle entre deux pas consécutifs d'un axe (= vitesse maximale atteinte).
double vitesseMaxMesuree(int axe)
{
    uint64_t intervalleMin = UINT64_MAX;
    for (size_t k = 1; k < datesPas[axe].size(); ++k) {
        intervalleMin = std::min(intervalleMin, datesPas[axe][k] - datesPas[axe][k - 1]);
    }
    return intervalleMin == UINT64_MAX ? 0.0 : 1e6 / static_cast<double>(intervalleMin);
}

// Les pas reçus par les moteurs correspondent exactement au mixage des pas des axes.
void verifierMixage(const char* quand)
{
    for (int m = 0; m < 2; ++m) {
        const double attendu = std::round((static_cast<double>(MIX[m][0]) * parcours[0] + MIX[m][1] * parcours[1])
                                          / MIX_DENOMINATOR);
        verifier(sondes[m].pas == static_cast<int32_t>(attendu) && motors[m].position == mixer.motorTarget(m),
                 std::string(quand) + " : le moteur " + char('A' + m) + " a reçu " + std::to_string(sondes[m].pas)
                     + " pas, le mixage en demande " + nombre(attendu, 0));
    }
}

tracking::Direction directionCamera() { return cameraDirection(); }

// Angle entre deux directions, en degrés.
double ecartDeg(tracking::Direction a, tracking::Direction b)
{
    const double ay = tracking::toRadians(a.yawDegrees), ap = tracking::toRadians(a.pitchDegrees);
    const double by = tracking::toRadians(b.yawDegrees), bp = tracking::toRadians(b.pitchDegrees);
    const double c = std::cos(ap) * std::cos(bp) * std::cos(ay - by) + std::sin(ap) * std::sin(bp);
    return tracking::toDegrees(static_cast<float>(std::acos(std::max(-1.0, std::min(1.0, c)))));
}

// Nombre total d'impulsions envoyées (sens confondus), pour vérifier l'immobilité.
int impulsionsTotales = 0;
void compterImpulsions(uint8_t broche, uint8_t niveau, uint64_t t)
{
    if (niveau == HIGH && (broche == sondes[0].stepPin || broche == sondes[1].stepPin)) {
        ++impulsionsTotales;
    }
    surEcriture(broche, niveau, t);
}

// ---------------------------------------------------------------------------------------
// 1. Tourelle immobile
// ---------------------------------------------------------------------------------------

void test_immobile_a_la_mise_sous_tension()
{
    titre("Tourelle immobile à la mise sous tension (suivi auto actif, aucune cible)");
    const int avant = impulsionsTotales;
    tourner(2000);
    verifier(impulsionsTotales == avant, "aucune impulsion pendant 2 s");
    verifier(autoTracking.state == AutoState::Idle, "suivi auto en attente d'une cible (état I)");
    verifier(axes[0].position == 0 && axes[1].position == 0, "compteurs à 0 (horizon, pan 0)");
    verifier(motors[0].enabled && motors[1].enabled, "les deux drivers restent alimentés (maintien du tilt)");
    const size_t ligne = Serial.output.rfind("P ");
    verifier(ligne != std::string::npos && Serial.output.compare(ligne, 7, "P 0 0 I") == 0,
             "la page reçoit « P 0 0 I … » (position et état)");
}

void test_immobile_sans_ordre()
{
    titre("Tourelle immobile sans ordre (suivi coupé, aucune trame)");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    const int avant = impulsionsTotales;
    tourner(2000);
    verifier(impulsionsTotales == avant, "aucune impulsion pendant 2 s");
    verifier(autoTracking.state == AutoState::Disabled, "suivi auto coupé (état D)");
}

void test_usb_apres_demarrage()
{
    titre("Démarrage : les anciens ordres USB attendent un premier E0");
    const int avant = impulsionsTotales;
    tourner(500, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
        trameFlechesVitesse(KEY_RIGHT_BIT, 1000);
    });
    verifier(autoTracking.state == AutoState::Disabled && impulsionsTotales == avant,
             "pas de mouvement USB avant E0, même si E1 / cible / flèche arrivent");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    tourner(300, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
    });
    verifier(autoTracking.state == AutoState::Tracking, "E0 puis E1 autorisent le suivi USB");
    ramenerAuRepos();
}

void test_immobile_trames_invalides()
{
    titre("Tourelle immobile malgré des trames invalides");
    const int avant = impulsionsTotales;
    // Octets parasites hors trame, en-tête inconnu, donnée > 0x7F au milieu d'une trame.
    envoyer({0x12, 0x34, 0x56});
    envoyer({CONTROL_FRAME_START, 0x42});
    envoyer({CONTROL_FRAME_START, CONTROL_GOTO, 0x00, 0x01, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00});
    // Flèche droite avec une demi-période hors bornes (sous MIN_HALF_PERIOD_US, bloc 5) : ignorée.
    tourner(500, [] { trameFlechesVitesse(KEY_RIGHT_BIT, MIN_HALF_PERIOD_US - 1); });
    // Ligne Jetson mal formée ou hors image : ignorée (et le suivi est coupé de toute façon).
    ligneJetson("T abc\nT 1.5 0.5\nbonjour\n");
    tourner(500);
    verifier(impulsionsTotales == avant, "aucune impulsion");
    verifier(axes[0].position == 0 && axes[1].position == 0, "position inchangée");
}

// ---------------------------------------------------------------------------------------
// 2. Mouvements lents de base
// ---------------------------------------------------------------------------------------

void test_lent_pan()
{
    titre("Mouvement lent en pan : flèche tenue à 100 pas/s");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const int32_t moteurA = sondes[0].pas, moteurB = sondes[1].pas;
    const uint64_t debut = fake::nowUs;
    tourner(2000, [] { trameFlechesVitesse(flecheVersLaPlace(), 5000); }); // 500 000 / 5 000 = 100 pas/s
    const double v = vitesseMesuree(1, debut + 200000, debut + 1900000), lent = attendue(100.0);
    verifier(std::fabs(v - lent) <= 3.0, "vitesse régulière de " + nombre(lent, 0) + " pas/s (mesuré : " + nombre(v) + ")");
    verifier(vitesseMaxMesuree(1) <= lent * 1.02, "jamais plus vite que " + nombre(lent, 0) + " pas/s (max : " + nombre(vitesseMaxMesuree(1)) + ")");
    verifier(axes[0].position == homeSteps(axes[0]), "le tilt n'a pas bougé");
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(200);
    verifier((axes[1].position - homeSteps(axes[1])) * signeVersLaPlace() > 0,
             "le pan a tourné dans le sens de la flèche (" + std::to_string(axes[1].position) + " pas)");
    if (MIX_DENOMINATOR == 1) {
        const int32_t pasPan = axes[1].position - homeSteps(axes[1]);
        verifier(sondes[0].pas - moteurA == MIX[0][1] * pasPan && sondes[1].pas - moteurB == MIX[1][1] * pasPan,
                 "chaque moteur a fait les pas de pan demandés par MIX (A : " + std::to_string(sondes[0].pas - moteurA)
                     + ", B : " + std::to_string(sondes[1].pas - moteurB) + ")");
    }
    verifierMixage("pan lent");
}

void test_lent_tilt()
{
    titre("Mouvement lent en tilt : flèche haut à 100 pas/s");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const int32_t panAvant = axes[1].position;
    const int32_t moteurBAvant = sondes[1].pas;
    const uint64_t debut = fake::nowUs;
    const uint32_t dureeMs = static_cast<uint32_t>(std::min<int32_t>(1000, (axes[0].maxPosition - axes[0].position) * 10 - 200));
    tourner(dureeMs, [] { trameFlechesVitesse(KEY_UP_BIT, 5000); });
    const double v = vitesseMesuree(0, debut + 100000, debut + (dureeMs - 50) * 1000ULL), lent = attendue(100.0);
    verifier(std::fabs(v - lent) <= 3.0, "vitesse régulière de " + nombre(lent, 0) + " pas/s (mesuré : " + nombre(v) + ")");
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(200);
    verifier(axes[0].position > homeSteps(axes[0]), "la caméra est montée (" + std::to_string(axes[0].position) + " pas)");
    verifier(axes[1].position == panAvant, "le pan n'a pas bougé");
    if (MIX[1][0] == 0) {
        verifier(sondes[1].pas == moteurBAvant, "le moteur B (fourche) n'a pas bougé : seul A fait le tilt");
    }
    verifierMixage("tilt lent");
}

void test_vitesse_de_croisiere()
{
    titre("Vitesse de croisière : flèche tenue à 500 pas/s, avec rampe");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const uint64_t debut = fake::nowUs;
    // 1 s à 500 pas/s demande environ 500 pas de course ; avec un pan limité plus court,
    // la mesure se fait sur ce qui reste avant le freinage.
    const int32_t place = axes[1].wraps ? 100000 : std::max(axes[1].maxPosition, -axes[1].minPosition);
    const uint32_t dureeMs = static_cast<uint32_t>(std::min<int32_t>(1000, (place - 120) * 2));
    tourner(dureeMs, [] { trameFlechesVitesse(flecheVersLaPlace(), 1000); });
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(200);
    const double v = vitesseMesuree(1, debut + 300000, debut + (dureeMs - 50) * 1000ULL), croisiere = attendue(500.0);
    verifier(std::fabs(v - croisiere) <= 10.0, "vitesse de croisière " + nombre(croisiere, 0) + " pas/s (mesuré : " + nombre(v) + ")");
    verifier(vitesseMaxMesuree(1) <= croisiere * 1.01, "jamais au-dessus de " + nombre(croisiere, 0) + " pas/s (max : " + nombre(vitesseMaxMesuree(1)) + ")");
    // Démarrage : le premier intervalle correspond à la vitesse de départ (250 pas/s).
    const double premier = datesPas[1].size() > 1 ? 1e6 / static_cast<double>(datesPas[1][1] - datesPas[1][0]) : 0.0;
    verifier(premier <= START_SPEED_STEPS_PER_S * 1.05,
             "démarrage à la vitesse de départ, sans à-coup (" + nombre(premier) + " pas/s)");
    // Rampe : de 250 à 500 pas/s à 4 000 pas/s², il faut au moins (500 - 250) / 4 000 = 62 ms.
    uint64_t atteint = 0;
    for (size_t k = 1; k < datesPas[1].size() && atteint == 0; ++k) {
        if (1e6 / static_cast<double>(datesPas[1][k] - datesPas[1][k - 1]) >= croisiere * 0.99) {
            atteint = datesPas[1][k] - datesPas[1][0];
        }
    }
    const double rampeMin = (croisiere - std::min<double>(START_SPEED_STEPS_PER_S, croisiere)) / ACCELERATION_STEPS_PER_S2 * 1e6;
    if (croisiere <= START_SPEED_STEPS_PER_S) {
        verifier(true, "plafond du bloc 5 sous la vitesse de départ : pas de rampe, " + nombre(croisiere, 0) + " pas/s d'emblée");
    } else {
        verifier(atteint >= rampeMin * 0.9 && atteint <= rampeMin * 1.6 + 2000.0,
                 "accélération limitée : " + nombre(croisiere, 0) + " pas/s atteints en " + nombre(atteint / 1000.0)
                     + " ms (théorie " + nombre(rampeMin / 1000.0) + " ms)");
    }
    verifierMixage("croisière");
}

void test_mouvement_rapide()
{
    titre("Mouvement rapide : flèche gauche, la page demande 2 500 pas/s");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const uint64_t debut = fake::nowUs;
    tourner(800, [] { trameFlechesVitesse(KEY_LEFT_BIT, 200); });
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(200);
    // Il faut (2 500² - 250²) / (2 x 4 000) ≈ 773 pas pour atteindre 2 500 pas/s, et autant
    // pour freiner : avec un pan limité trop court, la tourelle freine avant d'y arriver.
    // Vitesse visée : 2 500 pas/s, ou le plafond AXIS_MAX_SPEED_STEPS_PER_S du bloc 5 s'il est plus bas.
    const double rapide = attendue(2500.0);
    const double accelerer = (rapide * rapide - START_SPEED_STEPS_PER_S * START_SPEED_STEPS_PER_S)
                             / (2.0 * ACCELERATION_STEPS_PER_S2);
    if (axes[1].wraps || homeSteps(axes[1]) - axes[1].minPosition > 2.0 * accelerer + 300.0) {
        const double v = vitesseMesuree(1, debut + 600000, debut + 790000);
        verifier(std::fabs(v - rapide) <= rapide * 0.025, "vitesse " + nombre(rapide, 0) + " pas/s atteinte"
                     + (rapide < 2500.0 ? " (plafond du bloc 5)" : "") + " (mesuré : " + nombre(v) + ")");
    } else {
        verifier(extremes[1][0] >= axes[1].minPosition,
                 "pan limité : course trop courte pour cette vitesse, la tourelle freine sans dépasser la limite");
    }
    verifier(vitesseMaxMesuree(1) <= rapide * 1.02, "jamais au-dessus de " + nombre(rapide, 0) + " pas/s (max : " + nombre(vitesseMaxMesuree(1)) + ")");
    verifier(axes[1].position < 0, "le pan a tourné vers la gauche (" + std::to_string(axes[1].position) + " pas)");
    verifierMixage("rapide");
}

// ---------------------------------------------------------------------------------------
// 3. Arrêts
// ---------------------------------------------------------------------------------------

void test_arret_au_relachement()
{
    titre("Arrêt au relâchement de la flèche");
    ramenerAuRepos();
    tourner(600, [] { trameFlechesVitesse(KEY_RIGHT_BIT, 1000); });
    const int32_t auRelachement = axes[1].position;
    const uint64_t t0 = fake::nowUs;
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    uint64_t arret = 0;
    for (int k = 0; k < 2000 && arret == 0; ++k) {
        tourner(1);
        if (axes[1].direction == Direction::Stopped) {
            arret = fake::nowUs - t0;
        }
    }
    const int32_t glissement = axes[1].position - auRelachement;
    verifier(arret > 0 && arret <= 20000, "arrêt en " + nombre(arret / 1000.0) + " ms (≤ 20 ms)");
    verifier(glissement <= 5, "glissement après relâchement : " + std::to_string(glissement) + " pas (≤ 5)");
    const int32_t fige = axes[1].position;
    tourner(500);
    verifier(axes[1].position == fige, "plus aucun pas ensuite");
}

void test_perte_de_liaison()
{
    titre("Arrêt si la liaison avec la page coupe (flèche tenue, plus aucune trame)");
    ramenerAuRepos();
    tourner(500, [] { trameFlechesVitesse(KEY_RIGHT_BIT, 1000); });
    const int32_t avant = axes[1].position;
    // Plus de trame : au bout de CONTROL_TIMEOUT_MS, l'ESP32 considère la flèche relâchée.
    tourner(CONTROL_TIMEOUT_MS + 100);
    const int32_t apres = axes[1].position;
    tourner(500);
    verifier(axes[1].position == apres && immobile(), "la tourelle s'est arrêtée seule");
    const int32_t maxi = static_cast<int32_t>(500.0 * (CONTROL_TIMEOUT_MS + 100) / 1000.0) + 5;
    verifier(apres - avant <= maxi, "pas faits après la coupure : " + std::to_string(apres - avant) + " (≤ "
                                        + std::to_string(maxi) + ", soit au plus le délai de "
                                        + std::to_string(CONTROL_TIMEOUT_MS) + " ms)");
}

void test_deux_fleches_opposees()
{
    titre("Deux flèches opposées tenues ensemble : pas de mouvement");
    ramenerAuRepos();
    const int avant = impulsionsTotales;
    tourner(500, [] { trameFleches(KEY_LEFT_BIT | KEY_RIGHT_BIT); });
    verifier(impulsionsTotales == avant, "gauche + droite : aucune impulsion");
}

// ---------------------------------------------------------------------------------------
// 4. Déplacements par clic (consigne de position)
// ---------------------------------------------------------------------------------------

void test_clic_arrivee_exacte()
{
    titre("Clic : arrivée exacte, sans dépassement");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const int32_t tilt = stopPositionFor(axes[0], 80), pan = stopPositionFor(axes[1], 400 * signeVersLaPlace());
    tourner(etire(3000), [pan] { trameAller(80, pan, 1000); });
    verifier(axes[0].position == tilt && axes[1].position == pan,
             "arrivée sur tilt " + std::to_string(tilt) + ", pan " + std::to_string(pan) + " (lu : "
                 + std::to_string(axes[0].position) + ", " + std::to_string(axes[1].position) + ")");
    verifier(extremes[0][1] <= tilt && (pan > 0 ? extremes[1][1] <= pan : extremes[1][0] >= pan),
             "jamais au-delà de la consigne pendant le trajet");
    verifier(immobile(), "à l'arrêt sur la consigne");
    verifierMixage("clic");
}

void test_clic_lent_duree()
{
    titre("Clic lent : 200 pas à 100 pas/s durent 2 s");
    ramenerAuRepos();
    remiseAZeroExtremes();
    const uint64_t debut = fake::nowUs;
    uint64_t arrivee = 0;
    for (int k = 0; k < 40 && arrivee == 0; ++k) {
        tourner(100, [] { trameAller(homeSteps(axes[0]), 200 * signeVersLaPlace(), 5000); });
        if (axes[1].position == 200 * signeVersLaPlace() && immobile()) {
            arrivee = fake::nowUs - debut;
        }
    }
    verifier(axes[1].position == 200 * signeVersLaPlace(), "arrivé à 200 pas du repos");
    verifier(arrivee >= 1900000 && arrivee <= 2200000, "durée " + nombre(arrivee / 1e6, 2) + " s (≈ 2 s)");
}

void test_clic_aller_retour()
{
    titre("Clic aller-retour : les moteurs reviennent exactement à leur point de départ");
    ramenerAuRepos();
    const int32_t a0 = sondes[0].pas, b0 = sondes[1].pas;
    tourner(etire(3000), [] { trameAller(stopPositionFor(axes[0], 120), -700, 400); });
    tourner(etire(3000), [] { trameAller(homeSteps(axes[0]), homeSteps(axes[1]), 400); });
    verifier(sondes[0].pas == a0 && sondes[1].pas == b0,
             "moteur A : " + std::to_string(sondes[0].pas - a0) + " pas nets, moteur B : "
                 + std::to_string(sondes[1].pas - b0) + " pas nets (0 attendu)");
    verifierMixage("aller-retour");
}

void test_clic_passage_bout_de_tour()
{
    titre("Clic par le bout du tour (pan sans fin)");
    if (!axes[1].wraps) {
        verifier(true, "sans objet : PAN_LIMITED = true dans le bloc 2");
        return;
    }
    ramenerAuRepos();
    static const int32_t depart = panStepsForDegrees(321.0f);
    tourner(etirePan(5000), [] { trameAller(homeSteps(axes[0]), depart, 400); });
    const int64_t parcoursAvant = parcours[1];
    // La tourelle est à 321°. Pour viser 39°, la page demande le compteur le plus
    // proche, +182 pas (yawStepsToward). Le plus court est de continuer vers la droite :
    // 180 pas jusqu'au bout du tour (le compteur repart de 0), puis 182 pas, soit 362 pas
    // au lieu de 1318 en revenant vers la gauche.
    const int32_t cible = tracking::yawStepsToward(39.0f, axes[1].position, rigGeometry());
    verifier(cible == panStepsForDegrees(39.0f), "consigne de la page pour 39° : " + std::to_string(cible) + " pas");
    tourner(etirePan(5000), [cible] { trameAller(homeSteps(axes[0]), cible, 400); });
    verifier(axes[1].position == cible, "compteur de pan à " + std::to_string(cible) + " (lu : "
                                            + std::to_string(axes[1].position) + ")");
    verifier(parcours[1] - parcoursAvant == (PAN_TURN_CW_STEPS - depart) + cible,
             "la tourelle a continué vers la droite par le bout du tour : "
                 + std::to_string(parcours[1] - parcoursAvant) + " pas parcourus");
    verifierMixage("bout de tour");
}

// ---------------------------------------------------------------------------------------
// 5. Butées et limites de déplacement
// ---------------------------------------------------------------------------------------

void test_butees_tilt()
{
    titre("Butées du tilt avec les flèches");
    ramenerAuRepos();
    remiseAZeroExtremes();
    tourner(etireTilt(2500), [] { trameFlechesVitesse(KEY_UP_BIT, 1000); });
    verifier(axes[0].position == axes[0].maxPosition, "flèche haut tenue : arrêt pile sur la limite haute ("
                                                         + std::to_string(axes[0].maxPosition) + ")");
    tourner(etireTilt(2500), [] { trameFlechesVitesse(KEY_DOWN_BIT, 1000); });
    verifier(axes[0].position == axes[0].minPosition, "flèche bas tenue : arrêt pile sur la limite basse ("
                                                          + std::to_string(axes[0].minPosition) + ")");
    verifier(extremes[0][0] >= axes[0].minPosition && extremes[0][1] <= axes[0].maxPosition,
             "jamais hors des limites pendant les mouvements");
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(300);
    verifierMixage("butées");
}

// Change les limites le temps d'un test, comme si on les avait modifiées dans le bloc 2.
struct LimitesTemporaires {
    Axis sauvegarde[2];
    LimitesTemporaires() { sauvegarde[0] = axes[0]; sauvegarde[1] = axes[1]; }
    ~LimitesTemporaires()
    {
        for (int i = 0; i < 2; ++i) {
            axes[i].wraps = sauvegarde[i].wraps;
            axes[i].minPosition = sauvegarde[i].minPosition;
            axes[i].maxPosition = sauvegarde[i].maxPosition;
        }
    }
};

void test_limites_tilt_personnalisees()
{
    titre("Limites de tilt personnalisées : entre 20 et 100 pas");
    ramenerAuRepos();
    {
        LimitesTemporaires limites;
        axes[0].minPosition = 20;
        axes[0].maxPosition = 100;
        tourner(etire(2000), [] { trameFlechesVitesse(KEY_UP_BIT, 1000); });
        verifier(axes[0].position == 20 || axes[0].position == 100,
                 "départ hors limites (0 < 20) : la flèche haut ramène dans la zone ("
                     + std::to_string(axes[0].position) + ")");
        verifier(axes[0].position == 100, "flèche haut : arrêt sur 100");
        tourner(etire(2000), [] { trameAller(150, homeSteps(axes[1]), 1000); });
        verifier(axes[0].position == 100, "clic à 150 : ramené à la limite 100");
        tourner(etire(2000), [] { trameAller(0, homeSteps(axes[1]), 1000); });
        verifier(axes[0].position == 20, "clic à 0 : ramené à la limite 20");
        verifier(homeSteps(axes[0]) == 20, "position de repos du tilt = limite la plus proche de 0 (20)");
        tourner(etire(2000), [] { trameFlechesVitesse(KEY_DOWN_BIT, 1000); });
        verifier(axes[0].position == 20, "flèche bas : arrêt sur 20, jamais en dessous");
        envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
        tourner(300);
    }
    ramenerAuRepos();
    verifierMixage("limites de tilt");
}

void test_limites_pan()
{
    titre("Pan limité entre -170° et +170° (PAN_LIMITED = true)");
    ramenerAuRepos();
    {
        LimitesTemporaires limites;
        const int32_t gauche = panStepsForDegrees(-170.0f), droite = panStepsForDegrees(170.0f);
        axes[1].wraps = false;
        axes[1].minPosition = gauche;
        axes[1].maxPosition = droite;
        remiseAZeroExtremes();
        tourner(etirePan(4000), [] { trameFlechesVitesse(KEY_RIGHT_BIT, 1000); });
        verifier(axes[1].position == droite, "flèche droite : arrêt pile sur +170° (" + std::to_string(droite) + " pas)");
        // La page envoie le pan comme s'il était sans fin : 321°, soit -39°,
        // une direction autorisée. La tourelle doit y aller par l'intérieur des limites.
        static const int32_t clic = panStepsForDegrees(321.0f);
        tourner(etirePan(4000), [] { trameAller(homeSteps(axes[0]), clic, 1000); });
        verifier(axes[1].position == panStepsForDegrees(tracking::yawDegreesFromSteps(clic, rigGeometry()) - 360.0f),
                 "clic à " + std::to_string(clic) + " pas (321° = -39°) : va à -39° par l'intérieur, pas en butée ("
                     + std::to_string(axes[1].position) + " pas)");
        verifier(extremes[1][1] <= droite, "  sans dépasser la limite droite");
        // Clic dans la zone interdite (175°) : arrêt sur la limite la plus proche, +170°.
        tourner(etirePan(4000), [] { trameAller(homeSteps(axes[0]), panStepsForDegrees(175.0f), 1000); });
        verifier(axes[1].position == droite, "clic à 175° (zone interdite) : arrêt sur la limite droite");
        tourner(etirePan(5000), [] { trameFlechesVitesse(KEY_LEFT_BIT, 1000); });
        verifier(axes[1].position == gauche, "flèche gauche : arrêt pile sur -170° (" + std::to_string(gauche) + " pas)");
        verifier(extremes[1][0] >= gauche && extremes[1][1] <= droite, "jamais hors des limites");
        envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
        tourner(300);
        // Visée du suivi auto (PAN_LIMIT_MIN_DEG / MAX_DEG du bloc 2, -170° / +170° par défaut).
        if (PAN_LIMIT_MIN_DEG == -170.0f && PAN_LIMIT_MAX_DEG == 170.0f) {
            verifier(yawAimSteps(90.0f) == panStepsForDegrees(90.0f), "suivi : une cible à 90° est visée à 90°");
            verifier(yawAimSteps(175.0f) == droite, "suivi : une cible à 175° (zone interdite) est visée sur +170°");
            verifier(yawAimSteps(-178.0f) == gauche, "suivi : une cible à -178° est visée sur -170°, la limite la plus proche");
        }
    }
    ramenerAuRepos();
    verifierMixage("limites de pan");
}

// ---------------------------------------------------------------------------------------
// 6. Suivi automatique
// ---------------------------------------------------------------------------------------

void test_suivi_cible_immobile()
{
    titre("Suivi auto : cible immobile à pan 20°, tilt 15°");
    ramenerAuRepos();
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    const tracking::Direction cible{20.0f, 15.0f};
    tourner(3000, [&] { detecterCible(cible); });
    const double ecart = ecartDeg(directionCamera(), cible);
    verifier(autoTracking.state == AutoState::Tracking, "état T (suit la cible)");
    verifier(ecart <= 0.6, "caméra sur la cible à " + nombre(ecart, 2) + "° près (≤ 0,6°, environ 1 pas)");
    const int avant = impulsionsTotales;
    tourner(1000, [&] { detecterCible(cible); });
    verifier(impulsionsTotales - avant <= 4, "puis immobile : " + std::to_string(impulsionsTotales - avant)
                                                 + " impulsion(s) en 1 s (≤ 4)");
    verifierMixage("cible immobile");
}

void test_suivi_cible_lente()
{
    titre("Suivi auto : cible lente, 5°/s en pan");
    // La cible part de la direction actuelle (suite du test précédent).
    const uint64_t depart = fake::nowUs;
    auto cibleA = [depart] {
        const float s = static_cast<float>((fake::nowUs - depart) / 1e6);
        return tracking::Direction{20.0f + 5.0f * s, 15.0f};
    };
    double ecartMax = 0.0;
    for (int k = 0; k < 40; ++k) {
        tourner(100, [&] { detecterCible(cibleA()); });
        if (k >= 10) {
            ecartMax = std::max(ecartMax, ecartDeg(directionCamera(), cibleA()));
        }
    }
    verifier(autoTracking.state == AutoState::Tracking, "toujours en suivi");
    verifier(ecartMax <= 1.5, "écart maximal après 1 s : " + nombre(ecartMax, 2) + "° (≤ 1,5°)");
    verifierMixage("cible lente");
}

void test_suivi_fausse_detection()
{
    titre("Suivi auto : une fausse détection isolée est ignorée");
    const tracking::Direction cible = directionCamera();
    tourner(1500, [&] { detecterCible(cible); });
    const tracking::Direction avant = directionCamera();
    ligneJetson("T 0.05 0.90\n"); // un faux positif dans le coin de l'image
    double ecartMax = 0.0;
    for (int k = 0; k < 5; ++k) {
        tourner(100, [&] { detecterCible(cible); });
        ecartMax = std::max(ecartMax, ecartDeg(directionCamera(), avant));
    }
    verifier(ecartMax <= 1.0, "la tourelle n'a pas sauté (écart max " + nombre(ecartMax, 2) + "°)");
}

void test_suivi_ligne_N_et_retour()
{
    titre("Suivi auto : cible perdue, continuation puis retour au repos");
    ligneJetson("N\n");
    tourner(50);
    verifier(autoTracking.state == AutoState::Coasting, "ligne « N » : état C (continue sur sa lancée)");
    tourner(COAST_MS + 100);
    verifier(autoTracking.state == AutoState::Returning, "après " + std::to_string(COAST_MS) + " ms : état R (retour)");
    for (int k = 0; k < 100 && autoTracking.state != AutoState::Idle; ++k) {
        tourner(100);
    }
    verifier(autoTracking.state == AutoState::Idle, "état I (en attente) une fois revenue");
    verifier(axes[0].position == homeSteps(axes[0]) && axes[1].position == homeSteps(axes[1]),
             "revenue au repos (horizon, pan 0)");
    verifierMixage("retour au repos");
}

void test_suivi_coupe_par_une_fleche()
{
    titre("Suivi auto coupé par une flèche");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    const tracking::Direction cible{-15.0f, 10.0f};
    tourner(1000, [&] { detecterCible(cible); });
    verifier(autoTracking.state == AutoState::Tracking, "en suivi avant la flèche");
    const int32_t pan = axes[1].position;
    tourner(500, [&] {
        detecterCible(cible);
        trameFlechesVitesse(KEY_RIGHT_BIT, 1000);
    });
    verifier(autoTracking.state == AutoState::Disabled, "la flèche coupe le suivi (état D)");
    verifier(axes[1].position > pan, "la tourelle obéit à la flèche, pas à la cible");
    envoyer({CONTROL_FRAME_START, CONTROL_STATE_PREFIX});
    tourner(300);
}

void test_priorite_cible_virtuelle()
{
    titre("La cible virtuelle de la page a priorité sur la Jetson");
    ramenerAuRepos();
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    // La page envoie « pas de cible » (F1) ; la Jetson envoie une cible au même moment.
    tourner(800, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON}); // l'hôte reste présent
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE});
        ligneJetson("T 0.80 0.30\n");
    });
    verifier(autoTracking.state != AutoState::Tracking, "les lignes de la Jetson sont ignorées");
    // L'hôte USB reste là (il renvoie « suivi actif ») mais n'envoie plus de cible.
    tourner(VIRTUAL_TARGET_PRIORITY_MS + 200, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        ligneJetson("T 0.60 0.45\n");
    });
    verifier(autoTracking.state == AutoState::Tracking,
             "après " + std::to_string(VIRTUAL_TARGET_PRIORITY_MS) + " ms sans la page, la Jetson reprend la main");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    ramenerAuRepos();
}

// ---------------------------------------------------------------------------------------
// 7. Signaux envoyés aux drivers, sur l'ensemble des tests
// ---------------------------------------------------------------------------------------

void test_signaux_drivers()
{
    titre("Signaux STEP / DIR / ENABLE sur l'ensemble des tests");
    for (int m = 0; m < 2; ++m) {
        const std::string nom = std::string("moteur ") + char('A' + m);
        verifier(sondes[m].pasDriverCoupe == 0, nom + " : jamais de pas avec le driver coupé");
        verifier(sondes[m].impulsionMinUs >= STEP_PULSE_US, nom + " : impulsions d'au moins " + std::to_string(STEP_PULSE_US)
                                                                + " µs (" + std::to_string(sondes[m].impulsionMinUs) + ")");
        verifier(sondes[m].periodeMinUs >= MIN_STEP_PERIOD_US,
                 nom + " : au moins " + std::to_string(MIN_STEP_PERIOD_US) + " µs entre deux pas ("
                     + std::to_string(sondes[m].periodeMinUs) + ")");
        verifier(sondes[m].attenteDirMinUs >= DIRECTION_SETUP_US,
                 nom + " : DIR posé au moins " + std::to_string(DIRECTION_SETUP_US) + " µs avant un pas ("
                     + std::to_string(sondes[m].attenteDirMinUs) + ")");
    }
    verifierMixage("bilan");
}

} // namespace

// G.I.L.S renvoie « suivi actif » (0xFF 0xE1) avec chaque commande, toutes les 50 ms : cela ne
// doit pas remettre le suivi à zéro (filtre de Kalman compris).
void test_suivi_actif_renvoye()
{
    titre("Suivi actif renvoyé toutes les 50 ms : le suivi continue");
    ramenerAuRepos();
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    // Cible un peu à droite du centre (x = 0,6), au milieu en hauteur, avec « suivi actif » à chaque fois.
    tourner(1000, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    });
    verifier(autoTracking.state == AutoState::Tracking, "cible suivie malgré les « suivi actif » répétés");
    verifier(axes[1].position != homeSteps(axes[1]), "la tourelle a tourné vers la cible");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    tourner(300);
    verifier(autoTracking.state == AutoState::Disabled, "« suivi coupé » le coupe bien");
    ramenerAuRepos();
    verifierMixage("suivi actif renvoyé");
}

// Les cibles arrivent par USB (G.I.L.S) et l'hôte USB se tait (serveur arrêté, câble débranché) :
// le suivi s'arrête au bout de CONTROL_TIMEOUT_MS, comme un mouvement manuel sans trame.
void test_suivi_usb_liaison_perdue()
{
    titre("Cibles par USB, liaison perdue : le suivi s'arrête");
    ramenerAuRepos();
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    tourner(1000, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    });
    verifier(autoTracking.state == AutoState::Tracking, "cible suivie tant que la liaison vit");
    tourner(CONTROL_TIMEOUT_MS + 50); // plus aucune trame
    verifier(autoTracking.state == AutoState::Disabled, "suivi coupé après " + std::to_string(CONTROL_TIMEOUT_MS) + " ms de silence");
    tourner(400); // freinage
    const int avant = impulsionsTotales;
    tourner(1000);
    verifier(impulsionsTotales == avant, "plus aucun pas ensuite (pas de retour au repos tout seul)");
    tourner(400, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
    });
    verifier(autoTracking.state == AutoState::Disabled && impulsionsTotales == avant,
             "les anciens E1 et les nouvelles cibles ne réarment pas après la coupure");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    tourner(500, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
    });
    verifier(autoTracking.state == AutoState::Tracking, "E0 puis E1 autorisent un nouveau suivi");
    // Des mesures et une commande de vitesse invalide ne remplacent pas le battement.
    tourner(CONTROL_TIMEOUT_MS + 100, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
        envoyer({CONTROL_FRAME_START, CONTROL_TIMING_PREFIX, 0, 0});
    });
    verifier(autoTracking.state == AutoState::Disabled, "mesures seules / délai invalide : arrêt de sécurité");
    ramenerAuRepos();
    verifierMixage("liaison USB perdue");
}

void test_suivi_usb_cible_perdue()
{
    titre("Cible USB perdue, commandes présentes : prédiction puis retour au repos");
    ramenerAuRepos();
    tourner(500, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, 0x4C, 0x66, 0x3F, 0x7F});
    });
    auto sansCible = [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
        trameFlechesVitesse(0, MAX_HALF_PERIOD_US);
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE});
    };
    tourner(50, sansCible);
    verifier(autoTracking.state == AutoState::Coasting, "F1 conserve la prédiction (C)");
    tourner(COAST_MS, sansCible);
    verifier(autoTracking.state == AutoState::Returning, "commandes présentes : retour (R), pas arrêt de sécurité");
    for (int k = 0; k < 100 && autoTracking.state != AutoState::Idle; ++k) {
        tourner(100, sansCible);
    }
    verifier(autoTracking.state == AutoState::Idle && axes[0].position == homeSteps(axes[0])
                 && axes[1].position == homeSteps(axes[1]), "repos atteint (I)");
    verifier(Serial.output.find(" G1 " + std::to_string(bootId) + "\n") != std::string::npos,
             "la télémétrie identifie le protocole et le démarrage");
    ramenerAuRepos();
    verifierMixage("cible USB perdue");
}

// « Zéro ici » de l'interface G.I.L.S (0xFF 0xC0) : la position actuelle devient horizon et
// pan 0, sans que les moteurs bougent.
void test_zero_ici()
{
    titre("Zéro ici : la position actuelle devient 0 / 0, sans bouger");
    ramenerAuRepos();
    const int32_t pan = panStepsForDegrees(30.0f);
    tourner(etirePan(4000), [pan] { trameAller(homeSteps(axes[0]), pan, 1000); });
    verifier(axes[1].position == pan, "pan à 30° avant le zéro (" + std::to_string(axes[1].position) + " pas)");
    const int avant = impulsionsTotales;
    const int64_t parcoursAvant[2] = {parcours[0], parcours[1]};
    envoyer({CONTROL_FRAME_START, CONTROL_ZERO});
    tourner(300);
    // Le saut des compteurs vers 0 n'est pas un pas (suivrePas() le prendrait pour un bout de
    // tour) : aucune impulsion n'est partie, le parcours des axes est inchangé.
    parcours[0] = parcoursAvant[0];
    parcours[1] = parcoursAvant[1];
    verifier(axes[0].position == 0 && axes[1].position == 0, "compteurs remis à 0 (lu : "
                 + std::to_string(axes[0].position) + ", " + std::to_string(axes[1].position) + ")");
    verifier(impulsionsTotales == avant, "aucune impulsion : la tourelle n'a pas bougé");
    const size_t ligne = Serial.output.rfind("P ");
    verifier(ligne != std::string::npos && Serial.output.compare(ligne, 5, "P 0 0") == 0, "l'interface reçoit « P 0 0 … »");
    verifierMixage("zéro ici");
}

int main()
{
    fake::onWrite = compterImpulsions;
    setup();

    // 1. Immobilité
    test_immobile_a_la_mise_sous_tension();
    test_usb_apres_demarrage();
    test_immobile_sans_ordre();
    test_immobile_trames_invalides();
    // 2. Mouvements de base
    test_lent_pan();
    test_lent_tilt();
    test_vitesse_de_croisiere();
    test_mouvement_rapide();
    // 3. Arrêts
    test_arret_au_relachement();
    test_perte_de_liaison();
    test_deux_fleches_opposees();
    // 4. Clics
    test_clic_arrivee_exacte();
    test_clic_lent_duree();
    test_clic_aller_retour();
    test_clic_passage_bout_de_tour();
    // 5. Butées et limites
    test_butees_tilt();
    test_limites_tilt_personnalisees();
    test_limites_pan();
    // 6. Suivi automatique
    test_suivi_cible_immobile();
    test_suivi_cible_lente();
    test_suivi_fausse_detection();
    test_suivi_ligne_N_et_retour();
    test_suivi_coupe_par_une_fleche();
    test_priorite_cible_virtuelle();
    test_suivi_actif_renvoye();
    test_suivi_usb_liaison_perdue();
    test_suivi_usb_cible_perdue();
    test_zero_ici();
    // 7. Drivers
    test_signaux_drivers();

    if (echecs == 0) {
        std::printf("\nTOUS LES TESTS PASSENT (%d vérifications)\n", verifications);
    } else {
        std::printf("\n%d ÉCHEC(S) sur %d vérifications\n", echecs, verifications);
    }
    return echecs == 0 ? 0 : 1;
}
