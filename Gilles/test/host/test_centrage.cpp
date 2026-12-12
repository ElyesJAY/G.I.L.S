// Tests du mode « centrage simple » (GILS_SIMPLE_CENTERING = 1) : le vrai firmware tourne sur
// le PC, temps et broches simulés, les cibles arrivent par USB comme depuis G.I.L.S.
//   c++ -std=c++17 -O2 -I test/host/fake_arduino -I include test/host/test_centrage.cpp -o build/test_centrage
#define GILS_SIMPLE_CENTERING 1
#include "../../src/main.cpp"

#include <cmath>
#include <cstdio>
#include <functional>
#include <random>
#include <string>

namespace {

int echecs = 0, verifications = 0;

void verifier(bool condition, const std::string& quoi)
{
    ++verifications;
    std::printf("  %s %s\n", condition ? "ok    " : "ÉCHEC ", quoi.c_str());
    echecs += condition ? 0 : 1;
}

void titre(const char* nom) { std::printf("\n== %s ==\n", nom); }

std::string nombre(double v, int d = 2)
{
    char t[32];
    std::snprintf(t, sizeof(t), "%.*f", d, v);
    return t;
}

void envoyer(std::initializer_list<uint8_t> octets)
{
    for (const uint8_t b : octets) {
        Serial.input.push_back(b);
    }
}

// Ce que G.I.L.S envoie à chaque image en mode auto : suivi actif + commande sans touche.
void battement()
{
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_ON});
    envoyer({CONTROL_FRAME_START, CONTROL_TIMING_PREFIX, (MAX_HALF_PERIOD_US >> 7) & 0x7F, MAX_HALF_PERIOD_US & 0x7F});
}

// La cible vue par la caméra au moment de la prise de vue (il y a VIRTUAL_TARGET_LATENCY_MS),
// envoyée en F0 ; F1 si elle est hors de l'image. bruitDeg : tremblement de la boîte YOLO.
// Cible mobile : passer sa position à l'instant de la prise de vue, pas sa position actuelle.
std::mt19937 hasard(42);
void envoyerCible(tracking::Direction cible, float bruitDeg = 0.0f, uint32_t latenceMs = VIRTUAL_TARGET_LATENCY_MS)
{
    std::normal_distribution<float> bruit(0.0f, bruitDeg);
    if (bruitDeg > 0.0f) {
        cible.yawDegrees += bruit(hasard);
        cible.pitchDegrees += bruit(hasard);
    }
    float x = 0.0f, y = 0.0f;
    const tracking::Direction pose = autoTracking.poses.at(millis() - latenceMs);
    if (!tracking::imagePointOf(cible, pose, cameraModel(), x, y) || x < 0.0f || x > 1.0f || y < 0.0f || y > 1.0f) {
        envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE});
        return;
    }
    const auto vx = static_cast<uint32_t>(std::lround(x * VISION_SCALE));
    const auto vy = static_cast<uint32_t>(std::lround(y * VISION_SCALE));
    envoyer({CONTROL_FRAME_START, CONTROL_VISION_TARGET, static_cast<uint8_t>(vx >> 7), static_cast<uint8_t>(vx & 0x7F),
             static_cast<uint8_t>(vy >> 7), static_cast<uint8_t>(vy & 0x7F)});
}

// Pas de chaque axe : nombre, changements de sens, plus long arrêt pendant un mouvement.
struct Releve {
    int pas[2] = {0, 0};
    int changementsDeSens[2] = {0, 0};
    int dernierSens[2] = {0, 0};
    int32_t precedent[2] = {0, 0};
};
Releve releve;

void relever()
{
    for (int i = 0; i < 2; ++i) {
        int32_t delta = axes[i].position - releve.precedent[i];
        if (delta == 0) {
            continue;
        }
        if (delta > 1 || delta < -1) {
            delta = releve.precedent[i] > 0 ? 1 : -1; // remise à 0 du compteur de pan
        }
        ++releve.pas[i];
        if (releve.dernierSens[i] != 0 && delta != releve.dernierSens[i]) {
            ++releve.changementsDeSens[i];
        }
        releve.dernierSens[i] = delta;
        releve.precedent[i] = axes[i].position;
    }
}

// Fait tourner le firmware ; parImage() est appelé à 30 images/s, comme G.I.L.S.
void tourner(uint32_t dureeMs, const std::function<void()>& parImage = nullptr)
{
    const uint64_t fin = fake::nowUs + dureeMs * 1000ULL;
    uint64_t prochaine = fake::nowUs;
    while (fake::nowUs < fin) {
        if (parImage && fake::nowUs >= prochaine) {
            parImage();
            prochaine += 33333;
        }
        loop();
        relever();
        fake::nowUs += 3;
    }
}

void remettreAZero() { releve = Releve{}; releve.precedent[0] = axes[0].position; releve.precedent[1] = axes[1].position; }

double ecart(tracking::Direction a, tracking::Direction b)
{
    return std::hypot(tracking::wrap180(a.yawDegrees - b.yawDegrees), a.pitchDegrees - b.pitchDegrees);
}

// ---------------------------------------------------------------------------------------
void test_armement()
{
    titre("Armement : E0 puis suivi actif");
    tourner(200, [] {
        envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
        envoyer({CONTROL_FRAME_START, CONTROL_TIMING_PREFIX, (MAX_HALF_PERIOD_US >> 7) & 0x7F, MAX_HALF_PERIOD_US & 0x7F});
    });
    tourner(200, battement);
    verifier(autoTracking.enabled && autoTracking.state == AutoState::Idle, "suivi actif, en attente de cible (I)");
}

void test_cible_immobile()
{
    titre("Cible immobile à pan 20°, tilt 10° : centrage sans dépassement ni tremblement");
    const tracking::Direction cible{20.0f, 10.0f};
    remettreAZero();
    tourner(4000, [&] { battement(); envoyerCible(cible); });
    const tracking::Direction camera = cameraDirection();
    verifier(autoTracking.state == AutoState::Tracking, "état T (cible suivie)");
    verifier(std::fabs(tracking::wrap180(camera.yawDegrees - cible.yawDegrees)) <= CENTER_RESTART_DEG
                 && std::fabs(camera.pitchDegrees - cible.pitchDegrees) <= CENTER_RESTART_DEG,
             "cible centrée à " + nombre(ecart(camera, cible)) + "° (zone morte de " + nombre(CENTER_RESTART_DEG, 1) + "°)");
    verifier(releve.changementsDeSens[0] == 0 && releve.changementsDeSens[1] == 0,
             "aucun aller-retour pendant le centrage (changements de sens : tilt " + std::to_string(releve.changementsDeSens[0])
                 + ", pan " + std::to_string(releve.changementsDeSens[1]) + ")");

    remettreAZero();
    tourner(3000, [&] { battement(); envoyerCible(cible, 0.3f); }); // boîte YOLO qui tremble de ±0,3°
    verifier(releve.pas[0] + releve.pas[1] == 0,
             "détection bruitée (0,3°) : la tourelle ne bouge plus (" + std::to_string(releve.pas[0] + releve.pas[1]) + " pas en 3 s)");
}

void test_cible_mobile()
{
    titre("Cible mobile à 10°/s en pan : suivi continu, sans à-coups");
    const uint64_t depart = fake::nowUs;
    const tracking::Direction origine = cameraDirection();
    // Position de la cible decalageMs après maintenant ; la caméra la voit avec VIRTUAL_TARGET_LATENCY_MS de retard.
    auto cibleA = [&](int64_t decalageMs = 0) {
        const float s = static_cast<float>((static_cast<int64_t>(fake::nowUs - depart) + decalageMs * 1000) / 1e6);
        return tracking::Direction{origine.yawDegrees + 10.0f * s, origine.pitchDegrees};
    };
    const int64_t prise = -static_cast<int64_t>(VIRTUAL_TARGET_LATENCY_MS);
    tourner(1500, [&] { battement(); envoyerCible(cibleA(prise)); });
    remettreAZero();
    double ecartMax = 0.0;
    for (int k = 0; k < 20; ++k) {
        tourner(100, [&] { battement(); envoyerCible(cibleA(prise)); });
        ecartMax = std::max(ecartMax, ecart(cameraDirection(), cibleA()));
    }
    // Loi proportionnelle seule : retard permanent de 10 / CENTER_GAIN_PER_S ≈ 3,3° ; avec la
    // vitesse de la cible reprise (CENTER_FEEDFORWARD), la tourelle reste calée dessus.
    verifier(ecartMax <= 1.5, "écart avec la cible : " + nombre(ecartMax) + "° au plus (≤ 1,5°)");
    verifier(releve.changementsDeSens[1] == 0, "pan toujours dans le même sens (" + std::to_string(releve.changementsDeSens[1])
                                                     + " changement(s))");
    verifier(releve.pas[1] > 0, "le pan avance : " + std::to_string(releve.pas[1]) + " pas en 2 s");
}

void test_cible_rapide_calee()
{
    titre("Cible à 20°/s en pan et 5°/s en tilt : tourelle calée sur sa vitesse, sans retard permanent");
    const uint64_t depart = fake::nowUs;
    const tracking::Direction origine = cameraDirection();
    auto cibleA = [&](int64_t decalageMs = 0) {
        const float s = static_cast<float>((static_cast<int64_t>(fake::nowUs - depart) + decalageMs * 1000) / 1e6);
        return tracking::Direction{origine.yawDegrees + 20.0f * s, origine.pitchDegrees + 5.0f * s};
    };
    const int64_t prise = -static_cast<int64_t>(VIRTUAL_TARGET_LATENCY_MS); // image prise avec ce retard
    tourner(3000, [&] { battement(); envoyerCible(cibleA(prise)); }); // mise en vitesse
    remettreAZero();
    double ecartMax = 0.0;
    for (int k = 0; k < 20; ++k) {
        tourner(100, [&] { battement(); envoyerCible(cibleA(prise)); });
        ecartMax = std::max(ecartMax, ecart(cameraDirection(), cibleA()));
    }
    // Centrage proportionnel seul : retard permanent de 20 / CENTER_GAIN_PER_S ≈ 6,7°.
    verifier(ecartMax <= 1.5, "écart une fois calée : " + nombre(ecartMax) + "° au plus (≤ 1,5°)");
    verifier(releve.changementsDeSens[0] + releve.changementsDeSens[1] == 0, "aucun aller-retour");
    // Arrêt de la cible : la tourelle se pose sans osciller.
    const tracking::Direction arret = cibleA();
    tourner(3000, [&] { battement(); envoyerCible(arret); }); // immobile : même position à la prise de vue
    verifier(ecart(cameraDirection(), arret) <= CENTER_RESTART_DEG, "cible arrêtée : centrée à "
                 + nombre(ecart(cameraDirection(), arret)) + "°");
}

// La latence réglée n'est qu'une estimation : avec une latence réelle de 50 ou de 300 ms,
// le centrage en vitesse doit rester calé, sans osciller.
void test_latence_mal_reglee()
{
    for (const uint32_t latence : {50u, 300u}) {
        titre(("Latence réelle de " + std::to_string(latence) + " ms (réglée à " + std::to_string(VIRTUAL_TARGET_LATENCY_MS)
               + " ms), cible à 15°/s : suivi stable").c_str());
        const uint64_t depart = fake::nowUs;
        const tracking::Direction origine = cameraDirection();
        auto cibleA = [&](int64_t decalageMs = 0) {
            const float s = static_cast<float>((static_cast<int64_t>(fake::nowUs - depart) + decalageMs * 1000) / 1e6);
            return tracking::Direction{origine.yawDegrees + 15.0f * s, origine.pitchDegrees};
        };
        const int64_t prise = -static_cast<int64_t>(latence);
        tourner(3000, [&] { battement(); envoyerCible(cibleA(prise), 0.0f, latence); });
        remettreAZero();
        double ecartMax = 0.0;
        for (int k = 0; k < 30; ++k) {
            tourner(100, [&] { battement(); envoyerCible(cibleA(prise), 0.0f, latence); });
            ecartMax = std::max(ecartMax, ecart(cameraDirection(), cibleA()));
        }
        verifier(ecartMax <= 2.0, "écart : " + nombre(ecartMax) + "° au plus (≤ 2°)");
        verifier(releve.changementsDeSens[1] <= 2, "pas d'oscillation (changements de sens du pan : "
                                                       + std::to_string(releve.changementsDeSens[1]) + ")");
        const tracking::Direction arret = cibleA();
        tourner(2000, [&] { battement(); envoyerCible(arret, 0.0f, latence); });
    }
}

void test_images_manquees()
{
    titre("Une image sur trois sans détection : le suivi ne s'arrête pas");
    // Le test précédent laisse le pan lancé à 10°/s : on laisse d'abord la tourelle se poser.
    const tracking::Direction pose = cameraDirection();
    tourner(2000, [&] { battement(); envoyerCible(pose); });
    const tracking::Direction cible{cameraDirection().yawDegrees - 15.0f, 20.0f};
    int image = 0;
    remettreAZero();
    tourner(4000, [&] {
        battement();
        if (++image % 3 == 0) {
            envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE});
        } else {
            envoyerCible(cible);
        }
    });
    verifier(autoTracking.state == AutoState::Tracking, "toujours en suivi (T)");
    verifier(ecart(cameraDirection(), cible) <= 2.2, "cible atteinte à " + nombre(ecart(cameraDirection(), cible)) + "°");
    verifier(releve.changementsDeSens[0] + releve.changementsDeSens[1] == 0, "aucun aller-retour");
}

void test_cible_perdue()
{
    titre("Cible perdue : la tourelle s'arrête sur place, sans retour au repos");
    const tracking::Direction ici = cameraDirection();
    tourner(CENTER_HOLD_MS + 500, [] { battement(); envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE}); });
    verifier(autoTracking.state == AutoState::Idle, "état I après " + std::to_string(CENTER_HOLD_MS) + " ms sans détection");
    remettreAZero();
    tourner(1500, [] { battement(); envoyer({CONTROL_FRAME_START, CONTROL_VISION_NONE}); });
    verifier(releve.pas[0] + releve.pas[1] == 0, "immobile ensuite");
    verifier(ecart(cameraDirection(), ici) <= 2.0, "restée là où elle était (" + nombre(ecart(cameraDirection(), ici)) + "°)");
    verifier(axes[1].position != 0, "pas de retour au pan 0");
}

void test_liaison_perdue()
{
    titre("Liaison USB perdue pendant un suivi : arrêt de sécurité");
    const tracking::Direction cible{cameraDirection().yawDegrees + 30.0f, 10.0f};
    tourner(500, [&] { battement(); envoyerCible(cible); });
    verifier(axes[1].direction != Direction::Stopped, "en mouvement vers la cible");
    tourner(CONTROL_TIMEOUT_MS + 50); // plus aucune trame
    verifier(!autoTracking.enabled, "suivi coupé après " + std::to_string(CONTROL_TIMEOUT_MS) + " ms de silence");
    tourner(500);
    remettreAZero();
    tourner(1000);
    verifier(releve.pas[0] + releve.pas[1] == 0, "plus aucun pas");
}

void test_butee_tilt()
{
    titre("Cible sous l'horizon : le tilt s'arrête sur sa butée");
    envoyer({CONTROL_FRAME_START, CONTROL_AUTO_OFF});
    tourner(100, battement);
    const tracking::Direction cible{cameraDirection().yawDegrees, -5.0f};
    tourner(4000, [&] { battement(); envoyerCible(cible); });
    verifier(axes[0].position == axes[0].minPosition, "tilt sur sa butée basse (" + std::to_string(axes[0].position) + ")");
}

} // namespace

int main()
{
    setup();
    test_armement();
    test_cible_immobile();
    test_cible_mobile();
    test_cible_rapide_calee();
    test_latence_mal_reglee();
    test_images_manquees();
    test_cible_perdue();
    test_liaison_perdue();
    test_butee_tilt();
    if (echecs == 0) {
        std::printf("\nCENTRAGE : TOUS LES TESTS PASSENT (%d vérifications)\n", verifications);
    } else {
        std::printf("\nCENTRAGE : %d ÉCHEC(S) sur %d vérifications\n", echecs, verifications);
    }
    return echecs == 0 ? 0 : 1;
}
