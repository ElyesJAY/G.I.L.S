// Simulateur d'ESP32 pour Linux et macOS : le vrai firmware (src/main.cpp) tourne en temps
// réel sur le PC et parle sur un pseudo-port série, comme l'ESP32 sur son câble USB.
// Il sert à essayer l'interface web de G.I.L.S sans tourelle.
//
//   c++ -std=c++17 -O2 -I test/host/fake_arduino -I include test/host/simulateur_esp32.cpp -o build/simulateur_esp32
//   build/simulateur_esp32          -> affiche le port à utiliser, ex. /dev/pts/3
//   python3 web_ui/run_web_ui.py --turret-port /dev/pts/3
//
// Pas de version Windows (Windows n'a pas de pseudo-ports série).
#include "../../src/main.cpp"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t continuer = 1;
void arreter(int) { continuer = 0; }
} // namespace

int main()
{
    const int maitre = posix_openpt(O_RDWR | O_NOCTTY);
    if (maitre < 0 || grantpt(maitre) != 0 || unlockpt(maitre) != 0) {
        std::perror("pseudo-terminal");
        return 1;
    }
    fcntl(maitre, F_SETFL, fcntl(maitre, F_GETFL) | O_NONBLOCK);
    // Garde le côté esclave ouvert : sans lecteur, le maître renverrait des erreurs.
    const int esclave = open(ptsname(maitre), O_RDWR | O_NOCTTY);
    std::printf("ESP32 simulé sur %s (Ctrl+C pour arrêter)\n", ptsname(maitre));
    std::fflush(stdout);
    std::signal(SIGINT, arreter);
    std::signal(SIGTERM, arreter);

    const auto debut = std::chrono::steady_clock::now();
    auto horloge = [&] {
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - debut).count());
    };
    setup();
    while (continuer) {
        const uint64_t reel = horloge();
        if (fake::nowUs < reel) {
            fake::nowUs = reel;
        } else if (fake::nowUs > reel) {
            std::this_thread::sleep_for(std::chrono::microseconds(fake::nowUs - reel)); // delay() du firmware
        }
        uint8_t recu[256];
        const ssize_t n = read(maitre, recu, sizeof(recu));
        for (ssize_t i = 0; i < n; ++i) {
            Serial.input.push_back(recu[i]);
        }
        loop();
        if (!Serial.output.empty()) {
            const ssize_t ecrit = write(maitre, Serial.output.data(), Serial.output.size());
            if (ecrit > 0) {
                Serial.output.erase(0, static_cast<size_t>(ecrit));
            }
        }
    }
    close(esclave);
    close(maitre);
    return 0;
}
