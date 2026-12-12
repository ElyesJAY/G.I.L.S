#!/bin/sh
# Fait tourner le vrai firmware (src/main.cpp) sur le PC, derrière un pseudo-port série,
# pour essayer l'interface web sans tourelle (python3 web_ui/run_web_ui.py --turret-port /dev/pts/N). Le port à utiliser s'affiche au démarrage.
# Ctrl+C pour arrêter.
cd "$(dirname "$0")" || exit 1
CXX=${CXX:-c++}
mkdir -p build
$CXX -std=c++17 -O2 -I test/host/fake_arduino -I include test/host/simulateur_esp32.cpp -o build/simulateur_esp32 || exit 1
exec build/simulateur_esp32
