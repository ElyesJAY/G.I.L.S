#!/bin/sh
# Compile et lance les tests sur le PC (sans ESP32) :
#   - test_tracking     : include/tracking.h (suivi, filtre de Kalman)
#   - test_differential : include/differential.h (mixage du différentiel)
#   - test_ordres       : src/main.cpp complet, ordre par ordre (temps et broches simulés),
#                         avec le suivi Kalman (GILS_SIMPLE_CENTERING=0)
#   - test_centrage     : src/main.cpp en mode centrage simple (réglage par défaut)
# À relancer après chaque modification de src/main.cpp, avant de flasher.
cd "$(dirname "$0")" || exit 1
CXX=${CXX:-c++}
mkdir -p build
echo "Compilation avec $CXX…"
$CXX -std=c++17 -O2 -I include test/host/test_tracking.cpp -o build/test_tracking || exit 1
$CXX -std=c++17 -O2 -I include test/host/test_differential.cpp -o build/test_differential || exit 1
$CXX -std=c++17 -O2 -DGILS_SIMPLE_CENTERING=0 -I test/host/fake_arduino -I include test/host/test_ordres.cpp -o build/test_ordres || exit 1
$CXX -std=c++17 -O2 -I test/host/fake_arduino -I include test/host/test_centrage.cpp -o build/test_centrage || exit 1
echo
# Les deux premiers sont longs : on n'affiche que leur bilan, sauf en cas d'échec.
for t in test_tracking test_differential; do
    echo "=== $t ==="
    if build/$t > build/$t.txt; then tail -1 build/$t.txt; else cat build/$t.txt; exit 1; fi
done
echo "=== test_ordres ==="
build/test_ordres || exit 1
echo "=== test_centrage ==="
build/test_centrage
