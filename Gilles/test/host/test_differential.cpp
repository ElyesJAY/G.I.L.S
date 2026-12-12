// Host-side tests of include/differential.h (no ESP32 needed):
//   Linux/macOS : c++ -std=c++17 -O2 -I include test/host/test_differential.cpp -o /tmp/test_differential && /tmp/test_differential
//   Windows     : tester_hote.bat
#include "differential.h"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

using namespace differential;

namespace {

int failures = 0;

void check(bool condition, const std::string& what)
{
    std::printf("%s %s\n", condition ? "ok  " : "FAIL", what.c_str());
    if (!condition) {
        ++failures;
    }
}

void testRounding()
{
    check(roundedDivision(7, 2) == 4 && roundedDivision(-7, 2) == -4, "rounding: halves away from zero");
    check(roundedDivision(5, 3) == 2 && roundedDivision(-5, 3) == -2 && roundedDivision(4, 3) == 1
              && roundedDivision(-4, 3) == -1,
          "rounding: nearest integer, symmetric around 0");
}

// Random walks of both axes: the motor targets stay exactly the mix of the net axis steps,
// and moving back to the start brings every motor back to 0, whatever the ratios.
void testLayout(const char* name, const int32_t (&mix)[MOTORS][AXES], int32_t denominator)
{
    Mixer mixer(mix, denominator);
    std::mt19937 rng(42);
    int64_t net[AXES] = {0, 0};
    bool exact = true;
    for (int i = 0; i < 200000; ++i) {
        const int axis = static_cast<int>(rng() % AXES);
        const int32_t delta = (rng() % 2) ? 1 : -1;
        mixer.addAxisSteps(axis, delta);
        net[axis] += delta;
        for (int m = 0; m < MOTORS; ++m) {
            const double expected = std::round((static_cast<double>(mix[m][0]) * net[0] + mix[m][1] * net[1]) / denominator);
            exact &= std::fabs(mixer.motorTarget(m) - expected) <= 0.5;
        }
    }
    check(exact, std::string(name) + ": motor targets = mix of the axis steps, no drift");

    for (int axis = 0; axis < AXES; ++axis) {
        while (net[axis] != 0) {
            const int32_t delta = net[axis] > 0 ? -1 : 1;
            mixer.addAxisSteps(axis, delta);
            net[axis] += delta;
        }
    }
    check(mixer.motorTarget(0) == 0 && mixer.motorTarget(1) == 0, std::string(name) + ": back to 0 after returning");

    double motorSteps[MOTORS] = {0, 0}, axisSteps[AXES] = {0, 0};
    Mixer probe(mix, denominator);
    for (int i = 0; i < 120; ++i) probe.addAxisSteps(0, 1);
    for (int i = 0; i < 700; ++i) probe.addAxisSteps(1, -1);
    motorSteps[0] = probe.motorTarget(0);
    motorSteps[1] = probe.motorTarget(1);
    axesFromMotors(mix, denominator, motorSteps, axisSteps);
    check(std::fabs(axisSteps[0] - 120) < 1.0 && std::fabs(axisSteps[1] + 700) < 1.0,
          std::string(name) + ": inverse mix gives the axes back (" + std::to_string(axisSteps[0]) + ", "
              + std::to_string(axisSteps[1]) + ")");
}

} // namespace

int main()
{
    testRounding();
    const int32_t forkAndBevel[MOTORS][AXES] = {{1, 1}, {0, 1}};
    testLayout("fork + central bevel gear", forkAndBevel, 1);
    const int32_t twoBevels[MOTORS][AXES] = {{1, 1}, {-1, 1}};
    testLayout("two driven bevel gears", twoBevels, 1);
    const int32_t geared[MOTORS][AXES] = {{3, 3}, {0, 2}};
    testLayout("motor A geared 3:2", geared, 2);
    const int32_t odd[MOTORS][AXES] = {{5, 7}, {-2, 3}};
    testLayout("non-integer ratios", odd, 3);

    std::printf("%s (%d failures)\n", failures == 0 ? "ALL PASSED" : "FAILED", failures);
    return failures == 0 ? 0 : 1;
}
