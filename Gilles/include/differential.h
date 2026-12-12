// Differential drive of the turret: two motors, two axes (pitch, yaw), each motor moving
// a mix of both. Free of Arduino dependencies so it can be tested on a computer
// (see test/host/test_differential.cpp).
//
// The firmware still plans every movement per axis (acceleration, braking, travel limits,
// endless yaw), in "axis steps", exactly as with one motor per axis. Each axis step is then
// turned into motor steps by the mixing matrix:
//
//   motor steps = MIX x (pitch steps, yaw steps) / denominator
//
// The mixer accumulates exact integer sums, so non-integer ratios (denominator > 1) never
// drift, and the yaw counter resetting to 0 after a full turn does not move the motors.
#pragma once

#include <cstdint>

namespace differential {

constexpr int AXES = 2;   // 0 = pitch (tilt), 1 = yaw (pan)
constexpr int MOTORS = 2; // 0 = motor A, 1 = motor B

// n / d rounded to the nearest integer, halves away from zero (d > 0).
inline int32_t roundedDivision(int64_t n, int32_t d)
{
    return static_cast<int32_t>(n >= 0 ? (n + d / 2) / d : -((-n + d / 2) / d));
}

class Mixer {
public:
    // coefficients[motor][axis]: motor steps for one axis step, times denominator.
    Mixer(const int32_t (&coefficients)[MOTORS][AXES], int32_t denominator) : denominator_(denominator)
    {
        for (int m = 0; m < MOTORS; ++m) {
            for (int a = 0; a < AXES; ++a) {
                coefficients_[m][a] = coefficients[m][a];
            }
        }
    }

    // An axis moved by delta steps (+1 or -1). A counter reset (yaw wrap) is not a step.
    void addAxisSteps(int axis, int32_t delta)
    {
        for (int m = 0; m < MOTORS; ++m) {
            sums_[m] += static_cast<int64_t>(coefficients_[m][axis]) * delta;
        }
    }

    // Position the motor must reach, in its own step counter.
    int32_t motorTarget(int motor) const { return roundedDivision(sums_[motor], denominator_); }

private:
    int32_t coefficients_[MOTORS][AXES] = {};
    int32_t denominator_;
    int64_t sums_[MOTORS] = {};
};

// Inverse mixing, for tests and checks: axis steps from motor steps.
inline void axesFromMotors(const int32_t (&coefficients)[MOTORS][AXES], int32_t denominator,
                           const double (&motorSteps)[MOTORS], double (&axisSteps)[AXES])
{
    const double a = coefficients[0][0], b = coefficients[0][1];
    const double c = coefficients[1][0], d = coefficients[1][1];
    const double det = a * d - b * c;
    axisSteps[0] = denominator * (d * motorSteps[0] - b * motorSteps[1]) / det;
    axisSteps[1] = denominator * (-c * motorSteps[0] + a * motorSteps[1]) / det;
}

} // namespace differential
