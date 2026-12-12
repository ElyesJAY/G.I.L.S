// Host-side tests of include/tracking.h (no ESP32 needed):
//   Linux/macOS : c++ -std=c++17 -O2 -I include test/host/test_tracking.cpp -o /tmp/test_tracking && /tmp/test_tracking
//   Windows     : tester_hote.bat   (MSVC « cl » ou MinGW « g++ », voir README_WINDOWS.md)
#include "tracking.h"

#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace tracking;

namespace {

int failures = 0;

void check(bool condition, const char* what)
{
    std::printf("%s %s\n", condition ? "ok  " : "FAIL", what);
    if (!condition) {
        ++failures;
    }
}

bool near(float a, float b, float tolerance) { return std::fabs(a - b) <= tolerance; }

const CameraModel C920 = {1920.0f, 1080.0f, focalFromDiagonalFov(1920.0f, 1080.0f, 78.0f)};
const Geometry RIG = {-1680, 1680, 165};

// Angle between two directions, in degrees.
float separation(Direction a, Direction b)
{
    const float ay = toRadians(a.yawDegrees), ap = toRadians(a.pitchDegrees);
    const float by = toRadians(b.yawDegrees), bp = toRadians(b.pitchDegrees);
    const float dot = std::cos(ap) * std::cos(bp) * std::cos(ay - by) + std::sin(ap) * std::sin(bp);
    return toDegrees(std::acos(clampFloat(dot, -1.0f, 1.0f)));
}

void testConversions()
{
    std::printf("\n-- Image to world --\n");
    check(near(C920.focalPixels, 1360.2f, 0.5f), "C920 focal length ~1360 px");

    const Direction camera = {30.0f, 20.0f};
    const Direction centre = directionInImage(0.5f, 0.5f, camera, C920);
    check(near(centre.yawDegrees, 30.0f, 1e-3f) && near(centre.pitchDegrees, 20.0f, 1e-3f), "image centre = where the camera points");

    const Direction level = directionInImage(1.0f, 0.5f, {0.0f, 0.0f}, C920);
    check(near(level.yawDegrees, 35.2f, 0.1f) && near(level.pitchDegrees, 0.0f, 1e-3f), "level camera: right edge is 35.2° to the right");
    const Direction top = directionInImage(0.5f, 0.0f, {0.0f, 0.0f}, C920);
    check(near(top.pitchDegrees, 21.65f, 0.1f), "level camera: top edge is 21.65° up");

    const Direction high = directionInImage(1.0f, 0.5f, {0.0f, 70.0f}, C920);
    check(high.yawDegrees > 60.0f, "camera at 70° pitch: right edge needs far more yaw (correct maths, not atan)");
    std::printf("     (right edge at 70° pitch -> yaw %.1f°, pitch %.1f°)\n", high.yawDegrees, high.pitchDegrees);

    std::mt19937 random(1);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    float worst = 0.0f;
    for (int i = 0; i < 2000; ++i) {
        const Direction pose = {unit(random) * 720.0f - 360.0f, unit(random) * 85.0f};
        const float x = unit(random), y = unit(random);
        const Direction world = directionInImage(x, y, pose, C920);
        float bx = 0.0f, by = 0.0f;
        imagePointOf(world, pose, C920, bx, by);
        worst = std::fmax(worst, std::fmax(std::fabs(bx - x) * 1920.0f, std::fabs(by - y) * 1080.0f));
    }
    std::printf("     (worst round-trip error over 2000 random cases: %.4f px)\n", worst);
    check(worst < 0.05f, "image -> world -> image round trip");
}

void testSteps()
{
    std::printf("\n-- Angles to steps --\n");
    check(pitchStepsFor(45.0f, RIG) == 83 && pitchStepsFor(-5.0f, RIG) == 0 && pitchStepsFor(120.0f, RIG) == 165, "pitch steps, clamped to 0..90°");
    check(yawStepsToward(90.0f, 0, RIG) == 420, "yaw +90° from 0 -> +420 steps");
    check(yawStepsToward(-170.0f, 1500, RIG) == 887, "yaw -170° seen from +321°: +190° (887 steps), not -170°");
    check(yawStepsToward(170.0f, -1500, RIG) == -887, "yaw +170° seen from -321°: -190° (-887 steps)");
    check(yawStepsToward(0.0f, 1679, RIG) == 1679 || yawStepsToward(0.0f, 1679, RIG) == 0, "yaw 0 near the +360° end stays within the counter");
}

void testPredictor()
{
    std::printf("\n-- Predictor --\n");
    TargetPredictor predictor({0.5f, 0.15f, 180.0f, 600});
    std::mt19937 random(2);
    std::normal_distribution<float> noise(0.0f, 0.3f); // detection jitter, degrees
    for (uint32_t t = 0; t <= 3000; t += 100) {
        const float seconds = t / 1000.0f;
        predictor.addDetection({10.0f + 20.0f * seconds + noise(random), 30.0f - 5.0f * seconds + noise(random)}, t);
    }
    std::printf("     (estimated speed: yaw %.1f°/s, pitch %.1f°/s; true 20 and -5)\n", predictor.yawSpeed(), predictor.pitchSpeed());
    check(near(predictor.yawSpeed(), 20.0f, 2.0f) && near(predictor.pitchSpeed(), -5.0f, 2.0f), "speed estimated from successive detections");
    const Direction ahead = predictor.predict(3000, 0.2f);
    check(near(ahead.yawDegrees, 74.0f, 1.5f) && near(ahead.pitchDegrees, 14.0f, 1.5f), "position predicted 200 ms ahead");

    predictor.addDetection({178.0f, 10.0f}, 10000);
    predictor.addDetection({-178.0f, 10.0f}, 10100);
    check(near(predictor.yawSpeed(), 6.0f, 1.0f), "crossing ±180° is a 4° step, not a 356° jump");
}

// Closed loop: a target crosses the sky; every 100 ms the camera sees it from the turret's
// pose at that instant (with 3 px of detection jitter), the detection reaches the ESP32
// after 80 ms and is converted with the pose at that later instant (no timestamps), and
// the turret drives towards the aim at 500 steps/s per axis. Returns the mean pointing
// error once tracking has settled.
float closedLoop(bool predict, float leadSeconds, float targetSpeedDegPerS)
{
    TargetPredictor predictor({predict ? 0.8f : 1.0f, predict ? 0.3f : 0.0f, 180.0f, 600});
    std::mt19937 random(3);
    std::normal_distribution<float> jitter(0.0f, 3.0f); // pixels
    const float yawSpeed = 500.0f * 360.0f / 1680.0f, pitchSpeed = 500.0f * 90.0f / 165.0f; // degrees per second
    Direction turret = {0.0f, 10.0f};
    Direction aim = turret;
    bool pending = false;
    float pendingX = 0.0f, pendingY = 0.0f;
    uint32_t pendingAt = 0;
    float errorSum = 0.0f;
    int samples = 0;
    for (uint32_t t = 0; t <= 8000; ++t) {
        const float seconds = t / 1000.0f;
        const Direction target = {-20.0f + targetSpeedDegPerS * seconds, 25.0f + 8.0f * std::sin(seconds)};
        if (t % 100 == 0) {
            pending = imagePointOf(target, turret, C920, pendingX, pendingY)
                      && pendingX >= 0.0f && pendingX <= 1.0f && pendingY >= 0.0f && pendingY <= 1.0f;
            pendingX += jitter(random) / 1920.0f;
            pendingY += jitter(random) / 1080.0f;
            pendingAt = t + 80;
        }
        if (pending && t == pendingAt) {
            predictor.addDetection(directionInImage(pendingX, pendingY, turret, C920), t);
            pending = false;
        }
        if (predictor.valid()) {
            aim = predictor.predict(t, leadSeconds);
        }
        const float yawStep = clampFloat(wrap180(aim.yawDegrees - turret.yawDegrees), -yawSpeed / 1000.0f, yawSpeed / 1000.0f);
        const float pitchStep = clampFloat(aim.pitchDegrees - turret.pitchDegrees, -pitchSpeed / 1000.0f, pitchSpeed / 1000.0f);
        turret = {turret.yawDegrees + yawStep, turret.pitchDegrees + pitchStep};
        if (t >= 3000) {
            errorSum += separation(turret, target);
            ++samples;
        }
    }
    return errorSum / samples;
}

void testClosedLoop()
{
    std::printf("\n-- Closed loop (target at 15°/s and 30°/s, detections at 10 Hz, 80 ms late, 3 px jitter) --\n");
    for (const float speed : {15.0f, 30.0f}) {
        const float plain = closedLoop(false, 0.0f, speed);
        const float predicted = closedLoop(true, 0.0f, speed);
        const float overLead = closedLoop(true, 0.2f, speed);
        std::printf("     %2.0f°/s: mean error %.2f° without prediction, %.2f° with prediction, %.2f° with an extra 200 ms lead\n",
                    speed, plain, predicted, overLead);
        check(predicted < plain * 0.25f, "prediction divides the pointing error by 4 or more");
        check(predicted < overLead, "no extra lead: converting with the pose at reception already absorbs the latency");
    }
}

const KalmanPredictor::Settings KALMAN = {0.3f, 30.0f, 180.0f, 600, 5.0f, 4.0f, 3}; // as src/main.cpp

void testKalman()
{
    std::printf("\n-- Kalman predictor --\n");
    KalmanPredictor predictor(KALMAN);
    std::mt19937 random(2);
    std::normal_distribution<float> noise(0.0f, 0.3f);
    for (uint32_t t = 0; t <= 3000; t += 100) {
        const float seconds = t / 1000.0f;
        predictor.addDetection({10.0f + 20.0f * seconds + noise(random), 30.0f - 5.0f * seconds + noise(random)}, t);
    }
    std::printf("     (estimated speed: yaw %.1f°/s, pitch %.1f°/s; true 20 and -5)\n", predictor.yawSpeed(), predictor.pitchSpeed());
    check(near(predictor.yawSpeed(), 20.0f, 3.0f) && near(predictor.pitchSpeed(), -5.0f, 3.0f), "speed estimated from successive detections");

    KalmanPredictor quick(KALMAN);
    quick.addDetection({0.0f, 20.0f}, 0);
    quick.addDetection({3.0f, 20.0f}, 100);
    check(near(quick.yawSpeed(), 30.0f, 3.0f), "new track: speed from the second detection already");

    KalmanPredictor wrap(KALMAN);
    wrap.addDetection({178.0f, 10.0f}, 0);
    wrap.addDetection({-178.0f, 10.0f}, 100);
    check(near(wrap.yawSpeed(), 40.0f, 4.0f), "crossing ±180° is a 4° step, not a 356° jump");

    // Steady target, then one false detection far away: set aside.
    KalmanPredictor gate(KALMAN);
    for (uint32_t t = 0; t <= 1000; t += 100) gate.addDetection({20.0f + 0.01f * t, 30.0f}, t);
    gate.addDetection({-15.0f, 60.0f}, 1100);
    const Direction kept = gate.predict(1100, 0.0f);
    check(near(kept.yawDegrees, 31.0f, 0.5f) && near(kept.pitchDegrees, 30.0f, 0.5f), "a lone false detection is set aside");
    gate.addDetection({-15.0f, 60.0f}, 1200);
    gate.addDetection({-15.0f, 60.0f}, 1300);
    const Direction moved = gate.predict(1300, 0.0f);
    check(near(moved.yawDegrees, -15.0f, 0.5f) && near(moved.pitchDegrees, 60.0f, 0.5f), "three in a row: the track restarts there");

    // First detection was a false one: the second, impossibly far for 100 ms, restarts the track.
    KalmanPredictor young(KALMAN);
    young.addDetection({-60.0f, 5.0f}, 0);
    young.addDetection({30.0f, 40.0f}, 100);
    young.addDetection({30.5f, 40.0f}, 200);
    check(near(young.predict(200, 0.0f).yawDegrees, 30.5f, 0.5f) && near(young.yawSpeed(), 5.0f, 2.0f), "a wrong first fix is dropped");

    KalmanPredictor zenith(KALMAN);
    for (uint32_t t = 0; t <= 1000; t += 100) zenith.addDetection({(t % 200 ? 3.0f : -3.0f), 85.0f}, t);
    // ±3° of yaw at 85° of pitch is only ±0.26° on the sky: the speed on the sky stays small.
    check(std::fabs(zenith.yawSpeed()) * std::cos(toRadians(85.0f)) < 2.0f, "near the zenith, yaw jitter does not fling the aim");
}

void testPoseHistory()
{
    std::printf("\n-- Pose history --\n");
    PoseHistory history;
    for (uint32_t t = 1000; t <= 1300; ++t) history.record({170.0f + 0.05f * (t - 1000), 20.0f + 0.01f * (t - 1000)}, t);
    const Direction past = history.at(1102);
    check(near(past.yawDegrees, 175.1f, 0.01f) && near(past.pitchDegrees, 21.02f, 0.01f), "pose 198 ms ago, interpolated");
    PoseHistory wrap;
    wrap.record({179.0f, 0.0f}, 0);
    wrap.record({-179.0f, 0.0f}, 10);
    check(near(wrap180(wrap.at(5).yawDegrees), 180.0f, 0.01f) || near(wrap180(wrap.at(5).yawDegrees), -180.0f, 0.01f), "interpolates the short way across ±180°");
    check(near(history.at(1300 + 50).yawDegrees, 185.0f, 0.01f), "after the newest pose: the newest pose");
}

// Closed loop closer to the rig: motors with the firmware's speed and acceleration,
// whole steps, latency 80 ± 25 ms, 6 px of jitter, 10 % of frames missed and, optionally,
// 5 % of false detections elsewhere in the image. Mean pointing error once settled.
template <class Predictor>
float rigLoop(Predictor predictor, bool history, unsigned seed, float falseRate)
{
    std::mt19937 random(seed);
    std::normal_distribution<float> jitter(0.0f, 6.0f);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    const float qYaw = 360.0f / 1680.0f, qPitch = 90.0f / 165.0f;
    const float vYaw = 500.0f * qYaw, vPitch = 500.0f * qPitch, aYaw = 4000.0f * qYaw, aPitch = 4000.0f * qPitch;
    auto targetAt = [](float s) { return Direction{40.0f * std::sin(0.9f * s), 30.0f + 12.0f * std::sin(1.3f * s)}; };
    float yaw = 0.0f, pitch = 30.0f, wYaw = 0.0f, wPitch = 0.0f;
    std::vector<Direction> poses(10001);
    std::vector<std::pair<uint32_t, std::pair<float, float>>> queue;
    PoseHistory recent;
    Direction aim = {yaw, pitch};
    float sum = 0.0f;
    int samples = 0;
    for (uint32_t t = 0; t <= 10000; ++t) {
        const Direction target = targetAt(t / 1000.0f);
        const Direction pose = {std::round(yaw / qYaw) * qYaw, std::round(pitch / qPitch) * qPitch};
        recent.record(pose, t + 1000);
        if (t % 100 == 0 && unit(random) > 0.1f) {
            float x, y;
            if (imagePointOf(target, pose, C920, x, y)) {
                x += jitter(random) / 1920.0f;
                y += jitter(random) / 1080.0f;
                if (unit(random) < falseRate) { x = unit(random); y = unit(random); }
                if (x >= 0.0f && x <= 1.0f && y >= 0.0f && y <= 1.0f) {
                    queue.push_back({t + 55 + static_cast<uint32_t>(unit(random) * 50.0f), {x, y}});
                }
            }
        }
        for (size_t i = 0; i < queue.size();) {
            if (queue[i].first != t) { ++i; continue; }
            const uint32_t taken = t - 80; // assumed latency
            if (history) {
                predictor.addDetection(directionInImage(queue[i].second.first, queue[i].second.second, recent.at(taken + 1000), C920), taken);
            } else {
                predictor.addDetection(directionInImage(queue[i].second.first, queue[i].second.second, pose, C920), t);
            }
            queue.erase(queue.begin() + static_cast<std::ptrdiff_t>(i));
        }
        if (predictor.valid() && t % 10 == 0) {
            aim = predictor.predict(t, history ? 0.02f : 0.0f);
        }
        auto axis = [](float& p, float& w, float err, float vmax, float amax) {
            const float want = (err > 0.0f ? 1.0f : -1.0f) * std::fmin(vmax, std::sqrt(2.0f * amax * std::fabs(err)));
            w += clampFloat(want - w, -amax / 1000.0f, amax / 1000.0f);
            p += w / 1000.0f;
        };
        axis(yaw, wYaw, wrap180(aim.yawDegrees - yaw), vYaw, aYaw);
        axis(pitch, wPitch, aim.pitchDegrees - pitch, vPitch, aPitch);
        if (t >= 2000) {
            sum += separation(pose, target);
            ++samples;
        }
    }
    return sum / samples;
}

void testRigLoop()
{
    std::printf("\n-- Closed loop on a manoeuvring target, rig-like (mean error over 5 runs) --\n");
    for (const float falseRate : {0.0f, 0.05f}) {
        float alphaBeta = 0.0f, retuned = 0.0f, kalman = 0.0f;
        for (unsigned seed = 1; seed <= 5; ++seed) {
            alphaBeta += rigLoop(TargetPredictor({0.8f, 0.3f, 180.0f, 600}), false, seed, falseRate) / 5.0f;
            retuned += rigLoop(TargetPredictor({0.6f, 0.2f, 180.0f, 600}), false, seed, falseRate) / 5.0f;
            kalman += rigLoop(KalmanPredictor(KALMAN), true, seed, falseRate) / 5.0f;
        }
        std::printf("     %2.0f %% false detections: alpha-beta 0.8/0.3 %.2f°, alpha-beta 0.6/0.2 %.2f°, Kalman + pose history %.2f°\n",
                    falseRate * 100.0f, alphaBeta, retuned, kalman);
        check(kalman < alphaBeta * 0.8f && kalman < retuned, falseRate > 0.0f ? "Kalman best with false detections" : "Kalman best on a manoeuvring target");
    }
}

} // namespace

int main()
{
    testConversions();
    testSteps();
    testPredictor();
    testClosedLoop();
    testKalman();
    testPoseHistory();
    testRigLoop();
    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
    return failures ? EXIT_FAILURE : EXIT_SUCCESS;
}
