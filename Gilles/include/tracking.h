// Target tracking maths for the turret, free of Arduino dependencies so it can be
// tested on a computer (see test/host/test_tracking.cpp).
//
// Conventions shared with the web page:
// - yaw: degrees, 0 = straight ahead at power-on, positive to the right;
// - pitch: degrees, 0 = horizon, 90 = zenith;
// - world axes: x ahead (yaw 0, pitch 0), y up, z to the right.
#pragma once

#include <cmath>
#include <cstdint>

namespace tracking {

constexpr float PI_F = 3.14159265358979f;

inline float toRadians(float degrees) { return degrees * PI_F / 180.0f; }
inline float toDegrees(float radians) { return radians * 180.0f / PI_F; }

// Angle folded into [-180, 180).
inline float wrap180(float degrees)
{
    float value = std::fmod(degrees + 180.0f, 360.0f);
    if (value < 0.0f) {
        value += 360.0f;
    }
    return value - 180.0f;
}

inline float clampFloat(float value, float low, float high)
{
    return value < low ? low : value > high ? high : value;
}

struct Direction {
    float yawDegrees;
    float pitchDegrees;
};

// Pinhole camera: image size in pixels and focal length in pixels.
struct CameraModel {
    float imageWidth;
    float imageHeight;
    float focalPixels;
};

// Focal length from the diagonal field of view (a C920 at 1920 x 1080: 78°, ~1360 px).
inline float focalFromDiagonalFov(float imageWidth, float imageHeight, float diagonalFovDegrees)
{
    return std::sqrt(imageWidth * imageWidth + imageHeight * imageHeight) / 2.0f
           / std::tan(toRadians(diagonalFovDegrees) / 2.0f);
}

// World direction of a point of the image, given where the camera points.
// (xNormalized, yNormalized): YOLO's xywhn centre, 0..1 from the top-left corner.
// The camera's frame: forward along its aim, right = +z when level, up = image up.
inline Direction directionInImage(float xNormalized, float yNormalized, Direction camera, const CameraModel& model)
{
    const float right = (xNormalized - 0.5f) * model.imageWidth;
    const float up = (0.5f - yNormalized) * model.imageHeight;
    const float forward = model.focalPixels;

    const float yaw = toRadians(camera.yawDegrees), pitch = toRadians(camera.pitchDegrees);
    const float cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch);
    // Camera basis in world axes.
    const float f[3] = {cp * cy, sp, cp * sy};
    const float r[3] = {-sy, 0.0f, cy};
    const float u[3] = {-sp * cy, cp, -sp * sy};

    const float x = forward * f[0] + right * r[0] + up * u[0];
    const float y = forward * f[1] + right * r[1] + up * u[1];
    const float z = forward * f[2] + right * r[2] + up * u[2];
    return {toDegrees(std::atan2(z, x)), toDegrees(std::atan2(y, std::sqrt(x * x + z * z)))};
}

// Inverse of directionInImage: where a world direction appears in the image, in YOLO's
// normalised coordinates. Returns false when the direction is behind the camera.
inline bool imagePointOf(Direction target, Direction camera, const CameraModel& model, float& xNormalized, float& yNormalized)
{
    const float ty = toRadians(target.yawDegrees), tp = toRadians(target.pitchDegrees);
    const float d[3] = {std::cos(tp) * std::cos(ty), std::sin(tp), std::cos(tp) * std::sin(ty)};
    const float yaw = toRadians(camera.yawDegrees), pitch = toRadians(camera.pitchDegrees);
    const float cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch);
    const float f[3] = {cp * cy, sp, cp * sy};
    const float r[3] = {-sy, 0.0f, cy};
    const float u[3] = {-sp * cy, cp, -sp * sy};
    const float depth = d[0] * f[0] + d[1] * f[1] + d[2] * f[2];
    if (depth <= 1e-4f) {
        return false;
    }
    const float right = (d[0] * r[0] + d[1] * r[1] + d[2] * r[2]) / depth * model.focalPixels;
    const float up = (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) / depth * model.focalPixels;
    xNormalized = 0.5f + right / model.imageWidth;
    yNormalized = 0.5f - up / model.imageHeight;
    return true;
}

// Motor steps <-> angles. The yaw counter covers up to a turn each way and resets to 0
// at either end; each side has its own steps per turn.
struct Geometry {
    int32_t panTurnCcwSteps; // negative, -360°
    int32_t panTurnCwSteps;  // positive, +360°
    int32_t tiltMaxSteps;    // 90°
};

inline float yawDegreesFromSteps(int32_t steps, const Geometry& geometry)
{
    return steps < 0 ? -360.0f * static_cast<float>(steps) / static_cast<float>(geometry.panTurnCcwSteps)
                     : 360.0f * static_cast<float>(steps) / static_cast<float>(geometry.panTurnCwSteps);
}

inline float pitchDegreesFromSteps(int32_t steps, const Geometry& geometry)
{
    return 90.0f * static_cast<float>(steps) / static_cast<float>(geometry.tiltMaxSteps);
}

inline int32_t pitchStepsFor(float pitchDegrees, const Geometry& geometry)
{
    const float steps = std::round(clampFloat(pitchDegrees, 0.0f, 90.0f) / 90.0f * static_cast<float>(geometry.tiltMaxSteps));
    return static_cast<int32_t>(steps);
}

// Yaw counter value for a direction: of the counter values pointing that way, the one
// closest to the current counter (the firmware then picks the shortest way there).
inline int32_t yawStepsToward(float yawDegrees, int32_t currentSteps, const Geometry& geometry)
{
    const float current = yawDegreesFromSteps(currentSteps, geometry);
    const float base = wrap180(yawDegrees);
    float best = base;
    const float candidates[2] = {base - 360.0f, base + 360.0f};
    for (const float candidate : candidates) {
        if (std::fabs(candidate) < 360.0f && std::fabs(candidate - current) < std::fabs(best - current)) {
            best = candidate;
        }
    }
    const float stepsPerTurn = static_cast<float>(best < 0.0f ? -geometry.panTurnCcwSteps : geometry.panTurnCwSteps);
    int32_t steps = static_cast<int32_t>(std::round(best / 360.0f * stepsPerTurn));
    if (steps <= geometry.panTurnCcwSteps) {
        steps = geometry.panTurnCcwSteps + 1;
    }
    if (steps >= geometry.panTurnCwSteps) {
        steps = geometry.panTurnCwSteps - 1;
    }
    return steps;
}

// Estimates where a moving target is heading from its successive detections: an
// alpha-beta filter (a steady-state Kalman filter with a constant-velocity model). Each
// detection is compared with where the target was expected to be; the difference
// corrects both its position and its velocity, which smooths out detection noise.
class TargetPredictor {
public:
    struct Settings {
        float alpha;             // share of the surprise applied to the position (0..1)
        float beta;              // share of the surprise applied to the velocity (0..1)
        float maxSpeedDegPerS;   // velocity clamp, keeps glitches from flinging the aim
        uint32_t restartGapMs;   // a longer gap between detections starts a new track
    };

    explicit TargetPredictor(Settings settings) : settings_(settings) {}

    void reset() { valid_ = false; }
    bool valid() const { return valid_; }

    void addDetection(Direction detection, uint32_t nowMs)
    {
        if (!valid_ || nowMs - lastMs_ > settings_.restartGapMs) {
            yaw_ = detection.yawDegrees;
            pitch_ = detection.pitchDegrees;
            yawSpeed_ = pitchSpeed_ = 0.0f;
            valid_ = true;
            lastMs_ = nowMs;
            return;
        }
        const float dt = clampFloat(static_cast<float>(nowMs - lastMs_) / 1000.0f, 0.01f, 1.0f);
        const float expectedYaw = yaw_ + yawSpeed_ * dt;
        const float expectedPitch = pitch_ + pitchSpeed_ * dt;
        // Yaw is circular: measure the surprise the short way round.
        const float yawSurprise = wrap180(detection.yawDegrees - expectedYaw);
        const float pitchSurprise = detection.pitchDegrees - expectedPitch;
        yaw_ = expectedYaw + settings_.alpha * yawSurprise;
        pitch_ = expectedPitch + settings_.alpha * pitchSurprise;
        yawSpeed_ = clampFloat(yawSpeed_ + settings_.beta * yawSurprise / dt, -settings_.maxSpeedDegPerS, settings_.maxSpeedDegPerS);
        pitchSpeed_ = clampFloat(pitchSpeed_ + settings_.beta * pitchSurprise / dt, -settings_.maxSpeedDegPerS, settings_.maxSpeedDegPerS);
        lastMs_ = nowMs;
    }

    // Where the target should be leadSeconds after nowMs.
    Direction predict(uint32_t nowMs, float leadSeconds) const
    {
        const float t = static_cast<float>(nowMs - lastMs_) / 1000.0f + leadSeconds;
        return {wrap180(yaw_ + yawSpeed_ * t), clampFloat(pitch_ + pitchSpeed_ * t, 0.0f, 90.0f)};
    }

    float yawSpeed() const { return yawSpeed_; }
    float pitchSpeed() const { return pitchSpeed_; }

private:
    Settings settings_;
    bool valid_ = false;
    uint32_t lastMs_ = 0;
    float yaw_ = 0.0f, pitch_ = 0.0f;
    float yawSpeed_ = 0.0f, pitchSpeed_ = 0.0f;
};

// Constant-velocity Kalman filter, same interface as TargetPredictor (which it replaces in
// the firmware). Compared with the alpha-beta filter:
// - its gains follow the actual uncertainty: high on a new track (two detections give a
//   speed), lower once settled, and right for irregular gaps and missed frames;
// - its two settings have physical units (detection noise, target manoeuvres), measured
//   or estimated rather than found by trial and error;
// - yaw is weighted by 1/cos(pitch), so a target near the zenith does not fling the yaw;
// - detections far from the prediction are set aside (a YOLO false positive elsewhere in
//   the image); several in a row mean the target really is there: the track restarts.
// Each axis keeps its angle, angular speed and their 2x2 covariance.
class KalmanPredictor {
public:
    struct Settings {
        float measurementNoiseDeg; // detection noise (1 sigma), degrees, at the horizon
        float maneuverDegPerS2;    // target angular acceleration (1 sigma), deg/s²
        float maxSpeedDegPerS;     // velocity clamp, and speed above which a young track restarts
        uint32_t restartGapMs;     // a longer gap between detections starts a new track
        float gateSigma;           // set aside detections beyond this many sigmas... (0: never)
        float minGateDeg;          // ...and beyond this many degrees from the prediction
        uint8_t maxOutliers;       // this many set aside in a row: restart on the new detection
    };

    explicit KalmanPredictor(Settings settings) : settings_(settings) {}

    void reset() { valid_ = false; }
    bool valid() const { return valid_; }

    // nowMs: when the frame was taken. Must not go backwards within a track.
    void addDetection(Direction detection, uint32_t nowMs)
    {
        const float c = cosPitch(detection.pitchDegrees);
        const float r = settings_.measurementNoiseDeg * settings_.measurementNoiseDeg;
        const int32_t gapMs = static_cast<int32_t>(nowMs - lastMs_);
        if (!valid_ || gapMs > static_cast<int32_t>(settings_.restartGapMs)) {
            start(detection, nowMs, r, c);
            return;
        }
        const float dt = clampFloat(static_cast<float>(gapMs) / 1000.0f, 0.0f, 1.0f);
        Axis yaw = yaw_, pitch = pitch_;
        yaw.predict(dt, settings_.maneuverDegPerS2 / c);
        pitch.predict(dt, settings_.maneuverDegPerS2);
        const float yawSurprise = wrap180(detection.yawDegrees - yaw.angle); // short way round
        const float pitchSurprise = detection.pitchDegrees - pitch.angle;
        const float yawR = r / (c * c);
        const float jump = std::sqrt(yawSurprise * yawSurprise * c * c + pitchSurprise * pitchSurprise);

        if (updates_ < 3 && dt > 0.0f && jump / dt > 1.5f * settings_.maxSpeedDegPerS) {
            start(detection, nowMs, r, c); // young track, impossible speed: the first fix was wrong
            return;
        }
        const float distance2 = yawSurprise * yawSurprise / (yaw.p00 + yawR)
                                + pitchSurprise * pitchSurprise / (pitch.p00 + r);
        if (settings_.gateSigma > 0.0f && updates_ >= 3 && jump > settings_.minGateDeg
            && distance2 > settings_.gateSigma * settings_.gateSigma) {
            if (++outliers_ >= settings_.maxOutliers) {
                start(detection, nowMs, r, c);
            }
            return; // set aside: keep following the prediction
        }
        outliers_ = 0;
        if (updates_ < 255) {
            ++updates_;
        }
        yaw_ = yaw;
        pitch_ = pitch;
        yaw_.correct(yawSurprise, yawR, settings_.maxSpeedDegPerS);
        pitch_.correct(pitchSurprise, r, settings_.maxSpeedDegPerS);
        lastMs_ = nowMs;
    }

    // Where the target should be leadSeconds after nowMs.
    Direction predict(uint32_t nowMs, float leadSeconds) const
    {
        const float t = static_cast<float>(static_cast<int32_t>(nowMs - lastMs_)) / 1000.0f + leadSeconds;
        return {wrap180(yaw_.angle + yaw_.speed * t), clampFloat(pitch_.angle + pitch_.speed * t, 0.0f, 90.0f)};
    }

    float yawSpeed() const { return yaw_.speed; }
    float pitchSpeed() const { return pitch_.speed; }

private:
    struct Axis {
        float angle = 0.0f, speed = 0.0f;
        float p00 = 0.0f, p01 = 0.0f, p11 = 0.0f; // covariance of (angle, speed)

        // Constant velocity over dt, plus a random acceleration (1 sigma: accel).
        void predict(float dt, float accel)
        {
            angle += speed * dt;
            const float q = accel * accel, dt2 = dt * dt;
            p00 += dt * (2.0f * p01 + dt * p11) + q * dt2 * dt2 / 4.0f;
            p01 += dt * p11 + q * dt2 * dt / 2.0f;
            p11 += q * dt2;
        }

        void correct(float surprise, float r, float maxSpeed)
        {
            const float s = p00 + r, k0 = p00 / s, k1 = p01 / s;
            angle += k0 * surprise;
            speed = clampFloat(speed + k1 * surprise, -maxSpeed, maxSpeed);
            p11 -= k1 * p01;
            p01 *= 1.0f - k0;
            p00 *= 1.0f - k0;
        }
    };

    // A degree of yaw spans cos(pitch) degrees of sky; floored so the zenith stays finite.
    static float cosPitch(float pitchDegrees) { return std::fmax(std::cos(toRadians(pitchDegrees)), 0.15f); }

    void start(Direction detection, uint32_t nowMs, float r, float c)
    {
        const float speed = settings_.maxSpeedDegPerS * 0.5f; // speed unknown: wide prior
        yaw_ = {detection.yawDegrees, 0.0f, r / (c * c), 0.0f, speed * speed / (c * c)};
        pitch_ = {detection.pitchDegrees, 0.0f, r, 0.0f, speed * speed};
        valid_ = true;
        outliers_ = 0;
        updates_ = 0;
        lastMs_ = nowMs;
    }

    Settings settings_;
    bool valid_ = false;
    uint8_t outliers_ = 0, updates_ = 0;
    uint32_t lastMs_ = 0;
    Axis yaw_, pitch_;
};

// Where the camera pointed over the last ~300 ms. A detection describes the frame the
// camera took some time ago (exposure + USB + YOLO + serial); converted with the pose of
// that moment rather than the current one, it gives where the target really was, without
// mixing in the turret's own motion. The filter then predicts up to now.
class PoseHistory {
public:
    static constexpr int SIZE = 64;
    static constexpr uint32_t PERIOD_MS = 5;

    void record(Direction pose, uint32_t nowMs)
    {
        if (count_ > 0 && nowMs - ms_[head_] < PERIOD_MS) {
            return;
        }
        head_ = (head_ + 1) % SIZE;
        ms_[head_] = nowMs;
        pose_[head_] = pose;
        if (count_ < SIZE) {
            ++count_;
        }
    }

    // Forget every pose (the axes' frame changed).
    void clear() { count_ = 0; }

    // Pose at timeMs, interpolated; the oldest or newest pose outside the history.
    Direction at(uint32_t timeMs) const
    {
        if (count_ == 0) {
            return {0.0f, 0.0f};
        }
        int newer = head_;
        for (int n = 1; n < count_; ++n) {
            const int older = (newer + SIZE - 1) % SIZE;
            if (static_cast<int32_t>(timeMs - ms_[older]) >= 0) {
                const float span = static_cast<float>(ms_[newer] - ms_[older]);
                const float f = clampFloat(static_cast<float>(static_cast<int32_t>(timeMs - ms_[older])) / span, 0.0f, 1.0f);
                return {pose_[older].yawDegrees + f * wrap180(pose_[newer].yawDegrees - pose_[older].yawDegrees),
                        pose_[older].pitchDegrees + f * (pose_[newer].pitchDegrees - pose_[older].pitchDegrees)};
            }
            newer = older;
        }
        return pose_[newer];
    }

private:
    uint32_t ms_[SIZE] = {};
    Direction pose_[SIZE] = {};
    int head_ = 0, count_ = 0;
};

} // namespace tracking
