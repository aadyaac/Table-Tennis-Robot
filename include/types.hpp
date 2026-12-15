#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Image positions are normalized to the camera frame: (0, 0) is the centre of
// the image, x runs from -1 (left edge) to +1 (right edge) and y from -1 (top)
// to +1 (bottom). This keeps everything independent of camera resolution.
struct BallObservation {
    double x;
    double y;
    std::int64_t timestamp_ms;
};

struct TrajectoryState {
    double vx;                         // velocity at the predicted point, normalized units / s
    double vy;                         // positive = moving down the image
    double projected_x;                // predicted position at intercept_time_ms (normalized)
    double projected_y;
    std::int64_t intercept_time_ms;    // time the projection refers to
    std::int64_t bounce_time_ms;       // predicted bounce on the table line, or -1 if none before intercept
};

struct ShotCommand {
    double pan_deg;
    double tilt_deg;
    int launcher_pwm;
    int dwell_ms;
};

struct TrainingRoutine {
    std::string name;
    std::vector<ShotCommand> sequence;
    bool adaptive_mode;
};
