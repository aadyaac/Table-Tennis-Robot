#pragma once

#include "types.hpp"
#include <opencv2/core.hpp>
#include <optional>

class VisionPipeline {
public:
    // Blobs smaller than this (in pixels^2) are treated as noise, not a ball.
    static constexpr double kMinBallArea = 30.0;

    // Returns the ball's position (normalized, see types.hpp), or std::nullopt
    // when no ball is visible.
    std::optional<BallObservation> detectBall(const cv::Mat& frame, std::int64_t timestamp_ms) const;
};
