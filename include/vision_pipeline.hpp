#pragma once

#include "types.hpp"
#include <opencv2/core.hpp>
#include <optional>

// HSV colour range (OpenCV scale: H 0-180, S and V 0-255) that counts as ball.
struct BallColor {
    cv::Scalar low;
    cv::Scalar high;

    static BallColor orange() { return {cv::Scalar(5, 80, 80), cv::Scalar(30, 255, 255)}; }
    static BallColor white() { return {cv::Scalar(0, 0, 200), cv::Scalar(180, 50, 255)}; }
};

class VisionPipeline {
public:
    explicit VisionPipeline(BallColor color = BallColor::orange()) : color_(color) {}

    // Blobs smaller than this (in pixels^2) are treated as noise, not a ball.
    static constexpr double kMinBallArea = 30.0;

    // How round a blob must be to count: 1.0 is a perfect circle, a thin line
    // is near 0. Keeps table lines, paddles and edges from passing as the ball.
    static constexpr double kMinCircularity = 0.6;

    // Returns the ball's position (normalized, see types.hpp), or std::nullopt
    // when no ball is visible.
    // If mask_out is given, it receives the black-and-white "looks like the
    // ball's colour" image, which is useful for tuning the colour range.
    std::optional<BallObservation> detectBall(const cv::Mat& frame, std::int64_t timestamp_ms,
                                              cv::Mat* mask_out = nullptr) const;

private:
    BallColor color_;
};
