#pragma once

#include "types.hpp"

#include <deque>
#include <limits>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

// What to draw on a frame: everything is in normalized coordinates
// (see types.hpp) except the text fields.
struct OverlayInfo {
    std::optional<BallObservation> ball;           // detected this frame
    std::deque<BallObservation> trail;              // recent positions, oldest first
    std::vector<BallObservation> predicted_path;    // points along the predicted path
    std::optional<TrajectoryState> prediction;      // end point (the lookahead)
    double table_y = std::numeric_limits<double>::quiet_NaN();
    std::optional<ShotCommand> last_command;
    std::size_t shots_fired = 0;
    bool shot_this_frame = false;
    double fps = 0.0;
};

// Converts a normalized position to pixel coordinates in a frame of this size.
cv::Point toPixel(double x, double y, const cv::Size& size);

// Draws the ball, its trail, the predicted path, the table line and a status
// panel onto the frame in place.
void drawOverlay(cv::Mat& frame, const OverlayInfo& info);
