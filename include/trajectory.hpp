#pragma once

#include "types.hpp"

#include <deque>
#include <limits>
#include <optional>

// Predicts where the ball will be from its recent positions.
//
// Feed it one observation per frame with addObservation(). It keeps a short
// history and fits a smooth path through it (least squares): x moves in a
// straight line, y follows a parabola once there is enough history to measure
// the curve (gravity), and a straight line before that. If the table's height
// in the image is configured, a bounce on the table is predicted too.
// Call reset() when the ball is lost so separate balls are never joined up.
class TrajectoryPredictor {
public:
    struct Config {
        std::size_t max_samples = 8;                // most recent observations used in the fit
        std::size_t min_samples = 4;                // observations needed before predicting
        std::int64_t max_sample_age_ms = 300;       // older observations are dropped
        std::size_t min_curve_samples = 5;          // fit the y curve (gravity) only with this many...
        std::int64_t min_curve_span_ms = 80;        // ...covering at least this much time; else straight line
        std::int64_t lookahead_ms = 180;            // how far ahead to predict
        // Table surface as a normalized image y (see types.hpp). NaN = unknown,
        // in which case no bounce is predicted.
        double table_y = std::numeric_limits<double>::quiet_NaN();
        double restitution = 0.85;                  // share of vertical speed kept after a bounce
    };

    TrajectoryPredictor();
    explicit TrajectoryPredictor(Config config);

    void addObservation(const BallObservation& observation);
    void reset();

    std::size_t sampleCount() const { return history_.size(); }
    bool ready() const { return history_.size() >= config_.min_samples; }

    // Predicted state config.lookahead_ms after the latest observation, or
    // std::nullopt if there is not enough history yet.
    std::optional<TrajectoryState> predict() const;

    // Same, but ahead_ms after the latest observation (used to draw the path).
    std::optional<TrajectoryState> predictAt(std::int64_t ahead_ms) const;

    // Observations currently used for the fit, oldest first.
    const std::deque<BallObservation>& history() const { return history_; }

    const Config& config() const { return config_; }

private:
    Config config_;
    std::deque<BallObservation> history_;
};
