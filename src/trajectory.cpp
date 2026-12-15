#include "trajectory.hpp"

#include <cmath>
#include <utility>
#include <vector>

namespace {

// Coefficients of p(t) = c0 + c1*t + c2*t^2 (c2 = 0 for a straight-line fit).
struct Poly {
    double c0 = 0.0;
    double c1 = 0.0;
    double c2 = 0.0;

    double at(double t) const { return c0 + c1 * t + c2 * t * t; }
    double slopeAt(double t) const { return c1 + 2.0 * c2 * t; }
};

double det3(const double m[3][3]) {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
         - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
         + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

// Least-squares straight line through (t, v).
std::optional<Poly> fitLine(const std::vector<double>& t, const std::vector<double>& v) {
    const double n = static_cast<double>(t.size());
    double st = 0, stt = 0, sv = 0, stv = 0;
    for (std::size_t i = 0; i < t.size(); ++i) {
        st += t[i];
        stt += t[i] * t[i];
        sv += v[i];
        stv += t[i] * v[i];
    }
    const double d = n * stt - st * st;
    if (std::abs(d) < 1e-12) {
        return std::nullopt;  // all samples at the same time
    }
    Poly p;
    p.c1 = (n * stv - st * sv) / d;
    p.c0 = (sv - p.c1 * st) / n;
    return p;
}

// Least-squares parabola through (t, v), solved with Cramer's rule.
std::optional<Poly> fitParabola(const std::vector<double>& t, const std::vector<double>& v) {
    double s[5] = {0, 0, 0, 0, 0};  // sums of t^0 .. t^4
    double r[3] = {0, 0, 0};        // sums of v*t^0 .. v*t^2
    for (std::size_t i = 0; i < t.size(); ++i) {
        double tp = 1.0;
        for (int k = 0; k < 5; ++k) {
            s[k] += tp;
            if (k < 3) {
                r[k] += v[i] * tp;
            }
            tp *= t[i];
        }
    }
    const double a[3][3] = {{s[0], s[1], s[2]}, {s[1], s[2], s[3]}, {s[2], s[3], s[4]}};
    const double d = det3(a);
    if (std::abs(d) < 1e-12) {
        return std::nullopt;
    }
    double coeffs[3];
    for (int col = 0; col < 3; ++col) {
        double m[3][3];
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                m[i][j] = (j == col) ? r[i] : a[i][j];
            }
        }
        coeffs[col] = det3(m) / d;
    }
    return Poly{coeffs[0], coeffs[1], coeffs[2]};
}

// Smallest root of p(t) = level with 0 < t <= t_max, if any.
std::optional<double> firstCrossing(const Poly& p, double level, double t_max) {
    const double a = p.c2;
    const double b = p.c1;
    const double c = p.c0 - level;
    std::vector<double> roots;
    if (std::abs(a) < 1e-12) {
        if (std::abs(b) > 1e-12) {
            roots.push_back(-c / b);
        }
    } else {
        const double disc = b * b - 4.0 * a * c;
        if (disc >= 0.0) {
            const double sq = std::sqrt(disc);
            roots.push_back((-b - sq) / (2.0 * a));
            roots.push_back((-b + sq) / (2.0 * a));
        }
    }
    std::optional<double> best;
    for (double root : roots) {
        if (root > 1e-9 && root <= t_max && (!best || root < *best)) {
            best = root;
        }
    }
    return best;
}

}  // namespace

TrajectoryPredictor::TrajectoryPredictor() : TrajectoryPredictor(Config{}) {}

TrajectoryPredictor::TrajectoryPredictor(Config config) : config_(std::move(config)) {}

void TrajectoryPredictor::reset() {
    history_.clear();
}

void TrajectoryPredictor::addObservation(const BallObservation& observation) {
    // A timestamp that does not move forward means the clock or the feed
    // glitched; start again rather than fit nonsense.
    if (!history_.empty() && observation.timestamp_ms <= history_.back().timestamp_ms) {
        history_.clear();
    }
    history_.push_back(observation);

    while (history_.size() > config_.max_samples) {
        history_.pop_front();
    }
    while (!history_.empty() &&
           observation.timestamp_ms - history_.front().timestamp_ms > config_.max_sample_age_ms) {
        history_.pop_front();
    }
}

std::optional<TrajectoryState> TrajectoryPredictor::predict() const {
    return predictAt(config_.lookahead_ms);
}

std::optional<TrajectoryState> TrajectoryPredictor::predictAt(std::int64_t ahead_ms) const {
    if (ahead_ms < 0 || !ready() || history_.size() < 2) {
        return std::nullopt;
    }

    // Work in seconds relative to the latest observation (t <= 0 for history).
    const std::int64_t t0_ms = history_.back().timestamp_ms;
    std::vector<double> t, xs, ys;
    for (const auto& obs : history_) {
        t.push_back(static_cast<double>(obs.timestamp_ms - t0_ms) / 1000.0);
        xs.push_back(obs.x);
        ys.push_back(obs.y);
    }

    const auto x_fit = fitLine(t, xs);
    if (!x_fit) {
        return std::nullopt;
    }

    const std::int64_t span_ms = t0_ms - history_.front().timestamp_ms;
    std::optional<Poly> y_fit;
    if (history_.size() >= config_.min_curve_samples && span_ms >= config_.min_curve_span_ms) {
        y_fit = fitParabola(t, ys);
    }
    if (!y_fit) {
        y_fit = fitLine(t, ys);
    }
    if (!y_fit) {
        return std::nullopt;
    }

    const double horizon = static_cast<double>(ahead_ms) / 1000.0;

    double projected_y = y_fit->at(horizon);
    double vy = y_fit->slopeAt(horizon);
    std::int64_t bounce_time_ms = -1;

    // Bounce: only when the ball is coming down onto the table line.
    if (!std::isnan(config_.table_y)) {
        const auto t_bounce = firstCrossing(*y_fit, config_.table_y, horizon);
        if (t_bounce && y_fit->slopeAt(*t_bounce) > 0.0) {
            const double vy_after = -config_.restitution * y_fit->slopeAt(*t_bounce);
            const double dt = horizon - *t_bounce;
            projected_y = config_.table_y + vy_after * dt + y_fit->c2 * dt * dt;
            vy = vy_after + 2.0 * y_fit->c2 * dt;
            bounce_time_ms = t0_ms + static_cast<std::int64_t>(std::llround(*t_bounce * 1000.0));
        }
    }

    TrajectoryState state;
    state.vx = x_fit->slopeAt(horizon);
    state.vy = vy;
    state.projected_x = x_fit->at(horizon);
    state.projected_y = projected_y;
    state.intercept_time_ms = t0_ms + ahead_ms;
    state.bounce_time_ms = bounce_time_ms;
    return state;
}
