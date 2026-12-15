// Unit tests for the trajectory predictor, routine order and ball detection.
// Run with: cmake --build build && ctest --test-dir build --output-on-failure

#include "routine_manager.hpp"
#include "trajectory.hpp"
#include "vision_pipeline.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <string>

namespace {

int g_failures = 0;

void check(bool ok, const std::string& what) {
    if (!ok) {
        ++g_failures;
        std::cerr << "FAIL: " << what << "\n";
    }
}

bool near(double a, double b, double tol = 1e-6) {
    return std::abs(a - b) <= tol;
}

// Feeds a ball path p(t) sampled every 15 ms, ending at t = 0.
template <typename PathX, typename PathY>
void feed(TrajectoryPredictor& predictor, int samples, PathX x, PathY y, std::int64_t end_ms = 10'000) {
    for (int i = samples - 1; i >= 0; --i) {
        const std::int64_t ts = end_ms - 15 * i;
        const double t = -0.015 * i;
        predictor.addObservation({x(t), y(t), ts});
    }
}

void testNeedsHistory() {
    TrajectoryPredictor p;
    feed(p, 3, [](double t) { return t; }, [](double) { return 0.0; });
    check(!p.predict(), "no prediction before min_samples observations");
    p.addObservation({0.0, 0.0, 10'015});
    check(p.predict().has_value(), "prediction once min_samples observations are in");
}

void testStraightLine() {
    TrajectoryPredictor p;
    feed(p, 6, [](double t) { return 0.1 + 2.0 * t; }, [](double t) { return -0.2 - 1.0 * t; });
    const auto s = p.predict();
    check(s.has_value(), "straight line: has prediction");
    if (!s) return;
    const double h = 0.180;
    check(near(s->projected_x, 0.1 + 2.0 * h), "straight line: projected x");
    check(near(s->projected_y, -0.2 - 1.0 * h), "straight line: projected y");
    check(near(s->vx, 2.0) && near(s->vy, -1.0), "straight line: velocity");
    check(s->intercept_time_ms == 10'180, "straight line: intercept time");
    check(s->bounce_time_ms == -1, "straight line: no bounce without a table line");
}

void testGravityCurve() {
    // y = -0.5 + 1.5 t + 0.5 * 9 t^2 (a falling ball, y grows downward)
    auto y = [](double t) { return -0.5 + 1.5 * t + 4.5 * t * t; };
    TrajectoryPredictor p;
    feed(p, 8, [](double) { return 0.0; }, y);
    const auto s = p.predict();
    check(s.has_value(), "curve: has prediction");
    if (!s) return;
    check(near(s->projected_y, y(0.180), 1e-6), "curve: projected y follows the parabola");
    check(near(s->vy, 1.5 + 9.0 * 0.180, 1e-6), "curve: vertical speed at intercept");

    // The old two-frame straight-line estimate would be well off here.
    const double straight = y(0.0) + (y(0.0) - y(-0.015)) / 0.015 * 0.180;
    check(std::abs(straight - y(0.180)) > 0.1, "curve: test is meaningful (straight line misses)");
}

void testCurveNeedsEnoughSpan() {
    // Only 4 samples (45 ms): too little to trust a curve, so fit a line.
    // A straight line has the same speed whatever the lookahead; a curve does not.
    auto y = [](double t) { return 4.5 * t * t; };
    auto vyAt = [&](int samples, std::int64_t lookahead_ms) {
        TrajectoryPredictor::Config c;
        c.lookahead_ms = lookahead_ms;
        TrajectoryPredictor p(c);
        feed(p, samples, [](double) { return 0.0; }, y);
        const auto s = p.predict();
        return s ? s->vy : std::nan("");
    };
    check(near(vyAt(4, 100), vyAt(4, 180)), "short history: straight-line fit");
    check(!near(vyAt(8, 100), vyAt(8, 180), 1e-3), "longer history: curve fit");
}

void testBounce() {
    TrajectoryPredictor::Config config;
    config.table_y = 0.5;
    config.restitution = 0.8;
    TrajectoryPredictor p(config);
    // Falling at 3 units/s from y = 0.2, no gravity term for a closed-form check.
    feed(p, 6, [](double) { return 0.0; }, [](double t) { return 0.2 + 3.0 * t; });
    const auto s = p.predict();
    check(s.has_value(), "bounce: has prediction");
    if (!s) return;
    // Hits y = 0.5 after 0.1 s, then rises at 2.4 units/s for 0.08 s.
    check(s->bounce_time_ms == 10'100, "bounce: bounce time");
    check(near(s->projected_y, 0.5 - 2.4 * 0.08, 1e-6), "bounce: position after bounce");
    check(near(s->vy, -2.4, 1e-6), "bounce: speed reversed and reduced");
}

void testNoBounceWhenRising() {
    TrajectoryPredictor::Config config;
    config.table_y = 0.5;
    TrajectoryPredictor p(config);
    feed(p, 6, [](double) { return 0.0; }, [](double t) { return 0.6 - 3.0 * t; });
    const auto s = p.predict();
    check(s && s->bounce_time_ms == -1, "no bounce for a ball moving up away from the table");
}

void testResetAndBadTimestamps() {
    TrajectoryPredictor p;
    feed(p, 6, [](double t) { return t; }, [](double t) { return t; });
    p.reset();
    check(p.sampleCount() == 0 && !p.predict(), "reset clears history");

    feed(p, 6, [](double t) { return t; }, [](double t) { return t; });
    p.addObservation({0.0, 0.0, 5'000});  // goes back in time
    check(p.sampleCount() == 1, "timestamp going backwards starts a fresh track");

    TrajectoryPredictor q;
    q.addObservation({0.0, 0.0, 1'000});
    q.addObservation({0.0, 0.0, 2'000});  // long gap
    check(q.sampleCount() == 1, "stale observations are dropped");
}

void testShotOrder() {
    RoutineManager planner;
    TrainingRoutine routine = planner.defaultRoutine();
    routine.adaptive_mode = false;
    const TrajectoryState state{0, 0, 0.3, -0.4, 123'457, -1};
    for (std::size_t i = 0; i < 2 * routine.sequence.size() + 1; ++i) {
        const ShotCommand got = planner.computeReturnCommand(routine, state, i);
        const ShotCommand& want = routine.sequence[i % routine.sequence.size()];
        check(got.pan_deg == want.pan_deg && got.tilt_deg == want.tilt_deg &&
                  got.launcher_pwm == want.launcher_pwm && got.dwell_ms == want.dwell_ms,
              "shot " + std::to_string(i) + " follows the routine order");
    }
}

void testAdaptiveCentred() {
    RoutineManager planner;
    const TrainingRoutine routine = planner.defaultRoutine();
    const TrajectoryState centred{0, 0, 0.0, 0.0, 0, -1};
    const ShotCommand got = planner.computeReturnCommand(routine, centred, 0);
    check(near(got.pan_deg, routine.sequence[0].pan_deg) && near(got.tilt_deg, routine.sequence[0].tilt_deg),
          "adaptive: a ball in the centre of the image leaves the shot unchanged");

    const TrajectoryState right{0, 0, 1.0, 0.0, 0, -1};
    const ShotCommand r = planner.computeReturnCommand(routine, right, 0);
    check(near(r.pan_deg, routine.sequence[0].pan_deg + RoutineManager::kPanDegPerUnit),
          "adaptive: a ball at the right edge pans right");
}

void testVisionNormalized() {
    VisionPipeline vision;
    cv::Mat table(480, 640, CV_8UC3, cv::Scalar(40, 120, 40));
    check(!vision.detectBall(table, 0), "vision: no ball on an empty table");

    cv::Mat ball = table.clone();
    cv::circle(ball, {320, 240}, 12, cv::Scalar(0, 140, 255), -1);
    const auto c = vision.detectBall(ball, 5);
    check(c && near(c->x, 0.0, 0.01) && near(c->y, 0.0, 0.01), "vision: centred ball is at (0, 0)");

    cv::Mat stripe = table.clone();
    cv::rectangle(stripe, {0, 400}, {640, 410}, cv::Scalar(0, 140, 255), -1);  // long orange line
    check(!vision.detectBall(stripe, 0), "vision: a long line is not a ball");
    cv::circle(stripe, {100, 100}, 12, cv::Scalar(0, 140, 255), -1);
    const auto pick = vision.detectBall(stripe, 0);
    check(pick && pick->y < -0.5, "vision: picks the round ball over a bigger line");

    cv::Mat corner = table.clone();
    cv::circle(corner, {640 - 20, 20}, 12, cv::Scalar(0, 140, 255), -1);
    const auto k = vision.detectBall(corner, 5);
    check(k && k->x > 0.9 && k->y < -0.9, "vision: top-right ball is near (+1, -1)");
}

}  // namespace

int main() {
    testNeedsHistory();
    testStraightLine();
    testGravityCurve();
    testCurveNeedsEnoughSpan();
    testBounce();
    testNoBounceWhenRising();
    testResetAndBadTimestamps();
    testShotOrder();
    testAdaptiveCentred();
    testVisionNormalized();

    if (g_failures == 0) {
        std::cout << "All tests passed\n";
        return EXIT_SUCCESS;
    }
    std::cerr << g_failures << " check(s) failed\n";
    return EXIT_FAILURE;
}
