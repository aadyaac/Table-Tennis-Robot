#include "overlay.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>
#include <string>

namespace {

// Colours are BGR.
const cv::Scalar kBallColor(80, 220, 80);       // green
const cv::Scalar kTrailColor(200, 200, 200);    // light grey
const cv::Scalar kPathColor(255, 200, 0);       // cyan-blue
const cv::Scalar kTargetColor(0, 0, 255);       // red
const cv::Scalar kBounceColor(0, 215, 255);     // yellow
const cv::Scalar kTableColor(255, 255, 255);    // white
const cv::Scalar kShotColor(0, 140, 255);       // orange
const cv::Scalar kTextColor(255, 255, 255);

void drawText(cv::Mat& frame, const std::string& text, cv::Point origin, double scale, const cv::Scalar& color) {
    const int thickness = std::max(1, static_cast<int>(std::lround(scale * 2)));
    cv::putText(frame, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(0, 0, 0), thickness + 2, cv::LINE_AA);
    cv::putText(frame, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
}

std::string formatCommand(const ShotCommand& c) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "PAN %+.1f  TILT %.1f  PWM %d  DWELL %d",
                  c.pan_deg, c.tilt_deg, c.launcher_pwm, c.dwell_ms);
    return buf;
}

}  // namespace

cv::Point toPixel(double x, double y, const cv::Size& size) {
    const double half_w = size.width / 2.0;
    const double half_h = size.height / 2.0;
    return {static_cast<int>(std::lround(half_w + x * half_w)), static_cast<int>(std::lround(half_h + y * half_h))};
}

void drawOverlay(cv::Mat& frame, const OverlayInfo& info) {
    const cv::Size size = frame.size();
    // Scale marks and text with the frame so they look the same at any resolution.
    const double unit = std::max(1.0, size.width / 640.0);
    const int r = static_cast<int>(std::lround(10 * unit));
    const int line = std::max(1, static_cast<int>(std::lround(2 * unit)));

    if (!std::isnan(info.table_y)) {
        const int y = toPixel(0, info.table_y, size).y;
        cv::line(frame, {0, y}, {size.width, y}, kTableColor, line, cv::LINE_AA);
        drawText(frame, "table", {static_cast<int>(8 * unit), y - static_cast<int>(6 * unit)}, 0.5 * unit, kTableColor);
    }

    for (std::size_t i = 1; i < info.trail.size(); ++i) {
        cv::line(frame, toPixel(info.trail[i - 1].x, info.trail[i - 1].y, size),
                 toPixel(info.trail[i].x, info.trail[i].y, size), kTrailColor, line, cv::LINE_AA);
    }

    for (std::size_t i = 1; i < info.predicted_path.size(); ++i) {
        if (i % 2 == 1) {  // dashed
            cv::line(frame, toPixel(info.predicted_path[i - 1].x, info.predicted_path[i - 1].y, size),
                     toPixel(info.predicted_path[i].x, info.predicted_path[i].y, size), kPathColor, line, cv::LINE_AA);
        }
    }

    if (info.prediction) {
        const cv::Point p = toPixel(info.prediction->projected_x, info.prediction->projected_y, size);
        cv::drawMarker(frame, p, kTargetColor, cv::MARKER_CROSS, 3 * r, line + 1, cv::LINE_AA);
        cv::circle(frame, p, r, kTargetColor, line, cv::LINE_AA);
        if (info.prediction->bounce_time_ms >= 0 && !std::isnan(info.table_y)) {
            // Mark the bounce on the table line, at the path's x for that time.
            double bx = info.prediction->projected_x;
            for (const auto& pt : info.predicted_path) {
                if (pt.timestamp_ms <= info.prediction->bounce_time_ms) {
                    bx = pt.x;
                }
            }
            cv::drawMarker(frame, toPixel(bx, info.table_y, size), kBounceColor, cv::MARKER_DIAMOND, 2 * r, line,
                           cv::LINE_AA);
        }
    }

    if (info.ball) {
        const cv::Point p = toPixel(info.ball->x, info.ball->y, size);
        cv::circle(frame, p, r, kBallColor, line + 1, cv::LINE_AA);
        if (info.shot_this_frame) {
            cv::circle(frame, p, 3 * r, kShotColor, line + 2, cv::LINE_AA);
        }
    }

    // Status panel, top-left.
    const double ts = 0.55 * unit;
    const int dy = static_cast<int>(std::lround(24 * unit));
    cv::Point at(static_cast<int>(10 * unit), dy);
    drawText(frame, info.ball ? "BALL" : "NO BALL", at, ts, info.ball ? kBallColor : cv::Scalar(0, 0, 255));
    if (info.fps > 0) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.0f fps", info.fps);
        drawText(frame, buf, at + cv::Point(static_cast<int>(110 * unit), 0), ts, kTextColor);
    }
    at.y += dy;
    drawText(frame, "shots: " + std::to_string(info.shots_fired), at, ts, kTextColor);
    if (info.last_command) {
        at.y += dy;
        drawText(frame, "last: " + formatCommand(*info.last_command), at, ts,
                 info.shot_this_frame ? kShotColor : kTextColor);
    }
    if (info.shot_this_frame) {
        at.y += dy;
        drawText(frame, "SHOT!", at, ts * 1.4, kShotColor);
    }

    // Legend, bottom-left.
    cv::Point lg(static_cast<int>(10 * unit), size.height - static_cast<int>(12 * unit));
    std::string legend = "green: ball  grey: trail  blue: predicted path  red: predicted point";
    if (!std::isnan(info.table_y)) {
        legend += "  yellow: bounce";
    }
    drawText(frame, legend, lg, 0.42 * unit, kTextColor);
}
