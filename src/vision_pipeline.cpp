#include "vision_pipeline.hpp"

#include <cmath>
#include <opencv2/imgproc.hpp>

namespace {

// Shape measurements for a closed contour, computed directly rather than with
// cv::contourArea / cv::arcLength / cv::moments, which some OpenCV versions
// keep in other headers or modules. Same formulas (shoelace / Green's theorem).
struct Shape {
    double area = 0.0;       // enclosed area, pixels^2
    double perimeter = 0.0;  // pixels
    double cx = 0.0;         // centroid
    double cy = 0.0;
};

Shape measure(const std::vector<cv::Point>& contour) {
    Shape s;
    const std::size_t n = contour.size();
    if (n == 0) {
        return s;
    }
    double a2 = 0.0;  // twice the signed area
    double sx = 0.0;
    double sy = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const cv::Point& p = contour[i];
        const cv::Point& q = contour[(i + 1) % n];
        const double cross = static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
        a2 += cross;
        sx += (p.x + q.x) * cross;
        sy += (p.y + q.y) * cross;
        s.perimeter += std::hypot(static_cast<double>(q.x - p.x), static_cast<double>(q.y - p.y));
    }
    s.area = std::abs(a2) / 2.0;
    if (a2 != 0.0) {
        s.cx = sx / (3.0 * a2);
        s.cy = sy / (3.0 * a2);
    }
    return s;
}

}  // namespace

std::optional<BallObservation> VisionPipeline::detectBall(const cv::Mat& frame, std::int64_t timestamp_ms,
                                                          cv::Mat* mask_out) const {
    if (frame.empty()) {
        return std::nullopt;
    }

    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask;
    cv::inRange(hsv, color_.low, color_.high, mask);
    if (mask_out) {
        mask.copyTo(*mask_out);
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    std::optional<cv::Point2f> center;

    for (const auto& contour : contours) {
        const Shape shape = measure(contour);
        if (shape.area < kMinBallArea || shape.area <= best_area) {
            continue;
        }
        const double circularity =
            shape.perimeter > 0.0 ? 4.0 * CV_PI * shape.area / (shape.perimeter * shape.perimeter) : 0.0;
        if (circularity >= kMinCircularity) {
            center = cv::Point2f(static_cast<float>(shape.cx), static_cast<float>(shape.cy));
            best_area = shape.area;
        }
    }

    if (!center) {
        return std::nullopt;
    }
    // Normalize so (0, 0) is the image centre and the edges are at +/-1.
    const double half_w = frame.cols / 2.0;
    const double half_h = frame.rows / 2.0;
    return BallObservation{(center->x - half_w) / half_w, (center->y - half_h) / half_h, timestamp_ms};
}
