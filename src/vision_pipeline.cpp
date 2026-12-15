#include "vision_pipeline.hpp"

#include <opencv2/imgproc.hpp>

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
        const double area = cv::contourArea(contour);
        if (area < kMinBallArea || area <= best_area) {
            continue;
        }
        const double perimeter = cv::arcLength(contour, true);
        const double circularity = perimeter > 0.0 ? 4.0 * CV_PI * area / (perimeter * perimeter) : 0.0;
        if (circularity >= kMinCircularity) {
            cv::Moments moments = cv::moments(contour);
            if (moments.m00 != 0.0) {
                center = cv::Point2f(
                    static_cast<float>(moments.m10 / moments.m00),
                    static_cast<float>(moments.m01 / moments.m00)
                );
                best_area = area;
            }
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
