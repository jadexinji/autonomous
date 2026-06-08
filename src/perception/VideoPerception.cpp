#include "perception/VideoPerception.h"

#include <algorithm>
#include <cctype>

namespace {
bool isInteger(const std::string& value) {
    return !value.empty() && std::all_of(value.begin(), value.end(), [](unsigned char c) {
        return std::isdigit(c);
    });
}
}

VideoPerception::VideoPerception(const std::string& source, bool showWindow)
    : showWindow_(showWindow), windowName_("Video Perception") {
    if (isInteger(source)) {
        capture_.open(std::stoi(source));
    } else {
        capture_.open(source);
    }

    if (showWindow_ && capture_.isOpened()) {
        cv::namedWindow(windowName_, cv::WINDOW_AUTOSIZE);
    }
}

bool VideoPerception::isOpen() const {
    return capture_.isOpened();
}

std::vector<PerceptionDetection> VideoPerception::processNextFrame() {
    if (!capture_.isOpened()) {
        return {};
    }

    cv::Mat frame;
    if (!capture_.read(frame)) {
        capture_.set(cv::CAP_PROP_POS_FRAMES, 0);
        if (!capture_.read(frame)) {
            return {};
        }
    }

    std::vector<PerceptionDetection> detections = detectRedObjects(frame);
    if (showWindow_) {
        drawDetections(frame, detections);
        cv::imshow(windowName_, frame);
        cv::waitKey(1);
    }

    return detections;
}

std::vector<PerceptionDetection> VideoPerception::detectRedObjects(const cv::Mat& frame) const {
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat lowerRed;
    cv::Mat upperRed;
    cv::inRange(hsv, cv::Scalar(0, 80, 80), cv::Scalar(10, 255, 255), lowerRed);
    cv::inRange(hsv, cv::Scalar(170, 80, 80), cv::Scalar(180, 255, 255), upperRed);

    cv::Mat mask = lowerRed | upperRed;
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat(), cv::Point(-1, -1), 1);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat(), cv::Point(-1, -1), 2);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<PerceptionDetection> detections;
    for (const std::vector<cv::Point>& contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < 250.0) {
            continue;
        }

        detections.push_back({cv::boundingRect(contour), "red object", area, frame.size()});
    }

    return detections;
}

void VideoPerception::drawDetections(cv::Mat& frame, const std::vector<PerceptionDetection>& detections) const {
    for (const PerceptionDetection& detection : detections) {
        cv::rectangle(frame, detection.box, cv::Scalar(0, 255, 255), 2);
        cv::putText(frame,
                    detection.label,
                    cv::Point(detection.box.x, std::max(20, detection.box.y - 6)),
                    cv::FONT_HERSHEY_SIMPLEX,
                    0.55,
                    cv::Scalar(0, 255, 255),
                    2);
    }

    cv::putText(frame,
                "Detected red objects: " + std::to_string(detections.size()),
                cv::Point(12, 26),
                cv::FONT_HERSHEY_SIMPLEX,
                0.7,
                cv::Scalar(255, 255, 255),
                2);
}
