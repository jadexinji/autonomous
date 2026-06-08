#pragma once

#include <opencv2/opencv.hpp>

#include <string>
#include <vector>

struct PerceptionDetection {
    cv::Rect box;
    std::string label;
    double area = 0.0;
    cv::Size frameSize;
};

class VideoPerception {
public:
    explicit VideoPerception(const std::string& source, bool showWindow = true);

    bool isOpen() const;
    std::vector<PerceptionDetection> processNextFrame();

private:
    cv::VideoCapture capture_;
    bool showWindow_;
    std::string windowName_;

    std::vector<PerceptionDetection> detectRedObjects(const cv::Mat& frame) const;
    void drawDetections(cv::Mat& frame, const std::vector<PerceptionDetection>& detections) const;
};
