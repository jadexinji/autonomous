#pragma once

#include "OccupancyGrid.h"

#include <opencv2/opencv.hpp>

#include <vector>

namespace slam {

class SlamViewer {
public:
    cv::Mat render(
        const OccupancyGrid& grid,
        const std::vector<Pose2D>& truthTrajectory,
        const std::vector<Pose2D>& odometryTrajectory,
        const std::vector<Pose2D>& slamTrajectory,
        const ScanPoints& latestScan) const;

private:
    void drawTrajectory(
        cv::Mat& image,
        const OccupancyGrid& grid,
        const std::vector<Pose2D>& trajectory,
        const cv::Scalar& color,
        int thickness) const;
};

}  // namespace slam
