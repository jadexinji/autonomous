#pragma once

#include "SlamTypes.h"

#include <opencv2/opencv.hpp>

#include <vector>

namespace slam {

class OccupancyGrid {
public:
    OccupancyGrid(int widthCells, int heightCells, double resolution, Vec2 origin);

    void insertScan(const Pose2D& pose, const ScanPoints& scan);

    cv::Mat render() const;
    cv::Point worldToImage(const Vec2& point) const;
    bool worldToGrid(const Vec2& point, int& gridX, int& gridY) const;

    int widthCells() const;
    int heightCells() const;
    double resolution() const;
    Vec2 origin() const;

private:
    int widthCells_ = 0;
    int heightCells_ = 0;
    double resolution_ = 1.0;
    Vec2 origin_{};
    std::vector<int> logOdds_;

    bool inBounds(int gridX, int gridY) const;
    int index(int gridX, int gridY) const;
    void updateCell(int gridX, int gridY, int delta);
    void traceFreeCells(int startX, int startY, int endX, int endY);
};

}  // namespace slam
