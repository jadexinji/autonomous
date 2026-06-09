#include "OccupancyGrid.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace slam {

OccupancyGrid::OccupancyGrid(int widthCells, int heightCells, double resolution, Vec2 origin)
    : widthCells_(widthCells),
      heightCells_(heightCells),
      resolution_(resolution),
      origin_(origin),
      logOdds_(static_cast<std::size_t>(widthCells * heightCells), 0) {}

void OccupancyGrid::insertScan(const Pose2D& pose, const ScanPoints& scan) {
    int robotX = 0;
    int robotY = 0;
    if (!worldToGrid({pose.x, pose.y}, robotX, robotY)) {
        return;
    }

    for (const Vec2& point : scan) {
        const Vec2 worldPoint = transformPoint(point, pose);
        int hitX = 0;
        int hitY = 0;
        if (!worldToGrid(worldPoint, hitX, hitY)) {
            continue;
        }

        traceFreeCells(robotX, robotY, hitX, hitY);
        updateCell(hitX, hitY, 7);
    }
}

cv::Mat OccupancyGrid::render() const {
    cv::Mat image(heightCells_, widthCells_, CV_8UC3, cv::Scalar(232, 234, 237));

    for (int y = 0; y < heightCells_; ++y) {
        for (int x = 0; x < widthCells_; ++x) {
            const int value = logOdds_[index(x, y)];
            cv::Vec3b color;
            if (value > 6) {
                color = cv::Vec3b(46, 52, 64);
            } else if (value < -4) {
                color = cv::Vec3b(248, 249, 250);
            } else {
                color = cv::Vec3b(220, 224, 228);
            }
            image.at<cv::Vec3b>(heightCells_ - 1 - y, x) = color;
        }
    }

    return image;
}

cv::Point OccupancyGrid::worldToImage(const Vec2& point) const {
    int gridX = 0;
    int gridY = 0;
    if (!worldToGrid(point, gridX, gridY)) {
        return {-1, -1};
    }
    return {gridX, heightCells_ - 1 - gridY};
}

bool OccupancyGrid::worldToGrid(const Vec2& point, int& gridX, int& gridY) const {
    gridX = static_cast<int>(std::floor((point.x - origin_.x) / resolution_));
    gridY = static_cast<int>(std::floor((point.y - origin_.y) / resolution_));
    return inBounds(gridX, gridY);
}

int OccupancyGrid::widthCells() const {
    return widthCells_;
}

int OccupancyGrid::heightCells() const {
    return heightCells_;
}

double OccupancyGrid::resolution() const {
    return resolution_;
}

Vec2 OccupancyGrid::origin() const {
    return origin_;
}

bool OccupancyGrid::inBounds(int gridX, int gridY) const {
    return gridX >= 0 && gridY >= 0 && gridX < widthCells_ && gridY < heightCells_;
}

int OccupancyGrid::index(int gridX, int gridY) const {
    return gridY * widthCells_ + gridX;
}

void OccupancyGrid::updateCell(int gridX, int gridY, int delta) {
    if (!inBounds(gridX, gridY)) {
        return;
    }
    int& cell = logOdds_[index(gridX, gridY)];
    cell = std::clamp(cell + delta, -28, 42);
}

void OccupancyGrid::traceFreeCells(int startX, int startY, int endX, int endY) {
    int x = startX;
    int y = startY;
    const int dx = std::abs(endX - startX);
    const int dy = std::abs(endY - startY);
    const int stepX = startX < endX ? 1 : -1;
    const int stepY = startY < endY ? 1 : -1;
    int error = dx - dy;

    while (x != endX || y != endY) {
        updateCell(x, y, -2);
        const int twiceError = 2 * error;
        if (twiceError > -dy) {
            error -= dy;
            x += stepX;
        }
        if (twiceError < dx) {
            error += dx;
            y += stepY;
        }
    }
}

}  // namespace slam
