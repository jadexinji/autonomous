#pragma once

#include "common.h"
#include "map/GridMap.h"
#include "obstacle/Obstacle.h"
#include "planner/DWA.h"
#include "vehicle/Vehicle.h"

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

class Viewer {
public:
    explicit Viewer(int cellSize, bool showWindow = true);

    cv::Mat render(const GridMap& map,
                   const std::vector<Point>& globalPath,
                   const std::vector<TrajectoryPoint>& smoothedPath,
                   const std::vector<TrajectoryPoint>& localTrajectory,
                   const std::vector<TrajectoryPoint>& vehicleHistory,
                   const std::vector<Obstacle>& obstacles,
                   const Vehicle& vehicle,
                   const Point& start,
                   const Point& goal,
                   bool reachedGoal);

    bool draw(const GridMap& map,
              const std::vector<Point>& globalPath,
              const std::vector<TrajectoryPoint>& smoothedPath,
              const std::vector<TrajectoryPoint>& localTrajectory,
              const std::vector<TrajectoryPoint>& vehicleHistory,
              const std::vector<Obstacle>& obstacles,
              const Vehicle& vehicle,
              const Point& start,
              const Point& goal,
              bool reachedGoal);

private:
    int cellSize_;
    bool showWindow_;
    std::string windowName_;

    cv::Point toPixel(double x, double y) const;
};
