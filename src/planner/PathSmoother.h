#pragma once

#include "common.h"
#include "map/GridMap.h"

#include <vector>

class PathSmoother {
public:
    std::vector<TrajectoryPoint> smooth(const GridMap& map, const std::vector<Point>& gridPath) const;

private:
    bool hasLineOfSight(const GridMap& map, const TrajectoryPoint& a, const TrajectoryPoint& b) const;
    bool isPathValid(const GridMap& map, const std::vector<TrajectoryPoint>& path) const;
    std::vector<TrajectoryPoint> shortcut(const GridMap& map, const std::vector<Point>& gridPath) const;
    std::vector<TrajectoryPoint> chaikin(const std::vector<TrajectoryPoint>& path) const;
    std::vector<TrajectoryPoint> resample(const std::vector<TrajectoryPoint>& path, double spacing) const;
};
