#pragma once

#include "common.h"
#include "map/GridMap.h"

#include <vector>

class AStarPlanner {
public:
    explicit AStarPlanner(bool allowDiagonal = true);

    std::vector<Point> plan(const GridMap& map, const Point& start, const Point& goal) const;

private:
    bool allowDiagonal_;

    double heuristic(const Point& a, const Point& b) const;
    std::vector<Point> neighbors(const GridMap& map, const Point& point) const;
};
