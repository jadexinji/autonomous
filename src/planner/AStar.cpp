#include "planner/AStar.h"

#include <algorithm>
#include <limits>
#include <queue>

namespace {
struct SearchNode {
    Point point;
    double g = 0.0;
    double f = 0.0;
};

struct CompareNode {
    bool operator()(const SearchNode& a, const SearchNode& b) const {
        return a.f > b.f;
    }
};

int indexFor(const GridMap& map, const Point& p) {
    return p.y * map.width() + p.x;
}
}

AStarPlanner::AStarPlanner(bool allowDiagonal) : allowDiagonal_(allowDiagonal) {}

std::vector<Point> AStarPlanner::plan(const GridMap& map, const Point& start, const Point& goal) const {
    if (!map.isFree(start.x, start.y) || !map.isFree(goal.x, goal.y)) {
        return {};
    }

    const int totalCells = map.width() * map.height();
    std::vector<double> gScore(totalCells, std::numeric_limits<double>::infinity());
    std::vector<Point> parent(totalCells, {-1, -1});
    std::vector<bool> closed(totalCells, false);
    std::priority_queue<SearchNode, std::vector<SearchNode>, CompareNode> open;

    const int startIndex = indexFor(map, start);
    gScore[startIndex] = 0.0;
    open.push({start, 0.0, heuristic(start, goal)});

    while (!open.empty()) {
        const SearchNode current = open.top();
        open.pop();

        const int currentIndex = indexFor(map, current.point);
        if (closed[currentIndex]) {
            continue;
        }
        closed[currentIndex] = true;

        if (current.point == goal) {
            std::vector<Point> path;
            Point cursor = goal;
            while (!(cursor == start)) {
                path.push_back(cursor);
                cursor = parent[indexFor(map, cursor)];
            }
            path.push_back(start);
            std::reverse(path.begin(), path.end());
            return path;
        }

        for (const Point& next : neighbors(map, current.point)) {
            const int nextIndex = indexFor(map, next);
            if (closed[nextIndex]) {
                continue;
            }

            const double stepCost = (next.x != current.point.x && next.y != current.point.y) ? 1.41421356237 : 1.0;
            const double tentativeG = gScore[currentIndex] + stepCost;
            if (tentativeG < gScore[nextIndex]) {
                parent[nextIndex] = current.point;
                gScore[nextIndex] = tentativeG;
                open.push({next, tentativeG, tentativeG + heuristic(next, goal)});
            }
        }
    }

    return {};
}

double AStarPlanner::heuristic(const Point& a, const Point& b) const {
    return distance(a.x, a.y, b.x, b.y);
}

std::vector<Point> AStarPlanner::neighbors(const GridMap& map, const Point& point) const {
    static const std::vector<Point> fourDirs = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
    };
    static const std::vector<Point> eightDirs = {
        {1, 0}, {-1, 0}, {0, 1}, {0, -1},
        {1, 1}, {1, -1}, {-1, 1}, {-1, -1},
    };

    const std::vector<Point>& dirs = allowDiagonal_ ? eightDirs : fourDirs;
    std::vector<Point> result;
    result.reserve(dirs.size());

    for (const Point& dir : dirs) {
        Point next{point.x + dir.x, point.y + dir.y};
        if (!map.isFree(next.x, next.y)) {
            continue;
        }

        const bool isDiagonal = dir.x != 0 && dir.y != 0;
        if (isDiagonal && (!map.isFree(point.x + dir.x, point.y) || !map.isFree(point.x, point.y + dir.y))) {
            continue;
        }

        result.push_back(next);
    }

    return result;
}
