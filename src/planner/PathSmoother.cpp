#include "planner/PathSmoother.h"

#include <algorithm>
#include <cmath>

std::vector<TrajectoryPoint> PathSmoother::smooth(const GridMap& map, const std::vector<Point>& gridPath) const {
    if (gridPath.empty()) {
        return {};
    }

    std::vector<TrajectoryPoint> smoothed = shortcut(map, gridPath);
    for (int i = 0; i < 2; ++i) {
        const std::vector<TrajectoryPoint> candidate = chaikin(smoothed);
        if (isPathValid(map, candidate)) {
            smoothed = candidate;
        }
    }

    const std::vector<TrajectoryPoint> sampled = resample(smoothed, 0.45);
    return isPathValid(map, sampled) ? sampled : smoothed;
}

bool PathSmoother::hasLineOfSight(const GridMap& map, const TrajectoryPoint& a, const TrajectoryPoint& b) const {
    const double length = distance(a.x, a.y, b.x, b.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.1)));

    for (int i = 0; i <= steps; ++i) {
        const double ratio = static_cast<double>(i) / steps;
        const double x = a.x + (b.x - a.x) * ratio;
        const double y = a.y + (b.y - a.y) * ratio;
        if (map.isObstacle(static_cast<int>(std::floor(x)), static_cast<int>(std::floor(y)))) {
            return false;
        }
    }

    return true;
}

bool PathSmoother::isPathValid(const GridMap& map, const std::vector<TrajectoryPoint>& path) const {
    if (path.empty()) {
        return false;
    }

    for (const TrajectoryPoint& point : path) {
        if (map.isObstacle(static_cast<int>(std::floor(point.x)), static_cast<int>(std::floor(point.y)))) {
            return false;
        }
    }

    for (size_t i = 1; i < path.size(); ++i) {
        if (!hasLineOfSight(map, path[i - 1], path[i])) {
            return false;
        }
    }

    return true;
}

std::vector<TrajectoryPoint> PathSmoother::shortcut(const GridMap& map, const std::vector<Point>& gridPath) const {
    std::vector<TrajectoryPoint> result;
    size_t current = 0;
    result.push_back({gridPath.front().x + 0.5, gridPath.front().y + 0.5});

    while (current < gridPath.size() - 1) {
        size_t next = current + 1;
        for (size_t candidate = gridPath.size() - 1; candidate > current; --candidate) {
            const TrajectoryPoint from{gridPath[current].x + 0.5, gridPath[current].y + 0.5};
            const TrajectoryPoint to{gridPath[candidate].x + 0.5, gridPath[candidate].y + 0.5};
            if (hasLineOfSight(map, from, to)) {
                next = candidate;
                break;
            }
        }

        result.push_back({gridPath[next].x + 0.5, gridPath[next].y + 0.5});
        current = next;
    }

    return result;
}

std::vector<TrajectoryPoint> PathSmoother::chaikin(const std::vector<TrajectoryPoint>& path) const {
    if (path.size() < 3) {
        return path;
    }

    std::vector<TrajectoryPoint> result;
    result.reserve(path.size() * 2);
    result.push_back(path.front());

    for (size_t i = 0; i < path.size() - 1; ++i) {
        const TrajectoryPoint& a = path[i];
        const TrajectoryPoint& b = path[i + 1];
        result.push_back({a.x * 0.75 + b.x * 0.25, a.y * 0.75 + b.y * 0.25});
        result.push_back({a.x * 0.25 + b.x * 0.75, a.y * 0.25 + b.y * 0.75});
    }

    result.push_back(path.back());
    return result;
}

std::vector<TrajectoryPoint> PathSmoother::resample(const std::vector<TrajectoryPoint>& path, double spacing) const {
    if (path.size() < 2) {
        return path;
    }

    std::vector<TrajectoryPoint> result;
    result.push_back(path.front());

    for (size_t i = 1; i < path.size(); ++i) {
        const TrajectoryPoint& a = path[i - 1];
        const TrajectoryPoint& b = path[i];
        const double length = distance(a.x, a.y, b.x, b.y);
        const int steps = std::max(1, static_cast<int>(std::ceil(length / spacing)));

        for (int step = 1; step <= steps; ++step) {
            const double ratio = static_cast<double>(step) / steps;
            result.push_back({a.x + (b.x - a.x) * ratio, a.y + (b.y - a.y) * ratio});
        }
    }

    return result;
}
