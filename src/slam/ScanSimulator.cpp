#include "ScanSimulator.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace slam {

namespace {

double cross(const Vec2& lhs, const Vec2& rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

double angleBetween(const Vec2& from, const Vec2& to) {
    return std::atan2(to.y - from.y, to.x - from.x);
}

}  // namespace

ScanSimulator::ScanSimulator(std::vector<LineSegment> worldSegments)
    : worldSegments_(std::move(worldSegments)) {}

ScanPoints ScanSimulator::scan(const Pose2D& pose, const ScanConfig& config) const {
    ScanPoints points;
    points.reserve(static_cast<std::size_t>((config.maxAngle - config.minAngle) / config.angleStep) + 1);

    int beamIndex = 0;
    for (double localAngle = config.minAngle; localAngle <= config.maxAngle; localAngle += config.angleStep, ++beamIndex) {
        const double worldAngle = pose.yaw + localAngle;
        const Vec2 rayDirection{std::cos(worldAngle), std::sin(worldAngle)};

        double nearestDistance = config.maxRange;
        bool hasHit = false;
        for (const LineSegment& segment : worldSegments_) {
            double distance = 0.0;
            if (intersectRayWithSegment({pose.x, pose.y}, rayDirection, segment, distance) &&
                distance >= config.minRange && distance < nearestDistance) {
                nearestDistance = distance;
                hasHit = true;
            }
        }

        if (!hasHit) {
            continue;
        }

        const double noise = config.deterministicNoise * std::sin(0.37 * beamIndex + 0.11 * pose.x - 0.07 * pose.y);
        const double range = std::clamp(nearestDistance + noise, config.minRange, config.maxRange);
        points.push_back({range * std::cos(localAngle), range * std::sin(localAngle)});
    }

    return points;
}

const std::vector<LineSegment>& ScanSimulator::worldSegments() const {
    return worldSegments_;
}

std::vector<LineSegment> ScanSimulator::createDemoWorld() {
    return {
        {{0.0, 0.0}, {18.0, 0.0}},
        {{18.0, 0.0}, {18.0, 12.0}},
        {{18.0, 12.0}, {0.0, 12.0}},
        {{0.0, 12.0}, {0.0, 0.0}},
        {{4.0, 1.0}, {4.0, 6.8}},
        {{4.0, 8.2}, {4.0, 11.0}},
        {{8.0, 0.8}, {8.0, 4.6}},
        {{8.0, 6.2}, {8.0, 11.2}},
        {{12.5, 1.2}, {12.5, 7.5}},
        {{12.5, 9.0}, {12.5, 11.2}},
        {{14.2, 4.0}, {17.2, 4.0}},
        {{1.5, 7.0}, {6.2, 7.0}},
        {{10.0, 8.4}, {15.8, 8.4}},
        {{2.0, 2.4}, {3.0, 2.4}},
        {{3.0, 2.4}, {3.0, 3.4}},
        {{3.0, 3.4}, {2.0, 3.4}},
        {{2.0, 3.4}, {2.0, 2.4}},
        {{14.8, 9.4}, {16.2, 9.4}},
        {{16.2, 9.4}, {16.2, 10.6}},
        {{16.2, 10.6}, {14.8, 10.6}},
        {{14.8, 10.6}, {14.8, 9.4}}
    };
}

bool ScanSimulator::intersectRayWithSegment(
    const Vec2& rayOrigin,
    const Vec2& rayDirection,
    const LineSegment& segment,
    double& distance) const {
    const Vec2 segmentVector = segment.end - segment.start;
    const double denominator = cross(rayDirection, segmentVector);
    if (std::abs(denominator) < 1e-9) {
        return false;
    }

    const Vec2 startDelta = segment.start - rayOrigin;
    const double rayT = cross(startDelta, segmentVector) / denominator;
    const double segmentT = cross(startDelta, rayDirection) / denominator;

    if (rayT < 0.0 || segmentT < 0.0 || segmentT > 1.0) {
        return false;
    }

    distance = rayT;
    return true;
}

std::vector<Pose2D> createDemoTrajectory() {
    const std::vector<Vec2> waypoints = {
        {2.0, 1.8},
        {6.8, 2.0},
        {10.8, 3.1},
        {15.0, 5.4},
        {15.2, 8.0},
        {11.2, 9.8},
        {6.2, 9.0},
        {2.7, 6.0},
        {2.2, 3.2}
    };

    std::vector<Pose2D> trajectory;
    constexpr double stepLength = 0.22;

    for (std::size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const Vec2 start = waypoints[i];
        const Vec2 end = waypoints[i + 1];
        const Vec2 segment = end - start;
        const double length = norm(segment);
        const int steps = std::max(1, static_cast<int>(std::ceil(length / stepLength)));
        const double yaw = angleBetween(start, end);

        for (int step = 0; step < steps; ++step) {
            const double t = static_cast<double>(step) / steps;
            trajectory.push_back({
                start.x + segment.x * t,
                start.y + segment.y * t,
                yaw
            });
        }
    }

    const Vec2 last = waypoints.back();
    trajectory.push_back({last.x, last.y, trajectory.empty() ? 0.0 : trajectory.back().yaw});
    return trajectory;
}

}  // namespace slam
