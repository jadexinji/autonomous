#pragma once

#include "SlamTypes.h"

#include <vector>

namespace slam {

struct LineSegment {
    Vec2 start;
    Vec2 end;
};

struct ScanConfig {
    double minRange = 0.15;
    double maxRange = 8.0;
    double minAngle = -2.35619449019;
    double maxAngle = 2.35619449019;
    double angleStep = 0.02617993878;
    double deterministicNoise = 0.01;
};

class ScanSimulator {
public:
    explicit ScanSimulator(std::vector<LineSegment> worldSegments);

    ScanPoints scan(const Pose2D& pose, const ScanConfig& config) const;
    const std::vector<LineSegment>& worldSegments() const;

    static std::vector<LineSegment> createDemoWorld();

private:
    std::vector<LineSegment> worldSegments_;

    bool intersectRayWithSegment(
        const Vec2& rayOrigin,
        const Vec2& rayDirection,
        const LineSegment& segment,
        double& distance) const;
};

std::vector<Pose2D> createDemoTrajectory();

}  // namespace slam
