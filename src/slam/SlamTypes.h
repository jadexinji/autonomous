#pragma once

#include "../common.h"

#include <cmath>
#include <vector>

namespace slam {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;
};

struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

using Transform2D = Pose2D;
using ScanPoints = std::vector<Vec2>;

inline Vec2 operator+(const Vec2& lhs, const Vec2& rhs) {
    return {lhs.x + rhs.x, lhs.y + rhs.y};
}

inline Vec2 operator-(const Vec2& lhs, const Vec2& rhs) {
    return {lhs.x - rhs.x, lhs.y - rhs.y};
}

inline Vec2 operator*(const Vec2& point, double scale) {
    return {point.x * scale, point.y * scale};
}

inline Vec2 operator/(const Vec2& point, double scale) {
    return {point.x / scale, point.y / scale};
}

inline double squaredNorm(const Vec2& point) {
    return point.x * point.x + point.y * point.y;
}

inline double norm(const Vec2& point) {
    return std::sqrt(squaredNorm(point));
}

inline Vec2 rotatePoint(const Vec2& point, double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    return {c * point.x - s * point.y, s * point.x + c * point.y};
}

inline Vec2 transformPoint(const Vec2& point, const Transform2D& transform) {
    const Vec2 rotated = rotatePoint(point, transform.yaw);
    return {rotated.x + transform.x, rotated.y + transform.y};
}

inline Pose2D composePose(const Pose2D& pose, const Transform2D& delta) {
    const Vec2 translation = rotatePoint({delta.x, delta.y}, pose.yaw);
    return {
        pose.x + translation.x,
        pose.y + translation.y,
        normalizeAngle(pose.yaw + delta.yaw)
    };
}

inline Transform2D composeTransform(const Transform2D& first, const Transform2D& second) {
    const Vec2 translation = rotatePoint({second.x, second.y}, first.yaw);
    return {
        first.x + translation.x,
        first.y + translation.y,
        normalizeAngle(first.yaw + second.yaw)
    };
}

inline Transform2D relativeTransform(const Pose2D& from, const Pose2D& to) {
    const Vec2 deltaWorld{to.x - from.x, to.y - from.y};
    const Vec2 deltaLocal = rotatePoint(deltaWorld, -from.yaw);
    return {
        deltaLocal.x,
        deltaLocal.y,
        normalizeAngle(to.yaw - from.yaw)
    };
}

}  // namespace slam
