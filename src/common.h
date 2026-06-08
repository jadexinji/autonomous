#pragma once

#include <cmath>

constexpr double kPi = 3.14159265358979323846;

struct Point {
    int x = 0;
    int y = 0;

    bool operator==(const Point& other) const {
        return x == other.x && y == other.y;
    }
};

struct Pose {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

struct TrajectoryPoint {
    double x = 0.0;
    double y = 0.0;
};

struct ControlCommand {
    double acceleration = 0.0;
    double angularVelocity = 0.0;
};

inline double distance(double x1, double y1, double x2, double y2) {
    const double dx = x1 - x2;
    const double dy = y1 - y2;
    return std::sqrt(dx * dx + dy * dy);
}

inline double normalizeAngle(double angle) {
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    while (angle < -kPi) {
        angle += 2.0 * kPi;
    }
    return angle;
}
