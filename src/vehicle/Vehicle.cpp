#include "vehicle/Vehicle.h"

#include <algorithm>
#include <cmath>

Vehicle::Vehicle(double x, double y, double yaw, double velocity)
    : pose_{x, y, yaw}, velocity_(velocity) {}

void Vehicle::update(double acceleration, double angularVelocity, double dt) {
    velocity_ = std::clamp(velocity_ + acceleration * dt, 0.0, 2.0);
    pose_.yaw = normalizeAngle(pose_.yaw + angularVelocity * dt);
    pose_.x += velocity_ * std::cos(pose_.yaw) * dt;
    pose_.y += velocity_ * std::sin(pose_.yaw) * dt;
}

Pose Vehicle::pose() const {
    return pose_;
}

double Vehicle::velocity() const {
    return velocity_;
}
