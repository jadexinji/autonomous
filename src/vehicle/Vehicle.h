#pragma once

#include "common.h"

class Vehicle {
public:
    Vehicle(double x, double y, double yaw, double velocity);

    void update(double acceleration, double angularVelocity, double dt);

    Pose pose() const;
    double velocity() const;

private:
    Pose pose_;
    double velocity_;
};
