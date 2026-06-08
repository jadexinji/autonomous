#pragma once

#include "common.h"
#include "vehicle/Vehicle.h"

#include <vector>

class PurePursuitPlanner {
public:
    PurePursuitPlanner();

    ControlCommand plan(const Vehicle& vehicle, const std::vector<TrajectoryPoint>& referencePath) const;

private:
    double targetSpeed_;
    double lookaheadDistance_;
    double maxAngularVelocity_;
    double maxAcceleration_;

    TrajectoryPoint findLookaheadPoint(const Pose& pose, const std::vector<TrajectoryPoint>& referencePath) const;
};
