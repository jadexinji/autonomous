#include "planner/PurePursuit.h"

#include <algorithm>
#include <cmath>
#include <limits>

PurePursuitPlanner::PurePursuitPlanner()
    : targetSpeed_(1.6),
      lookaheadDistance_(2.0),
      maxAngularVelocity_(1.0),
      maxAcceleration_(1.2) {}

ControlCommand PurePursuitPlanner::plan(const Vehicle& vehicle, const std::vector<TrajectoryPoint>& referencePath) const {
    const Pose pose = vehicle.pose();
    const TrajectoryPoint target = findLookaheadPoint(pose, referencePath);
    const double targetAngle = std::atan2(target.y - pose.y, target.x - pose.x);
    const double alpha = normalizeAngle(targetAngle - pose.yaw);
    const double angularVelocity = std::clamp(2.0 * targetSpeed_ * std::sin(alpha) / lookaheadDistance_,
                                              -maxAngularVelocity_,
                                              maxAngularVelocity_);

    ControlCommand command;
    command.acceleration = std::clamp(targetSpeed_ - vehicle.velocity(), -maxAcceleration_, maxAcceleration_);
    command.angularVelocity = angularVelocity;
    return command;
}

TrajectoryPoint PurePursuitPlanner::findLookaheadPoint(const Pose& pose, const std::vector<TrajectoryPoint>& referencePath) const {
    if (referencePath.empty()) {
        return {pose.x, pose.y};
    }

    int nearestIndex = 0;
    double nearestDistance = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(referencePath.size()); ++i) {
        const double d = distance(pose.x, pose.y, referencePath[i].x, referencePath[i].y);
        if (d < nearestDistance) {
            nearestDistance = d;
            nearestIndex = i;
        }
    }

    for (int i = nearestIndex; i < static_cast<int>(referencePath.size()); ++i) {
        if (distance(pose.x, pose.y, referencePath[i].x, referencePath[i].y) >= lookaheadDistance_) {
            return referencePath[i];
        }
    }

    return referencePath.back();
}
