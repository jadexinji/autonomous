#include "planner/DWA.h"

#include <algorithm>
#include <cmath>
#include <limits>

DWAPlanner::DWAPlanner()
    : maxSpeed_(2.5),
      minSpeed_(0.0),
      maxAngularVelocity_(1.0),
      maxAcceleration_(1.4),
      dt_(0.2),
      predictTime_(1.4) {}

ControlCommand DWAPlanner::plan(const Vehicle& vehicle,
                                const GridMap& map,
                                const std::vector<Obstacle>& obstacles,
                                const std::vector<TrajectoryPoint>& referencePath,
                                const ControlCommand& trackingCommand,
                                std::vector<TrajectoryPoint>& bestTrajectory) const {
    const Pose pose = vehicle.pose();
    const double currentVelocity = vehicle.velocity();
    const TrajectoryPoint localGoal = chooseLocalGoal(pose, referencePath);

    double bestScore = -std::numeric_limits<double>::infinity();
    double bestVelocity = currentVelocity;
    double bestAngularVelocity = 0.0;
    bestTrajectory.clear();

    const double minVelocity = std::max(minSpeed_, currentVelocity - maxAcceleration_ * dt_);
    const double maxVelocity = std::min(maxSpeed_, currentVelocity + maxAcceleration_ * dt_);

    for (double velocity = minVelocity; velocity <= maxVelocity + 1e-6; velocity += 0.2) {
        for (double angularVelocity = -maxAngularVelocity_; angularVelocity <= maxAngularVelocity_ + 1e-6; angularVelocity += 0.2) {
            std::vector<TrajectoryPoint> trajectory;
            const double score = scoreTrajectory(pose, currentVelocity, velocity, angularVelocity, map, obstacles, referencePath, trackingCommand, localGoal, trajectory);
            if (score > bestScore) {
                bestScore = score;
                bestVelocity = velocity;
                bestAngularVelocity = angularVelocity;
                bestTrajectory = trajectory;
            }
        }
    }

    ControlCommand command;
    if (bestScore < -999.0) {
        command.acceleration = -maxAcceleration_;
        command.angularVelocity = 0.0;
        return command;
    }

    command.acceleration = std::clamp((bestVelocity - currentVelocity) / dt_, -maxAcceleration_, maxAcceleration_);
    command.angularVelocity = bestAngularVelocity;
    return command;
}

double DWAPlanner::scoreTrajectory(const Pose& startPose,
                                   double startVelocity,
                                   double targetVelocity,
                                   double angularVelocity,
                                   const GridMap& map,
                                   const std::vector<Obstacle>& obstacles,
                                   const std::vector<TrajectoryPoint>& referencePath,
                                   const ControlCommand& trackingCommand,
                                   const TrajectoryPoint& localGoal,
                                   std::vector<TrajectoryPoint>& trajectory) const {
    Pose pose = startPose;
    double velocity = startVelocity;
    double minDynamicClearance = std::numeric_limits<double>::infinity();
    double minStaticClearance = std::numeric_limits<double>::infinity();
    const double startGoalDistance = distance(startPose.x, startPose.y, localGoal.x, localGoal.y);

    for (double t = 0.0; t < predictTime_; t += dt_) {
        velocity += (targetVelocity - velocity) * 0.25;
        pose.yaw = normalizeAngle(pose.yaw + angularVelocity * dt_);
        pose.x += velocity * std::cos(pose.yaw) * dt_;
        pose.y += velocity * std::sin(pose.yaw) * dt_;
        trajectory.push_back({pose.x, pose.y});

        const double mapClearance = staticClearance(map, pose.x, pose.y);
        minStaticClearance = std::min(minStaticClearance, mapClearance);
        if (mapClearance < 0.20) {
            return -1000.0;
        }

        for (const Obstacle& obstacle : obstacles) {
            const double clearance = distance(pose.x, pose.y, obstacle.x, obstacle.y) - obstacle.radius;
            minDynamicClearance = std::min(minDynamicClearance, clearance);
            if (clearance < 0.65) {
                return -1000.0;
            }
        }
    }

    const double goalAngle = std::atan2(localGoal.y - pose.y, localGoal.x - pose.x);
    const double headingScore = 1.0 - std::abs(normalizeAngle(goalAngle - pose.yaw)) / kPi;
    const double dynamicScore = std::min(minDynamicClearance, 5.0) / 5.0;
    const double staticScore = std::min(minStaticClearance, 3.0) / 3.0;
    const double velocityScore = targetVelocity / maxSpeed_;
    const double endGoalDistance = distance(pose.x, pose.y, localGoal.x, localGoal.y);
    const double progressScore = std::clamp(startGoalDistance - endGoalDistance, -1.0, 1.0);
    const double trackingScore = 1.0 / (1.0 + pathDistance(referencePath, pose.x, pose.y));
    const double steeringError = std::abs(normalizeAngle(angularVelocity - trackingCommand.angularVelocity));
    const double purePursuitScore = 1.0 - std::min(steeringError / maxAngularVelocity_, 1.0);

    return purePursuitScore * 0.10 + trackingScore * 0.30 + progressScore * 0.25 + headingScore * 0.15 + staticScore * 0.10 + dynamicScore * 0.07 + velocityScore * 0.03;
}

TrajectoryPoint DWAPlanner::chooseLocalGoal(const Pose& pose, const std::vector<TrajectoryPoint>& referencePath) const {
    if (referencePath.empty()) {
        return {pose.x, pose.y};
    }

    int nearestIndex = 0;
    double bestDistance = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(referencePath.size()); ++i) {
        const double d = distance(pose.x, pose.y, referencePath[i].x, referencePath[i].y);
        if (d < bestDistance) {
            bestDistance = d;
            nearestIndex = i;
        }
    }

    const int lookaheadIndex = std::min(static_cast<int>(referencePath.size()) - 1, nearestIndex + 5);
    return referencePath[lookaheadIndex];
}

double DWAPlanner::staticClearance(const GridMap& map, double x, double y) const {
    if (x < 0.0 || x >= map.width() || y < 0.0 || y >= map.height()) {
        return -1.0;
    }

    const int centerX = static_cast<int>(std::floor(x));
    const int centerY = static_cast<int>(std::floor(y));
    if (map.isObstacle(centerX, centerY)) {
        return -1.0;
    }

    double minClearance = std::numeric_limits<double>::infinity();

    for (int gridY = centerY - 2; gridY <= centerY + 2; ++gridY) {
        for (int gridX = centerX - 2; gridX <= centerX + 2; ++gridX) {
            if (map.isObstacle(gridX, gridY)) {
                const double obstacleCenterX = gridX + 0.5;
                const double obstacleCenterY = gridY + 0.5;
                minClearance = std::min(minClearance, distance(x, y, obstacleCenterX, obstacleCenterY) - 0.5);
            }
        }
    }

    return minClearance;
}

double DWAPlanner::pathDistance(const std::vector<TrajectoryPoint>& referencePath, double x, double y) const {
    if (referencePath.empty()) {
        return 0.0;
    }

    double minDistance = std::numeric_limits<double>::infinity();
    for (const TrajectoryPoint& point : referencePath) {
        minDistance = std::min(minDistance, distance(x, y, point.x, point.y));
    }

    return minDistance;
}
