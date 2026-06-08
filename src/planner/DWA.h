#pragma once

#include "common.h"
#include "map/GridMap.h"
#include "obstacle/Obstacle.h"
#include "vehicle/Vehicle.h"

#include <vector>

class DWAPlanner {
public:
    DWAPlanner();

    ControlCommand plan(const Vehicle& vehicle,
                        const GridMap& map,
                        const std::vector<Obstacle>& obstacles,
                        const std::vector<TrajectoryPoint>& referencePath,
                        const ControlCommand& trackingCommand,
                        std::vector<TrajectoryPoint>& bestTrajectory) const;

private:
    double maxSpeed_;
    double minSpeed_;
    double maxAngularVelocity_;
    double maxAcceleration_;
    double dt_;
    double predictTime_;

    double scoreTrajectory(const Pose& startPose,
                           double startVelocity,
                           double targetVelocity,
                           double angularVelocity,
                           const GridMap& map,
                           const std::vector<Obstacle>& obstacles,
                           const std::vector<TrajectoryPoint>& referencePath,
                           const ControlCommand& trackingCommand,
                           const TrajectoryPoint& localGoal,
                           std::vector<TrajectoryPoint>& trajectory) const;

    TrajectoryPoint chooseLocalGoal(const Pose& pose, const std::vector<TrajectoryPoint>& referencePath) const;
    double staticClearance(const GridMap& map, double x, double y) const;
    double pathDistance(const std::vector<TrajectoryPoint>& referencePath, double x, double y) const;
};
