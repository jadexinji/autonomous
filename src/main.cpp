#include "common.h"
#include "map/GridMap.h"
#include "obstacle/Obstacle.h"
#include "planner/AStar.h"
#include "planner/DWA.h"
#include "planner/PathSmoother.h"
#include "vehicle/Vehicle.h"
#include "visualization/Viewer.h"

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
bool hasFlag(int argc, char** argv, const std::string& flag) {
    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == flag) {
            return true;
        }
    }
    return false;
}

std::string parseMapFile(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--map") {
            return argv[i + 1];
        }
    }
    return "maps/demo_map.txt";
}
}

int main(int argc, char** argv) {
    const bool headless = hasFlag(argc, argv, "--headless");

    const Point start{2, 2};
    const Point goal{56, 26};
    const std::string mapFile = parseMapFile(argc, argv);
    GridMap map(0, 0);
    try {
        map = GridMap::loadFromFile(mapFile);
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }

    AStarPlanner astar(true);
    const std::vector<Point> globalPath = astar.plan(map, start, goal);
    if (globalPath.empty()) {
        std::cerr << "Failed to find a global path." << std::endl;
        return 1;
    }
    PathSmoother pathSmoother;
    const std::vector<TrajectoryPoint> smoothedPath = pathSmoother.smooth(map, globalPath);

    Vehicle vehicle(start.x + 0.5, start.y + 0.5, 0.0, 0.0);
    DWAPlanner dwa;
    std::unique_ptr<Viewer> viewer;
    if (!headless) {
        viewer = std::make_unique<Viewer>(22);
    }

    std::vector<Obstacle> obstacles = {
        {16.0, 15.0, 0.0, 0.45, 0.65},
        {34.0, 8.0, 0.0, 0.35, 0.65},
        {45.0, 22.0, 0.0, -0.40, 0.65},
    };

    const double dt = 0.2;
    bool reachedGoal = false;
    std::vector<TrajectoryPoint> vehicleHistory;
    vehicleHistory.push_back({vehicle.pose().x, vehicle.pose().y});

    for (int step = 0; step < 1200; ++step) {
        for (Obstacle& obstacle : obstacles) {
            obstacle.update(dt, map.width(), map.height());
        }

        std::vector<TrajectoryPoint> localTrajectory;
        const ControlCommand command = dwa.plan(vehicle, map, obstacles, smoothedPath, localTrajectory);
        vehicle.update(command.acceleration, command.angularVelocity, dt);

        const Pose pose = vehicle.pose();
        vehicleHistory.push_back({pose.x, pose.y});
        if (map.isObstacle(static_cast<int>(std::floor(pose.x)), static_cast<int>(std::floor(pose.y)))) {
            std::cerr << "Collision with static obstacle at pose (" << pose.x << ", " << pose.y
                      << "), grid (" << static_cast<int>(std::floor(pose.x)) << ", "
                      << static_cast<int>(std::floor(pose.y)) << ")." << std::endl;
            return 2;
        }
        for (const Obstacle& obstacle : obstacles) {
            if (distance(pose.x, pose.y, obstacle.x, obstacle.y) < obstacle.radius + 0.35) {
                std::cerr << "Collision with dynamic obstacle." << std::endl;
                return 3;
            }
        }
        reachedGoal = distance(pose.x, pose.y, goal.x + 0.5, goal.y + 0.5) < 0.9;

        if (viewer && !viewer->draw(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, obstacles, vehicle, start, goal, reachedGoal)) {
            break;
        }

        if (reachedGoal) {
            if (viewer) {
                cv::waitKey(900);
            }
            break;
        }
    }

    const Pose finalPose = vehicle.pose();
    std::cout << (reachedGoal ? "Goal reached." : "Goal not reached.")
              << " Final pose: (" << finalPose.x << ", " << finalPose.y << ")" << std::endl;
    return 0;
}
