#include "common.h"
#include "map/GridMap.h"
#include "obstacle/Obstacle.h"
#include "planner/AStar.h"
#include "planner/DWA.h"
#include "planner/PathSmoother.h"
#include "planner/PurePursuit.h"
#include "simulation/SimulationConfig.h"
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

std::string parseConfigFile(int argc, char** argv) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--config") {
            return argv[i + 1];
        }
    }
    return "config/demo_config.txt";
}

std::string parseValueAfterFlag(int argc, char** argv, const std::string& flag) {
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == flag) {
            return argv[i + 1];
        }
    }
    return "";
}
}

int main(int argc, char** argv) {
    const bool headless = hasFlag(argc, argv, "--headless");
    const std::string snapshotFile = parseValueAfterFlag(argc, argv, "--snapshot");

    SimulationConfig config;
    try {
        config = SimulationConfig::loadFromFile(parseConfigFile(argc, argv));
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }

    const std::string mapFile = hasFlag(argc, argv, "--map") ? parseMapFile(argc, argv) : config.mapFile;
    GridMap map(0, 0);
    try {
        map = GridMap::loadFromFile(mapFile);
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }

    AStarPlanner astar(true);
    const std::vector<Point> globalPath = astar.plan(map, config.start, config.goal);
    if (globalPath.empty()) {
        std::cerr << "Failed to find a global path." << std::endl;
        return 1;
    }
    PathSmoother pathSmoother;
    const std::vector<TrajectoryPoint> smoothedPath = pathSmoother.smooth(map, globalPath);

    Vehicle vehicle(config.start.x + 0.5, config.start.y + 0.5, 0.0, 0.0);
    PurePursuitPlanner purePursuit;
    DWAPlanner dwa;
    std::unique_ptr<Viewer> viewer;
    if (!headless || !snapshotFile.empty()) {
        viewer = std::make_unique<Viewer>(22, !headless);
    }

    std::vector<Obstacle> obstacles = config.obstacles;

    bool reachedGoal = false;
    cv::Mat lastFrame;
    std::vector<TrajectoryPoint> vehicleHistory;
    vehicleHistory.push_back({vehicle.pose().x, vehicle.pose().y});

    for (int step = 0; step < config.maxSteps; ++step) {
        for (Obstacle& obstacle : obstacles) {
            obstacle.update(config.dt, map.width(), map.height());
        }

        std::vector<TrajectoryPoint> localTrajectory;
        const ControlCommand trackingCommand = purePursuit.plan(vehicle, smoothedPath);
        const ControlCommand command = dwa.plan(vehicle, map, obstacles, smoothedPath, trackingCommand, localTrajectory);
        vehicle.update(command.acceleration, command.angularVelocity, config.dt);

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
        reachedGoal = distance(pose.x, pose.y, config.goal.x + 0.5, config.goal.y + 0.5) < config.goalTolerance;

        if (viewer) {
            lastFrame = viewer->render(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, obstacles, vehicle, config.start, config.goal, reachedGoal);
            if (!headless && !viewer->draw(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, obstacles, vehicle, config.start, config.goal, reachedGoal)) {
                break;
            }
        }

        if (reachedGoal) {
            if (viewer && !headless) {
                cv::waitKey(0);
            }
            break;
        }
    }

    const Pose finalPose = vehicle.pose();
    std::cout << (reachedGoal ? "Goal reached." : "Goal not reached.")
              << " Final pose: (" << finalPose.x << ", " << finalPose.y << ")" << std::endl;
    if (!snapshotFile.empty() && !lastFrame.empty()) {
        cv::imwrite(snapshotFile, lastFrame);
        std::cout << "Saved snapshot: " << snapshotFile << std::endl;
    }
    return reachedGoal ? 0 : 4;
}
