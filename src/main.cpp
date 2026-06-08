#include "common.h"
#include "map/GridMap.h"
#include "obstacle/Obstacle.h"
#include "perception/VideoPerception.h"
#include "planner/AStar.h"
#include "planner/DWA.h"
#include "planner/PathSmoother.h"
#include "planner/PurePursuit.h"
#include "simulation/SimulationConfig.h"
#include "vehicle/Vehicle.h"
#include "visualization/Viewer.h"

#include <algorithm>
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

std::vector<Obstacle> mapDetectionsToObstacles(const std::vector<PerceptionDetection>& detections, int mapWidth, int mapHeight) {
    std::vector<Obstacle> result;
    for (const PerceptionDetection& detection : detections) {
        if (detection.frameSize.width <= 0 || detection.frameSize.height <= 0) {
            continue;
        }

        const double centerX = detection.box.x + detection.box.width * 0.5;
        const double centerY = detection.box.y + detection.box.height * 0.5;
        const double mapX = std::clamp(centerX / detection.frameSize.width * mapWidth, 0.5, mapWidth - 0.5);
        const double mapY = std::clamp(centerY / detection.frameSize.height * mapHeight, 0.5, mapHeight - 0.5);
        const double radius = std::clamp(std::sqrt(detection.area) / detection.frameSize.width * mapWidth * 0.35, 0.45, 1.2);
        result.push_back({mapX, mapY, 0.0, 0.0, radius});
    }
    return result;
}
}

int main(int argc, char** argv) {
    const bool headless = hasFlag(argc, argv, "--headless");
    const std::string snapshotFile = parseValueAfterFlag(argc, argv, "--snapshot");
    const std::string videoSource = parseValueAfterFlag(argc, argv, "--video");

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
    std::unique_ptr<VideoPerception> videoPerception;
    if (!videoSource.empty()) {
        videoPerception = std::make_unique<VideoPerception>(videoSource, !headless);
        if (!videoPerception->isOpen()) {
            std::cerr << "Failed to open video source: " << videoSource << std::endl;
            return 1;
        }
    }

    std::vector<Obstacle> dynamicObstacles = config.obstacles;

    bool reachedGoal = false;
    cv::Mat lastFrame;
    std::vector<TrajectoryPoint> vehicleHistory;
    vehicleHistory.push_back({vehicle.pose().x, vehicle.pose().y});

    for (int step = 0; step < config.maxSteps; ++step) {
        std::vector<Obstacle> perceptionObstacles;
        if (videoPerception) {
            const std::vector<PerceptionDetection> detections = videoPerception->processNextFrame();
            perceptionObstacles = mapDetectionsToObstacles(detections, map.width(), map.height());
        }

        for (Obstacle& obstacle : dynamicObstacles) {
            obstacle.update(config.dt, map.width(), map.height());
        }
        std::vector<Obstacle> planningObstacles = dynamicObstacles;
        planningObstacles.insert(planningObstacles.end(), perceptionObstacles.begin(), perceptionObstacles.end());

        std::vector<TrajectoryPoint> localTrajectory;
        const ControlCommand trackingCommand = purePursuit.plan(vehicle, smoothedPath);
        const ControlCommand command = dwa.plan(vehicle, map, planningObstacles, smoothedPath, trackingCommand, localTrajectory);
        vehicle.update(command.acceleration, command.angularVelocity, config.dt);

        const Pose pose = vehicle.pose();
        vehicleHistory.push_back({pose.x, pose.y});
        if (map.isObstacle(static_cast<int>(std::floor(pose.x)), static_cast<int>(std::floor(pose.y)))) {
            std::cerr << "Collision with static obstacle at pose (" << pose.x << ", " << pose.y
                      << "), grid (" << static_cast<int>(std::floor(pose.x)) << ", "
                      << static_cast<int>(std::floor(pose.y)) << ")." << std::endl;
            return 2;
        }
        for (const Obstacle& obstacle : planningObstacles) {
            if (distance(pose.x, pose.y, obstacle.x, obstacle.y) < obstacle.radius + 0.35) {
                std::cerr << "Collision with dynamic obstacle." << std::endl;
                return 3;
            }
        }
        reachedGoal = distance(pose.x, pose.y, config.goal.x + 0.5, config.goal.y + 0.5) < config.goalTolerance;

        if (viewer) {
            lastFrame = viewer->render(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, planningObstacles, vehicle, config.start, config.goal, reachedGoal);
            if (!headless && !viewer->draw(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, planningObstacles, vehicle, config.start, config.goal, reachedGoal)) {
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
