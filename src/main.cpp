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
#include <string>
#include <vector>

namespace {
void buildDemoMap(GridMap& map, const Point& start, const Point& goal) {
    map.generateRandomObstacles(0.04, 7);

    map.addRectangle(8, 5, 10, 20);
    map.addRectangle(18, 0, 20, 14);
    map.addRectangle(28, 11, 30, 25);
    map.addRectangle(38, 5, 40, 22);
    map.addRectangle(48, 17, 50, 29);

    for (int y = 13; y <= 16; ++y) {
        map.clearCell(9, y);
        map.clearCell(19, y);
        map.clearCell(29, y);
        map.clearCell(39, y);
        map.clearCell(49, y);
    }

    for (int y = start.y - 2; y <= start.y + 2; ++y) {
        for (int x = start.x - 2; x <= start.x + 2; ++x) {
            map.clearCell(x, y);
        }
    }
    for (int y = goal.y - 2; y <= goal.y + 2; ++y) {
        for (int x = goal.x - 2; x <= goal.x + 2; ++x) {
            map.clearCell(x, y);
        }
    }
}
}

int main(int argc, char** argv) {
    const bool headless = argc > 1 && std::string(argv[1]) == "--headless";

    const Point start{2, 2};
    const Point goal{56, 26};
    GridMap map(60, 30);
    buildDemoMap(map, start, goal);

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
