#include "visualization/Viewer.h"

#include <cmath>

Viewer::Viewer(int cellSize, bool showWindow) : cellSize_(cellSize), showWindow_(showWindow), windowName_("Autonomous Path Planner") {
    if (showWindow_) {
        cv::namedWindow(windowName_, cv::WINDOW_AUTOSIZE);
    }
}

cv::Mat Viewer::render(const GridMap& map,
                       const std::vector<Point>& globalPath,
                       const std::vector<TrajectoryPoint>& smoothedPath,
                       const std::vector<TrajectoryPoint>& localTrajectory,
                       const std::vector<TrajectoryPoint>& vehicleHistory,
                       const std::vector<Obstacle>& obstacles,
                       const Vehicle& vehicle,
                       const Point& start,
                       const Point& goal,
                       bool reachedGoal) {
    cv::Mat canvas(map.height() * cellSize_, map.width() * cellSize_, CV_8UC3, cv::Scalar(245, 245, 245));

    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            const cv::Rect cell(x * cellSize_, y * cellSize_, cellSize_, cellSize_);
            if (map.isObstacle(x, y)) {
                cv::rectangle(canvas, cell, cv::Scalar(55, 55, 55), cv::FILLED);
            }
            cv::rectangle(canvas, cell, cv::Scalar(220, 220, 220), 1);
        }
    }

    for (size_t i = 1; i < globalPath.size(); ++i) {
        cv::line(canvas,
                 toPixel(globalPath[i - 1].x + 0.5, globalPath[i - 1].y + 0.5),
                 toPixel(globalPath[i].x + 0.5, globalPath[i].y + 0.5),
                 cv::Scalar(220, 190, 120),
                 1);
    }

    for (size_t i = 1; i < smoothedPath.size(); ++i) {
        cv::line(canvas,
                 toPixel(smoothedPath[i - 1].x, smoothedPath[i - 1].y),
                 toPixel(smoothedPath[i].x, smoothedPath[i].y),
                 cv::Scalar(230, 150, 40),
                 2);
    }

    for (size_t i = 1; i < localTrajectory.size(); ++i) {
        cv::line(canvas,
                 toPixel(localTrajectory[i - 1].x, localTrajectory[i - 1].y),
                 toPixel(localTrajectory[i].x, localTrajectory[i].y),
                 cv::Scalar(60, 180, 90),
                 2);
    }

    for (size_t i = 1; i < vehicleHistory.size(); ++i) {
        cv::line(canvas,
                 toPixel(vehicleHistory[i - 1].x, vehicleHistory[i - 1].y),
                 toPixel(vehicleHistory[i].x, vehicleHistory[i].y),
                 cv::Scalar(180, 70, 180),
                 2);
    }

    for (const Obstacle& obstacle : obstacles) {
        cv::circle(canvas, toPixel(obstacle.x, obstacle.y), static_cast<int>(obstacle.radius * cellSize_), cv::Scalar(70, 70, 230), cv::FILLED);
    }

    cv::circle(canvas, toPixel(start.x + 0.5, start.y + 0.5), cellSize_ / 3, cv::Scalar(80, 180, 80), cv::FILLED);
    cv::circle(canvas, toPixel(goal.x + 0.5, goal.y + 0.5), cellSize_ / 3, cv::Scalar(80, 80, 230), cv::FILLED);

    const Pose pose = vehicle.pose();
    const cv::Point vehicleCenter = toPixel(pose.x, pose.y);
    cv::circle(canvas, vehicleCenter, cellSize_ / 3, cv::Scalar(40, 140, 240), cv::FILLED);
    cv::line(canvas,
             vehicleCenter,
             toPixel(pose.x + std::cos(pose.yaw) * 0.8, pose.y + std::sin(pose.yaw) * 0.8),
             cv::Scalar(0, 0, 0),
             2);

    cv::putText(canvas,
                reachedGoal ? "Goal reached" : "Raw A*: light orange | Smooth path: orange | DWA: green | History: purple",
                cv::Point(12, 24),
                cv::FONT_HERSHEY_SIMPLEX,
                0.55,
                reachedGoal ? cv::Scalar(40, 150, 40) : cv::Scalar(40, 40, 40),
                2);

    return canvas;
}

bool Viewer::draw(const GridMap& map,
                  const std::vector<Point>& globalPath,
                  const std::vector<TrajectoryPoint>& smoothedPath,
                  const std::vector<TrajectoryPoint>& localTrajectory,
                  const std::vector<TrajectoryPoint>& vehicleHistory,
                  const std::vector<Obstacle>& obstacles,
                  const Vehicle& vehicle,
                  const Point& start,
                  const Point& goal,
                  bool reachedGoal) {
    const cv::Mat canvas = render(map, globalPath, smoothedPath, localTrajectory, vehicleHistory, obstacles, vehicle, start, goal, reachedGoal);
    if (!showWindow_) {
        return true;
    }

    cv::imshow(windowName_, canvas);
    const int key = cv::waitKey(30);
    return key != 27 && key != 'q' && key != 'Q';
}

cv::Point Viewer::toPixel(double x, double y) const {
    return cv::Point(static_cast<int>(x * cellSize_), static_cast<int>(y * cellSize_));
}
