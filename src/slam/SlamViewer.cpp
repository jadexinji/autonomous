#include "SlamViewer.h"

#include <string>

namespace slam {

cv::Mat SlamViewer::render(
    const OccupancyGrid& grid,
    const std::vector<Pose2D>& truthTrajectory,
    const std::vector<Pose2D>& odometryTrajectory,
    const std::vector<Pose2D>& slamTrajectory,
    const ScanPoints& latestScan) const {
    cv::Mat image = grid.render();

    if (!slamTrajectory.empty()) {
        const Pose2D& pose = slamTrajectory.back();
        for (const Vec2& scanPoint : latestScan) {
            const cv::Point pixel = grid.worldToImage(transformPoint(scanPoint, pose));
            if (pixel.x >= 0) {
                cv::circle(image, pixel, 1, cv::Scalar(206, 128, 48), cv::FILLED, cv::LINE_AA);
            }
        }
    }

    drawTrajectory(image, grid, odometryTrajectory, cv::Scalar(58, 88, 206), 1);
    drawTrajectory(image, grid, truthTrajectory, cv::Scalar(58, 150, 82), 2);
    drawTrajectory(image, grid, slamTrajectory, cv::Scalar(44, 118, 255), 2);

    if (!slamTrajectory.empty()) {
        const Pose2D& pose = slamTrajectory.back();
        const cv::Point robot = grid.worldToImage({pose.x, pose.y});
        const cv::Point heading = grid.worldToImage({
            pose.x + 0.55 * std::cos(pose.yaw),
            pose.y + 0.55 * std::sin(pose.yaw)
        });
        if (robot.x >= 0 && heading.x >= 0) {
            cv::circle(image, robot, 5, cv::Scalar(44, 118, 255), cv::FILLED, cv::LINE_AA);
            cv::line(image, robot, heading, cv::Scalar(44, 118, 255), 2, cv::LINE_AA);
        }
    }

    cv::rectangle(image, {10, 10}, {285, 102}, cv::Scalar(255, 255, 255), cv::FILLED);
    cv::rectangle(image, {10, 10}, {285, 102}, cv::Scalar(180, 186, 194), 1);
    cv::putText(image, "2D LiDAR ICP SLAM Demo", {22, 34}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(35, 40, 48), 1, cv::LINE_AA);
    cv::line(image, {24, 54}, {62, 54}, cv::Scalar(58, 150, 82), 2, cv::LINE_AA);
    cv::putText(image, "Ground truth", {72, 59}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(35, 40, 48), 1, cv::LINE_AA);
    cv::line(image, {24, 74}, {62, 74}, cv::Scalar(58, 88, 206), 1, cv::LINE_AA);
    cv::putText(image, "Odometry with drift", {72, 79}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(35, 40, 48), 1, cv::LINE_AA);
    cv::line(image, {24, 94}, {62, 94}, cv::Scalar(44, 118, 255), 2, cv::LINE_AA);
    cv::putText(image, "ICP estimated path", {72, 99}, cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(35, 40, 48), 1, cv::LINE_AA);

    return image;
}

void SlamViewer::drawTrajectory(
    cv::Mat& image,
    const OccupancyGrid& grid,
    const std::vector<Pose2D>& trajectory,
    const cv::Scalar& color,
    int thickness) const {
    if (trajectory.size() < 2) {
        return;
    }

    for (std::size_t i = 1; i < trajectory.size(); ++i) {
        const cv::Point previous = grid.worldToImage({trajectory[i - 1].x, trajectory[i - 1].y});
        const cv::Point current = grid.worldToImage({trajectory[i].x, trajectory[i].y});
        if (previous.x >= 0 && current.x >= 0) {
            cv::line(image, previous, current, color, thickness, cv::LINE_AA);
        }
    }
}

}  // namespace slam
