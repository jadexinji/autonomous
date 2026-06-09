#include "slam/ICPMatcher.h"
#include "slam/OccupancyGrid.h"
#include "slam/ScanSimulator.h"
#include "slam/SlamViewer.h"

#include <opencv2/opencv.hpp>

#include <cmath>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

namespace {

slam::Transform2D addOdometryDrift(const slam::Transform2D& trueDelta, int step) {
    const double driftPhase = static_cast<double>(step);
    return {
        trueDelta.x * 1.018 + 0.006 * std::sin(0.23 * driftPhase),
        trueDelta.y * 0.984 + 0.004 * std::cos(0.19 * driftPhase),
        normalizeAngle(trueDelta.yaw + 0.0018 + 0.0012 * std::sin(0.11 * driftPhase))
    };
}

double trajectoryError(
    const std::vector<slam::Pose2D>& truth,
    const std::vector<slam::Pose2D>& estimate) {
    if (truth.empty() || truth.size() != estimate.size()) {
        return 0.0;
    }

    double totalError = 0.0;
    for (std::size_t i = 0; i < truth.size(); ++i) {
        totalError += std::hypot(truth[i].x - estimate[i].x, truth[i].y - estimate[i].y);
    }
    return totalError / static_cast<double>(truth.size());
}

slam::ScanPoints transformScanToWorld(const slam::ScanPoints& scan, const slam::Pose2D& pose) {
    slam::ScanPoints worldScan;
    worldScan.reserve(scan.size());
    for (const slam::Vec2& point : scan) {
        worldScan.push_back(slam::transformPoint(point, pose));
    }
    return worldScan;
}

slam::ScanPoints buildLocalMap(const std::deque<slam::ScanPoints>& recentWorldScans) {
    slam::ScanPoints localMap;
    for (const slam::ScanPoints& scan : recentWorldScans) {
        for (std::size_t i = 0; i < scan.size(); i += 2) {
            localMap.push_back(scan[i]);
        }
    }
    return localMap;
}

}  // namespace

int main(int argc, char** argv) {
    bool headless = false;
    std::string snapshotPath;

    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--headless") {
            headless = true;
        } else if (argument == "--snapshot" && i + 1 < argc) {
            snapshotPath = argv[++i];
        } else {
            std::cerr << "Unknown argument: " << argument << '\n';
            std::cerr << "Usage: slam_icp_demo [--headless] [--snapshot output.png]\n";
            return 1;
        }
    }

    const slam::ScanSimulator simulator(slam::ScanSimulator::createDemoWorld());
    const slam::ScanConfig scanConfig;
    slam::ICPOptions icpOptions;
    icpOptions.maxCorrespondenceDistance = 0.45;
    icpOptions.maxIterations = 15;
    slam::ICPMatcher matcher(icpOptions);
    slam::OccupancyGrid grid(440, 320, 0.05, {-2.0, -2.0});
    slam::SlamViewer viewer;

    const std::vector<slam::Pose2D> truthTrajectory = slam::createDemoTrajectory();
    if (truthTrajectory.empty()) {
        std::cerr << "Demo trajectory is empty.\n";
        return 1;
    }

    std::vector<slam::Pose2D> odometryTrajectory;
    std::vector<slam::Pose2D> slamTrajectory;
    odometryTrajectory.reserve(truthTrajectory.size());
    slamTrajectory.reserve(truthTrajectory.size());

    slam::Pose2D odometryPose = truthTrajectory.front();
    slam::Pose2D slamPose = truthTrajectory.front();
    odometryTrajectory.push_back(odometryPose);
    slamTrajectory.push_back(slamPose);

    std::deque<slam::ScanPoints> recentWorldScans;
    slam::ScanPoints latestScan = simulator.scan(truthTrajectory.front(), scanConfig);
    grid.insertScan(slamPose, latestScan);
    recentWorldScans.push_back(transformScanToWorld(latestScan, slamPose));

    for (std::size_t i = 1; i < truthTrajectory.size(); ++i) {
        latestScan = simulator.scan(truthTrajectory[i], scanConfig);

        const slam::Transform2D trueDelta = slam::relativeTransform(truthTrajectory[i - 1], truthTrajectory[i]);
        const slam::Transform2D odometryDelta = addOdometryDrift(trueDelta, static_cast<int>(i));

        odometryPose = slam::composePose(odometryPose, odometryDelta);
        const slam::Pose2D predictedPose = slam::composePose(slamPose, odometryDelta);
        const slam::ScanPoints localMap = buildLocalMap(recentWorldScans);
        const slam::ICPResult icpResult = matcher.align(latestScan, localMap, predictedPose);
        slamPose = icpResult.correspondences >= icpOptions.minCorrespondences ? icpResult.transform : predictedPose;

        odometryTrajectory.push_back(odometryPose);
        slamTrajectory.push_back(slamPose);
        grid.insertScan(slamPose, latestScan);
        recentWorldScans.push_back(transformScanToWorld(latestScan, slamPose));
        if (recentWorldScans.size() > 10) {
            recentWorldScans.pop_front();
        }

        if (!headless) {
            cv::Mat frame = viewer.render(grid, truthTrajectory, odometryTrajectory, slamTrajectory, latestScan);
            cv::imshow("2D LiDAR ICP SLAM Demo", frame);
            const int key = cv::waitKey(18);
            if (key == 27 || key == 'q' || key == 'Q') {
                break;
            }
        }
    }

    cv::Mat finalFrame = viewer.render(grid, truthTrajectory, odometryTrajectory, slamTrajectory, latestScan);
    if (!snapshotPath.empty()) {
        if (!cv::imwrite(snapshotPath, finalFrame)) {
            std::cerr << "Failed to write snapshot: " << snapshotPath << '\n';
            return 1;
        }
        std::cout << "Snapshot saved: " << snapshotPath << '\n';
    }

    const double odometryError = trajectoryError(truthTrajectory, odometryTrajectory);
    const double slamError = trajectoryError(truthTrajectory, slamTrajectory);
    std::cout << "Average odometry error: " << odometryError << " m\n";
    std::cout << "Average ICP-SLAM error: " << slamError << " m\n";
    std::cout << "Mapped poses: " << slamTrajectory.size() << '\n';

    if (!headless) {
        cv::imshow("2D LiDAR ICP SLAM Demo", finalFrame);
        cv::waitKey(0);
    }

    return 0;
}
