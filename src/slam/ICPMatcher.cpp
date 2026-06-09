#include "ICPMatcher.h"

#include <cmath>
#include <limits>
#include <vector>

namespace slam {

namespace {

struct Correspondence {
    Vec2 source;
    Vec2 target;
    double squaredDistance = 0.0;
};

Transform2D estimateRigidTransform(const std::vector<Correspondence>& correspondences) {
    Vec2 sourceCentroid{};
    Vec2 targetCentroid{};
    for (const Correspondence& correspondence : correspondences) {
        sourceCentroid = sourceCentroid + correspondence.source;
        targetCentroid = targetCentroid + correspondence.target;
    }
    sourceCentroid = sourceCentroid / static_cast<double>(correspondences.size());
    targetCentroid = targetCentroid / static_cast<double>(correspondences.size());

    double crossSum = 0.0;
    double dotSum = 0.0;
    for (const Correspondence& correspondence : correspondences) {
        const Vec2 sourceCentered = correspondence.source - sourceCentroid;
        const Vec2 targetCentered = correspondence.target - targetCentroid;
        crossSum += sourceCentered.x * targetCentered.y - sourceCentered.y * targetCentered.x;
        dotSum += sourceCentered.x * targetCentered.x + sourceCentered.y * targetCentered.y;
    }

    const double yaw = std::atan2(crossSum, dotSum);
    const Vec2 rotatedCentroid = rotatePoint(sourceCentroid, yaw);
    return {
        targetCentroid.x - rotatedCentroid.x,
        targetCentroid.y - rotatedCentroid.y,
        yaw
    };
}

}  // namespace

ICPMatcher::ICPMatcher(ICPOptions options)
    : options_(options) {}

ICPResult ICPMatcher::align(
    const ScanPoints& sourceScan,
    const ScanPoints& targetScan,
    const Transform2D& initialGuess) const {
    ICPResult result;
    result.transform = initialGuess;

    if (sourceScan.empty() || targetScan.empty()) {
        return result;
    }

    const double maxSquaredDistance =
        options_.maxCorrespondenceDistance * options_.maxCorrespondenceDistance;

    for (int iteration = 0; iteration < options_.maxIterations; ++iteration) {
        std::vector<Correspondence> correspondences;
        correspondences.reserve(sourceScan.size());

        double totalSquaredError = 0.0;
        for (const Vec2& sourcePoint : sourceScan) {
            const Vec2 transformedSource = transformPoint(sourcePoint, result.transform);

            double bestSquaredDistance = std::numeric_limits<double>::max();
            Vec2 bestTarget{};
            for (const Vec2& targetPoint : targetScan) {
                const double squaredDistance = squaredNorm(transformedSource - targetPoint);
                if (squaredDistance < bestSquaredDistance) {
                    bestSquaredDistance = squaredDistance;
                    bestTarget = targetPoint;
                }
            }

            if (bestSquaredDistance <= maxSquaredDistance) {
                correspondences.push_back({transformedSource, bestTarget, bestSquaredDistance});
                totalSquaredError += bestSquaredDistance;
            }
        }

        result.iterations = iteration + 1;
        result.correspondences = static_cast<int>(correspondences.size());
        if (result.correspondences < options_.minCorrespondences) {
            break;
        }

        const Transform2D correction = estimateRigidTransform(correspondences);
        result.transform = composeTransform(correction, result.transform);
        result.meanError = std::sqrt(totalSquaredError / correspondences.size());

        const double translationUpdate = std::hypot(correction.x, correction.y);
        if (translationUpdate < options_.translationEpsilon &&
            std::abs(correction.yaw) < options_.rotationEpsilon) {
            result.converged = true;
            break;
        }
    }

    return result;
}

}  // namespace slam
