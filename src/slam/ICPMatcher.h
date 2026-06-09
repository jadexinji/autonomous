#pragma once

#include "SlamTypes.h"

namespace slam {

struct ICPOptions {
    int maxIterations = 18;
    double maxCorrespondenceDistance = 0.65;
    double translationEpsilon = 1e-4;
    double rotationEpsilon = 1e-5;
    int minCorrespondences = 18;
};

struct ICPResult {
    Transform2D transform;
    double meanError = 0.0;
    int iterations = 0;
    int correspondences = 0;
    bool converged = false;
};

class ICPMatcher {
public:
    explicit ICPMatcher(ICPOptions options = {});

    ICPResult align(
        const ScanPoints& sourceScan,
        const ScanPoints& targetScan,
        const Transform2D& initialGuess) const;

private:
    ICPOptions options_;
};

}  // namespace slam
