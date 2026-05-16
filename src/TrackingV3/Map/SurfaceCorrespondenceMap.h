#pragma once

#include "TrackingV3/Map/SurfaceMap.h"

#include <Eigen/Core>

#include <cstddef>
#include <limits>

namespace aidite::slam::tracking_v3 {

struct SurfaceCorrespondenceQuery {
    Eigen::Vector3f mapPoint = Eigen::Vector3f::Zero();
    double maxDistanceMm = 0.0;
};

struct SurfaceCorrespondence {
    bool found = false;
    Eigen::Vector3f point = Eigen::Vector3f::Zero();
    Eigen::Vector3f normal = Eigen::Vector3f(0.0F, 0.0F, 1.0F);
    bool normalAvailable = false;
    double squaredDistance = std::numeric_limits<double>::max();
    std::size_t pointIndex = 0;
    std::size_t visitedVoxelCount = 0;
    std::size_t candidateCount = 0;
};

class SurfaceCorrespondenceMap : public SurfaceMap {
public:
    ~SurfaceCorrespondenceMap() override = default;

    virtual TrackingResult<SurfaceCorrespondence> queryCorrespondence(
        const SurfaceCorrespondenceQuery& query) const = 0;
};

} // namespace aidite::slam::tracking_v3
