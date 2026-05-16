#pragma once

#include "TrackingV3/Map/SurfaceCorrespondenceMap.h"

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct SurfacePointSetSnapshot {
    std::vector<Eigen::Vector3f> vertices{};
    std::vector<Eigen::Vector3f> normals{};
    int integratedFrameCount = 0;
};

class SurfacePointSetMap : public SurfaceCorrespondenceMap {
public:
    ~SurfacePointSetMap() override = default;

    virtual SurfacePointSetSnapshot pointSetSnapshot(std::size_t maxPointCount) const = 0;
};

} // namespace aidite::slam::tracking_v3
