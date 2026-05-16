#pragma once

#include "TrackingV3/TrackingResult.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct SurfaceFrameIslandFilterOptions {
    int neighborhoodRadius = 3;
    float distanceThresholdMm = 0.3F;
    int minComponentSize = 2000;
};

struct SurfaceFrameIslandFilterInput {
    const float* positions = nullptr;
    int width = 0;
    int height = 0;
    int positionChannels = 3;
    unsigned char* validity = nullptr;
    int validityChannels = 1;
    SurfaceFrameIslandFilterOptions options{};
};

struct SurfaceFrameIslandFilterResult {
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    int width = 0;
    int height = 0;
    std::size_t totalPointCount = 0;
    std::size_t inputValidCount = 0;
    std::size_t outputValidCount = 0;
    std::size_t removedPointCount = 0;
    std::size_t componentCount = 0;
    std::size_t keptComponentCount = 0;
    std::size_t removedComponentCount = 0;
    std::size_t largestComponentSize = 0;
};

TrackingResult<SurfaceFrameIslandFilterResult> filterSurfaceFrameIslands(
    const SurfaceFrameIslandFilterInput& input);

} // namespace aidite::slam::tracking_v3
