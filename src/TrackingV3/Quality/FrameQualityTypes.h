#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <cstddef>
#include <cstdint>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

enum class FrameQualityReason : uint8_t {
    None,
    NotEvaluated,
    EmptyFrame,
    LowValidRatio,
    LowDepthCoverage,
    LowNormalCoverage,
};

struct FrameQualityRequest {
    int frameId = -1;
    const SurfaceFrame* frame = nullptr;
    bool requireCpuView = true;
    bool requireDepth = true;
    bool requireNormals = false;
};

struct FrameQuality {
    int frameId = -1;
    TrackingStatusCode status = TrackingStatusCode::NotImplemented;
    FrameQualityReason reason = FrameQualityReason::NotEvaluated;
    std::size_t validPointCount = 0;
    std::size_t totalPointCount = 0;
    double validRatio = 0.0;
    double depthCoverage = 0.0;
    double normalCoverage = 0.0;

    bool usable() const noexcept
    {
        return status == TrackingStatusCode::Ok && reason == FrameQualityReason::None && validRatio > 0.0;
    }
};

} // namespace aidite::slam::tracking_v3
