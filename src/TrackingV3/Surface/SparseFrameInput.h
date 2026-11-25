#pragma once

#include "TrackingV3/Surface/SurfaceFrame.h"

namespace aidite::slam::tracking_v3 {

struct SparsePoint {
    // XYZ in original left camera mm; UV in its distorted calibration pixels.
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float u = 0.0f, v = 0.0f;
    uint32_t eventId = 0;
    uint8_t r = 0, g = 0, b = 0;
};

struct SparseFrameInput {
    // Caller-owned for the duration of buildSparseSurfaceFrame only. SDK clients
    // copy fields from groupcoded::Point; no cross-library layout cast is needed.
    const SparsePoint* points = nullptr;
    std::size_t pointCount = 0;
    int sourceId = -1;
    uint64_t burstId = 0;
    std::string calibrationReference;
    bool hasColors = false;
};

struct SparseFrameBuildStats {
    std::size_t inputPoints = 0;
    std::size_t invalidPoints = 0;
    std::size_t duplicatePoints = 0;
    std::size_t retainedPoints = 0;
};

struct BuiltSparseFrame {
    SurfaceFrame frame;
    SparseFrameBuildStats stats;
};

// Retain the first finite, positive-depth observation per exact (event, u, v).
// No rounding, rasterization or normals; InputIndices preserve source order.
TrackingResult<BuiltSparseFrame> buildSparseSurfaceFrame(const SparseFrameInput& input);

} // namespace aidite::slam::tracking_v3
