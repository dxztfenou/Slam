#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <cstddef>

namespace aidite::slam::tracking_v3 {

struct CudaOrderedReferenceQualityInput {
    const float* sourcePositions = nullptr;
    const unsigned char* sourceValidity = nullptr;
    int sourceChannels = 0;
    int validityChannels = 0;
    const float* raycastPositions = nullptr;
    int raycastChannels = 3;
    std::size_t comparablePointCount = 0;
    std::size_t stride = 1;
    bool packedSamples = false;
    float maxDistanceSquared = 9.0F;
    float predictedPose[16] = {
        1.0F, 0.0F, 0.0F, 0.0F,
        0.0F, 1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 1.0F, 0.0F,
        0.0F, 0.0F, 0.0F, 1.0F,
    };
};

struct CudaOrderedReferenceQualityResult {
    int sampledCount = 0;
    int matchedCount = 0;
    double kernelSeconds = 0.0;
    double transferSeconds = 0.0;
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
};

CudaOrderedReferenceQualityResult estimateOrderedReferenceQualityCuda(
    const CudaOrderedReferenceQualityInput& input) noexcept;

} // namespace aidite::slam::tracking_v3
