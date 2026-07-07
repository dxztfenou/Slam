#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <cstddef>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct CudaTsdfIntegrationPrepassInput {
    const float* positions = nullptr;
    const float* normals = nullptr;
    const float* weights = nullptr;
    std::size_t pointCount = 0U;
    std::size_t positionStrideFloats = 3U;
    std::size_t normalStrideFloats = 3U;
    float frameToMap[16] = {
        1.0F, 0.0F, 0.0F, 0.0F,
        0.0F, 1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 1.0F, 0.0F,
        0.0F, 0.0F, 0.0F, 1.0F,
    };
    float treeShift[3] = {0.0F, 0.0F, 0.0F};
    float pointDisMm = 0.0F;
    int volumeLimit = 0;
};

struct CudaTsdfIntegrationCandidate {
    int pointId = -1;
    int volumeId[3] = {0, 0, 0};
};

struct CudaTsdfIntegrationContributionInput {
    const float* positions = nullptr;
    const float* normals = nullptr;
    const float* weights = nullptr;
    const float* colors = nullptr;
    const unsigned char* boundaryFlags = nullptr;
    std::size_t pointCount = 0U;
    std::size_t positionStrideFloats = 3U;
    std::size_t normalStrideFloats = 3U;
    std::size_t colorStrideFloats = 3U;
    float frameToMap[16] = {
        1.0F, 0.0F, 0.0F, 0.0F,
        0.0F, 1.0F, 0.0F, 0.0F,
        0.0F, 0.0F, 1.0F, 0.0F,
        0.0F, 0.0F, 0.0F, 1.0F,
    };
    float treeShift[3] = {0.0F, 0.0F, 0.0F};
    float pointDisMm = 0.0F;
    int volumeLimit = 0;
};

struct CudaTsdfIntegrationContribution {
    int volumeId[3] = {0, 0, 0};
    float baseTsdfWeighted = 0.0F;
    float normalWeighted[3] = {0.0F, 0.0F, 0.0F};
    float weight = 0.0F;
    float colorWeighted[3] = {0.0F, 0.0F, 0.0F};
    float colorWeight = 0.0F;
    int sampleCount = 0;
};

struct CudaTsdfIntegrationPrepassResult {
    int sourcePointCount = 0;
    int candidateCount = 0;
    int contributionCount = 0;
    double packSeconds = 0.0;
    double transferSeconds = 0.0;
    double kernelSeconds = 0.0;
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
};

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationPrepassCuda(
    const CudaTsdfIntegrationPrepassInput& input,
    std::vector<CudaTsdfIntegrationCandidate>& candidates) noexcept;

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationContributionsCuda(
    const CudaTsdfIntegrationContributionInput& input,
    std::vector<CudaTsdfIntegrationContribution>& contributions) noexcept;

} // namespace aidite::slam::tracking_v3
