#include "TrackingV3/Backend/CudaTsdfIntegrationPrepass.h"

namespace aidite::slam::tracking_v3 {

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationPrepassCuda(
    const CudaTsdfIntegrationPrepassInput&,
    std::vector<CudaTsdfIntegrationCandidate>& candidates) noexcept
{
    candidates.clear();
    CudaTsdfIntegrationPrepassResult result;
    result.status = TrackingStatusCode::DeviceUnavailable;
    return result;
}

CudaTsdfIntegrationPrepassResult computeTsdfIntegrationContributionsCuda(
    const CudaTsdfIntegrationContributionInput&,
    std::vector<CudaTsdfIntegrationContribution>& contributions) noexcept
{
    contributions.clear();
    CudaTsdfIntegrationPrepassResult result;
    result.status = TrackingStatusCode::DeviceUnavailable;
    return result;
}

#endif

} // namespace aidite::slam::tracking_v3
