#include "TrackingV3/Backend/CudaOrderedReferenceQuality.h"

namespace aidite::slam::tracking_v3 {

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
CudaOrderedReferenceQualityResult estimateOrderedReferenceQualityCuda(
    const CudaOrderedReferenceQualityInput& input) noexcept
{
    (void)input;
    CudaOrderedReferenceQualityResult result;
    result.status = TrackingStatusCode::DeviceUnavailable;
    return result;
}
#endif

} // namespace aidite::slam::tracking_v3
