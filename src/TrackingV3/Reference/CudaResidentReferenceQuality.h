#pragma once

#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"
#include "TrackingV3/Map/SurfaceMapTypes.h"

namespace aidite::slam::tracking_v3::cuda_resident_reference_detail {

ReferenceQuality makeResidentReferenceQuality(
    const SurfaceMapReferenceRequest& request,
    const CudaTsdfGuidedRaycastReferenceResult& residentReference) noexcept;

} // namespace aidite::slam::tracking_v3::cuda_resident_reference_detail
