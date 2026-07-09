#pragma once

#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Reference/ReferenceProvider.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

class SurfaceMapReferenceProvider final : public ReferenceProvider {
public:
    explicit SurfaceMapReferenceProvider(SurfaceMap& surfaceMap);
    explicit SurfaceMapReferenceProvider(TrackingReferenceMapService& service);

    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override;

private:
    std::unique_ptr<CpuSurfaceMapTrackingReferenceMapService> ownedService_;
    TrackingReferenceMapService* service_ = nullptr;
};

} // namespace aidite::slam::tracking_v3
