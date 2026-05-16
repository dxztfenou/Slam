#pragma once

#include "TrackingV3/Map/SurfaceMap.h"
#include "TrackingV3/Reference/ReferenceProvider.h"

namespace aidite::slam::tracking_v3 {

class SurfaceMapReferenceProvider final : public ReferenceProvider {
public:
    explicit SurfaceMapReferenceProvider(SurfaceMap& surfaceMap);

    TrackingResult<ReferenceResult> buildReference(const ReferenceRequest& request) override;

private:
    SurfaceMap& surfaceMap_;
};

} // namespace aidite::slam::tracking_v3
