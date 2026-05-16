#include "TrackingV3/Surface/LegacyRangeImageSurfaceAdapter.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<SurfaceFrame> LegacyRangeImageSurfaceAdapter::adapt(const LegacySurfaceFrameRequest& request) const
{
    if (request.legacyFrame == nullptr || request.width <= 0 || request.height <= 0) {
        return TrackingResult<SurfaceFrame>::failure(TrackingStatusCode::InvalidInput,
                                                     "LegacyRangeImageSurfaceAdapter",
                                                     "legacy RangeImage boundary requires source and positive extent");
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = request.frameId;
    descriptor.timestampNs = request.timestampNs;
    descriptor.extent.width = request.width;
    descriptor.extent.height = request.height;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::LegacyRangeImage;
    descriptor.source.sourceFrame = request.legacyFrame;
    descriptor.source.legacyFrame = request.legacyFrame;
    return TrackingResult<SurfaceFrame>::success(SurfaceFrame(descriptor));
}

} // namespace aidite::slam::tracking_v3
