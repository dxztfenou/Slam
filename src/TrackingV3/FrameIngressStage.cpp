#include "TrackingV3/FrameIngressStage.h"

namespace aidite::slam::tracking_v3 {

TrackingResult<SurfaceFrame> FrameIngressStage::buildSurfaceFrame(const FrameIngressInput& input) const
{
    if (input.surfaceSource == nullptr || input.width <= 0 || input.height <= 0) {
        return TrackingResult<SurfaceFrame>::failure(TrackingStatusCode::InvalidInput,
                                                     "FrameIngressStage",
                                                     "surface ingress requires source and positive extent");
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = input.frameId;
    descriptor.timestampNs = input.timestampNs;
    descriptor.extent.width = input.width;
    descriptor.extent.height = input.height;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = input.sourceKind;
    descriptor.source.sourceFrame = input.surfaceSource;
    descriptor.source.ownerToken = input.sourceOwnerToken;
    if (input.sourceKind == SurfaceSourceKind::LegacyPointImage ||
        input.sourceKind == SurfaceSourceKind::LegacyRangeImage) {
        descriptor.source.legacyFrame = input.surfaceSource;
    }

    return TrackingResult<SurfaceFrame>::success(SurfaceFrame(descriptor));
}

} // namespace aidite::slam::tracking_v3
