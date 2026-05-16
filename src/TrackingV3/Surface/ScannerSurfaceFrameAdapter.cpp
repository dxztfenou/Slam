#include "TrackingV3/Surface/ScannerSurfaceFrameAdapter.h"

namespace aidite::slam::tracking_v3 {

namespace {

bool isLegacyScannerSource(SurfaceSourceKind kind) noexcept
{
    return kind == SurfaceSourceKind::LegacyPointImage ||
           kind == SurfaceSourceKind::LegacyRangeImage;
}

} // namespace

TrackingResult<SurfaceFrame> ScannerSurfaceFrameAdapter::adapt(const ScannerSurfaceFrameRequest& request) const
{
    if (request.scannerFrame == nullptr || request.width <= 0 || request.height <= 0 ||
        !isLegacyScannerSource(request.sourceKind)) {
        return TrackingResult<SurfaceFrame>::failure(
            TrackingStatusCode::InvalidInput,
            "ScannerSurfaceFrameAdapter",
            "scanner surface boundary requires a legacy scanner source and positive extent");
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = request.frameId;
    descriptor.timestampNs = request.timestampNs;
    descriptor.extent.width = request.width;
    descriptor.extent.height = request.height;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = request.sourceKind;
    descriptor.source.sourceFrame = request.scannerFrame;
    descriptor.source.legacyFrame = request.scannerFrame;
    descriptor.source.ownerToken = request.ownerToken;

    return TrackingResult<SurfaceFrame>::success(SurfaceFrame(descriptor));
}

} // namespace aidite::slam::tracking_v3
