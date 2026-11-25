#pragma once

#include "TrackingV3/Surface/FrameStorage.h"
#include "TrackingV3/Surface/SurfaceView.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame {
public:
    SurfaceFrame() = default;
    explicit SurfaceFrame(SurfaceFrameDescriptor descriptor);
    explicit SurfaceFrame(FrameHandle storage);
    SurfaceFrame(SurfaceFrameDescriptor descriptor,
                 std::shared_ptr<const void> payloadOwner);

    int frameId() const noexcept;
    int64_t timestampNs() const noexcept;
    const SurfaceExtent& extent() const noexcept;
    const SurfaceCameraModel& camera() const noexcept;
    const SurfaceFrameQualityHint& qualityHint() const noexcept;
    const SurfaceSource& source() const noexcept;
    FrameResidency residency() const noexcept;

    SurfaceStorage& storage() noexcept;
    const SurfaceStorage& storage() const noexcept;
    const FrameHandle& handle() const noexcept;
    TrackingStatusCode captureStorage(std::shared_ptr<const void> payloadOwner);
    SurfaceView view(FrameResidency requestedResidency) const noexcept;

private:
    SurfaceFrameDescriptor descriptor_{};
    SurfaceStorage storage_{};
    FrameHandle handle_{};
};

// Complete frame construction before exposing any view to asynchronous consumers.
TrackingResult<SurfaceFrame> makeOwnedSurfaceFrame(SurfaceFrameDescriptor descriptor,
                                                   std::shared_ptr<const void> payloadOwner,
                                                   SurfaceStorage storage);

} // namespace aidite::slam::tracking_v3
