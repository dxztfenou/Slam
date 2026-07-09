#pragma once

#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceView.h"

namespace aidite::slam::tracking_v3 {

class SurfaceFrame {
public:
    SurfaceFrame() = default;
    explicit SurfaceFrame(SurfaceFrameDescriptor descriptor);

    int frameId() const noexcept;
    int64_t timestampNs() const noexcept;
    const SurfaceExtent& extent() const noexcept;
    const SurfaceCameraModel& camera() const noexcept;
    const SurfaceFrameQualityHint& qualityHint() const noexcept;
    const SurfaceSource& source() const noexcept;
    FrameResidency residency() const noexcept;

    SurfaceStorage& storage() noexcept;
    const SurfaceStorage& storage() const noexcept;
    SurfaceView view(FrameResidency requestedResidency) const noexcept;

private:
    SurfaceFrameDescriptor descriptor_{};
    SurfaceStorage storage_{};
};

} // namespace aidite::slam::tracking_v3
