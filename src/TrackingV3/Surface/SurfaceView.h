#pragma once

#include "TrackingV3/Surface/SurfaceStorage.h"

namespace aidite::slam::tracking_v3 {

class SurfaceView {
public:
    SurfaceView() = default;
    SurfaceView(int frameId, const SurfaceStorage* storage, FrameResidency residency) noexcept
        : frameId_(frameId), storage_(storage), residency_(residency)
    {
    }

    int frameId() const noexcept
    {
        return frameId_;
    }

    FrameResidency residency() const noexcept
    {
        return residency_;
    }

    bool hasAttribute(SurfaceAttributeKey key) const noexcept
    {
        return storage_ != nullptr && storage_->hasTensor(key);
    }

    TrackingResult<const SurfaceTensor*> tensor(SurfaceAttributeKey key) const
    {
        if (storage_ == nullptr) {
            return TrackingResult<const SurfaceTensor*>::failure(TrackingStatusCode::InvalidInput,
                                                                 "SurfaceView",
                                                                 "surface storage is not bound");
        }
        return storage_->tensor(key);
    }

private:
    int frameId_ = -1;
    const SurfaceStorage* storage_ = nullptr;
    FrameResidency residency_ = FrameResidency::HostOnly;
};

} // namespace aidite::slam::tracking_v3
