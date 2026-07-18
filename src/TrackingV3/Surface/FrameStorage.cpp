#include "TrackingV3/Surface/FrameStorage.h"

namespace aidite::slam::tracking_v3 {

FrameStorage::FrameStorage(SurfaceFrameDescriptor descriptor,
                           std::shared_ptr<const void> payloadOwner)
    : descriptor_(std::move(descriptor))
    , payloadOwner_(std::move(payloadOwner))
{
}

const SurfaceFrameDescriptor& FrameStorage::descriptor() const noexcept
{
    return descriptor_;
}

const std::shared_ptr<const void>& FrameStorage::payloadOwner() const noexcept
{
    return payloadOwner_;
}

} // namespace aidite::slam::tracking_v3
