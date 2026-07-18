#include "TrackingV3/Surface/SurfaceFrame.h"

namespace aidite::slam::tracking_v3 {

SurfaceFrame::SurfaceFrame(SurfaceFrameDescriptor descriptor)
    : descriptor_(std::move(descriptor))
{
}

SurfaceFrame::SurfaceFrame(FrameHandle storage)
    : handle_(std::move(storage))
{
    if (handle_) {
        descriptor_ = handle_->descriptor();
    }
}

SurfaceFrame::SurfaceFrame(SurfaceFrameDescriptor descriptor,
                           std::shared_ptr<const void> payloadOwner)
    : descriptor_(std::move(descriptor))
{
    if (payloadOwner) {
        handle_ = std::make_shared<FrameStorage>(descriptor_,
                                                 std::move(payloadOwner));
    }
}

int SurfaceFrame::frameId() const noexcept
{
    return descriptor_.frameId;
}

int64_t SurfaceFrame::timestampNs() const noexcept
{
    return descriptor_.timestampNs;
}

const SurfaceExtent& SurfaceFrame::extent() const noexcept
{
    return descriptor_.extent;
}

const SurfaceCameraModel& SurfaceFrame::camera() const noexcept
{
    return descriptor_.camera;
}

const SurfaceFrameQualityHint& SurfaceFrame::qualityHint() const noexcept
{
    return descriptor_.qualityHint;
}

const SurfaceSource& SurfaceFrame::source() const noexcept
{
    return descriptor_.source;
}

FrameResidency SurfaceFrame::residency() const noexcept
{
    if (!storage_.empty()) {
        return storage_.residency();
    }
    return descriptor_.residency;
}

SurfaceStorage& SurfaceFrame::storage() noexcept
{
    return storage_;
}

const SurfaceStorage& SurfaceFrame::storage() const noexcept
{
    return storage_;
}

const FrameHandle& SurfaceFrame::handle() const noexcept
{
    return handle_;
}

SurfaceView SurfaceFrame::view(FrameResidency requestedResidency) const noexcept
{
    return SurfaceView(frameId(), &storage_, requestedResidency);
}

} // namespace aidite::slam::tracking_v3
