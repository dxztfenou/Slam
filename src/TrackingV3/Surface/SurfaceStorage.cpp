#include "TrackingV3/Surface/SurfaceStorage.h"

namespace aidite::slam::tracking_v3 {

TrackingStatusCode SurfaceStorage::setTensor(const SurfaceTensor& tensor)
{
    if (!tensor.valid()) {
        return TrackingStatusCode::InvalidInput;
    }

    tensors_[tensor.key()] = tensor;
    if (isDeviceResidency(tensor.residency())) {
        residency_ = tensor.residency();
    }
    return TrackingStatusCode::Ok;
}

TrackingResult<const SurfaceTensor*> SurfaceStorage::tensor(SurfaceAttributeKey key) const
{
    const auto it = tensors_.find(key);
    if (it == tensors_.end()) {
        return TrackingResult<const SurfaceTensor*>::failure(TrackingStatusCode::InvalidInput,
                                                             "SurfaceStorage",
                                                             "surface attribute is not available");
    }

    return TrackingResult<const SurfaceTensor*>::success(&it->second);
}

bool SurfaceStorage::hasTensor(SurfaceAttributeKey key) const noexcept
{
    return tensors_.find(key) != tensors_.end();
}

bool SurfaceStorage::empty() const noexcept
{
    return tensors_.empty();
}

std::size_t SurfaceStorage::size() const noexcept
{
    return tensors_.size();
}

FrameResidency SurfaceStorage::residency() const noexcept
{
    return residency_;
}

} // namespace aidite::slam::tracking_v3
