#pragma once

#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingResult.h"

#include <cstddef>
#include <map>

namespace aidite::slam::tracking_v3 {

class SurfaceStorage {
public:
    TrackingStatusCode setTensor(const SurfaceTensor& tensor);
    TrackingResult<const SurfaceTensor*> tensor(SurfaceAttributeKey key) const;

    bool hasTensor(SurfaceAttributeKey key) const noexcept;
    bool empty() const noexcept;
    std::size_t size() const noexcept;
    FrameResidency residency() const noexcept;

private:
    std::map<SurfaceAttributeKey, SurfaceTensor> tensors_;
    FrameResidency residency_ = FrameResidency::HostOnly;
};

} // namespace aidite::slam::tracking_v3
