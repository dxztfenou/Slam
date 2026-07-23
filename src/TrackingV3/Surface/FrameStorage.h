#pragma once

#include "TrackingV3/Surface/SurfaceStorage.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

// The only owner of a frame payload. SurfaceStorage remains a non-owning
// attribute view so stage code cannot retain buffers through raw tensor pointers.
class FrameStorage {
public:
    explicit FrameStorage(SurfaceFrameDescriptor descriptor = {},
                          std::shared_ptr<const void> payloadOwner = nullptr,
                          SurfaceStorage storage = {});

    const SurfaceFrameDescriptor& descriptor() const noexcept;
    const std::shared_ptr<const void>& payloadOwner() const noexcept;
    const SurfaceStorage& storage() const noexcept;

private:
    SurfaceFrameDescriptor descriptor_{};
    std::shared_ptr<const void> payloadOwner_{};
    SurfaceStorage storage_{};
};

using FrameHandle = std::shared_ptr<const FrameStorage>;

} // namespace aidite::slam::tracking_v3
