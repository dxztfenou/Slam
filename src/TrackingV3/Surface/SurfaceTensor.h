#pragma once

#include "TrackingV3/Surface/SurfaceTypes.h"

#include <array>
#include <cstddef>

namespace aidite::slam::tracking_v3 {

class SurfaceTensorShape {
public:
    static SurfaceTensorShape image(int height, int width, int channels) noexcept;
    static SurfaceTensorShape packed(int count, int channels) noexcept;

    int rank() const noexcept;
    int64_t dim(int index) const noexcept;
    int64_t stride(int index) const noexcept;
    std::size_t elementCount() const noexcept;

private:
    int rank_ = 0;
    std::array<int64_t, 4> dims_{};
    std::array<int64_t, 4> strides_{};
};

class SurfaceTensor {
public:
    static SurfaceTensor external(SurfaceAttributeKey key,
                                  SurfaceScalarType scalarType,
                                  SurfaceTensorShape shape,
                                  const void* data,
                                  FrameResidency residency) noexcept;

    SurfaceAttributeKey key() const noexcept;
    SurfaceScalarType scalarType() const noexcept;
    FrameResidency residency() const noexcept;
    int rank() const noexcept;
    int64_t dim(int index) const noexcept;
    std::size_t elementCount() const noexcept;
    std::size_t byteSize() const noexcept;
    const void* data() const noexcept;
    bool valid() const noexcept;

private:
    SurfaceAttributeKey key_ = SurfaceAttributeKey::Positions;
    SurfaceScalarType scalarType_ = SurfaceScalarType::Unknown;
    SurfaceTensorShape shape_{};
    const void* data_ = nullptr;
    FrameResidency residency_ = FrameResidency::HostOnly;
};

} // namespace aidite::slam::tracking_v3
