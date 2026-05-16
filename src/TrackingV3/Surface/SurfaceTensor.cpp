#include "TrackingV3/Surface/SurfaceTensor.h"

namespace aidite::slam::tracking_v3 {

SurfaceTensorShape SurfaceTensorShape::image(int height, int width, int channels) noexcept
{
    SurfaceTensorShape shape;
    if (height <= 0 || width <= 0 || channels <= 0) {
        return shape;
    }

    shape.rank_ = 3;
    shape.dims_[0] = height;
    shape.dims_[1] = width;
    shape.dims_[2] = channels;
    shape.strides_[0] = static_cast<int64_t>(width) * channels;
    shape.strides_[1] = channels;
    shape.strides_[2] = 1;
    return shape;
}

SurfaceTensorShape SurfaceTensorShape::packed(int count, int channels) noexcept
{
    SurfaceTensorShape shape;
    if (count <= 0 || channels <= 0) {
        return shape;
    }

    shape.rank_ = 2;
    shape.dims_[0] = count;
    shape.dims_[1] = channels;
    shape.strides_[0] = channels;
    shape.strides_[1] = 1;
    return shape;
}

int SurfaceTensorShape::rank() const noexcept
{
    return rank_;
}

int64_t SurfaceTensorShape::dim(int index) const noexcept
{
    if (index < 0 || index >= rank_) {
        return 0;
    }
    return dims_[static_cast<std::size_t>(index)];
}

int64_t SurfaceTensorShape::stride(int index) const noexcept
{
    if (index < 0 || index >= rank_) {
        return 0;
    }
    return strides_[static_cast<std::size_t>(index)];
}

std::size_t SurfaceTensorShape::elementCount() const noexcept
{
    if (rank_ <= 0) {
        return 0;
    }

    std::size_t count = 1;
    for (int i = 0; i < rank_; ++i) {
        if (dims_[static_cast<std::size_t>(i)] <= 0) {
            return 0;
        }
        count *= static_cast<std::size_t>(dims_[static_cast<std::size_t>(i)]);
    }
    return count;
}

SurfaceTensor SurfaceTensor::external(SurfaceAttributeKey key,
                                      SurfaceScalarType scalarType,
                                      SurfaceTensorShape shape,
                                      const void* data,
                                      FrameResidency residency) noexcept
{
    SurfaceTensor tensor;
    tensor.key_ = key;
    tensor.scalarType_ = scalarType;
    tensor.shape_ = shape;
    tensor.data_ = data;
    tensor.residency_ = residency;
    return tensor;
}

SurfaceAttributeKey SurfaceTensor::key() const noexcept
{
    return key_;
}

SurfaceScalarType SurfaceTensor::scalarType() const noexcept
{
    return scalarType_;
}

FrameResidency SurfaceTensor::residency() const noexcept
{
    return residency_;
}

int SurfaceTensor::rank() const noexcept
{
    return shape_.rank();
}

int64_t SurfaceTensor::dim(int index) const noexcept
{
    return shape_.dim(index);
}

std::size_t SurfaceTensor::elementCount() const noexcept
{
    return shape_.elementCount();
}

std::size_t SurfaceTensor::byteSize() const noexcept
{
    return elementCount() * surfaceScalarTypeSize(scalarType_);
}

const void* SurfaceTensor::data() const noexcept
{
    return data_;
}

bool SurfaceTensor::valid() const noexcept
{
    return data_ != nullptr &&
           scalarType_ != SurfaceScalarType::Unknown &&
           shape_.elementCount() > 0 &&
           surfaceScalarTypeSize(scalarType_) > 0;
}

} // namespace aidite::slam::tracking_v3
