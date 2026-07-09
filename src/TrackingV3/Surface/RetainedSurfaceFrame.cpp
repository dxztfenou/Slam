#include "TrackingV3/Surface/RetainedSurfaceFrame.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

struct RetainedSurfaceTensorCopy {
    SurfaceAttributeKey key = SurfaceAttributeKey::Positions;
    SurfaceScalarType scalarType = SurfaceScalarType::Unknown;
    SurfaceTensorShape shape{};
    std::vector<unsigned char> bytes;
};

struct RetainedSurfaceFrameStorage {
    std::vector<RetainedSurfaceTensorCopy> tensors;
};

std::optional<SurfaceTensorShape> copyTensorShape(const SurfaceTensor& tensor)
{
    const int rank = tensor.rank();
    if (rank == 3) {
        const auto height = tensor.dim(0);
        const auto width = tensor.dim(1);
        const auto channels = tensor.dim(2);
        if (height <= 0 || width <= 0 || channels <= 0 ||
            height > std::numeric_limits<int>::max() ||
            width > std::numeric_limits<int>::max() ||
            channels > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
        return SurfaceTensorShape::image(static_cast<int>(height),
                                         static_cast<int>(width),
                                         static_cast<int>(channels));
    }
    if (rank == 2) {
        const auto count = tensor.dim(0);
        const auto channels = tensor.dim(1);
        if (count <= 0 || channels <= 0 ||
            count > std::numeric_limits<int>::max() ||
            channels > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
        return SurfaceTensorShape::packed(static_cast<int>(count),
                                          static_cast<int>(channels));
    }
    return std::nullopt;
}

bool copyTensor(SurfaceAttributeKey key,
                const SurfaceFrame& source,
                RetainedSurfaceFrameStorage& storage)
{
    auto tensorResult = source.storage().tensor(key);
    if (!tensorResult) {
        return true;
    }

    const SurfaceTensor* tensor = tensorResult.value;
    if (tensor == nullptr || !tensor->valid() || tensor->data() == nullptr ||
        isDeviceResidency(tensor->residency())) {
        return false;
    }

    const auto shape = copyTensorShape(*tensor);
    if (!shape.has_value()) {
        return false;
    }

    RetainedSurfaceTensorCopy copy;
    copy.key = tensor->key();
    copy.scalarType = tensor->scalarType();
    copy.shape = shape.value();
    copy.bytes.resize(tensor->byteSize());
    if (!copy.bytes.empty()) {
        std::memcpy(copy.bytes.data(), tensor->data(), copy.bytes.size());
    }
    storage.tensors.push_back(std::move(copy));
    return true;
}

} // namespace

std::optional<RetainedSurfaceFrame> retainSurfaceFrame(
    const SurfaceFrame& source)
{
    auto storage = std::make_shared<RetainedSurfaceFrameStorage>();
    storage->tensors.reserve(7U);
    constexpr std::array<SurfaceAttributeKey, 7> keys = {
        SurfaceAttributeKey::Positions,
        SurfaceAttributeKey::Normals,
        SurfaceAttributeKey::Colors,
        SurfaceAttributeKey::Confidence,
        SurfaceAttributeKey::Labels,
        SurfaceAttributeKey::Validity,
        SurfaceAttributeKey::Uv,
    };

    for (const SurfaceAttributeKey key : keys) {
        if (!copyTensor(key, source, *storage)) {
            return std::nullopt;
        }
    }

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = source.frameId();
    descriptor.timestampNs = source.timestampNs();
    descriptor.extent = source.extent();
    descriptor.camera = source.camera();
    descriptor.qualityHint = source.qualityHint();
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source = source.source();
    descriptor.source.ownerToken = storage.get();
    descriptor.source.legacyPointImageFrame = nullptr;
    for (const auto& tensor : storage->tensors) {
        if (tensor.key == SurfaceAttributeKey::Positions && !tensor.bytes.empty()) {
            descriptor.source.sourceFrame = tensor.bytes.data();
            descriptor.source.legacyFrame = tensor.bytes.data();
            break;
        }
    }

    SurfaceFrame retainedFrame(descriptor);
    for (const auto& tensor : storage->tensors) {
        const TrackingStatusCode status = retainedFrame.storage().setTensor(
            SurfaceTensor::external(tensor.key,
                                    tensor.scalarType,
                                    tensor.shape,
                                    tensor.bytes.data(),
                                    FrameResidency::HostOnly));
        if (status != TrackingStatusCode::Ok) {
            return std::nullopt;
        }
    }

    RetainedSurfaceFrame retained;
    retained.frame = std::move(retainedFrame);
    retained.storage = std::move(storage);
    return retained;
}

} // namespace aidite::slam::tracking_v3
