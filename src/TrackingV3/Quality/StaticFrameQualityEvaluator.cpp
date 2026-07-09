#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"

#include "TrackingV3/Surface/SurfaceFrame.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace aidite::slam::tracking_v3 {
namespace {

struct TensorLayout {
    std::size_t count = 0;
    int channels = 0;
};

TrackingResult<TensorLayout> describeTensor(const SurfaceTensor& tensor,
                                            SurfaceScalarType scalarType,
                                            int minimumChannels,
                                            const char* module)
{
    if (tensor.scalarType() != scalarType || tensor.data() == nullptr) {
        return TrackingResult<TensorLayout>::failure(TrackingStatusCode::InvalidInput,
                                                     module,
                                                     "surface tensor scalar type or data pointer is invalid");
    }

    TensorLayout layout;
    if (tensor.rank() == 3) {
        layout.count = static_cast<std::size_t>(tensor.dim(0) * tensor.dim(1));
        layout.channels = static_cast<int>(tensor.dim(2));
    } else if (tensor.rank() == 2) {
        layout.count = static_cast<std::size_t>(tensor.dim(0));
        layout.channels = static_cast<int>(tensor.dim(1));
    } else {
        return TrackingResult<TensorLayout>::failure(TrackingStatusCode::InvalidInput,
                                                     module,
                                                     "surface tensor rank must be packed or image layout");
    }

    if (layout.count == 0 || layout.channels < minimumChannels) {
        return TrackingResult<TensorLayout>::failure(TrackingStatusCode::InvalidInput,
                                                     module,
                                                     "surface tensor has insufficient layout");
    }
    return TrackingResult<TensorLayout>::success(layout);
}

bool finiteFloat3At(const SurfaceTensor& tensor,
                    const TensorLayout& layout,
                    std::size_t index) noexcept
{
    const auto* values = static_cast<const float*>(tensor.data());
    const std::size_t base = index * static_cast<std::size_t>(layout.channels);
    return std::isfinite(values[base]) &&
           std::isfinite(values[base + 1U]) &&
           std::isfinite(values[base + 2U]);
}

bool validAt(const SurfaceTensor* validity,
             const TensorLayout& validityLayout,
             std::size_t index) noexcept
{
    if (validity == nullptr || validity->data() == nullptr || validityLayout.count <= index) {
        return true;
    }
    const auto* values = static_cast<const unsigned char*>(validity->data());
    return values[index * static_cast<std::size_t>(validityLayout.channels)] != 0U;
}

} // namespace

TrackingResult<FrameQuality> StaticFrameQualityEvaluator::evaluate(const FrameQualityRequest& request)
{
    constexpr const char* kModule = "StaticFrameQualityEvaluator";

    FrameQuality quality;
    quality.frameId = request.frameId;

    if (request.frame == nullptr) {
        quality.status = TrackingStatusCode::InvalidInput;
        quality.reason = FrameQualityReason::EmptyFrame;
        auto failure = TrackingResult<FrameQuality>::failure(TrackingStatusCode::InvalidInput,
                                                             kModule,
                                                             "frame quality request frame is missing");
        failure.value = quality;
        return failure;
    }

    const SurfaceFrameQualityHint& hint = request.frame->qualityHint();
    if (hint.valid && hint.totalPointCount > 0U) {
        quality.validPointCount =
            std::min(hint.validPointCount, hint.totalPointCount);
        quality.totalPointCount = hint.totalPointCount;
        const double total = static_cast<double>(
            std::max<std::size_t>(hint.totalPointCount, 1U));
        quality.validRatio =
            static_cast<double>(quality.validPointCount) / total;
        quality.depthCoverage = quality.validRatio;
        const std::size_t normalCount =
            hint.validNormalCount > 0U ? hint.validNormalCount
                                       : quality.validPointCount;
        quality.normalCoverage =
            static_cast<double>(std::min(normalCount, hint.totalPointCount)) /
            total;
        if (quality.validPointCount == 0U) {
            quality.status = TrackingStatusCode::InvalidInput;
            quality.reason = FrameQualityReason::EmptyFrame;
            auto failure = TrackingResult<FrameQuality>::failure(
                TrackingStatusCode::InvalidInput,
                kModule,
                "surface frame quality hint reports no valid positions");
            failure.value = quality;
            return failure;
        }
        quality.status = TrackingStatusCode::Ok;
        quality.reason = FrameQualityReason::None;
        return TrackingResult<FrameQuality>::success(quality);
    }

    const auto positions = request.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions) {
        quality.status = positions.code;
        quality.reason = FrameQualityReason::EmptyFrame;
        auto failure = TrackingResult<FrameQuality>::failure(positions.code,
                                                             kModule,
                                                             "positions tensor is required for frame quality");
        failure.value = quality;
        return failure;
    }

    const auto positionLayout = describeTensor(*positions.value, SurfaceScalarType::Float32, 3, kModule);
    if (!positionLayout) {
        quality.status = positionLayout.code;
        quality.reason = FrameQualityReason::EmptyFrame;
        auto failure = TrackingResult<FrameQuality>::failure(positionLayout.code,
                                                             kModule,
                                                             positionLayout.error.reason);
        failure.value = quality;
        return failure;
    }

    const SurfaceTensor* validityTensor = nullptr;
    TensorLayout validityLayout;
    const auto validity = request.frame->storage().tensor(SurfaceAttributeKey::Validity);
    if (validity) {
        const auto layout = describeTensor(*validity.value, SurfaceScalarType::UInt8, 1, kModule);
        if (layout) {
            validityTensor = validity.value;
            validityLayout = layout.value;
        }
    }

    std::size_t validPositionCount = 0;
    for (std::size_t index = 0; index < positionLayout.value.count; ++index) {
        if (validAt(validityTensor, validityLayout, index) &&
            finiteFloat3At(*positions.value, positionLayout.value, index)) {
            ++validPositionCount;
        }
    }

    quality.validPointCount = validPositionCount;
    quality.totalPointCount = positionLayout.value.count;

    const double total = static_cast<double>(std::max<std::size_t>(positionLayout.value.count, 1U));
    quality.validRatio = static_cast<double>(validPositionCount) / total;
    quality.depthCoverage = quality.validRatio;

    const auto normals = request.frame->storage().tensor(SurfaceAttributeKey::Normals);
    if (normals) {
        const auto normalLayout = describeTensor(*normals.value, SurfaceScalarType::Float32, 3, kModule);
        if (normalLayout) {
            std::size_t validNormalCount = 0;
            const std::size_t normalCount = std::min(normalLayout.value.count, positionLayout.value.count);
            for (std::size_t index = 0; index < normalCount; ++index) {
                if (validAt(validityTensor, validityLayout, index) &&
                    finiteFloat3At(*normals.value, normalLayout.value, index)) {
                    ++validNormalCount;
                }
            }
            quality.normalCoverage = static_cast<double>(validNormalCount) / total;
        }
    }

    if (validPositionCount == 0) {
        quality.status = TrackingStatusCode::InvalidInput;
        quality.reason = FrameQualityReason::EmptyFrame;
        auto failure = TrackingResult<FrameQuality>::failure(TrackingStatusCode::InvalidInput,
                                                             kModule,
                                                             "surface frame has no valid positions");
        failure.value = quality;
        return failure;
    }

    quality.status = TrackingStatusCode::Ok;
    quality.reason = FrameQualityReason::None;
    return TrackingResult<FrameQuality>::success(quality);
}

} // namespace aidite::slam::tracking_v3
