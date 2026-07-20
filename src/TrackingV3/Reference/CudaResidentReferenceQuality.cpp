#include "TrackingV3/Reference/CudaResidentReferenceQuality.h"

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace aidite::slam::tracking_v3::cuda_resident_reference_detail {
namespace {

constexpr std::size_t kResidentReferenceQualityMaxFrameSamples = 4000U;
constexpr double kResidentReferenceQualityMaxDistanceMm = 3.0;

struct OrderedFloat3View {
    const SurfaceTensor* tensor = nullptr;
    std::size_t pointCount = 0U;
    int channels = 0;
};

struct OrderedReferenceQualityEstimate {
    int sampledCount = 0;
    int matchedCount = 0;
    double overlap = 0.0;
};

int boundedInt(std::size_t value) noexcept
{
    return value > static_cast<std::size_t>(std::numeric_limits<int>::max())
        ? std::numeric_limits<int>::max()
        : static_cast<int>(value);
}

std::optional<OrderedFloat3View> orderedFloat3View(
    const SurfaceFrame& frame,
    SurfaceAttributeKey key) noexcept
{
    const auto tensorResult = frame.storage().tensor(key);
    if (!tensorResult || tensorResult.value == nullptr) {
        return std::nullopt;
    }
    const SurfaceTensor& tensor = *tensorResult.value;
    if (tensor.scalarType() != SurfaceScalarType::Float32 ||
        tensor.data() == nullptr ||
        tensor.rank() != 3) {
        return std::nullopt;
    }
    const int height = static_cast<int>(tensor.dim(0));
    const int width = static_cast<int>(tensor.dim(1));
    const int channels = static_cast<int>(tensor.dim(2));
    if (height <= 0 || width <= 0 || channels < 3) {
        return std::nullopt;
    }
    OrderedFloat3View view;
    view.tensor = &tensor;
    view.pointCount = static_cast<std::size_t>(height) *
                      static_cast<std::size_t>(width);
    view.channels = channels;
    return view;
}

const SurfaceTensor* optionalValidityTensor(const SurfaceFrame& frame) noexcept
{
    const auto tensorResult =
        frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (!tensorResult || tensorResult.value == nullptr) {
        return nullptr;
    }
    const SurfaceTensor& tensor = *tensorResult.value;
    if (tensor.scalarType() != SurfaceScalarType::UInt8 ||
        tensor.data() == nullptr) {
        return nullptr;
    }
    return &tensor;
}

bool validityAt(const SurfaceTensor* validity,
                std::size_t pointIndex) noexcept
{
    if (validity == nullptr) {
        return true;
    }
    int channels = 1;
    std::size_t pointCount = 0U;
    if (validity->rank() == 3) {
        const int height = static_cast<int>(validity->dim(0));
        const int width = static_cast<int>(validity->dim(1));
        channels = static_cast<int>(validity->dim(2));
        if (height <= 0 || width <= 0 || channels <= 0) {
            return true;
        }
        pointCount = static_cast<std::size_t>(height) *
                     static_cast<std::size_t>(width);
    } else if (validity->rank() == 2) {
        pointCount = static_cast<std::size_t>(validity->dim(0));
        channels = static_cast<int>(validity->dim(1));
        if (channels <= 0) {
            channels = 1;
        }
    } else if (validity->rank() == 1) {
        pointCount = static_cast<std::size_t>(validity->dim(0));
        channels = 1;
    } else {
        return true;
    }
    if (pointIndex >= pointCount ||
        pointIndex * static_cast<std::size_t>(channels) >=
            validity->elementCount()) {
        return false;
    }
    const auto* values = static_cast<const unsigned char*>(validity->data());
    return values[pointIndex * static_cast<std::size_t>(channels)] != 0U;
}

Eigen::Vector3f readFloat3(const OrderedFloat3View& view,
                           std::size_t pointIndex) noexcept
{
    const auto* values = static_cast<const float*>(view.tensor->data());
    const std::size_t base =
        pointIndex * static_cast<std::size_t>(view.channels);
    return Eigen::Vector3f(values[base],
                           values[base + 1U],
                           values[base + 2U]);
}

bool finite3(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) &&
           std::isfinite(value.y()) &&
           std::isfinite(value.z());
}

std::optional<OrderedReferenceQualityEstimate>
estimateComparableOrderedReferenceQuality(
    const SurfaceMapReferenceRequest& request,
    const SurfaceFrame& orderedReferenceFrame,
    const Eigen::Matrix4f& orderedReferencePose,
    bool orderedReferencePoseValid) noexcept
{
    if (request.frame == nullptr ||
        !request.predictedPoseValid ||
        !orderedReferencePoseValid) {
        return std::nullopt;
    }
    const auto sourceView =
        orderedFloat3View(*request.frame, SurfaceAttributeKey::Positions);
    const auto referenceView =
        orderedFloat3View(orderedReferenceFrame, SurfaceAttributeKey::Positions);
    if (!sourceView || !referenceView) {
        return std::nullopt;
    }
    const std::size_t comparablePointCount =
        std::min(sourceView->pointCount, referenceView->pointCount);
    if (comparablePointCount == 0U) {
        return std::nullopt;
    }
    const std::size_t stride =
        comparablePointCount <= kResidentReferenceQualityMaxFrameSamples
            ? 1U
            : (comparablePointCount +
               kResidentReferenceQualityMaxFrameSamples - 1U) /
                  kResidentReferenceQualityMaxFrameSamples;
    const double maxDistanceSquared =
        kResidentReferenceQualityMaxDistanceMm *
        kResidentReferenceQualityMaxDistanceMm;
    const SurfaceTensor* sourceValidity =
        optionalValidityTensor(*request.frame);
    const SurfaceTensor* referenceValidity =
        optionalValidityTensor(orderedReferenceFrame);
    const Eigen::Matrix4f currentToReference =
        orderedReferencePose.inverse() * request.predictedPose;

    OrderedReferenceQualityEstimate quality;
    for (std::size_t pointIndex = 0U; pointIndex < comparablePointCount;
         pointIndex += stride) {
        if (!validityAt(sourceValidity, pointIndex) ||
            !validityAt(referenceValidity, pointIndex)) {
            continue;
        }
        const Eigen::Vector3f sourcePoint =
            readFloat3(*sourceView, pointIndex);
        const Eigen::Vector3f referencePoint =
            readFloat3(*referenceView, pointIndex);
        if (!finite3(sourcePoint) ||
            !finite3(referencePoint) ||
            referencePoint.norm() <= 1.0e-5F) {
            continue;
        }
        const Eigen::Vector4f homogeneous(sourcePoint.x(),
                                          sourcePoint.y(),
                                          sourcePoint.z(),
                                          1.0F);
        const Eigen::Vector3f mappedPoint =
            (currentToReference * homogeneous).head<3>();
        if (!finite3(mappedPoint)) {
            continue;
        }
        ++quality.sampledCount;
        if (static_cast<double>((mappedPoint - referencePoint).squaredNorm()) <=
            maxDistanceSquared) {
            ++quality.matchedCount;
        }
    }
    if (quality.sampledCount <= 0) {
        return std::nullopt;
    }
    quality.overlap =
        static_cast<double>(quality.matchedCount) /
        static_cast<double>(quality.sampledCount);
    return quality;
}

} // namespace

ReferenceQuality makeResidentReferenceQuality(
    const SurfaceMapReferenceRequest& request,
    const CudaTsdfGuidedRaycastReferenceResult& residentReference) noexcept
{
    ReferenceQuality quality;
    quality.sourceValidCount =
        boundedInt(residentReference.validReferencePointCount);
    quality.validCount = quality.sourceValidCount;
    quality.overlap = quality.sourceValidCount > 0
        ? 1.0
        : residentReference.overlap;

    if (residentReference.orderedReferenceFrame == nullptr) {
        return quality;
    }
    const auto comparableQuality = estimateComparableOrderedReferenceQuality(
        request,
        *residentReference.orderedReferenceFrame,
        residentReference.orderedReferencePose,
        residentReference.orderedReferencePoseValid);
    if (!comparableQuality) {
        return quality;
    }
    quality.validCount = comparableQuality->matchedCount;
    quality.overlap = comparableQuality->overlap;
    return quality;
}

} // namespace aidite::slam::tracking_v3::cuda_resident_reference_detail
