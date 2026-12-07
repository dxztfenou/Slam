#include "TrackingV3/Coarse/CoarsePointCloudExtractor.h"

#include "DataStructures/PointImage.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/Surface/SurfaceView.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "CoarsePointCloudExtractor";

bool finiteXyz(float x, float y, float z) noexcept
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
           (std::abs(x) + std::abs(y) + std::abs(z) > 1.0e-6F);
}

void downsampleStridedInPlace(std::vector<float>& xyz, int maxPoints)
{
    if (maxPoints <= 0) {
        return;
    }
    const int count = static_cast<int>(xyz.size() / 3);
    if (count <= maxPoints) {
        return;
    }
    std::vector<float> sampled;
    sampled.reserve(static_cast<std::size_t>(maxPoints) * 3U);
    // 按固定步长抽取，保证每次运行的采样集合绝对确定且可复现。
    const double step = static_cast<double>(count) / static_cast<double>(maxPoints);
    int lastIndex = -1;
    for (int i = 0; i < maxPoints; ++i) {
        const int idx = std::min(count - 1, static_cast<int>(static_cast<double>(i) * step));
        if (idx == lastIndex) {
            continue;
        }
        lastIndex = idx;
        const std::size_t base = static_cast<std::size_t>(idx) * 3U;
        sampled.push_back(xyz[base + 0]);
        sampled.push_back(xyz[base + 1]);
        sampled.push_back(xyz[base + 2]);
    }
    xyz.swap(sampled);
}

Eigen::Vector3f computeCentroid(const std::vector<float>& xyz) noexcept
{
    const std::size_t count = xyz.size() / 3U;
    if (count == 0U) {
        return Eigen::Vector3f::Zero();
    }
    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        sx += static_cast<double>(xyz[i * 3U + 0U]);
        sy += static_cast<double>(xyz[i * 3U + 1U]);
        sz += static_cast<double>(xyz[i * 3U + 2U]);
    }
    const double inv = 1.0 / static_cast<double>(count);
    return Eigen::Vector3f(static_cast<float>(sx * inv),
                           static_cast<float>(sy * inv),
                           static_cast<float>(sz * inv));
}

TrackingResult<ExtractedPointCloud> extractFromPointImage(const PointImage& image,
                                                          int maxPoints)
{
    const int total = static_cast<int>(image.get_vn());
    const auto& coords = image.get_vCoords();
    const auto& weights = image.get_vWeights();
    if (total <= 0 || static_cast<int>(coords.size()) < total) {
        return TrackingResult<ExtractedPointCloud>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy reference PointImage has no coordinates");
    }

    ExtractedPointCloud cloud;
    cloud.usedNativeReference = true;
    const bool hasWeights = static_cast<int>(weights.size()) >= total;
    const int roughCount = std::max(1, image.count_vaildNum());
    const int stride = (maxPoints > 0 && roughCount > maxPoints)
        ? std::max(1, roughCount / maxPoints)
        : 1;
    cloud.xyz.reserve(static_cast<std::size_t>(std::min(total, roughCount)) * 3U);

    int validSeen = 0;
    for (int i = 0; i < total; ++i) {
        if (hasWeights && weights[static_cast<std::size_t>(i)] <= 0.0F) {
            continue;
        }
        const Eigen::Vector3f& p = coords[static_cast<std::size_t>(i)];
        if (!finiteXyz(p.x(), p.y(), p.z())) {
            continue;
        }
        if ((validSeen % stride) == 0) {
            cloud.xyz.push_back(p.x());
            cloud.xyz.push_back(p.y());
            cloud.xyz.push_back(p.z());
        }
        ++validSeen;
    }

    if (cloud.xyz.size() < 9U) {
        return TrackingResult<ExtractedPointCloud>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "legacy reference PointImage produced fewer than 3 valid points");
    }
    downsampleStridedInPlace(cloud.xyz, maxPoints);
    cloud.validPointCount = static_cast<int>(cloud.xyz.size() / 3U);
    cloud.centroid = computeCentroid(cloud.xyz);
    return TrackingResult<ExtractedPointCloud>::success(std::move(cloud));
}

} // namespace

TrackingResult<ExtractedPointCloud> extractCoarsePointCloudFromFrame(
    const SurfaceFrame& frame,
    int maxPoints)
{
    const SurfaceView view = frame.view(FrameResidency::HostOnly);
    const auto posResult = view.tensor(SurfaceAttributeKey::Positions);
    if (!posResult || posResult.value == nullptr ||
        posResult.value->scalarType() != SurfaceScalarType::Float32 ||
        posResult.value->residency() == FrameResidency::DeviceRequired ||
        posResult.value->data() == nullptr) {
        return TrackingResult<ExtractedPointCloud>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "SurfaceFrame lacks host Float32 Positions tensor");
    }
    const SurfaceTensor* positions = posResult.value;
    const int rank = positions->rank();
    if ((rank != 2 && rank != 3) || positions->dim(rank - 1) < 3) {
        return TrackingResult<ExtractedPointCloud>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "SurfaceFrame Positions tensor shape is invalid");
    }

    const int channels = static_cast<int>(positions->dim(rank - 1));
    const std::size_t totalSlots = positions->elementCount() / static_cast<std::size_t>(channels);
    const auto* posData = static_cast<const float*>(positions->data());

    const uint8_t* validData = nullptr;
    int validChannels = 1;
    if (rank == 3) {
        const auto valResult = view.tensor(SurfaceAttributeKey::Validity);
        if (valResult && valResult.value != nullptr &&
            valResult.value->scalarType() == SurfaceScalarType::UInt8 &&
            valResult.value->residency() != FrameResidency::DeviceRequired &&
            valResult.value->rank() == 3 &&
            valResult.value->dim(0) == positions->dim(0) &&
            valResult.value->dim(1) == positions->dim(1) &&
            valResult.value->dim(2) >= 1 &&
            valResult.value->data() != nullptr) {
            validData = static_cast<const uint8_t*>(valResult.value->data());
            validChannels = static_cast<int>(valResult.value->dim(2));
        }
    }

    ExtractedPointCloud cloud;
    cloud.xyz.reserve(std::min<std::size_t>(totalSlots, maxPoints > 0 ? static_cast<std::size_t>(maxPoints) * 2U : totalSlots) * 3U);

    // 若点数远超预算，按整数像素步长先做一遍有序抽取，再精确均衡下采样到 maxPoints。
    const std::size_t coarseStep = (maxPoints > 0 && totalSlots > static_cast<std::size_t>(maxPoints) * 4U)
        ? std::max<std::size_t>(1U, totalSlots / (static_cast<std::size_t>(maxPoints) * 3U))
        : 1U;

    for (std::size_t i = 0; i < totalSlots; i += coarseStep) {
        if (validData != nullptr && validData[i * static_cast<std::size_t>(validChannels)] == 0U) {
            continue;
        }
        const std::size_t base = i * static_cast<std::size_t>(channels);
        const float x = posData[base + 0U];
        const float y = posData[base + 1U];
        const float z = posData[base + 2U];
        if (!finiteXyz(x, y, z)) {
            continue;
        }
        cloud.xyz.push_back(x);
        cloud.xyz.push_back(y);
        cloud.xyz.push_back(z);
    }

    if (cloud.xyz.size() < 9U) {
        return TrackingResult<ExtractedPointCloud>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "SurfaceFrame yielded fewer than 3 valid points");
    }
    downsampleStridedInPlace(cloud.xyz, maxPoints);
    cloud.validPointCount = static_cast<int>(cloud.xyz.size() / 3U);
    cloud.centroid = computeCentroid(cloud.xyz);
    return TrackingResult<ExtractedPointCloud>::success(std::move(cloud));
}

TrackingResult<ExtractedPointCloud> extractCoarsePointCloudFromReference(
    const ReferenceResult& reference,
    int maxPoints)
{
    if (reference.orderedReferenceFrame != nullptr) {
        auto frameCloud = extractCoarsePointCloudFromFrame(
            *reference.orderedReferenceFrame, maxPoints);
        if (frameCloud) {
            return frameCloud;
        }
    }
    if (reference.nativeReferenceViewKind == ReferenceNativeViewKind::LegacyPointImage &&
        reference.nativeReferenceView != nullptr) {
        const auto* image = static_cast<const PointImage*>(reference.nativeReferenceView);
        return extractFromPointImage(*image, maxPoints);
    }
    return TrackingResult<ExtractedPointCloud>::failure(
        TrackingStatusCode::InvalidInput,
        kModule,
        "ReferenceResult lacks usable orderedReferenceFrame or LegacyPointImage");
}

} // namespace aidite::slam::tracking_v3
