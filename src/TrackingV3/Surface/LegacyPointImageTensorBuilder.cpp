#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

#include "TrackingV3/Surface/SurfaceTensor.h"

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyPointImageTensorBuilder";

struct OrderedSurfaceAccess {
    const SurfaceTensor* positions = nullptr;
    const SurfaceTensor* normals = nullptr;
    const SurfaceTensor* colors = nullptr;
    const SurfaceTensor* validity = nullptr;
    int width = 0;
    int height = 0;
    int positionChannels = 0;
    int normalChannels = 0;
    int colorChannels = 0;
    int validityChannels = 0;
    SurfaceCameraModel camera{};
};

bool isFiniteVector(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) &&
           std::isfinite(value.y()) &&
           std::isfinite(value.z());
}

TrackingResult<OrderedSurfaceAccess> buildOrderedSurfaceAccess(
    const SurfaceFrame& frame,
    bool requireCamera)
{
    OrderedSurfaceAccess access;
    auto positions = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->rank() != 3 ||
        positions.value->dim(2) < 3 ||
        positions.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 positions are required for legacy PointImage tensor build");
    }

    auto normals = frame.storage().tensor(SurfaceAttributeKey::Normals);
    if (!normals || normals.value == nullptr ||
        normals.value->scalarType() != SurfaceScalarType::Float32 ||
        normals.value->rank() != 3 ||
        normals.value->dim(0) != positions.value->dim(0) ||
        normals.value->dim(1) != positions.value->dim(1) ||
        normals.value->dim(2) < 3 ||
        normals.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 normals are required for legacy PointImage tensor build");
    }

    access.positions = positions.value;
    access.normals = normals.value;
    access.height = static_cast<int>(positions.value->dim(0));
    access.width = static_cast<int>(positions.value->dim(1));
    access.positionChannels = static_cast<int>(positions.value->dim(2));
    access.normalChannels = static_cast<int>(normals.value->dim(2));
    access.camera = frame.camera();
    if (access.width <= 0 || access.height <= 0) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered surface extent is empty for legacy PointImage tensor build");
    }
    if (requireCamera &&
        (!access.camera.valid ||
         std::abs(access.camera.fx) <= 1.0e-9 ||
         std::abs(access.camera.fy) <= 1.0e-9)) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "valid camera intrinsics are required for legacy PointImage tensor build");
    }

    auto validity = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validity && validity.value != nullptr &&
        validity.value->scalarType() == SurfaceScalarType::UInt8 &&
        validity.value->rank() == 3 &&
        validity.value->dim(0) == access.height &&
        validity.value->dim(1) == access.width &&
        validity.value->dim(2) >= 1 &&
        validity.value->data() != nullptr) {
        access.validity = validity.value;
        access.validityChannels = static_cast<int>(validity.value->dim(2));
    }

    auto colors = frame.storage().tensor(SurfaceAttributeKey::Colors);
    if (colors && colors.value != nullptr &&
        (colors.value->scalarType() == SurfaceScalarType::UInt8 ||
         colors.value->scalarType() == SurfaceScalarType::Float32) &&
        colors.value->rank() == 3 &&
        colors.value->dim(0) == access.height &&
        colors.value->dim(1) == access.width &&
        colors.value->dim(2) >= 3 &&
        colors.value->data() != nullptr) {
        access.colors = colors.value;
        access.colorChannels = static_cast<int>(colors.value->dim(2));
    }

    return TrackingResult<OrderedSurfaceAccess>::success(access);
}

std::size_t orderedPointIndex(const OrderedSurfaceAccess& access,
                              int x,
                              int y) noexcept
{
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(access.width) +
           static_cast<std::size_t>(x);
}

bool orderedValidityAt(const OrderedSurfaceAccess& access, int x, int y)
{
    if (x < 0 || y < 0 || x >= access.width || y >= access.height) {
        return false;
    }
    if (access.validity == nullptr ||
        access.validity->data() == nullptr ||
        access.validityChannels <= 0) {
        return true;
    }
    const auto* values =
        static_cast<const unsigned char*>(access.validity->data());
    return values[orderedPointIndex(access, x, y) *
                  static_cast<std::size_t>(access.validityChannels)] != 0U;
}

Eigen::Vector3f orderedFloat3At(const SurfaceTensor& tensor,
                                int channels,
                                std::size_t pointIndex)
{
    const auto* values = static_cast<const float*>(tensor.data());
    const std::size_t base =
        pointIndex * static_cast<std::size_t>(channels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

Eigen::Vector3f orderedColorAt(const OrderedSurfaceAccess& access,
                               std::size_t pointIndex)
{
    if (access.colors == nullptr ||
        access.colors->data() == nullptr ||
        access.colorChannels < 3) {
        return Eigen::Vector3f::Zero();
    }
    const std::size_t base =
        pointIndex * static_cast<std::size_t>(access.colorChannels);
    if (access.colors->scalarType() == SurfaceScalarType::UInt8) {
        const auto* values =
            static_cast<const unsigned char*>(access.colors->data());
        return Eigen::Vector3f(static_cast<float>(values[base]),
                               static_cast<float>(values[base + 1U]),
                               static_cast<float>(values[base + 2U]));
    }
    const auto* values = static_cast<const float*>(access.colors->data());
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

CameraInParam cameraForLegacyPointImage(const SurfaceFrame& frame)
{
    const SurfaceCameraModel& camera = frame.camera();
    return CameraInParam(camera.fx, camera.fy, camera.cx, camera.cy);
}

bool isLegacySnapshotValidPoint(const Eigen::Vector3f& point,
                                const Eigen::Vector3f& normal) noexcept
{
    return isFiniteVector(point) &&
           isFiniteVector(normal) &&
           point.z() > 0.0F &&
           normal.squaredNorm() >= 1.0e-8F;
}

} // namespace

const PointImage* nativeLegacyPointImageFrame(const SurfaceFrame& frame) noexcept
{
    if (frame.source().legacyPointImageFrame == nullptr) {
        return nullptr;
    }
    return static_cast<const PointImage*>(frame.source().legacyPointImageFrame);
}

TrackingResult<LegacyPointImageTensorBuild> buildLegacyPointImageFromSurfaceTensor(
    const SurfaceFrame& frame,
    const LegacyPointImageTensorBuildOptions& options)
{
    auto access = buildOrderedSurfaceAccess(frame, options.requireCamera);
    if (!access) {
        return TrackingResult<LegacyPointImageTensorBuild>::failure(
            access.code,
            kModule,
            access.error.reason,
            access.error.legacyCode);
    }

    LegacyPointImageTensorBuild output;
    output.pointImage.ini(access.value.width,
                          access.value.height,
                          cameraForLegacyPointImage(frame),
                          std::max(options.sampleX, 1),
                          std::max(options.sampleY, 1),
                          options.leftUpCoor);
    output.pointImage.setZero();
    output.pointImage.enable_vFlag();
    output.pointImage.enable_vWeight();
    output.pointImage.enable_vNormal();
    if (options.enableColor) {
        output.pointImage.enable_vColor();
    }
    output.pointImage.set_id(frame.frameId());

    for (int y = 0; y < access.value.height; ++y) {
        for (int x = 0; x < access.value.width; ++x) {
            if (!orderedValidityAt(access.value, x, y)) {
                continue;
            }
            const std::size_t pointIndex = orderedPointIndex(access.value, x, y);
            const Eigen::Vector3f point =
                orderedFloat3At(*access.value.positions,
                                access.value.positionChannels,
                                pointIndex);
            const Eigen::Vector3f normal =
                orderedFloat3At(*access.value.normals,
                                access.value.normalChannels,
                                pointIndex);
            if (!isLegacySnapshotValidPoint(point, normal)) {
                continue;
            }

            const int pixelIndex = static_cast<int>(pointIndex);
            output.pointImage.set_vCoord(pixelIndex, point);
            output.pointImage.set_vNrv(pixelIndex, normal);
            output.pointImage.set_vWeight(pixelIndex, 1.0F);
            if (options.enableColor && access.value.colors != nullptr) {
                output.pointImage.set_vColor(
                    pixelIndex,
                    orderedColorAt(access.value, pointIndex));
            }
            ++output.validPointCount;
        }
    }

    if (output.validPointCount <= 0) {
        return TrackingResult<LegacyPointImageTensorBuild>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            options.noValidPointsReason != nullptr
                ? options.noValidPointsReason
                : "legacy PointImage tensor frame has no valid points");
    }

    return TrackingResult<LegacyPointImageTensorBuild>::success(
        std::move(output));
}

TrackingResult<LegacyPointImageTensorBuild> buildLegacyPointImageFromSurfaceFrame(
    const SurfaceFrame& frame,
    const LegacyPointImageTensorBuildOptions& options)
{
    if (const PointImage* nativeFrame = nativeLegacyPointImageFrame(frame)) {
        const int validPointCount = std::max(nativeFrame->count_vaildNum(), 0);
        if (validPointCount > 0) {
            LegacyPointImageTensorBuild output;
            output.pointImage = *nativeFrame;
            output.validPointCount = validPointCount;
            return TrackingResult<LegacyPointImageTensorBuild>::success(
                std::move(output));
        }
    }

    return buildLegacyPointImageFromSurfaceTensor(frame, options);
}

} // namespace aidite::slam::tracking_v3
