#include "TrackingV3/Surface/LegacyOrderedSurfaceAccess.h"

#include "DataStructures/PointImage.h"

#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "LegacyOrderedSurfaceAccess";

bool isFinitePoint(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) && std::isfinite(value.y()) &&
           std::isfinite(value.z());
}

const PointImage* asPointImage(const void* nativePointImage) noexcept
{
    return static_cast<const PointImage*>(nativePointImage);
}

bool legacyPointImageValidityAt(const void* nativePointImage,
                                std::size_t pointIndex)
{
    const PointImage* frame = asPointImage(nativePointImage);
    if (frame == nullptr || pointIndex >= frame->get_vn()) {
        return false;
    }
    const Eigen::Vector3f& point = frame->get_vCoord(pointIndex);
    const Eigen::Vector3f& normal = frame->get_vNrv(pointIndex);
    return isFinitePoint(point) && isFinitePoint(normal) &&
           point.norm() > 1.0e-5F && normal.norm() > 1.0e-5F;
}

Eigen::Vector3f legacyPointImagePointAt(const void* nativePointImage,
                                        std::size_t pointIndex)
{
    return asPointImage(nativePointImage)->get_vCoord(pointIndex);
}

Eigen::Vector3f legacyPointImageNormalAt(const void* nativePointImage,
                                         std::size_t pointIndex)
{
    return asPointImage(nativePointImage)->get_vNrv(pointIndex);
}

} // namespace

TrackingResult<OrderedSurfaceAccess> buildLegacyPointImageOrderedSurfaceAccess(
    const void* nativePointImage,
    bool requireCamera)
{
    const PointImage* frame = asPointImage(nativePointImage);
    if (frame == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "native legacy point image is missing for projective alignment");
    }

    OrderedSurfaceAccess access;
    access.nativeView = frame;
    access.nativeValidityAt = &legacyPointImageValidityAt;
    access.nativePointAt = &legacyPointImagePointAt;
    access.nativeNormalAt = &legacyPointImageNormalAt;
    access.width = frame->get_image_width();
    access.height = frame->get_image_height();
    access.camera.valid = true;
    if (access.width <= 0 || access.height <= 0 ||
        frame->get_vn() <
            static_cast<std::size_t>(access.width * access.height)) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "native legacy point image extent is empty for projective alignment");
    }
    if (!frame->is_enable_vNormal() ||
        frame->get_vNrvs().size() <
            static_cast<std::size_t>(access.width * access.height)) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "native legacy point image normals are required for projective alignment");
    }
    if (requireCamera) {
        const CameraInParam& cameraParam = frame->get_camPar();
        access.camera.fx = static_cast<double>(cameraParam.get_fx());
        access.camera.fy = static_cast<double>(cameraParam.get_fy());
        access.camera.cx = static_cast<double>(cameraParam.get_cx());
        access.camera.cy = static_cast<double>(cameraParam.get_cy());
        access.camera.valid = std::abs(access.camera.fx) > 1.0e-9 &&
                              std::abs(access.camera.fy) > 1.0e-9;
        if (!access.camera.valid) {
            return TrackingResult<OrderedSurfaceAccess>::failure(
                TrackingStatusCode::InvalidInput,
                kModule,
                "valid camera intrinsics are required for native projective alignment");
        }
    }
    return TrackingResult<OrderedSurfaceAccess>::success(access);
}

} // namespace aidite::slam::tracking_v3
