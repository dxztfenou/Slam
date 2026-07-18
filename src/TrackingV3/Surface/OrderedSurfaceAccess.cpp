#include "TrackingV3/Surface/OrderedSurfaceAccess.h"

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceStorage.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {
namespace {

constexpr const char* kModule = "OrderedSurfaceAccess";

} // namespace

bool OrderedSurfaceAccess::hasNativeAccess() const noexcept
{
    return nativeView != nullptr && nativeValidityAt != nullptr &&
           nativePointAt != nullptr && nativeNormalAt != nullptr;
}

TrackingResult<OrderedSurfaceAccess> buildOrderedSurfaceAccess(
    const SurfaceFrame& frame,
    bool requireCamera)
{
    OrderedSurfaceAccess access;
    auto positions = frame.storage().tensor(SurfaceAttributeKey::Positions);
    if (!positions || positions.value == nullptr ||
        positions.value->scalarType() != SurfaceScalarType::Float32 ||
        positions.value->rank() != 3 || positions.value->dim(2) < 3 ||
        positions.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 positions are required for projective alignment");
    }
    auto normals = frame.storage().tensor(SurfaceAttributeKey::Normals);
    if (!normals || normals.value == nullptr ||
        normals.value->scalarType() != SurfaceScalarType::Float32 ||
        normals.value->rank() != 3 ||
        normals.value->dim(0) != positions.value->dim(0) ||
        normals.value->dim(1) != positions.value->dim(1) ||
        normals.value->dim(2) < 3 || normals.value->data() == nullptr) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "ordered Float32 normals are required for projective alignment");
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
            "ordered surface extent is empty for projective alignment");
    }
    if (requireCamera && (!access.camera.valid ||
                          std::abs(access.camera.fx) <= 1.0e-9 ||
                          std::abs(access.camera.fy) <= 1.0e-9)) {
        return TrackingResult<OrderedSurfaceAccess>::failure(
            TrackingStatusCode::InvalidInput,
            kModule,
            "valid camera intrinsics are required for projective alignment");
    }

    auto validity = frame.storage().tensor(SurfaceAttributeKey::Validity);
    if (validity && validity.value != nullptr &&
        validity.value->scalarType() == SurfaceScalarType::UInt8 &&
        validity.value->rank() == 3 &&
        validity.value->dim(0) == access.height &&
        validity.value->dim(1) == access.width &&
        validity.value->dim(2) >= 1 && validity.value->data() != nullptr) {
        access.validity = validity.value;
        access.validityChannels = static_cast<int>(validity.value->dim(2));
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
    const std::size_t pointIndex = orderedPointIndex(access, x, y);
    if (access.hasNativeAccess()) {
        return access.nativeValidityAt(access.nativeView, pointIndex);
    }
    if (access.validity == nullptr || access.validity->data() == nullptr ||
        access.validityChannels <= 0) {
        return true;
    }
    const auto* values =
        static_cast<const unsigned char*>(access.validity->data());
    return values[pointIndex * static_cast<std::size_t>(access.validityChannels)] !=
           0U;
}

Eigen::Vector3f orderedPointAt(const OrderedSurfaceAccess& access, int x, int y)
{
    const std::size_t pointIndex = orderedPointIndex(access, x, y);
    if (access.hasNativeAccess()) {
        return access.nativePointAt(access.nativeView, pointIndex);
    }
    const auto* values = static_cast<const float*>(access.positions->data());
    const std::size_t base =
        pointIndex * static_cast<std::size_t>(access.positionChannels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

Eigen::Vector3f orderedNormalAt(const OrderedSurfaceAccess& access, int x, int y)
{
    const std::size_t pointIndex = orderedPointIndex(access, x, y);
    if (access.hasNativeAccess()) {
        return access.nativeNormalAt(access.nativeView, pointIndex);
    }
    const auto* values = static_cast<const float*>(access.normals->data());
    const std::size_t base =
        pointIndex * static_cast<std::size_t>(access.normalChannels);
    return Eigen::Vector3f(values[base], values[base + 1U], values[base + 2U]);
}

} // namespace aidite::slam::tracking_v3
