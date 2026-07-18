#pragma once

#include "TrackingV3/Surface/SurfaceTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <Eigen/Core>

#include <cstddef>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;
class SurfaceTensor;

struct OrderedSurfaceAccess {
    using NativeValidityFn = bool (*)(const void* nativeView,
                                      std::size_t pointIndex);
    using NativePointFn = Eigen::Vector3f (*)(const void* nativeView,
                                              std::size_t pointIndex);

    const SurfaceTensor* positions = nullptr;
    const SurfaceTensor* normals = nullptr;
    const SurfaceTensor* validity = nullptr;
    const void* nativeView = nullptr;
    NativeValidityFn nativeValidityAt = nullptr;
    NativePointFn nativePointAt = nullptr;
    NativePointFn nativeNormalAt = nullptr;
    int width = 0;
    int height = 0;
    int positionChannels = 0;
    int normalChannels = 0;
    int validityChannels = 0;
    SurfaceCameraModel camera{};

    bool hasNativeAccess() const noexcept;
};

TrackingResult<OrderedSurfaceAccess> buildOrderedSurfaceAccess(
    const SurfaceFrame& frame,
    bool requireCamera);

std::size_t orderedPointIndex(const OrderedSurfaceAccess& access,
                              int x,
                              int y) noexcept;

bool orderedValidityAt(const OrderedSurfaceAccess& access, int x, int y);

Eigen::Vector3f orderedPointAt(const OrderedSurfaceAccess& access,
                               int x,
                               int y);

Eigen::Vector3f orderedNormalAt(const OrderedSurfaceAccess& access,
                                int x,
                                int y);

} // namespace aidite::slam::tracking_v3
