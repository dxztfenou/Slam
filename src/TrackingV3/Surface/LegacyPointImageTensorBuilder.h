#pragma once

#include "DataStructures/PointImage.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"

#include <Eigen/Core>

namespace aidite::slam::tracking_v3 {

struct LegacyPointImageTensorBuildOptions {
    int sampleX = 1;
    int sampleY = 1;
    Eigen::Vector2f leftUpCoor = Eigen::Vector2f(-0.5F, -0.5F);
    bool requireCamera = true;
    bool enableColor = true;
    const char* noValidPointsReason =
        "legacy PointImage tensor frame has no valid points";
};

struct LegacyPointImageTensorBuild {
    PointImage pointImage;
    int validPointCount = 0;
};

const PointImage* nativeLegacyPointImageFrame(const SurfaceFrame& frame) noexcept;

TrackingResult<LegacyPointImageTensorBuild> buildLegacyPointImageFromSurfaceTensor(
    const SurfaceFrame& frame,
    const LegacyPointImageTensorBuildOptions& options);

TrackingResult<LegacyPointImageTensorBuild> buildLegacyPointImageFromSurfaceFrame(
    const SurfaceFrame& frame,
    const LegacyPointImageTensorBuildOptions& options);

} // namespace aidite::slam::tracking_v3
