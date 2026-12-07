#pragma once

#include "TrackingV3/Reference/ReferenceTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <Eigen/Core>

#include <vector>

namespace aidite::slam::tracking_v3 {

class SurfaceFrame;

// 从 TrackingV3 帧或参考表面中抽取扁平交错 Float32 XYZ 点云（单位 mm）。
struct ExtractedPointCloud {
    std::vector<float> xyz;
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    int validPointCount = 0;
    bool usedNativeReference = false;
};

// 从 SurfaceFrame 中按确定性步长提取有效 3D 点云（maxPoints == 0 表示保留全部有效点）。
TrackingResult<ExtractedPointCloud> extractCoarsePointCloudFromFrame(
    const SurfaceFrame& frame,
    int maxPoints = 0);

// 从 ReferenceResult（优先 orderedReferenceFrame，其次 legacy PointImage）提取有效 3D 点云。
TrackingResult<ExtractedPointCloud> extractCoarsePointCloudFromReference(
    const ReferenceResult& reference,
    int maxPoints = 0);

} // namespace aidite::slam::tracking_v3
