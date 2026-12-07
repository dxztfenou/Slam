#pragma once

#include "TrackingV3/TrackingStatusCode.h"

#include <Eigen/Core>

#include <cstdint>
#include <memory>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct CudaNdtOptions {
    std::vector<float> voxelSizesMm = {2.5F, 1.2F};
    int maxIterationsPerLevel = 12;
    int maxSourcePoints = 1500;
    int maxTargetPoints = 65536;
    int minPointsPerVoxel = 4;
    int minValidTargetVoxels = 16;
    float outlierRatio = 0.55F;
    double stepStopTranslationMm = 0.01;
    double stepStopRotationRad = 0.0005;
    double minInlierRatio = 0.45;
    double maxMeanResidualMm = 0.85;
    bool usePredictedPoseInitialGuess = true;
    double trustRegionTranslationMm = 10.0;
    double trustRegionRotationRad = 0.45;
    double priorTranslationReg = 0.5;
    double priorRotationReg = 5.0;
    int requestedDevice = 0;
};

struct CudaNdtRequest {
    const float* targetXyz = nullptr;
    int targetCount = 0;
    const float* sourceXyz = nullptr;
    int sourceCount = 0;
    Eigen::Matrix4f initialCurrentToTarget = Eigen::Matrix4f::Identity();
    bool hasInitialGuess = false;
    Eigen::Vector3f targetCentroid = Eigen::Vector3f::Zero();
    Eigen::Vector3f sourceCentroid = Eigen::Vector3f::Zero();
};

struct CudaNdtResult {
    TrackingStatusCode status = TrackingStatusCode::DeviceUnavailable;
    Eigen::Matrix4f currentToTarget = Eigen::Matrix4f::Identity();
    double totalScore = 0.0;
    double meanResidualMm = 0.0;
    double inlierRatio = 0.0;
    int inlierCount = 0;
    int evaluatedSourceCount = 0;
    int validVoxelCount = 0;
    int totalIterations = 0;
    double alignSeconds = 0.0;
};

// 纯 CUDA 多尺度体素 NDT 求解器（固定工作区零高频分配，确定性原子构建与规约）。
class CudaNdtSolver final {
public:
    explicit CudaNdtSolver(CudaNdtOptions options = {});
    ~CudaNdtSolver();

    CudaNdtSolver(const CudaNdtSolver&) = delete;
    CudaNdtSolver& operator=(const CudaNdtSolver&) = delete;

    TrackingStatusCode ensureAllocated() noexcept;
    CudaNdtResult align(const CudaNdtRequest& request) noexcept;
    const CudaNdtOptions& options() const noexcept { return options_; }

private:
    struct Impl;
    CudaNdtOptions options_{};
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
