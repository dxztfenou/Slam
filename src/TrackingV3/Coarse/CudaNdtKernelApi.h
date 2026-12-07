#pragma once

#include <cstdint>

namespace aidite::slam::tracking_v3::cuda_ndt_detail {

constexpr int kReduceBlocks = 16;
constexpr int kReduceValuesPerBlock = 30;

struct alignas(16) PoseMatrixParam {
    float r00, r01, r02, tx;
    float r10, r11, r12, ty;
    float r20, r21, r22, tz;
};

struct CudaNdtWorkspaceState;

CudaNdtWorkspaceState* createWorkspace(
    int maxTargetPoints,
    int maxSourcePoints,
    int requestedDevice,
    int& selectedDeviceOut) noexcept;

void destroyWorkspace(CudaNdtWorkspaceState* ws) noexcept;

bool uploadPointClouds(
    CudaNdtWorkspaceState* ws,
    const float* targetXyz,
    int targetCount,
    const float* sourceXyz,
    int sourceCount) noexcept;

bool buildVoxelMap(
    CudaNdtWorkspaceState* ws,
    int targetCount,
    float voxelSize,
    int minPointsPerVoxel,
    int& validVoxelCountOut) noexcept;

bool evalAndAccumulate(
    CudaNdtWorkspaceState* ws,
    int sourceCount,
    float voxelSize,
    float d1,
    float d2,
    const PoseMatrixParam& pose,
    bool computeDerivatives,
    double* hostReductionsOut) noexcept;

} // namespace aidite::slam::tracking_v3::cuda_ndt_detail
