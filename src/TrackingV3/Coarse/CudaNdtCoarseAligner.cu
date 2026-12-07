#include "TrackingV3/Coarse/CudaNdtKernelApi.h"

#include <cuda_runtime_api.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

namespace aidite::slam::tracking_v3::cuda_ndt_detail {
namespace {

constexpr std::uint32_t kHashCapacity = 32768U;
constexpr std::uint32_t kHashMask = kHashCapacity - 1U;
constexpr int kMaxProbeSteps = 32;
constexpr std::uint64_t kEmptyHashKey = 0xFFFFFFFFFFFFFFFFULL;
constexpr int kBlockThreads = 128;
constexpr int kWarpsPerBlock = kBlockThreads / 32;
constexpr double kFixedPointCoordScale = 1000.0;
constexpr double kFixedPointOuterScale = 1000000.0;
constexpr float kMaxCoordAbsMm = 450.0F;

struct NdtVoxel {
    float meanX;
    float meanY;
    float meanZ;
    float ic00;
    float ic01;
    float ic02;
    float ic11;
    float ic12;
    float ic22;
    int valid;
};

__host__ __device__ inline std::uint64_t packVoxelKey(int vx, int vy, int vz) noexcept
{
    constexpr int kBias = 524288;
    const std::uint64_t ux = static_cast<std::uint64_t>(vx + kBias) & 0xFFFFFULL;
    const std::uint64_t uy = static_cast<std::uint64_t>(vy + kBias) & 0xFFFFFULL;
    const std::uint64_t uz = static_cast<std::uint64_t>(vz + kBias) & 0xFFFFFULL;
    return (ux << 40) | (uy << 20) | uz;
}

__host__ __device__ inline std::uint32_t hashVoxelKey(std::uint64_t key) noexcept
{
    key ^= key >> 33;
    key *= 0xff51afd7ed558ccdULL;
    key ^= key >> 33;
    return static_cast<std::uint32_t>(key) & kHashMask;
}

__device__ inline int findOrInsertVoxelSlot(
    std::uint64_t key,
    unsigned long long* hashKeys) noexcept
{
    std::uint32_t slot = hashVoxelKey(key);
    for (int step = 0; step < kMaxProbeSteps; ++step) {
        const unsigned long long expected = kEmptyHashKey;
        const unsigned long long prev =
            atomicCAS(&hashKeys[slot], expected, static_cast<unsigned long long>(key));
        if (prev == expected || prev == static_cast<unsigned long long>(key)) {
            return static_cast<int>(slot);
        }
        slot = (slot + 1U) & kHashMask;
    }
    return -1;
}

__device__ inline int findVoxelSlot(
    std::uint64_t key,
    const unsigned long long* hashKeys) noexcept
{
    std::uint32_t slot = hashVoxelKey(key);
    for (int step = 0; step < kMaxProbeSteps; ++step) {
        const unsigned long long cur = hashKeys[slot];
        if (cur == static_cast<unsigned long long>(key)) {
            return static_cast<int>(slot);
        }
        if (cur == kEmptyHashKey) {
            return -1;
        }
        slot = (slot + 1U) & kHashMask;
    }
    return -1;
}

__global__ void clearHashTableKernel(
    unsigned long long* hashKeys,
    int* counts,
    long long* sumX,
    long long* sumY,
    long long* sumZ,
    long long* sumXX,
    long long* sumXY,
    long long* sumXZ,
    long long* sumYY,
    long long* sumYZ,
    long long* sumZZ,
    NdtVoxel* voxels,
    int* validVoxelCounter)
{
    const std::uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx < kHashCapacity) {
        hashKeys[idx] = kEmptyHashKey;
        counts[idx] = 0;
        sumX[idx] = 0;
        sumY[idx] = 0;
        sumZ[idx] = 0;
        sumXX[idx] = 0;
        sumXY[idx] = 0;
        sumXZ[idx] = 0;
        sumYY[idx] = 0;
        sumYZ[idx] = 0;
        sumZZ[idx] = 0;
        voxels[idx].valid = 0;
    }
    if (idx == 0U && validVoxelCounter != nullptr) {
        *validVoxelCounter = 0;
    }
}

__global__ void accumulateVoxelsKernel(
    const float* targetXyz,
    int targetCount,
    float invVoxelSize,
    unsigned long long* hashKeys,
    int* counts,
    long long* sumX,
    long long* sumY,
    long long* sumZ,
    long long* sumXX,
    long long* sumXY,
    long long* sumXZ,
    long long* sumYY,
    long long* sumYZ,
    long long* sumZZ)
{
    const int idx = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
    if (idx >= targetCount) {
        return;
    }
    const float x = targetXyz[idx * 3 + 0];
    const float y = targetXyz[idx * 3 + 1];
    const float z = targetXyz[idx * 3 + 2];
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) ||
        fabsf(x) > kMaxCoordAbsMm || fabsf(y) > kMaxCoordAbsMm || fabsf(z) > kMaxCoordAbsMm) {
        return;
    }
    const int vx = static_cast<int>(floorf(x * invVoxelSize));
    const int vy = static_cast<int>(floorf(y * invVoxelSize));
    const int vz = static_cast<int>(floorf(z * invVoxelSize));
    if (abs(vx) >= 500000 || abs(vy) >= 500000 || abs(vz) >= 500000) {
        return;
    }
    const int slot = findOrInsertVoxelSlot(packVoxelKey(vx, vy, vz), hashKeys);
    if (slot < 0) {
        return;
    }
    const double dx = static_cast<double>(x);
    const double dy = static_cast<double>(y);
    const double dz = static_cast<double>(z);
    atomicAdd(&counts[slot], 1);
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumX[slot]),
              static_cast<unsigned long long>(llround(dx * kFixedPointCoordScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumY[slot]),
              static_cast<unsigned long long>(llround(dy * kFixedPointCoordScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumZ[slot]),
              static_cast<unsigned long long>(llround(dz * kFixedPointCoordScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumXX[slot]),
              static_cast<unsigned long long>(llround(dx * dx * kFixedPointOuterScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumXY[slot]),
              static_cast<unsigned long long>(llround(dx * dy * kFixedPointOuterScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumXZ[slot]),
              static_cast<unsigned long long>(llround(dx * dz * kFixedPointOuterScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumYY[slot]),
              static_cast<unsigned long long>(llround(dy * dy * kFixedPointOuterScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumYZ[slot]),
              static_cast<unsigned long long>(llround(dy * dz * kFixedPointOuterScale)));
    atomicAdd(reinterpret_cast<unsigned long long*>(&sumZZ[slot]),
              static_cast<unsigned long long>(llround(dz * dz * kFixedPointOuterScale)));
}

// 3x3 对称矩阵 Jacobi 特征分解与正定正则化求逆 .
__device__ inline void jacobiSym3x3Inverse(
    double a00, double a01, double a02, double a11, double a12, double a22,
    double minEigenFloor,
    float& ic00, float& ic01, float& ic02, float& ic11, float& ic12, float& ic22) noexcept
{
    double D[3][3] = {
        {a00, a01, a02},
        {a01, a11, a12},
        {a02, a12, a22},
    };
    double V[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
    };
    for (int iter = 0; iter < 12; ++iter) {
        int p = 0;
        int q = 1;
        double maxOff = fabs(D[0][1]);
        if (fabs(D[0][2]) > maxOff) {
            maxOff = fabs(D[0][2]);
            p = 0;
            q = 2;
        }
        if (fabs(D[1][2]) > maxOff) {
            maxOff = fabs(D[1][2]);
            p = 1;
            q = 2;
        }
        if (maxOff < 1.0e-12) {
            break;
        }
        const double app = D[p][p];
        const double aqq = D[q][q];
        const double apq = D[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0)
            ? (1.0 / (tau + sqrt(1.0 + tau * tau)))
            : (-1.0 / (-tau + sqrt(1.0 + tau * tau)));
        const double c = 1.0 / sqrt(1.0 + t * t);
        const double s = t * c;

        D[p][p] = app - t * apq;
        D[q][q] = aqq + t * apq;
        D[p][q] = 0.0;
        D[q][p] = 0.0;
        const int r = 3 - p - q;
        const double dpr = D[p][r];
        const double dqr = D[q][r];
        D[p][r] = c * dpr - s * dqr;
        D[r][p] = D[p][r];
        D[q][r] = s * dpr + c * dqr;
        D[r][q] = D[q][r];

        for (int row = 0; row < 3; ++row) {
            const double vp = V[row][p];
            const double vq = V[row][q];
            V[row][p] = c * vp - s * vq;
            V[row][q] = s * vp + c * vq;
        }
    }

    const double maxEig = fmax(D[0][0], fmax(D[1][1], fmax(D[2][2], minEigenFloor)));
    const double regFloor = fmax(0.01 * maxEig, minEigenFloor);
    const double inv0 = 1.0 / fmax(D[0][0], regFloor);
    const double inv1 = 1.0 / fmax(D[1][1], regFloor);
    const double inv2 = 1.0 / fmax(D[2][2], regFloor);

    auto entry = [&](int i, int j) noexcept {
        return static_cast<float>(
            V[i][0] * inv0 * V[j][0] +
            V[i][1] * inv1 * V[j][1] +
            V[i][2] * inv2 * V[j][2]);
    };
    ic00 = entry(0, 0);
    ic01 = entry(0, 1);
    ic02 = entry(0, 2);
    ic11 = entry(1, 1);
    ic12 = entry(1, 2);
    ic22 = entry(2, 2);
}

__global__ void finalizeVoxelsKernel(
    const unsigned long long* hashKeys,
    const int* counts,
    const long long* sumX,
    const long long* sumY,
    const long long* sumZ,
    const long long* sumXX,
    const long long* sumXY,
    const long long* sumXZ,
    const long long* sumYY,
    const long long* sumYZ,
    const long long* sumZZ,
    int minPointsPerVoxel,
    float voxelSize,
    NdtVoxel* voxels,
    int* validVoxelCounter)
{
    const std::uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= kHashCapacity) {
        return;
    }
    if (hashKeys[idx] == kEmptyHashKey) {
        return;
    }
    const int n = counts[idx];
    if (n < minPointsPerVoxel) {
        voxels[idx].valid = 0;
        return;
    }
    const double dn = static_cast<double>(n);
    const double mx = static_cast<double>(sumX[idx]) / (dn * kFixedPointCoordScale);
    const double my = static_cast<double>(sumY[idx]) / (dn * kFixedPointCoordScale);
    const double mz = static_cast<double>(sumZ[idx]) / (dn * kFixedPointCoordScale);

    const double invNMinus1 = 1.0 / static_cast<double>(n - 1);
    const double cxx = (static_cast<double>(sumXX[idx]) / kFixedPointOuterScale - dn * mx * mx) * invNMinus1;
    const double cxy = (static_cast<double>(sumXY[idx]) / kFixedPointOuterScale - dn * mx * my) * invNMinus1;
    const double cxz = (static_cast<double>(sumXZ[idx]) / kFixedPointOuterScale - dn * mx * mz) * invNMinus1;
    const double cyy = (static_cast<double>(sumYY[idx]) / kFixedPointOuterScale - dn * my * my) * invNMinus1;
    const double cyz = (static_cast<double>(sumYZ[idx]) / kFixedPointOuterScale - dn * my * mz) * invNMinus1;
    const double czz = (static_cast<double>(sumZZ[idx]) / kFixedPointOuterScale - dn * mz * mz) * invNMinus1;

    NdtVoxel voxel{};
    voxel.meanX = static_cast<float>(mx);
    voxel.meanY = static_cast<float>(my);
    voxel.meanZ = static_cast<float>(mz);
    const double floorEig = 0.0025 * static_cast<double>(voxelSize) * static_cast<double>(voxelSize);
    jacobiSym3x3Inverse(cxx, cxy, cxz, cyy, cyz, czz, floorEig,
                        voxel.ic00, voxel.ic01, voxel.ic02,
                        voxel.ic11, voxel.ic12, voxel.ic22);
    voxel.valid = 1;
    voxels[idx] = voxel;
    atomicAdd(validVoxelCounter, 1);
}

__global__ void ndtEvaluateAndAccumulateKernel(
    const float* sourceXyz,
    int sourceCount,
    const unsigned long long* hashKeys,
    const NdtVoxel* voxels,
    float voxelSize,
    float invVoxelSize,
    float d1,
    float d2,
    PoseMatrixParam pose,
    bool computeDerivatives,
    double* blockReductions)
{
    __shared__ double warpAcc[kWarpsPerBlock][kReduceValuesPerBlock];

    double local[kReduceValuesPerBlock];
    for (int i = 0; i < kReduceValuesPerBlock; ++i) {
        local[i] = 0.0;
    }

    const int tid = static_cast<int>(threadIdx.x);
    const int globalStart = static_cast<int>(blockIdx.x) * kBlockThreads + tid;
    const int stride = kReduceBlocks * kBlockThreads;
    const float inlierDistSqThresh = voxelSize * voxelSize;

    for (int idx = globalStart; idx < sourceCount; idx += stride) {
        const float sx = sourceXyz[idx * 3 + 0];
        const float sy = sourceXyz[idx * 3 + 1];
        const float sz = sourceXyz[idx * 3 + 2];

        const float px = pose.r00 * sx + pose.r01 * sy + pose.r02 * sz + pose.tx;
        const float py = pose.r10 * sx + pose.r11 * sy + pose.r12 * sz + pose.ty;
        const float pz = pose.r20 * sx + pose.r21 * sy + pose.r22 * sz + pose.tz;

        // 检索 2x2x2 相邻体素以避免硬体素边界梯度跳变 .
        const int bx = static_cast<int>(floorf(px * invVoxelSize - 0.5F));
        const int by = static_cast<int>(floorf(py * invVoxelSize - 0.5F));
        const int bz = static_cast<int>(floorf(pz * invVoxelSize - 0.5F));

        float minEuclidDistSq = 1.0e12F;
        bool hitAnyVoxel = false;

        for (int dz = 0; dz <= 1; ++dz) {
            for (int dy = 0; dy <= 1; ++dy) {
                for (int dx = 0; dx <= 1; ++dx) {
                    const int slot = findVoxelSlot(
                        packVoxelKey(bx + dx, by + dy, bz + dz), hashKeys);
                    if (slot < 0) {
                        continue;
                    }
                    const NdtVoxel v = voxels[slot];
                    if (v.valid == 0) {
                        continue;
                    }
                    const float qx = px - v.meanX;
                    const float qy = py - v.meanY;
                    const float qz = pz - v.meanZ;
                    const float euclidDistSq = qx * qx + qy * qy + qz * qz;
                    if (euclidDistSq < minEuclidDistSq) {
                        minEuclidDistSq = euclidDistSq;
                        hitAnyVoxel = true;
                    }

                    const double pqx = static_cast<double>(v.ic00) * qx +
                                       static_cast<double>(v.ic01) * qy +
                                       static_cast<double>(v.ic02) * qz;
                    const double pqy = static_cast<double>(v.ic01) * qx +
                                       static_cast<double>(v.ic11) * qy +
                                       static_cast<double>(v.ic12) * qz;
                    const double pqz = static_cast<double>(v.ic02) * qx +
                                       static_cast<double>(v.ic12) * qy +
                                       static_cast<double>(v.ic22) * qz;
                    const double mahalSq = qx * pqx + qy * pqy + qz * pqz;
                    if (mahalSq > 16.0) {
                        continue;
                    }

                    const double expVal = exp(-0.5 * static_cast<double>(d2) * mahalSq);
                    local[27] += static_cast<double>(d1) * expVal;

                    if (computeDerivatives) {
                        const double w = static_cast<double>(d1) * static_cast<double>(d2) * expVal;
                        const double jx[6] = {1.0, 0.0, 0.0, 0.0, static_cast<double>(pz), -static_cast<double>(py)};
                        const double jy[6] = {0.0, 1.0, 0.0, -static_cast<double>(pz), 0.0, static_cast<double>(px)};
                        const double jz[6] = {0.0, 0.0, 1.0, static_cast<double>(py), -static_cast<double>(px), 0.0};

                        for (int c = 0; c < 6; ++c) {
                            local[21 + c] += w * (jx[c] * pqx + jy[c] * pqy + jz[c] * pqz);
                        }

                        double icjx[6], icjy[6], icjz[6];
                        for (int c = 0; c < 6; ++c) {
                            icjx[c] = v.ic00 * jx[c] + v.ic01 * jy[c] + v.ic02 * jz[c];
                            icjy[c] = v.ic01 * jx[c] + v.ic11 * jy[c] + v.ic12 * jz[c];
                            icjz[c] = v.ic02 * jx[c] + v.ic12 * jy[c] + v.ic22 * jz[c];
                        }
                        int hPos = 0;
                        for (int r = 0; r < 6; ++r) {
                            for (int c = r; c < 6; ++c) {
                                local[hPos++] += w * (jx[r] * icjx[c] + jy[r] * icjy[c] + jz[r] * icjz[c]);
                            }
                        }
                    }
                }
            }
        }

        if (hitAnyVoxel && minEuclidDistSq <= inlierDistSqThresh) {
            local[28] += sqrt(static_cast<double>(minEuclidDistSq));
            local[29] += 1.0;
        }
    }

    const unsigned int fullMask = 0xFFFFFFFFU;
    const int warpId = tid >> 5;
    const int laneId = tid & 31;
    for (int i = 0; i < kReduceValuesPerBlock; ++i) {
        double v = local[i];
        for (int offset = 16; offset > 0; offset >>= 1) {
            v += __shfl_down_sync(fullMask, v, offset);
        }
        if (laneId == 0) {
            warpAcc[warpId][i] = v;
        }
    }
    __syncthreads();

    if (tid == 0) {
        double* blockOut = blockReductions + static_cast<int>(blockIdx.x) * kReduceValuesPerBlock;
        for (int i = 0; i < kReduceValuesPerBlock; ++i) {
            double total = 0.0;
            for (int w = 0; w < kWarpsPerBlock; ++w) {
                total += warpAcc[w][i];
            }
            blockOut[i] = total;
        }
    }
}

} // namespace

struct CudaNdtWorkspaceState {
    int deviceId = 0;
    cudaStream_t stream = nullptr;
    int maxTargetCap = 0;
    int maxSourceCap = 0;

    float* d_targetXyz = nullptr;
    float* d_sourceXyz = nullptr;
    unsigned long long* d_hashKeys = nullptr;
    int* d_counts = nullptr;
    long long* d_sumX = nullptr;
    long long* d_sumY = nullptr;
    long long* d_sumZ = nullptr;
    long long* d_sumXX = nullptr;
    long long* d_sumXY = nullptr;
    long long* d_sumXZ = nullptr;
    long long* d_sumYY = nullptr;
    long long* d_sumYZ = nullptr;
    long long* d_sumZZ = nullptr;
    NdtVoxel* d_voxels = nullptr;
    int* d_validVoxelCounter = nullptr;
    double* d_blockReductions = nullptr;
};

CudaNdtWorkspaceState* createWorkspace(
    int maxTargetPoints,
    int maxSourcePoints,
    int requestedDevice,
    int& selectedDeviceOut) noexcept
{
    int deviceCount = 0;
    if (cudaGetDeviceCount(&deviceCount) != cudaSuccess || deviceCount <= 0) {
        return nullptr;
    }
    const int deviceId = (std::min)(deviceCount - 1, (std::max)(0, requestedDevice));
    if (cudaSetDevice(deviceId) != cudaSuccess) {
        return nullptr;
    }
    auto* ws = new (std::nothrow) CudaNdtWorkspaceState();
    if (ws == nullptr) {
        return nullptr;
    }
    ws->deviceId = deviceId;
    ws->maxTargetCap = (std::max)(1024, maxTargetPoints);
    ws->maxSourceCap = (std::max)(256, maxSourcePoints);
    if (cudaStreamCreateWithFlags(&ws->stream, cudaStreamNonBlocking) != cudaSuccess) {
        destroyWorkspace(ws);
        return nullptr;
    }

    const auto allocCount = [](auto** ptr, std::size_t count) noexcept {
        using T = std::remove_pointer_t<decltype(*ptr)>;
        return cudaMalloc(reinterpret_cast<void**>(ptr), count * sizeof(T)) == cudaSuccess;
    };
    const bool ok =
        allocCount(&ws->d_targetXyz, static_cast<std::size_t>(ws->maxTargetCap) * 3U) &&
        allocCount(&ws->d_sourceXyz, static_cast<std::size_t>(ws->maxSourceCap) * 3U) &&
        allocCount(&ws->d_hashKeys, kHashCapacity) &&
        allocCount(&ws->d_counts, kHashCapacity) &&
        allocCount(&ws->d_sumX, kHashCapacity) &&
        allocCount(&ws->d_sumY, kHashCapacity) &&
        allocCount(&ws->d_sumZ, kHashCapacity) &&
        allocCount(&ws->d_sumXX, kHashCapacity) &&
        allocCount(&ws->d_sumXY, kHashCapacity) &&
        allocCount(&ws->d_sumXZ, kHashCapacity) &&
        allocCount(&ws->d_sumYY, kHashCapacity) &&
        allocCount(&ws->d_sumYZ, kHashCapacity) &&
        allocCount(&ws->d_sumZZ, kHashCapacity) &&
        allocCount(&ws->d_voxels, kHashCapacity) &&
        allocCount(&ws->d_validVoxelCounter, 1U) &&
        allocCount(&ws->d_blockReductions, static_cast<std::size_t>(kReduceBlocks * kReduceValuesPerBlock));
    if (!ok) {
        destroyWorkspace(ws);
        return nullptr;
    }
    selectedDeviceOut = deviceId;
    return ws;
}

void destroyWorkspace(CudaNdtWorkspaceState* ws) noexcept
{
    if (ws == nullptr) {
        return;
    }
    auto safeFree = [](auto*& ptr) noexcept {
        if (ptr != nullptr) {
            cudaFree(ptr);
            ptr = nullptr;
        }
    };
    safeFree(ws->d_targetXyz);
    safeFree(ws->d_sourceXyz);
    safeFree(ws->d_hashKeys);
    safeFree(ws->d_counts);
    safeFree(ws->d_sumX);
    safeFree(ws->d_sumY);
    safeFree(ws->d_sumZ);
    safeFree(ws->d_sumXX);
    safeFree(ws->d_sumXY);
    safeFree(ws->d_sumXZ);
    safeFree(ws->d_sumYY);
    safeFree(ws->d_sumYZ);
    safeFree(ws->d_sumZZ);
    safeFree(ws->d_voxels);
    safeFree(ws->d_validVoxelCounter);
    safeFree(ws->d_blockReductions);
    if (ws->stream != nullptr) {
        cudaStreamDestroy(ws->stream);
        ws->stream = nullptr;
    }
    delete ws;
}

bool uploadPointClouds(
    CudaNdtWorkspaceState* ws,
    const float* targetXyz,
    int targetCount,
    const float* sourceXyz,
    int sourceCount) noexcept
{
    if (ws == nullptr || targetCount > ws->maxTargetCap || sourceCount > ws->maxSourceCap) {
        return false;
    }
    return cudaMemcpyAsync(ws->d_targetXyz, targetXyz,
                           static_cast<std::size_t>(targetCount) * 3U * sizeof(float),
                           cudaMemcpyHostToDevice, ws->stream) == cudaSuccess &&
           cudaMemcpyAsync(ws->d_sourceXyz, sourceXyz,
                           static_cast<std::size_t>(sourceCount) * 3U * sizeof(float),
                           cudaMemcpyHostToDevice, ws->stream) == cudaSuccess;
}

bool buildVoxelMap(
    CudaNdtWorkspaceState* ws,
    int targetCount,
    float voxelSize,
    int minPointsPerVoxel,
    int& validVoxelCountOut) noexcept
{
    if (ws == nullptr) {
        return false;
    }
    const int clearBlocks = static_cast<int>((kHashCapacity + 255U) / 256U);
    clearHashTableKernel<<<clearBlocks, 256, 0, ws->stream>>>(
        ws->d_hashKeys, ws->d_counts, ws->d_sumX, ws->d_sumY, ws->d_sumZ,
        ws->d_sumXX, ws->d_sumXY, ws->d_sumXZ, ws->d_sumYY, ws->d_sumYZ, ws->d_sumZZ,
        ws->d_voxels, ws->d_validVoxelCounter);

    const float invVoxelSize = 1.0F / (voxelSize > 0.1F ? voxelSize : 0.1F);
    const int pointBlocks = (targetCount + 255) / 256;
    accumulateVoxelsKernel<<<pointBlocks, 256, 0, ws->stream>>>(
        ws->d_targetXyz, targetCount, invVoxelSize,
        ws->d_hashKeys, ws->d_counts, ws->d_sumX, ws->d_sumY, ws->d_sumZ,
        ws->d_sumXX, ws->d_sumXY, ws->d_sumXZ, ws->d_sumYY, ws->d_sumYZ, ws->d_sumZZ);

    finalizeVoxelsKernel<<<clearBlocks, 256, 0, ws->stream>>>(
        ws->d_hashKeys, ws->d_counts, ws->d_sumX, ws->d_sumY, ws->d_sumZ,
        ws->d_sumXX, ws->d_sumXY, ws->d_sumXZ, ws->d_sumYY, ws->d_sumYZ, ws->d_sumZZ,
        minPointsPerVoxel, voxelSize, ws->d_voxels, ws->d_validVoxelCounter);

    return cudaMemcpyAsync(&validVoxelCountOut, ws->d_validVoxelCounter, sizeof(int),
                           cudaMemcpyDeviceToHost, ws->stream) == cudaSuccess &&
           cudaStreamSynchronize(ws->stream) == cudaSuccess;
}

bool evalAndAccumulate(
    CudaNdtWorkspaceState* ws,
    int sourceCount,
    float voxelSize,
    float d1,
    float d2,
    const PoseMatrixParam& pose,
    bool computeDerivatives,
    double* hostReductionsOut) noexcept
{
    if (ws == nullptr || hostReductionsOut == nullptr) {
        return false;
    }
    ndtEvaluateAndAccumulateKernel<<<kReduceBlocks, kBlockThreads, 0, ws->stream>>>(
        ws->d_sourceXyz,
        sourceCount,
        ws->d_hashKeys,
        ws->d_voxels,
        voxelSize,
        1.0F / (voxelSize > 0.1F ? voxelSize : 0.1F),
        d1,
        d2,
        pose,
        computeDerivatives,
        ws->d_blockReductions);

    const std::size_t bytes =
        static_cast<std::size_t>(kReduceBlocks * kReduceValuesPerBlock) * sizeof(double);
    return cudaMemcpyAsync(hostReductionsOut, ws->d_blockReductions, bytes,
                           cudaMemcpyDeviceToHost, ws->stream) == cudaSuccess &&
           cudaStreamSynchronize(ws->stream) == cudaSuccess;
}

} // namespace aidite::slam::tracking_v3::cuda_ndt_detail
