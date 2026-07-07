#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {

namespace {

struct DeviceBuffers {
    int* counters = nullptr;

    ~DeviceBuffers()
    {
        release();
    }

    DeviceBuffers() = default;
    DeviceBuffers(const DeviceBuffers&) = delete;
    DeviceBuffers& operator=(const DeviceBuffers&) = delete;

    void release() noexcept
    {
        if (counters != nullptr) cudaFree(counters);
        counters = nullptr;
    }

    bool ensure() noexcept
    {
        if (counters == nullptr &&
            cudaMalloc(reinterpret_cast<void**>(&counters), 3U * sizeof(int)) != cudaSuccess) {
            counters = nullptr;
            return false;
        }
        return true;
    }
};

__device__ bool isFinite3(float x, float y, float z)
{
    return isfinite(x) && isfinite(y) && isfinite(z);
}

__global__ void integrateAcceptedFrameKernel(const float* positions,
                                             const unsigned char* validity,
                                             std::size_t pointCount,
                                             std::size_t positionStrideFloats,
                                             float* tsdf,
                                             float* weight,
                                             std::size_t voxelCapacity,
                                             float voxelSizeMm,
                                             int gridDimX,
                                             int gridDimY,
                                             int gridDimZ,
                                             float originX,
                                             float originY,
                                             float originZ,
                                             float m00,
                                             float m01,
                                             float m02,
                                             float m03,
                                             float m10,
                                             float m11,
                                             float m12,
                                             float m13,
                                             float m20,
                                             float m21,
                                             float m22,
                                             float m23,
                                             int* counters)
{
    const std::size_t index =
        static_cast<std::size_t>(blockIdx.x) * static_cast<std::size_t>(blockDim.x) +
        static_cast<std::size_t>(threadIdx.x);
    if (index >= pointCount) {
        return;
    }

    if (validity != nullptr && validity[index] == 0U) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const std::size_t base = index * positionStrideFloats;
    const float px = positions[base];
    const float py = positions[base + 1U];
    const float pz = positions[base + 2U];
    if (!isFinite3(px, py, pz) || fabsf(pz) < 1.0e-6F) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const float mx = m00 * px + m01 * py + m02 * pz + m03;
    const float my = m10 * px + m11 * py + m12 * pz + m13;
    const float mz = m20 * px + m21 * py + m22 * pz + m23;
    if (!isFinite3(mx, my, mz)) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const int vx = static_cast<int>(floorf((mx - originX) / voxelSizeMm));
    const int vy = static_cast<int>(floorf((my - originY) / voxelSizeMm));
    const int vz = static_cast<int>(floorf((mz - originZ) / voxelSizeMm));
    if (vx < 0 || vy < 0 || vz < 0 ||
        vx >= gridDimX || vy >= gridDimY || vz >= gridDimZ) {
        atomicAdd(&counters[2], 1);
        return;
    }

    const std::size_t voxelIndex =
        (static_cast<std::size_t>(vz) * static_cast<std::size_t>(gridDimY) +
         static_cast<std::size_t>(vy)) *
            static_cast<std::size_t>(gridDimX) +
        static_cast<std::size_t>(vx);
    if (voxelIndex >= voxelCapacity) {
        atomicAdd(&counters[2], 1);
        return;
    }

    atomicAdd(&tsdf[voxelIndex], 1.0F);
    atomicAdd(&weight[voxelIndex], 1.0F);
    atomicAdd(&counters[0], 1);
    atomicAdd(&counters[1], 1);
}

} // namespace

TrackingStatusCode integrateAcceptedFrameCuda(CudaTsdfSurfaceStateDeviceInput& input,
                                              CudaTsdfSurfaceStateStats& stats) noexcept
{
    if (input.positions == nullptr ||
        input.tsdf == nullptr ||
        input.weight == nullptr ||
        input.pointCount == 0U ||
        input.positionStrideFloats < 3U ||
        input.voxelCapacity == 0U ||
        input.voxelSizeMm <= 0.0F ||
        input.gridDimX <= 0 ||
        input.gridDimY <= 0 ||
        input.gridDimZ <= 0 ||
        input.pointCount > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return TrackingStatusCode::InvalidInput;
    }

    static thread_local DeviceBuffers buffers;
    const std::size_t positionBytes =
        input.pointCount * input.positionStrideFloats * sizeof(float);
    const std::size_t normalBytes =
        input.normals != nullptr && input.normalStrideFloats >= 3U
            ? input.pointCount * input.normalStrideFloats * sizeof(float)
            : 0U;
    const std::size_t validityBytes =
        input.validity != nullptr ? input.pointCount * sizeof(unsigned char) : 0U;
    if (!buffers.ensure()) {
        return TrackingStatusCode::DeviceMemory;
    }
    auto ensureResidentBuffer = [](void** ptr,
                                   std::size_t& capacityBytes,
                                   std::size_t requiredBytes) noexcept {
        if (requiredBytes == 0U) {
            return true;
        }
        if (*ptr != nullptr && capacityBytes >= requiredBytes) {
            return true;
        }
        if (*ptr != nullptr) {
            cudaFree(*ptr);
            *ptr = nullptr;
            capacityBytes = 0U;
        }
        if (cudaMalloc(ptr, requiredBytes) != cudaSuccess) {
            return false;
        }
        capacityBytes = requiredBytes;
        return true;
    };
    if (!ensureResidentBuffer(&input.residentPositions,
                              input.residentPositionCapacityBytes,
                              positionBytes) ||
        (normalBytes > 0U &&
         !ensureResidentBuffer(&input.residentNormals,
                               input.residentNormalCapacityBytes,
                               normalBytes)) ||
        (validityBytes > 0U &&
         !ensureResidentBuffer(&input.residentValidity,
                               input.residentValidityCapacityBytes,
                               validityBytes))) {
        return TrackingStatusCode::DeviceMemory;
    }

    const auto uploadStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(input.residentPositions,
                   input.positions,
                   positionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemset(buffers.counters, 0, 3U * sizeof(int)) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (normalBytes > 0U &&
        cudaMemcpy(input.residentNormals,
                   input.normals,
                   normalBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    if (input.validity != nullptr &&
        cudaMemcpy(input.residentValidity,
                   input.validity,
                   validityBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    ++stats.residentFrameUploadCount;
    stats.residentFramePointCount = input.pointCount;
    if (normalBytes > 0U) {
        stats.uploadedNormalCount += input.pointCount;
    }
    stats.integrationUploadSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - uploadStart).count();

    const int blockSize = 256;
    const int gridSize = static_cast<int>(
        (input.pointCount + static_cast<std::size_t>(blockSize) - 1U) /
        static_cast<std::size_t>(blockSize));
    const auto kernelStart = std::chrono::steady_clock::now();
    integrateAcceptedFrameKernel<<<gridSize, blockSize>>>(
        static_cast<const float*>(input.residentPositions),
        input.validity != nullptr
            ? static_cast<const unsigned char*>(input.residentValidity)
            : nullptr,
        input.pointCount,
        input.positionStrideFloats,
        static_cast<float*>(input.tsdf),
        static_cast<float*>(input.weight),
        input.voxelCapacity,
        input.voxelSizeMm,
        input.gridDimX,
        input.gridDimY,
        input.gridDimZ,
        input.origin[0],
        input.origin[1],
        input.origin[2],
        input.frameToMap[0],
        input.frameToMap[1],
        input.frameToMap[2],
        input.frameToMap[3],
        input.frameToMap[4],
        input.frameToMap[5],
        input.frameToMap[6],
        input.frameToMap[7],
        input.frameToMap[8],
        input.frameToMap[9],
        input.frameToMap[10],
        input.frameToMap[11],
        buffers.counters);
    const cudaError_t kernelStatus = cudaGetLastError();
    const cudaError_t syncStatus = cudaDeviceSynchronize();
    stats.integrationKernelSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - kernelStart).count();
    if (kernelStatus != cudaSuccess || syncStatus != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }

    int counters[3] = {0, 0, 0};
    const auto readbackStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(counters,
                   buffers.counters,
                   3U * sizeof(int),
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        return TrackingStatusCode::DeviceUnavailable;
    }
    stats.integrationUploadSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - readbackStart).count();

    stats.integratedPointCount += static_cast<std::size_t>(std::max(counters[0], 0));
    stats.updatedVoxelCount += static_cast<std::size_t>(std::max(counters[1], 0));
    stats.droppedPointCount += static_cast<std::size_t>(std::max(counters[2], 0));
    return TrackingStatusCode::Ok;
}

} // namespace aidite::slam::tracking_v3

#endif
