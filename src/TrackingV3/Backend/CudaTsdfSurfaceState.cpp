#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
#include <cuda_runtime.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace aidite::slam::tracking_v3 {

struct CudaTsdfSurfaceState::Impl {
    void* tsdf = nullptr;
    void* weight = nullptr;
    void* residentPositions = nullptr;
    void* residentNormals = nullptr;
    void* residentValidity = nullptr;
    std::size_t residentPositionCapacityBytes = 0U;
    std::size_t residentNormalCapacityBytes = 0U;
    std::size_t residentValidityCapacityBytes = 0U;
    bool originInitialized = false;
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();
};

namespace {

struct TensorPointLayout {
    std::size_t pointCount = 0U;
    int channels = 0;
};

std::size_t checkedVoxelCapacity(const CudaTsdfSurfaceStateOptions& options) noexcept
{
    const int dimX = std::max(options.gridDimX, 0);
    const int dimY = std::max(options.gridDimY, 0);
    const int dimZ = std::max(options.gridDimZ, 0);
    if (dimX == 0 || dimY == 0 || dimZ == 0) {
        return 0U;
    }
    const std::size_t x = static_cast<std::size_t>(dimX);
    const std::size_t y = static_cast<std::size_t>(dimY);
    const std::size_t z = static_cast<std::size_t>(dimZ);
    if (x > std::numeric_limits<std::size_t>::max() / y) {
        return 0U;
    }
    const std::size_t xy = x * y;
    if (xy > std::numeric_limits<std::size_t>::max() / z) {
        return 0U;
    }
    return xy * z;
}

TrackingStatusCode describeFloatTensor(const SurfaceTensor& tensor,
                                       int minimumChannels,
                                       TensorPointLayout& layout) noexcept
{
    if (tensor.scalarType() != SurfaceScalarType::Float32 ||
        tensor.data() == nullptr) {
        return TrackingStatusCode::InvalidInput;
    }
    if (tensor.rank() == 3) {
        const int height = static_cast<int>(tensor.dim(0));
        const int width = static_cast<int>(tensor.dim(1));
        layout.channels = static_cast<int>(tensor.dim(2));
        if (height <= 0 || width <= 0) {
            return TrackingStatusCode::InvalidInput;
        }
        layout.pointCount = static_cast<std::size_t>(height) *
                            static_cast<std::size_t>(width);
    } else if (tensor.rank() == 2) {
        layout.pointCount = static_cast<std::size_t>(tensor.dim(0));
        layout.channels = static_cast<int>(tensor.dim(1));
    } else {
        return TrackingStatusCode::InvalidInput;
    }
    if (layout.pointCount == 0U || layout.channels < minimumChannels) {
        return TrackingStatusCode::InvalidInput;
    }
    return TrackingStatusCode::Ok;
}

const SurfaceTensor* optionalTensor(const SurfaceFrame& frame,
                                    SurfaceAttributeKey key) noexcept
{
    const auto result = frame.storage().tensor(key);
    return result ? result.value : nullptr;
}

bool isFiniteVector(const Eigen::Vector3f& value) noexcept
{
    return std::isfinite(value.x()) &&
           std::isfinite(value.y()) &&
           std::isfinite(value.z());
}

} // namespace

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
TrackingStatusCode integrateAcceptedFrameCuda(
    CudaTsdfSurfaceStateDeviceInput&,
    CudaTsdfSurfaceStateStats&) noexcept
{
    return TrackingStatusCode::DeviceUnavailable;
}
#endif

CudaTsdfSurfaceState::CudaTsdfSurfaceState() = default;

CudaTsdfSurfaceState::CudaTsdfSurfaceState(CudaTsdfSurfaceStateOptions options)
    : options_(options)
{
}

CudaTsdfSurfaceState::~CudaTsdfSurfaceState()
{
    release();
}

CudaTsdfSurfaceState::CudaTsdfSurfaceState(CudaTsdfSurfaceState&& other) noexcept
    = default;

CudaTsdfSurfaceState& CudaTsdfSurfaceState::operator=(CudaTsdfSurfaceState&& other) noexcept
    = default;

const CudaTsdfSurfaceStateOptions& CudaTsdfSurfaceState::options() const noexcept
{
    return options_;
}

const CudaTsdfSurfaceStateStats& CudaTsdfSurfaceState::stats() const noexcept
{
    return stats_;
}

bool CudaTsdfSurfaceState::supportsReferenceOutput() const noexcept
{
    return stats_.referenceOutputSupported;
}

bool CudaTsdfSurfaceState::supportsOrderedReferenceOutput() const noexcept
{
    return stats_.orderedReferenceOutputSupported;
}

bool CudaTsdfSurfaceState::supportsRaycastReferenceOutput() const noexcept
{
    return stats_.raycastReferenceOutputSupported;
}

TrackingResult<CudaTsdfGuidedRaycastReferenceResult>
CudaTsdfSurfaceState::buildGuidedRaycastReference(
    const CudaTsdfGuidedRaycastReferenceRequest& request) noexcept
{
    CudaTsdfGuidedRaycastReferenceResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::NotImplemented;
    stats_.usedForTrackingReference = false;

    if (!options_.enabled) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "CudaTsdfSurfaceState",
            "CUDA TSDF surface state is disabled");
        failure.value = result;
        return failure;
    }

    if (!supportsRaycastReferenceOutput() ||
        !supportsOrderedReferenceOutput()) {
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            "CudaTsdfSurfaceState",
            "resident CUDA guided raycast reference output is not implemented");
        failure.value = result;
        return failure;
    }

    auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
        TrackingStatusCode::NotImplemented,
        "CudaTsdfSurfaceState",
        "resident CUDA guided raycast reference output is not wired");
    failure.value = result;
    return failure;
}

TrackingStatusCode CudaTsdfSurfaceState::ensureAllocated() noexcept
{
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    stats_.compiledWithCuda = true;
#else
    stats_.compiledWithCuda = false;
#endif

    if (!options_.enabled) {
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    stats_.available = false;
    stats_.status = TrackingStatusCode::DeviceUnavailable;
    return stats_.status;
#else
    if (stats_.allocated) {
        return TrackingStatusCode::Ok;
    }

    const std::size_t voxelCapacity = checkedVoxelCapacity(options_);
    if (voxelCapacity == 0U || options_.voxelSizeMm <= 0.0F) {
        stats_.status = TrackingStatusCode::InvalidInput;
        return stats_.status;
    }

    int deviceCount = 0;
    if (cudaGetDeviceCount(&deviceCount) != cudaSuccess || deviceCount <= 0) {
        stats_.available = false;
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }
    const int selectedDevice =
        options_.requestedDevice >= 0 && options_.requestedDevice < deviceCount
            ? options_.requestedDevice
            : 0;
    if (cudaSetDevice(selectedDevice) != cudaSuccess) {
        stats_.available = false;
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }

    if (impl_ == nullptr) {
        try {
            impl_ = std::make_unique<Impl>();
        } catch (...) {
            stats_.status = TrackingStatusCode::HostMemory;
            return stats_.status;
        }
    }

    const std::size_t bytes = voxelCapacity * sizeof(float);
    const auto start = std::chrono::steady_clock::now();
    if (cudaMalloc(&impl_->tsdf, bytes) != cudaSuccess ||
        cudaMalloc(&impl_->weight, bytes) != cudaSuccess) {
        release();
        stats_.status = TrackingStatusCode::DeviceMemory;
        return stats_.status;
    }
    stats_.allocateSeconds +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    stats_.available = true;
    stats_.allocated = true;
    stats_.selectedDevice = selectedDevice;
    stats_.voxelCapacity = voxelCapacity;
    stats_.allocatedBytes = bytes * 2U;
    stats_.residentFrameCapacity = 0U;
    stats_.residentFrameBytes = 0U;
    stats_.residentNormalCapacity = 0U;
    stats_.residentNormalBytes = 0U;
    impl_->originInitialized = false;
    impl_->origin = Eigen::Vector3f::Zero();
    stats_.originInitialized = false;
    stats_.originX = 0.0F;
    stats_.originY = 0.0F;
    stats_.originZ = 0.0F;
    stats_.status = reset();
    return stats_.status;
#endif
}

TrackingStatusCode CudaTsdfSurfaceState::reset() noexcept
{
    if (!stats_.allocated || impl_ == nullptr) {
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }

#ifndef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    stats_.status = TrackingStatusCode::DeviceUnavailable;
    return stats_.status;
#else
    const std::size_t bytes = stats_.voxelCapacity * sizeof(float);
    const auto start = std::chrono::steady_clock::now();
    if (cudaMemset(impl_->tsdf, 0, bytes) != cudaSuccess ||
        cudaMemset(impl_->weight, 0, bytes) != cudaSuccess) {
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }
    stats_.resetSeconds +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    ++stats_.resetCount;
    stats_.status = TrackingStatusCode::Ok;
    return stats_.status;
#endif
}

TrackingStatusCode CudaTsdfSurfaceState::integrateAcceptedFrame(
    const CudaTsdfSurfaceStateIntegrationInput& input) noexcept
{
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    stats_.compiledWithCuda = true;
#else
    stats_.compiledWithCuda = false;
#endif

    if (!options_.enabled) {
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }

    ++stats_.integrationAttemptCount;
    const auto packStart = std::chrono::steady_clock::now();
    if (input.frame == nullptr || !input.poseValid) {
        ++stats_.integrationFallbackCount;
        stats_.status = TrackingStatusCode::InvalidInput;
        return stats_.status;
    }

    const auto positionsResult =
        input.frame->storage().tensor(SurfaceAttributeKey::Positions);
    if (!positionsResult || positionsResult.value == nullptr) {
        ++stats_.integrationFallbackCount;
        stats_.status = TrackingStatusCode::InvalidInput;
        return stats_.status;
    }

    TensorPointLayout positionLayout;
    TrackingStatusCode status =
        describeFloatTensor(*positionsResult.value, 3, positionLayout);
    if (!isOk(status)) {
        ++stats_.integrationFallbackCount;
        stats_.status = status;
        return stats_.status;
    }

    const SurfaceTensor* validity =
        optionalTensor(*input.frame, SurfaceAttributeKey::Validity);
    const unsigned char* validityBytes = nullptr;
    if (validity != nullptr &&
        validity->data() != nullptr &&
        validity->scalarType() == SurfaceScalarType::UInt8 &&
        (validity->rank() == 2 || validity->rank() == 3) &&
        validity->elementCount() >= positionLayout.pointCount) {
        validityBytes = static_cast<const unsigned char*>(validity->data());
    }

    const SurfaceTensor* normals =
        optionalTensor(*input.frame, SurfaceAttributeKey::Normals);
    const float* normalValues = nullptr;
    TensorPointLayout normalLayout;
    if (normals != nullptr &&
        describeFloatTensor(*normals, 3, normalLayout) == TrackingStatusCode::Ok &&
        normalLayout.pointCount >= positionLayout.pointCount) {
        normalValues = static_cast<const float*>(normals->data());
    }

    stats_.integrationPackSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - packStart).count();

    status = ensureAllocated();
    if (!isOk(status)) {
        ++stats_.integrationFallbackCount;
        stats_.status = status;
        return stats_.status;
    }

    if (impl_ == nullptr) {
        ++stats_.integrationFallbackCount;
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }
    if (!impl_->originInitialized) {
        const auto* values =
            static_cast<const float*>(positionsResult.value->data());
        Eigen::Vector3f minPoint = Eigen::Vector3f::Constant(
            std::numeric_limits<float>::max());
        Eigen::Vector3f maxPoint = Eigen::Vector3f::Constant(
            std::numeric_limits<float>::lowest());
        std::size_t validCount = 0U;
        for (std::size_t index = 0; index < positionLayout.pointCount; ++index) {
            if (validityBytes != nullptr && validityBytes[index] == 0U) {
                continue;
            }
            const std::size_t base =
                index * static_cast<std::size_t>(positionLayout.channels);
            const Eigen::Vector4f local(values[base],
                                        values[base + 1U],
                                        values[base + 2U],
                                        1.0F);
            if (!std::isfinite(local.x()) ||
                !std::isfinite(local.y()) ||
                !std::isfinite(local.z()) ||
                std::abs(local.z()) < 1.0e-6F) {
                continue;
            }
            const Eigen::Vector3f mapped =
                (input.frameToMapPose * local).template head<3>();
            if (!isFiniteVector(mapped)) {
                continue;
            }
            minPoint = minPoint.cwiseMin(mapped);
            maxPoint = maxPoint.cwiseMax(mapped);
            ++validCount;
        }
        if (validCount == 0U) {
            ++stats_.integrationFallbackCount;
            stats_.status = TrackingStatusCode::InvalidInput;
            return stats_.status;
        }
        const Eigen::Vector3f center = 0.5F * (minPoint + maxPoint);
        const Eigen::Vector3f extent(
            options_.voxelSizeMm * static_cast<float>(options_.gridDimX),
            options_.voxelSizeMm * static_cast<float>(options_.gridDimY),
            options_.voxelSizeMm * static_cast<float>(options_.gridDimZ));
        impl_->origin = center - 0.5F * extent;
        impl_->originInitialized = true;
        stats_.originInitialized = true;
        stats_.originX = impl_->origin.x();
        stats_.originY = impl_->origin.y();
        stats_.originZ = impl_->origin.z();
    }

    CudaTsdfSurfaceStateDeviceInput deviceInput;
    deviceInput.positions =
        static_cast<const float*>(positionsResult.value->data());
    deviceInput.normals = normalValues;
    deviceInput.validity = validityBytes;
    deviceInput.pointCount = positionLayout.pointCount;
    deviceInput.positionStrideFloats =
        static_cast<std::size_t>(positionLayout.channels);
    deviceInput.normalStrideFloats =
        normalValues != nullptr
            ? static_cast<std::size_t>(normalLayout.channels)
            : 0U;
    deviceInput.tsdf = impl_ != nullptr ? impl_->tsdf : nullptr;
    deviceInput.weight = impl_ != nullptr ? impl_->weight : nullptr;
    deviceInput.residentPositions =
        impl_ != nullptr ? impl_->residentPositions : nullptr;
    deviceInput.residentNormals =
        impl_ != nullptr ? impl_->residentNormals : nullptr;
    deviceInput.residentValidity =
        impl_ != nullptr ? impl_->residentValidity : nullptr;
    deviceInput.residentPositionCapacityBytes =
        impl_ != nullptr ? impl_->residentPositionCapacityBytes : 0U;
    deviceInput.residentNormalCapacityBytes =
        impl_ != nullptr ? impl_->residentNormalCapacityBytes : 0U;
    deviceInput.residentValidityCapacityBytes =
        impl_ != nullptr ? impl_->residentValidityCapacityBytes : 0U;
    deviceInput.voxelCapacity = stats_.voxelCapacity;
    deviceInput.voxelSizeMm = options_.voxelSizeMm;
    deviceInput.gridDimX = options_.gridDimX;
    deviceInput.gridDimY = options_.gridDimY;
    deviceInput.gridDimZ = options_.gridDimZ;
    deviceInput.origin[0] = impl_->origin.x();
    deviceInput.origin[1] = impl_->origin.y();
    deviceInput.origin[2] = impl_->origin.z();
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            deviceInput.frameToMap[r * 4 + c] = input.frameToMapPose(r, c);
        }
    }
    stats_.uploadedPointCount += positionLayout.pointCount;

    status = integrateAcceptedFrameCuda(deviceInput, stats_);
    if (impl_ != nullptr) {
        impl_->residentPositions = deviceInput.residentPositions;
        impl_->residentNormals = deviceInput.residentNormals;
        impl_->residentValidity = deviceInput.residentValidity;
        impl_->residentPositionCapacityBytes =
            deviceInput.residentPositionCapacityBytes;
        impl_->residentNormalCapacityBytes =
            deviceInput.residentNormalCapacityBytes;
        impl_->residentValidityCapacityBytes =
            deviceInput.residentValidityCapacityBytes;
        stats_.residentFrameCapacity =
            positionLayout.channels > 0
                ? impl_->residentPositionCapacityBytes /
                      (static_cast<std::size_t>(positionLayout.channels) *
                       sizeof(float))
                : 0U;
        stats_.residentFrameBytes = impl_->residentPositionCapacityBytes +
                                    impl_->residentValidityCapacityBytes;
        stats_.residentNormalCapacity =
            normalValues != nullptr && normalLayout.channels > 0
                ? impl_->residentNormalCapacityBytes /
                      (static_cast<std::size_t>(normalLayout.channels) *
                       sizeof(float))
                : 0U;
        stats_.residentNormalBytes = impl_->residentNormalCapacityBytes;
    }
    stats_.status = status;
    if (isOk(status)) {
        ++stats_.integrationSuccessCount;
    } else {
        ++stats_.integrationFallbackCount;
    }
    return stats_.status;
}

void CudaTsdfSurfaceState::release() noexcept
{
#ifdef AIDITE_SLAM_TRACKING_V3_ENABLE_CUDA
    if (impl_ != nullptr) {
        if (impl_->tsdf != nullptr) {
            cudaFree(impl_->tsdf);
        }
        if (impl_->weight != nullptr) {
            cudaFree(impl_->weight);
        }
        if (impl_->residentPositions != nullptr) {
            cudaFree(impl_->residentPositions);
        }
        if (impl_->residentNormals != nullptr) {
            cudaFree(impl_->residentNormals);
        }
        if (impl_->residentValidity != nullptr) {
            cudaFree(impl_->residentValidity);
        }
    }
#endif
    impl_.reset();
    stats_.allocated = false;
    stats_.voxelCapacity = 0U;
    stats_.allocatedBytes = 0U;
    stats_.residentFrameCapacity = 0U;
    stats_.residentFrameBytes = 0U;
    stats_.residentNormalCapacity = 0U;
    stats_.residentNormalBytes = 0U;
    stats_.originInitialized = false;
}

} // namespace aidite::slam::tracking_v3
