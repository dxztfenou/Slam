#include "TrackingV3/Backend/CudaTsdfSurfaceState.h"

#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
#include <cuda_runtime.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct TensorPointLayout {
    std::size_t pointCount = 0U;
    int channels = 0;
};

struct CudaTsdfSurfaceState::Impl {
    void* tsdf = nullptr;
    void* weight = nullptr;
    void* luminance = nullptr;
    void* integrationCounters = nullptr;
    void* residentPositions = nullptr;
    void* residentNormals = nullptr;
    void* residentValidity = nullptr;
    void* residentColors = nullptr;
    void* residentReferencePositions = nullptr;
    void* residentReferenceNormals = nullptr;
    void* residentReferenceValidity = nullptr;
    void* residentReferenceGuidePositions = nullptr;
    void* residentReferenceGuideNormals = nullptr;
    void* residentReferenceGuideValidity = nullptr;
    void* residentReferenceCounters = nullptr;
    std::size_t residentPositionCapacityBytes = 0U;
    std::size_t residentNormalCapacityBytes = 0U;
    std::size_t residentValidityCapacityBytes = 0U;
    std::size_t residentColorCapacityBytes = 0U;
    std::size_t residentReferencePositionCapacityBytes = 0U;
    std::size_t residentReferenceNormalCapacityBytes = 0U;
    std::size_t residentReferenceValidityCapacityBytes = 0U;
    std::size_t residentReferenceGuidePositionCapacityBytes = 0U;
    std::size_t residentReferenceGuideNormalCapacityBytes = 0U;
    std::size_t residentReferenceGuideValidityCapacityBytes = 0U;
    std::size_t residentReferenceCounterCapacityBytes = 0U;
    bool originInitialized = false;
    bool directVolumeReady = false;
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();
    Eigen::Matrix4f residentFrameToMapPose = Eigen::Matrix4f::Identity();
    TensorPointLayout residentFrameLayout{};
    SurfaceFrameDescriptor residentFrameDescriptor{};
    std::vector<float> referencePositions;
    std::vector<float> referenceNormals;
    std::vector<unsigned char> referenceValidity;
    SurfaceFrame referenceFrame;
    bool referenceFrameValid = false;
};

namespace {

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

bool describeOrderedImageTensor(const SurfaceTensor& tensor,
                                int minimumChannels,
                                TensorPointLayout& layout,
                                int& height,
                                int& width) noexcept
{
    if (tensor.scalarType() != SurfaceScalarType::Float32 ||
        tensor.data() == nullptr ||
        tensor.rank() != 3) {
        return false;
    }
    height = static_cast<int>(tensor.dim(0));
    width = static_cast<int>(tensor.dim(1));
    layout.channels = static_cast<int>(tensor.dim(2));
    if (height <= 0 ||
        width <= 0 ||
        layout.channels < minimumChannels) {
        return false;
    }
    layout.pointCount =
        static_cast<std::size_t>(height) * static_cast<std::size_t>(width);
    return layout.pointCount > 0U;
}

bool computeGuideDepthRange(const SurfaceTensor& positions,
                            const unsigned char* validity,
                            const TensorPointLayout& layout,
                            float& minDepthMm,
                            float& maxDepthMm) noexcept
{
    const auto* values = static_cast<const float*>(positions.data());
    if (values == nullptr || layout.pointCount == 0U || layout.channels < 3) {
        return false;
    }
    minDepthMm = std::numeric_limits<float>::max();
    maxDepthMm = std::numeric_limits<float>::lowest();
    std::size_t count = 0U;
    for (std::size_t index = 0; index < layout.pointCount; ++index) {
        if (validity != nullptr && validity[index] == 0U) {
            continue;
        }
        const std::size_t base =
            index * static_cast<std::size_t>(layout.channels);
        const float z = values[base + 2U];
        if (!std::isfinite(z) || z <= 1.0e-6F) {
            continue;
        }
        minDepthMm = std::min(minDepthMm, z);
        maxDepthMm = std::max(maxDepthMm, z);
        ++count;
    }
    if (count == 0U || minDepthMm > maxDepthMm) {
        return false;
    }
    return true;
}

} // namespace

#ifndef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
TrackingStatusCode integrateAcceptedFrameCuda(
    CudaTsdfSurfaceStateDeviceInput&,
    CudaTsdfSurfaceStateStats&) noexcept
{
    return TrackingStatusCode::DeviceUnavailable;
}

TrackingStatusCode buildResidentReferenceCuda(
    CudaTsdfResidentReferenceDeviceInput&,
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

CudaTsdfVolumeView CudaTsdfSurfaceState::directVolume() const noexcept
{
    CudaTsdfVolumeView view;
    if (!impl_ || !impl_->directVolumeReady || !impl_->luminance) {
        return view;
    }
    view.tsdf = static_cast<const int*>(impl_->tsdf);
    view.weight = static_cast<const float*>(impl_->weight);
    view.luminance = static_cast<const std::uint32_t*>(impl_->luminance);
    view.gridDimX = options_.gridDimX;
    view.gridDimY = options_.gridDimY;
    view.gridDimZ = options_.gridDimZ;
    view.voxelSizeMm = options_.voxelSizeMm;
    view.truncationDistanceMm = std::max(options_.truncationDistanceMm, options_.voxelSizeMm);
    for (int i = 0; i < 3; ++i) {
        view.origin[i] = impl_->origin[i];
    }
    view.device = stats_.selectedDevice;
    return view;
}

bool CudaTsdfSurfaceState::supportsReferenceOutput() const noexcept
{
    return options_.useResidentReferenceOutput &&
           stats_.referenceOutputSupported;
}

bool CudaTsdfSurfaceState::supportsOrderedReferenceOutput() const noexcept
{
    return options_.useResidentReferenceOutput &&
           stats_.orderedReferenceOutputSupported;
}

bool CudaTsdfSurfaceState::supportsRaycastReferenceOutput() const noexcept
{
    return options_.useResidentReferenceOutput &&
           stats_.raycastReferenceOutputSupported;
}

TrackingResult<CudaTsdfGuidedRaycastReferenceResult>
CudaTsdfSurfaceState::buildGuidedRaycastReference(
    const CudaTsdfGuidedRaycastReferenceRequest& request) noexcept
{
    CudaTsdfGuidedRaycastReferenceResult result;
    result.frameId = request.frameId;
    result.status = TrackingStatusCode::NotImplemented;
    stats_.usedForTrackingReference = false;
    ++stats_.residentReferenceAttemptCount;
    const auto packStart = std::chrono::steady_clock::now();

    if (!options_.useCudaTsdfSurfaceState) {
        result.status = TrackingStatusCode::DeviceUnavailable;
        ++stats_.residentReferenceFallbackCount;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "CudaTsdfSurfaceState",
            "CUDA TSDF surface state is not in use");
        return failure;
    }

    if (!supportsRaycastReferenceOutput() ||
        !supportsOrderedReferenceOutput()) {
        ++stats_.residentReferenceFallbackCount;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::NotImplemented,
            "CudaTsdfSurfaceState",
            "resident CUDA guided raycast reference output is not implemented");
        return failure;
    }

    if (impl_ == nullptr ||
        !stats_.allocated ||
        impl_->weight == nullptr ||
        stats_.voxelCapacity == 0U ||
        request.guideFrame == nullptr ||
        !request.raycastViewPoseValid) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA reference requires an integrated voxel map and a valid guide pose");
        return failure;
    }

    const auto guidePositionsResult =
        request.guideFrame->storage().tensor(SurfaceAttributeKey::Positions);
    const auto guideNormalsResult =
        request.guideFrame->storage().tensor(SurfaceAttributeKey::Normals);
    if (!guidePositionsResult ||
        guidePositionsResult.value == nullptr ||
        !guideNormalsResult ||
        guideNormalsResult.value == nullptr) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA ordered reference requires guide positions and normals");
        return failure;
    }

    TensorPointLayout guidePositionLayout;
    TensorPointLayout guideNormalLayout;
    int guideHeight = 0;
    int guideWidth = 0;
    int normalHeight = 0;
    int normalWidth = 0;
    if (!describeOrderedImageTensor(*guidePositionsResult.value,
                                    3,
                                    guidePositionLayout,
                                    guideHeight,
                                    guideWidth) ||
        !describeOrderedImageTensor(*guideNormalsResult.value,
                                    3,
                                    guideNormalLayout,
                                    normalHeight,
                                    normalWidth) ||
        normalHeight != guideHeight ||
        normalWidth != guideWidth ||
        guideNormalLayout.pointCount < guidePositionLayout.pointCount) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA ordered reference requires image-shaped guide tensors");
        return failure;
    }

    const SurfaceTensor* guideValidity =
        optionalTensor(*request.guideFrame, SurfaceAttributeKey::Validity);
    const unsigned char* guideValidityBytes = nullptr;
    if (guideValidity != nullptr &&
        guideValidity->data() != nullptr &&
        guideValidity->scalarType() == SurfaceScalarType::UInt8 &&
        guideValidity->rank() == 3 &&
        guideValidity->dim(0) == guideHeight &&
        guideValidity->dim(1) == guideWidth &&
        guideValidity->dim(2) >= 1 &&
        guideValidity->elementCount() >= guidePositionLayout.pointCount) {
        guideValidityBytes =
            static_cast<const unsigned char*>(guideValidity->data());
    }

    const std::size_t outputCapacity = guidePositionLayout.pointCount;
    const std::size_t positionBytes = outputCapacity * 3U * sizeof(float);
    const std::size_t normalBytes = outputCapacity * 3U * sizeof(float);
    const std::size_t validityBytes = outputCapacity * sizeof(unsigned char);
    const std::size_t guidePositionBytes =
        outputCapacity *
        static_cast<std::size_t>(guidePositionLayout.channels) *
        sizeof(float);
    const std::size_t guideNormalBytes =
        outputCapacity *
        static_cast<std::size_t>(guideNormalLayout.channels) *
        sizeof(float);
    const std::size_t guideValidityBytesCount =
        guideValidityBytes != nullptr
            ? outputCapacity * sizeof(unsigned char)
            : 0U;
    float guideMinDepthMm = 0.0F;
    float guideMaxDepthMm = 0.0F;
    if (!computeGuideDepthRange(*guidePositionsResult.value,
                                guideValidityBytes,
                                guidePositionLayout,
                                guideMinDepthMm,
                                guideMaxDepthMm)) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA ordered reference requires a finite guide depth range");
        return failure;
    }
    const float depthMarginMm =
        std::max(options_.voxelSizeMm * 8.0F, 1.0F);
    guideMinDepthMm = std::max(1.0e-3F, guideMinDepthMm - depthMarginMm);
    guideMaxDepthMm = guideMaxDepthMm + depthMarginMm;
    const std::size_t counterBytes = 3U * sizeof(int);
    try {
        impl_->referencePositions.resize(outputCapacity * 3U);
        impl_->referenceNormals.resize(outputCapacity * 3U);
        impl_->referenceValidity.resize(outputCapacity);
    } catch (...) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::HostMemory;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::HostMemory,
            "CudaTsdfSurfaceState",
            "resident CUDA reference host buffers could not be allocated");
        return failure;
    }
    stats_.residentReferencePackSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - packStart).count();

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    auto ensureDeviceBuffer = [](void** ptr,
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
    if (!ensureDeviceBuffer(&impl_->residentReferencePositions,
                            impl_->residentReferencePositionCapacityBytes,
                            positionBytes) ||
        !ensureDeviceBuffer(&impl_->residentReferenceNormals,
                            impl_->residentReferenceNormalCapacityBytes,
                            normalBytes) ||
        !ensureDeviceBuffer(&impl_->residentReferenceValidity,
                            impl_->residentReferenceValidityCapacityBytes,
                            validityBytes) ||
        !ensureDeviceBuffer(&impl_->residentReferenceGuidePositions,
                            impl_->residentReferenceGuidePositionCapacityBytes,
                            guidePositionBytes) ||
        !ensureDeviceBuffer(&impl_->residentReferenceGuideNormals,
                            impl_->residentReferenceGuideNormalCapacityBytes,
                            guideNormalBytes) ||
        (guideValidityBytesCount > 0U &&
         !ensureDeviceBuffer(&impl_->residentReferenceGuideValidity,
                             impl_->residentReferenceGuideValidityCapacityBytes,
                             guideValidityBytesCount)) ||
        !ensureDeviceBuffer(&impl_->residentReferenceCounters,
                            impl_->residentReferenceCounterCapacityBytes,
                            counterBytes)) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::DeviceMemory;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceMemory,
            "CudaTsdfSurfaceState",
            "resident CUDA reference device buffers could not be allocated");
        return failure;
    }
    const auto uploadStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(impl_->residentReferenceGuidePositions,
                   guidePositionsResult.value->data(),
                   guidePositionBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess ||
        cudaMemcpy(impl_->residentReferenceGuideNormals,
                   guideNormalsResult.value->data(),
                   guideNormalBytes,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::DeviceUnavailable;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "CudaTsdfSurfaceState",
            "resident CUDA guide tensor upload failed");
        return failure;
    }
    if (guideValidityBytesCount > 0U &&
        cudaMemcpy(impl_->residentReferenceGuideValidity,
                   guideValidityBytes,
                   guideValidityBytesCount,
                   cudaMemcpyHostToDevice) != cudaSuccess) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::DeviceUnavailable;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "CudaTsdfSurfaceState",
            "resident CUDA guide validity upload failed");
        return failure;
    }
    stats_.residentReferenceTransferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - uploadStart).count();
#endif

    CudaTsdfResidentReferenceDeviceInput deviceInput;
    deviceInput.guidePositions =
        static_cast<const float*>(impl_->residentReferenceGuidePositions);
    deviceInput.guideNormals =
        static_cast<const float*>(impl_->residentReferenceGuideNormals);
    deviceInput.guideValidity =
        guideValidityBytesCount > 0U
            ? static_cast<const unsigned char*>(
                  impl_->residentReferenceGuideValidity)
            : nullptr;
    deviceInput.guidePointCount = guidePositionLayout.pointCount;
    deviceInput.guidePositionStrideFloats =
        static_cast<std::size_t>(guidePositionLayout.channels);
    deviceInput.guideNormalStrideFloats =
        static_cast<std::size_t>(guideNormalLayout.channels);
    deviceInput.guideWidth = guideWidth;
    deviceInput.guideHeight = guideHeight;
    deviceInput.useOccupancyFirstHitRaycast =
        options_.useOccupancyFirstHitRaycast;
    deviceInput.cameraValid = request.guideFrame->camera().valid;
    deviceInput.fx = static_cast<float>(request.guideFrame->camera().fx);
    deviceInput.fy = static_cast<float>(request.guideFrame->camera().fy);
    deviceInput.cx = static_cast<float>(request.guideFrame->camera().cx);
    deviceInput.cy = static_cast<float>(request.guideFrame->camera().cy);
    deviceInput.minDepthMm = guideMinDepthMm;
    deviceInput.maxDepthMm = guideMaxDepthMm;
    deviceInput.tsdf = static_cast<const int*>(impl_->tsdf);
    deviceInput.weight = static_cast<const float*>(impl_->weight);
    deviceInput.voxelCapacity = stats_.voxelCapacity;
    deviceInput.voxelSizeMm = options_.voxelSizeMm;
    deviceInput.truncationDistanceMm =
        std::max(options_.truncationDistanceMm, options_.voxelSizeMm);
    deviceInput.gridDimX = options_.gridDimX;
    deviceInput.gridDimY = options_.gridDimY;
    deviceInput.gridDimZ = options_.gridDimZ;
    deviceInput.subsample = std::max(options_.residentReferenceSubsample, 1);
    deviceInput.origin[0] = impl_->origin.x();
    deviceInput.origin[1] = impl_->origin.y();
    deviceInput.origin[2] = impl_->origin.z();
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            deviceInput.frameToMap[r * 4 + c] =
                request.raycastViewPose(r, c);
        }
    }
    deviceInput.outputPositions =
        static_cast<float*>(impl_->residentReferencePositions);
    deviceInput.outputNormals =
        static_cast<float*>(impl_->residentReferenceNormals);
    deviceInput.outputValidity =
        static_cast<unsigned char*>(impl_->residentReferenceValidity);
    deviceInput.counters = static_cast<int*>(impl_->residentReferenceCounters);
    deviceInput.outputCapacity = outputCapacity;

    TrackingStatusCode status =
        buildResidentReferenceCuda(deviceInput, stats_);
    impl_->residentReferencePositions = deviceInput.outputPositions;
    impl_->residentReferenceNormals = deviceInput.outputNormals;
    impl_->residentReferenceValidity = deviceInput.outputValidity;
    impl_->residentReferenceCounters = deviceInput.counters;
    if (!isOk(status)) {
        ++stats_.residentReferenceFallbackCount;
        result.status = status;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            status,
            "CudaTsdfSurfaceState",
            "resident CUDA reference kernel failed");
        return failure;
    }

#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    const auto transferStart = std::chrono::steady_clock::now();
    if (cudaMemcpy(impl_->referencePositions.data(),
                   impl_->residentReferencePositions,
                   positionBytes,
                   cudaMemcpyDeviceToHost) != cudaSuccess ||
        cudaMemcpy(impl_->referenceNormals.data(),
                   impl_->residentReferenceNormals,
                   normalBytes,
                   cudaMemcpyDeviceToHost) != cudaSuccess ||
        cudaMemcpy(impl_->referenceValidity.data(),
                   impl_->residentReferenceValidity,
                   validityBytes,
                   cudaMemcpyDeviceToHost) != cudaSuccess) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::DeviceUnavailable;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::DeviceUnavailable,
            "CudaTsdfSurfaceState",
            "resident CUDA reference readback failed");
        return failure;
    }
    stats_.residentReferenceTransferSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - transferStart).count();
#endif

    std::size_t validCount = 0U;
    for (unsigned char valid : impl_->referenceValidity) {
        if (valid != 0U) {
            ++validCount;
        }
    }
    result.orderedReferencePointCount = outputCapacity;
    result.validReferencePointCount = validCount;
    result.overlap =
        outputCapacity > 0U
            ? static_cast<double>(validCount) / static_cast<double>(outputCapacity)
            : 0.0;
    stats_.residentReferencePointCount = outputCapacity;
    stats_.residentReferenceValidCount = validCount;

    if (validCount < static_cast<std::size_t>(
            std::max(options_.minResidentReferenceValidCount, 1))) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA reference produced too few valid points");
        return failure;
    }

    SurfaceFrameDescriptor descriptor = impl_->residentFrameDescriptor;
    descriptor.frameId = request.frameId;
    descriptor.timestampNs = request.guideFrame->timestampNs();
    descriptor.extent = request.guideFrame->extent();
    descriptor.extent.width = guideWidth;
    descriptor.extent.height = guideHeight;
    descriptor.extent.packedCount = 0;
    descriptor.camera = request.guideFrame->camera();
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source = request.guideFrame->source();
    descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
    descriptor.source.sourceFrame = impl_->referencePositions.data();
    descriptor.source.legacyFrame = nullptr;
    descriptor.source.legacyPointImageFrame = nullptr;
    descriptor.source.ownerToken = this;

    SurfaceFrame frame(descriptor);
    const SurfaceTensorShape shape =
        SurfaceTensorShape::image(guideHeight, guideWidth, 3);
    if (frame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Positions,
            SurfaceScalarType::Float32,
            shape,
            impl_->referencePositions.data(),
            FrameResidency::HostOnly)) != TrackingStatusCode::Ok ||
        frame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Normals,
            SurfaceScalarType::Float32,
            shape,
            impl_->referenceNormals.data(),
            FrameResidency::HostOnly)) != TrackingStatusCode::Ok ||
        frame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Validity,
            SurfaceScalarType::UInt8,
            SurfaceTensorShape::image(guideHeight, guideWidth, 1),
            impl_->referenceValidity.data(),
            FrameResidency::HostOnly)) != TrackingStatusCode::Ok) {
        ++stats_.residentReferenceFallbackCount;
        result.status = TrackingStatusCode::InvalidInput;
        auto failure = TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::failure(
            TrackingStatusCode::InvalidInput,
            "CudaTsdfSurfaceState",
            "resident CUDA reference surface frame could not be published");
        return failure;
    }

    impl_->referenceFrame = std::move(frame);
    impl_->referenceFrameValid = true;
    result.status = TrackingStatusCode::Ok;
    result.orderedReferenceFrame = &impl_->referenceFrame;
    result.orderedReferencePose = request.raycastViewPose;
    result.orderedReferencePoseValid = true;
    stats_.usedForTrackingReference = true;
    ++stats_.residentReferenceSuccessCount;
    return TrackingResult<CudaTsdfGuidedRaycastReferenceResult>::success(result);
}

TrackingStatusCode CudaTsdfSurfaceState::ensureAllocated() noexcept
{
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    stats_.compiledWithCuda = true;
#else
    stats_.compiledWithCuda = false;
#endif

    if (!options_.useCudaTsdfSurfaceState) {
        stats_.status = TrackingStatusCode::DeviceUnavailable;
        return stats_.status;
    }

#ifndef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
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
    const std::size_t luminanceBytes = options_.useColoredDirectReference
        ? voxelCapacity * sizeof(std::uint32_t) : 0U;
    const std::size_t counterBytes = kTsdfIntegrationCounters * sizeof(int);
    const auto start = std::chrono::steady_clock::now();
    if (cudaMalloc(&impl_->tsdf, bytes) != cudaSuccess ||
        cudaMalloc(&impl_->weight, bytes) != cudaSuccess ||
        (luminanceBytes != 0U &&
         cudaMalloc(&impl_->luminance, luminanceBytes) != cudaSuccess) ||
        cudaMalloc(&impl_->integrationCounters, counterBytes) != cudaSuccess) {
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
    stats_.allocatedBytes = bytes * 2U + luminanceBytes + counterBytes;
    stats_.residentFrameCapacity = 0U;
    stats_.residentFrameBytes = 0U;
    stats_.residentNormalCapacity = 0U;
    stats_.residentNormalBytes = 0U;
    stats_.referenceOutputSupported = options_.useResidentReferenceOutput;
    stats_.orderedReferenceOutputSupported = options_.useResidentReferenceOutput;
    stats_.raycastReferenceOutputSupported = options_.useResidentReferenceOutput;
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

#ifndef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    stats_.status = TrackingStatusCode::DeviceUnavailable;
    return stats_.status;
#else
    const std::size_t bytes = stats_.voxelCapacity * sizeof(float);
    const auto start = std::chrono::steady_clock::now();
    impl_->directVolumeReady = false;
    if (cudaMemset(impl_->tsdf, 0, bytes) != cudaSuccess ||
        cudaMemset(impl_->weight, 0, bytes) != cudaSuccess ||
        (impl_->luminance &&
         cudaMemset(impl_->luminance, 0, stats_.voxelCapacity * sizeof(std::uint32_t)) != cudaSuccess)) {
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
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    stats_.compiledWithCuda = true;
#else
    stats_.compiledWithCuda = false;
#endif

    if (!options_.useCudaTsdfSurfaceState) {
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
    const auto& positions = *positionsResult.value;
    const auto* colors = optionalTensor(*input.frame, SurfaceAttributeKey::Colors);
    const bool alignedColors = colors != nullptr &&
        colors->scalarType() == SurfaceScalarType::UInt8 &&
        colors->rank() == positions.rank() &&
        colors->dim(colors->rank() - 1) == 3 && colors->dim(0) == positions.dim(0) &&
        (colors->rank() == 2 || colors->dim(1) == positions.dim(1));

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
    deviceInput.colors = alignedColors && impl_->luminance
        ? static_cast<const unsigned char*>(colors->data()) : nullptr;
    deviceInput.pointCount = positionLayout.pointCount;
    const auto& camera = input.frame->camera();
    if (camera.valid && positions.rank() == 3 &&
        positions.dim(0) > 1 && positions.dim(1) > 1) {
        deviceInput.width = static_cast<int>(positions.dim(1));
        deviceInput.height = static_cast<int>(positions.dim(0));
        deviceInput.fx = static_cast<float>(camera.fx);
        deviceInput.fy = static_cast<float>(camera.fy);
        deviceInput.cx = static_cast<float>(camera.cx);
        deviceInput.cy = static_cast<float>(camera.cy);
    }
    deviceInput.positionStrideFloats =
        static_cast<std::size_t>(positionLayout.channels);
    deviceInput.normalStrideFloats =
        normalValues != nullptr
            ? static_cast<std::size_t>(normalLayout.channels)
            : 0U;
    deviceInput.tsdf = impl_ != nullptr ? impl_->tsdf : nullptr;
    deviceInput.weight = impl_ != nullptr ? impl_->weight : nullptr;
    deviceInput.luminance = static_cast<std::uint32_t*>(impl_->luminance);
    deviceInput.integrationCounters =
        impl_ != nullptr ? static_cast<int*>(impl_->integrationCounters) : nullptr;
    deviceInput.residentPositions =
        impl_ != nullptr ? impl_->residentPositions : nullptr;
    deviceInput.residentNormals =
        impl_ != nullptr ? impl_->residentNormals : nullptr;
    deviceInput.residentValidity =
        impl_ != nullptr ? impl_->residentValidity : nullptr;
    deviceInput.residentColors = impl_->residentColors;
    deviceInput.residentPositionCapacityBytes =
        impl_ != nullptr ? impl_->residentPositionCapacityBytes : 0U;
    deviceInput.residentNormalCapacityBytes =
        impl_ != nullptr ? impl_->residentNormalCapacityBytes : 0U;
    deviceInput.residentValidityCapacityBytes =
        impl_ != nullptr ? impl_->residentValidityCapacityBytes : 0U;
    deviceInput.residentColorCapacityBytes = impl_->residentColorCapacityBytes;
    deviceInput.voxelCapacity = stats_.voxelCapacity;
    deviceInput.voxelSizeMm = options_.voxelSizeMm;
    deviceInput.truncationDistanceMm =
        std::max(options_.truncationDistanceMm, options_.voxelSizeMm);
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
        impl_->residentColors = deviceInput.residentColors;
        impl_->residentPositionCapacityBytes =
            deviceInput.residentPositionCapacityBytes;
        impl_->residentNormalCapacityBytes =
            deviceInput.residentNormalCapacityBytes;
        impl_->residentValidityCapacityBytes =
            deviceInput.residentValidityCapacityBytes;
        impl_->residentColorCapacityBytes = deviceInput.residentColorCapacityBytes;
        stats_.residentFrameCapacity =
            positionLayout.channels > 0
                ? impl_->residentPositionCapacityBytes /
                      (static_cast<std::size_t>(positionLayout.channels) *
                       sizeof(float))
                : 0U;
        stats_.residentFrameBytes = impl_->residentPositionCapacityBytes +
                                    impl_->residentValidityCapacityBytes +
                                    impl_->residentColorCapacityBytes;
        stats_.residentNormalCapacity =
            normalValues != nullptr && normalLayout.channels > 0
                ? impl_->residentNormalCapacityBytes /
                      (static_cast<std::size_t>(normalLayout.channels) *
                       sizeof(float))
                : 0U;
        stats_.residentNormalBytes = impl_->residentNormalCapacityBytes;
        impl_->residentFrameLayout = positionLayout;
        impl_->residentFrameToMapPose = input.frameToMapPose;
        impl_->residentFrameDescriptor = SurfaceFrameDescriptor{};
        impl_->residentFrameDescriptor.frameId = input.frame->frameId();
        impl_->residentFrameDescriptor.timestampNs = input.frame->timestampNs();
        impl_->residentFrameDescriptor.extent = input.frame->extent();
        impl_->residentFrameDescriptor.camera = input.frame->camera();
        impl_->residentFrameDescriptor.residency = FrameResidency::HostOnly;
        impl_->residentFrameDescriptor.source = input.frame->source();
        impl_->directVolumeReady = isOk(status);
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
#ifdef AIDITE_SLAM_TRACKING_V3_WITH_CUDA
    if (impl_ != nullptr) {
        if (impl_->tsdf != nullptr) {
            cudaFree(impl_->tsdf);
        }
        if (impl_->weight != nullptr) {
            cudaFree(impl_->weight);
        }
        if (impl_->luminance != nullptr) {
            cudaFree(impl_->luminance);
        }
        if (impl_->integrationCounters != nullptr) {
            cudaFree(impl_->integrationCounters);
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
        if (impl_->residentColors != nullptr) {
            cudaFree(impl_->residentColors);
        }
        if (impl_->residentReferencePositions != nullptr) {
            cudaFree(impl_->residentReferencePositions);
        }
        if (impl_->residentReferenceNormals != nullptr) {
            cudaFree(impl_->residentReferenceNormals);
        }
        if (impl_->residentReferenceValidity != nullptr) {
            cudaFree(impl_->residentReferenceValidity);
        }
        if (impl_->residentReferenceGuidePositions != nullptr) {
            cudaFree(impl_->residentReferenceGuidePositions);
        }
        if (impl_->residentReferenceGuideNormals != nullptr) {
            cudaFree(impl_->residentReferenceGuideNormals);
        }
        if (impl_->residentReferenceGuideValidity != nullptr) {
            cudaFree(impl_->residentReferenceGuideValidity);
        }
        if (impl_->residentReferenceCounters != nullptr) {
            cudaFree(impl_->residentReferenceCounters);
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
