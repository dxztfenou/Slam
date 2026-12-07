#include "aidite_fcgf/gpu_feature_matching.hpp"

#include <cublas_v2.h>
#include <cuda_fp16.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace aidite::fcgf {
namespace {

constexpr int kCurrentReductionThreads = 256;
constexpr int kReferenceReductionThreads = 32;
// Match demo.py's default feature chunk width. A 512 x 50k FP16 score tile
// uses about 49 MiB while halving GEMM and reduction launches versus 256 rows.
constexpr std::int64_t kCurrentTileRows = 512;
constexpr int kVladThreads = 256;
__device__ inline constexpr double vladFixedScale() noexcept {
  // 2^28 定点缩放: 将 VLAD 残差累加转为 64 位整数补码原子加, 消除 warp 调度浮点误差.
  return 268435456.0;
}

const char* cublasErrorString(cublasStatus_t status) noexcept {
  switch (status) {
    case CUBLAS_STATUS_SUCCESS:
      return "success";
    case CUBLAS_STATUS_NOT_INITIALIZED:
      return "not initialized";
    case CUBLAS_STATUS_ALLOC_FAILED:
      return "allocation failed";
    case CUBLAS_STATUS_INVALID_VALUE:
      return "invalid value";
    case CUBLAS_STATUS_ARCH_MISMATCH:
      return "architecture mismatch";
    case CUBLAS_STATUS_MAPPING_ERROR:
      return "mapping error";
    case CUBLAS_STATUS_EXECUTION_FAILED:
      return "execution failed";
    case CUBLAS_STATUS_INTERNAL_ERROR:
      return "internal error";
    case CUBLAS_STATUS_NOT_SUPPORTED:
      return "not supported";
    case CUBLAS_STATUS_LICENSE_ERROR:
      return "license error";
    default:
      return "unknown error";
  }
}

void validateDescriptors(const DescriptorSet& descriptors, const char* name) {
  if (descriptors.rawToVoxel == nullptr || descriptors.rawPointCount <= 0 ||
      descriptors.count <= 0) {
    throw std::invalid_argument(std::string(name) +
                                " descriptor map must be non-null and non-empty");
  }
  if (descriptors.rawPointCount > std::numeric_limits<int>::max() ||
      descriptors.count > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(std::string(name) +
                                " descriptor count exceeds INT_MAX");
  }
}

template <typename Type>
class DeviceArray final {
 public:
  DeviceArray() = default;
  DeviceArray(const DeviceArray&) = delete;
  DeviceArray& operator=(const DeviceArray&) = delete;
  ~DeviceArray() {
    if (data_ != nullptr) {
      cudaFree(data_);
    }
  }

  bool reserve(std::size_t count, std::string* error) {
    if (count <= capacity_) {
      return true;
    }
    Type* replacement{};
    const auto status = cudaMalloc(&replacement, count * sizeof(Type));
    if (status != cudaSuccess) {
      *error = std::string("cudaMalloc GPU matcher buffer: ") +
               cudaGetErrorString(status);
      return false;
    }
    if (data_ != nullptr) {
      cudaFree(data_);
    }
    data_ = replacement;
    capacity_ = count;
    return true;
  }

  Type* data() noexcept { return data_; }
  const Type* data() const noexcept { return data_; }

 private:
  Type* data_{};
  std::size_t capacity_{};
};

__global__ void gatherDescriptorsKernel(const __half* voxelDescriptors,
                                        const std::int32_t* rawToVoxel,
                                        const std::int64_t* selectedRawIndices,
                                        int pointCount, int channels,
                                        __half* output) {
  const auto element = static_cast<std::size_t>(blockIdx.x) * blockDim.x +
                       threadIdx.x;
  const auto total = static_cast<std::size_t>(pointCount) * channels;
  if (element >= total) {
    return;
  }
  const auto point = static_cast<int>(element / channels);
  const auto channel = static_cast<int>(element % channels);
  const auto rawPoint = selectedRawIndices == nullptr
                            ? point
                            : static_cast<int>(selectedRawIndices[point]);
  const auto voxel = rawToVoxel[rawPoint];
  output[element] = voxelDescriptors[
      static_cast<std::size_t>(voxel) * channels + channel];
}

__device__ bool isBetter(float candidateValue, int candidateIndex,
                         float bestValue, int bestIndex) {
  return candidateValue > bestValue ||
         (candidateValue == bestValue && candidateIndex < bestIndex);
}

__global__ void reduceCurrentTileKernel(const __half* similarities,
                                        int referenceCount, int currentRows,
                                        int currentOffset, int* bestIndices,
                                        __half* bestSimilarities) {
  const int current = blockIdx.x;
  if (current >= currentRows) {
    return;
  }
  float value = -INFINITY;
  int index = -1;
  for (int reference = threadIdx.x; reference < referenceCount;
       reference += blockDim.x) {
    const float candidate = __half2float(
        similarities[reference + current * referenceCount]);
    if (isBetter(candidate, reference, value, index)) {
      value = candidate;
      index = reference;
    }
  }

  __shared__ float values[kCurrentReductionThreads];
  __shared__ int indices[kCurrentReductionThreads];
  values[threadIdx.x] = value;
  indices[threadIdx.x] = index;
  __syncthreads();
  for (int offset = blockDim.x / 2; offset > 0; offset /= 2) {
    if (threadIdx.x < offset &&
        isBetter(values[threadIdx.x + offset], indices[threadIdx.x + offset],
                 values[threadIdx.x], indices[threadIdx.x])) {
      values[threadIdx.x] = values[threadIdx.x + offset];
      indices[threadIdx.x] = indices[threadIdx.x + offset];
    }
    __syncthreads();
  }
  if (threadIdx.x == 0) {
    bestIndices[currentOffset + current] = indices[0];
    bestSimilarities[currentOffset + current] = __float2half_rn(values[0]);
  }
}

__device__ std::uint32_t orderedFloat(float value) {
  const std::uint32_t bits = __float_as_uint(value);
  return (bits & 0x80000000U) == 0U ? (bits ^ 0x80000000U) : ~bits;
}

__global__ void reduceReferenceTileKernel(const __half* similarities,
                                          int referenceCount, int currentRows,
                                          int currentOffset,
                                          unsigned long long* bestPacked) {
  const int reference = blockIdx.x;
  if (reference >= referenceCount) {
    return;
  }
  float value = -INFINITY;
  int index = -1;
  for (int current = threadIdx.x; current < currentRows;
       current += blockDim.x) {
    const float candidate = __half2float(
        similarities[reference + current * referenceCount]);
    const int globalCurrent = currentOffset + current;
    if (isBetter(candidate, globalCurrent, value, index)) {
      value = candidate;
      index = globalCurrent;
    }
  }

  __shared__ float values[kReferenceReductionThreads];
  __shared__ int indices[kReferenceReductionThreads];
  values[threadIdx.x] = value;
  indices[threadIdx.x] = index;
  __syncthreads();
  for (int offset = blockDim.x / 2; offset > 0; offset /= 2) {
    if (threadIdx.x < offset &&
        isBetter(values[threadIdx.x + offset], indices[threadIdx.x + offset],
                 values[threadIdx.x], indices[threadIdx.x])) {
      values[threadIdx.x] = values[threadIdx.x + offset];
      indices[threadIdx.x] = indices[threadIdx.x + offset];
    }
    __syncthreads();
  }
  if (threadIdx.x == 0) {
    const auto packed =
        (static_cast<unsigned long long>(orderedFloat(values[0])) << 32U) |
        static_cast<unsigned int>(0xFFFFFFFFU -
                                  static_cast<unsigned int>(indices[0]));
    atomicMax(bestPacked + reference, packed);
  }
}

__global__ void accumulateVladKernel(const __half* descriptors,
                                     int descriptorCount, int channels,
                                     const float* centers, int clusterCount,
                                     unsigned long long* accumulators) {
  const int descriptorIndex = blockIdx.x * blockDim.x + threadIdx.x;
  if (descriptorIndex >= descriptorCount) {
    return;
  }

  const __half* feature = descriptors +
                          static_cast<std::size_t>(descriptorIndex) * channels;
  int nearestCluster = 0;
  float nearestDistance = INFINITY;
  for (int cluster = 0; cluster < clusterCount; ++cluster) {
    const float* center = centers +
                          static_cast<std::size_t>(cluster) * channels;
    float distance = 0.0F;
    for (int channel = 0; channel < channels; ++channel) {
      const float residual = __half2float(feature[channel]) - center[channel];
      distance += residual * residual;
    }
    if (distance < nearestDistance) {
      nearestDistance = distance;
      nearestCluster = cluster;
    }
  }

  const float* center = centers +
                        static_cast<std::size_t>(nearestCluster) * channels;
  unsigned long long* residuals =
      accumulators + static_cast<std::size_t>(nearestCluster) * channels;
  for (int channel = 0; channel < channels; ++channel) {
    const double delta =
        static_cast<double>(__half2float(feature[channel]) - center[channel]);
    const auto fixedDelta =
        static_cast<long long>(llround(delta * vladFixedScale()));
    atomicAdd(residuals + channel, static_cast<unsigned long long>(fixedDelta));
  }
}

__global__ void intraNormalizeAndPowerKernel(
    const unsigned long long* accumulators, float* descriptor, int channels) {
  const int cluster = blockIdx.x;
  float sum = 0.0F;
  for (int channel = threadIdx.x; channel < channels;
       channel += blockDim.x) {
    const int index = cluster * channels + channel;
    const float value = static_cast<float>(
        static_cast<double>(static_cast<long long>(accumulators[index])) /
        vladFixedScale());
    descriptor[index] = value;
    sum += value * value;
  }
  __shared__ float reduction[kVladThreads];
  reduction[threadIdx.x] = sum;
  __syncthreads();
  for (int offset = blockDim.x / 2; offset > 0; offset /= 2) {
    if (threadIdx.x < offset) {
      reduction[threadIdx.x] += reduction[threadIdx.x + offset];
    }
    __syncthreads();
  }
  const float inverseNorm = reduction[0] > 1.0e-20F
                                ? rsqrtf(reduction[0])
                                : 0.0F;
  for (int channel = threadIdx.x; channel < channels;
       channel += blockDim.x) {
    const int index = cluster * channels + channel;
    const float normalized = descriptor[index] * inverseNorm;
    descriptor[index] = copysignf(sqrtf(fabsf(normalized)), normalized);
  }
}

__global__ void computeGlobalNormKernel(const float* descriptor, int dimension,
                                        float* normSquared) {
  float sum = 0.0F;
  for (int index = threadIdx.x; index < dimension; index += blockDim.x) {
    const float value = descriptor[index];
    sum += value * value;
  }
  __shared__ float reduction[kVladThreads];
  reduction[threadIdx.x] = sum;
  __syncthreads();
  for (int offset = blockDim.x / 2; offset > 0; offset /= 2) {
    if (threadIdx.x < offset) {
      reduction[threadIdx.x] += reduction[threadIdx.x + offset];
    }
    __syncthreads();
  }
  if (threadIdx.x == 0) {
    *normSquared = reduction[0];
  }
}

__global__ void globalNormalizeKernel(float* descriptor, int dimension,
                                      const float* normSquared) {
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  if (index >= dimension) {
    return;
  }
  const float inverseNorm = *normSquared > 1.0e-20F
                                ? rsqrtf(*normSquared)
                                : 0.0F;
  descriptor[index] *= inverseNorm;
}

bool checkLaunch(std::string* error, const char* operation) {
  const auto status = cudaPeekAtLastError();
  if (status == cudaSuccess) {
    return true;
  }
  *error = std::string(operation) + ": " + cudaGetErrorString(status);
  return false;
}

}  // namespace

class GpuFeatureMatcher::Impl final {
 public:
  Impl() {
    const auto status = cublasCreate(&handle_);
    if (status != CUBLAS_STATUS_SUCCESS) {
      throw std::runtime_error(std::string("cublasCreate: ") +
                               cublasErrorString(status));
    }
  }

  ~Impl() {
    if (handle_ != nullptr) {
      cublasDestroy(handle_);
    }
  }

  bool match(const void* voxelDescriptorsFp16, int descriptorChannels,
             const DescriptorSet& current, const DescriptorSet& reference,
             const AiditeFcgfConfig& options, cudaStream_t stream,
             std::vector<FeatureMatch>* matches, std::string* error) {
    std::lock_guard<std::mutex> guard(mutex_);
    validateDescriptors(current, "Current");
    validateDescriptors(reference, "Reference");
    if (voxelDescriptorsFp16 == nullptr || descriptorChannels <= 0 ||
        matches == nullptr || error == nullptr || stream == nullptr) {
      throw std::invalid_argument("GPU matcher output, error, and stream must be valid");
    }
    if ((current.selectedRawIndices == nullptr &&
         current.count != current.rawPointCount) ||
        (reference.selectedRawIndices == nullptr &&
         reference.count != reference.rawPointCount)) {
      throw std::invalid_argument(
          "Unsampled descriptor sets must contain every raw point");
    }

    const auto currentCount = static_cast<int>(current.count);
    const auto referenceCount = static_cast<int>(reference.count);
    const auto currentElements = static_cast<std::size_t>(currentCount) *
                                 descriptorChannels;
    const auto referenceElements = static_cast<std::size_t>(referenceCount) *
                                   descriptorChannels;
    const auto tileRows = std::min<std::int64_t>(kCurrentTileRows, current.count);
    const auto workspaceElements = static_cast<std::size_t>(tileRows) *
                                   static_cast<std::size_t>(referenceCount);
    if (!current_.reserve(currentElements, error) ||
        !reference_.reserve(referenceElements, error) ||
        !workspace_.reserve(workspaceElements, error) ||
        !currentRawToVoxel_.reserve(
            static_cast<std::size_t>(current.rawPointCount), error) ||
        !referenceRawToVoxel_.reserve(
            static_cast<std::size_t>(reference.rawPointCount), error) ||
        !currentBest_.reserve(static_cast<std::size_t>(currentCount), error) ||
        !currentSimilarity_.reserve(static_cast<std::size_t>(currentCount), error) ||
        !referenceBest_.reserve(static_cast<std::size_t>(referenceCount), error)) {
      return false;
    }
    if ((current.selectedRawIndices != nullptr &&
         !currentSelected_.reserve(static_cast<std::size_t>(current.count), error)) ||
        (reference.selectedRawIndices != nullptr &&
         !referenceSelected_.reserve(static_cast<std::size_t>(reference.count), error))) {
      return false;
    }
    if ((!current.deviceRawToVoxel &&
         !copyToDevice(currentRawToVoxel_.data(), current.rawToVoxel,
                       static_cast<std::size_t>(current.rawPointCount), stream,
                       "copy current point-to-voxel map", error)) ||
        (!reference.deviceRawToVoxel &&
         !copyToDevice(referenceRawToVoxel_.data(), reference.rawToVoxel,
                       static_cast<std::size_t>(reference.rawPointCount), stream,
                       "copy reference point-to-voxel map", error)) ||
        (current.selectedRawIndices != nullptr &&
         !copyToDevice(currentSelected_.data(), current.selectedRawIndices,
                       static_cast<std::size_t>(current.count), stream,
                       "copy current sampled-point indices", error)) ||
        (reference.selectedRawIndices != nullptr &&
         !copyToDevice(referenceSelected_.data(), reference.selectedRawIndices,
                       static_cast<std::size_t>(reference.count), stream,
                       "copy reference sampled-point indices", error))) {
      return false;
    }
    constexpr int gatherThreads = 256;
    const auto currentGatherBlocks =
        static_cast<unsigned int>((currentElements + gatherThreads - 1U) / gatherThreads);
    const auto referenceGatherBlocks = static_cast<unsigned int>(
        (referenceElements + gatherThreads - 1U) / gatherThreads);
    gatherDescriptorsKernel<<<currentGatherBlocks, gatherThreads, 0, stream>>>(
        static_cast<const __half*>(voxelDescriptorsFp16),
        current.deviceRawToVoxel ? current.deviceRawToVoxel : currentRawToVoxel_.data(),
        current.selectedRawIndices == nullptr ? nullptr : currentSelected_.data(),
        currentCount, descriptorChannels, current_.data());
    if (!checkLaunch(error, "gather current FP16 descriptors")) {
      return false;
    }
    gatherDescriptorsKernel<<<referenceGatherBlocks, gatherThreads, 0, stream>>>(
        static_cast<const __half*>(voxelDescriptorsFp16),
        reference.deviceRawToVoxel ? reference.deviceRawToVoxel : referenceRawToVoxel_.data(),
        reference.selectedRawIndices == nullptr ? nullptr : referenceSelected_.data(),
        referenceCount, descriptorChannels, reference_.data());
    if (!checkLaunch(error, "gather reference FP16 descriptors")) {
      return false;
    }
    const auto clearStatus = cudaMemsetAsync(referenceBest_.data(), 0,
                                             referenceCount * sizeof(unsigned long long),
                                             stream);
    if (clearStatus != cudaSuccess) {
      *error = std::string("clear reference nearest-neighbour state: ") +
               cudaGetErrorString(clearStatus);
      return false;
    }
    const auto cublasStatus = cublasSetStream(handle_, stream);
    if (cublasStatus != CUBLAS_STATUS_SUCCESS) {
      *error = std::string("cublasSetStream: ") + cublasErrorString(cublasStatus);
      return false;
    }

    const __half alpha = __float2half_rn(1.0F);
    const __half beta = __float2half_rn(0.0F);
    for (int currentOffset = 0; currentOffset < currentCount;
         currentOffset += static_cast<int>(tileRows)) {
      const int rows = std::min(static_cast<int>(tileRows),
                                currentCount - currentOffset);
      // Row-major descriptor matrices are interpreted as column-major D x N
      // matrices.  This computes reference^T * current into a R x C tile.
      const auto gemmStatus = cublasGemmEx(
          handle_, CUBLAS_OP_T, CUBLAS_OP_N, referenceCount, rows,
          descriptorChannels, &alpha, reference_.data(), CUDA_R_16F,
          descriptorChannels,
          current_.data() + static_cast<std::size_t>(currentOffset) *
                                descriptorChannels,
          CUDA_R_16F, descriptorChannels, &beta, workspace_.data(),
          CUDA_R_16F, referenceCount, CUBLAS_COMPUTE_16F,
          CUBLAS_GEMM_DEFAULT_TENSOR_OP);
      if (gemmStatus != CUBLAS_STATUS_SUCCESS) {
        *error = std::string("cublasGemmEx descriptor inner product: ") +
                 cublasErrorString(gemmStatus);
        return false;
      }
      reduceCurrentTileKernel<<<rows, kCurrentReductionThreads, 0, stream>>>(
          workspace_.data(), referenceCount, rows, currentOffset,
          currentBest_.data(), currentSimilarity_.data());
      if (!checkLaunch(error, "reduce current-frame nearest neighbours")) {
        return false;
      }
      reduceReferenceTileKernel<<<referenceCount, kReferenceReductionThreads,
                                  0, stream>>>(
          workspace_.data(), referenceCount, rows, currentOffset,
          referenceBest_.data());
      if (!checkLaunch(error, "reduce reference-frame nearest neighbours")) {
        return false;
      }
    }

    hostCurrentBest_.resize(static_cast<std::size_t>(currentCount));
    hostCurrentSimilarity_.resize(static_cast<std::size_t>(currentCount));
    hostReferenceBest_.resize(static_cast<std::size_t>(referenceCount));
    if (!copyToHost(hostCurrentBest_.data(), currentBest_.data(), currentCount,
                    stream, "copy current nearest-neighbour indices", error) ||
        !copyToHost(hostCurrentSimilarity_.data(), currentSimilarity_.data(),
                    currentCount, stream,
                    "copy current nearest-neighbour similarities", error) ||
        !copyToHost(hostReferenceBest_.data(), referenceBest_.data(),
                    referenceCount, stream,
                    "copy reference nearest-neighbour indices", error)) {
      return false;
    }
    const auto synchronizeStatus = cudaStreamSynchronize(stream);
    if (synchronizeStatus != cudaSuccess) {
      *error = std::string("synchronize GPU descriptor matching: ") +
               cudaGetErrorString(synchronizeStatus);
      return false;
    }

    matches->clear();
    matches->reserve(static_cast<std::size_t>(std::min(currentCount, referenceCount)));
    for (int currentIndex = 0; currentIndex < currentCount; ++currentIndex) {
      const int referenceIndex = hostCurrentBest_[currentIndex];
      if (referenceIndex < 0 || referenceIndex >= referenceCount) {
        continue;
      }
      const auto packed = hostReferenceBest_[referenceIndex];
      const auto reverseIndex = static_cast<int>(
          0xFFFFFFFFU -
          static_cast<unsigned int>(packed & 0xFFFFFFFFULL));
      const float similarity = __half2float(hostCurrentSimilarity_[currentIndex]);
      if (reverseIndex == currentIndex &&
          similarity > options.similarity_threshold) {
        matches->push_back({currentIndex, referenceIndex, similarity});
      }
    }
    return true;
  }

 private:
  template <typename Type>
  bool copyToDevice(Type* destination, const Type* source, std::size_t count,
                    cudaStream_t stream, const char* operation,
                    std::string* error) {
    const auto status = cudaMemcpyAsync(destination, source, count * sizeof(Type),
                                         cudaMemcpyHostToDevice, stream);
    if (status == cudaSuccess) {
      return true;
    }
    *error = std::string(operation) + ": " + cudaGetErrorString(status);
    return false;
  }

  template <typename Type>
  bool copyToHost(Type* destination, const Type* source, std::size_t count,
                  cudaStream_t stream, const char* operation,
                  std::string* error) {
    const auto status = cudaMemcpyAsync(destination, source, count * sizeof(Type),
                                         cudaMemcpyDeviceToHost, stream);
    if (status == cudaSuccess) {
      return true;
    }
    *error = std::string(operation) + ": " + cudaGetErrorString(status);
    return false;
  }

  cublasHandle_t handle_{};
  std::mutex mutex_;
  DeviceArray<__half> current_;
  DeviceArray<__half> reference_;
  DeviceArray<__half> workspace_;
  DeviceArray<std::int32_t> currentRawToVoxel_;
  DeviceArray<std::int32_t> referenceRawToVoxel_;
  DeviceArray<std::int64_t> currentSelected_;
  DeviceArray<std::int64_t> referenceSelected_;
  DeviceArray<int> currentBest_;
  DeviceArray<__half> currentSimilarity_;
  DeviceArray<unsigned long long> referenceBest_;
  std::vector<int> hostCurrentBest_;
  std::vector<__half> hostCurrentSimilarity_;
  std::vector<unsigned long long> hostReferenceBest_;
};

GpuFeatureMatcher::GpuFeatureMatcher() : impl_(std::make_unique<Impl>()) {}
GpuFeatureMatcher::~GpuFeatureMatcher() = default;

bool GpuFeatureMatcher::match(const void* voxelDescriptorsFp16,
                              int descriptorChannels,
                              const DescriptorSet& current,
                              const DescriptorSet& reference,
                              const AiditeFcgfConfig& options,
                              cudaStream_t stream,
                              std::vector<FeatureMatch>* matches,
                              std::string* error) {
  try {
    return impl_->match(voxelDescriptorsFp16, descriptorChannels, current,
                        reference, options, stream, matches, error);
  } catch (const std::exception& exception) {
    if (error != nullptr) {
      *error = exception.what();
    }
    return false;
  }
}

class GpuVladAggregator::Impl final {
 public:
  bool initialize(const std::vector<float>& centers, int clusterCount,
                  int descriptorChannels, std::string* error) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (clusterCount <= 0 || descriptorChannels <= 0 || error == nullptr ||
        centers.size() != static_cast<std::size_t>(clusterCount) *
                              static_cast<std::size_t>(descriptorChannels)) {
      if (error != nullptr) {
        *error = "Invalid VLAD codebook shape";
      }
      return false;
    }
    if (!centers_.reserve(centers.size(), error)) {
      return false;
    }
    const auto status = cudaMemcpy(centers_.data(), centers.data(),
                                   centers.size() * sizeof(float),
                                   cudaMemcpyHostToDevice);
    if (status != cudaSuccess) {
      *error = std::string("copy VLAD centers to GPU: ") +
               cudaGetErrorString(status);
      return false;
    }
    clusterCount_ = clusterCount;
    descriptorChannels_ = descriptorChannels;
    return true;
  }

  int dimension() const noexcept {
    return clusterCount_ * descriptorChannels_;
  }

  bool aggregate(const void* descriptorsFp16, std::int64_t descriptorCount,
                 cudaStream_t stream, std::vector<float>* descriptor,
                 std::string* error) {
    std::lock_guard<std::mutex> guard(mutex_);
    if (descriptorsFp16 == nullptr || descriptorCount <= 0 || stream == nullptr ||
        descriptor == nullptr || error == nullptr || dimension() <= 0) {
      if (error != nullptr) {
        *error = "VLAD aggregation inputs and initialized codebook must be valid";
      }
      return false;
    }
    if (descriptorCount > std::numeric_limits<int>::max()) {
      *error = "VLAD descriptor count exceeds INT_MAX";
      return false;
    }

    const int outputDimension = dimension();
    if (!accumulators_.reserve(static_cast<std::size_t>(outputDimension), error) ||
        !output_.reserve(static_cast<std::size_t>(outputDimension), error) ||
        !normSquared_.reserve(1U, error)) {
      return false;
    }
    auto status = cudaMemsetAsync(accumulators_.data(), 0,
                                  static_cast<std::size_t>(outputDimension) *
                                      sizeof(unsigned long long),
                                  stream);
    if (status != cudaSuccess) {
      *error = std::string("clear VLAD output: ") + cudaGetErrorString(status);
      return false;
    }

    const int count = static_cast<int>(descriptorCount);
    const int blocks = (count + kVladThreads - 1) / kVladThreads;
    accumulateVladKernel<<<blocks, kVladThreads, 0, stream>>>(
        static_cast<const __half*>(descriptorsFp16), count,
        descriptorChannels_, centers_.data(), clusterCount_,
        accumulators_.data());
    if (!checkLaunch(error, "accumulate VLAD residuals")) {
      return false;
    }
    intraNormalizeAndPowerKernel<<<clusterCount_, kVladThreads, 0, stream>>>(
        accumulators_.data(), output_.data(), descriptorChannels_);
    if (!checkLaunch(error, "normalize VLAD clusters")) {
      return false;
    }
    computeGlobalNormKernel<<<1, kVladThreads, 0, stream>>>(
        output_.data(), outputDimension, normSquared_.data());
    if (!checkLaunch(error, "compute VLAD global norm")) {
      return false;
    }
    const int normalizeBlocks =
        (outputDimension + kVladThreads - 1) / kVladThreads;
    globalNormalizeKernel<<<normalizeBlocks, kVladThreads, 0, stream>>>(
        output_.data(), outputDimension, normSquared_.data());
    if (!checkLaunch(error, "normalize VLAD descriptor")) {
      return false;
    }

    descriptor->resize(static_cast<std::size_t>(outputDimension));
    status = cudaMemcpyAsync(descriptor->data(), output_.data(),
                             descriptor->size() * sizeof(float),
                             cudaMemcpyDeviceToHost, stream);
    if (status != cudaSuccess) {
      *error = std::string("copy VLAD descriptor to host: ") +
               cudaGetErrorString(status);
      return false;
    }
    status = cudaStreamSynchronize(stream);
    if (status != cudaSuccess) {
      *error = std::string("synchronize VLAD aggregation: ") +
               cudaGetErrorString(status);
      return false;
    }
    return true;
  }

 private:
  std::mutex mutex_;
  int clusterCount_{};
  int descriptorChannels_{};
  DeviceArray<float> centers_;
  DeviceArray<unsigned long long> accumulators_;
  DeviceArray<float> output_;
  DeviceArray<float> normSquared_;
};

GpuVladAggregator::GpuVladAggregator() : impl_(std::make_unique<Impl>()) {}
GpuVladAggregator::~GpuVladAggregator() = default;

bool GpuVladAggregator::initialize(const std::vector<float>& centers,
                                   int clusterCount, int descriptorChannels,
                                   std::string* error) {
  return impl_->initialize(centers, clusterCount, descriptorChannels, error);
}

int GpuVladAggregator::dimension() const noexcept {
  return impl_->dimension();
}

bool GpuVladAggregator::aggregate(const void* descriptorsFp16,
                                  std::int64_t descriptorCount,
                                  cudaStream_t stream,
                                  std::vector<float>* descriptor,
                                  std::string* error) {
  return impl_->aggregate(descriptorsFp16, descriptorCount, stream, descriptor,
                          error);
}

}  // namespace aidite::fcgf
