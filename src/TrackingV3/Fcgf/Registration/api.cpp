#include "aidite_fcgf/api.h"

#include "InferenceEngine.h"
#include "GpuPointSampler.h"
#include "GpuVoxelizer.h"
#include "aidite_fcgf/cache_persistence.hpp"
#include "aidite_fcgf/coarse_registration.hpp"
#include "aidite_fcgf/gpu_feature_matching.hpp"

#include <cuda_runtime_api.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <tbb/parallel_invoke.h>
#include <utility>
#include <vector>

namespace
{
namespace cache_io = aidite::fcgf::persistence;

void hashCacheBytes(std::uint64_t &hash, const void *data, std::size_t size)
{
    const auto *bytes = static_cast<const unsigned char *>(data);
    for (std::size_t i = 0; i < size; ++i)
    {
        hash = (hash ^ bytes[i]) * 1099511628211ULL;
    }
}

std::uint64_t cacheSignature(const std::filesystem::path &enginePath, float voxelSize,
                             const std::vector<float> &centers)
{
    std::uint64_t hash = 14695981039346656037ULL;
    hashCacheBytes(hash, &voxelSize, sizeof(voxelSize));
    hashCacheBytes(hash, centers.data(), centers.size() * sizeof(float));

    std::ifstream engine(enginePath, std::ios::binary);
    std::array<char, 64 * 1024> buffer;
    while (engine.read(buffer.data(), buffer.size()) || engine.gcount() > 0)
    {
        hashCacheBytes(hash, buffer.data(), static_cast<std::size_t>(engine.gcount()));
    }
    if (!engine.eof() || engine.bad())
        throw std::runtime_error("Cannot fingerprint FCGF engine: " + enginePath.string());
    return hash;
}

// Opt-in diagnostics; no public API or per-frame formatting when disabled.
class PairProfile
{
  public:
    PairProfile() : enabled_(enabled()), last_(std::chrono::steady_clock::now())
    {
    }
    void mark(int stage)
    {
        if (!enabled_)
            return;
        const auto now = std::chrono::steady_clock::now();
        ms_[stage] = std::chrono::duration<double, std::milli>(now - last_).count();
        last_ = now;
    }
    ~PairProfile()
    {
        if (enabled_)
            std::printf(
                "[FCGFProfile] sampleMs=%.3f voxelMs=%.3f inferMs=%.3f cacheEnqueueMs=%.3f matchMs=%.3f fgrMs=%.3f\n",
                ms_[0], ms_[1], ms_[2], ms_[3], ms_[4], ms_[5]);
    }

  private:
    static constexpr bool enabled()
    {
        return false;
    }
    bool enabled_;
    std::chrono::steady_clock::time_point last_;
    std::array<double, 6> ms_{};
};

// 标记 CUDA 运行失败，使 C API 能返回专用状态码。
class CudaFailure final : public std::runtime_error
{
  public:
    using std::runtime_error::runtime_error;
};

// 标记 engine 选择、加载或推理契约失败。
class EngineFailure final : public std::runtime_error
{
  public:
    using std::runtime_error::runtime_error;
};

// 标记特征对应不足或 FGR 求解失败。
class RegistrationFailure final : public std::runtime_error
{
  public:
    using std::runtime_error::runtime_error;
};

constexpr std::array<char, 8> kVladCodebookMagic{'A', 'F', 'C', 'G', 'V', 'L', '0', '1'};

struct VladCodebookHeader
{
    char magic[8];
    std::uint32_t version;
    std::uint32_t clusterCount;
    std::uint32_t descriptorChannels;
    std::uint32_t reserved;
};

static_assert(sizeof(VladCodebookHeader) == 24, "VLAD codebook header must have a stable binary layout");

std::vector<float> loadVladCodebook(const std::filesystem::path &path, int expectedDescriptorChannels,
                                    int *clusterCount)
{
    if (clusterCount == nullptr)
    {
        throw std::invalid_argument("VLAD cluster-count output must be valid");
    }
    std::ifstream stream(path, std::ios::binary);
    if (!stream)
    {
        throw std::invalid_argument("Cannot open VLAD codebook: " + path.string());
    }

    VladCodebookHeader header{};
    stream.read(reinterpret_cast<char *>(&header), sizeof(header));
    if (!stream || !std::equal(kVladCodebookMagic.begin(), kVladCodebookMagic.end(), header.magic) ||
        header.version != 1U || header.clusterCount == 0U || header.clusterCount > 4096U ||
        header.descriptorChannels == 0U ||
        header.descriptorChannels != static_cast<std::uint32_t>(expectedDescriptorChannels))
    {
        throw std::invalid_argument("VLAD codebook header is invalid or incompatible with the FCGF engine: " +
                                    path.string());
    }

    const auto elementCount = static_cast<std::size_t>(header.clusterCount) * header.descriptorChannels;
    std::vector<float> centers(elementCount);
    stream.read(reinterpret_cast<char *>(centers.data()), static_cast<std::streamsize>(centers.size() * sizeof(float)));
    if (!stream)
    {
        throw std::invalid_argument("VLAD codebook is truncated: " + path.string());
    }
    char trailing{};
    if (stream.read(&trailing, 1))
    {
        throw std::invalid_argument("VLAD codebook contains trailing data: " + path.string());
    }
    if (!std::all_of(centers.begin(), centers.end(), [](float value) { return std::isfinite(value); }))
    {
        throw std::invalid_argument("VLAD codebook contains non-finite centers: " + path.string());
    }
    *clusterCount = static_cast<int>(header.clusterCount);
    return centers;
}

// 点云及其可选抽样存储；selectedRawIndices 保留抽样点到原点云的映射。
struct SampledPointCloud
{
    AiditeFcgfPointCloud cloud{};
    std::vector<float> storage;
    std::vector<std::int64_t> selectedRawIndices;

    // 组合 raw->voxel 与抽样索引，形成 GPU matcher 所需的无所有权视图。
    aidite::fcgf::DescriptorSet descriptors(const std::vector<std::int32_t> &mapping) const
    {
        return {mapping.data(), static_cast<std::int64_t>(mapping.size()),
                selectedRawIndices.empty() ? nullptr : selectedRawIndices.data(), cloud.point_count};
    }
};

// 一次双点云推理的主机端索引结果；大块 descriptor 保留在流水线设备缓冲中。
struct InferenceResult
{
    std::array<std::vector<std::int32_t>, 2> rawToVoxel;
    std::int64_t voxelCount{};
    std::array<const int32_t *, 2> deviceRawToVoxel{};
};

// 使用固定 seed 的蓄水池采样生成无重复、排序后的点索引，保证运行可复现。
std::vector<std::int64_t> selectRandomIndices(std::int64_t totalCount, std::int64_t requestedCount, std::uint64_t seed)
{
    if (totalCount <= requestedCount)
    {
        return {};
    }
    std::vector<std::int64_t> selected(static_cast<std::size_t>(requestedCount));
    std::iota(selected.begin(), selected.end(), 0);
    std::mt19937_64 generator(seed ^ static_cast<std::uint64_t>(totalCount));
    std::uniform_int_distribution<std::int64_t> distribution;
    // 蓄水池采样只需 O(requestedCount) 辅助内存，且不放回抽样。
    for (std::int64_t row = requestedCount; row < totalCount; ++row)
    {
        const auto replacement = distribution(generator, decltype(distribution)::param_type(0, row));
        if (replacement < requestedCount)
        {
            selected[static_cast<std::size_t>(replacement)] = row;
        }
    }
    std::sort(selected.begin(), selected.end());
    return selected;
}

// A sampling plan depends only on counts and seed, never on XYZ values.
// Reusing the matching plan preserves exactly the original sorted indices.
struct SamplingPlan
{
    std::int64_t total = -1, requested = -1;
    std::uint64_t seed = 0;
    std::vector<std::int64_t> indices;
};

// 点数超限时物化抽样 XYZ；未超限则直接引用调用方点云，避免一次复制。
SampledPointCloud samplePointCloud(const AiditeFcgfPointCloud &input, std::int64_t maximumPointCount,
                                   std::uint64_t seed, SamplingPlan *plan = nullptr,
                                   const AiditeFcgfDevicePointCloud *device = nullptr,
                                   aidite::fcgf::GpuPointSampler *sampler = nullptr, cudaStream_t stream = nullptr)
{
    SampledPointCloud result;
    result.cloud = input;
    if (plan)
    {
        if (plan->total != input.point_count || plan->requested != maximumPointCount || plan->seed != seed)
        {
            plan->indices = selectRandomIndices(input.point_count, maximumPointCount, seed);
            plan->total = input.point_count;
            plan->requested = maximumPointCount;
            plan->seed = seed;
        }
        result.selectedRawIndices = plan->indices;
    }
    else
    {
        result.selectedRawIndices = selectRandomIndices(input.point_count, maximumPointCount, seed);
    }
    if (device)
    {
        const auto count =
            result.selectedRawIndices.empty() ? input.point_count : int64_t(result.selectedRawIndices.size());
        result.storage.resize(size_t(count) * 3);
        sampler->gather(*device, result.selectedRawIndices, result.storage.data(), stream);
        result.cloud = {result.storage.data(), count};
        return result;
    }
    if (result.selectedRawIndices.empty())
    {
        return result;
    }
    result.storage.resize(result.selectedRawIndices.size() * 3U);
    for (std::size_t row = 0; row < result.selectedRawIndices.size(); ++row)
    {
        const auto source = static_cast<std::size_t>(result.selectedRawIndices[row]);
        std::copy_n(input.xyz + source * 3U, 3U, result.storage.data() + row * 3U);
    }
    result.cloud = {result.storage.data(), maximumPointCount};
    return result;
}

// 将 CUDA 状态转换为带上下文的 CudaFailure。
void checkCuda(cudaError_t status, const char *operation)
{
    if (status != cudaSuccess)
    {
        throw CudaFailure(std::string(operation) + ": " + cudaGetErrorString(status));
    }
}

// 根据当前 GPU compute capability 从目录选择匹配的 SM89/SM120 INT8 engine。
std::filesystem::path selectEnginePath(const char *engineDirectory)
{
    const std::filesystem::path directory(engineDirectory);
    std::error_code filesystemError;
    if (!std::filesystem::is_directory(directory, filesystemError))
    {
        std::string message = "engine_path must name an existing directory: " + directory.string();
        if (filesystemError)
        {
            message += " (" + filesystemError.message() + ")";
        }
        throw std::invalid_argument(message);
    }

    int device = -1;
    checkCuda(cudaGetDevice(&device), "cudaGetDevice for engine selection");
    cudaDeviceProp properties{};
    checkCuda(cudaGetDeviceProperties(&properties, device), "cudaGetDeviceProperties for engine selection");

    const char *engineFilename = nullptr;
    if (properties.major == 8 && properties.minor == 9)
    {
        engineFilename = "model_fcgf_sm89.engine";
    }
    else if (properties.major == 12 && properties.minor == 0)
    {
        engineFilename = "model_fcgf_sm120.engine";
    }
    else
    {
        throw EngineFailure("Unsupported GPU compute capability " + std::to_string(properties.major) + "." +
                            std::to_string(properties.minor) + " (" + properties.name +
                            "); expected 8.9 (RTX 40) or 12.0 (RTX 50)");
    }

    auto enginePath = directory / engineFilename;
    filesystemError.clear();
    if (!std::filesystem::is_regular_file(enginePath, filesystemError))
    {
        std::string message = "Selected TensorRT engine does not exist: " + enginePath.string();
        if (filesystemError)
        {
            message += " (" + filesystemError.message() + ")";
        }
        throw EngineFailure(message);
    }
    return enginePath;
}

// 把错误文本安全写入 C 缓冲，并始终保留结尾 NUL。
void writeError(char *destination, std::size_t capacity, const std::string &message) noexcept
{
    if (destination == nullptr || capacity == 0)
    {
        return;
    }
    const auto count = std::min(capacity - 1, message.size());
    std::memcpy(destination, message.data(), count);
    destination[count] = '\0';
}

// 流水线内部可复用设备缓冲；只扩容不缩容，降低逐帧 cudaMalloc 开销。
class DeviceBuffer final
{
  public:
    // 延迟到首次 reserve 时分配。
    DeviceBuffer() = default;
    DeviceBuffer(const DeviceBuffer &) = delete;
    DeviceBuffer &operator=(const DeviceBuffer &) = delete;
    // 释放唯一持有的设备地址。
    ~DeviceBuffer()
    {
        if (data_ != nullptr)
        {
            cudaFree(data_);
        }
    }

    // 确保容量至少为 bytes，已有容量足够时保持地址不变。
    void reserve(std::size_t bytes)
    {
        if (bytes <= capacity_)
        {
            return;
        }
        void *replacement{};
        checkCuda(cudaMalloc(&replacement, bytes), "cudaMalloc inference buffer");
        if (data_ != nullptr)
        {
            checkCuda(cudaFree(data_), "cudaFree old inference buffer");
        }
        data_ = replacement;
        capacity_ = bytes;
    }

    // 返回设备指针和当前容量，供 TensorRT/CUDA 绑定使用。
    void *data() noexcept
    {
        return data_;
    }
    const void *data() const noexcept
    {
        return data_;
    }
    std::size_t capacity() const noexcept
    {
        return capacity_;
    }

  private:
    void *data_{};
    std::size_t capacity_{};
};

// FCGF runtime 持久化的帧特征。点坐标和整数体素映射仅因 FGR 最终需要对应点
// 而保留在主机；大块 FP16 descriptor 始终位于 DeviceBuffer，供多个查询帧复用。
struct FeatureCache
{
    std::vector<float> storage;
    std::vector<std::int64_t> selectedRawIndices;
    std::vector<std::int32_t> rawToVoxel;
    std::int64_t voxelCount{};
    DeviceBuffer descriptors;
};

// 验证 C API 点云指针、点数及 SpConv int32 索引上限。
void validatePointCloud(const AiditeFcgfPointCloud &cloud, const char *name)
{
    if (cloud.xyz == nullptr || cloud.point_count <= 0)
    {
        throw std::invalid_argument(std::string(name) + " point cloud must contain XYZ data");
    }
    if (cloud.point_count > std::numeric_limits<std::int32_t>::max())
    {
        throw std::invalid_argument(std::string(name) + " point count exceeds INT32_MAX");
    }
}

// 前置声明：把 Eigen FGR 结果复制到稳定 C ABI 位姿结构。
void copyPose(const aidite::fcgf::FgrResult &result, AiditeFcgfPose *pose);

void validateGeometricResult(const aidite::fcgf::FgrResult &result, const AiditeFcgfConfig &config)
{
    if (result.inlierCount < config.min_correspondence_count || !std::isfinite(result.inlierResidual))
    {
        throw RegistrationFailure("Too few geometric inliers: " + std::to_string(result.inlierCount) + " < " +
                                  std::to_string(config.min_correspondence_count) +
                                  ", residual=" + std::to_string(result.inlierResidual) +
                                  ", distance_threshold=" + std::to_string(config.geometric_inlier_distance));
    }
}

// 持有 TensorRT engine、CUDA stream、复用缓冲和 GPU matcher 的单会话配准流水线。
class CoarseRegistrationPipeline final
{
  public:
    // 校验配置、选择本机 engine、创建非阻塞 stream，并预热全部 CUDA 路径。
    explicit CoarseRegistrationPipeline(const AiditeFcgfConfig &config) : config_(config)
    {
        if (config_.engine_path == nullptr || config_.engine_path[0] == '\0')
        {
            throw std::invalid_argument("engine_path must not be empty");
        }
        if (!std::isfinite(config_.voxel_size) || config_.voxel_size <= 0.0F)
        {
            throw std::invalid_argument("voxel_size must be finite and positive");
        }
        if (!std::isfinite(config_.similarity_threshold) || config_.similarity_threshold < -1.0F ||
            config_.similarity_threshold > 1.0F || config_.fgr_iterations <= 0 ||
            !std::isfinite(config_.fgr_initial_mu) || !std::isfinite(config_.fgr_final_mu) ||
            config_.fgr_initial_mu <= 0.0F || config_.fgr_final_mu <= 0.0F ||
            !std::isfinite(config_.geometric_inlier_distance) || config_.geometric_inlier_distance <= 0.0F ||
            config_.max_points_per_cloud < 3 || config_.max_current_frame_points_for_matching < 3 ||
            config_.max_reference_frame_points_for_matching < 3 || config_.min_correspondence_count < 3)
        {
            throw std::invalid_argument("Invalid coarse-registration configuration");
        }
        std::string error;
        const auto enginePath = selectEnginePath(config_.engine_path);
        engine_ = aidite::fcgf::InferenceEngine::load(enginePath, error);
        if (!engine_)
        {
            throw EngineFailure(error);
        }
        if (engine_->minPointCount() <= 0 || engine_->maxPointCount() < engine_->minPointCount())
        {
            throw EngineFailure("Engine has an invalid voxel-count profile");
        }
        if (engine_->descriptorChannels() <= 0)
        {
            throw EngineFailure("Engine has an invalid descriptor output shape");
        }
        descriptorChannels_ = engine_->descriptorChannels();
        if (config_.high_priority_stream)
        {
            int lowestPriority = 0;
            int highestPriority = 0;
            checkCuda(cudaDeviceGetStreamPriorityRange(&lowestPriority, &highestPriority),
                      "query FCGF CUDA stream priorities");
            checkCuda(cudaStreamCreateWithPriority(&stream_, cudaStreamNonBlocking, highestPriority),
                      "create priority FCGF CUDA stream");
        }
        else
        {
            checkCuda(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "cudaStreamCreateWithFlags");
        }
        try
        {
            if (config_.vlad_codebook_path != nullptr && config_.vlad_codebook_path[0] != '\0')
            {
                int clusterCount = 0;
                const auto centers = loadVladCodebook(config_.vlad_codebook_path, descriptorChannels_, &clusterCount);
                if (!vladAggregator_.initialize(centers, clusterCount, descriptorChannels_, &error))
                {
                    throw CudaFailure(error.empty() ? "Cannot initialize GPU VLAD codebook" : error);
                }
                cacheSignature_ = cacheSignature(enginePath, config_.voxel_size, centers);
            }
            warmup();
            const auto sampleCapacity =
                size_t(std::max<int64_t>(3, std::min(config_.max_points_per_cloud, maximumVoxels() / 2)));
            for (auto &sampler : gpuSamplers_)
                sampler.reserve(sampleCapacity);
            gpuVoxelizer_.reserve(int(sampleCapacity), stream_);
        }
        catch (...)
        {
            cudaStreamDestroy(stream_);
            stream_ = nullptr;
            throw;
        }
    }

    CoarseRegistrationPipeline(const CoarseRegistrationPipeline &) = delete;
    CoarseRegistrationPipeline &operator=(const CoarseRegistrationPipeline &) = delete;
    // 所有缓存必须在 pipeline 之前由上层销毁；此处回收私有 CUDA stream。
    ~CoarseRegistrationPipeline()
    {
        if (stream_ != nullptr)
        {
            cudaStreamDestroy(stream_);
        }
    }

    // 返回 engine 动态 profile 的最小体素数。
    std::int64_t minimumVoxels() const noexcept
    {
        return engine_->minPointCount();
    }
    // 返回 engine 动态 profile 的最大体素数。
    std::int64_t maximumVoxels() const noexcept
    {
        return engine_->maxPointCount();
    }

    // Non-pipeline callers upload sampled XYZ once; all voxelization is on GPU.
    // Stage A instead gathers directly from its shared geometry and skips this upload.
    InferenceResult infer(const AiditeFcgfPointCloud &first, const AiditeFcgfPointCloud &second,
                          PairProfile *profile = nullptr)
    {
        gpuSamplers_[0].uploadHost(first.xyz, first.point_count, stream_);
        gpuSamplers_[1].uploadHost(second.xyz, second.point_count, stream_);
        return inferDevicePair(int(first.point_count), int(second.point_count), profile);
    }
    InferenceResult infer(const AiditeFcgfPointCloud &input)
    {
        gpuSamplers_[0].uploadHost(input.xyz, input.point_count, stream_);
        return inferDevicePair(int(input.point_count), 0, nullptr);
    }

    InferenceResult inferDevicePair(int firstCount, int secondCount, PairProfile *profile)
    {
        auto sparse = gpuVoxelizer_.build(gpuSamplers_[0].devicePoints(), firstCount, gpuSamplers_[1].devicePoints(),
                                          secondCount, config_.voxel_size, stream_);
        if (profile)
            profile->mark(1);
        if (sparse.voxelCount < minimumVoxels() || sparse.voxelCount > maximumVoxels())
            throw std::invalid_argument("GPU voxel count is outside the engine profile");
        descriptors_.reserve(size_t(sparse.voxelCount) * descriptorChannels_ * sizeof(uint16_t));
        aidite::fcgf::DeviceInferenceBindings bindings{sparse.featuresFp16,      sparse.indicesInt32,
                                                       sparse.spatialShapeInt32, sparse.batchSizeInt32,
                                                       descriptors_.data(),      sparse.voxelCount};
        std::string error;
        if (!engine_->enqueue(bindings, stream_, error))
            throw EngineFailure(error);
        checkCuda(cudaStreamSynchronize(stream_), "synchronize FCGF GPU input inference");
        return {std::move(sparse.rawToVoxel), sparse.voxelCount, sparse.deviceRawToVoxel};
    }

    // 在 GPU 上提取并持久化一帧特征。推理使用 max_points_per_cloud，
    // matching 采样只保存索引，因此后续查询不会重新计算参考 descriptor。
    std::unique_ptr<FeatureCache> cacheReference(const AiditeFcgfPointCloud &input)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        return cacheFrame(input, config_.max_reference_frame_points_for_matching, 0x8C2E4F91ULL);
    }

    std::unique_ptr<FeatureCache> cacheQuery(const AiditeFcgfPointCloud &input)
    {
        // 查询帧使用独立采样预算和 seed，可在重定位候选循环中复用一次提取结果。
        std::lock_guard<std::mutex> guard(mutex_);
        return cacheFrame(input, config_.max_current_frame_points_for_matching, 0x4A13B75DULL);
    }

    void registerPairCachedReference(const AiditeFcgfPointCloud &current, const AiditeFcgfPointCloud &reference,
                                     std::unique_ptr<FeatureCache> *referenceCache, AiditeFcgfPose *pose,
                                     const AiditeFcgfDevicePointCloud *currentDevice = nullptr,
                                     const AiditeFcgfDevicePointCloud *referenceDevice = nullptr)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        PairProfile profile;
        if (referenceCache)
            referenceCache->reset();
        auto validate = [](const AiditeFcgfPointCloud &host, const AiditeFcgfDevicePointCloud *device,
                           const char *name) {
            if (!device)
            {
                validatePointCloud(host, name);
                return;
            }
            if (!device->xyz || !device->valid_indices || device->point_count < 3 ||
                device->point_count > std::numeric_limits<int32_t>::max())
                throw std::invalid_argument(std::string(name) + " requires at least 3 valid device points");
        };
        validate(current, currentDevice, "Current");
        validate(reference, referenceDevice, "Reference");

        // 动态 profile 限制总活跃体素数。均分推理预算可预测且不会使一侧
        // 因另一侧点数波动而发生额外重采样。
        const auto perCloudLimit =
            std::max<std::int64_t>(3, std::min(config_.max_points_per_cloud, maximumVoxels() / 2));
        SampledPointCloud sampledCurrent, sampledReference, matchingCurrent, matchingReference;
        tbb::parallel_invoke(
            [&] {
                sampledCurrent = samplePointCloud(current, perCloudLimit, 0xD9E4A7F11ULL, &samplingPlans_[0],
                                                  currentDevice, &gpuSamplers_[0], stream_);
                matchingCurrent = samplePointCloud(sampledCurrent.cloud, config_.max_current_frame_points_for_matching,
                                                   0x4A13B75DULL, &samplingPlans_[2]);
            },
            [&] {
                sampledReference = samplePointCloud(reference, perCloudLimit, 0x735A2C49ULL, &samplingPlans_[1],
                                                    referenceDevice, &gpuSamplers_[1], stream_);
                matchingReference =
                    samplePointCloud(sampledReference.cloud, config_.max_reference_frame_points_for_matching,
                                     0x8C2E4F91ULL, &samplingPlans_[3]);
            });

        profile.mark(0);
        auto inference = currentDevice ? inferDevicePair(int(sampledCurrent.cloud.point_count),
                                                         int(sampledReference.cloud.point_count), &profile)
                                       : infer(sampledCurrent.cloud, sampledReference.cloud, &profile);
        profile.mark(2);
        if (referenceCache)
        {
            const auto &currentMapping = inference.rawToVoxel[0];
            const auto currentVoxelCount =
                currentMapping.empty()
                    ? 0
                    : static_cast<std::int64_t>(*std::max_element(currentMapping.begin(), currentMapping.end())) + 1;
            auto referenceMapping = inference.rawToVoxel[1];
            for (auto &voxel : referenceMapping)
            {
                voxel -= static_cast<std::int32_t>(currentVoxelCount);
            }
            const auto referenceVoxelCount =
                referenceMapping.empty()
                    ? 0
                    : static_cast<std::int64_t>(*std::max_element(referenceMapping.begin(), referenceMapping.end())) +
                          1;
            if (currentVoxelCount <= 0 || referenceVoxelCount <= 0 ||
                currentVoxelCount + referenceVoxelCount != inference.voxelCount)
            {
                throw EngineFailure("Invalid paired FCGF voxel mappings");
            }

            auto cachedReference = std::make_unique<FeatureCache>();
            cachedReference->storage.assign(sampledReference.cloud.xyz,
                                            sampledReference.cloud.xyz +
                                                static_cast<std::size_t>(sampledReference.cloud.point_count) * 3U);
            cachedReference->selectedRawIndices = matchingReference.selectedRawIndices;
            cachedReference->rawToVoxel = std::move(referenceMapping);
            cachedReference->voxelCount = referenceVoxelCount;
            const auto currentBytes = static_cast<std::size_t>(currentVoxelCount) *
                                      static_cast<std::size_t>(descriptorChannels_) * sizeof(std::uint16_t);
            const auto referenceBytes = static_cast<std::size_t>(referenceVoxelCount) *
                                        static_cast<std::size_t>(descriptorChannels_) * sizeof(std::uint16_t);
            cachedReference->descriptors.reserve(referenceBytes);
            checkCuda(cudaMemcpyAsync(cachedReference->descriptors.data(),
                                      static_cast<const std::uint8_t *>(descriptors_.data()) + currentBytes,
                                      referenceBytes, cudaMemcpyDeviceToDevice, stream_),
                      "cache tracking reference FCGF descriptors");
            *referenceCache = std::move(cachedReference);
        }

        profile.mark(3);
        // current descriptor 直接读取本次 TensorRT 输出；这里只保存 reference。
        auto currentSet = matchingCurrent.descriptors(inference.rawToVoxel[0]);
        auto referenceSet = matchingReference.descriptors(inference.rawToVoxel[1]);
        currentSet.deviceRawToVoxel = inference.deviceRawToVoxel[0];
        referenceSet.deviceRawToVoxel = inference.deviceRawToVoxel[1];
        std::vector<aidite::fcgf::FeatureMatch> matches;
        std::string matchingError;
        if (!gpuMatcher_.match(descriptors_.data(), descriptorChannels_, currentSet, referenceSet, config_, stream_,
                               &matches, &matchingError))
        {
            throw CudaFailure(matchingError.empty() ? "GPU descriptor matching failed" : matchingError);
        }
        profile.mark(4);
        if (static_cast<std::int64_t>(matches.size()) < config_.min_correspondence_count)
        {
            throw RegistrationFailure("Too few feature correspondences: " + std::to_string(matches.size()));
        }

        aidite::fcgf::FgrResult result;
        std::string error;
        if (!aidite::fcgf::estimateTransformFgr(matchingCurrent.cloud.xyz, matchingCurrent.cloud.point_count,
                                                matchingReference.cloud.xyz, matchingReference.cloud.point_count,
                                                matches, config_, &result, &error))
        {
            throw RegistrationFailure(error.empty() ? "FGR pose estimation failed" : error);
        }
        profile.mark(5);
        validateGeometricResult(result, config_);
        copyPose(result, pose);
    }

    void registerCachedPair(const FeatureCache &query, const FeatureCache &reference, AiditeFcgfPose *pose)
    {
        // 复用两侧 GPU descriptor，整个 pipeline 的可变缓冲由同一互斥量保护。
        std::lock_guard<std::mutex> guard(mutex_);
        registerFeatureCaches(query, reference, pose);
    }

    std::int64_t vladDimension() const noexcept
    {
        return static_cast<std::int64_t>(vladAggregator_.dimension());
    }

    void computeVlad(const FeatureCache &cache, float *descriptor, std::int64_t descriptorCapacity)
    {
        std::lock_guard<std::mutex> guard(mutex_);
        const auto dimension = vladDimension();
        if (dimension <= 0)
        {
            throw std::invalid_argument("FCGF runtime has no VLAD codebook");
        }
        if (descriptor == nullptr || descriptorCapacity < dimension)
        {
            throw std::invalid_argument("VLAD output buffer is null or smaller than the descriptor dimension");
        }
        if (cache.voxelCount <= 0 || cache.descriptors.data() == nullptr)
        {
            throw std::invalid_argument("FCGF feature cache is empty");
        }
        std::vector<float> compactDescriptor;
        std::string error;
        if (!vladAggregator_.aggregate(cache.descriptors.data(), cache.voxelCount, stream_, &compactDescriptor, &error))
        {
            throw CudaFailure(error.empty() ? "GPU VLAD aggregation failed" : error);
        }
        std::copy(compactDescriptor.begin(), compactDescriptor.end(), descriptor);
    }

    cache_io::CacheFormat cacheFormat() const
    {
        return {cacheSignature_, vladDimension()};
    }

    void writeFeatureCache(const FeatureCache &cache, std::ostream &output)
    {
        const std::uint64_t sizes[] = {cache.rawToVoxel.size(), cache.selectedRawIndices.size(),
                                       static_cast<std::uint64_t>(cache.voxelCount)};
        const auto descriptorCount = static_cast<std::size_t>(sizes[2]) * descriptorChannels_;
        std::vector<std::uint16_t> descriptors(descriptorCount);
        {
            std::lock_guard<std::mutex> guard(mutex_);
            checkCuda(cudaMemcpyAsync(descriptors.data(), cache.descriptors.data(),
                descriptorCount * sizeof(std::uint16_t), cudaMemcpyDeviceToHost, stream_), "download FCGF cache");
            checkCuda(cudaStreamSynchronize(stream_), "synchronize FCGF cache download");
        }
        cache_io::write(output, sizes, 3);
        cache_io::write(output, cache.storage.data(), cache.storage.size());
        cache_io::write(output, cache.rawToVoxel.data(), cache.rawToVoxel.size());
        cache_io::write(output, cache.selectedRawIndices.data(), cache.selectedRawIndices.size());
        cache_io::write(output, descriptors.data(), descriptors.size());
    }

    std::unique_ptr<FeatureCache> readFeatureCache(std::istream &input, std::streampos end, bool restore)
    {
        std::uint64_t sizes[3];
        cache_io::read(input, sizes, 3);
        const auto [rawCount, selectedCount, voxelCount] = sizes;
        if (rawCount < 3 || rawCount > std::numeric_limits<std::int32_t>::max() ||
            selectedCount > rawCount || (selectedCount != 0 && selectedCount < 3) ||
            voxelCount == 0 || voxelCount > rawCount || voxelCount > static_cast<std::uint64_t>(maximumVoxels()))
            throw std::runtime_error("invalid FCGF cache point or voxel count");
        const auto descriptorCount = voxelCount * static_cast<std::uint64_t>(descriptorChannels_);
        const auto bytes = rawCount * (3 * sizeof(float) + sizeof(std::int32_t)) +
            selectedCount * sizeof(std::int64_t) + descriptorCount * sizeof(std::uint16_t);
        if (bytes > cache_io::remaining(input, end))
            throw std::runtime_error("truncated FCGF feature payload");
        if (!restore)
        {
            input.seekg(static_cast<std::streamoff>(bytes), std::ios::cur);
            return nullptr;
        }
        if (rawCount > static_cast<std::uint64_t>(config_.max_points_per_cloud))
            throw std::runtime_error("FCGF cache exceeds the configured point limit");

        auto cache = std::make_unique<FeatureCache>();
        cache->storage.resize(rawCount * 3);
        cache->rawToVoxel.resize(rawCount);
        cache->selectedRawIndices.resize(selectedCount);
        cache->voxelCount = static_cast<std::int64_t>(voxelCount);
        std::vector<std::uint16_t> descriptors(descriptorCount);
        cache_io::read(input, cache->storage.data(), cache->storage.size());
        cache_io::read(input, cache->rawToVoxel.data(), cache->rawToVoxel.size());
        cache_io::read(input, cache->selectedRawIndices.data(), cache->selectedRawIndices.size());
        cache_io::read(input, descriptors.data(), descriptors.size());
        const auto &indices = cache->selectedRawIndices;
        if (!std::all_of(cache->storage.begin(), cache->storage.end(), [](float value) { return std::isfinite(value); }) ||
            std::any_of(cache->rawToVoxel.begin(), cache->rawToVoxel.end(),
                [voxelCount](std::int32_t id) { return id < 0 || static_cast<std::uint64_t>(id) >= voxelCount; }) ||
            (!indices.empty() && (indices.front() < 0 || static_cast<std::uint64_t>(indices.back()) >= rawCount ||
                std::adjacent_find(indices.begin(), indices.end(), std::greater_equal<std::int64_t>{}) != indices.end())))
            throw std::runtime_error("invalid FCGF cache coordinates or index mapping");

        const auto descriptorBytes = descriptors.size() * sizeof(std::uint16_t);
        std::lock_guard<std::mutex> guard(mutex_);
        cache->descriptors.reserve(descriptorBytes);
        checkCuda(cudaMemcpyAsync(cache->descriptors.data(), descriptors.data(), descriptorBytes,
            cudaMemcpyHostToDevice, stream_), "upload FCGF cache");
        checkCuda(cudaStreamSynchronize(stream_), "synchronize FCGF cache upload");
        return cache;
    }

  private:
    // 提取单帧 descriptor 并以 D2D 复制转入独立缓存，后续不再重复 TensorRT 推理。
    std::unique_ptr<FeatureCache> cacheFrame(const AiditeFcgfPointCloud &input, std::int64_t matchingLimit,
                                             std::uint64_t matchingSeed)
    {
        validatePointCloud(input, "Reference");
        auto sampled = samplePointCloud(input, config_.max_points_per_cloud, 0x735A2C49ULL);
        auto matching = samplePointCloud(sampled.cloud, matchingLimit, matchingSeed);
        const auto inference = infer(sampled.cloud);
        const auto &mapping = inference.rawToVoxel[0];
        const auto voxelCount =
            mapping.empty() ? 0 : static_cast<std::int64_t>(*std::max_element(mapping.begin(), mapping.end())) + 1;
        if (voxelCount <= 0 || voxelCount > inference.voxelCount)
        {
            throw EngineFailure("Invalid cached FCGF voxel mapping");
        }

        auto result = std::make_unique<FeatureCache>();
        result->storage.assign(sampled.cloud.xyz,
                               sampled.cloud.xyz + static_cast<std::size_t>(sampled.cloud.point_count) * 3U);
        result->selectedRawIndices = std::move(matching.selectedRawIndices);
        result->rawToVoxel = mapping;
        result->voxelCount = voxelCount;
        const auto bytes = static_cast<std::size_t>(voxelCount) * static_cast<std::size_t>(descriptorChannels_) *
                           sizeof(std::uint16_t);
        result->descriptors.reserve(bytes);
        // 使用 D2D 复制把 descriptor 从流水线临时输出转移到跨调用缓存。
        checkCuda(
            cudaMemcpyAsync(result->descriptors.data(), descriptors_.data(), bytes, cudaMemcpyDeviceToDevice, stream_),
            "copy cached FCGF descriptors");
        checkCuda(cudaStreamSynchronize(stream_), "synchronize cached FCGF descriptors");
        return result;
    }

    // 拼接两个已缓存 descriptor，在 GPU 上互近邻匹配，再用少量对应点执行 FGR。
    void registerFeatureCaches(const FeatureCache &current, const FeatureCache &reference, AiditeFcgfPose *pose)
    {
        if (current.storage.empty() || current.rawToVoxel.empty() || current.voxelCount <= 0 ||
            reference.storage.empty() || reference.rawToVoxel.empty() || reference.voxelCount <= 0)
        {
            throw std::invalid_argument("FCGF feature cache is empty");
        }
        // 拼接后参考帧 descriptor 行号需增加当前帧体素数偏移。
        adjustedReferenceMapping_.resize(reference.rawToVoxel.size());
        for (std::size_t index = 0; index < reference.rawToVoxel.size(); ++index)
        {
            adjustedReferenceMapping_[index] =
                reference.rawToVoxel[index] + static_cast<std::int32_t>(current.voxelCount);
        }
        const auto currentBytes = static_cast<std::size_t>(current.voxelCount) *
                                  static_cast<std::size_t>(descriptorChannels_) * sizeof(std::uint16_t);
        const auto referenceBytes = static_cast<std::size_t>(reference.voxelCount) *
                                    static_cast<std::size_t>(descriptorChannels_) * sizeof(std::uint16_t);
        // 两侧均通过 D2D 复制进入连续匹配缓冲，不发生 descriptor 的 D2H 搬运。
        combinedDescriptors_.reserve(currentBytes + referenceBytes);
        checkCuda(cudaMemcpyAsync(combinedDescriptors_.data(), current.descriptors.data(), currentBytes,
                                  cudaMemcpyDeviceToDevice, stream_),
                  "copy cached query descriptors");
        checkCuda(cudaMemcpyAsync(static_cast<std::uint8_t *>(combinedDescriptors_.data()) + currentBytes,
                                  reference.descriptors.data(), referenceBytes, cudaMemcpyDeviceToDevice, stream_),
                  "append cached reference descriptors");
        const auto currentSet = aidite::fcgf::DescriptorSet{
            current.rawToVoxel.data(), static_cast<std::int64_t>(current.rawToVoxel.size()),
            current.selectedRawIndices.empty() ? nullptr : current.selectedRawIndices.data(),
            current.selectedRawIndices.empty() ? static_cast<std::int64_t>(current.rawToVoxel.size())
                                               : static_cast<std::int64_t>(current.selectedRawIndices.size())};
        const auto referenceSet = aidite::fcgf::DescriptorSet{
            adjustedReferenceMapping_.data(), static_cast<std::int64_t>(reference.rawToVoxel.size()),
            reference.selectedRawIndices.empty() ? nullptr : reference.selectedRawIndices.data(),
            reference.selectedRawIndices.empty() ? static_cast<std::int64_t>(reference.rawToVoxel.size())
                                                 : static_cast<std::int64_t>(reference.selectedRawIndices.size())};
        std::vector<aidite::fcgf::FeatureMatch> matches;
        std::string matchingError;
        if (!gpuMatcher_.match(combinedDescriptors_.data(), descriptorChannels_, currentSet, referenceSet, config_,
                               stream_, &matches, &matchingError))
        {
            throw CudaFailure(matchingError.empty() ? "GPU descriptor matching failed" : matchingError);
        }
        if (static_cast<std::int64_t>(matches.size()) < config_.min_correspondence_count)
        {
            throw RegistrationFailure("Too few feature correspondences: " + std::to_string(matches.size()));
        }
        // 只在匹配完成后物化被 FGR 使用的小型点坐标集合。
        const auto currentPoints = materializeCachedPoints(current);
        const auto referencePoints = materializeCachedPoints(reference);
        aidite::fcgf::FgrResult result;
        std::string error;
        if (!aidite::fcgf::estimateTransformFgr(
                currentPoints.data(), static_cast<std::int64_t>(currentPoints.size() / 3U), referencePoints.data(),
                static_cast<std::int64_t>(referencePoints.size() / 3U), matches, config_, &result, &error))
        {
            throw RegistrationFailure(error.empty() ? "FGR pose estimation failed" : error);
        }
        validateGeometricResult(result, config_);
        copyPose(result, pose);
    }

  private:
    // 按缓存中的匹配索引组装紧凑 XYZ，供 CPU FGR 使用。
    std::vector<float> materializeCachedPoints(const FeatureCache &cache) const
    {
        if (cache.selectedRawIndices.empty())
        {
            return cache.storage;
        }
        std::vector<float> result(cache.selectedRawIndices.size() * 3U);
        for (std::size_t index = 0; index < cache.selectedRawIndices.size(); ++index)
        {
            const auto source = static_cast<std::size_t>(cache.selectedRawIndices[index]);
            std::copy_n(cache.storage.data() + source * 3U, 3U, result.data() + index * 3U);
        }
        return result;
    }

    // 在业务点数上限内构造合成点云，预热 TensorRT、插件和 CUDA 内存路径。
    void warmup()
    {
        const auto minimum = minimumVoxels();
        const auto maximum = maximumVoxels();
        // A paired registration samples each cloud independently to this limit.
        // Do not make initialization consume more VRAM than the largest real
        // request merely because the TensorRT engine was built with a wider
        // profile. Saturate before multiplication to avoid int64 overflow.
        const auto totalPointCount =
            config_.max_points_per_cloud > maximum / 2 ? maximum : config_.max_points_per_cloud * 2;
        if (totalPointCount < minimum)
        {
            throw EngineFailure("TensorRT engine minimum voxel count (" + std::to_string(minimum) +
                                ") exceeds the configured two-cloud FCGF limit (" + std::to_string(totalPointCount) +
                                ") derived from max_points_per_cloud");
        }
        if (totalPointCount < 2)
        {
            throw EngineFailure("Engine profile cannot run a two-cloud warmup");
        }
        const auto firstPointCount = totalPointCount / 2;
        const auto secondPointCount = totalPointCount - firstPointCount;
        auto firstPoints = makeWarmupPoints(firstPointCount);
        auto secondPoints = makeWarmupPoints(secondPointCount);
        (void)infer({firstPoints.data(), firstPointCount}, {secondPoints.data(), secondPointCount});
    }

    // 生成互不落入同一体素的规则三维格点，保证预热体素数可预测。
    std::vector<float> makeWarmupPoints(std::int64_t pointCount) const
    {
        const auto side = static_cast<std::int64_t>(std::ceil(std::cbrt(static_cast<double>(pointCount))));
        const float spacing = config_.voxel_size * 2.0F;
        std::vector<float> points(static_cast<std::size_t>(pointCount) * 3U);
        for (std::int64_t point = 0; point < pointCount; ++point)
        {
            const auto offset = static_cast<std::size_t>(point) * 3U;
            points[offset] = static_cast<float>(point % side) * spacing;
            points[offset + 1U] = static_cast<float>((point / side) % side) * spacing;
            points[offset + 2U] = static_cast<float>(point / (side * side)) * spacing;
        }
        return points;
    }

    aidite::fcgf::GpuVoxelizer gpuVoxelizer_;
    std::array<aidite::fcgf::GpuPointSampler, 2> gpuSamplers_;
    std::array<SamplingPlan, 4> samplingPlans_;
    AiditeFcgfConfig config_{};
    std::int32_t descriptorChannels_{};
    std::uint64_t cacheSignature_{};
    std::unique_ptr<aidite::fcgf::InferenceEngine> engine_;
    cudaStream_t stream_{};
    std::mutex mutex_;
    DeviceBuffer descriptors_;
    DeviceBuffer combinedDescriptors_;
    std::vector<std::int32_t> adjustedReferenceMapping_;
    aidite::fcgf::GpuFeatureMatcher gpuMatcher_;
    aidite::fcgf::GpuVladAggregator vladAggregator_;
};

// 在 catch 块内把当前异常类型映射为稳定 C API 状态码。
AiditeFcgfStatus statusForException() noexcept
{
    try
    {
        throw;
    }
    catch (const std::invalid_argument &)
    {
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    catch (const CudaFailure &)
    {
        return AIDITE_FCGF_CUDA_ERROR;
    }
    catch (const EngineFailure &)
    {
        return AIDITE_FCGF_ENGINE_ERROR;
    }
    catch (const RegistrationFailure &)
    {
        return AIDITE_FCGF_REGISTRATION_ERROR;
    }
    catch (...)
    {
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

// 公开调用开始时先写单位位姿，保证失败路径不会留下未初始化输出。
void setIdentityPose(AiditeFcgfPose *pose)
{
    if (pose == nullptr)
    {
        return;
    }
    *pose = {};
    pose->source_to_target[0] = 1.0F;
    pose->source_to_target[5] = 1.0F;
    pose->source_to_target[10] = 1.0F;
    pose->source_to_target[15] = 1.0F;
    pose->geometric_residual = std::numeric_limits<float>::infinity();
}

// 按 row-major 顺序复制 4x4 位姿，并附带有效对应数量。
void copyPose(const aidite::fcgf::FgrResult &result, AiditeFcgfPose *pose)
{
    for (int row = 0; row < 4; ++row)
    {
        for (int column = 0; column < 4; ++column)
        {
            pose->source_to_target[row * 4 + column] = result.sourceToTarget(row, column);
        }
    }
    pose->correspondence_count = result.inlierCount;
    pose->geometric_residual = result.inlierResidual;
}

} // namespace

// C ABI 不透明缓存：记录所属 pipeline，阻止不同 runtime 之间混用 CUDA 资源。
struct AiditeFcgfFeatureCacheImpl
{
    CoarseRegistrationPipeline *owner{};
    std::unique_ptr<FeatureCache> value;
};

// C ABI 不透明句柄，独占一个串行化的配准流水线。
struct AiditeFcgfHandleImpl
{
    // 构造时完成 engine 加载、CUDA stream 创建和预热。
    explicit AiditeFcgfHandleImpl(const AiditeFcgfConfig &config) : pipeline(config)
    {
    }
    CoarseRegistrationPipeline pipeline;
};

namespace aidite::fcgf::persistence
{
CacheFormat cacheFormat(AiditeFcgfHandle handle)
{
    if (!handle)
        throw std::invalid_argument("FCGF runtime is not initialized");
    return handle->pipeline.cacheFormat();
}

void writeFeatureCache(AiditeFcgfHandle handle, AiditeFcgfFeatureCache cache, std::ostream &output)
{
    if (!handle || !cache || cache->owner != &handle->pipeline || !cache->value)
        throw std::invalid_argument("FCGF feature cache does not belong to the runtime");
    handle->pipeline.writeFeatureCache(*cache->value, output);
}

AiditeFcgfFeatureCache readFeatureCache(AiditeFcgfHandle handle, std::istream &input,
                                      std::streampos end, bool restore)
{
    if (!handle)
        throw std::invalid_argument("FCGF runtime is not initialized");
    auto value = handle->pipeline.readFeatureCache(input, end, restore);
    if (!value)
        return nullptr;
    auto cache = std::make_unique<AiditeFcgfFeatureCacheImpl>();
    cache->owner = &handle->pipeline;
    cache->value = std::move(value);
    return cache.release();
}
} // namespace aidite::fcgf::persistence

// 返回头文件内定义的默认配置值。
extern "C" AiditeFcgfConfig aidite_fcgf_default_config(void)
{
    return AiditeFcgfConfig{};
}

// 创建 FCGF runtime；所有异常在 ABI 边界转换为状态码与错误文本。
extern "C" AiditeFcgfStatus aidite_fcgf_create(const AiditeFcgfConfig *config, AiditeFcgfHandle *handle,
                                               char *errorMessage, std::size_t errorMessageCapacity)
{
    if (handle != nullptr)
    {
        *handle = nullptr;
    }
    if (config == nullptr || handle == nullptr)
    {
        writeError(errorMessage, errorMessageCapacity, "config and handle must be non-null");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    try
    {
        *handle = new AiditeFcgfHandleImpl(*config);
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        writeError(errorMessage, errorMessageCapacity, "Unknown error while creating FCGF runtime");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

// 销毁 runtime；调用前必须先释放由该句柄创建的全部特征缓存。
extern "C" void aidite_fcgf_destroy(AiditeFcgfHandle handle)
{
    delete handle;
}

// 提取并持久化参考帧 GPU 特征，供跟踪、约束和重定位候选重复使用。
extern "C" AiditeFcgfStatus aidite_fcgf_cache_reference(AiditeFcgfHandle handle, const AiditeFcgfPointCloud *reference,
                                                        AiditeFcgfFeatureCache *cache, char *errorMessage,
                                                        std::size_t errorMessageCapacity)
{
    if (cache != nullptr)
    {
        *cache = nullptr;
    }
    if (handle == nullptr || reference == nullptr || cache == nullptr)
    {
        writeError(errorMessage, errorMessageCapacity, "handle, reference and cache must be non-null");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    try
    {
        auto result = std::make_unique<AiditeFcgfFeatureCacheImpl>();
        result->owner = &handle->pipeline;
        result->value = handle->pipeline.cacheReference(*reference);
        *cache = result.release();
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        writeError(errorMessage, errorMessageCapacity, "Unknown error while caching FCGF reference");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

// 提取并持久化查询帧 GPU 特征，供一次重定位中的多个历史候选共享。
extern "C" AiditeFcgfStatus aidite_fcgf_cache_query(AiditeFcgfHandle handle, const AiditeFcgfPointCloud *query,
                                                    AiditeFcgfFeatureCache *cache, char *errorMessage,
                                                    std::size_t errorMessageCapacity)
{
    if (cache != nullptr)
    {
        *cache = nullptr;
    }
    if (handle == nullptr || query == nullptr || cache == nullptr)
    {
        writeError(errorMessage, errorMessageCapacity, "handle, query and cache must be non-null");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    try
    {
        auto result = std::make_unique<AiditeFcgfFeatureCacheImpl>();
        result->owner = &handle->pipeline;
        result->value = handle->pipeline.cacheQuery(*query);
        *cache = result.release();
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        writeError(errorMessage, errorMessageCapacity, "Unknown error while caching FCGF query");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

static AiditeFcgfStatus registerPairCachedReference(AiditeFcgfHandle handle, const AiditeFcgfPointCloud *current,
                                                    const AiditeFcgfPointCloud *reference,
                                                    AiditeFcgfFeatureCache *referenceCache, AiditeFcgfPose *pose,
                                                    char *errorMessage, std::size_t errorMessageCapacity,
                                                    const AiditeFcgfDevicePointCloud *currentDevice = nullptr,
                                                    const AiditeFcgfDevicePointCloud *referenceDevice = nullptr)
{
    setIdentityPose(pose);
    if (referenceCache != nullptr)
    {
        *referenceCache = nullptr;
    }
    if (handle == nullptr || current == nullptr || reference == nullptr || pose == nullptr)
    {
        writeError(errorMessage, errorMessageCapacity, "handle, point clouds and pose must be non-null");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    std::unique_ptr<AiditeFcgfFeatureCacheImpl> result;
    try
    {
        if (referenceCache)
        {
            result = std::make_unique<AiditeFcgfFeatureCacheImpl>();
            result->owner = &handle->pipeline;
        }
        handle->pipeline.registerPairCachedReference(*current, *reference, result ? &result->value : nullptr, pose,
                                                     currentDevice, referenceDevice);
        if (referenceCache)
            *referenceCache = result.release();
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        if (result && result->value)
        {
            *referenceCache = result.release();
        }
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        if (result && result->value)
        {
            *referenceCache = result.release();
        }
        writeError(errorMessage, errorMessageCapacity, "Unknown error while tracking and caching an FCGF reference");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

extern "C" AiditeFcgfStatus aidite_fcgf_register_pair_cached_reference(
    AiditeFcgfHandle handle, const AiditeFcgfPointCloud *current, const AiditeFcgfPointCloud *reference,
    AiditeFcgfFeatureCache *referenceCache, AiditeFcgfPose *pose, char *error, size_t capacity)
{
    return registerPairCachedReference(handle, current, reference, referenceCache, pose, error, capacity);
}

extern "C" AiditeFcgfStatus aidite_fcgf_register_device_pair_cached_reference(
    AiditeFcgfHandle handle, const AiditeFcgfDevicePointCloud *current, const AiditeFcgfDevicePointCloud *reference,
    AiditeFcgfFeatureCache *referenceCache, AiditeFcgfPose *pose, char *error, size_t capacity)
{
    // Counts drive the same seeded sampling plans; XYZ is gathered from the
    // borrowed Stage A buffers, never extracted/uploaded from PointImage again.
    const AiditeFcgfPointCloud source{nullptr, current ? current->point_count : 0};
    const AiditeFcgfPointCloud target{nullptr, reference ? reference->point_count : 0};
    return registerPairCachedReference(handle, current ? &source : nullptr, reference ? &target : nullptr,
                                       referenceCache, pose, error, capacity, current, reference);
}

// 释放缓存中的设备 descriptor 和主机索引/点坐标。
extern "C" void aidite_fcgf_destroy_feature_cache(AiditeFcgfFeatureCache cache)
{
    delete cache;
}

extern "C" std::int64_t aidite_fcgf_vlad_dimension(AiditeFcgfHandle handle)
{
    return handle == nullptr ? 0 : handle->pipeline.vladDimension();
}

extern "C" AiditeFcgfStatus aidite_fcgf_compute_vlad(AiditeFcgfHandle handle, AiditeFcgfFeatureCache cache,
                                                     float *descriptor, std::int64_t descriptorCapacity,
                                                     char *errorMessage, std::size_t errorMessageCapacity)
{
    if (handle == nullptr || cache == nullptr || descriptor == nullptr || cache->owner != &handle->pipeline ||
        !cache->value)
    {
        writeError(errorMessage, errorMessageCapacity, "handle, cache and descriptor must belong to one runtime");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    try
    {
        handle->pipeline.computeVlad(*cache->value, descriptor, descriptorCapacity);
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        writeError(errorMessage, errorMessageCapacity, "Unknown error during GPU VLAD aggregation");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}

// 直接配准两个 GPU 特征缓存，用于查询帧在多个候选之间复用提取结果。
extern "C" AiditeFcgfStatus aidite_fcgf_register_cached_pair(AiditeFcgfHandle handle, AiditeFcgfFeatureCache queryCache,
                                                             AiditeFcgfFeatureCache referenceCache,
                                                             AiditeFcgfPose *pose, char *errorMessage,
                                                             std::size_t errorMessageCapacity)
{
    setIdentityPose(pose);
    if (handle == nullptr || queryCache == nullptr || referenceCache == nullptr || pose == nullptr ||
        queryCache->owner != &handle->pipeline || referenceCache->owner != &handle->pipeline || !queryCache->value ||
        !referenceCache->value)
    {
        writeError(errorMessage, errorMessageCapacity, "handle and both feature caches must belong to one runtime");
        return AIDITE_FCGF_INVALID_ARGUMENT;
    }
    try
    {
        handle->pipeline.registerCachedPair(*queryCache->value, *referenceCache->value, pose);
        writeError(errorMessage, errorMessageCapacity, "");
        return AIDITE_FCGF_SUCCESS;
    }
    catch (const std::exception &error)
    {
        writeError(errorMessage, errorMessageCapacity, error.what());
        return statusForException();
    }
    catch (...)
    {
        writeError(errorMessage, errorMessageCapacity, "Unknown error during cached-pair registration");
        return AIDITE_FCGF_INTERNAL_ERROR;
    }
}
