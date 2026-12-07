#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <filesystem>
#include <mutex>
#include <numeric>

#ifdef AIDITE_TRACKING_V3_WITH_FCGF
#include "aidite_fcgf/api.h"
#include <cuda_runtime_api.h>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif
#endif

namespace aidite::slam::tracking_v3 {

namespace {
std::atomic<unsigned> activeRecoveries{0};

#ifdef AIDITE_TRACKING_V3_WITH_FCGF
std::filesystem::path currentModuleDirectory()
{
#ifdef _WIN32
    HMODULE mod = nullptr;
    if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(&activeRecoveries), &mod) &&
        mod != nullptr) {
        wchar_t buf[MAX_PATH * 4]{};
        const DWORD len = GetModuleFileNameW(mod, buf, static_cast<DWORD>(std::size(buf)));
        if (len > 0 && len < std::size(buf)) {
            return std::filesystem::path(buf).parent_path();
        }
    }
#endif
    return {};
}

// 解析 FCGF 模型目录：优先支持相对于当前工作目录或 DLL 所在目录的相对路径（如 "model"），找不到再回退默认编译期路径.
std::string resolveFcgfModelDirectory(const std::string& requested)
{
    namespace fs = std::filesystem;
    std::error_code ec;
    const auto rel = requested.empty() ? fs::u8path("model") : fs::u8path(requested);
    if (rel.is_absolute()) {
        return fs::is_directory(rel, ec) ? rel.u8string() : requested;
    }
    const auto modDir = currentModuleDirectory();
    if (!modDir.empty() && fs::is_directory(modDir / rel, ec)) {
        return (modDir / rel).u8string();
    }
    if (fs::is_directory(fs::current_path(ec) / rel, ec)) {
        return (fs::current_path(ec) / rel).u8string();
    }
    if (requested.empty() || requested == "model") {
        return AIDITE_FCGF_DEFAULT_MODEL_DIR;
    }
    return requested;
}
#endif
} // namespace

FcgfRecoveryActivity::FcgfRecoveryActivity() noexcept { ++activeRecoveries; }
FcgfRecoveryActivity::~FcgfRecoveryActivity() { --activeRecoveries; }
bool FcgfRecoveryActivity::active() noexcept { return activeRecoveries.load() != 0; }

class FcgfDescriptorIndex::Impl {
public:
    explicit Impl(const FcgfOptions& requested) : options(requested)
    {
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
        if (cudaGetDevice(&device) != cudaSuccess) {
            error = "Could not identify the CUDA device for FCGF";
            return;
        }
        const std::string directory = resolveFcgfModelDirectory(options.modelDirectory);
        const std::string codebook = options.codebookPath.empty()
            ? (std::filesystem::u8path(directory) / "fcgf_vlad_codebook.bin").u8string()
            : options.codebookPath;
        AiditeFcgfConfig config = aidite_fcgf_default_config();
        config.engine_path = directory.c_str();
        config.vlad_codebook_path = codebook.c_str();
        config.voxel_size = options.voxelSizeMm;
        config.min_correspondence_count = options.minCorrespondences;
        config.geometric_inlier_distance = options.geometricInlierDistanceMm;
        config.high_priority_stream = options.preferHighPriority;
        char message[512]{};
        AiditeFcgfHandle raw = nullptr;
        if (aidite_fcgf_create(&config, &raw, message, sizeof(message)) != AIDITE_FCGF_SUCCESS) {
            error = message;
            return;
        }
        handle.reset(raw);
        dimension = aidite_fcgf_vlad_dimension(handle.get());
        if (dimension <= 0) {
            error = "FCGF codebook produced no VLAD dimensions";
            handle.reset();
        }
#else
        error = "FCGF support was not compiled";
#endif
    }

    FcgfOptions options;
    std::string error;
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    using Cache = std::unique_ptr<AiditeFcgfFeatureCacheImpl, decltype(&aidite_fcgf_destroy_feature_cache)>;
    // CUDA's current device is per thread; the worker may use a different default.
    struct UseDevice {
        int previous = -1;
        bool ok = false;
        explicit UseDevice(int device) noexcept
        {
            ok = cudaGetDevice(&previous) == cudaSuccess &&
                (previous == device || cudaSetDevice(device) == cudaSuccess);
        }
        ~UseDevice()
        {
            if (ok) cudaSetDevice(previous);
        }
    };
    struct Features {
        Cache cache{nullptr, aidite_fcgf_destroy_feature_cache};
        std::vector<float> vlad;
    };
    struct Entry {
        int id;
        Eigen::Matrix4f pose;
        Features features;
    };

    Features extract(const float* xyz, std::size_t count, bool reference)
    {
        Features features;
        char message[512]{};
        const AiditeFcgfPointCloud cloud{xyz, static_cast<int64_t>(count)};
        AiditeFcgfFeatureCache raw = nullptr;
        const auto cacheCloud = reference ? aidite_fcgf_cache_reference : aidite_fcgf_cache_query;
        const auto status = cacheCloud(handle.get(), &cloud, &raw, message, sizeof(message));
        features.cache.reset(raw);
        if (status == AIDITE_FCGF_SUCCESS) {
            features.vlad.resize(static_cast<std::size_t>(dimension));
            if (aidite_fcgf_compute_vlad(handle.get(), raw, features.vlad.data(),
                                        dimension, message, sizeof(message)) == AIDITE_FCGF_SUCCESS) {
                return features;
            }
        }
        error = message;
        return {};
    }

    std::unique_ptr<AiditeFcgfHandleImpl, decltype(&aidite_fcgf_destroy)>
        handle{nullptr, aidite_fcgf_destroy};
    int device = -1;
    int64_t dimension = 0;
    std::deque<Entry> entries;
#endif
};

FcgfDescriptorIndex::FcgfDescriptorIndex(const FcgfOptions& options)
    : impl_(std::make_unique<Impl>(options))
{
}

FcgfDescriptorIndex::~FcgfDescriptorIndex()
{
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    if (available()) {
        const Impl::UseDevice device(impl_->device);
        impl_.reset();
    }
#endif
}

bool FcgfDescriptorIndex::available() const noexcept
{
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    return static_cast<bool>(impl_->handle);
#else
    return false;
#endif
}

const std::string& FcgfDescriptorIndex::error() const noexcept
{
    return impl_->error;
}

bool FcgfDescriptorIndex::insert(int id, const Eigen::Matrix4f& pose,
                                 const float* xyz, std::size_t count)
{
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    if (!available() || impl_->options.capacity == 0 || xyz == nullptr || count < 3) {
        return false;
    }
    const Impl::UseDevice device(impl_->device);
    if (!device.ok) {
        impl_->error = "Could not select FCGF CUDA device";
        return false;
    }
    impl_->error.clear();
    auto features = impl_->extract(xyz, count, true);
    if (!features.cache) {
        return false;
    }
    if (impl_->entries.size() >= impl_->options.capacity) {
        impl_->entries.pop_front();
    }
    impl_->entries.push_back({id, pose, std::move(features)});
    return true;
#else
    return false;
#endif
}

std::vector<FcgfMatch> FcgfDescriptorIndex::query(const float* xyz, std::size_t count,
                                                 int maxReferenceId, bool diverse,
                                                 std::vector<FcgfRecall>* recall,
                                                 std::size_t candidateLimit,
                                                 int minIdSeparation)
{
    std::vector<FcgfMatch> matches;
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    if (!available() || xyz == nullptr || count < 3 ||
        std::none_of(impl_->entries.begin(), impl_->entries.end(),
                     [=](const auto& entry) { return entry.id <= maxReferenceId; })) {
        return matches;
    }
    const Impl::UseDevice device(impl_->device);
    if (!device.ok) {
        impl_->error = "Could not select FCGF CUDA device";
        return matches;
    }
    impl_->error.clear();
    auto query = impl_->extract(xyz, count, false);
    if (!query.cache) {
        return matches;
    }
    using RankedEntry = std::pair<float, const Impl::Entry*>;
    std::vector<RankedEntry> ranked;
    for (const auto& entry : impl_->entries) {
        if (entry.id <= maxReferenceId) {
            ranked.emplace_back(std::inner_product(query.vlad.begin(), query.vlad.end(),
                                                   entry.features.vlad.begin(), 0.0F), &entry);
        }
    }
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });
    std::vector<const Impl::Entry*> selected;
    const auto limit = candidateLimit == 0 ? impl_->options.maxCandidates : candidateLimit;
    for (const auto& [similarity, entry] : ranked) {
        if (selected.size() >= limit) {
            break;
        }
        const int effectiveMinSep = minIdSeparation > 0 ? minIdSeparation : (diverse ? 5 : 0);
        const bool repeated = (diverse || effectiveMinSep > 0) &&
            std::any_of(selected.begin(), selected.end(), [&](const auto* other) {
                if (effectiveMinSep > 0 && std::abs(entry->id - other->id) < effectiveMinSep) {
                    return true;
                }
                if (!diverse) {
                    return false;
                }
                const float translation = (entry->pose.col(3) - other->pose.col(3)).norm();
                const float trace = (entry->pose.topLeftCorner<3, 3>().transpose() *
                                     other->pose.topLeftCorner<3, 3>()).trace();
                return translation < 2.0F && trace > 2.992389F;
            });
        if (repeated) {
            continue;
        }
        selected.push_back(entry);
        if (recall) recall->push_back({entry->id, similarity});
        char message[512]{};
        AiditeFcgfPose pose{};
        const auto status = aidite_fcgf_register_cached_pair(impl_->handle.get(), query.cache.get(),
            entry->features.cache.get(), &pose, message, sizeof(message));
        if (status != AIDITE_FCGF_SUCCESS) {
            impl_->error = message;
            continue;
        }
        using RowMajorPose = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;
        const Eigen::Matrix4f transform = Eigen::Map<const RowMajorPose>(pose.source_to_target);
        if (transform.allFinite() && std::isfinite(pose.geometric_residual)) {
            matches.push_back({entry->id, selected.size(), similarity, entry->pose, transform,
                               static_cast<int>(pose.correspondence_count), pose.geometric_residual});
        }
    }
#endif
    return matches;
}

class FcgfPairRegistrator::Impl {
public:
    explicit Impl(const FcgfPairOptions& requested) : options(requested)
    {
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
        if (cudaGetDevice(&device) != cudaSuccess) {
            error = "Could not identify CUDA device for FcgfPairRegistrator";
            return;
        }
        const std::string directory = resolveFcgfModelDirectory(options.modelDirectory);
        AiditeFcgfConfig config = aidite_fcgf_default_config();
        config.engine_path = directory.c_str();
        config.vlad_codebook_path = nullptr;
        config.voxel_size = options.voxelSizeMm;
        config.similarity_threshold = options.similarityThreshold;
        config.fgr_iterations = options.fgrIterations;
        config.fgr_initial_mu = options.fgrInitialMu;
        config.fgr_final_mu = options.fgrFinalMu;
        config.geometric_inlier_distance = options.geometricInlierDistanceMm;
        config.max_points_per_cloud = options.maxPointsPerCloud;
        config.max_current_frame_points_for_matching = options.maxCurrentPointsForMatching;
        config.max_reference_frame_points_for_matching = options.maxReferencePointsForMatching;
        config.min_correspondence_count = options.minCorrespondences;
        config.high_priority_stream = options.preferHighPriority ? 1 : 0;
        char message[512]{};
        AiditeFcgfHandle raw = nullptr;
        if (aidite_fcgf_create(&config, &raw, message, sizeof(message)) != AIDITE_FCGF_SUCCESS) {
            error = message;
            return;
        }
        handle.reset(raw);
#else
        error = "FCGF support was not compiled";
#endif
    }

    static std::uint64_t quickFingerprint(int refId, const float* xyz, std::size_t count) noexcept
    {
        std::uint64_t h = 14695981039346656037ULL ^ static_cast<std::uint64_t>(refId + 1);
        h = (h ^ static_cast<std::uint64_t>(count)) * 1099511628211ULL;
        if (xyz != nullptr && count > 0U) {
            const std::size_t step = std::max<std::size_t>(1U, count / 16U);
            for (std::size_t i = 0; i < count; i += step) {
                for (int c = 0; c < 3; ++c) {
                    std::uint32_t bits = 0U;
                    std::memcpy(&bits, &xyz[i * 3U + c], sizeof(bits));
                    h = (h ^ bits) * 1099511628211ULL;
                }
            }
        }
        return h;
    }

    FcgfPairOptions options;
    std::string error;
    std::mutex mutex;
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    using Cache = std::unique_ptr<AiditeFcgfFeatureCacheImpl, decltype(&aidite_fcgf_destroy_feature_cache)>;
    std::unique_ptr<AiditeFcgfHandleImpl, decltype(&aidite_fcgf_destroy)>
        handle{nullptr, aidite_fcgf_destroy};
    int device = -1;
    std::uint64_t cachedRefFingerprint = 0;
    Cache cachedRefFeatures{nullptr, aidite_fcgf_destroy_feature_cache};
#endif
};

FcgfPairRegistrator::FcgfPairRegistrator(const FcgfPairOptions& options)
    : impl_(std::make_unique<Impl>(options))
{
}

FcgfPairRegistrator::~FcgfPairRegistrator() = default;

bool FcgfPairRegistrator::available() const noexcept
{
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    return impl_->handle != nullptr;
#else
    return false;
#endif
}

const std::string& FcgfPairRegistrator::error() const noexcept
{
    return impl_->error;
}

FcgfPairMatchResult FcgfPairRegistrator::align(
    int referenceFrameId,
    const float* referenceXyz,
    std::size_t referenceCount,
    const float* queryXyz,
    std::size_t queryCount)
{
    const auto t0 = std::chrono::steady_clock::now();
    FcgfPairMatchResult result;
#ifdef AIDITE_TRACKING_V3_WITH_FCGF
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (!impl_->handle) {
        result.error = impl_->error.empty() ? "FCGF handle unavailable" : impl_->error;
        return result;
    }
    if (referenceXyz == nullptr || referenceCount < 3U || queryXyz == nullptr || queryCount < 3U) {
        result.error = "FCGF pair requires at least 3 valid points per cloud";
        return result;
    }
    int previous = -1;
    const bool restore = cudaGetDevice(&previous) == cudaSuccess &&
        previous != impl_->device && cudaSetDevice(impl_->device) == cudaSuccess;
    struct DeviceGuard {
        bool restore = false;
        int prev = -1;
        ~DeviceGuard()
        {
            if (restore && prev >= 0) cudaSetDevice(prev);
        }
    } guard{restore, previous};

    char message[512]{};
    AiditeFcgfPose pose{};
    const std::uint64_t refFp = Impl::quickFingerprint(referenceFrameId, referenceXyz, referenceCount);
    AiditeFcgfStatus status = AIDITE_FCGF_INTERNAL_ERROR;
    if (impl_->cachedRefFeatures != nullptr && impl_->cachedRefFingerprint == refFp) {
        const AiditeFcgfPointCloud queryCloud{queryXyz, static_cast<int64_t>(queryCount)};
        AiditeFcgfFeatureCache rawQuery = nullptr;
        status = aidite_fcgf_cache_query(
            impl_->handle.get(), &queryCloud, &rawQuery, message, sizeof(message));
        Impl::Cache queryGuard(rawQuery, aidite_fcgf_destroy_feature_cache);
        if (status == AIDITE_FCGF_SUCCESS && queryGuard != nullptr) {
            status = aidite_fcgf_register_cached_pair(
                impl_->handle.get(), queryGuard.get(), impl_->cachedRefFeatures.get(),
                &pose, message, sizeof(message));
        }
    } else {
        const AiditeFcgfPointCloud queryCloud{queryXyz, static_cast<int64_t>(queryCount)};
        const AiditeFcgfPointCloud refCloud{referenceXyz, static_cast<int64_t>(referenceCount)};
        AiditeFcgfFeatureCache rawRef = nullptr;
        status = aidite_fcgf_register_pair_cached_reference(
            impl_->handle.get(), &queryCloud, &refCloud, &rawRef,
            &pose, message, sizeof(message));
        if (rawRef != nullptr) {
            impl_->cachedRefFeatures.reset(rawRef);
            impl_->cachedRefFingerprint = refFp;
        }
    }

    result.correspondences = static_cast<int>(pose.correspondence_count);
    result.residualMm = pose.geometric_residual;
    result.alignSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (status != AIDITE_FCGF_SUCCESS) {
        result.error = message;
        return result;
    }
    using RowMajorPose = Eigen::Matrix<float, 4, 4, Eigen::RowMajor>;
    const Eigen::Matrix4f transform = Eigen::Map<const RowMajorPose>(pose.source_to_target);
    if (!transform.allFinite() || !std::isfinite(pose.geometric_residual)) {
        result.error = "FCGF pair produced non-finite transform";
        return result;
    }
    result.ok = true;
    result.targetFromQuery = transform;
#else
    (void)referenceFrameId;
    (void)referenceXyz;
    (void)referenceCount;
    (void)queryXyz;
    (void)queryCount;
    result.error = "FCGF support was not compiled";
#endif
    return result;
}

} // namespace aidite::slam::tracking_v3
