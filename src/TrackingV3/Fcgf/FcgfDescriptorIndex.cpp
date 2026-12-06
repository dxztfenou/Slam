#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <filesystem>
#include <numeric>

#ifdef AIDITE_TRACKING_V3_WITH_FCGF
#include "aidite_fcgf/api.h"
#include <cuda_runtime_api.h>
#endif

namespace aidite::slam::tracking_v3 {

namespace {
std::atomic<unsigned> activeRecoveries{0};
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
        const std::string directory = options.modelDirectory.empty()
            ? AIDITE_FCGF_DEFAULT_MODEL_DIR : options.modelDirectory;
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
                                                 std::size_t candidateLimit)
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
        const bool repeated = diverse && std::any_of(selected.begin(), selected.end(), [&](const auto* other) {
            const float translation = (entry->pose.col(3) - other->pose.col(3)).norm();
            const float trace = (entry->pose.topLeftCorner<3, 3>().transpose() *
                                 other->pose.topLeftCorner<3, 3>()).trace();
            return std::abs(entry->id - other->id) < 5 || (translation < 2.0F && trace > 2.992389F);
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

} // namespace aidite::slam::tracking_v3
