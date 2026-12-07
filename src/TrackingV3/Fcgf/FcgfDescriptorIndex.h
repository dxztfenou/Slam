#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct FcgfOptions {
    std::string modelDirectory;
    std::string codebookPath;
    float voxelSizeMm = 0.05F;
    float geometricInlierDistanceMm = 0.5F;
    int minCorrespondences = 30;
    std::size_t capacity = 1000;
    std::size_t maxCandidates = 5;
    bool preferHighPriority = false;
};

// The online worker yields new FCGF work while a foreground recovery is active.
class FcgfRecoveryActivity final {
public:
    FcgfRecoveryActivity() noexcept;
    ~FcgfRecoveryActivity();
    FcgfRecoveryActivity(const FcgfRecoveryActivity&) = delete;
    FcgfRecoveryActivity& operator=(const FcgfRecoveryActivity&) = delete;
    static bool active() noexcept;
};

struct FcgfMatch {
    int id = -1;
    std::size_t rank = 0;
    float similarity = 0.0F;
    Eigen::Matrix4f referencePose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f targetFromQuery = Eigen::Matrix4f::Identity();
    int correspondences = 0;
    float residualMm = 0.0F;
};

struct FcgfRecall {
    int id = -1;
    float similarity = 0.0F;
};

// A single owner serializes GPU work. Use a separate index for each sequence
// or input domain so recovery frames and submap fit observations never mix.
class FcgfDescriptorIndex {
public:
    explicit FcgfDescriptorIndex(const FcgfOptions& options);
    ~FcgfDescriptorIndex();

    bool available() const noexcept;
    const std::string& error() const noexcept;
    bool insert(int id, const Eigen::Matrix4f& pose, const float* xyz, std::size_t count);
    // maxReferenceId excludes temporally adjacent submaps before ranking.
    // diverse applies the recovery keyframe spacing rule, not the submap rule.
    std::vector<FcgfMatch> query(const float* xyz, std::size_t count,
                                 int maxReferenceId, bool diverse,
                                 std::vector<FcgfRecall>* recall = nullptr,
                                 std::size_t candidateLimit = 0,
                                 int minIdSeparation = 0);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

struct FcgfPairOptions {
    std::string modelDirectory;
    float voxelSizeMm = 0.05F;
    float similarityThreshold = 0.20F;
    int fgrIterations = 20;
    float fgrInitialMu = 1.0F;
    float fgrFinalMu = 0.0025F;
    float geometricInlierDistanceMm = 0.25F;
    int maxPointsPerCloud = 20000;
    int maxCurrentPointsForMatching = 2000;
    int maxReferencePointsForMatching = 10000;
    int minCorrespondences = 40;
    bool preferHighPriority = true;
};

struct FcgfPairMatchResult {
    bool ok = false;
    Eigen::Matrix4f targetFromQuery = Eigen::Matrix4f::Identity();
    int correspondences = 0;
    float residualMm = 0.0F;
    double alignSeconds = 0.0;
    std::string error;
};

// 面向前端双帧实时配准的 GPU FCGF+FGR 封装（支持按参考点云指纹复用 GPU 特征缓存）。
class FcgfPairRegistrator {
public:
    explicit FcgfPairRegistrator(const FcgfPairOptions& options);
    ~FcgfPairRegistrator();

    FcgfPairRegistrator(const FcgfPairRegistrator&) = delete;
    FcgfPairRegistrator& operator=(const FcgfPairRegistrator&) = delete;

    bool available() const noexcept;
    const std::string& error() const noexcept;
    FcgfPairMatchResult align(int referenceFrameId,
                              const float* referenceXyz,
                              std::size_t referenceCount,
                              const float* queryXyz,
                              std::size_t queryCount);

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
