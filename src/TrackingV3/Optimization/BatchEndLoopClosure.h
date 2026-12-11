#pragma once

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/SurfaceMapTypes.h"

#include <Eigen/Core>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {

// 批末子图回环闭环配置参数
struct BatchEndLoopClosureOptions {
    std::size_t framesPerSubmap = 8;
    double submapVoxelMm = 0.45;
    std::optional<FcgfOptions> fcgfOptions;
    LegacyOctreeTsdfBackendOptions refusionOctreeOptions{};
    bool enableRefusion = true;
    bool fastOnlineGeometry = false;
};

// 单条通过独立验边准入的子图回环边摘要
struct BatchEndLoopEdgeSummary {
    int anchorSubmapId = -1;
    int currentSubmapId = -1;
    int anchorFrameId = -1;
    int currentFrameId = -1;
    uint64_t anchorCommitOrdinal = 0;
    uint64_t currentCommitOrdinal = 0;
    Eigen::Vector3f anchorCentroidFrame = Eigen::Vector3f::Zero();
    Eigen::Vector3f currentCentroidFrame = Eigen::Vector3f::Zero();
    std::string seedSource;
    double holdoutForwardP95Mm = 0.0;
    double holdoutReverseP95Mm = 0.0;
    int observableDof = 0;
    double preSurfaceErrorMm = 0.0;
    double postSurfaceErrorMm = 0.0;
    double preRotationErrorDeg = 0.0;
    double postRotationErrorDeg = 0.0;
};

// 批末子图回环优化与 TSDF 重融结果
struct BatchEndLoopClosureResult {
    bool executed = false;
    bool optimized = false;
    bool refusionSucceeded = false;
    std::string statusReason;

    std::size_t inputFrames = 0;
    std::size_t submapCount = 0;
    std::size_t eligibleSubmapCount = 0;

    std::size_t baselineCandidates = 0;
    std::size_t baselineAccepted = 0;
    std::size_t baselineAdmitted = 0;

    bool fcgfAvailable = false;
    std::size_t fcgfProposals = 0;
    std::size_t fcgfAccepted = 0;
    std::size_t fcgfAdmitted = 0;

    std::size_t mergedAdmittedEdges = 0;
    int maxLoopFrameGap = 0;

    double preLoopSurfaceErrorMaxMm = 0.0;
    double postLoopSurfaceErrorMaxMm = 0.0;
    double preLoopRotationErrorMaxDeg = 0.0;
    double postLoopRotationErrorMaxDeg = 0.0;

    double maxPoseTranslationDeltaMm = 0.0;
    double maxPoseRotationDeltaDeg = 0.0;
    double avgPoseTranslationDeltaMm = 0.0;

    int fusedFrames = 0;
    int skippedNoValidFrames = 0;
    int skippedOtherFrames = 0;

    double submapSeconds = 0.0;
    double verifySeconds = 0.0;
    double solveSeconds = 0.0;
    double refusionSeconds = 0.0;

    std::vector<BatchEndLoopEdgeSummary> admittedEdges;
    std::vector<std::pair<uint64_t, Eigen::Matrix4f>> optimizedPoses;
    std::optional<SurfaceMapMeshResult> refusedMesh;
};

// 对已提交帧序列执行：子图封存 -> 基线/FCGF 双路召回 -> 奇帧留出独立验边 ->
// 6-DoF SE(3) 稀疏位姿图优化 -> 校验门控 -> TSDF 重融并提取闭合网格。
BatchEndLoopClosureResult runBatchEndLoopClosure(
    const std::vector<AcceptedFrameRecord>& committedRecords,
    const BatchEndLoopClosureOptions& options);

// Rebuild using the explicitly listed pose ordinals in result.optimizedPoses.
void refusionFromCommittedPoses(const std::vector<AcceptedFrameRecord>& committedRecords,
                              const LegacyOctreeTsdfBackendOptions& options,
                              BatchEndLoopClosureResult& result);

struct OnlineRevisitWindow {
    std::size_t submapIndex = 0;
    uint64_t sealOrdinal = 0;
    int sealFrame = -1;
    std::chrono::steady_clock::time_point submitted{};
    int postRelocBeforeSource = -1;
    bool driftProbe = false;
    std::size_t skippedWindows = 0;
    std::vector<BatchEndLoopEdgeSummary> edges;
    bool corroboratedUrgentCorrection = false;
};

struct OnlineRevisitIngest {
    bool appended = false;
    bool recoveryWindowQueued = false;
};

// A session-scoped processing state. Ingest and solve on the same background
// worker. Camera geometry and odometry stay in tracking coordinates; published
// poses initialize the online solve and can be replaced after a version switch.
class IncrementalLoopClosureWorker final {
public:
    explicit IncrementalLoopClosureWorker(BatchEndLoopClosureOptions options);
    ~IncrementalLoopClosureWorker();

    // Reports whether a valid record joined the pose graph. Sealing does not
    // perform recall or verification, so the caller can first catch up to the live tail.
    OnlineRevisitIngest ingest(const AcceptedFrameRecord& record, const Eigen::Matrix4f& publishedPose,
        std::chrono::steady_clock::time_point submitted = {},
        bool beginRecoveryWindow = false, int postRelocBeforeSource = -1);
    bool hasPendingVerification() const noexcept;
    std::optional<OnlineRevisitWindow> verifyPending(bool driftProbe = false, std::size_t detectQueued = 0);
    BatchEndLoopClosureResult solve() const;
    void updatePoses(const std::vector<std::pair<uint64_t, Eigen::Matrix4f>>& poses);
    std::size_t sealedSubmapCount() const noexcept;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace aidite::slam::tracking_v3
