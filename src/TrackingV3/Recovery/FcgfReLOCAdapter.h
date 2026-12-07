#pragma once

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace aidite::slam::tracking_v3 {

class PointCloudSurfaceMap;

class FcgfReLOCAdapter final : public ReLOCAdapter {
public:
    FcgfReLOCAdapter(const FcgfOptions& options, PointCloudSurfaceMap& map,
                     const SurfacePoseValidatorOptions& validatorOptions,
                     ReLOCAdapter& legacy);
    ~FcgfReLOCAdapter() override;

    bool available() const noexcept override;
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override;
    void onFrameCommitted(const AcceptedFrameRecord& record) override;
    void setCancelled(bool cancelled) noexcept;

private:
    struct Pending {
        int frameId;
        int anchorFrameId;
        Eigen::Matrix4f pose;
        SurfaceFrame frame;
    };
    struct Refined {
        ReLOCCandidate candidate;
        AlignmentResult alignment;
    };
    struct RefinementCounts {
        int mapSupported = 0;
        int pointToPlane = 0;
        int validatorRejected = 0;
        TrackingRiskReason lastReason = TrackingRiskReason::None;
    };

    struct PendingReference {
        int frameId = -1;
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        SurfaceFrame frame;
    };

    void runIndexWorker();
    void flushPendingInserts();
    std::optional<Refined> refine(PointCloudSurfaceMap& map, const ReLOCRequest& request,
                                 const Eigen::Matrix4f& seed, RefinementCounts& counts);
    std::optional<Eigen::Matrix4f> predictFromAdjacentFrame(const ReLOCRequest& request,
                                                           const Pending& previous);

    ReLOCAdapter& legacy_;
    PointCloudSurfaceMap& map_;
    FcgfDescriptorIndex index_;
    PriorPoseFineAligner aligner_;
    SurfacePoseValidator validator_;
    const bool fcgfAvailable_;
    std::atomic<bool> cancelled_{false};
    // 暂存上一帧通过精配的互异候选盆地（最多 3 个），由下一帧通过短步预测 + 独立粗配唯一裁决
    std::vector<Pending> pending_;
    std::optional<Eigen::Matrix4f> lastScheduledPose_;
    std::size_t indexedCount_ = 0;
    std::mutex indexMutex_;
    std::condition_variable indexCv_;
    std::deque<PendingReference> insertQueue_;
    bool workerBusy_ = false;
    bool stoppingWorker_ = false;
    std::thread indexWorker_;
};

} // namespace aidite::slam::tracking_v3
