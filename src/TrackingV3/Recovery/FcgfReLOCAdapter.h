#pragma once

#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"

#include <atomic>
#include <future>
#include <optional>
#include <vector>

namespace aidite::slam::tracking_v3 {

class PointCloudSurfaceMap;

class FcgfReLOCAdapter final : public ReLOCAdapter {
public:
    FcgfReLOCAdapter(const FcgfOptions& options, PointCloudSurfaceMap& map,
                     const SurfacePoseValidatorOptions& validatorOptions,
                     ReLOCAdapter& legacy);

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

    void finishReference();
    void startReferenceAsync(int frameId, const Eigen::Matrix4f& pose, SurfaceFrame frame);
    void flushDeferredReferenceSync();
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
    std::optional<Eigen::Matrix4f> lastIndexedPose_;
    std::size_t indexedCount_ = 0;
    int queuedId_ = -1;
    Eigen::Matrix4f queuedPose_ = Eigen::Matrix4f::Identity();
    std::optional<PendingReference> deferredRef_;
    // Destroy/join the async job before the index or retained frame is released.
    std::future<bool> inFlight_;
};

} // namespace aidite::slam::tracking_v3
