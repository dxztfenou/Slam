#pragma once

#include "TrackingV3/Optimization/OptimizationTypes.h"
#include "TrackingV3/TrackingResult.h"

#include <cstddef>
#include <deque>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct AcceptedFrameRecord;
struct FrozenPoseGraph;

struct OptimizationSchedulerTiming {
    double snapshotSeconds = 0.0;
    double graphFactsSeconds = 0.0;
    double liveDetectSeconds = 0.0;
    double liveVerifySeconds = 0.0;
    double deferredSeconds = 0.0;
    double requestSeconds = 0.0;
    std::size_t liveCandidates = 0U;
    std::size_t deferredCandidates = 0U;
};

class OptimizationScheduler {
public:
    explicit OptimizationScheduler(std::size_t maxQueuedSnapshots = 1024U,
                                   std::size_t maxQueuedRequests = 8U);

    OptimizationMode mode() const noexcept;
    TrackingStatusCode setOptimizationMode(OptimizationMode mode) noexcept;
    void setOnlineLoopOwnsContinuous(bool enabled) noexcept;
    void setDeferRoutineRevisits(bool defer) noexcept;
    void materializeDeferredRoutineRevisits();
    std::size_t pendingRoutineRevisits() const noexcept;
    const OptimizationSchedulerTiming& timing() const noexcept;

    TrackingStatusCode notifyFrameAccepted(const TrackingFrameRecord& frame,
                                           const TrackingDecision& decision,
                                           const TrackingMetrics& metrics);
    TrackingStatusCode notifyFrameAccepted(const AcceptedFrameRecord& record,
                                           const TrackingDecision& decision,
                                           const TrackingMetrics& metrics);
    TrackingStatusCode notifyTrackingRisk(const TrackingRiskEvent& event);
    TrackingStatusCode notifyFinishRequested();
    TrackingStatusCode notifyStopRequested();

    TrackingStatusCode publishSnapshot(GraphFrameSnapshot snapshot);
    TrackingStatusCode publishSurfaceRevisitEdgeFact(SurfaceRevisitEdgeFact fact);
    TrackingStatusCode requestOptimization(OptimizationRequestKind kind,
                                           uint64_t targetGeneration = 0U,
                                           bool fullResync = false);
    TrackingResult<OptionalOptimizationRequest> pollRequest();
    TrackingResult<OptionalOptimizationResult> runNextOptimizationCycle();
    TrackingResult<OptionalOptimizationResult> runNextOptimizationCycle(FrozenPoseGraph* frozen);
    TrackingStatusCode markOptimizationStarted(const OptimizationRequest& request);
    TrackingStatusCode markOptimizationFinished(const OptimizationResult& result);

    const std::vector<OptimizationEvent>& events() const noexcept;
    const std::vector<GraphFrameSnapshot>& snapshots() const noexcept;
    const std::vector<SequentialEdgeFact>& sequentialEdges() const noexcept;
    const std::vector<RecoveryObservation>& recoveryObservations() const noexcept;
    const std::vector<RecoveryEdgeFact>& recoveryEdges() const noexcept;
    const std::vector<AttributedRecoveryEdge>& attributedRecoveryEdges() const noexcept;
    const std::vector<RecoveryPromotionDecision>& recoveryPromotionDecisions() const noexcept;
    const std::vector<SurfaceRevisitEdgeFact>& surfaceRevisitEdges() const noexcept;
    const std::optional<OptimizedPoseOverlay>& lastOptimizedPoseOverlay() const noexcept;
    const std::optional<OptimizationResult>& lastOptimizationResult() const noexcept;
    const GraphEpoch& currentEpoch() const noexcept;
    OptimizationRequestState lastRequestState() const noexcept;
    std::size_t eventCount() const noexcept;
    std::size_t requestQueueSize() const noexcept;
    std::size_t backlogOverflowCount() const noexcept;

private:
    struct DeferredRoutineRevisit {
        std::size_t snapshotIndex;
        std::size_t factOffset;
    };

    std::optional<RecoveryObservation> recordGraphFacts(const GraphFrameSnapshot& snapshot);
    void verifyLiveRevisits(const GraphFrameSnapshot& snapshot,
                            const std::optional<RecoveryObservation>& recoveryObservation);
    void recordEvent(OptimizationEventType type, int frameId, TrackingRiskReason riskReason);
    TrackingStatusCode enqueueRequest(OptimizationRequest request);
    TrackingStatusCode buildShadowOverlay(const OptimizationRequest& request,
                                          OptimizedPoseOverlay& overlay,
                                          OptimizationResult& result,
                                          FrozenPoseGraph* frozen);

    OptimizationMode mode_ = OptimizationMode::Mode00;
    std::size_t maxQueuedSnapshots_ = 1024U;
    std::size_t maxQueuedRequests_ = 8U;
    uint64_t nextRequestId_ = 1U;
    GraphEpoch currentEpoch_{};
    OptimizationRequestState lastRequestState_ =
        OptimizationRequestState::None;
    std::vector<OptimizationEvent> events_;
    std::vector<GraphFrameSnapshot> snapshots_;
    std::vector<SequentialEdgeFact> sequentialEdges_;
    std::vector<RecoveryObservation> recoveryObservations_;
    std::vector<RecoveryEdgeFact> recoveryEdges_;
    std::vector<AttributedRecoveryEdge> attributedRecoveryEdges_;
    std::vector<RecoveryPromotionDecision> recoveryPromotionDecisions_;
    std::vector<SurfaceRevisitEdgeFact> surfaceRevisitEdges_;
    // Shares the already bounded, owned snapshot history. No copies of frame payloads.
    std::vector<DeferredRoutineRevisit> deferredRoutineRevisits_;
    bool deferRoutineRevisits_ = false;
    bool onlineLoopOwnsContinuous_ = false;
    OptimizationSchedulerTiming timing_{};
    std::deque<OptimizationRequest> requests_;
    uint64_t nextGlobalVersion_ = 1U;
    std::optional<OptimizedPoseOverlay> lastOptimizedPoseOverlay_{};
    std::optional<OptimizationResult> lastOptimizationResult_{};
    std::size_t backlogOverflowCount_ = 0U;
};

void LogOptimizationSchedulerTiming(const OptimizationScheduler& scheduler);

} // namespace aidite::slam::tracking_v3
