#pragma once

#include "TrackingV3/Optimization/BatchEndLoopClosure.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace aidite::slam::tracking_v3 {

enum class OnlineTriggerReason { None, LoopClosureAuto, PostRelocStitch, DriftBudgetProbe, IdleOpportunistic };

inline const char* onlineTriggerName(OnlineTriggerReason reason) noexcept
{
    switch (reason) {
    case OnlineTriggerReason::LoopClosureAuto: return "LoopClosureAuto";
    case OnlineTriggerReason::PostRelocStitch: return "PostRelocStitch";
    case OnlineTriggerReason::DriftBudgetProbe: return "DriftBudgetProbe";
    case OnlineTriggerReason::IdleOpportunistic: return "IdleOpportunistic";
    default: return "None";
    }
}

// Observes committed records in order, on the detector thread. Neither pose
// deltas nor probe planning run inside the frontend's enqueue lock.
class OnlineLoopMotion final {
public:
    struct Hints {
        bool beginRecoveryWindow = false;
        int postRelocBeforeSource = -1;
    };

    Hints observe(const AcceptedFrameRecord& record, bool lostSinceLastCommit,
                  const OnlineLoopOptions& options)
    {
        const bool contiguous = previousFrame_ >= 0 && record.frameId - previousFrame_ == 1 && !lostSinceLastCommit;
        const bool relocated = record.metrics.priorSource == MotionPriorSource::Reloc;
        const bool recovery = relocated || record.recoveryEpisodeId != 0;
        Hints hints;
        if (options.enablePostRelocTrigger) {
            if (recovery) {
                // Only a committed relocalizer pose after loss arms T2. A
                // particle retry also has a recovery episode, but is not ReLOC.
                if (lostSinceLastCommit && relocated && previousFrame_ >= 0) recoveryBefore_ = record.frameId;
                else if (!contiguous || !previousRecovery_) recoveryBefore_ = -1;
                stableFrames_ = 0;
            } else if (recoveryBefore_ >= 0 && contiguous) {
                hints.beginRecoveryWindow = ++stableFrames_ == 1;
                if (stableFrames_ >= options.postRelocStableFrames) hints.postRelocBeforeSource = recoveryBefore_;
            } else {
                recoveryBefore_ = -1;
                stableFrames_ = 0;
            }
        }

        ++budget_.frames;
        if (contiguous && !recovery && !previousRecovery_) {
            const double distance = (record.pose.topRightCorner<3, 1>() - previousPose_.topRightCorner<3, 1>()).norm();
            const Eigen::Matrix3f turn = previousPose_.topLeftCorner<3, 3>().transpose() * record.pose.topLeftCorner<3, 3>();
            const auto q = Eigen::Quaternionf(turn);
            const double turnDeg = (360.0 / 3.14159265358979323846) *
                std::atan2(static_cast<double>(q.vec().norm()), std::abs(static_cast<double>(q.w())));
            budget_.pathMm += distance;
            budget_.rotationDeg += turnDeg;
            if (distance < options.idleMaxStepTranslationMm && turnDeg < options.idleMaxStepRotationDeg) {
                idleFrames_ = std::min(idleFrames_ + 1, options.idleConsecutiveFrames);
            } else {
                idleFrames_ = 0;
            }
        } else {
            // A relocalization jump does not count as motion or an idle step.
            idleFrames_ = 0;
        }
        previousFrame_ = record.frameId;
        previousPose_ = record.pose;
        previousRecovery_ = recovery;
        return hints;
    }

    void recoveryWindowQueued() noexcept { recoveryBefore_ = -1; }

    bool wantsDriftProbe(const OnlineLoopOptions& options) const noexcept
    {
        return options.enableDriftBudgetTrigger &&
            (budget_.frames - lastProbe_.frames >= options.driftBudgetFrames ||
             budget_.pathMm - lastProbe_.pathMm >= options.driftBudgetPathMm ||
             budget_.rotationDeg - lastProbe_.rotationDeg >= options.driftBudgetRotationDeg);
    }

    // If a probe misses, wait for another budget's worth of motion before
    // boosting again. Every actual online publication resets both counters.
    void probed() noexcept { lastProbe_ = budget_; }
    void published() noexcept { budget_ = lastProbe_ = {}; }

    bool idle(const OnlineLoopOptions& options) const noexcept
    {
        return options.enableIdleOpportunisticTrigger && idleFrames_ >= options.idleConsecutiveFrames;
    }

private:
    struct Budget {
        std::size_t frames = 0;
        double pathMm = 0.0;
        double rotationDeg = 0.0;
    };
    Budget budget_, lastProbe_;
    Eigen::Matrix4f previousPose_ = Eigen::Matrix4f::Identity();
    int previousFrame_ = -1;
    int recoveryBefore_ = -1;
    bool previousRecovery_ = false;
    std::size_t stableFrames_ = 0;
    std::size_t idleFrames_ = 0;
};

// T1–T4 propose reasons based on already admitted edges. T5 owns a single
// coalescing deadline and uses the same cooldown for every reason.
struct OnlineLoopTrigger final {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    struct Seal {
        Time submitted{};
        uint64_t ordinal = 0;
        int frame = -1;
    };
    Time first = Time::max();
    Time lastSolve = Time::min();
    Seal seal;
    std::size_t pending = 0;
    bool strongLoop = false;
    bool postReloc = false;
    bool drift = false;
    bool emergency = false;
    bool corroboratedUrgent = false;

    void retain(const OnlineRevisitWindow& window, const OnlineLoopOptions& options, Time now)
    {
        if (window.edges.empty()) return;
        if (pending == 0) {
            first = now;
            seal = {window.submitted, window.sealOrdinal, window.sealFrame};
        }
        if (window.corroboratedUrgentCorrection && !corroboratedUrgent) {
            seal = {window.submitted, window.sealOrdinal, window.sealFrame};
        }
        pending += window.edges.size();
        corroboratedUrgent |= window.corroboratedUrgentCorrection;
        for (const auto& edge : window.edges) {
            const auto gap = static_cast<int64_t>(edge.currentFrameId) - edge.anchorFrameId;
            const bool stitch = options.enablePostRelocTrigger && window.postRelocBeforeSource >= 0 &&
                edge.anchorFrameId < window.postRelocBeforeSource && edge.currentFrameId > window.postRelocBeforeSource;
            const bool probe = options.enableDriftBudgetTrigger && window.driftProbe;
            postReloc |= stitch;
            drift |= probe;
            strongLoop |= options.enableLoopClosureTrigger && !stitch && !probe &&
                gap >= options.minLoopFrameGap && edge.preSurfaceErrorMm >= options.minLoopSurfaceErrorMm;
            emergency |= gap >= options.minLoopFrameGap && edge.preSurfaceErrorMm >= options.emergencySurfaceErrorMm;
        }
    }

    OnlineTriggerReason reason(const OnlineLoopOptions& options, bool idle) const noexcept
    {
        if (pending == 0) return OnlineTriggerReason::None;
        if (postReloc) return OnlineTriggerReason::PostRelocStitch;
        if (strongLoop) return OnlineTriggerReason::LoopClosureAuto;
        if (drift) return OnlineTriggerReason::DriftBudgetProbe;
        if (options.enableLoopClosureTrigger && pending >= options.minNewEdgesToTrigger) {
            return OnlineTriggerReason::LoopClosureAuto;
        }
        return idle && options.enableIdleOpportunisticTrigger ? OnlineTriggerReason::IdleOpportunistic : OnlineTriggerReason::None;
    }

    Time due(OnlineTriggerReason reason, const OnlineLoopOptions& options) const noexcept
    {
        if (reason == OnlineTriggerReason::None) return Time::max();
        if (corroboratedUrgent) return first;
        const auto coalesced = first + std::chrono::milliseconds(options.coalesceWindowMs);
        if (emergency || lastSolve == Time::min()) return coalesced;
        return std::max(coalesced, lastSolve + std::chrono::milliseconds(options.cooldownMs));
    }

    void attempted(Time now) noexcept
    {
        *this = {};
        lastSolve = now;
    }
};

} // namespace aidite::slam::tracking_v3
