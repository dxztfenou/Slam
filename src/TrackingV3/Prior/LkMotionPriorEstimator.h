#pragma once

#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Prior/MotionPriorEstimator.h"

#include <string>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct LkMotionPriorEstimatorOptions {
    SequentialSurfacePoseProviderOptions poseProviderOptions{};
    bool diagnosticOnly = true;
};

struct LkMotionPriorFrameDiagnostic {
    int frameId = -1;
    bool requested = false;
    bool candidateValid = false;
    bool diagnosticOnly = true;
    bool usable = false;
    MotionPriorSource providerSource = MotionPriorSource::None;
    double confidence = 0.0;
    double actualConfidence = 0.0;
    double inlierRatio = 0.0;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int lkTrackedCount = 0;
    int lkInlierCount = 0;
    std::string failureReason{};
};

struct LkMotionPriorSummary {
    int requestedFrameCount = 0;
    int candidateFrameCount = 0;
    int usableCandidateFrameCount = 0;
    int diagnosticOnlyFrameCount = 0;
    int skippedFrameCount = 0;
    int failedFrameCount = 0;
    int lastCorrespondenceCount = 0;
    int lastLkTrackedCount = 0;
    int lastLkInlierCount = 0;
    double lastConfidence = 0.0;
    double lastActualConfidence = 0.0;
    double lastResidual = 0.0;
    double lastOverlap = 0.0;
    std::string lastFailureReason{};
};

class LkMotionPriorEstimator final : public MotionPriorEstimator {
public:
    LkMotionPriorEstimator() = default;
    explicit LkMotionPriorEstimator(LkMotionPriorEstimatorOptions options);

    TrackingResult<MotionPriorCandidateSet> estimate(const MotionPriorRequest& request) override;
    TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                           const Eigen::Matrix4f& frameToMapPose) override;

    const LkMotionPriorSummary& summary() const noexcept;
    const std::vector<LkMotionPriorFrameDiagnostic>& frameDiagnostics() const noexcept;
    void reset() noexcept;

private:
    void recordDiagnostic(const LkMotionPriorFrameDiagnostic& diagnostic);

    LkMotionPriorEstimatorOptions options_{};
    SequentialSurfacePoseProvider poseProvider_{};
    LkMotionPriorSummary summary_{};
    std::vector<LkMotionPriorFrameDiagnostic> frameDiagnostics_{};
    bool hasAcceptedFrame_ = false;
};

} // namespace aidite::slam::tracking_v3
