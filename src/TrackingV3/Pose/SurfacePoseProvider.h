#pragma once

#include "TrackingV3/Surface/RetainedSurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

struct SurfacePoseRequest {
    const SurfaceFrame* frame = nullptr;
    bool enableLkCandidate = true;
    bool allowParticleFallback = true;
    bool allowLargeStepParticleFallback = true;
    bool allowLowConfidenceParticleFallback = true;
    bool forceParticleFallback = false;
};

struct SurfacePoseResult {
    int frameId = -1;
    Eigen::Matrix4f frameToMapPose = Eigen::Matrix4f::Identity();
    bool poseValid = false;
    MotionPriorSource priorSource = MotionPriorSource::None;
    ReferenceSource referenceSource = ReferenceSource::Cached;
    double confidence = 0.0;
    double residual = 0.0;
    double overlap = 0.0;
    int correspondenceCount = 0;
    int lkTrackedCount = 0;
    int lkInlierCount = 0;
    bool trackingOnlyChain = false;
};

class SurfacePoseProvider {
public:
    virtual ~SurfacePoseProvider() = default;

    virtual TrackingResult<SurfacePoseResult> estimate(const SurfacePoseRequest& request) = 0;
    virtual TrackingResult<std::vector<SurfacePoseResult>> estimateCandidates(
        const SurfacePoseRequest& request)
    {
        auto result = estimate(request);
        if (!result) {
            auto failure =
                TrackingResult<std::vector<SurfacePoseResult>>::failure(result.code,
                                                                        result.error.module,
                                                                        result.error.reason,
                                                                        result.error.legacyCode);
            failure.value = {};
            return failure;
        }
        return TrackingResult<std::vector<SurfacePoseResult>>::success({result.value});
    }
    virtual TrackingStatusCode notifyFrameAccepted(const SurfaceFrame& frame,
                                                   const Eigen::Matrix4f& frameToMapPose)
    {
        (void)frame;
        (void)frameToMapPose;
        return TrackingStatusCode::Ok;
    }
    virtual TrackingStatusCode notifyFrameAccepted(const RetainedSurfaceFrame& frame,
                                                   const Eigen::Matrix4f& frameToMapPose)
    {
        return notifyFrameAccepted(frame.frame, frameToMapPose);
    }
    virtual const char* modeName() const noexcept = 0;
};

} // namespace aidite::slam::tracking_v3
