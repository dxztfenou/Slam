#include "TrackingV3/Source/SyntheticSurfaceFrameSource.h"

#include <utility>

namespace aidite::slam::tracking_v3 {

SyntheticSurfaceFrameSource::SyntheticSurfaceFrameSource(std::vector<SyntheticSurfaceFrameSpec> frames)
    : frames_(std::move(frames))
{
}

TrackingResult<SurfaceFrameSourceOutput> SyntheticSurfaceFrameSource::nextFrame()
{
    SurfaceFrameSourceOutput output;
    if (nextIndex_ >= frames_.size()) {
        return TrackingResult<SurfaceFrameSourceOutput>::success(output);
    }

    const auto spec = frames_[nextIndex_++];
    output.frameId = spec.frameId;

    FrameIngressInput input;
    input.frameId = spec.frameId;
    input.timestampNs = spec.timestampNs;
    input.surfaceSource = &syntheticSurfaceToken_;
    input.sourceKind = SurfaceSourceKind::Synthetic;
    input.width = spec.width;
    input.height = spec.height;
    input.sourceOwnerToken = &syntheticOwnerToken_;

    auto frame = ingress_.buildSurfaceFrame(input);
    if (!frame) {
        auto failure = TrackingResult<SurfaceFrameSourceOutput>::failure(frame.code,
                                                                         "SyntheticSurfaceFrameSource",
                                                                         frame.error.reason,
                                                                         frame.error.legacyCode);
        failure.value = output;
        return failure;
    }

    output.frame = std::move(frame.value);
    return TrackingResult<SurfaceFrameSourceOutput>::success(std::move(output));
}

} // namespace aidite::slam::tracking_v3
