#include "TrackingV3/Source/ScannerSurfaceFrameSource.h"

#include <utility>

namespace aidite::slam::tracking_v3 {

ScannerSurfaceFrameSource::ScannerSurfaceFrameSource(std::vector<ScannerSurfaceFrameRequest> frames)
    : frames_(std::move(frames))
{
}

TrackingResult<SurfaceFrameSourceOutput> ScannerSurfaceFrameSource::nextFrame()
{
    SurfaceFrameSourceOutput output;
    if (nextIndex_ >= frames_.size()) {
        return TrackingResult<SurfaceFrameSourceOutput>::success(output);
    }

    const auto request = frames_[nextIndex_++];
    output.frameId = request.frameId;

    auto frame = adapter_.adapt(request);
    if (!frame) {
        auto failure = TrackingResult<SurfaceFrameSourceOutput>::failure(frame.code,
                                                                         "ScannerSurfaceFrameSource",
                                                                         frame.error.reason,
                                                                         frame.error.legacyCode);
        failure.value = output;
        return failure;
    }

    output.frame = std::move(frame.value);
    return TrackingResult<SurfaceFrameSourceOutput>::success(std::move(output));
}

} // namespace aidite::slam::tracking_v3
