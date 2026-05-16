#pragma once

#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/Source/SurfaceFrameSource.h"

#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct SyntheticSurfaceFrameSpec {
    int frameId = 0;
    int64_t timestampNs = 0;
    int width = 1;
    int height = 1;
};

class SyntheticSurfaceFrameSource final : public SurfaceFrameSource {
public:
    explicit SyntheticSurfaceFrameSource(std::vector<SyntheticSurfaceFrameSpec> frames);

    TrackingResult<SurfaceFrameSourceOutput> nextFrame() override;

private:
    std::vector<SyntheticSurfaceFrameSpec> frames_;
    std::size_t nextIndex_ = 0;
    FrameIngressStage ingress_;
    int syntheticSurfaceToken_ = 0;
    int syntheticOwnerToken_ = 0;
};

} // namespace aidite::slam::tracking_v3
