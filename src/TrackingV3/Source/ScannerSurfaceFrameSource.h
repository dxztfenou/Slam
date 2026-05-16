#pragma once

#include "TrackingV3/Source/SurfaceFrameSource.h"
#include "TrackingV3/Surface/ScannerSurfaceFrameAdapter.h"

#include <vector>

namespace aidite::slam::tracking_v3 {

class ScannerSurfaceFrameSource final : public SurfaceFrameSource {
public:
    explicit ScannerSurfaceFrameSource(std::vector<ScannerSurfaceFrameRequest> frames);

    TrackingResult<SurfaceFrameSourceOutput> nextFrame() override;

private:
    std::vector<ScannerSurfaceFrameRequest> frames_;
    std::size_t nextIndex_ = 0;
    ScannerSurfaceFrameAdapter adapter_;
};

} // namespace aidite::slam::tracking_v3
