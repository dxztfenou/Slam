#pragma once

#include "TrackingV3/Runtime/SourceDrivenTrackingRuntime.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"
#include "TrackingV3/Source/SurfaceFrameSource.h"
#include "TrackingV3/TrackingFacade.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct TrackingV3ContractFrameSpec {
    int frameId = 0;
    int64_t timestampNs = 0;
    int width = 1;
    int height = 1;
};

struct TrackingV3ContractRunSummary {
    TrackingStatusCode initStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode startStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode frameStatus = TrackingStatusCode::NotImplemented;
    TrackingStatusCode stopStatus = TrackingStatusCode::NotImplemented;
    bool frameCompleted = false;
    int frameId = -1;
    std::size_t processedFrameCount = 0;
    int lastFrameId = -1;
    OptimizationMode optimizationMode = OptimizationMode::Mode00;
    std::size_t historySize = 0;
    FrameSourceDiagnostics sourceDiagnostics{};
    std::size_t schedulerEventCount = 0;
    std::size_t trackingRiskEventCount = 0;
    std::size_t frameAcceptedEventCount = 0;
    std::size_t stopEventCount = 0;
    std::size_t frameSummaryCount = 0;
    std::size_t frameSourceSummaryCount = 0;
    std::size_t publishCount = 0;
};

class TrackingV3ContractRunner final {
public:
    explicit TrackingV3ContractRunner(OptimizationMode mode = OptimizationMode::Mode00);

    TrackingResult<TrackingV3ContractRunSummary> runSequence(const std::vector<TrackingV3ContractFrameSpec>& frames,
                                                             const ComputeContext& context);
    TrackingResult<TrackingV3ContractRunSummary> run(SurfaceFrameSource& source,
                                                     const ComputeContext& context);

    TrackingFacade& facade() noexcept;
    const TrackingFacade& facade() const noexcept;

private:
    StreamingTrackingMetricsSink metricsSink_;
    StreamingResultPublisher resultPublisher_;
    OptimizationScheduler scheduler_;
    TrackingFacade facade_;
};

} // namespace aidite::slam::tracking_v3
