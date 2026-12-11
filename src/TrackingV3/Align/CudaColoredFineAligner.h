#pragma once

#include "TrackingV3/TrackingStatusCode.h"
#include <memory>

namespace aidite::slam::tracking_v3 {

struct AlignmentRequest;
struct AlignmentResult;
struct PriorPoseFineAlignerOptions;
class CudaTsdfSurfaceState;
class CudaNdtSolver;
struct MatureSurfaceQuery;

namespace cuda_colored_detail { struct Workspace; }

class CudaColoredFineAligner final {
public:
    explicit CudaColoredFineAligner(const CudaTsdfSurfaceState* state) noexcept;
    ~CudaColoredFineAligner();
    CudaColoredFineAligner(const CudaColoredFineAligner&) = delete;
    CudaColoredFineAligner& operator=(const CudaColoredFineAligner&) = delete;

    TrackingStatusCode refine(const AlignmentRequest& request,
                              const PriorPoseFineAlignerOptions& options,
                              AlignmentResult& result);
    bool refineMatureSurface(const MatureSurfaceQuery& query,
                             const PriorPoseFineAlignerOptions& options,
                             AlignmentResult& result);

private:
    const CudaTsdfSurfaceState* state_;
    cuda_colored_detail::Workspace* workspace_ = nullptr;
    std::unique_ptr<CudaNdtSolver> anchorNdt_;
};

} // namespace aidite::slam::tracking_v3
