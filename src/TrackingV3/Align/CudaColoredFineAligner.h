#pragma once

#include "TrackingV3/TrackingStatusCode.h"

namespace aidite::slam::tracking_v3 {

struct AlignmentRequest;
struct AlignmentResult;
struct PriorPoseFineAlignerOptions;
class CudaTsdfSurfaceState;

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

private:
    const CudaTsdfSurfaceState* state_;
    cuda_colored_detail::Workspace* workspace_ = nullptr;
};

} // namespace aidite::slam::tracking_v3
