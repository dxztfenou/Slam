#pragma once

#include "TrackingV3/Backend/ComputeBackend.h"

namespace aidite::slam::tracking_v3 {

class CpuBackend final : public ComputeBackend {
public:
    ComputeBackendKind kind() const noexcept override
    {
        return ComputeBackendKind::Cpu;
    }

    const char* name() const noexcept override
    {
        return "CpuBackend";
    }

    bool isDeviceBackend() const noexcept override
    {
        return false;
    }

    TrackingResult<BackendPrepareResult> prepareFrame(BackendFrameView& frame,
                                                      const ComputeContext& context) override;

    TrackingStatusCode releaseFrame(BackendFrameView& frame) override;
};

} // namespace aidite::slam::tracking_v3
