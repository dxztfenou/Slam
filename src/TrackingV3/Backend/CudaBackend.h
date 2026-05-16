#pragma once

#include "TrackingV3/Backend/ComputeBackend.h"

namespace aidite::slam::tracking_v3 {

class CudaBackend final : public ComputeBackend {
public:
    explicit CudaBackend(bool deviceAvailable = false) noexcept;

    ComputeBackendKind kind() const noexcept override
    {
        return ComputeBackendKind::Cuda;
    }

    const char* name() const noexcept override
    {
        return "CudaBackend";
    }

    bool isDeviceBackend() const noexcept override
    {
        return true;
    }

    bool isDeviceAvailable() const noexcept
    {
        return deviceAvailable_;
    }

    TrackingResult<BackendPrepareResult> prepareFrame(BackendFrameView& frame,
                                                      const ComputeContext& context) override;

    TrackingStatusCode releaseFrame(BackendFrameView& frame) override;

private:
    bool deviceAvailable_ = false;
};

} // namespace aidite::slam::tracking_v3
