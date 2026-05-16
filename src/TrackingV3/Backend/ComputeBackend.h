#pragma once

#include "TrackingV3/TrackingResult.h"
#include "TrackingV3/TrackingTypes.h"

namespace aidite::slam::tracking_v3 {

enum class BackendLogLevel : uint8_t {
    Info,
    Warn,
    Error,
    Debug,
    Trace,
};

enum class BackendLogEvent : uint8_t {
    None,
    BackendSelected,
    CpuFallback,
    DeviceUnavailable,
    DeviceMemory,
};

struct BackendLogRecord {
    BackendLogLevel level = BackendLogLevel::Info;
    BackendLogEvent event = BackendLogEvent::None;
    ComputeBackendKind requestedBackend = ComputeBackendKind::Cpu;
    ComputeBackendKind activeBackend = ComputeBackendKind::Cpu;
    FrameResidency requestedResidency = FrameResidency::HostOnly;
    FrameResidency activeResidency = FrameResidency::HostOnly;
    TrackingStatusCode status = TrackingStatusCode::Ok;
};

struct BackendFrameView {
    int frameId = -1;
    bool hasCpuView = false;
    bool hasDeviceView = false;
    FrameResidency residency = FrameResidency::HostOnly;
};

struct BackendPrepareResult {
    ComputeBackendKind attemptedBackend = ComputeBackendKind::Cpu;
    ComputeBackendKind activeBackend = ComputeBackendKind::Cpu;
    FrameResidency activeResidency = FrameResidency::HostOnly;
    bool cpuFallbackUsed = false;
    TrackingStatusCode fallbackStatus = TrackingStatusCode::Ok;
    BackendLogRecord log{};
};

class ComputeBackend {
public:
    virtual ~ComputeBackend() = default;

    virtual ComputeBackendKind kind() const noexcept = 0;
    virtual const char* name() const noexcept = 0;
    virtual bool isDeviceBackend() const noexcept = 0;

    virtual TrackingResult<BackendPrepareResult> prepareFrame(BackendFrameView& frame,
                                                              const ComputeContext& context) = 0;
    virtual TrackingStatusCode releaseFrame(BackendFrameView& frame) = 0;
};

class CpuBackend;

TrackingResult<BackendPrepareResult> prepareFrameWithCpuFallback(ComputeBackend& preferredBackend,
                                                                 CpuBackend& cpuBackend,
                                                                 BackendFrameView& frame,
                                                                 const ComputeContext& context);

} // namespace aidite::slam::tracking_v3
