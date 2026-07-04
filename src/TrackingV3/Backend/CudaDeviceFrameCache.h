#pragma once

#include "TrackingV3/Backend/DeviceFrameCache.h"

#include <cstddef>
#include <unordered_map>
#include <vector>

namespace aidite::slam::tracking_v3 {

struct CudaDeviceFrameCacheStats {
    int ensureCalls = 0;
    int uploadCount = 0;
    int cacheHitCount = 0;
    int failureCount = 0;
    std::size_t uploadedBytes = 0;
    double uploadSeconds = 0.0;
};

class CudaDeviceFrameCache final : public DeviceFrameCache {
public:
    CudaDeviceFrameCache();
    ~CudaDeviceFrameCache() override;

    CudaDeviceFrameCache(const CudaDeviceFrameCache&) = delete;
    CudaDeviceFrameCache& operator=(const CudaDeviceFrameCache&) = delete;

    TrackingResult<DeviceFrameCacheResult> ensureDeviceFrame(const DeviceFrameCacheRequest& request) override;
    TrackingStatusCode releaseFrame(int frameId) override;

    const CudaDeviceFrameCacheStats& stats() const noexcept
    {
        return stats_;
    }

private:
    struct CachedFrame {
        int frameId = -1;
        void* positions = nullptr;
        std::size_t positionBytes = 0;
        void* normals = nullptr;
        std::size_t normalBytes = 0;
        void* validity = nullptr;
        std::size_t validityBytes = 0;
    };

    TrackingStatusCode releaseCachedFrame(CachedFrame& frame) noexcept;

    std::unordered_map<int, CachedFrame> frames_{};
    CudaDeviceFrameCacheStats stats_{};
};

} // namespace aidite::slam::tracking_v3
