#pragma once

#include "TrackingV3/Coarse/CoarseAligner.h"
#include "TrackingV3/Coarse/CudaNdtCoarseAligner.h"
#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

enum class CoarseAlignerMode : uint8_t {
    LegacyParticle = 0,
    GpuNdt = 1,
    GpuFcgf = 2,
    GpuNdtThenFcgf = 3,
};

struct GpuCoarseAlignerOptions {
    CoarseAlignerMode mode = CoarseAlignerMode::GpuNdtThenFcgf;
    CudaNdtOptions ndt{};
    FcgfPairOptions fcgf{};
    double residualConfidenceScaleMm = 4.0;
    double cascadeNdtMinConfidence = 0.25;
    double cascadeFcgfFallbackMaxPredictedStepMm = 12.0;
};

// 全 GPU 粗配准器：统一支持纯 CUDA 多尺度体素 NDT、GPU FCGF+FGR 以及 NDT->FCGF 分级策略。
class GpuCoarseAligner final : public CoarseAligner {
public:
    explicit GpuCoarseAligner(GpuCoarseAlignerOptions options = {});
    ~GpuCoarseAligner() override;

    GpuCoarseAligner(const GpuCoarseAligner&) = delete;
    GpuCoarseAligner& operator=(const GpuCoarseAligner&) = delete;

    // 可选在初始化阶段预热 CUDA NDT 工作区或 TensorRT FCGF 引擎，避免首帧跳变加载抖动。
    void warmUp();

    TrackingResult<CoarseAlignmentResult> align(
        const CoarseAlignmentRequest& request) override;

    CoarseAlignerStats coarseStats() const noexcept override { return stats_; }
    const GpuCoarseAlignerOptions& options() const noexcept { return options_; }
    const char* modeName() const noexcept;

private:
    GpuCoarseAlignerOptions options_{};
    CoarseAlignerStats stats_{};
    std::unique_ptr<CudaNdtSolver> ndtSolver_;
    std::unique_ptr<FcgfPairRegistrator> fcgfRegistrator_;
};

const char* coarseAlignerModeName(CoarseAlignerMode mode) noexcept;

} // namespace aidite::slam::tracking_v3
