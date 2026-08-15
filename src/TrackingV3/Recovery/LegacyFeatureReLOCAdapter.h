#pragma once

#include "TrackingV3/Align/LegacyIcpReferenceAligner.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

#include <memory>

namespace aidite::slam::tracking_v3 {

struct LegacyOctreeTsdfBackendOptions;
struct LegacyReLOCFrameMeshBuilder;

struct LegacyFeatureReLOCAdapterOptions {
    LegacyRaycastParticleCoarseAlignerOptions coarseOptions{};
    LegacyIcpReferenceAlignerOptions fineOptions{};
    LegacyPointImageTensorBuildOptions framePointImageOptions{};
    int minMapMeshVertices = 100;
    int minFrameMeshVertices = 100;
    int minFrameMeshFaces = 1;
    bool useLegacyOneFrameTsdfFrameMesh = true;
    bool allowDirectFrameMeshFallback = true;
    int frameMeshTreeDepth = 13;
    float frameMeshPointDisMm = 0.2F;
    int frameMeshCodeNum = 1;
    double maxFineResidualMm = 0.020;
    float flareTangentRadiusInMeshResolution = 20.0F;
    bool verbose = false;
};

class LegacyFeatureReLOCAdapter final : public ReLOCAdapter {
public:
    LegacyFeatureReLOCAdapter();
    explicit LegacyFeatureReLOCAdapter(LegacyFeatureReLOCAdapterOptions options);
    ~LegacyFeatureReLOCAdapter() override;

    LegacyFeatureReLOCAdapter(const LegacyFeatureReLOCAdapter&) = delete;
    LegacyFeatureReLOCAdapter& operator=(const LegacyFeatureReLOCAdapter&) = delete;

    bool available() const noexcept override;
    TrackingResult<ReLOCResult> tryRecover(const ReLOCRequest& request) override;

    const LegacyFeatureReLOCAdapterOptions& options() const noexcept;

private:
    LegacyFeatureReLOCAdapterOptions options_{};
    LegacyRaycastParticleCoarseAligner coarseAligner_;
    LegacyIcpReferenceAligner legacyIcp_;
    LegacyIcpReferenceAligner featurePoseFineIcp_;
    std::unique_ptr<LegacyReLOCFrameMeshBuilder> frameMeshBuilder_;
};

LegacyFeatureReLOCAdapterOptions makeLegacyFeatureReLOCAdapterOptions(
    const LegacyRaycastParticleCoarseAlignerOptions& coarseOptions,
    const PriorPoseFineAlignerOptions& fineOptions,
    const LegacyOctreeTsdfBackendOptions& octreeOptions);

} // namespace aidite::slam::tracking_v3
