#pragma once

#include "TrackingV3/Align/LegacyIcpReferenceAligner.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Recovery/ReLOCAdapter.h"
#include "TrackingV3/Surface/LegacyPointImageTensorBuilder.h"

namespace aidite::slam::tracking_v3 {

struct LegacyFeatureReLOCAdapterOptions {
    LegacyRaycastParticleCoarseAlignerOptions coarseOptions{};
    LegacyIcpReferenceAlignerOptions fineOptions{};
    LegacyPointImageTensorBuildOptions framePointImageOptions{};
    int minMapMeshVertices = 100;
    int minFrameMeshVertices = 100;
    int minFrameMeshFaces = 1;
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
};

LegacyFeatureReLOCAdapterOptions makeLegacyFeatureReLOCAdapterOptions(
    const LegacyRaycastParticleCoarseAlignerOptions& coarseOptions,
    const PriorPoseFineAlignerOptions& fineOptions);

} // namespace aidite::slam::tracking_v3
