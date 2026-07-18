#include "TrackingV3MetricsContract.h"

#include "TrackingV3/Metrics/CollectingTrackingMetricsSink.h"
#include "TrackingV3/Metrics/StreamingTrackingMetricsSink.h"
#include "TrackingV3/Source/FrameSourceDiagnostics.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

namespace aidite::slam::tracking_v3::tests {
namespace {

FrameSourceDiagnostics makeMetricsContractFrameSourceDiagnostics()
{
    FrameSourceDiagnostics diagnostics;
    diagnostics.recordFrame(SurfaceSourceKind::Synthetic);
    diagnostics.recordFrame(SurfaceSourceKind::SurfaceTensor);
    diagnostics.recordFrame(SurfaceSourceKind::LegacyPointImage);
    diagnostics.recordExhausted();
    diagnostics.recordFailure();
    return diagnostics;
}

} // namespace

void runTrackingV3MetricsSinkContract()
{
    const auto diagnostics = makeMetricsContractFrameSourceDiagnostics();

    TrackingFrameSummary frameSummary;
    frameSummary.frameId = 31;
    frameSummary.status = TrackingStatusCode::Ok;
    frameSummary.priorSource = MotionPriorSource::Lk;
    frameSummary.referenceSource = ReferenceSource::TsdfRaycast;
    frameSummary.residual = 0.12;
    frameSummary.overlap = 0.82;
    frameSummary.correspondenceCount = 128;
    frameSummary.decisionReason = TrackingRiskReason::None;
    frameSummary.preRelocDecisionType = TrackingDecisionType::Accepted;
    frameSummary.preRelocDecisionReason = TrackingRiskReason::None;
    frameSummary.frameQualityStatus = TrackingStatusCode::Ok;
    frameSummary.frameQualityReason = FrameQualityReason::None;
    frameSummary.frameValidPointCount = 4096U;
    frameSummary.frameTotalPointCount = 4096U;
    frameSummary.frameValidRatio = 1.0;
    frameSummary.lastAcceptedPoseValid = true;
    frameSummary.lastAcceptedFrameId = 30;
    frameSummary.lastAcceptedPriorSource =
        MotionPriorSource::ConstantVelocity;
    frameSummary.lastAcceptedReferenceSource =
        ReferenceSource::ProjectiveMapAssociation;
    frameSummary.poseUpdateTranslationMm = 1.25;
    frameSummary.poseUpdateRotationRad = 0.015;
    frameSummary.alignmentConfidence = 0.91;
    frameSummary.alignmentStable = true;
    frameSummary.referenceValidCount = 1024;
    frameSummary.referenceOverlap = 0.77;
    frameSummary.referenceSupportsLargeUpdateRecovery = true;
    frameSummary.selectedFromGuideFrame = true;
    frameSummary.legacyProjectiveUsed = true;
    frameSummary.pclGicpDecision = 10;
    frameSummary.legacyIcpRelocEligible = true;
    frameSummary.legacyIcpFailureCount = 2;
    frameSummary.relocAttempted = true;
    frameSummary.coarseAttempted = true;
    frameSummary.coarseUsed = true;
    frameSummary.coarseSource = CoarseAlignmentSource::ReferenceParticle;
    frameSummary.coarseResidual = 0.055;
    frameSummary.coarseCorrespondenceCount = 512;
    frameSummary.coarseReferenceSource = ReferenceSource::TsdfRaycast;
    frameSummary.coarseReferenceFrameId = 29;
    assert(frameSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSummary.event == TrackingMetricsEvent::FrameAccepted);
    const TrackingFrameDecisionSummary stableFrameSummary =
        frameDecisionSummary(frameSummary);
    assert(stableFrameSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(stableFrameSummary.event == TrackingMetricsEvent::FrameAccepted);
    assert(stableFrameSummary.frameId == 31);
    assert(stableFrameSummary.status == TrackingStatusCode::Ok);
    assert(stableFrameSummary.priorSource == MotionPriorSource::Lk);
    assert(stableFrameSummary.referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(stableFrameSummary.residual == 0.12);
    assert(stableFrameSummary.overlap == 0.82);
    assert(stableFrameSummary.correspondenceCount == 128);
    assert(stableFrameSummary.decisionReason == TrackingRiskReason::None);
    const TrackingFrameDiagnosticTrace trace =
        frameDiagnosticTrace(frameSummary);
    assert(trace.alignment.poseUpdateTranslationMm == 1.25);
    assert(trace.alignment.poseUpdateRotationRad == 0.015);
    assert(trace.alignment.alignmentConfidence == 0.91);
    assert(trace.alignment.alignmentStable);
    assert(trace.alignment.legacyProjectiveUsed);
    assert(trace.alignment.pclGicpDecision == 10);
    assert(trace.reference.referenceValidCount == 1024);
    assert(trace.reference.referenceOverlap == 0.77);
    assert(trace.reference.referenceSupportsLargeUpdateRecovery);
    assert(trace.reference.selectedFromGuideFrame);
    assert(trace.recovery.legacyIcpRelocEligible);
    assert(trace.recovery.legacyIcpFailureCount == 2);
    assert(trace.recovery.relocAttempted);
    assert(trace.coarse.coarseAttempted);
    assert(trace.coarse.coarseUsed);
    assert(trace.coarse.coarseSource ==
           CoarseAlignmentSource::ReferenceParticle);
    assert(trace.coarse.coarseResidual == 0.055);
    assert(trace.coarse.coarseCorrespondenceCount == 512);
    assert(trace.coarse.coarseReferenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(trace.coarse.coarseReferenceFrameId == 29);
    assert(trace.quality.frameValidPointCount == 4096U);
    assert(trace.quality.frameValidRatio == 1.0);
    assert(trace.quality.lastAcceptedFrameId == 30);

    TrackingFrameSourceSummary frameSourceSummary;
    frameSourceSummary.diagnostics = diagnostics;
    assert(frameSourceSummary.logLevel == TrackingMetricsLogLevel::Info);
    assert(frameSourceSummary.event ==
           TrackingMetricsEvent::FrameSourceSummary);
    const auto frameSourceSummaryValues = frameSourceSummary.values();
    assert(frameSourceSummaryValues[0].value == 3);
    assert(frameSourceSummaryValues[3].value == 1);
    assert(frameSourceSummaryValues[4].value == 1);
    assert(frameSourceSummaryValues[5].value == 1);

    TrackingStageLogRecord stageLog;
    stageLog.module = TrackingMetricsModule::FineAligner;
    stageLog.event = TrackingMetricsEvent::StageDiagnostic;
    stageLog.level = TrackingMetricsLogLevel::Debug;
    stageLog.frameId = 31;
    stageLog.status = TrackingStatusCode::Ok;
    stageLog.reason = TrackingRiskReason::None;
    stageLog.elapsedMs = 3.5;

    CollectingTrackingMetricsSink collectingMetricsSink;
    assert(collectingMetricsSink.publishFrameSummary(frameSummary) ==
           TrackingStatusCode::Ok);
    assert(collectingMetricsSink.publishFrameSourceSummary(
               frameSourceSummary) == TrackingStatusCode::Ok);
    assert(collectingMetricsSink.publishStageLog(stageLog) ==
           TrackingStatusCode::Ok);
    assert(collectingMetricsSink.frameSummaryCount() == 1);
    assert(collectingMetricsSink.frameSummaries().size() == 1);
    assert(collectingMetricsSink.frameSummaries().front().frameId == 31);
    assert(collectingMetricsSink.frameSummaries().front().referenceSource ==
           ReferenceSource::TsdfRaycast);
    assert(collectingMetricsSink.frameSummaries()
               .front()
               .preRelocDecisionType == TrackingDecisionType::Accepted);
    assert(collectingMetricsSink.frameSummaries()
               .front()
               .frameValidPointCount == 4096U);
    assert(collectingMetricsSink.frameSummaries()
               .front()
               .lastAcceptedFrameId == 30);
    assert(collectingMetricsSink.frameSourceSummaryCount() == 1);
    assert(collectingMetricsSink.hasLastFrameSourceSummary());
    assert(collectingMetricsSink.lastFrameSourceSummary()
               .diagnostics.frameCount == 3);
    assert(collectingMetricsSink.lastFrameSourceSummary()
               .diagnostics.surfaceTensorCount == 1);
    assert(collectingMetricsSink.lastFrameSourceSummary()
               .diagnostics.legacyPointCount == 1);
    assert(collectingMetricsSink.stageLogCount() == 1);
    assert(collectingMetricsSink.emittedInfoLogCount() == 0);

    TrackingStageLogRecord traceLog = stageLog;
    traceLog.level = TrackingMetricsLogLevel::Trace;
    assert(collectingMetricsSink.publishStageLog(traceLog) ==
           TrackingStatusCode::Ok);
    assert(collectingMetricsSink.stageLogCount() == 2);
    assert(collectingMetricsSink.emittedInfoLogCount() == 0);

    StreamingTrackingMetricsSink streamingMetricsSink;
    assert(streamingMetricsSink.publishFrameSummary(frameSummary) ==
           TrackingStatusCode::Ok);
    TrackingFrameSummary secondFrameSummary = frameSummary;
    secondFrameSummary.frameId = 32;
    secondFrameSummary.referenceSource = ReferenceSource::MeshPatch;
    assert(streamingMetricsSink.publishFrameSummary(secondFrameSummary) ==
           TrackingStatusCode::Ok);
    assert(streamingMetricsSink.frameSummaryCount() == 2);
    assert(streamingMetricsSink.hasLastDecisionSummary());
    assert(streamingMetricsSink.lastDecisionSummary().frameId == 32);
    assert(streamingMetricsSink.lastDecisionSummary().referenceSource ==
           ReferenceSource::MeshPatch);
    assert(streamingMetricsSink.lastDiagnosticTrace()
               .alignment.legacyProjectiveUsed);
    assert(streamingMetricsSink.lastDiagnosticTrace()
               .quality.frameValidPointCount == 4096U);
    assert(streamingMetricsSink.publishFrameSourceSummary(
               frameSourceSummary) == TrackingStatusCode::Ok);
    assert(streamingMetricsSink.frameSourceSummaryCount() == 1);
    assert(streamingMetricsSink.hasLastFrameSourceSummary());
    assert(streamingMetricsSink.lastFrameSourceSummary()
               .diagnostics.frameCount == 3);
    assert(streamingMetricsSink.publishStageLog(stageLog) ==
           TrackingStatusCode::Ok);
    assert(streamingMetricsSink.stageLogCount() == 1);
    assert(streamingMetricsSink.emittedInfoLogCount() == 0);
    TrackingStageLogRecord infoLog = stageLog;
    infoLog.level = TrackingMetricsLogLevel::Info;
    assert(streamingMetricsSink.publishStageLog(infoLog) ==
           TrackingStatusCode::Ok);
    assert(streamingMetricsSink.stageLogCount() == 2);
    assert(streamingMetricsSink.emittedInfoLogCount() == 1);

}

} // namespace aidite::slam::tracking_v3::tests
