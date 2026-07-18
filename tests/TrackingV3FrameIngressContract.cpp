#include "TrackingV3FrameIngressContract.h"

#include "TrackingV3/FrameIngressStage.h"
#include "TrackingV3/TrackingSession.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

namespace aidite::slam::tracking_v3::tests {

void runTrackingV3FrameIngressContract()
{
    int cpuToken = 0;
    FrameIngressStage ingress;
    int sourceToken = 0;
    FrameIngressInput ingressInput;
    ingressInput.frameId = 31;
    ingressInput.timestampNs = 1234567;
    ingressInput.surfaceSource = &cpuToken;
    ingressInput.sourceKind = SurfaceSourceKind::Synthetic;
    ingressInput.width = 320;
    ingressInput.height = 240;
    ingressInput.sourceOwnerToken = &sourceToken;

    auto ingressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(ingressResult);
    assert(ingressResult.value.frameId() == 31);
    assert(ingressResult.value.timestampNs() == 1234567);
    assert(ingressResult.value.source().sourceFrame == &cpuToken);
    assert(ingressResult.value.source().ownerToken == &sourceToken);
    assert(ingressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(ingressResult.value.extent().width == 320);
    assert(ingressResult.value.extent().height == 240);
    assert(ingressResult.value.residency() == FrameResidency::HostOnly);

    ingressInput.surfaceSource = nullptr;
    auto badIngressResult = ingress.buildSurfaceFrame(ingressInput);
    assert(!badIngressResult);
    assert(badIngressResult.code == TrackingStatusCode::InvalidInput);

    FrameIngressInput surfaceIngressInput;
    surfaceIngressInput.frameId = 32;
    surfaceIngressInput.timestampNs = 2234567;
    surfaceIngressInput.surfaceSource = &cpuToken;
    surfaceIngressInput.sourceKind = SurfaceSourceKind::Synthetic;
    surfaceIngressInput.width = 321;
    surfaceIngressInput.height = 241;
    surfaceIngressInput.sourceOwnerToken = &sourceToken;

    auto surfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(surfaceIngressResult);
    assert(surfaceIngressResult.value.frameId() == 32);
    assert(surfaceIngressResult.value.timestampNs() == 2234567);
    assert(surfaceIngressResult.value.extent().width == 321);
    assert(surfaceIngressResult.value.extent().height == 241);
    assert(surfaceIngressResult.value.residency() == FrameResidency::HostOnly);
    assert(surfaceIngressResult.value.source().kind == SurfaceSourceKind::Synthetic);
    assert(surfaceIngressResult.value.source().sourceFrame == &cpuToken);
    assert(surfaceIngressResult.value.source().ownerToken == &sourceToken);
    assert(surfaceIngressResult.value.storage().empty());

    surfaceIngressInput.surfaceSource = nullptr;
    auto badSurfaceIngressResult = ingress.buildSurfaceFrame(surfaceIngressInput);
    assert(!badSurfaceIngressResult);
    assert(badSurfaceIngressResult.code == TrackingStatusCode::InvalidInput);

    TrackingSession session;
    ingressInput.surfaceSource = &cpuToken;
    auto sessionFrame = session.processIngress(ingressInput);
    assert(sessionFrame);
    assert(sessionFrame.value.frameId() == 31);
    assert(session.processedFrameCount() == 1);
    assert(session.lastFrameId() == 31);

    ingressInput.surfaceSource = nullptr;
    auto badSessionFrame = session.processIngress(ingressInput);
    assert(!badSessionFrame);
    assert(badSessionFrame.code == TrackingStatusCode::InvalidInput);
    assert(session.processedFrameCount() == 1);
}

} // namespace aidite::slam::tracking_v3::tests
