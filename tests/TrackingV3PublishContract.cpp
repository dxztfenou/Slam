#include "TrackingV3PublishContract.h"

#include "TrackingV3/Publish/CollectingResultPublisher.h"
#include "TrackingV3/Publish/StreamingResultPublisher.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>

namespace aidite::slam::tracking_v3::tests {

void runTrackingV3PublishContract()
{
    TrackingDecision decision;
    decision.frameId = 31;
    decision.type = TrackingDecisionType::Accepted;
    decision.reason = TrackingRiskReason::None;
    decision.poseValid = true;

    TrackingPublishRecord publishRecord;
    publishRecord.frameId = decision.frameId;
    publishRecord.status = TrackingStatusCode::Ok;
    publishRecord.decision = decision;
    publishRecord.committed = true;

    CollectingResultPublisher collectingResultPublisher;
    assert(collectingResultPublisher.publish(publishRecord) ==
           TrackingStatusCode::Ok);
    assert(collectingResultPublisher.publishCount() == 1);
    assert(collectingResultPublisher.emittedCallbackCount() == 0);

    StreamingResultPublisher streamingResultPublisher;
    assert(streamingResultPublisher.publish(publishRecord) ==
           TrackingStatusCode::Ok);
    assert(streamingResultPublisher.publish(publishRecord) ==
           TrackingStatusCode::Ok);
    assert(streamingResultPublisher.publishCount() == 2);
    assert(streamingResultPublisher.emittedCallbackCount() == 0);

}

} // namespace aidite::slam::tracking_v3::tests
