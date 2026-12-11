#include "TrackingV3GraphOptimizationContract.h"

#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Fcgf/FcgfDescriptorIndex.h"
#include "TrackingV3/Optimization/BatchEndLoopClosure.h"
#include "TrackingV3/Optimization/FrozenPoseGraph.h"
#include "TrackingV3/Optimization/GraphTypes.h"
#include "TrackingV3/Optimization/LoopClosureTypes.h"
#include "TrackingV3/Optimization/OptimizationScheduler.h"
#include "TrackingV3/Optimization/RevisitSubmaps.h"
#include "TrackingV3/Optimization/SubmapRevisitVerifier.h"
#include "TrackingV3/Runtime/OnlineLoopPoseOverlay.h"
#include "TrackingV3/Runtime/OnlineLoopTriggers.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Runtime/TrackingV3OnlineLoop.h"
#include "TrackingV3/Surface/SurfaceTensor.h"

#include <Eigen/Geometry>

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace aidite::slam::tracking_v3::tests {
namespace {

SurfaceFrame makeCapturedSinglePointFrame(int frameId,
                                          float x,
                                          bool withNormals = true)
{
    auto payload = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{x, 0.0F, 1.0F, 0.0F, 0.0F, 1.0F});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 1;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, payload);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 1, 3),
               payload->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    if (withNormals) {
        assert(frame.storage().setTensor(SurfaceTensor::external(
                   SurfaceAttributeKey::Normals,
                   SurfaceScalarType::Float32,
                   SurfaceTensorShape::image(1, 1, 3),
                   payload->data() + 3U,
                   FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    }
    assert(frame.captureStorage(payload) == TrackingStatusCode::Ok);
    return frame;
}

SurfaceFrame makeCapturedTriangleFrame(int frameId, bool withNormals = true)
{
    auto payload = std::make_shared<std::vector<float>>(
        std::initializer_list<float>{0.0F, 0.0F, 0.0F,
                                     1.0F, 0.0F, 0.0F,
                                     0.0F, 1.0F, 0.0F,
                                     0.0F, 0.0F, 1.0F,
                                     0.0F, 0.0F, 1.0F,
                                     0.0F, 0.0F, 1.0F});

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = frameId;
    descriptor.timestampNs = static_cast<int64_t>(frameId) * 1000000;
    descriptor.extent.width = 3;
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;

    SurfaceFrame frame(descriptor, payload);
    assert(frame.storage().setTensor(SurfaceTensor::external(
               SurfaceAttributeKey::Positions,
               SurfaceScalarType::Float32,
               SurfaceTensorShape::image(1, 3, 3),
               payload->data(),
               FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    if (withNormals) {
        assert(frame.storage().setTensor(SurfaceTensor::external(
                   SurfaceAttributeKey::Normals,
                   SurfaceScalarType::Float32,
                   SurfaceTensorShape::image(1, 3, 3),
                   payload->data() + 9U,
                   FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    }
    assert(frame.captureStorage(payload) == TrackingStatusCode::Ok);
    return frame;
}

TrackingDecision makeAcceptedDecision(int frameId, const Eigen::Matrix4f& pose)
{
    TrackingDecision decision;
    decision.type = TrackingDecisionType::Accepted;
    decision.frameId = frameId;
    decision.pose = pose;
    decision.poseValid = true;
    return decision;
}

TrackingMetrics makeMetrics(int frameId)
{
    TrackingMetrics metrics;
    metrics.frameId = frameId;
    metrics.residual = 0.02;
    metrics.overlap = 0.8;
    metrics.correspondenceCount = 1234;
    metrics.priorSource = MotionPriorSource::ConstantVelocity;
    metrics.referenceSource = ReferenceSource::TsdfRaycast;
    return metrics;
}

AcceptedFrameRecord makeRecord(uint64_t ordinal,
                               int frameId,
                               float tx,
                               uint64_t recoveryEpisodeId = 0U,
                               bool withNormals = true,
                               float yawRad = 0.0F)
{
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    pose(0, 0) = std::cos(yawRad);
    pose(0, 1) = -std::sin(yawRad);
    pose(1, 0) = std::sin(yawRad);
    pose(1, 1) = std::cos(yawRad);
    pose(0, 3) = tx;

    AcceptedFrameRecord record;
    record.commitOrdinal = ordinal;
    record.frameId = frameId;
    record.frame = makeCapturedSinglePointFrame(frameId, tx, withNormals);
    record.pose = pose;
    record.decision = makeAcceptedDecision(frameId, pose);
    record.metrics = makeMetrics(frameId);
    record.recoveryEpisodeId = recoveryEpisodeId;
    record.state = AcceptedFrameRecordState::Committed;
    record.mapRequest.frame = &record.frame;
    record.mapRequest.orderedReferenceFrame = &record.frame;
    record.mapRequest.orderedReferenceNativeView = &record;
    record.mapRequest.orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    record.mapRequest.frameValidPointCount = 1;
    record.mapRequest.frameTotalPointCount = 1;
    record.mapRequest.frameValidRatio = 1.0;
    record.mapRequest.alignmentResidual = record.metrics.residual;
    record.mapRequest.alignmentOverlap = record.metrics.overlap;
    record.mapRequest.alignmentCorrespondenceCount =
        record.metrics.correspondenceCount;
    return record;
}

AcceptedFrameRecord makeTriangleRecord(uint64_t ordinal, int frameId, float tx)
{
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    pose(0, 3) = tx;

    AcceptedFrameRecord record;
    record.commitOrdinal = ordinal;
    record.frameId = frameId;
    record.frame = makeCapturedTriangleFrame(frameId);
    record.pose = pose;
    record.decision = makeAcceptedDecision(frameId, pose);
    record.metrics = makeMetrics(frameId);
    record.state = AcceptedFrameRecordState::Committed;
    record.mapRequest.frame = &record.frame;
    record.mapRequest.orderedReferenceFrame = &record.frame;
    record.mapRequest.orderedReferenceNativeView = &record;
    record.mapRequest.orderedReferenceNativeViewKind =
        ReferenceNativeViewKind::LegacyPointImage;
    record.mapRequest.frameValidPointCount = 3;
    record.mapRequest.frameTotalPointCount = 3;
    record.mapRequest.frameValidRatio = 1.0;
    record.mapRequest.alignmentResidual = record.metrics.residual;
    record.mapRequest.alignmentOverlap = record.metrics.overlap;
    record.mapRequest.alignmentCorrespondenceCount =
        record.metrics.correspondenceCount;
    return record;
}

LoopCueCandidate makeCandidate(const GraphFrameSnapshot& current,
                               const GraphFrameSnapshot& anchor)
{
    LoopCueCandidate candidate;
    candidate.current = graphNodeRef(current);
    candidate.anchor = graphNodeRef(anchor);
    candidate.commitOrdinalGap =
        commitOrdinalGap(current.commitOrdinal, anchor.commitOrdinal);
    candidate.recoveryContext = current.recoveryEpisodeId != 0U ||
                                current.predecessorContinuity ==
                                    PredecessorContinuity::RecoveryGap;
    return candidate;
}

Eigen::Isometry3f revisitFixturePose(const Eigen::Vector3f& translation,
                                     const Eigen::Vector3f& axis,
                                     float angle)
{
    Eigen::Isometry3f pose = Eigen::Isometry3f::Identity();
    pose.linear() = Eigen::AngleAxisf(angle, axis.normalized()).toRotationMatrix();
    pose.translation() = translation;
    return pose;
}

void checkSubmapOwnership()
{
    const std::array<int, 7> sources{101, 102, 103, 105, 106, 107, 108};
    std::vector<RevisitFrame> frames;
    for (std::size_t i = 0; i < sources.size(); ++i) {
        const auto step = static_cast<float>(i);
        const auto pose = revisitFixturePose({step, 0.33F * step, 0.12F * step},
                                             {1.0F, 0.45F * step, 0.5F}, 0.18F * step);
        const Eigen::Vector3f marker{4.0F * step, 1.0F, 50.0F + step};
        frames.push_back({sources[i], 200U + i, pose.matrix(), {pose.inverse() * marker}});
    }
    const auto maps = sealRevisitSubmaps(frames, 4U);
    assert(maps.size() == 2U);
    assert(maps[0].id != maps[1].id);
    assert(maps[0].members.size() == 3U && maps[1].members.size() == 4U);
    assert(maps[0].fitPoints.empty() && maps[0].holdoutPoints.empty());
    assert(maps[1].fitPoints.size() == 2U && maps[1].holdoutPoints.size() == 2U);
    std::size_t ownerCount = 0;
    for (const auto& map : maps) {
        assert(map.worldFromSubmap.isApprox(frames[ownerCount].worldFromFrame));
        assert(map.members.front().submapFromFrame.isIdentity());
        for (std::size_t index = 0; index < map.members.size(); ++index) {
            const auto& original = frames[ownerCount++];
            const auto& member = map.members[index];
            assert(member.sourceId == original.sourceId);
            assert(member.commitOrdinal == original.commitOrdinal);
            assert(member.holdout == (index % 2U != 0U));
            assert((map.worldFromSubmap * member.submapFromFrame).isApprox(original.worldFromFrame, 1.0e-5F));
            if (map.members.size() < 4U) continue;

            const Eigen::Vector3f point = Eigen::Isometry3f(member.submapFromFrame) * original.points.front();
            const auto contains = [&](const std::vector<Eigen::Vector3f>& observations) {
                return std::any_of(observations.begin(), observations.end(), [&](const Eigen::Vector3f& observation) {
                    return (observation - point).norm() < 1.0e-4F;
                });
            };
            assert(contains(member.holdout ? map.holdoutPoints : map.fitPoints));
            assert(!contains(member.holdout ? map.fitPoints : map.holdoutPoints));
        }
    }
    assert(ownerCount == frames.size());
    frames[4].sourceId = frames[3].sourceId;
    bool rejectedDuplicate = false;
    try {
        sealRevisitSubmaps(frames, 4U);
    } catch (const std::invalid_argument&) {
        rejectedDuplicate = true;
    }
    assert(rejectedDuplicate);
}

void checkExplicitSubmapOwnership()
{
    std::vector<RevisitFrame> frames;
    for (int i = 0; i < 18; ++i) {
        const auto step = static_cast<float>(i);
        const auto pose = revisitFixturePose({0.03F * step, 0.0F, 0.0F}, {1.0F, 0.0F, 0.0F}, 0.01F * step);
        frames.push_back({101 + i, 200U + static_cast<std::uint64_t>(i), pose.matrix(), {{0.0F, 0.0F, 50.0F}}});
    }
    const auto maps = sealRevisitSubmaps(frames, 8U, 0.45, {101, 109, 115});
    const std::array<std::size_t, 3> sizes{8U, 6U, 4U};
    assert(maps.size() == sizes.size());
    std::size_t index = 0;
    for (std::size_t block = 0; block < maps.size(); ++block) {
        const auto& map = maps[block];
        assert(map.id == static_cast<int>(block));
        assert(map.members.size() == sizes[block]);
        for (std::size_t i = 0; i < map.members.size(); ++i) {
            const auto& member = map.members[i];
            const auto& original = frames[index++];
            assert(member.sourceId == original.sourceId && member.commitOrdinal == original.commitOrdinal);
            assert(member.holdout == (i % 2U != 0U));
            assert((map.worldFromSubmap * member.submapFromFrame).isApprox(original.worldFromFrame, 1.0e-5F));
        }
    }
    assert(index == frames.size());

    const auto rejected = [&](const std::vector<int>& starts) {
        try {
            sealRevisitSubmaps(frames, 8U, 0.45, starts);
            return false;
        } catch (const std::invalid_argument&) {
            return true;
        }
    };
    assert(rejected({102, 109, 115}));      // Dropped prefix.
    assert(rejected({101, 109, 109, 115})); // Duplicate start.
    assert(rejected({101, 109, 119}));      // Not an accepted source.
    assert(rejected({101, 110, 115}));     // First window is too long.
    assert(rejected({101, 109, 116}));     // Last window is too short.

    for (std::size_t i = 8U; i < frames.size(); ++i) {
        ++frames[i].sourceId;
    }
    assert(rejected({101, 107, 115})); // Gap hidden inside a window.
    const auto gapped = sealRevisitSubmaps(frames, 8U, 0.45, {101, 110, 116});
    assert(gapped.size() == 3U);
    assert(gapped[0].members.back().sourceId == 108 && gapped[1].members.front().sourceId == 110);
}

enum class FixtureSurface { SameCrown, OtherCrown, Planar };

void addRevisitWindow(std::vector<RevisitFrame>& frames, int firstSource,
                      const Eigen::Isometry3f& trueAnchor,
                      const Eigen::Isometry3f& trackingError,
                      FixtureSurface surface)
{
    const std::array<Eigen::Vector3f, 3> centers{
        Eigen::Vector3f{0.0F, 0.0F, 53.0F},
        Eigen::Vector3f{3.6F, 0.0F, 48.0F},
        Eigen::Vector3f{0.0F, 3.6F, 48.0F}};
    for (int i = 0; i < 4; ++i) {
        const float step = static_cast<float>(i);
        const Eigen::Isometry3f actual = trueAnchor * revisitFixturePose(
            {0.21F * step, -0.08F * step, 0.11F * step}, {0.3F, 0.8F, 0.7F}, 0.027F * step);
        RevisitFrame frame;
        frame.sourceId = firstSource + i;
        frame.commitOrdinal = frames.size() + 1U;
        frame.worldFromFrame = (trackingError * actual).matrix();
        const Eigen::Isometry3f frameFromWorld = actual.inverse();
        const float phase = 0.014F * static_cast<float>((firstSource % 11) + i);
        const int patchCount = surface == FixtureSurface::Planar ? 1 : 3;
        for (int patch = 0; patch < patchCount; ++patch) {
            auto center = centers[patch];
            if (surface == FixtureSurface::OtherCrown) {
                // Keep a similar crown face but displace the distinct flanks.
                if (patch == 1) center += Eigen::Vector3f{2.9F, -1.7F, 1.9F};
                if (patch == 2) center += Eigen::Vector3f{-4.8F, 2.0F, -2.3F};
            }
            for (int col = -12; col <= 12; ++col) {
                for (int row = -11; row <= 11; ++row) {
                    const float u = 0.23F * static_cast<float>(col) + phase;
                    const float v = 0.24F * static_cast<float>(row) - 0.51F * phase;
                    const float height = surface == FixtureSurface::Planar ? 0.0F
                        : 0.075F * u * u - 0.048F * v * v + 0.028F * u * v +
                            (0.11F + 0.07F * static_cast<float>(patch)) * std::sin(u + 0.23F * v);
                    Eigen::Vector3f offset{u, v, height};
                    if (patch == 1) offset = {height, u, 0.82F * v};
                    if (patch == 2) offset = {0.76F * v, height, u};
                    frame.points.push_back(frameFromWorld * (center + offset));
                }
            }
        }
        frames.push_back(std::move(frame));
    }
}

AcceptedFrameRecord makeIncrementalRevisitRecord(const RevisitFrame& input)
{
    struct SurfaceBuffers {
        std::vector<float> xyz;
        std::vector<std::uint8_t> validity;
    };
    auto buffers = std::make_shared<SurfaceBuffers>();
    buffers->xyz.reserve(input.points.size() * 3U);
    buffers->validity.resize(input.points.size(), 1);
    for (const auto& point : input.points) {
        buffers->xyz.insert(buffers->xyz.end(), point.data(), point.data() + 3);
    }
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = input.sourceId;
    descriptor.extent.width = static_cast<int>(input.points.size());
    descriptor.extent.height = 1;
    descriptor.residency = FrameResidency::HostOnly;
    AcceptedFrameRecord record;
    record.commitOrdinal = input.commitOrdinal;
    record.frameId = input.sourceId;
    record.pose = input.worldFromFrame;
    record.decision = makeAcceptedDecision(record.frameId, record.pose);
    record.state = AcceptedFrameRecordState::Committed;
    record.frame = SurfaceFrame(descriptor, buffers);
    assert(record.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Positions, SurfaceScalarType::Float32,
        SurfaceTensorShape::image(1, descriptor.extent.width, 3),
        buffers->xyz.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(record.frame.storage().setTensor(SurfaceTensor::external(
        SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8,
        SurfaceTensorShape::image(1, descriptor.extent.width, 1),
        buffers->validity.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok);
    assert(record.frame.captureStorage(buffers) == TrackingStatusCode::Ok);
    return record;
}

void checkIncrementalRevisit(const std::vector<RevisitFrame>& frames)
{
    BatchEndLoopClosureOptions options;
    options.framesPerSubmap = 4U;
    options.enableRefusion = false;
    IncrementalLoopClosureWorker worker(options);
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto record = makeIncrementalRevisitRecord(frames[i]);
        assert(worker.ingest(record, record.pose).appended);
        auto window = worker.verifyPending();
        assert(worker.sealedSubmapCount() == (i + 1U) / 4U);
        assert(bool(window) == ((i + 1U) % 4U == 0));
        if (i + 1U == frames.size()) {
            const auto& newEdges = window->edges;
            assert(newEdges.size() == 1U);
            assert(newEdges.front().anchorCommitOrdinal == frames.front().commitOrdinal);
            assert(newEdges.front().currentCommitOrdinal == frames[i - 3U].commitOrdinal);
            assert(newEdges.front().observableDof == 6);
        } else {
            assert(!window || window->edges.empty());
        }
        // Retry cannot count toward a window or republish a previously admitted edge.
        assert(!worker.ingest(record, record.pose).appended);
        assert(!worker.verifyPending());
        assert(worker.sealedSubmapCount() == (i + 1U) / 4U);
    }
    const auto solved = worker.solve();
    assert(solved.optimized && solved.admittedEdges.size() == 1U);
    assert(solved.postLoopSurfaceErrorMaxMm < solved.preLoopSurfaceErrorMaxMm);
    assert(solved.optimizedPoses.size() == frames.size());
    assert(solved.optimizedPoses.back().first == frames.back().commitOrdinal);
}

void checkBackloggedRevisit(std::vector<RevisitFrame> frames)
{
    BatchEndLoopClosureOptions options;
    options.framesPerSubmap = 4U;
    options.enableRefusion = false;
    IncrementalLoopClosureWorker newest(options), batchFallback(options);
    std::vector<AcceptedFrameRecord> committed;
    const auto append = [&](const RevisitFrame& frame) {
        committed.push_back(makeIncrementalRevisitRecord(frame));
        const auto& record = committed.back();
        assert(batchFallback.ingest(record, record.pose).appended);
        return record;
    };
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto record = append(frames[i]);
        assert(newest.ingest(record, record.pose).appended);
        if (i < 12U) (void)newest.verifyPending();
    }
    {
        const FcgfRecoveryActivity inRecovery;
        assert(!newest.verifyPending());
    }
    // At two pending windows, the newest still finds the historical anchor.
    const auto current = newest.verifyPending();
    assert(current && current->submapIndex == 4U && current->skippedWindows == 1U);
    assert(current->edges.size() == 1U && current->edges[0].anchorSubmapId == 0 &&
           current->edges[0].currentSubmapId == 4 && current->edges[0].observableDof == 6);
    assert(!newest.hasPendingVerification() && newest.solve().optimized);

    // An extra window makes the known return window stale online. T6 still
    // independently seals and admits the skipped pair from all original frames.
    const auto tailPose = revisitFixturePose({70.0F, 10.0F, 0.F}, {0.F, 1.F, 0.F}, 0.F);
    const auto before = frames.size();
    addRevisitWindow(frames, frames.back().sourceId + 1, tailPose,
        Eigen::Isometry3f::Identity(), FixtureSurface::OtherCrown);
    for (std::size_t i = before; i < frames.size(); ++i) (void)append(frames[i]);
    const auto latest = batchFallback.verifyPending();
    assert(latest && latest->submapIndex == 5U && latest->skippedWindows == 5U);
    const auto final = runBatchEndLoopClosure(committed, options);
    assert(final.optimized && final.submapCount == batchFallback.sealedSubmapCount());
    assert(std::any_of(final.admittedEdges.begin(), final.admittedEdges.end(), [](const auto& edge) {
        return edge.anchorSubmapId == 0 && edge.currentSubmapId == 4;
    }));

    IncrementalLoopClosureWorker recoveryQueue(options);
    for (std::size_t i = 0; i < committed.size(); ++i) {
        const auto& record = committed[i];
        const int cutoff = (i == 15U || i == 19U) ? record.frameId - 4 : -1;
        const auto ingested = recoveryQueue.ingest(record, record.pose, {}, false, cutoff);
        assert(ingested.appended && ingested.recoveryWindowQueued == (cutoff >= 0));
    }
    // A second recovery cannot push the first one out of the online queue.
    const auto firstRecovery = recoveryQueue.verifyPending();
    const auto secondRecovery = recoveryQueue.verifyPending();
    assert(firstRecovery && firstRecovery->submapIndex == 3U && firstRecovery->skippedWindows == 3U);
    assert(secondRecovery && secondRecovery->submapIndex == 4U && secondRecovery->skippedWindows == 0U);
    assert(recoveryQueue.verifyPending()->submapIndex == 5U && !recoveryQueue.hasPendingVerification());
}

void checkTriggerPolicy()
{
    using Reason = OnlineTriggerReason;
    OnlineLoopOptions options;
    OnlineLoopMotion motion;
    AcceptedFrameRecord record;
    record.frameId = 101;
    motion.observe(record, false, options);
    record.frameId += 2;
    record.metrics.priorSource = MotionPriorSource::Reloc;
    assert(motion.observe(record, true, options).postRelocBeforeSource == -1);
    const auto breakSource = record.frameId;
    record.metrics.priorSource = MotionPriorSource::None;
    for (std::size_t i = 1; i <= options.postRelocStableFrames; ++i) {
        ++record.frameId;
        const auto hints = motion.observe(record, false, options);
        assert(hints.beginRecoveryWindow == (i == 1U));
        assert(hints.postRelocBeforeSource == (i == options.postRelocStableFrames ? breakSource : -1));
    }
    motion.recoveryWindowQueued();
    ++record.frameId;
    assert(motion.observe(record, false, options).postRelocBeforeSource == -1);
    record.recoveryEpisodeId = 123;
    ++record.frameId;
    assert(!motion.observe(record, false, options).beginRecoveryWindow); // no loss before routine marker
    record.recoveryEpisodeId = 0;
    ++record.frameId;
    assert(!motion.observe(record, false, options).beginRecoveryWindow);
    record.recoveryEpisodeId = 124;
    record.metrics.priorSource = MotionPriorSource::ParticleFallback;
    record.frameId += 2;
    motion.observe(record, true, options);
    record.recoveryEpisodeId = 0;
    record.metrics.priorSource = MotionPriorSource::None;
    for (std::size_t i = 0; i < options.postRelocStableFrames; ++i) {
        ++record.frameId;
        const auto hints = motion.observe(record, false, options);
        assert(!hints.beginRecoveryWindow && hints.postRelocBeforeSource == -1);
    }
    record.metrics.priorSource = MotionPriorSource::Reloc;
    record.frameId += 2;
    motion.observe(record, true, options);
    record.metrics.priorSource = MotionPriorSource::None;
    record.frameId += 2; // interrupted before a stable recovery window
    assert(!motion.observe(record, true, options).beginRecoveryWindow);

    options.driftBudgetFrames = 3U;
    options.driftBudgetPathMm = 10.0;
    options.driftBudgetRotationDeg = 45.0;
    options.idleConsecutiveFrames = 2U;
    motion = {};
    record.frameId = 1;
    motion.observe(record, false, options);
    assert(!motion.idle(options) && !motion.wantsDriftProbe(options));
    ++record.frameId;
    motion.observe(record, false, options);
    assert(!motion.idle(options) && !motion.wantsDriftProbe(options));
    ++record.frameId;
    motion.observe(record, false, options);
    assert(motion.idle(options) && motion.wantsDriftProbe(options));
    motion.probed();
    assert(!motion.wantsDriftProbe(options));
    motion.published();
    ++record.frameId;
    record.pose(0, 3) = 11.F;
    motion.observe(record, false, options);
    assert(!motion.idle(options) && motion.wantsDriftProbe(options)); // distance alone
    motion.published();
    ++record.frameId;
    record.pose.topLeftCorner<3, 3>() = Eigen::AngleAxisf(1.0F, Eigen::Vector3f::UnitZ()).toRotationMatrix();
    motion.observe(record, false, options);
    assert(!motion.idle(options) && motion.wantsDriftProbe(options)); // rotation alone
    motion.published();
    record.frameId += 2;
    record.pose = Eigen::Matrix4f::Identity();
    motion.observe(record, true, options);
    assert(!motion.idle(options) && !motion.wantsDriftProbe(options)); // don't budget pose jumps over loss

    using namespace std::chrono_literals;
    OnlineLoopTrigger trigger;
    const auto now = OnlineLoopTrigger::Time{} + 10s;
    OnlineRevisitWindow window;
    window.driftProbe = true;
    trigger.retain(window, options, now);
    assert(trigger.reason(options, true) == Reason::None); // probe/idle alone never solve
    auto& edge = window.edges.emplace_back();
    edge.anchorFrameId = 100;
    edge.currentFrameId = 160;
    edge.preSurfaceErrorMm = 0.2;
    window.driftProbe = false;
    trigger.retain(window, options, now);
    assert(trigger.reason(options, false) == Reason::None);
    assert(trigger.reason(options, true) == Reason::IdleOpportunistic);
    assert(trigger.due(Reason::IdleOpportunistic, options) == now + 350ms);
    trigger.attempted(now + 350ms);
    assert(trigger.reason(options, true) == Reason::None);
    window.driftProbe = true;
    trigger.retain(window, options, now + 400ms);
    assert(trigger.reason(options, true) == Reason::DriftBudgetProbe);
    assert(trigger.due(Reason::DriftBudgetProbe, options) == now + 2150ms);
    window.driftProbe = false;
    window.postRelocBeforeSource = 150;
    edge.preSurfaceErrorMm = 3.5;
    trigger.retain(window, options, now + 450ms);
    assert(trigger.reason(options, true) == Reason::PostRelocStitch);
    assert(trigger.due(Reason::PostRelocStitch, options) == now + 750ms); // urgent, still coalesces
    trigger.attempted(now + 750ms);
    window.postRelocBeforeSource = -1;
    window.sealFrame = 160;
    trigger.retain(window, options, now + 760ms);
    assert(trigger.seal.frame == 160);
    window.sealFrame = 168;
    window.corroboratedUrgentCorrection = true;
    trigger.retain(window, options, now + 780ms);
    assert(trigger.due(Reason::LoopClosureAuto, options) == now + 760ms);
    assert(trigger.seal.frame == 168);
}

void checkOnlineTriggerPublication(const std::vector<RevisitFrame>& frames, OnlineTriggerReason reason)
{
    OnlineLoopOptions settings;
    settings.enabled = true;
    settings.framesPerSubmap = 4U;
    settings.enableLoopClosureTrigger = false;
    settings.enablePostRelocTrigger = reason == OnlineTriggerReason::PostRelocStitch;
    settings.enableDriftBudgetTrigger = reason == OnlineTriggerReason::DriftBudgetProbe;
    settings.enableIdleOpportunisticTrigger = reason == OnlineTriggerReason::IdleOpportunistic;
    settings.postRelocStableFrames = 4U;
    settings.driftBudgetFrames = 17U;
    settings.idleConsecutiveFrames = 3U;
    settings.coalesceWindowMs = 0;
    BatchEndLoopClosureOptions batch;
    batch.framesPerSubmap = settings.framesPerSubmap;
    std::mutex mutex;
    std::condition_variable ready;
    std::vector<mastercontrol::OptimizationVisualEvent> events;
    TrackingV3OnlineLoop loop(settings, batch);
    loop.setOptimizationCallback([&](const auto& event) {
        const std::lock_guard<std::mutex> lock(mutex);
        events.push_back(event);
        ready.notify_all();
    });

    loop.resume();
    for (std::size_t i = 0; i < frames.size(); ++i) {
        auto record = makeIncrementalRevisitRecord(frames[i]);
        if (settings.enablePostRelocTrigger && i == frames.size() - 4U) {
            auto recoveryFrame = frames[i];
            --recoveryFrame.sourceId;
            auto recovered = makeIncrementalRevisitRecord(recoveryFrame);
            loop.notifyTrackingOutcome(false, true);
            recovered.metrics.priorSource = MotionPriorSource::Reloc;
            loop.notifyTrackingOutcome(true, true);
            loop.enqueue(std::move(recovered));
        }
        if (settings.enablePostRelocTrigger && i >= frames.size() - 4U) ++record.commitOrdinal;
        loop.notifyTrackingOutcome(true, i > 0);
        loop.enqueue(std::move(record));
    }
    if (settings.enableIdleOpportunisticTrigger) {
        auto still = frames.back();
        for (std::size_t i = 0; i < settings.idleConsecutiveFrames; ++i) {
            ++still.sourceId;
            ++still.commitOrdinal;
            loop.enqueue(makeIncrementalRevisitRecord(still));
        }
    }
    std::unique_lock<std::mutex> lock(mutex);
    const bool published = ready.wait_for(lock, std::chrono::seconds(5), [&] { return !events.empty(); });
    if (!published) std::fprintf(stderr, "No online event for %s\n", onlineTriggerName(reason));
    assert(published);
    assert(events.front().triggerReason == onlineTriggerName(reason));
    assert(events.front().loopEdges.size() == 1U);
    assert(events.front().postMaxSurfaceErrMm < events.front().preMaxSurfaceErrMm);
}

void checkOnlineWorkerPublication(const std::vector<RevisitFrame>& frames)
{
    std::mutex mutex;
    std::condition_variable ready;
    mastercontrol::FramePointCloudEvent lastFrame;
    std::vector<mastercontrol::OptimizationVisualEvent> events;
    constexpr auto timeout = std::chrono::seconds(5);
    bool releaseFirstCallback = false;
    bool firstCallbackEntered = false;
    std::vector<AcceptedFrameRecord> records;
    for (const auto& frame : frames) records.push_back(makeIncrementalRevisitRecord(frame));

    OnlineLoopOptions settings;
    settings.enabled = true;
    settings.minNewEdgesToTrigger = 1U;
    settings.coalesceWindowMs = 0;
    settings.cooldownMs = 0;
    BatchEndLoopClosureOptions batch;
    batch.framesPerSubmap = 4U;
    TrackingV3OnlineLoop loop(settings, batch);
    loop.setFrameCallback([&](const auto& frame) {
        std::unique_lock<std::mutex> lock(mutex);
        if (!firstCallbackEntered) {
            firstCallbackEntered = true;
            ready.notify_all();
            assert(ready.wait_for(lock, timeout * 2, [&] { return releaseFirstCallback; }));
        }
        if (lastFrame.sessionEpoch == frame.sessionEpoch) {
            assert(frame.commitOrdinal > lastFrame.commitOrdinal);
            assert(frame.globalVersion >= lastFrame.globalVersion);
        }
        lastFrame = frame;
        ready.notify_all();
    });
    loop.setOptimizationCallback([&](const auto& event) {
        const std::lock_guard<std::mutex> lock(mutex);
        assert(lastFrame.sessionEpoch == event.sessionEpoch);
        assert(lastFrame.globalVersion == event.oldGlobalVersion);
        assert(lastFrame.commitOrdinal >= event.snapshotCommitOrdinal);
        events.push_back(event);
        ready.notify_all();
    });
    const auto awaitOptimization = [&](std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex);
        assert(ready.wait_for(lock, timeout, [&] { return events.size() >= count; }));
        return events[count - 1U];
    };

    loop.resume();
    {
        // Frame delivery must start even when a foreground FCGF recovery
        // prevents the detector from consuming its first record.
        FcgfRecoveryActivity recovery;
        loop.enqueue(records.front());
        std::unique_lock<std::mutex> lock(mutex);
        assert(ready.wait_for(lock, timeout, [&] { return firstCallbackEntered; }));
    }
    for (std::size_t i = 1; i < records.size(); ++i) loop.enqueue(records[i]);
    // The real verifier and solver must run even though the publisher has not
    // finished delivering the first frame. The version is queued behind all old frames.
    BatchEndLoopClosureResult whilePublisherBlocked;
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
        loop.copyLastOnlinePoses(records, whilePublisherBlocked);
        if (!whilePublisherBlocked.optimizedPoses.empty()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (std::chrono::steady_clock::now() < deadline);
    assert(whilePublisherBlocked.optimizedPoses.size() == records.size());
    {
        const std::lock_guard<std::mutex> lock(mutex);
        assert(events.empty());
        releaseFirstCallback = true;
        ready.notify_all();
    }

    const auto optimized = awaitOptimization(1U);
    assert(optimized.triggerReason == "LoopClosureAuto");
    assert(optimized.oldGlobalVersion == 0U && optimized.newGlobalVersion == 1U);
    assert(optimized.snapshotCommitOrdinal == frames.back().commitOrdinal);
    assert(optimized.loopEdges.size() == 1U);
    assert(optimized.postMaxSurfaceErrMm < optimized.preMaxSurfaceErrMm);
    assert(optimized.frameUpdates.size() == frames.size());
    assert(optimized.frameUpdates.back().commitOrdinal == frames.back().commitOrdinal);
    const auto& cursor = optimized.frameUpdates[frames.size() - 1U];
    assert(cursor.oldPose.isApprox(frames.back().worldFromFrame, 1.e-5F));
    assert(cursor.surfaceDeltaMm > 0.05F);

    auto tail = frames.back();
    ++tail.commitOrdinal;
    ++tail.sourceId;
    const auto localMotion = revisitFixturePose(
        {1.3F, 0.4F, -0.8F}, {1.0F, 0.0F, 0.0F}, -0.1F);
    tail.worldFromFrame = (Eigen::Isometry3f(cursor.oldPose) * localMotion).matrix();
    const Eigen::Matrix4f expectedTail = (Eigen::Isometry3f(cursor.newPose) * localMotion).matrix();
    loop.enqueue(makeIncrementalRevisitRecord(tail));
    {
        std::unique_lock<std::mutex> lock(mutex);
        assert(ready.wait_for(lock, timeout, [&] { return lastFrame.commitOrdinal == tail.commitOrdinal; }));
        assert(lastFrame.sessionEpoch == optimized.sessionEpoch && lastFrame.globalVersion == 1U);
        assert(lastFrame.worldPose.isApprox(expectedTail, 1.e-5F));
        assert(!lastFrame.pointsCam.empty());
    }

    assert(loop.suspend(5000));
    BatchEndLoopClosureResult final;
    final.optimized = true;
    for (const auto& frame : optimized.frameUpdates) {
        final.optimizedPoses.emplace_back(frame.commitOrdinal, frame.newPose);
    }
    Eigen::Matrix4f finalTail = expectedTail;
    finalTail(0, 3) += 0.4F;
    final.optimizedPoses.emplace_back(tail.commitOrdinal, finalTail);
    loop.publishFinal(std::move(final), tail.worldFromFrame);
    assert(loop.drainFinal(5000));
    const auto finalized = awaitOptimization(2U);
    assert(finalized.triggerReason == "BatchEnd");
    assert(finalized.sessionEpoch == optimized.sessionEpoch);
    assert(finalized.oldGlobalVersion == 1U && finalized.newGlobalVersion == 2U);
    assert(finalized.snapshotCommitOrdinal == tail.commitOrdinal);
    assert(finalized.frameUpdates.back().oldPose.isApprox(expectedTail, 1.e-5F));
    assert(finalized.frameUpdates.back().newPose.isApprox(finalTail, 1.e-5F));

    TrackingV3OnlineLoop cleared(OnlineLoopOptions{}, BatchEndLoopClosureOptions{});
    loop.copyCallbacksTo(cleared);
    cleared.resume();
    cleared.enqueue(makeIncrementalRevisitRecord(frames.front()));
    {
        std::unique_lock<std::mutex> lock(mutex);
        assert(ready.wait_for(lock, timeout, [&] {
            return lastFrame.commitOrdinal == frames.front().commitOrdinal &&
                lastFrame.sessionEpoch != optimized.sessionEpoch;
        }));
        assert(lastFrame.globalVersion == 0U);
    }
}

void checkOnlinePosePublication()
{
    const OnlineLoopSolveStamp solve{3U, 5U, 2U, 40U};
    assert(canPublishOnlineLoop(solve, {3U, 5U, 2U, 46U}));
    assert(!canPublishOnlineLoop(solve, {4U, 5U, 2U, 46U})); // New scan, same frame IDs.
    assert(!canPublishOnlineLoop(solve, {3U, 6U, 2U, 46U})); // Lifecycle invalidation.
    assert(!canPublishOnlineLoop(solve, {3U, 5U, 3U, 46U})); // Already superseded.
    assert(!canPublishOnlineLoop(solve, {3U, 5U, 2U, 39U}));
    assert(!canPublishOnlineLoop({3U, 5U, 2U, 0U}, {3U, 5U, 2U, 46U}));

    const auto localCursor = revisitFixturePose(
        {4.0F, -2.0F, 7.0F}, {0.0F, 1.0F, 0.0F}, 0.3F);
    const auto publishedCursor = revisitFixturePose(
        {1.0F, 2.0F, 3.0F}, {0.0F, 0.0F, 1.0F}, 0.6F);
    const auto motionAfterCursor = revisitFixturePose(
        {1.3F, 0.4F, -0.8F}, {1.0F, 0.0F, 0.0F}, -0.1F);
    const auto localTail = localCursor * motionAfterCursor;
    const auto expectedTail = publishedCursor * motionAfterCursor;
    const Eigen::Matrix4f correction = onlineLoopTailCorrection(
        localCursor.matrix(), publishedCursor.matrix());
    assert((correction * localTail.matrix()).isApprox(expectedTail.matrix(), 1.0e-5F));

    const auto nextPublishedCursor = revisitFixturePose(
        {-3.0F, 5.0F, 2.0F}, {1.0F, 0.0F, 0.0F}, 0.4F);
    const auto nextExpectedTail = nextPublishedCursor * motionAfterCursor;
    const Eigen::Matrix4f nextCorrection = onlineLoopTailCorrection(
        localCursor.matrix(), nextPublishedCursor.matrix());
    assert((nextCorrection * localTail.matrix()).isApprox(nextExpectedTail.matrix(), 1.0e-5F));
}

void runSubmapRevisitContract()
{
    checkSubmapOwnership();
    checkExplicitSubmapOwnership();
    const Eigen::Isometry3f identity = Eigen::Isometry3f::Identity();
    const auto anchor = revisitFixturePose({-0.8F, 0.3F, 0.7F}, {0.5F, 0.8F, 0.35F}, 0.12F);
    const auto current = revisitFixturePose({0.4F, -0.5F, 0.6F}, {0.2F, 0.7F, 1.0F}, -0.10F);
    const Eigen::Vector3f toothCenter{0.0F, 0.0F, 48.5F};
    auto drift = revisitFixturePose({0.33F, -0.18F, 0.28F}, {0.7F, 0.2F, 1.0F}, 0.047F);
    drift.translation() += toothCenter - drift.linear() * toothCenter;

    std::vector<RevisitFrame> frames;
    addRevisitWindow(frames, 101, anchor, identity, FixtureSurface::SameCrown);
    addRevisitWindow(frames, 132, current, drift, FixtureSurface::SameCrown);
    const auto submaps = sealRevisitSubmaps(frames, 4U);
    const auto verified = evaluateRevisitCandidates(submaps);
    assert(verified.size() == 1U);
    const auto& edge = verified.front();
    assert(edge.anchorId == submaps.front().id && edge.currentId == submaps.back().id && edge.rank == 1U);
    if (!edge.accepted) {
        std::fprintf(stderr, "Synthetic revisit rejected: %s, dof=%d, agreement=%.3f deg / %.3f mm, coverage=%.3f/%.3f\n",
                     edge.reason, edge.observableDof, edge.cycleAngleDeg, edge.cycleAtTargetMm,
                     edge.forward.coverage, edge.reverse.coverage);
    }
    assert(edge.accepted && std::string_view{edge.reason} == "independent_geometry_passed");
    assert(edge.observableDof == 6 && edge.observabilityEigenvalues.minCoeff() > 0.0);
    assert(edge.forward.coverage > 0.90 && edge.reverse.coverage > 0.90);
    assert(edge.information.allFinite() && edge.information.diagonal().minCoeff() > 0.0);
    assert(std::string_view{edge.chronologyStatus} == "departure_unproven");

    // Verify direction and improvement at the tooth, not at the camera origin.
    const Eigen::Isometry3d expected((anchor.inverse() * current).matrix().cast<double>());
    const Eigen::Isometry3d measured(edge.anchorFromCurrent);
    const Eigen::Isometry3d seed(edge.predictedAnchorFromCurrent);
    const Eigen::Vector3d landmark = (current.inverse() * toothCenter).cast<double>();
    const auto seedError = (seed * landmark - expected * landmark).norm();
    const auto error = (measured * landmark - expected * landmark).norm();
    const auto angle = Eigen::AngleAxisd(expected.linear().transpose() * measured.linear()).angle();
    assert(seedError > 0.3 && error < 0.12 && error < 0.4 * seedError && angle < 0.025);

    // Held observations can score the supplied measurement, but cannot fix it.
    const auto fixed = checkFixedRevisitPose(frames[4].points, frames[0].points, expected.matrix());
    assert(fixed.passed && fixed.forwardObservableDof == 6 && fixed.reverseObservableDof == 6);
    Eigen::Matrix4d wrongFixedPose = expected.matrix();
    wrongFixedPose(0, 3) += 12.0;
    const auto wrongFixed = checkFixedRevisitPose(frames[4].points, frames[0].points, wrongFixedPose);
    assert(!wrongFixed.passed && std::string_view{wrongFixed.reason} == "insufficient_independent_holdout");

    // Keep the fitted geometry and true relative poses but move the frozen
    // world placement out of capture. A camera-space seed from non-anchor
    // fitting members can start refinement without changing the baseline.
    auto displaced = submaps;
    displaced[1].worldFromSubmap(0, 3) += 35.0F;
    const auto& memberA = displaced[0].members[2];
    const auto& memberC = displaced[1].members[2];
    const Eigen::Isometry3d fromA(memberA.submapFromFrame.cast<double>());
    const Eigen::Isometry3d fromC(memberC.submapFromFrame.cast<double>());
    const Eigen::Matrix4d cameraSeed = (fromA.inverse() * expected * fromC).matrix();
    auto reflectedSeed = cameraSeed;
    reflectedSeed.col(0) *= -1.0;
    const auto seeded = evaluateRevisitProposals(displaced, {
        {memberA.sourceId, memberC.sourceId, 1U, cameraSeed},
        {memberA.sourceId, 206, 1U, cameraSeed},
        {memberA.sourceId, displaced[1].members[1].sourceId, 1U, cameraSeed},
        {memberA.sourceId, memberC.sourceId, 2U, reflectedSeed},
    });
    assert(seeded.size() == 4U && seeded[0].accepted);
    const Eigen::Matrix4d displacedPrediction =
        (Eigen::Isometry3d(displaced[0].worldFromSubmap.cast<double>()).inverse() *
         Eigen::Isometry3d(displaced[1].worldFromSubmap.cast<double>())).matrix();
    assert(seeded[0].predictedAnchorFromCurrent.isApprox(displacedPrediction, 1e-12));
    assert(seeded[0].predictedForward.coverage == 0.0 && seeded[0].predictedReverse.coverage == 0.0);
    assert((Eigen::Isometry3d(seeded[0].anchorFromCurrent) * landmark - expected * landmark).norm() < 0.12);
    assert(std::string_view{seeded[0].chronologyStatus} == "departure_unproven");
    assert(!seeded[1].accepted && seeded[1].currentId == -1 &&
           std::string_view{seeded[1].reason} == "missing_accepted_observation");
    assert(!seeded[2].accepted && std::string_view{seeded[2].reason} == "proposal_uses_holdout_observation");
    assert(!seeded[3].accepted && std::string_view{seeded[3].reason} == "invalid_coarse_proposal");

    auto overlap = submaps;
    for (auto& member : overlap.back().members) member.sourceId -= 30;
    assert(evaluateRevisitCandidates(overlap).empty());

    // A time gap between two verified windows need not be an actual return.
    // Keep the same surface in view for a full intervening sweep.
    frames.clear();
    for (int source = 101; source < 125; source += 4) {
        addRevisitWindow(frames, source, anchor, identity, FixtureSurface::SameCrown);
    }
    const auto verifyOnline = [](const auto& submaps) {
        const std::deque<RevisitSubmap> live(submaps.begin(), submaps.end());
        IncrementalRevisitVerifier verifier(live);
        return verifier.verifyWindow(live.size() - 1U, {}, true);
    };
    const auto continuousSubmaps = sealRevisitSubmaps(frames, 4U);
    const auto continuous = evaluateRevisitCandidates(continuousSubmaps);
    assert(continuous.size() == 1U && continuous.front().accepted);
    assert(std::string_view{continuous.front().chronologyStatus} == "continuous_support");
    assert(!continuous.front().admittedFactor);
    assert(continuous.front().interveningWindows == 4U && continuous.front().jointlyVisibleWindows == 4U);
    const auto continuousOnline = verifyOnline(continuousSubmaps);
    assert(continuousOnline.size() == 1U && !continuousOnline.front().admittedFactor);

    // Loss of valid observations cannot manufacture positive departure evidence.
    for (auto& frame : frames) {
        if (frame.sourceId >= 109 && frame.sourceId <= 112) frame.points.clear();
    }
    const auto unknownSubmaps = sealRevisitSubmaps(frames, 4U);
    const auto unknown = evaluateRevisitCandidates(unknownSubmaps);
    assert(unknown.size() == 1U && unknown.front().accepted);
    assert(std::string_view{unknown.front().chronologyStatus} == "departure_unproven");
    assert(!unknown.front().admittedFactor);
    assert(unknown.front().interveningWindows == 4U && unknown.front().jointlyVisibleWindows == 3U);
    const auto unknownOnline = verifyOnline(unknownSubmaps);
    assert(unknownOnline.size() == 1U && !unknownOnline.front().admittedFactor);

    // 真实离开至远处其他牙区采集表面并重返原牙冠时，判定 departed_and_returned 并准入因子
    frames.clear();
    addRevisitWindow(frames, 101, anchor, identity, FixtureSurface::SameCrown);
    for (int k = 0; k < 3; ++k) {
        const Eigen::Vector3f worldShift{24.0F + 6.0F * static_cast<float>(k), -4.0F, 2.0F};
        auto awayPose = anchor;
        awayPose.translation() += worldShift;
        const std::size_t before = frames.size();
        addRevisitWindow(frames, 105 + 4 * k, awayPose, identity, FixtureSurface::OtherCrown);
        // 将中间窗口观测到的表面同样平移至远处牙区，模拟扫描头真正拍到其他区域硬组织
        for (std::size_t idx = before; idx < frames.size(); ++idx) {
            const Eigen::Isometry3f camPose(frames[idx].worldFromFrame);
            for (auto& pt : frames[idx].points) {
                pt = camPose.inverse() * (camPose * pt + worldShift);
            }
        }
    }
    addRevisitWindow(frames, 121, current, drift, FixtureSurface::SameCrown);
    const auto departedSubmaps = sealRevisitSubmaps(frames, 4U);
    const auto departed = evaluateRevisitCandidates(departedSubmaps);
    const auto departedOnline = verifyOnline(departedSubmaps);
    bool foundAdmittedReturn = false;
    for (const auto& cand : departed) {
        if (cand.anchorId == 0 && cand.currentId == 4) {
            assert(cand.accepted && cand.admittedFactor);
            assert(std::string_view{cand.chronologyStatus} == "departed_and_returned");
            assert(cand.awayObservedWindows >= 2U && cand.maxInterveningExcursionMm >= 15.0);
            const auto live = std::find_if(departedOnline.begin(), departedOnline.end(), [&](const auto& edge) {
                return edge.anchorId == cand.anchorId && edge.currentId == cand.currentId;
            });
            assert(live != departedOnline.end() && live->admittedFactor);
            assert(live->observableDof == cand.observableDof &&
                   live->anchorFromCurrent.isApprox(cand.anchorFromCurrent, 1e-12) &&
                   std::abs(live->forward.p95MatchedMm - cand.forward.p95MatchedMm) < 1e-12 &&
                   std::abs(live->reverse.p95MatchedMm - cand.reverse.p95MatchedMm) < 1e-12);
            foundAdmittedReturn = true;
        } else {
            assert(!cand.admittedFactor);
        }
    }
    assert(foundAdmittedReturn);
    checkIncrementalRevisit(frames);
    checkBackloggedRevisit(frames);
    checkTriggerPolicy();
    checkOnlineTriggerPublication(frames, OnlineTriggerReason::PostRelocStitch);
    checkOnlineTriggerPublication(frames, OnlineTriggerReason::DriftBudgetProbe);
    checkOnlineTriggerPublication(frames, OnlineTriggerReason::IdleOpportunistic);
    checkOnlineWorkerPublication(frames);

    // 验证对称错牙位假回环拦截（端到端 BatchEndLoopClosure）：
    // 在 50 mm / 32° 对称位置植入相同几何牙冠产生局部验边通过的假边，确认 PCM 精确剔除且真边仍精准收敛。
    {
        std::vector<RevisitFrame> symFrames;
        const Eigen::Isometry3f leftAnchor = anchor;
        // 构造 +50 mm, 32° 对称位姿，保持相机局部观测点云与左侧完全一致以诱发对称误召回
        const Eigen::Isometry3f symOffset =
            revisitFixturePose({50.0F, -5.0F, -4.0F}, {0.0F, 0.0F, 1.0F}, 0.56F);

        addRevisitWindow(symFrames, 201, leftAnchor, identity, FixtureSurface::SameCrown);
        // 中间离开一段距离
        for (int k = 0; k < 2; ++k) {
            auto midPose = leftAnchor;
            midPose.translation() += Eigen::Vector3f{24.0F + 10.0F * static_cast<float>(k), -6.0F, 2.0F};
            const std::size_t prevSize = symFrames.size();
            addRevisitWindow(symFrames, 205 + 4 * k, midPose, identity, FixtureSurface::OtherCrown);
            for (std::size_t idx = prevSize; idx < symFrames.size(); ++idx) {
                const Eigen::Isometry3f camPose(symFrames[idx].worldFromFrame);
                const Eigen::Vector3f shift{24.0F + 10.0F * static_cast<float>(k), -6.0F, 2.0F};
                for (auto& pt : symFrames[idx].points) {
                    pt = camPose.inverse() * (camPose * pt + shift);
                }
            }
        }
        // 植入右侧对称磨牙窗口（局部特征与窗口 0 同源，但世界坐标在 50 mm 外）
        const std::size_t symStart = symFrames.size();
        addRevisitWindow(symFrames, 213, leftAnchor, identity, FixtureSurface::SameCrown);
        for (std::size_t idx = symStart; idx < symFrames.size(); ++idx) {
            symFrames[idx].worldFromFrame = (symOffset * Eigen::Isometry3f(symFrames[idx].worldFromFrame)).matrix();
        }
        // 再离开回到左侧
        for (int k = 0; k < 2; ++k) {
            auto backMid = leftAnchor;
            backMid.translation() += Eigen::Vector3f{28.0F - 6.0F * static_cast<float>(k), 8.0F, -2.0F};
            const std::size_t prevSize = symFrames.size();
            addRevisitWindow(symFrames, 217 + 4 * k, backMid, identity, FixtureSurface::OtherCrown);
            for (std::size_t idx = prevSize; idx < symFrames.size(); ++idx) {
                const Eigen::Isometry3f camPose(symFrames[idx].worldFromFrame);
                const Eigen::Vector3f shift{28.0F - 6.0F * static_cast<float>(k), 8.0F, -2.0F};
                for (auto& pt : symFrames[idx].points) {
                    pt = camPose.inverse() * (camPose * pt + shift);
                }
            }
        }
        // 首先检验仅含孤立 50 mm 假回环时，连续轨迹物理先验将其拦截而不强拉变形
        std::vector<AcceptedFrameRecord> isolatedRecords;
        isolatedRecords.reserve(symFrames.size());
        for (const auto& f : symFrames) {
            isolatedRecords.push_back(makeIncrementalRevisitRecord(f));
        }
        BatchEndLoopClosureOptions loopOpts;
        loopOpts.framesPerSubmap = 4U;
        loopOpts.enableRefusion = false;
        const auto isolatedRes = runBatchEndLoopClosure(isolatedRecords, loopOpts);
        assert(!isolatedRes.optimized);
        assert(isolatedRes.maxPoseTranslationDeltaMm < 1.0);

        // 追加真实重访左侧锚点（带真实漂移 ~1.5 mm）的两组窗口，确认 PCM 剔除对称假边并精确拉合真回环
        addRevisitWindow(symFrames, 225, leftAnchor, drift, FixtureSurface::SameCrown);
        addRevisitWindow(symFrames, 229, leftAnchor, drift, FixtureSurface::SameCrown);
        std::vector<AcceptedFrameRecord> mixedRecords;
        mixedRecords.reserve(symFrames.size());
        for (const auto& f : symFrames) {
            mixedRecords.push_back(makeIncrementalRevisitRecord(f));
        }
        const auto mixedRes = runBatchEndLoopClosure(mixedRecords, loopOpts);
        assert(mixedRes.optimized);
        assert(mixedRes.postLoopSurfaceErrorMaxMm < 0.2);
        assert(mixedRes.maxPoseTranslationDeltaMm < 3.0);
        for (const auto& edge : mixedRes.admittedEdges) {
            assert(edge.anchorFrameId != 213 && edge.currentFrameId != 213);
        }
    }

    frames.clear();
    addRevisitWindow(frames, 101, anchor, identity, FixtureSurface::SameCrown);
    addRevisitWindow(frames, 132, current, drift, FixtureSurface::OtherCrown);
    const auto wrongTooth = evaluateRevisitCandidates(sealRevisitSubmaps(frames, 4U));
    assert(wrongTooth.size() == 1U && wrongTooth.front().coarseOverlap > 0.15);
    assert(!wrongTooth.front().accepted && wrongTooth.front().information.isZero());

    frames.clear();
    addRevisitWindow(frames, 101, anchor, identity, FixtureSurface::Planar);
    addRevisitWindow(frames, 132, current, drift, FixtureSurface::Planar);
    const auto planar = evaluateRevisitCandidates(sealRevisitSubmaps(frames, 4U));
    assert(planar.size() == 1U && planar.front().coarseOverlap > 0.9);
    assert(!planar.front().accepted && std::string_view{planar.front().reason} == "weak_fit_directions");
    assert(planar.front().observableDof < 6 && planar.front().information.isZero());
    const auto fixedPlanar = checkFixedRevisitPose(frames[4].points, frames[0].points, expected.matrix());
    assert(!fixedPlanar.passed && std::string_view{fixedPlanar.reason} == "weak_fixed_pose_directions");
    assert(fixedPlanar.forward.coverage >= 0.75 && fixedPlanar.reverse.coverage >= 0.75 &&
           fixedPlanar.forwardObservableDof < 6 && fixedPlanar.reverseObservableDof < 6);

    // Reference normals follow a tilted observed plane. A line with plenty
    // of input points still has no local surface normal to offer the ICP.
    const auto planes = estimateRevisitTargetPlanes(frames[0].points);
    const Eigen::Vector3f expectedNormal = anchor.linear().transpose() * Eigen::Vector3f::UnitZ();
    assert(planes.testedPoints >= planes.points.size() && planes.points.size() >= 80U);
    assert(planes.normals.size() == planes.points.size());
    for (const auto& normal : planes.normals) {
        assert(std::abs(normal.dot(expectedNormal)) > 0.999F);
    }
    std::vector<Eigen::Vector3f> line;
    for (int i = 0; i < 100; ++i) line.emplace_back(0.25F * i, 2.0F, 50.0F);
    const auto unsupported = estimateRevisitTargetPlanes(line);
    assert(unsupported.testedPoints >= 80U && unsupported.points.empty() && unsupported.normals.empty());

    frames.clear();
    addRevisitWindow(frames, 101, anchor, identity, FixtureSurface::SameCrown);
    addRevisitWindow(frames, 105, current, identity, FixtureSurface::OtherCrown);
    const auto adjacent = sealRevisitSubmaps(frames, 4U);
    assert(adjacent.size() == 2U && evaluateRevisitCandidates(adjacent).empty());
}

} // namespace

void runTrackingV3GraphOptimizationContract()
{
    runSubmapRevisitContract();
    checkOnlinePosePublication();
    const AcceptedFrameRecord first = makeRecord(1U, 101, 0.0F);
    const GraphFrameSnapshot firstSnapshot =
        makeGraphFrameSnapshot(first, nullptr);
    assert(firstSnapshot.commitOrdinal == 1U);
    assert(firstSnapshot.frameId == 101);
    assert(firstSnapshot.retainedFrame.handle());
    assert(firstSnapshot.retainedFrameHasOwnedStorage);
    assert(firstSnapshot.predecessorContinuity ==
           PredecessorContinuity::Unknown);
    assert(firstSnapshot.nodeAdmission ==
           GraphNodeAdmissionReason::FirstNode);
    assert(firstSnapshot.mapIntegration.frameValidPointCount == 1U);
    assert(firstSnapshot.mapIntegration.orderedReferenceNativeViewKind ==
           ReferenceNativeViewKind::LegacyPointImage);

    const AcceptedFrameRecord second = makeRecord(2U, 102, 5.0F);
    const GraphFrameSnapshot secondSnapshot =
        makeGraphFrameSnapshot(second, &firstSnapshot);
    assert(secondSnapshot.predecessorContinuity ==
           PredecessorContinuity::Continuous);
    const auto sequential = makeSequentialEdgeFact(firstSnapshot, secondSnapshot);
    assert(sequential.has_value());
    assert(sequential->from.commitOrdinal == 1U);
    assert(sequential->to.commitOrdinal == 2U);
    assert(sequential->relativePoseValid);
    assert(sequential->relativePose(0, 3) == 5.0F);

    const AcceptedFrameRecord recovery = makeRecord(3U, 103, 9.0F, 88U);
    const GraphFrameSnapshot recoverySnapshot =
        makeGraphFrameSnapshot(recovery, &secondSnapshot);
    assert(recoverySnapshot.predecessorContinuity ==
           PredecessorContinuity::RecoveryGap);
    assert(recoverySnapshot.nodeAdmission ==
           GraphNodeAdmissionReason::RecoveryFrame);
    assert(!makeSequentialEdgeFact(secondSnapshot, recoverySnapshot).has_value());

    OptimizationScheduler emptyScheduler;
    const auto emptyPoll = emptyScheduler.pollRequest();
    assert(emptyPoll);
    assert(!emptyPoll.value.has_value());

    OptimizationScheduler continuousScheduler;
    assert(continuousScheduler.setOptimizationMode(OptimizationMode::Mode10) ==
           TrackingStatusCode::Ok);
    assert(continuousScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(continuousScheduler.snapshots().size() == 1U);
    assert(continuousScheduler.currentEpoch().generation == 1U);
    auto continuousRequest = continuousScheduler.pollRequest();
    assert(continuousRequest);
    assert(continuousRequest.value.has_value());
    assert(continuousRequest.value->kind ==
           OptimizationRequestKind::Continuous);
    assert(continuousRequest.value->state ==
           OptimizationRequestState::Queued);
    assert(continuousScheduler.pollRequest().value == std::nullopt);

    OptimizationScheduler admissionScheduler;
    for (uint64_t ordinal = 1U; ordinal <= 17U; ++ordinal) {
        const AcceptedFrameRecord record =
            makeRecord(ordinal,
                       static_cast<int>(100U + ordinal),
                       static_cast<float>(ordinal));
        assert(admissionScheduler.notifyFrameAccepted(
                   record, record.decision, record.metrics) ==
               TrackingStatusCode::Ok);
    }
    assert(admissionScheduler.snapshots().front().nodeAdmission ==
           GraphNodeAdmissionReason::FirstNode);
    assert(admissionScheduler.snapshots()[15U].nodeAdmission ==
           GraphNodeAdmissionReason::None);
    assert(admissionScheduler.snapshots()[16U].nodeAdmission ==
           GraphNodeAdmissionReason::PeriodicGap);

    OptimizationScheduler overflowScheduler(2U, 2U);
    assert(overflowScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.notifyFrameAccepted(
               recovery, recovery.decision, recovery.metrics) == TrackingStatusCode::Ok);
    assert(overflowScheduler.snapshots().size() == 2U);
    assert(overflowScheduler.currentEpoch().needsResync);
    assert(overflowScheduler.backlogOverflowCount() == 1U);
    assert(overflowScheduler.sequentialEdges().size() == 1U);
    assert(overflowScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto overflowOptimization =
        overflowScheduler.runNextOptimizationCycle();
    assert(overflowOptimization);
    assert(overflowOptimization.value.has_value());
    assert(overflowOptimization.value->status ==
           TrackingStatusCode::InvalidInput);
    assert(overflowOptimization.value->backend ==
           OptimizationBackendKind::ShadowLocal);
    assert(overflowOptimization.value->fallbackUsed);
    assert(overflowOptimization.value->fallbackReason ==
           OptimizationFallbackReason::ExternalBackendUnavailable);
    assert(overflowOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NeedsResync);
    assert(!overflowOptimization.value->externalSolverInputReady);
    assert(!overflowScheduler.lastOptimizedPoseOverlay().has_value());
    assert(overflowScheduler.lastRequestState() ==
           OptimizationRequestState::Rejected);

    OptimizationScheduler emptyGraphScheduler;
    assert(emptyGraphScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto emptyGraphOptimization =
        emptyGraphScheduler.runNextOptimizationCycle();
    assert(emptyGraphOptimization);
    assert(emptyGraphOptimization.value.has_value());
    assert(emptyGraphOptimization.value->status ==
           TrackingStatusCode::InvalidInput);
    assert(emptyGraphOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::EmptyGraph);
    assert(!emptyGraphOptimization.value->externalSolverInputReady);
    assert(!emptyGraphScheduler.lastOptimizedPoseOverlay().has_value());

    OptimizationScheduler requestScheduler(8U, 2U);
    assert(requestScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd,
               requestScheduler.currentEpoch().generation + 1U,
               false) == TrackingStatusCode::InvalidInput);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Stale);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 1U);
    assert(requestScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd,
               2U,
               false) == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 2U);
    assert(requestScheduler.requestOptimization(
               OptimizationRequestKind::Continuous) == TrackingStatusCode::ComputeFailed);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Rejected);
    assert(requestScheduler.notifyStopRequested() == TrackingStatusCode::Ok);
    assert(requestScheduler.requestQueueSize() == 0U);
    assert(requestScheduler.lastRequestState() ==
           OptimizationRequestState::Cancelled);

    const AcceptedFrameRecord third = makeRecord(3U, 103, 20.0F);
    const GraphFrameSnapshot thirdSnapshot =
        makeGraphFrameSnapshot(third, &secondSnapshot);
    const AcceptedFrameRecord revisit = makeRecord(4U, 104, 0.0F);
    const GraphFrameSnapshot revisitSnapshot =
        makeGraphFrameSnapshot(revisit, &thirdSnapshot);

    LoopCueDetector detector;
    const std::vector<GraphFrameSnapshot> history{
        firstSnapshot, secondSnapshot, thirdSnapshot};
    const std::vector<LoopCueCandidate> candidates =
        detector.detect(history, revisitSnapshot);
    assert(candidates.size() == 1U);
    assert(candidates.front().anchor.commitOrdinal == 1U);
    assert(detector.classifyCandidate(secondSnapshot, firstSnapshot) ==
           SurfaceRevisitRejectReason::AdjacentOrSequential);

    std::vector<GraphFrameSnapshot> distributedHistory;
    const GraphFrameSnapshot* distributedPredecessor = nullptr;
    for (uint64_t ordinal = 1U; ordinal <= 129U; ordinal += 16U) {
        const AcceptedFrameRecord record =
            makeRecord(ordinal,
                       static_cast<int>(200U + ordinal),
                       static_cast<float>(ordinal));
        distributedHistory.push_back(
            makeGraphFrameSnapshot(record, distributedPredecessor));
        distributedPredecessor = &distributedHistory.back();
    }
    const AcceptedFrameRecord distributedCurrentRecord =
        makeRecord(145U, 345, 145.0F);
    const GraphFrameSnapshot distributedCurrent =
        makeGraphFrameSnapshot(distributedCurrentRecord,
                               &distributedHistory.back());
    const LoopCueDetector distributedDetector(
        LoopCueDetectorOptions{3U, 4U});
    const std::vector<LoopCueCandidate> distributedCandidates =
        distributedDetector.detect(distributedHistory, distributedCurrent);
    assert(distributedCandidates.size() == 4U);
    assert(distributedCandidates[0U].anchor.commitOrdinal == 129U);
    assert(distributedCandidates[1U].anchor.commitOrdinal == 97U);
    assert(distributedCandidates[2U].anchor.commitOrdinal == 49U);
    assert(distributedCandidates[3U].anchor.commitOrdinal == 1U);

    SurfaceRevisitVerifier verifier;
    const SurfaceRevisitVerification accepted =
        verifier.verify(revisitSnapshot, firstSnapshot,
                        makeCandidate(revisitSnapshot, firstSnapshot));
    assert(accepted.accepted);
    assert(accepted.fact.status == SurfaceRevisitEdgeStatus::Accepted);
    assert(accepted.fact.from.commitOrdinal == 4U);
    assert(accepted.fact.to.commitOrdinal == 1U);
    assert(accepted.fact.relativePoseValid);
    assert(accepted.fact.rejectReason == SurfaceRevisitRejectReason::None);
    assert(accepted.fact.currentSampleCount == 1U);
    assert(accepted.fact.anchorSampleCount == 1U);
    assert(accepted.fact.correspondenceCount == 1);
    assert(accepted.fact.overlap == 1.0);
    assert(accepted.fact.normalCoverage == 1.0);
    assert(accepted.fact.observableDof >= 1);
    assert(accepted.fact.observabilityScore > 0.0);
    assert(accepted.fact.informationMatrix.maxCoeff() > 0.0);

    const SurfaceRevisitVerification adjacentReject =
        verifier.verify(secondSnapshot, firstSnapshot,
                        makeCandidate(secondSnapshot, firstSnapshot));
    assert(!adjacentReject.accepted);
    assert(adjacentReject.fact.status == SurfaceRevisitEdgeStatus::Rejected);
    assert(adjacentReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::AdjacentOrSequential);

    GraphFrameSnapshot missingStorage = revisitSnapshot;
    missingStorage.retainedFrame = SurfaceFrame{};
    missingStorage.retainedFrameHasOwnedStorage = false;
    const SurfaceRevisitVerification missingStorageReject =
        verifier.verify(missingStorage, firstSnapshot,
                        makeCandidate(missingStorage, firstSnapshot));
    assert(!missingStorageReject.accepted);
    assert(missingStorageReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::MissingOwnedStorage);

    const AcceptedFrameRecord missingNormalsRecord =
        makeRecord(7U, 107, 0.0F, 0U, false);
    const GraphFrameSnapshot missingNormalsSnapshot =
        makeGraphFrameSnapshot(missingNormalsRecord, &revisitSnapshot);
    const SurfaceRevisitVerification missingNormalsReject =
        verifier.verify(missingNormalsSnapshot, firstSnapshot,
                        makeCandidate(missingNormalsSnapshot, firstSnapshot));
    assert(!missingNormalsReject.accepted);
    assert(missingNormalsReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::MissingNormals);

    const AcceptedFrameRecord farRevisit = makeRecord(6U, 106, 20.0F);
    const GraphFrameSnapshot farRevisitSnapshot =
        makeGraphFrameSnapshot(farRevisit, &revisitSnapshot);
    const SurfaceRevisitVerification geometryReject =
        verifier.verify(farRevisitSnapshot, firstSnapshot,
                        makeCandidate(farRevisitSnapshot, firstSnapshot));
    assert(!geometryReject.accepted);
    assert(geometryReject.fact.rejectReason ==
           SurfaceRevisitRejectReason::GeometryMismatch);
    assert(geometryReject.fact.centroidDistanceMm > 1.0);
    assert(geometryReject.fact.centroidGateRejected);
    assert(!geometryReject.fact.centroidPrealigned);

    const AcceptedFrameRecord triangleAnchor =
        makeTriangleRecord(10U, 110, 0.0F);
    const GraphFrameSnapshot triangleAnchorSnapshot =
        makeGraphFrameSnapshot(triangleAnchor, &farRevisitSnapshot);
    const AcceptedFrameRecord triangleRevisit =
        makeTriangleRecord(14U, 114, 20.0F);
    const GraphFrameSnapshot triangleRevisitSnapshot =
        makeGraphFrameSnapshot(triangleRevisit, &triangleAnchorSnapshot);
    const SurfaceRevisitVerification centroidSeeded =
        verifier.verify(triangleRevisitSnapshot,
                        triangleAnchorSnapshot,
                        makeCandidate(triangleRevisitSnapshot,
                                      triangleAnchorSnapshot));
    assert(centroidSeeded.accepted);
    assert(centroidSeeded.fact.centroidDistanceMm > 1.0);
    assert(!centroidSeeded.fact.centroidGateRejected);
    assert(centroidSeeded.fact.centroidPrealigned);

    SurfaceRevisitEdgeFact postIcpGeometryReject = geometryReject.fact;
    postIcpGeometryReject.centroidGateRejected = false;
    postIcpGeometryReject.centroidDistanceMm = 0.5;
    postIcpGeometryReject.residual = 2.0;

    const std::vector<SurfaceRevisitEdgeFact> diagnosticFacts{
        accepted.fact,
        centroidSeeded.fact,
        missingNormalsReject.fact,
        geometryReject.fact,
        postIcpGeometryReject};
    const SurfaceRevisitEdgeDiagnosticsSummary diagnosticSummary =
        summarizeSurfaceRevisitEdges(diagnosticFacts);
    assert(diagnosticSummary.total == 5U);
    assert(diagnosticSummary.accepted == 2U);
    assert(diagnosticSummary.rejected == 3U);
    assert(diagnosticSummary.rejectReasonCounts[static_cast<std::size_t>(
               SurfaceRevisitRejectReason::MissingNormals)] == 1U);
    assert(diagnosticSummary.rejectReasonCounts[static_cast<std::size_t>(
               SurfaceRevisitRejectReason::GeometryMismatch)] == 2U);
    assert(diagnosticSummary.geometryMismatchRejected == 2U);
    assert(diagnosticSummary.centroidGateRejected == 1U);
    assert(diagnosticSummary.centroidPrealigned == 1U);
    assert(diagnosticSummary.hasCentroidGateReject);
    assert(diagnosticSummary.maxCentroidGateDistanceMm ==
           geometryReject.fact.centroidDistanceMm);
    assert(diagnosticSummary.hasGeometryMismatch);
    assert(diagnosticSummary.maxGeometryMismatchFrom.commitOrdinal ==
           postIcpGeometryReject.from.commitOrdinal);
    assert(diagnosticSummary.maxGeometryMismatchTo.commitOrdinal ==
           postIcpGeometryReject.to.commitOrdinal);

    const AcceptedFrameRecord recoveryRevisit = makeRecord(5U, 105, 0.0F, 77U);
    const GraphFrameSnapshot recoveryRevisitSnapshot =
        makeGraphFrameSnapshot(recoveryRevisit, &revisitSnapshot);
    const SurfaceRevisitVerification recoveryVerification =
        verifier.verify(recoveryRevisitSnapshot, firstSnapshot,
                        makeCandidate(recoveryRevisitSnapshot, firstSnapshot));
    assert(recoveryVerification.accepted);
    assert(recoveryVerification.fact.recoveryContext);

    const auto recoveryObservation =
        makeRecoveryObservation(recoveryRevisitSnapshot, &revisitSnapshot);
    assert(recoveryObservation.has_value());
    assert(recoveryObservation->recoveryEpisodeId == 77U);
    assert(recoveryObservation->recovery.commitOrdinal == 5U);
    assert(recoveryObservation->lastAcceptedBeforeRecovery.has_value());
    assert(recoveryObservation->lastAcceptedBeforeRecovery->commitOrdinal == 4U);
    const RecoveryEdgeFact pendingRecoveryEdge =
        makePendingRecoveryEdgeFact(*recoveryObservation);
    assert(pendingRecoveryEdge.pendingAttribution);
    assert(pendingRecoveryEdge.from.commitOrdinal == 5U);
    assert(pendingRecoveryEdge.to.commitOrdinal == 0U);
    const RecoveryEdgeFact attributedRecoveryEdge =
        makeAttributedRecoveryEdgeFact(*recoveryObservation,
                                       graphNodeRef(firstSnapshot),
                                       recoveryVerification.fact.relativePose,
                                       recoveryVerification.fact.relativePoseValid);
    assert(!attributedRecoveryEdge.pendingAttribution);
    assert(attributedRecoveryEdge.to.commitOrdinal == 1U);
    assert(attributedRecoveryEdge.to.commitOrdinal !=
           attributedRecoveryEdge.recoveryEpisodeId);

    OptimizationScheduler revisitScheduler;
    assert(revisitScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.notifyFrameAccepted(
               revisit, revisit.decision, revisit.metrics) == TrackingStatusCode::Ok);
    assert(revisitScheduler.surfaceRevisitEdges().size() == 1U);
    assert(revisitScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Accepted);

    OptimizationScheduler deferredScheduler(4U);
    deferredScheduler.setDeferRoutineRevisits(true);
    assert(deferredScheduler.setOptimizationMode(OptimizationMode::Mode01) ==
           TrackingStatusCode::Ok);
    for (const auto* record : {&first, &second, &third, &revisit}) {
        assert(deferredScheduler.notifyFrameAccepted(*record, record->decision,
                                                     record->metrics) ==
               TrackingStatusCode::Ok);
    }
    assert(deferredScheduler.currentEpoch().generation == 4U);
    assert(deferredScheduler.eventCount() == 4U);
    assert(deferredScheduler.sequentialEdges().size() ==
           revisitScheduler.sequentialEdges().size());
    assert(deferredScheduler.pendingRoutineRevisits() == 3U);
    assert(deferredScheduler.surfaceRevisitEdges().empty());
    assert(deferredScheduler.timing().liveCandidates == 0U);
    assert(deferredScheduler.notifyFinishRequested() == TrackingStatusCode::Ok);
    const auto deferredOptimization = deferredScheduler.runNextOptimizationCycle();
    assert(deferredOptimization && deferredOptimization.value.has_value());
    assert(deferredScheduler.pendingRoutineRevisits() == 0U);
    assert(deferredScheduler.timing().deferredCandidates == 1U);
    const auto& eagerFact = revisitScheduler.surfaceRevisitEdges().front();
    const auto& deferredFacts = deferredScheduler.surfaceRevisitEdges();
    assert(deferredFacts.size() == 1U);
    assert(deferredFacts.front().status == eagerFact.status);
    assert(deferredFacts.front().from.commitOrdinal == eagerFact.from.commitOrdinal);
    assert(deferredFacts.front().to.commitOrdinal == eagerFact.to.commitOrdinal);
    assert(deferredFacts.front().relativePose.isApprox(eagerFact.relativePose));
    deferredScheduler.materializeDeferredRoutineRevisits();
    assert(deferredFacts.size() == 1U);

    OptimizationScheduler rejectedRevisitScheduler;
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.notifyFrameAccepted(
               farRevisit,
               farRevisit.decision,
               farRevisit.metrics) == TrackingStatusCode::Ok);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().size() == 1U);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Rejected);
    assert(rejectedRevisitScheduler.surfaceRevisitEdges().front().rejectReason ==
           SurfaceRevisitRejectReason::GeometryMismatch);
    assert(rejectedRevisitScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto rejectedOptimization =
        rejectedRevisitScheduler.runNextOptimizationCycle();
    assert(rejectedOptimization);
    assert(rejectedOptimization.value.has_value());
    assert(rejectedOptimization.value->status == TrackingStatusCode::Ok);
    assert(rejectedOptimization.value->backend ==
           OptimizationBackendKind::ShadowLocal);
    assert(rejectedOptimization.value->fallbackUsed);
    assert(rejectedOptimization.value->fallbackReason ==
           OptimizationFallbackReason::ExternalBackendUnavailable);
    assert(rejectedOptimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!rejectedOptimization.value->externalSolverInputReady);
    assert(!rejectedOptimization.value->se3BackendValidationPassed);
    assert(!rejectedOptimization.value->refusionReady);
    assert(rejectedOptimization.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(rejectedOptimization.value->surfaceRevisitEdgeCount == 0U);
    assert(rejectedOptimization.value->rejectedSurfaceRevisitEdgeCount == 1U);
    assert(rejectedRevisitScheduler.lastOptimizedPoseOverlay().has_value());
    bool sawRejectedOverlayEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         rejectedRevisitScheduler.lastOptimizedPoseOverlay()
             ->edgeDiagnostics) {
        sawRejectedOverlayEdge =
            sawRejectedOverlayEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             !diagnostic.usedInGraph &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Rejected);
    }
    assert(sawRejectedOverlayEdge);

    OptimizationScheduler shadowSolveScheduler;
    const AcceptedFrameRecord shadowAnchor = makeRecord(1U, 301, 0.0F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord shadowDrift =
        makeRecord(2U, 302, 4.0F, 0U, true, 0.02F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowDrift,
                                      &shadowSolveScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord shadowTail =
        makeRecord(3U, 303, 5.0F, 0U, true, 0.02F);
    assert(shadowSolveScheduler.publishSnapshot(
               makeGraphFrameSnapshot(shadowTail,
                                      &shadowSolveScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact correctionEdge;
    correctionEdge.from = GraphNodeRef{2U, 302};
    correctionEdge.to = GraphNodeRef{1U, 301};
    correctionEdge.relativePose = Eigen::Matrix4f::Identity();
    correctionEdge.relativePoseValid = true;
    correctionEdge.status = SurfaceRevisitEdgeStatus::Accepted;
    correctionEdge.residual = 0.1;
    correctionEdge.overlap = 0.9;
    correctionEdge.correspondenceCount = 10;
    assert(shadowSolveScheduler.publishSurfaceRevisitEdgeFact(
               correctionEdge) == TrackingStatusCode::Ok);
    assert(shadowSolveScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    FrozenPoseGraph frozenShadow;
    const auto shadowSolve = shadowSolveScheduler.runNextOptimizationCycle(&frozenShadow);
    assert(shadowSolve);
    assert(shadowSolve.value.has_value());
    assert(shadowSolve.value->status == TrackingStatusCode::Ok);
    assert(shadowSolve.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(!shadowSolve.value->fallbackUsed);
    assert(shadowSolve.value->fallbackReason ==
           OptimizationFallbackReason::None);
    assert(shadowSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::Ready);
    assert(shadowSolve.value->externalSolverInputReady);
    assert(shadowSolve.value->se3BackendValidationPassed);
    assert(shadowSolve.value->refusionReady);
    assert(shadowSolve.value->refusionGate ==
           OptimizationRefusionGate::Ready);
    assert(shadowSolve.value->poseDeltaMaxMm > 0.0);
    assert(shadowSolve.value->poseRotationDeltaAverageRad >= 0.0);
    assert(shadowSolve.value->poseRotationDeltaMaxRad > 0.0);
    assert(shadowSolve.value->poseRotationDeltaMaxRad <= 0.065001);
    assert(shadowSolve.value->poseRotationDeltaMaxRad >=
           shadowSolve.value->poseRotationDeltaAverageRad);
    assert(shadowSolve.value->surfaceRevisitEdgeCount == 1U);
    assert(shadowSolve.value->changedPoseCount == 2U);
    assert(shadowSolveScheduler.lastOptimizedPoseOverlay().has_value());
    const OptimizedPoseOverlay& shadowOverlay =
        *shadowSolveScheduler.lastOptimizedPoseOverlay();
    {
        // Recreate the same solve from factors alone. The fixture has a
        // nontrivial pose correction and an unchanged fixed first node.
        namespace fs = std::filesystem;
        auto directory = fs::temp_directory_path() /
            ("tracking-v3-frozen-contract-" + std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count()));
        assert(fs::create_directory(directory));
        struct Cleanup {
            fs::path directory;
            ~Cleanup() { std::error_code error; fs::remove_all(directory, error); }
        } cleanup{directory};
        selectFrozenReviewedEdge(frozenShadow, 301, 302);
        const auto graphFile = directory / "graph.json";
        const auto solutionFile = directory / "solution.json";
        writeFrozenPoseGraph(graphFile, frozenShadow);
        writeFrozenPoseGraphSolution(solutionFile, {shadowOverlay, *shadowSolve.value});
        const auto restored = readFrozenPoseGraph(graphFile);
        checkFrozenPoseGraphSolution(solutionFile, solveFrozenPoseGraph(restored, false));
        const auto reviewed = solveFrozenPoseGraph(restored, true);
        assert(reviewed.result.sequentialEdgeCount == shadowSolve.value->sequentialEdgeCount);
        assert(reviewed.result.surfaceRevisitEdgeCount == 1U);
        assert(reviewed.result.refusionGate == OptimizationRefusionGate::Ready);
        assert(reviewed.overlay.poses.front().globalPose.isApprox(shadowAnchor.pose));
        assert(reviewed.overlay.poses[1].globalPose.isApprox(shadowOverlay.poses[1].globalPose));
    }
    bool sawChangedDriftPose = false;
    bool sawChangedTailPose = false;
    bool sawCorrectionDiagnostic = false;
    for (const OptimizedPosePatch& patch : shadowOverlay.poses) {
        if (patch.node.commitOrdinal == 2U && patch.changed) {
            assert(!patch.globalPose.isApprox(patch.trackingPose));
        }
        sawChangedDriftPose =
            sawChangedDriftPose ||
            (patch.node.commitOrdinal == 2U &&
             patch.changed &&
             patch.trackingPose(0, 3) == 4.0F &&
             patch.globalPose(0, 3) < patch.trackingPose(0, 3));
        sawChangedTailPose =
            sawChangedTailPose ||
            (patch.node.commitOrdinal == 3U &&
             patch.changed &&
             patch.globalPose(0, 3) < patch.trackingPose(0, 3));
    }
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         shadowOverlay.edgeDiagnostics) {
        sawCorrectionDiagnostic =
            sawCorrectionDiagnostic ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.usedInGraph &&
             diagnostic.robustWeight > 0.0 &&
             diagnostic.poseMismatchMm > 0.0);
    }
    assert(sawChangedDriftPose);
    assert(sawChangedTailPose);
    assert(sawCorrectionDiagnostic);

    OptimizationScheduler invalidSe3Scheduler;
    const AcceptedFrameRecord invalidAnchor = makeRecord(1U, 321, 0.0F);
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    AcceptedFrameRecord invalidDrift = makeRecord(2U, 322, 4.0F);
    invalidDrift.pose(0, 0) = 2.0F;
    invalidDrift.decision.pose = invalidDrift.pose;
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidDrift,
                                      &invalidSe3Scheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord invalidTail = makeRecord(3U, 323, 5.0F);
    assert(invalidSe3Scheduler.publishSnapshot(
               makeGraphFrameSnapshot(invalidTail,
                                      &invalidSe3Scheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact invalidSe3Edge;
    invalidSe3Edge.from = GraphNodeRef{2U, 322};
    invalidSe3Edge.to = GraphNodeRef{1U, 321};
    invalidSe3Edge.relativePose = Eigen::Matrix4f::Identity();
    invalidSe3Edge.relativePoseValid = true;
    invalidSe3Edge.status = SurfaceRevisitEdgeStatus::Accepted;
    invalidSe3Edge.residual = 0.1;
    invalidSe3Edge.overlap = 0.9;
    invalidSe3Edge.correspondenceCount = 10;
    assert(invalidSe3Scheduler.publishSurfaceRevisitEdgeFact(invalidSe3Edge) ==
           TrackingStatusCode::Ok);
    assert(invalidSe3Scheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto invalidSe3Solve = invalidSe3Scheduler.runNextOptimizationCycle();
    assert(invalidSe3Solve);
    assert(invalidSe3Solve.value.has_value());
    assert(invalidSe3Solve.value->status == TrackingStatusCode::Ok);
    assert(invalidSe3Solve.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(invalidSe3Solve.value->externalSolverInputReady);
    assert(!invalidSe3Solve.value->se3BackendValidationPassed);
    assert(!invalidSe3Solve.value->refusionReady);
    assert(invalidSe3Solve.value->refusionGate ==
           OptimizationRefusionGate::Se3BackendNotValidated);
    assert(shadowSolveScheduler.snapshots()[1].trackingPose(0, 3) ==
           4.0F);

    OptimizationScheduler switchedEdgeScheduler;
    const AcceptedFrameRecord switchedAnchor = makeRecord(1U, 401, 0.0F);
    assert(switchedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(switchedAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord switchedDrift = makeRecord(2U, 402, 30.0F);
    assert(switchedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(switchedDrift,
                                      &switchedEdgeScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact badAcceptedEdge = correctionEdge;
    badAcceptedEdge.from = GraphNodeRef{2U, 402};
    badAcceptedEdge.to = GraphNodeRef{1U, 401};
    assert(switchedEdgeScheduler.publishSurfaceRevisitEdgeFact(
               badAcceptedEdge) == TrackingStatusCode::Ok);
    assert(switchedEdgeScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto switchedSolve =
        switchedEdgeScheduler.runNextOptimizationCycle();
    assert(switchedSolve);
    assert(switchedSolve.value.has_value());
    assert(switchedSolve.value->status == TrackingStatusCode::Ok);
    assert(switchedSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!switchedSolve.value->externalSolverInputReady);
    assert(!switchedSolve.value->refusionReady);
    assert(switchedSolve.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(switchedSolve.value->surfaceRevisitEdgeCount == 0U);
    assert(switchedSolve.value->switchedSurfaceRevisitEdgeCount == 1U);
    assert(switchedSolve.value->changedPoseCount == 0U);
    assert(switchedEdgeScheduler.lastOptimizedPoseOverlay().has_value());
    bool sawSwitchedAcceptedEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         switchedEdgeScheduler.lastOptimizedPoseOverlay()->edgeDiagnostics) {
        sawSwitchedAcceptedEdge =
            sawSwitchedAcceptedEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Accepted &&
             diagnostic.switchedOut &&
             !diagnostic.usedInGraph &&
             diagnostic.robustWeight == 0.0);
    }
    assert(sawSwitchedAcceptedEdge);

    OptimizationScheduler weakAcceptedEdgeScheduler;
    const AcceptedFrameRecord weakAnchor = makeRecord(1U, 501, 0.0F);
    assert(weakAcceptedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(weakAnchor, nullptr)) ==
           TrackingStatusCode::Ok);
    const AcceptedFrameRecord weakDrift = makeRecord(2U, 502, 12.0F);
    assert(weakAcceptedEdgeScheduler.publishSnapshot(
               makeGraphFrameSnapshot(weakDrift,
                                      &weakAcceptedEdgeScheduler.snapshots().back())) ==
           TrackingStatusCode::Ok);
    SurfaceRevisitEdgeFact weakAcceptedEdge = correctionEdge;
    weakAcceptedEdge.from = GraphNodeRef{2U, 502};
    weakAcceptedEdge.to = GraphNodeRef{1U, 501};
    assert(weakAcceptedEdgeScheduler.publishSurfaceRevisitEdgeFact(
               weakAcceptedEdge) == TrackingStatusCode::Ok);
    assert(weakAcceptedEdgeScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto weakAcceptedSolve =
        weakAcceptedEdgeScheduler.runNextOptimizationCycle();
    assert(weakAcceptedSolve);
    assert(weakAcceptedSolve.value.has_value());
    assert(weakAcceptedSolve.value->status == TrackingStatusCode::Ok);
    assert(weakAcceptedSolve.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::NoUsableSurfaceRevisitEdges);
    assert(!weakAcceptedSolve.value->externalSolverInputReady);
    assert(!weakAcceptedSolve.value->refusionReady);
    assert(weakAcceptedSolve.value->refusionGate ==
           OptimizationRefusionGate::NoUsableSurfaceRevisitEdges);
    assert(weakAcceptedSolve.value->surfaceRevisitEdgeCount == 0U);
    assert(weakAcceptedSolve.value->switchedSurfaceRevisitEdgeCount == 1U);
    assert(weakAcceptedSolve.value->changedPoseCount == 0U);
    bool sawQualityGateAcceptedEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         weakAcceptedEdgeScheduler.lastOptimizedPoseOverlay()->edgeDiagnostics) {
        sawQualityGateAcceptedEdge =
            sawQualityGateAcceptedEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Accepted &&
             diagnostic.switchedOut &&
             !diagnostic.usedInGraph &&
             diagnostic.robustWeight > 0.0 &&
             diagnostic.robustWeight < 0.5);
    }
    assert(sawQualityGateAcceptedEdge);

    OptimizationScheduler recoveryScheduler;
    assert(recoveryScheduler.notifyFrameAccepted(
               first, first.decision, first.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.notifyFrameAccepted(
               second, second.decision, second.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.notifyFrameAccepted(
               third, third.decision, third.metrics) == TrackingStatusCode::Ok);

    const AcceptedFrameRecord recoveryFirst =
        makeRecord(4U, 204, 0.0F, 900U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoveryFirst,
               recoveryFirst.decision,
               recoveryFirst.metrics) == TrackingStatusCode::Ok);
    assert(recoveryScheduler.recoveryObservations().size() == 1U);
    assert(recoveryScheduler.recoveryEdges().size() == 2U);
    assert(recoveryScheduler.recoveryEdges().front().pendingAttribution);
    assert(!recoveryScheduler.recoveryEdges().back().pendingAttribution);
    assert(recoveryScheduler.recoveryEdges().back().to.commitOrdinal == 1U);
    assert(recoveryScheduler.attributedRecoveryEdges().size() == 1U);
    assert(recoveryScheduler.surfaceRevisitEdges().empty());
    bool sawPendingRecovery = false;
    bool sawAttributedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawPendingRecovery =
            sawPendingRecovery ||
            decision.state == RecoveryPromotionState::PendingAttribution;
        sawAttributedRecovery =
            sawAttributedRecovery ||
            decision.state == RecoveryPromotionState::Attributed;
    }
    assert(sawPendingRecovery);
    assert(sawAttributedRecovery);

    const AcceptedFrameRecord recoveryRejected =
        makeRecord(5U, 205, 20.0F, 901U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoveryRejected,
               recoveryRejected.decision,
               recoveryRejected.metrics) == TrackingStatusCode::Ok);
    bool sawRejectedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawRejectedRecovery =
            sawRejectedRecovery ||
            (decision.state == RecoveryPromotionState::Rejected &&
             decision.rejectReason ==
                 RecoveryPromotionRejectReason::VerifierRejected &&
             decision.verifierRejectReason ==
                 SurfaceRevisitRejectReason::GeometryMismatch);
    }
    assert(sawRejectedRecovery);

    const AcceptedFrameRecord recoverySecond =
        makeRecord(6U, 206, 0.0F, 900U);
    assert(recoveryScheduler.notifyFrameAccepted(
               recoverySecond,
               recoverySecond.decision,
               recoverySecond.metrics) == TrackingStatusCode::Ok);
    bool secondRecoveryKeptEpisodeStart = false;
    for (const RecoveryObservation& observation :
         recoveryScheduler.recoveryObservations()) {
        secondRecoveryKeptEpisodeStart =
            secondRecoveryKeptEpisodeStart ||
            (observation.recoveryEpisodeId == 900U &&
             observation.recovery.commitOrdinal == 6U &&
             observation.lastAcceptedBeforeRecovery.has_value() &&
             observation.lastAcceptedBeforeRecovery->commitOrdinal == 3U);
    }
    assert(secondRecoveryKeptEpisodeStart);
    bool sawPromotedRecovery = false;
    for (const RecoveryPromotionDecision& decision :
         recoveryScheduler.recoveryPromotionDecisions()) {
        sawPromotedRecovery =
            sawPromotedRecovery ||
            (decision.state ==
                 RecoveryPromotionState::PromotedSurfaceRevisit &&
             decision.recoveryEpisodeId == 900U &&
             decision.anchor.commitOrdinal == 1U &&
             decision.consistentObservationCount >= 2U);
    }
    assert(sawPromotedRecovery);
    assert(recoveryScheduler.surfaceRevisitEdges().size() == 1U);
    assert(recoveryScheduler.surfaceRevisitEdges().front().status ==
           SurfaceRevisitEdgeStatus::Promoted);
    assert(recoveryScheduler.surfaceRevisitEdges().front().recoveryContext);
    const Eigen::Matrix4f preOptimizationPose =
        recoveryScheduler.snapshots().front().trackingPose;
    assert(recoveryScheduler.requestOptimization(
               OptimizationRequestKind::BatchEnd) == TrackingStatusCode::Ok);
    const auto optimization = recoveryScheduler.runNextOptimizationCycle();
    assert(optimization);
    assert(optimization.value.has_value());
    assert(optimization.value->status == TrackingStatusCode::Ok);
    assert(optimization.value->backend ==
           OptimizationBackendKind::InternalPoseGraph);
    assert(!optimization.value->fallbackUsed);
    assert(optimization.value->fallbackReason ==
           OptimizationFallbackReason::None);
    assert(optimization.value->graphAdmissibility ==
           OptimizationGraphAdmissibility::Ready);
    assert(optimization.value->externalSolverInputReady);
    assert(optimization.value->se3BackendValidationPassed);
    assert(optimization.value->refusionReady);
    assert(optimization.value->refusionGate ==
           OptimizationRefusionGate::Ready);
    assert(optimization.value->poseDeltaAverageMm >= 0.0);
    assert(optimization.value->poseDeltaMaxMm >=
           optimization.value->poseDeltaAverageMm);
    assert(optimization.value->poseRotationDeltaAverageRad >= 0.0);
    assert(optimization.value->poseRotationDeltaMaxRad >=
           optimization.value->poseRotationDeltaAverageRad);
    assert(optimization.value->nodeCount ==
           recoveryScheduler.snapshots().size());
    assert(optimization.value->surfaceRevisitEdgeCount == 1U);
    assert(recoveryScheduler.lastRequestState() ==
           OptimizationRequestState::Ready);
    assert(recoveryScheduler.lastOptimizedPoseOverlay().has_value());
    const OptimizedPoseOverlay& overlay =
        *recoveryScheduler.lastOptimizedPoseOverlay();
    assert(overlay.ready);
    assert(overlay.baseEpoch.generation ==
           optimization.value->baseEpoch.generation);
    assert(overlay.globalVersion == optimization.value->globalVersion);
    assert(overlay.poses.size() == recoveryScheduler.snapshots().size());
    bool sawPromotedOverlayEdge = false;
    for (const PoseGraphEdgeDiagnostic& diagnostic :
         overlay.edgeDiagnostics) {
        sawPromotedOverlayEdge =
            sawPromotedOverlayEdge ||
            (diagnostic.kind == PoseGraphEdgeKind::SurfaceRevisit &&
             diagnostic.usedInGraph &&
             diagnostic.recoveryContext &&
             diagnostic.revisitStatus == SurfaceRevisitEdgeStatus::Promoted);
    }
    assert(sawPromotedOverlayEdge);
    assert(recoveryScheduler.snapshots().front().trackingPose.isApprox(
        preOptimizationPose));

    std::ostringstream candidateCsv;
    writeLoopCueCandidateCsvHeader(candidateCsv);
    writeLoopCueCandidateCsvRow(candidateCsv, candidates.front());
    const std::string candidateCsvText = candidateCsv.str();
    assert(candidateCsvText.find("currentCommitOrdinal") != std::string::npos);
    assert(candidateCsvText.find("MetadataTemporal") != std::string::npos);

    std::ostringstream revisitCsv;
    writeSurfaceRevisitEdgesCsv(revisitCsv,
                                revisitScheduler.surfaceRevisitEdges());
    const std::string revisitCsvText = revisitCsv.str();
    assert(revisitCsvText.find("sourceCommitOrdinal") != std::string::npos);
    assert(revisitCsvText.find("Accepted") != std::string::npos);
    assert(revisitCsvText.find("normalCoverage") != std::string::npos);
    assert(revisitCsvText.find("centroidGateRejected") != std::string::npos);
    assert(revisitCsvText.find("centroidPrealigned") != std::string::npos);
    assert(revisitCsvText.find("information55") != std::string::npos);

    std::ostringstream rejectedCsv;
    writeSurfaceRevisitEdgeCsvHeader(rejectedCsv);
    writeSurfaceRevisitEdgeCsvRow(rejectedCsv, missingNormalsReject.fact);
    const std::string rejectedCsvText = rejectedCsv.str();
    assert(rejectedCsvText.find("Rejected") != std::string::npos);
    assert(rejectedCsvText.find("MissingNormals") != std::string::npos);

    std::ostringstream promotedCsv;
    writeSurfaceRevisitEdgesCsv(promotedCsv,
                                recoveryScheduler.surfaceRevisitEdges());
    assert(promotedCsv.str().find("Promoted") != std::string::npos);
}

} // namespace aidite::slam::tracking_v3::tests
