#include "TrackingV3/Runtime/TrackingV3OnlineLoop.h"

#include "Log.h"
#include "TrackingV3/Optimization/BatchEndLoopClosure.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Runtime/OnlineLoopPoseOverlay.h"
#include "TrackingV3/Runtime/OnlineLoopTriggers.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <exception>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <variant>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

namespace aidite::slam::tracking_v3 {
namespace {

using Clock = std::chrono::steady_clock;
using PoseList = std::vector<std::pair<uint64_t, Eigen::Matrix4f>>;
std::atomic<uint64_t> nextSessionEpoch{1};

struct FramePose {
    uint64_t ordinal = 0;
    int frameId = -1;
    Eigen::Matrix4f local = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f displayed = Eigen::Matrix4f::Identity();
    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
};

struct PublishedPoses {
    PoseList optimized;
    Eigen::Matrix4f localToWorld = Eigen::Matrix4f::Identity();
};

struct DetectionFrame {
    AcceptedFrameRecord record;
    Clock::time_point submitted;
    bool lostSinceLastCommit;
};

struct Publication {
    OnlineLoopSolveStamp frozen;
    std::shared_ptr<const PublishedPoses> poses;
    const char* reason;
    uint64_t committedTailCount = 0;
    uint64_t delivery = 0;
    Clock::time_point submitted;
    Clock::time_point solveStarted;
    OnlineLoopTrigger::Seal triggerSeal;
    BatchEndLoopClosureResult result;
};

double elapsedMs(Clock::time_point from, Clock::time_point to)
{
    return std::chrono::duration<double, std::milli>(to - from).count();
}

Eigen::Matrix4f worldPose(const PublishedPoses* table, const AcceptedFrameRecord& record)
{
    if (!table) return record.pose;
    const auto it = std::lower_bound(table->optimized.begin(), table->optimized.end(),
        record.commitOrdinal, [](const auto& pose, uint64_t ordinal) { return pose.first < ordinal; });
    if (it != table->optimized.end() && it->first == record.commitOrdinal) return it->second;
    return (table->localToWorld * record.pose).eval();
}

// Selection is performed on the worker and only when a consumer has subscribed.
// SlamInterface supplies dense interleaved XYZ/normal/RGB and a one-byte mask.
Eigen::Vector3f collectDisplayPoints(const SurfaceFrame& frame,
                                     mastercontrol::FramePointCloudEvent* event)
{
    const auto view = frame.view(FrameResidency::HostOnly);
    const auto p = view.tensor(SurfaceAttributeKey::Positions);
    const auto v = view.tensor(SurfaceAttributeKey::Validity);
    const auto n = view.tensor(SurfaceAttributeKey::Normals);
    const auto c = view.tensor(SurfaceAttributeKey::Colors);
    if (!p || !v || !p.value->data() || !v.value->data() ||
        p.value->scalarType() != SurfaceScalarType::Float32 ||
        v.value->scalarType() != SurfaceScalarType::UInt8 ||
        p.value->elementCount() != 3U * v.value->elementCount()) return Eigen::Vector3f::Zero();
    const auto count = v.value->elementCount();
    const auto* xyz = static_cast<const float*>(p.value->data());
    const auto* valid = static_cast<const uint8_t*>(v.value->data());
    const auto* normals = n && n.value->scalarType() == SurfaceScalarType::Float32 &&
        n.value->elementCount() == 3U * count ? static_cast<const float*>(n.value->data()) : nullptr;
    const auto* rgb = c && c.value->scalarType() == SurfaceScalarType::UInt8 &&
        c.value->elementCount() == 3U * count ? static_cast<const uint8_t*>(c.value->data()) : nullptr;
    constexpr std::size_t maxPoints = 15000;
    const auto validCount = static_cast<std::size_t>(std::count_if(valid, valid + count,
        [](uint8_t value) { return value != 0; }));
    const auto stride = std::max<std::size_t>(1, (validCount + maxPoints - 1) / maxPoints);
    Eigen::Vector3f sum = Eigen::Vector3f::Zero();
    std::size_t seen = 0, kept = 0;
    if (event) {
        const auto reserve = std::min(validCount, maxPoints);
        event->pointsCam.reserve(reserve);
        if (normals) event->normalsCam.reserve(reserve);
        if (rgb) event->colorsRgb.reserve(reserve);
    }
    for (std::size_t i = 0; i < count; ++i) {
        if (!valid[i] || (seen++ % stride) != 0) continue;
        const Eigen::Vector3f point = Eigen::Map<const Eigen::Vector3f>(xyz + 3U * i);
        if (!point.allFinite() || point.z() <= 0.0F) continue;
        sum += point;
        ++kept;
        if (!event) continue;
        event->pointsCam.push_back(point);
        if (normals) {
            Eigen::Vector3f normal = Eigen::Map<const Eigen::Vector3f>(normals + 3U * i);
            if (!normal.allFinite()) normal.setZero();
            event->normalsCam.push_back(normal);
        }
        if (rgb) event->colorsRgb.emplace_back(
            rgb[3U * i] / 255.0F, rgb[3U * i + 1U] / 255.0F, rgb[3U * i + 2U] / 255.0F);
    }
    if (kept != 0) sum /= static_cast<float>(kept);
    return sum;
}

template<class Callback, class Event>
void invokeEvent(const Callback& callback, const Event& event)
{
    if (!callback) return;
    try {
        callback(event);
    } catch (const std::exception& e) {
        LogWarn("TRACKING_V3_ONLINE_CALLBACK status=failed reason={}", e.what());
    } catch (...) {
        LogWarn("TRACKING_V3_ONLINE_CALLBACK status=failed reason=unknown_exception");
    }
}

Eigen::Vector3f transformPoint(const Eigen::Matrix4f& pose, const Eigen::Vector3f& point)
{
    return pose.topLeftCorner<3, 3>() * point + pose.topRightCorner<3, 1>();
}

} // namespace

struct TrackingV3OnlineLoop::State : std::enable_shared_from_this<State> {
    explicit State(const OnlineLoopOptions& online, BatchEndLoopClosureOptions batch)
        : options(online)
        , fastOnlineGeometry(batch.fastOnlineGeometry)
    {
        if (!options.enabled || !(options.enableLoopClosureTrigger || options.enablePostRelocTrigger ||
                                   options.enableDriftBudgetTrigger || options.enableIdleOpportunisticTrigger)) return;
        try {
            // TensorRT loads and warms its engine before the frontend starts
            // consuming frames, rather than competing on the first submap.
            const auto start = Clock::now();
            solver = std::make_unique<IncrementalLoopClosureWorker>(std::move(batch));
            detectorReady = modeEnabled = true;
            LogInfo("TRACKING_V3_ONLINE_LOOP status=prepared ms={:.3f}",
                std::chrono::duration<double, std::milli>(Clock::now() - start).count());
        } catch (const std::exception& e) {
            LogWarn("TRACKING_V3_ONLINE_LOOP status=prepare_failed reason={}", e.what());
        }
    }

    ~State()
    {
        if (publisher.joinable()) publisher.detach(); // destruction from its own callback
    }

    void joinUnlessSelf()
    {
        if (compute.joinable()) compute.join();
        if (publisher.joinable() && publisher.get_id() != std::this_thread::get_id()) publisher.join();
    }

    void cancel()
    {
        const std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
        ++stamp.revision;
        ingress.clear();
        undetected.clear();
        cv.notify_all();
    }

    void ensureWorkers()
    {
        if (stopping) return;
        try {
            if (!publisher.joinable()) {
                publisher = std::thread([self = shared_from_this()] {
                    try {
                        self->deliver();
                    } catch (const std::exception& e) {
                        LogWarn("TRACKING_V3_ONLINE_LOOP status=publisher_failed reason={}", e.what());
                        self->cancel();
                    } catch (...) {
                        LogWarn("TRACKING_V3_ONLINE_LOOP status=publisher_failed reason=unknown_exception");
                        self->cancel();
                    }
                });
            }
            if (!detectorReady || compute.joinable()) return;
            compute = std::thread([self = shared_from_this()] {
#if defined(_WIN32)
                (void)SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
                try {
                    self->run();
                } catch (const std::exception& e) {
                    LogWarn("TRACKING_V3_ONLINE_LOOP status=worker_failed reason={}", e.what());
                    self->workerFailed();
                } catch (...) {
                    LogWarn("TRACKING_V3_ONLINE_LOOP status=worker_failed reason=unknown_exception");
                    self->workerFailed();
                }
            });
        } catch (const std::exception& e) {
            detectorReady = modeEnabled = false;
            stopping = !publisher.joinable();
            cv.notify_all();
            LogWarn("TRACKING_V3_ONLINE_LOOP status=worker_start_failed reason={}", e.what());
        }
    }

    void workerFailed()
    {
        const std::lock_guard<std::mutex> lock(mutex);
        computing = false;
        detectorReady = modeEnabled = false;
        undetected.clear();
        cv.notify_all();
    }

    bool canRunOnline() const
    {
        return active && modeEnabled;
    }

    bool shouldDetect() const
    {
        return canRunOnline() && recoveryQuietFrames >= 3;
    }

    void run()
    {
        std::unique_lock<std::mutex> lock(mutex);
        Eigen::Matrix4f detectionCursorLocal = Eigen::Matrix4f::Identity();
        Clock::time_point detectionSubmitted{};
        while (!stopping) {
            const bool recoveryBusy = FcgfRecoveryActivity::active();
            const bool detect = shouldDetect() && !recoveryBusy;
            // Only discovery can contend for the FCGF GPU. A solve from
            // already verified edges is CPU-only and never updates tracking.
            const auto reason = canRunOnline()
                ? trigger.reason(options, detect && undetected.empty() && motion.idle(options))
                : OnlineTriggerReason::None;
            const auto due = trigger.due(reason, options);
            const auto now = Clock::now();
            const bool solvePending = due != Clock::time_point::max();
            // Use slack during a routine cooldown. Otherwise the most recent
            // return can wait behind a small already-admitted correction.
            const bool hasVerifySlack = !solvePending ||
                (fastOnlineGeometry && due - now >= std::chrono::milliseconds(300));
            if (due <= now) {
                auto frozen = stamp;
                frozen.snapshotCommitOrdinal = detectionCursor;
                const auto admission = trigger;
                const auto queued = undetected.size();
                trigger.attempted(now);
                computing = true;
                lock.unlock();
                const auto started = Clock::now();
                LogInfo("TRACKING_V3_ONLINE_LOOP status=started kind=Continuous triggerReason={} epoch={} version={} cursor={} "
                        "pendingEdges={} firstEdgeToSolveMs={:.3f} submitToSolveMs={:.3f} detectQueued={} sealOrdinal={} sealFrame={} sealToSolveMs={:.3f}",
                    onlineTriggerName(reason), frozen.sessionEpoch, frozen.globalVersion, frozen.snapshotCommitOrdinal, admission.pending,
                    elapsedMs(admission.first, started), elapsedMs(detectionSubmitted, started), queued,
                    admission.seal.ordinal, admission.seal.frame, elapsedMs(admission.seal.submitted, started));
                auto result = solver->solve();
                if (result.optimized && result.postLoopSurfaceErrorMaxMm <= options.maxPostSurfaceErrorMm) {
                    const auto table = queuePublication(frozen, detectionCursorLocal, std::move(result),
                        onlineTriggerName(reason), detectionSubmitted, started, admission.seal);
                    if (table) {
                        solver->updatePoses(table->optimized);
                        motion.published();
                    }
                } else {
                    LogInfo("TRACKING_V3_ONLINE_LOOP status=rejected triggerReason={} epoch={} cursor={} reason={} preMaxMm={:.6f} postMaxMm={:.6f}",
                        onlineTriggerName(reason), frozen.sessionEpoch, frozen.snapshotCommitOrdinal,
                        result.optimized ? "configured_surface_gate" : result.statusReason.c_str(),
                        result.preLoopSurfaceErrorMaxMm, result.postLoopSurfaceErrorMaxMm);
                }
                lock.lock();
                computing = false;
                cv.notify_all();
            } else if (detect && hasVerifySlack && solver->hasPendingVerification() &&
                       undetected.size() <= options.framesPerSubmap / 4U) {
                // Catch up to the committed tail before starting a costly window.
                // A small allowance lets us verify while new frames keep arriving.
                const auto epoch = stamp.sessionEpoch;
                const auto queued = undetected.size();
                const auto drift = motion.wantsDriftProbe(options);
                const bool firstAdmission = trigger.pending == 0;
                computing = true;
                lock.unlock();
                auto window = solver->verifyPending(drift, queued);
                if (window && firstAdmission && !window->edges.empty()) {
                    const auto& edge = window->edges.front();
                    LogInfo("TRACKING_V3_ONLINE_LOOP status=admitted epoch={} cursor={} anchorFrame={} currentFrame={} source={} "
                            "gap={} preMm={:.6f} edges={} sealOrdinal={} sealFrame={}", epoch, detectionCursor,
                        edge.anchorFrameId, edge.currentFrameId, edge.seedSource,
                        static_cast<int64_t>(edge.currentFrameId) - edge.anchorFrameId,
                        edge.preSurfaceErrorMm, window->edges.size(), window->sealOrdinal, window->sealFrame);
                }
                lock.lock();
                if (window) {
                    if (window->driftProbe) motion.probed();
                    trigger.retain(*window, options, Clock::now());
                }
                computing = false;
                cv.notify_all();
            } else if (detect && !undetected.empty()) {
                auto next = std::move(undetected.front());
                undetected.pop_front();
                const auto& record = next.record;
                const auto pose = worldPose(published.get(), record);
                const auto epoch = stamp.sessionEpoch;
                const auto queued = undetected.size();
                computing = true;
                lock.unlock();
                const auto started = Clock::now();
                const auto priorSubmaps = solver->sealedSubmapCount();
                // Keep the policy in commit order even if arrivals have backed up.
                auto updatedMotion = motion;
                const auto hints = updatedMotion.observe(record, next.lostSinceLastCommit, options);
                const auto ingested = solver->ingest(record, pose, next.submitted,
                    hints.beginRecoveryWindow, hints.postRelocBeforeSource);
                if (ingested.appended) {
                    if (ingested.recoveryWindowQueued) updatedMotion.recoveryWindowQueued();
                    motion = updatedMotion;
                }
                const auto completed = Clock::now();
                if (solver->sealedSubmapCount() != priorSubmaps) {
                    LogInfo("TRACKING_V3_ONLINE_SUBMAP epoch={} cursor={} frame={} submaps={} "
                            "submitToIngestStartMs={:.3f} ingestMs={:.3f} submitToIngestEndMs={:.3f} detectQueued={} postRelocQueued={}",
                        epoch, record.commitOrdinal, record.frameId, solver->sealedSubmapCount(),
                        elapsedMs(next.submitted, started), elapsedMs(started, completed),
                        elapsedMs(next.submitted, completed), queued, ingested.recoveryWindowQueued);
                }
                lock.lock();
                if (ingested.appended) {
                    detectionCursor = record.commitOrdinal;
                    detectionCursorLocal = record.pose;
                    detectionSubmitted = next.submitted;
                }
                computing = false;
                cv.notify_all();
            } else if (recoveryBusy && shouldDetect() && (!undetected.empty() || solver->hasPendingVerification())) {
                // FCGF activity spans sessions and doesn't signal this worker.
                cv.wait_for(lock, std::chrono::milliseconds(5));
            } else if (due == Clock::time_point::max()) {
                cv.wait(lock);
            } else {
                cv.wait_until(lock, due);
            }
        }
    }

    void deliver()
    {
        std::unique_lock<std::mutex> lock(mutex);
        std::shared_ptr<const PublishedPoses> output;
        uint64_t version = 0;
        while (true) {
            cv.wait(lock, [&] { return stopping || !ingress.empty(); });
            if (stopping) return;
            auto next = std::move(ingress.front());
            ingress.pop_front();
            const auto frameConsumer = frameCallback;
            const auto visualConsumer = options.enableOptimizationEvents ? visualCallback : nullptr;
            const auto queued = ingress.size();
            const auto epoch = stamp.sessionEpoch;
            lock.unlock();
            if (auto* record = std::get_if<AcceptedFrameRecord>(&next)) {
                consumeFrame(*record, epoch, version, output.get(), frameConsumer, bool(visualConsumer));
            } else {
                const auto& publication = std::get<Publication>(next);
                output = publication.poses;
                version = publication.frozen.globalVersion + 1U;
                deliverPublication(publication, visualConsumer, queued);
            }
            lock.lock();
        }
    }

    void consumeFrame(const AcceptedFrameRecord& record,
                      uint64_t epoch, uint64_t version, const PublishedPoses* poses,
                      const mastercontrol::FramePointCloudCallbackPtr& callback,
                      bool countSurface)
    {
        mastercontrol::FramePointCloudEvent event;
        event.sessionEpoch = epoch;
        event.globalVersion = version;
        event.commitOrdinal = record.commitOrdinal;
        event.frameId = record.frameId;
        event.worldPose = worldPose(poses, record);
        event.isRecoveryFrame = record.recoveryEpisodeId != 0 && lastRecoveryEpisode != record.recoveryEpisodeId;
        lastRecoveryEpisode = record.recoveryEpisodeId;
        Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
        if (callback || countSurface) {
            centroid = collectDisplayPoints(record.frame, callback ? &event : nullptr);
        }
        history.push_back({record.commitOrdinal, record.frameId, record.pose, event.worldPose, centroid});
        if (callback && !event.pointsCam.empty()) invokeEvent(callback, event);
    }

    std::size_t frameIndex(uint64_t ordinal) const
    {
        const auto it = std::lower_bound(history.begin(), history.end(), ordinal,
            [](const FramePose& frame, uint64_t value) { return frame.ordinal < value; });
        return (it != history.end() && it->ordinal == ordinal) ?
            static_cast<std::size_t>(it - history.begin()) : history.size();
    }

    void markFinalHandedOff(uint64_t delivery)
    {
        if (delivery == 0) return;
        const std::lock_guard<std::mutex> lock(mutex);
        if (delivery <= handedOffFinal) return;
        handedOffFinal = delivery;
        cv.notify_all();
    }

    std::shared_ptr<const PublishedPoses> queuePublication(
        std::optional<OnlineLoopSolveStamp> onlineStamp, const Eigen::Matrix4f& cursorLocal,
        BatchEndLoopClosureResult result, const char* reason = "BatchEnd", Clock::time_point submitted = {},
        Clock::time_point solveStarted = {}, OnlineLoopTrigger::Seal triggerSeal = {})
    {
        if (!result.optimized || result.optimizedPoses.empty()) return {};
        const auto cursor = result.optimizedPoses.back().first;
        if (onlineStamp && cursor != onlineStamp->snapshotCommitOrdinal) {
            LogWarn("TRACKING_V3_ONLINE_LOOP status=rejected reason=cursor_pose_missing epoch={} cursor={}",
                onlineStamp->sessionEpoch, onlineStamp->snapshotCommitOrdinal);
            return {};
        }
        const auto prospective = std::make_shared<PublishedPoses>(PublishedPoses{
            std::move(result.optimizedPoses), Eigen::Matrix4f::Identity()});
        prospective->localToWorld = onlineLoopTailCorrection(cursorLocal, prospective->optimized.back().second);

        const std::lock_guard<std::mutex> lock(mutex);
        auto frozen = onlineStamp.value_or(stamp);
        frozen.snapshotCommitOrdinal = cursor;
        if (stopping || !publisher.joinable() || (onlineStamp && !canRunOnline()) ||
            !canPublishOnlineLoop(frozen, stamp)) {
            LogDebug("TRACKING_V3_ONLINE_LOOP status=stale epoch={} cursor={} version={}",
                frozen.sessionEpoch, cursor, frozen.globalVersion);
            return {};
        }
        // Linearize the version switch against enqueue(): every record before
        // the marker is a delta in the old version; every later frame has the new pose.
        const auto delivery = onlineStamp ? 0U : queuedFinal + 1U;
        ingress.emplace_back(Publication{frozen, prospective, reason, stamp.snapshotCommitOrdinal - cursor,
            delivery, submitted, solveStarted, triggerSeal, std::move(result)});
        if (delivery) queuedFinal = delivery;
        published = prospective;
        ++stamp.globalVersion;
        cv.notify_all();
        return prospective;
    }

    void deliverPublication(const Publication& publication,
                            const mastercontrol::OptimizationVisualCallbackPtr& callback, std::size_t queued)
    {
        const auto& [frozen, poses, reason, tail, delivery, submitted, solveStarted, triggerSeal, result] = publication;
        auto event = updateDisplayedPoses(frozen, reason, result, *poses, bool(callback));
        const auto now = Clock::now();
        LogInfo("TRACKING_V3_ONLINE_LOOP status=published kind={} epoch={} version={} cursor={} frames={} tail={} edges={} "
                "preMaxMm={:.6f} postMaxMm={:.6f} solverMs={:.3f} submitToPublishMs={:.3f} solveToPublishMs={:.3f} publishQueued={} "
                "sealOrdinal={} sealFrame={} sealToPublishMs={:.3f}",
            reason, frozen.sessionEpoch, event.newGlobalVersion, frozen.snapshotCommitOrdinal,
            history.size(), tail, result.admittedEdges.size(), result.preLoopSurfaceErrorMaxMm,
            result.postLoopSurfaceErrorMaxMm, event.solverTimeMs, delivery ? 0.0 : elapsedMs(submitted, now),
            delivery ? 0.0 : elapsedMs(solveStarted, now), queued, triggerSeal.ordinal, triggerSeal.frame,
            delivery ? 0.0 : elapsedMs(triggerSeal.submitted, now));
        markFinalHandedOff(delivery);
        if (callback) {
            const auto callbackStarted = Clock::now();
            invokeEvent(callback, event);
            const auto completed = Clock::now();
            LogInfo("TRACKING_V3_ONLINE_LOOP status=callback_returned kind={} epoch={} version={} cursor={} "
                    "callbackMs={:.3f} submitToCallbackReturnMs={:.3f}",
                reason, frozen.sessionEpoch, event.newGlobalVersion, frozen.snapshotCommitOrdinal,
                elapsedMs(callbackStarted, completed), delivery ? 0.0 : elapsedMs(submitted, completed));
        }
    }

    mastercontrol::OptimizationVisualEvent updateDisplayedPoses(
        const OnlineLoopSolveStamp& frozen, const char* reason, const BatchEndLoopClosureResult& result,
        const PublishedPoses& poses, bool makeEvent)
    {
        mastercontrol::OptimizationVisualEvent event;
        event.sessionEpoch = frozen.sessionEpoch;
        event.oldGlobalVersion = frozen.globalVersion;
        event.newGlobalVersion = frozen.globalVersion + 1;
        event.snapshotCommitOrdinal = frozen.snapshotCommitOrdinal;
        event.triggerReason = reason;
        event.preMaxSurfaceErrMm = static_cast<float>(result.preLoopSurfaceErrorMaxMm);
        event.postMaxSurfaceErrMm = static_cast<float>(result.postLoopSurfaceErrorMaxMm);
        event.solverTimeMs = static_cast<float>(result.solveSeconds * 1000.0);

        std::size_t cursor = 0;
        const auto last = history.empty() ? 0U : history.size() - 1U;
        if (makeEvent) event.frameUpdates.reserve(history.size());
        for (std::size_t i = 0; i < history.size(); ++i) {
            auto& frame = history[i];
            while (cursor < poses.optimized.size() && poses.optimized[cursor].first < frame.ordinal) ++cursor;
            Eigen::Matrix4f target = frame.displayed;
            if (cursor < poses.optimized.size() && poses.optimized[cursor].first == frame.ordinal) {
                target = poses.optimized[cursor].second;
            } else if (frame.ordinal > frozen.snapshotCommitOrdinal) {
                target = poses.localToWorld * frame.local;
            }
            if (makeEvent) {
                mastercontrol::FrameOptimizationDelta delta;
                delta.commitOrdinal = frame.ordinal;
                delta.frameId = frame.frameId;
                delta.oldPose = frame.displayed;
                delta.newPose = target;
                delta.surfaceDeltaMm =
                    (transformPoint(target, frame.centroid) - transformPoint(frame.displayed, frame.centroid)).norm();
                delta.normalizedOrderRank = last != 0 ? static_cast<float>(i) / static_cast<float>(last) : 0.0F;
                delta.normalizedWaveRank = delta.normalizedOrderRank;
                event.frameUpdates.push_back(std::move(delta));
            }
            frame.displayed = target;
        }
        if (makeEvent) fillLoopWaves(result.admittedEdges, event);
        return event;
    }

    void fillLoopWaves(const std::vector<BatchEndLoopEdgeSummary>& edges,
                       mastercontrol::OptimizationVisualEvent& event) const
    {
        auto newest = edges.end();
        std::vector<std::vector<std::size_t>> links(history.size());
        for (auto it = edges.begin(); it != edges.end(); ++it) {
            const auto from = frameIndex(it->anchorCommitOrdinal);
            const auto to = frameIndex(it->currentCommitOrdinal);
            if (from == history.size() || to == history.size()) continue;
            links[from].push_back(to);
            links[to].push_back(from);
            mastercontrol::LoopEdgeVisual edge;
            edge.anchorFrameId = it->anchorFrameId;
            edge.currentFrameId = it->currentFrameId;
            edge.anchorCentroidWorld = transformPoint(history[from].displayed, it->anchorCentroidFrame);
            edge.currentCentroidWorld = transformPoint(history[to].displayed, it->currentCentroidFrame);
            edge.preSurfaceErrorMm = static_cast<float>(it->preSurfaceErrorMm);
            edge.postSurfaceErrorMm = static_cast<float>(it->postSurfaceErrorMm);
            event.loopEdges.push_back(std::move(edge));
            if (newest == edges.end() || it->currentCommitOrdinal > newest->currentCommitOrdinal) newest = it;
        }
        if (newest == edges.end()) return;
        std::vector<int> distances(history.size(), -1);
        std::deque<std::size_t> pending;
        const auto visit = [&](std::size_t i, int level) {
            if (distances[i] < 0) {
                distances[i] = level;
                pending.push_back(i);
            }
        };
        visit(frameIndex(newest->anchorCommitOrdinal), 0);
        visit(frameIndex(newest->currentCommitOrdinal), 0);
        int maxLevel = 0;
        while (!pending.empty()) {
            const auto i = pending.front();
            pending.pop_front();
            const int next = distances[i] + 1;
            maxLevel = std::max(maxLevel, distances[i]);
            if (i != 0) visit(i - 1, next);
            if (i + 1 < history.size()) visit(i + 1, next);
            for (const auto neighbor : links[i]) visit(neighbor, next);
        }
        if (maxLevel != 0) {
            for (std::size_t i = 0; i < distances.size(); ++i) {
                event.frameUpdates[i].normalizedWaveRank =
                    static_cast<float>(distances[i]) / static_cast<float>(maxLevel);
            }
        }
    }

    const OnlineLoopOptions options;
    const bool fastOnlineGeometry;
    mutable std::mutex mutex;
    std::condition_variable cv;
    OnlineLoopSolveStamp stamp{nextSessionEpoch.fetch_add(1), 0, 0, 0};
    bool active = false;
    bool detectorReady = false;
    bool modeEnabled = false;
    bool stopping = false;
    bool computing = false;
    int recoveryQuietFrames = 3;
    bool lostSinceLastCommit = false;
    mastercontrol::FramePointCloudCallbackPtr frameCallback;
    mastercontrol::OptimizationVisualCallbackPtr visualCallback;
    std::deque<std::variant<AcceptedFrameRecord, Publication>> ingress;
    std::shared_ptr<const PublishedPoses> published;
    uint64_t queuedFinal = 0;
    uint64_t handedOffFinal = 0;

    // Both queues retain shared frame handles, not a second image copy.
    std::deque<DetectionFrame> undetected;
    // Only the publisher touches display history; only compute touches solver.
    std::vector<FramePose> history;
    uint64_t lastRecoveryEpisode = 0;
    std::unique_ptr<IncrementalLoopClosureWorker> solver;
    uint64_t detectionCursor = 0;
    OnlineLoopMotion motion;
    OnlineLoopTrigger trigger;
    std::thread compute;
    std::thread publisher;
};

TrackingV3OnlineLoop::TrackingV3OnlineLoop(const OnlineLoopOptions& options,
                                         BatchEndLoopClosureOptions batchOptions)
    : state_(std::make_shared<State>(options, std::move(batchOptions)))
{
}

TrackingV3OnlineLoop::~TrackingV3OnlineLoop()
{
    state_->cancel();
    state_->joinUnlessSelf();
}

void TrackingV3OnlineLoop::setFrameCallback(mastercontrol::FramePointCloudCallbackPtr callback)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->frameCallback = std::move(callback);
}

void TrackingV3OnlineLoop::setOptimizationCallback(mastercontrol::OptimizationVisualCallbackPtr callback)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->visualCallback = std::move(callback);
}

void TrackingV3OnlineLoop::copyCallbacksTo(TrackingV3OnlineLoop& target) const
{
    if (this == &target) return;
    const std::scoped_lock lock(state_->mutex, target.state_->mutex);
    target.state_->frameCallback = state_->frameCallback;
    target.state_->visualCallback = state_->visualCallback;
}

void TrackingV3OnlineLoop::setModeEnabled(bool enabled)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    if (!enabled && state_->modeEnabled) ++state_->stamp.revision;
    state_->modeEnabled = enabled && state_->detectorReady;
    state_->cv.notify_all();
}

void TrackingV3OnlineLoop::resume()
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    state_->active = true;
    if (state_->detectorReady || state_->frameCallback || state_->visualCallback) state_->ensureWorkers();
    state_->cv.notify_all();
}

bool TrackingV3OnlineLoop::suspend(int timeoutMs)
{
    std::unique_lock<std::mutex> lock(state_->mutex);
    state_->active = false;
    ++state_->stamp.revision;
    state_->cv.notify_all();
    // Do not run final FCGF/TSDF beside an online job. Callback dispatch is
    // outside this fence and cannot extend the time spent draining compute.
    const auto done = [&] { return !state_->computing; };
    if (timeoutMs >= 0) {
        if (!state_->cv.wait_for(lock, std::chrono::milliseconds(timeoutMs), done)) return false;
    } else {
        state_->cv.wait(lock, done);
    }
    if (state_->detectorReady) {
        LogInfo("TRACKING_V3_ONLINE_LOOP status=suspended epoch={} committedCursor={} detectionCursor={} pendingEdges={}",
            state_->stamp.sessionEpoch, state_->stamp.snapshotCommitOrdinal,
            state_->detectionCursor, state_->trigger.pending);
    }
    return true;
}

void TrackingV3OnlineLoop::cancel() { state_->cancel(); }

bool TrackingV3OnlineLoop::wantsFrames() const
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    return !state_->stopping && (state_->detectorReady ||
        state_->frameCallback || (state_->options.enableOptimizationEvents && state_->visualCallback));
}

void TrackingV3OnlineLoop::notifyTrackingOutcome(bool accepted, bool previouslyTracking)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    if (!state_->modeEnabled) return;
    if (!accepted && previouslyTracking) {
        state_->recoveryQuietFrames = 0;
        state_->lostSinceLastCommit = true;
    }
    if (accepted && state_->recoveryQuietFrames < 3) {
        if (++state_->recoveryQuietFrames == 3) state_->cv.notify_all();
    }
}

void TrackingV3OnlineLoop::enqueue(AcceptedFrameRecord record)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping || record.commitOrdinal <= state_->stamp.snapshotCommitOrdinal) return;
    state_->ensureWorkers();
    if (state_->stopping) return;
    state_->stamp.snapshotCommitOrdinal = record.commitOrdinal;
    if (state_->detectorReady) {
        state_->undetected.push_back({record, Clock::now(), std::exchange(state_->lostSinceLastCommit, false)});
    }
    state_->ingress.emplace_back(std::move(record));
    state_->cv.notify_all();
}

void TrackingV3OnlineLoop::publishFinal(BatchEndLoopClosureResult result, const Eigen::Matrix4f& cursorLocal)
{
    state_->queuePublication(std::nullopt, cursorLocal, std::move(result));
}

bool TrackingV3OnlineLoop::drainFinal(int timeoutMs)
{
    const auto state = state_;
    std::unique_lock<std::mutex> lock(state->mutex);
    const auto target = state->queuedFinal;
    // A reentrant lifecycle call from the callback cannot wait for itself.
    if (target <= state->handedOffFinal || state->publisher.get_id() == std::this_thread::get_id()) return true;
    const auto done = [&] { return state->stopping || state->handedOffFinal >= target; };
    if (timeoutMs >= 0) {
        (void)state->cv.wait_for(lock, std::chrono::milliseconds(timeoutMs), done);
    } else {
        state->cv.wait(lock, done);
    }
    return state->handedOffFinal >= target;
}

void TrackingV3OnlineLoop::refreshTrackingAnchors(BasicTrackingPipeline& pipeline) const
{
    if (!pipeline.options().useCudaMatureSurfaceTracking) return;
    std::shared_ptr<const PublishedPoses> table;
    uint64_t version = 0;
    {
        const std::lock_guard<std::mutex> lock(state_->mutex);
        table = state_->published;
        version = state_->stamp.globalVersion;
    }
    if (table) {
        // A published pose version changes the display frame only. Convert the
        // corrected history back to the unchanged tracking/TSDF coordinates.
        pipeline.updateMatureSurfacePoses(version,
            onlineLoopTailCorrection(table->localToWorld, Eigen::Matrix4f::Identity()),
            table->optimized);
    }
}

void TrackingV3OnlineLoop::copyLastOnlinePoses(const std::vector<AcceptedFrameRecord>& records,
                                              BatchEndLoopClosureResult& result) const
{
    std::shared_ptr<const PublishedPoses> table;
    {
        const std::lock_guard<std::mutex> lock(state_->mutex);
        table = state_->published;
    }
    if (!table || table->optimized.empty()) return;
    result.optimizedPoses = table->optimized;
    for (const auto& record : records) {
        if (record.commitOrdinal > table->optimized.back().first) {
            result.optimizedPoses.emplace_back(record.commitOrdinal, table->localToWorld * record.pose);
        }
    }
}

} // namespace aidite::slam::tracking_v3
