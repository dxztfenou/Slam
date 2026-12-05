#include "TrackingV3/Runtime/TrackingV3OnlineLoop.h"

#include "Log.h"
#include "TrackingV3/Optimization/BatchEndLoopClosure.h"
#include "TrackingV3/Runtime/OnlineLoopPoseOverlay.h"
#include "TrackingV3/Runtime/TrackingV3Config.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <exception>
#include <mutex>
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

struct FinalResult {
    uint64_t revision = 0;
    uint64_t delivery = 0;
    BatchEndLoopClosureResult result;
};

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

// T1 and T5 own only facts that already passed the geometric verifier.
struct Trigger {
    Clock::time_point first = Clock::time_point::max();
    Clock::time_point lastSolve = Clock::time_point::min();
    std::size_t pending = 0;
    bool strong = false;
    bool emergency = false;

    void retain(const std::vector<BatchEndLoopEdgeSummary>& edges,
                const OnlineLoopOptions& options)
    {
        if (edges.empty()) return;
        if (pending == 0) first = Clock::now();
        pending += edges.size();
        for (const auto& edge : edges) {
            const auto gap = std::abs(static_cast<int64_t>(edge.currentFrameId) - edge.anchorFrameId);
            strong = strong || (gap >= options.minLoopFrameGap &&
                edge.preSurfaceErrorMm >= options.minLoopSurfaceErrorMm);
            emergency = emergency ||
                (gap >= options.minLoopFrameGap && edge.preSurfaceErrorMm >= options.emergencySurfaceErrorMm);
        }
    }

    Clock::time_point due(const OnlineLoopOptions& options) const
    {
        if (pending == 0 || (!strong && pending < options.minNewEdgesToTrigger)) {
            return Clock::time_point::max();
        }
        const auto coalesced = first + std::chrono::milliseconds(options.coalesceWindowMs);
        if (emergency || lastSolve == Clock::time_point::min()) return coalesced;
        return std::max(coalesced, lastSolve + std::chrono::milliseconds(options.cooldownMs));
    }

    void attempted()
    {
        lastSolve = Clock::now();
        first = Clock::time_point::max();
        pending = 0;
        strong = emergency = false;
    }
};

} // namespace

struct TrackingV3OnlineLoop::State : std::enable_shared_from_this<State> {
    explicit State(const OnlineLoopOptions& online, BatchEndLoopClosureOptions batch)
        : options(online)
    {
        if (!options.enabled || !options.enableLoopClosureTrigger) return;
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
        if (worker.joinable()) worker.detach(); // destructive calls made from its own callback
    }

    void joinUnlessSelf()
    {
        if (worker.joinable() && worker.get_id() != std::this_thread::get_id()) worker.join();
    }

    void cancel()
    {
        const std::lock_guard<std::mutex> lock(mutex);
        stopping = true;
        ++stamp.revision;
        ingress.clear();
        cv.notify_all();
    }

    void ensureWorker()
    {
        if (worker.joinable() || stopping) return;
        try {
            worker = std::thread([self = shared_from_this()] {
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
            stopping = true;
            LogWarn("TRACKING_V3_ONLINE_LOOP status=worker_start_failed reason={}", e.what());
        }
    }

    void workerFailed()
    {
        const std::lock_guard<std::mutex> lock(mutex);
        computing = false;
        stopping = true;
        ingress.clear();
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
        bool allowDetection = false;
        while (!stopping) {
            const bool recoveryBusy = FcgfRecoveryActivity::active();
            const bool detect = shouldDetect() && !recoveryBusy;
            // Only discovery can contend for the FCGF GPU. A solve from
            // already verified edges is CPU-only and never updates tracking.
            const auto due = canRunOnline() ? trigger.due(options) : Clock::time_point::max();
            // Do not start a full verification window ahead of an urgent solve.
            const bool urgentSolvePending = trigger.emergency && due != Clock::time_point::max();
            if (due <= Clock::now()) {
                auto frozen = stamp;
                frozen.snapshotCommitOrdinal = detectionCursor;
                const auto pendingEdges = trigger.pending;
                const auto newestEdgeTime = trigger.first;
                trigger.attempted();
                computing = true;
                lock.unlock();
                LogInfo("TRACKING_V3_ONLINE_LOOP status=started kind=Continuous epoch={} version={} cursor={} pendingEdges={} firstEdgeToSolveMs={:.3f}",
                    frozen.sessionEpoch, frozen.globalVersion, frozen.snapshotCommitOrdinal, pendingEdges,
                    std::chrono::duration<double, std::milli>(Clock::now() - newestEdgeTime).count());
                auto result = solver->solve();
                lock.lock();
                computing = false;
                cv.notify_all();
                lock.unlock();
                if (result.optimized && result.postLoopSurfaceErrorMaxMm <= options.maxPostSurfaceErrorMm) {
                    publish(frozen, "LoopClosureAuto", std::move(result), true);
                } else {
                    LogInfo("TRACKING_V3_ONLINE_LOOP status=rejected epoch={} cursor={} reason={} preMaxMm={:.6f} postMaxMm={:.6f}",
                        frozen.sessionEpoch, frozen.snapshotCommitOrdinal,
                        result.optimized ? "configured_surface_gate" : result.statusReason.c_str(),
                        result.preLoopSurfaceErrorMaxMm, result.postLoopSurfaceErrorMaxMm);
                }
                lock.lock();
            } else if (detect && !urgentSolvePending && !undetected.empty() &&
                       (allowDetection || ingress.empty())) {
                auto record = std::move(undetected.front());
                undetected.pop_front();
                const auto pose = currentWorldPose(record);
                const auto epoch = stamp.sessionEpoch;
                computing = true;
                lock.unlock();
                const auto priorSubmaps = solver->sealedSubmapCount();
                auto newEdges = solver->ingest(record, pose);
                detectionCursor = record.commitOrdinal;
                if (solver->sealedSubmapCount() != priorSubmaps) {
                    LogDebug("TRACKING_V3_ONLINE_SUBMAP epoch={} cursor={} submaps={} newEdges={}",
                        epoch, detectionCursor, solver->sealedSubmapCount(), newEdges.size());
                }
                if (trigger.pending == 0 && !newEdges.empty()) {
                    const auto& first = newEdges.front();
                    LogInfo("TRACKING_V3_ONLINE_LOOP status=admitted epoch={} cursor={} anchorFrame={} currentFrame={} source={} gap={} preMm={:.6f} edges={}",
                        epoch, detectionCursor, first.anchorFrameId, first.currentFrameId,
                        first.seedSource, static_cast<int64_t>(first.currentFrameId) - first.anchorFrameId,
                        first.preSurfaceErrorMm, newEdges.size());
                }
                trigger.retain(newEdges, options);
                lock.lock();
                computing = false;
                allowDetection = false;
                cv.notify_all();
            } else if (!ingress.empty()) {
                auto next = std::move(ingress.front());
                ingress.pop_front();
                const auto frameConsumer = frameCallback;
                const bool countSurface = options.enableOptimizationEvents && static_cast<bool>(visualCallback);
                auto currentStamp = stamp;
                const bool backlog = detectorReady;
                lock.unlock();
                if (auto* record = std::get_if<AcceptedFrameRecord>(&next)) {
                    consumeFrame(*record, currentStamp, frameConsumer, countSurface);
                    if (backlog) undetected.push_back(std::move(*record));
                    allowDetection = true;
                } else {
                    auto& final = std::get<FinalResult>(next);
                    currentStamp.revision = final.revision;
                    currentStamp.snapshotCommitOrdinal = final.result.optimizedPoses.back().first;
                    publish(currentStamp, "BatchEnd", std::move(final.result), false, final.delivery);
                    markFinalHandedOff(final.delivery);
                }
                lock.lock();
            } else if (recoveryBusy && shouldDetect()) {
                // FCGF activity spans sessions and doesn't signal this worker.
                cv.wait_for(lock, std::chrono::milliseconds(5));
            } else if (due == Clock::time_point::max()) {
                cv.wait(lock);
            } else {
                cv.wait_until(lock, due);
            }
        }
        undetected.clear();
        lock.unlock();
        solver.reset();
    }

    Eigen::Matrix4f currentWorldPose(const AcceptedFrameRecord& record) const
    {
        if (!published) return record.pose;
        const auto it = std::lower_bound(published->optimized.begin(), published->optimized.end(),
            record.commitOrdinal, [](const auto& pose, uint64_t ordinal) { return pose.first < ordinal; });
        if (it != published->optimized.end() && it->first == record.commitOrdinal) return it->second;
        return (published->localToWorld * record.pose).eval();
    }

    void consumeFrame(const AcceptedFrameRecord& record,
                      const OnlineLoopSolveStamp& current,
                      const mastercontrol::FramePointCloudCallbackPtr& callback,
                      bool countSurface)
    {
        mastercontrol::FramePointCloudEvent event;
        event.sessionEpoch = current.sessionEpoch;
        event.globalVersion = current.globalVersion;
        event.commitOrdinal = record.commitOrdinal;
        event.frameId = record.frameId;
        event.worldPose = currentWorldPose(record);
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

    void publish(const OnlineLoopSolveStamp& frozen, const char* reason,
                 BatchEndLoopClosureResult result, bool continuous, uint64_t delivery = 0)
    {
        if (result.optimizedPoses.empty()) return;
        const auto cursor = frameIndex(frozen.snapshotCommitOrdinal);
        if (cursor == history.size() || result.optimizedPoses.back().first != frozen.snapshotCommitOrdinal) {
            LogWarn("TRACKING_V3_ONLINE_LOOP status=rejected reason=cursor_pose_missing epoch={} cursor={}",
                frozen.sessionEpoch, frozen.snapshotCommitOrdinal);
            return;
        }
        const auto prospective = std::make_shared<PublishedPoses>(PublishedPoses{
            std::move(result.optimizedPoses), Eigen::Matrix4f::Identity()});
        prospective->localToWorld = onlineLoopTailCorrection(history[cursor].local,
            prospective->optimized.back().second);
        mastercontrol::OptimizationVisualCallbackPtr callback;
        uint64_t committedTailCount = 0;
        {
            const std::lock_guard<std::mutex> lock(mutex);
            if (stopping || (continuous && !canRunOnline()) || !canPublishOnlineLoop(frozen, stamp)) {
                LogDebug("TRACKING_V3_ONLINE_LOOP status=stale epoch={} cursor={} version={}",
                    frozen.sessionEpoch, frozen.snapshotCommitOrdinal, frozen.globalVersion);
                return;
            }
            published = prospective;
            committedTailCount = stamp.snapshotCommitOrdinal - frozen.snapshotCommitOrdinal;
            ++stamp.globalVersion;
            if (options.enableOptimizationEvents) callback = visualCallback;
        }
        auto event = updateDisplayedPoses(frozen, reason, result, *prospective, static_cast<bool>(callback));
        if (solver) solver->updatePoses(prospective->optimized);
        LogInfo("TRACKING_V3_ONLINE_LOOP status=published kind={} epoch={} version={} cursor={} frames={} tail={} edges={} preMaxMm={:.6f} postMaxMm={:.6f} solverMs={:.3f}",
            reason, frozen.sessionEpoch, event.newGlobalVersion, frozen.snapshotCommitOrdinal,
            history.size(), committedTailCount, result.admittedEdges.size(),
            result.preLoopSurfaceErrorMaxMm, result.postLoopSurfaceErrorMaxMm, event.solverTimeMs);
        // The final pose version and the callback are now owned by this
        // worker. Stop may cancel later queued frames, but cannot discard it.
        markFinalHandedOff(delivery);
        invokeEvent(callback, event);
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
        const auto last = history.size() - 1U;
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
    mutable std::mutex mutex;
    std::condition_variable cv;
    OnlineLoopSolveStamp stamp{nextSessionEpoch.fetch_add(1), 0, 0, 0};
    bool active = false;
    bool detectorReady = false;
    bool modeEnabled = false;
    bool stopping = false;
    bool computing = false;
    int recoveryQuietFrames = 3;
    mastercontrol::FramePointCloudCallbackPtr frameCallback;
    mastercontrol::OptimizationVisualCallbackPtr visualCallback;
    std::deque<std::variant<AcceptedFrameRecord, FinalResult>> ingress;
    std::shared_ptr<const PublishedPoses> published;
    uint64_t queuedFinal = 0;
    uint64_t handedOffFinal = 0;

    // The worker owns geometric state. Its queue holds shared frame handles
    // already owned by the session, rather than duplicating image buffers.
    std::deque<AcceptedFrameRecord> undetected;
    std::vector<FramePose> history;
    std::unique_ptr<IncrementalLoopClosureWorker> solver;
    uint64_t detectionCursor = 0;
    uint64_t lastRecoveryEpisode = 0;
    Trigger trigger;
    std::thread worker;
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
    if (state_->options.enabled || state_->frameCallback || state_->visualCallback) state_->ensureWorker();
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
    if (!accepted && previouslyTracking) state_->recoveryQuietFrames = 0;
    if (accepted && state_->recoveryQuietFrames < 3) {
        if (++state_->recoveryQuietFrames == 3) state_->cv.notify_all();
    }
}

void TrackingV3OnlineLoop::enqueue(AcceptedFrameRecord record)
{
    const std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping || record.commitOrdinal <= state_->stamp.snapshotCommitOrdinal) return;
    state_->ensureWorker();
    if (state_->stopping) return;
    state_->stamp.snapshotCommitOrdinal = record.commitOrdinal;
    state_->ingress.emplace_back(std::move(record));
    state_->cv.notify_one();
}

void TrackingV3OnlineLoop::publishFinal(BatchEndLoopClosureResult result)
{
    if (!result.optimized || result.optimizedPoses.empty()) return;
    const std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->stopping || state_->stamp.snapshotCommitOrdinal == 0) return;
    state_->ingress.emplace_back(FinalResult{
        state_->stamp.revision, ++state_->queuedFinal, std::move(result)});
    state_->cv.notify_one();
}

bool TrackingV3OnlineLoop::drainFinal(int timeoutMs)
{
    const auto state = state_;
    std::unique_lock<std::mutex> lock(state->mutex);
    const auto target = state->queuedFinal;
    // A reentrant lifecycle call from the callback cannot wait for itself.
    if (target <= state->handedOffFinal || state->worker.get_id() == std::this_thread::get_id()) return true;
    const auto done = [&] { return state->stopping || state->handedOffFinal >= target; };
    if (timeoutMs >= 0) {
        (void)state->cv.wait_for(lock, std::chrono::milliseconds(timeoutMs), done);
    } else {
        state->cv.wait(lock, done);
    }
    return state->handedOffFinal >= target;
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
