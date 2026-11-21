#include "TrackingV3/Reference/TrackingReferenceOctreeWorker.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"

#include "Log.h"

#include <algorithm>
#include <cstring>
#include <exception>
#include <string>
#include <utility>
#include <vector>

namespace aidite::slam::tracking_v3 {
namespace {

// CUDA raycast publishes a borrowed view of three reusable host arrays.
// The accepted frame already has an immutable FrameHandle; only the guide
// needs a copy. Other borrowed reference types stay on the calling thread.
std::optional<SurfaceFrame> freezeGuide(const SurfaceFrame& guide)
{
    if (guide.handle() && guide.handle()->payloadOwner()) {
        return SurfaceFrame(guide.handle());
    }
    if (guide.residency() != FrameResidency::HostOnly ||
        guide.source().kind != SurfaceSourceKind::SurfaceTensor ||
        guide.storage().size() != 3U) {
        return std::nullopt;
    }
    struct GuidePayload {
        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<unsigned char> validity;
    };
    const auto p = guide.storage().tensor(SurfaceAttributeKey::Positions);
    const auto n = guide.storage().tensor(SurfaceAttributeKey::Normals);
    const auto v = guide.storage().tensor(SurfaceAttributeKey::Validity);
    const auto xyzShape = SurfaceTensorShape::image(guide.extent().height, guide.extent().width, 3);
    const auto validShape = SurfaceTensorShape::image(guide.extent().height, guide.extent().width, 1);
    const auto compatible = [](const SurfaceTensor* tensor,
                               const SurfaceTensorShape& shape,
                               SurfaceScalarType type) {
        return tensor->residency() == FrameResidency::HostOnly &&
            tensor->scalarType() == type && tensor->elementCount() == shape.elementCount() &&
            tensor->rank() == shape.rank() && tensor->dim(0) == shape.dim(0) &&
            tensor->dim(1) == shape.dim(1) && tensor->dim(2) == shape.dim(2);
    };
    if (!p || !n || !v ||
        !compatible(p.value, xyzShape, SurfaceScalarType::Float32) ||
        !compatible(n.value, xyzShape, SurfaceScalarType::Float32) ||
        !compatible(v.value, validShape, SurfaceScalarType::UInt8)) {
        return std::nullopt;
    }
    auto payload = std::make_shared<GuidePayload>();
    payload->positions.resize(p.value->elementCount());
    payload->normals.resize(n.value->elementCount());
    payload->validity.resize(v.value->elementCount());
    std::memcpy(payload->positions.data(), p.value->data(), p.value->byteSize());
    std::memcpy(payload->normals.data(), n.value->data(), n.value->byteSize());
    std::memcpy(payload->validity.data(), v.value->data(), v.value->byteSize());

    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = guide.frameId();
    descriptor.timestampNs = guide.timestampNs();
    descriptor.extent = guide.extent();
    descriptor.camera = guide.camera();
    descriptor.qualityHint = guide.qualityHint();
    descriptor.source = guide.source();
    descriptor.source.sourceFrame = payload->positions.data();
    descriptor.source.ownerToken = payload.get();
    SurfaceStorage storage;
    storage.setTensor(SurfaceTensor::external(SurfaceAttributeKey::Positions,
        SurfaceScalarType::Float32, xyzShape, payload->positions.data(), FrameResidency::HostOnly));
    storage.setTensor(SurfaceTensor::external(SurfaceAttributeKey::Normals,
        SurfaceScalarType::Float32, xyzShape, payload->normals.data(), FrameResidency::HostOnly));
    storage.setTensor(SurfaceTensor::external(SurfaceAttributeKey::Validity,
        SurfaceScalarType::UInt8, validShape, payload->validity.data(), FrameResidency::HostOnly));
    return SurfaceFrame(std::make_shared<FrameStorage>(
        std::move(descriptor), std::move(payload), std::move(storage)));
}

// This is the total number of outstanding jobs, including the one being applied.
constexpr std::size_t kCapacity = 3;

} // namespace

TrackingReferenceOctreeWorker::TrackingReferenceOctreeWorker(SurfaceMap& map)
    : map_(map), worker_([this] { run(); })
{
}

TrackingReferenceOctreeWorker::~TrackingReferenceOctreeWorker()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closing_ = true;
    }
    wake_.notify_all();
    worker_.join();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        meshClosing_ = true;
    }
    wake_.notify_all();
    if (meshPublisher_.joinable()) meshPublisher_.join();
}

bool TrackingReferenceOctreeWorker::enqueue(const SurfaceMapIntegrationRequest& request,
                                            uint64_t ordinal)
{
    if (!request.frame || !request.frame->handle() ||
        !request.frame->handle()->payloadOwner() || ordinal == 0U ||
        (request.refreshReferenceGuide && request.orderedReferencePoseValid &&
         request.orderedReferenceNativeView != nullptr)) {
        return false;
    }
    Job job;
    job.request = request;
    job.frame = request.frame->handle();
    job.ordinal = ordinal;
    const auto copyStart = Clock::now();
    if (request.refreshReferenceGuide && request.orderedReferencePoseValid &&
        request.orderedReferenceFrame != nullptr) {
        job.guide = freezeGuide(*request.orderedReferenceFrame);
        if (!job.guide) return false;
    }
    job.request.frame = nullptr;
    job.request.orderedReferenceFrame = nullptr;
    job.request.orderedReferenceNativeView = nullptr;
    job.request.orderedReferenceNativeViewKind = ReferenceNativeViewKind::None;
    const auto waitStart = Clock::now();
    {
        std::unique_lock<std::mutex> lock(mutex_);
        guideCopySec_ += std::chrono::duration<double>(waitStart - copyStart).count();
        const auto pending = [&] { return queue_.size() + (busy_ ? 1U : 0U); };
        if (pending() == kCapacity) ++full_;
        wake_.wait(lock, [&] { return pending() < kCapacity; });
        job.enqueued = Clock::now();
        waitSec_ += std::chrono::duration<double>(job.enqueued - waitStart).count();
        queue_.push_back(std::move(job));
        ++enqueued_;
        peak_ = std::max(peak_, pending());
    }
    wake_.notify_all();
    return true;
}

void TrackingReferenceOctreeWorker::run()
{
    for (;;) {
        Job job;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return closing_ || !queue_.empty(); });
            if (queue_.empty()) return;
            job = std::move(queue_.front());
            queue_.pop_front();
            busy_ = true;
        }
        const auto begin = Clock::now();
        const SurfaceFrame frame(job.frame);
        job.request.frame = &frame;
        job.request.orderedReferenceFrame = job.guide ? &*job.guide : nullptr;
        auto status = TrackingStatusCode::ComputeFailed;
        auto rejection = SurfaceMapInputRejection::None;
        std::string reason;
        try {
            const auto update = map_.integrate(job.request);
            status = update && !update.value.integrated
                ? TrackingStatusCode::ComputeFailed : update.code;
            if (isEmptySurfaceMapInput(update)) rejection = update.value.inputRejection;
            if (isFailure(status)) reason = update.error.reason;
        } catch (const std::exception& error) {
            reason = error.what();
        } catch (...) {
            reason = "unknown integration exception";
        }
        const auto end = Clock::now();
        if (isOk(status) && realtimeMap_) {
            const int frames = realtimeMap_->stats().integratedFrameCount;
            if (frames >= minMeshFrames_ && (frames == minMeshFrames_ || frames % meshInterval_ == 0)) {
                collectRealtimeChunks(frame.frameId(), job.request.frameToMapPose);
            }
        }
        const double queuedMs = std::chrono::duration<double, std::milli>(
            begin - job.enqueued).count();
        const double integrateMs = std::chrono::duration<double, std::milli>(end - begin).count();
        if (aftercure::Log::GetLog() != nullptr) {
            LogDebug("TRACKING_V3_OCTREE_APPLIED frameId={} ordinal={} queueMs={:.3f} integrateMs={:.3f} status={}",
                frame.frameId(), job.ordinal, queuedMs, integrateMs, static_cast<int>(status));
            if (rejection != SurfaceMapInputRejection::None) {
                LogDebug("TRACKING_V3_OCTREE_INPUT_SKIPPED frameId={} ordinal={} reason={}",
                    frame.frameId(), job.ordinal, reason);
            } else if (isFailure(status)) {
                LogError("TRACKING_V3_OCTREE_INTEGRATION_FAILED frameId={} ordinal={} code={} reason={}",
                    frame.frameId(), job.ordinal, static_cast<int>(status), reason);
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (isOk(status)) {
                ++integrated_;
                lastApplied_ = job.ordinal;
                lastConsumed_ = job.ordinal;
            } else if (rejection != SurfaceMapInputRejection::None) {
                if (rejection == SurfaceMapInputRejection::NoValidPoints) {
                    ++skippedNoValid_;
                } else {
                    ++skippedNoConsistent_;
                }
                lastConsumed_ = job.ordinal;
            } else {
                ++failed_;
                if (isOk(failure_)) failure_ = status;
            }
            maxQueueAgeMs_ = std::max(maxQueueAgeMs_, queuedMs);
            integrationSec_ += integrateMs / 1000.0;
            busy_ = false;
        }
        wake_.notify_all();
    }
}

TrackingStatusCode TrackingReferenceOctreeWorker::drain(int timeoutMs)
{
    std::unique_lock<std::mutex> lock(mutex_);
    const auto empty = [&] { return queue_.empty() && !busy_; };
    if (timeoutMs < 0) {
        wake_.wait(lock, empty);
    } else if (!wake_.wait_for(lock, std::chrono::milliseconds(timeoutMs), empty)) {
        return TrackingStatusCode::Timeout;
    }
    return failure_;
}

int TrackingReferenceOctreeWorker::integratedFrames() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return integrated_;
}

int TrackingReferenceOctreeWorker::skippedInputFrames() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return skippedNoValid_ + skippedNoConsistent_;
}

void TrackingReferenceOctreeWorker::log(double residentUpdateSeconds) const
{
    std::lock_guard<std::mutex> lock(mutex_);
    LogInfo("TRACKING_V3_OCTREE_QUEUE enqueued={} applied={} failed={} pending={} skippedNoValid={} skippedNoConsistent={} lastAppliedOrdinal={} lastConsumedOrdinal={} peak={} full={} maxQueueAgeMs={:.3f} backpressureSec={:.6f} guideCopySec={:.6f} integrationSec={:.6f} cudaUpdateSec={:.6f}",
        enqueued_, integrated_, failed_, queue_.size() + (busy_ ? 1U : 0U),
        skippedNoValid_, skippedNoConsistent_, lastApplied_, lastConsumed_,
        peak_, full_, maxQueueAgeMs_, waitSec_, guideCopySec_, integrationSec_, residentUpdateSeconds);
    if (realtimeMap_) {
        LogInfo("TRACKING_V3_REALTIME_MESH_QUEUE batches={} merged={} pendingBlocks={} peakBlocks={} extractSec={:.6f} callbackSec={:.6f} status={}",
            meshBatches_, meshMerged_, pendingChunks_.size(), meshPendingPeak_, meshExtractSec_,
            meshCallbackSec_, static_cast<int>(meshFailure_));
    }
}

bool TrackingReferenceOctreeWorker::enableRealtimeChunks(int interval, int minIntegratedFrames)
{
    // Called before this session admits its first integration.
    realtimeMap_ = dynamic_cast<LegacyOctreeTsdfBackend*>(&map_);
    if (!realtimeMap_) return false;
    realtimeMap_->enableRealtimeChunkCapture();
    meshInterval_ = interval;
    minMeshFrames_ = minIntegratedFrames;
    meshPublisher_ = std::thread([this] { publishMeshes(); });
    return true;
}

void TrackingReferenceOctreeWorker::setMeshCallback(SurfaceMeshCallback callback)
{
    std::lock_guard<std::mutex> lock(mutex_);
    meshCallback_ = std::move(callback);
}

void TrackingReferenceOctreeWorker::collectRealtimeChunks(int frameId, const Eigen::Matrix4f& pose)
{
    const auto begin = Clock::now();
    SurfaceMeshChunks chunks;
    try {
        chunks = realtimeMap_->extractRealtimeChunks();
    } catch (...) {
        std::lock_guard<std::mutex> lock(mutex_);
        meshFailure_ = TrackingStatusCode::ComputeFailed;
        LogError("TRACKING_V3_REALTIME_MESH_EXTRACT_FAILED frameId={}", frameId);
        return;
    }
    const double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
    {
        std::lock_guard<std::mutex> lock(mutex_);
        meshExtractSec_ += elapsed;
        if (chunks.empty()) return;
        // A single pending replacement (or tombstone) per spatial block.
        // This stays bounded by the map, independent of callback backlog.
        for (auto& entry : chunks) {
            meshMerged_ += !pendingChunks_.insert_or_assign(entry.first, std::move(entry.second)).second;
        }
        meshPendingPeak_ = std::max(meshPendingPeak_, pendingChunks_.size());
        pendingMeshFrame_ = frameId;
        pendingMeshPose_ = pose;
    }
    LogDebug("TRACKING_V3_REALTIME_MESH_READY frameId={} chunks={} extractMs={:.3f}",
        frameId, chunks.size(), elapsed * 1000.0);
    wake_.notify_all();
}

void TrackingReferenceOctreeWorker::flushRealtimeChunks(int frameId, const Eigen::Matrix4f& pose)
{
    if (realtimeMap_ && frameId >= 0) collectRealtimeChunks(frameId, pose);
}

SurfaceMeshChunks TrackingReferenceOctreeWorker::fullRealtimeChunks()
{
    return realtimeMap_ ? realtimeMap_->extractRealtimeChunks(true) : SurfaceMeshChunks{};
}

void TrackingReferenceOctreeWorker::publishMeshes()
{
    for (;;) {
        SurfaceMeshChunks chunks;
        SurfaceMeshCallback callback;
        Eigen::Matrix4f pose;
        int frameId = -1;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] { return meshClosing_ || !pendingChunks_.empty(); });
            if (pendingChunks_.empty()) return;
            chunks.swap(pendingChunks_);
            pose = pendingMeshPose_;
            frameId = pendingMeshFrame_;
            callback = meshCallback_;
            meshPublishing_ = true;
        }
        const auto begin = Clock::now();
        bool ok = true;
        if (callback) {
            std::size_t vertices = 0, faces = 0, removed = 0;
            for (const auto& entry : chunks) {
                const auto n = std::get<0>(entry.second).size();
                vertices += n;
                faces += std::get<3>(entry.second).size();
                removed += n == 0;
            }
            try {
                LogInfo("TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshDelta frameId={} chunks={} vertices={} faces={} removed={}",
                    frameId, chunks.size(), vertices, faces, removed);
                callback(chunks, pose, frameId);
            } catch (...) {
                ok = false;
                LogError("TRACKING_V3_REALTIME_MESH_CALLBACK_FAILED frameId={}", frameId);
            }
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (callback) ++meshBatches_;
            if (!ok) meshFailure_ = TrackingStatusCode::ComputeFailed;
            meshCallbackSec_ += std::chrono::duration<double>(Clock::now() - begin).count();
            meshPublishing_ = false;
        }
        wake_.notify_all();
    }
}

TrackingStatusCode TrackingReferenceOctreeWorker::drainMeshCallbacks(int timeoutMs)
{
    if (!meshPublisher_.joinable()) return TrackingStatusCode::Ok;
    if (meshPublisher_.get_id() == std::this_thread::get_id()) return TrackingStatusCode::InvalidInput;
    std::unique_lock<std::mutex> lock(mutex_);
    const auto empty = [&] { return pendingChunks_.empty() && !meshPublishing_; };
    if (timeoutMs < 0) {
        wake_.wait(lock, empty);
    } else if (!wake_.wait_for(lock, std::chrono::milliseconds(timeoutMs), empty)) {
        return TrackingStatusCode::Timeout;
    }
    return meshFailure_;
}

} // namespace aidite::slam::tracking_v3
