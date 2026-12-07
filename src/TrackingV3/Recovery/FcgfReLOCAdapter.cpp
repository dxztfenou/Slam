#include "TrackingV3/Recovery/FcgfReLOCAdapter.h"

#include "Log.h"
#include "TrackingV3/Commit/AcceptedFrameStore.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <system_error>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

const SurfaceTensor* hostPositions(const SurfaceView& view)
{
    const auto tensor = view.tensor(SurfaceAttributeKey::Positions);
    if (!tensor || tensor.value->scalarType() != SurfaceScalarType::Float32 ||
        tensor.value->residency() == FrameResidency::DeviceRequired) {
        return nullptr;
    }
    const int rank = tensor.value->rank();
    return (rank == 2 || rank == 3) && tensor.value->dim(rank - 1) == 3 ? tensor.value : nullptr;
}

const float* fcgfPoints(const SurfaceFrame& frame, std::vector<float>& packed, std::size_t& count)
{
    const auto view = frame.view(FrameResidency::HostOnly);
    const auto* xyz = hostPositions(view);
    if (!xyz) return nullptr;
    const auto* points = static_cast<const float*>(xyz->data());
    count = xyz->elementCount() / 3;
    if (xyz->rank() == 2) return points;

    // 扫描仪图像网格保留无效像素，仅提取有效 XYZ
    const auto mask = view.tensor(SurfaceAttributeKey::Validity);
    if (!mask || mask.value->residency() == FrameResidency::DeviceRequired ||
        mask.value->scalarType() != SurfaceScalarType::UInt8 || mask.value->rank() != 3 ||
        mask.value->dim(0) != xyz->dim(0) || mask.value->dim(1) != xyz->dim(1) || mask.value->dim(2) != 1) {
        return nullptr;
    }
    const auto* valid = static_cast<const uint8_t*>(mask.value->data());
    packed.reserve(xyz->elementCount());
    for (std::size_t i = 0; i < count; ++i) {
        if (valid[i]) packed.insert(packed.end(), points + 3 * i, points + 3 * (i + 1));
    }
    count = packed.size() / 3;
    return packed.empty() ? nullptr : packed.data();
}

PriorPoseFineAlignerOptions recoveryAlignmentOptions()
{
    PriorPoseFineAlignerOptions options;
    options.maxIterations = 6;
    options.maxSourcePoints = 4096;
    options.maxCorrespondenceDistanceMm = 0.8;
    options.maxPoseUpdateTranslationMm = 2.0;
    options.maxPoseUpdateRotationRad = 0.20;
    return options;
}

double rotationDistance(const Eigen::Matrix4f& a, const Eigen::Matrix4f& b)
{
    const float trace = (a.topLeftCorner<3, 3>().transpose() * b.topLeftCorner<3, 3>()).trace();
    return std::acos(std::clamp((trace - 1.0F) * 0.5F, -1.0F, 1.0F));
}

float translationDistance(const Eigen::Matrix4f& a, const Eigen::Matrix4f& b)
{
    return (a.col(3) - b.col(3)).norm();
}

// 在当前帧牙面质心处度量两个候选位姿的物理错位，避免 110mm 相机杠杆臂将
// 同一牙面盆地的微小旋转差异放大为相机光心大位移而误判为 ambiguous。
Eigen::Vector3f computePointsCentroid(const float* points, std::size_t count)
{
    if (points == nullptr || count == 0U) {
        return Eigen::Vector3f(0.0F, 0.0F, 110.0F);
    }
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    const std::size_t stride = std::max<std::size_t>(1U, count / 4096U);
    std::size_t used = 0;
    for (std::size_t i = 0; i < count; i += stride) {
        sum += Eigen::Vector3d(points[3 * i], points[3 * i + 1], points[3 * i + 2]);
        ++used;
    }
    return used > 0U ? (sum / static_cast<double>(used)).cast<float>()
                     : Eigen::Vector3f(0.0F, 0.0F, 110.0F);
}

float surfaceDistance(const Eigen::Matrix4f& a, const Eigen::Matrix4f& b,
                      const Eigen::Vector3f& localCentroid)
{
    const Eigen::Vector3f pa = a.topLeftCorner<3, 3>() * localCentroid + a.block<3, 1>(0, 3);
    const Eigen::Vector3f pb = b.topLeftCorner<3, 3>() * localCentroid + b.block<3, 1>(0, 3);
    return (pa - pb).norm();
}

} // namespace

FcgfReLOCAdapter::FcgfReLOCAdapter(const FcgfOptions& options, PointCloudSurfaceMap& map,
                                   const SurfacePoseValidatorOptions& validatorOptions,
                                   ReLOCAdapter& legacy)
    : legacy_(legacy)
    , map_(map)
    , index_(options)
    , aligner_(recoveryAlignmentOptions())
    , validator_(validatorOptions)
    , fcgfAvailable_(index_.available())
{
    if (aftercure::Log::GetLog() != nullptr && !fcgfAvailable_) {
        LogWarn("TRACKING_V3_FCGF disabled: {}", index_.error());
    }
    if (fcgfAvailable_) {
        indexWorker_ = std::thread([this] { runIndexWorker(); });
    }
}

FcgfReLOCAdapter::~FcgfReLOCAdapter()
{
    {
        const std::lock_guard<std::mutex> lock(indexMutex_);
        stoppingWorker_ = true;
    }
    indexCv_.notify_all();
    if (indexWorker_.joinable()) {
        indexWorker_.join();
    }
}

bool FcgfReLOCAdapter::available() const noexcept
{
    return fcgfAvailable_ || legacy_.available();
}

void FcgfReLOCAdapter::setCancelled(bool cancelled) noexcept
{
    cancelled_.store(cancelled, std::memory_order_relaxed);
    if (cancelled) {
        {
            const std::lock_guard<std::mutex> lock(indexMutex_);
            insertQueue_.clear();
        }
        indexCv_.notify_all();
    }
}

void FcgfReLOCAdapter::runIndexWorker()
{
    for (;;) {
        PendingReference job;
        {
            std::unique_lock<std::mutex> lock(indexMutex_);
            indexCv_.wait(lock, [&] { return stoppingWorker_ || !insertQueue_.empty(); });
            if (stoppingWorker_ && insertQueue_.empty()) {
                return;
            }
            if (cancelled_.load(std::memory_order_relaxed)) {
                insertQueue_.clear();
                indexCv_.notify_all();
                continue;
            }
            job = std::move(insertQueue_.front());
            insertQueue_.pop_front();
            workerBusy_ = true;
        }

        bool inserted = false;
        try {
            std::vector<float> packed;
            std::size_t count = 0;
            const auto* points = fcgfPoints(job.frame, packed, count);
            inserted = (points != nullptr) && index_.insert(job.frameId, job.pose, points, count);
            if (!inserted && aftercure::Log::GetLog() != nullptr) {
                LogDebug("TRACKING_V3_FCGF reference={} failed: {}", job.frameId, index_.error());
            }
        } catch (const std::exception& e) {
            if (aftercure::Log::GetLog() != nullptr) {
                LogWarn("TRACKING_V3_FCGF reference extraction failed: {}", e.what());
            }
        }

        {
            const std::lock_guard<std::mutex> lock(indexMutex_);
            if (inserted) {
                ++indexedCount_;
                if (indexedCount_ == 1 && aftercure::Log::GetLog() != nullptr) {
                    LogInfo("TRACKING_V3_FCGF_INDEX_READY referenceFrame={}", job.frameId);
                }
            }
            workerBusy_ = false;
        }
        indexCv_.notify_all();
    }
}

void FcgfReLOCAdapter::flushPendingInserts()
{
    std::unique_lock<std::mutex> lock(indexMutex_);
    indexCv_.wait(lock, [&] {
        return stoppingWorker_ || cancelled_.load(std::memory_order_relaxed) ||
               (!workerBusy_ && insertQueue_.empty());
    });
}

void FcgfReLOCAdapter::onFrameCommitted(const AcceptedFrameRecord& record)
{
    // 未融入主地图的临时试探恢复帧不清空 FCGF 连续确认盆地，也不写入参考库
    if (record.mapRequest.integrationMode ==
        SurfaceMapIntegrationMode::ReferenceOnlyProvisional) {
        return;
    }
    pending_.clear();
    if (!fcgfAvailable_ || !record.decision.poseValid || !record.pose.allFinite() ||
        cancelled_.load(std::memory_order_relaxed)) {
        return;
    }
    if (!hostPositions(record.frame.view(FrameResidency::HostOnly))) return;

    // 关键帧筛选完全由确定性位姿几何步长决定，与后台特征抽取线程调度快慢解耦，保证每次回放参考库逐帧一致
    if (lastScheduledPose_ && translationDistance(record.pose, *lastScheduledPose_) < 1.0F &&
        rotationDistance(record.pose, *lastScheduledPose_) < 0.05236) {
        return;
    }
    lastScheduledPose_ = record.pose;
    {
        std::unique_lock<std::mutex> lock(indexMutex_);
        constexpr std::size_t kMaxPendingInserts = 16U;
        indexCv_.wait(lock, [&] {
            return stoppingWorker_ || cancelled_.load(std::memory_order_relaxed) ||
                   insertQueue_.size() < kMaxPendingInserts;
        });
        if (stoppingWorker_ || cancelled_.load(std::memory_order_relaxed)) {
            return;
        }
        insertQueue_.push_back(PendingReference{record.frameId, record.pose, record.frame});
    }
    indexCv_.notify_one();
}

std::optional<FcgfReLOCAdapter::Refined> FcgfReLOCAdapter::refine(
    PointCloudSurfaceMap& map, const ReLOCRequest& request,
    const Eigen::Matrix4f& seed, RefinementCounts& counts)
{
    SurfaceMapReferenceRequest query;
    query.frameId = request.frameId;
    query.frame = request.frame;
    query.predictedPose = seed;
    query.predictedPoseValid = true;
    auto reference = map.buildReference(query);
    if (!reference || reference.value.reference.quality.overlap < 0.25) return std::nullopt;
    ++counts.mapSupported;

    AlignmentRequest alignment;
    alignment.frameId = request.frameId;
    alignment.frame = request.frame;
    alignment.reference = reference.value.reference;
    alignment.referenceSource = alignment.reference.source;
    alignment.initialPose = seed;
    alignment.initialPoseValid = true;
    alignment.priorSource = MotionPriorSource::Reloc;
    const auto fine = aligner_.align(alignment);
    if (!fine || !fine.value.pointToPlaneUsed || !fine.value.pose.allFinite()) return std::nullopt;
    ++counts.pointToPlane;

    ValidationInput validation;
    validation.frameId = request.frameId;
    validation.frameQuality = request.frameQuality;
    validation.alignment = fine.value;
    validation.reference = alignment.reference;
    validation.referenceQuality = alignment.reference.quality;
    MotionPriorCandidate relocPrior;
    relocPrior.source = MotionPriorSource::Reloc;
    relocPrior.pose = seed;
    relocPrior.poseValid = true;
    relocPrior.confidence = std::max(fine.value.confidence, 1.0e-3);
    validation.priorCandidates.push_back(std::move(relocPrior));
    validation.lastAcceptedPose = request.lastAcceptedPose;
    validation.lastAcceptedPoseValid = request.lastAcceptedPoseValid;
    validation.lastAcceptedFrameId = request.lastAcceptedFrameId;
    const auto decision = validator_.decide(validation);
    if (!decision || decision.value.type != TrackingDecisionType::Accepted) {
        ++counts.validatorRejected;
        counts.lastReason = decision.value.reason;
        if (aftercure::Log::GetLog() != nullptr) {
            LogDebug("TRACKING_V3_FCGF frame={} rejected by validator reason={} overlap={} residual={}",
                     request.frameId, static_cast<int>(decision.value.reason), fine.value.overlap, fine.value.residual);
        }
        return std::nullopt;
    }

    ReLOCCandidate candidate;
    candidate.frameId = request.frameId;
    candidate.source = ReLOCCandidateSource::FineAlignment;
    candidate.stage = ReLOCFailureStage::FineAlignment;
    candidate.status = TrackingStatusCode::Ok;
    candidate.pose = fine.value.pose;
    candidate.poseValid = true;
    candidate.residual = fine.value.residual;
    candidate.overlap = fine.value.overlap;
    candidate.correspondenceCount = fine.value.correspondenceCount;
    candidate.candidateValid = true;
    candidate.selectedDelta = translationDistance(candidate.pose, seed);
    return Refined{candidate, fine.value};
}

std::optional<Eigen::Matrix4f> FcgfReLOCAdapter::predictFromAdjacentFrame(
    const ReLOCRequest& request, const Pending& previous)
{
    // 在相机坐标系下直接量测相邻两帧短步运动，避免把扫描头位移与误匹配混淆
    PointCloudSurfaceMap local;
    local.setSpatialIndexMaxPointCount(30000);
    local.setSpatialIndexMaxPointsPerVoxel(12);
    SurfaceMapIntegrationRequest update;
    update.frame = &previous.frame;
    update.poseValid = true;
    if (!local.integrate(update)) return std::nullopt;
    ReLOCRequest localRequest = request;
    localRequest.lastAcceptedPose = Eigen::Matrix4f::Identity();
    localRequest.lastAcceptedFrameId = previous.frameId;
    RefinementCounts counts;
    const auto step = refine(local, localRequest, Eigen::Matrix4f::Identity(), counts);
    if (!step) return std::nullopt;
    return step->candidate.pose;
}

TrackingResult<ReLOCResult> FcgfReLOCAdapter::tryRecover(const ReLOCRequest& request)
{
    if (!fcgfAvailable_ || !request.frame) return legacy_.tryRecover(request);
    const FcgfRecoveryActivity recovery;
    std::vector<float> packed;
    std::size_t count = 0;
    const auto* points = fcgfPoints(*request.frame, packed, count);
    if (!points) return legacy_.tryRecover(request);

    auto result = TrackingResult<ReLOCResult>::failure(
        TrackingStatusCode::ComputeFailed, "FcgfReLOCAdapter", "no confirmed FCGF pose");
    result.value.frameId = request.frameId;
    result.value.status = result.code;
    result.value.failureStage = ReLOCFailureStage::FeatureReLOC;
    auto previousList = std::exchange(pending_, {});
    if (cancelled_.load(std::memory_order_relaxed)) return result;
    flushPendingInserts();
    const auto matches = index_.query(points, count, request.frameId - 1, true);
    if (aftercure::Log::GetLog() != nullptr) {
        LogDebug("TRACKING_V3_FCGF frame={} cached={} coarseMatches={} error={}",
                 request.frameId, indexedCount_, matches.size(), index_.error());
    }
    result.value.failureStage = ReLOCFailureStage::FineAlignment;

    std::vector<Refined> candidates;
    RefinementCounts counts;
    for (const auto& match : matches) {
        if (cancelled_.load(std::memory_order_relaxed)) return result;
        const Eigen::Matrix4f seed = match.referencePose * match.targetFromQuery;
        if (auto candidate = refine(map_, request, seed, counts)) {
            if (aftercure::Log::GetLog() != nullptr) {
                const auto st = seed.topRightCorner<3, 1>();
                const auto ct = candidate->candidate.pose.topRightCorner<3, 1>();
                LogDebug("TRACKING_V3_FCGF_CAND_PROBE frame={} refId={} sim={:.9f} fcgfCorr={} fcgfRes={:.9f} "
                         "seedT=({:.9f},{:.9f},{:.9f}) fineT=({:.9f},{:.9f},{:.9f}) corr={}",
                    request.frameId, match.id, match.similarity, match.correspondences,
                    match.residualMm, st.x(), st.y(), st.z(), ct.x(), ct.y(), ct.z(),
                    candidate->candidate.correspondenceCount);
            }
            candidates.push_back(*candidate);
        }
    }
    if (cancelled_.load(std::memory_order_relaxed)) return result;
    if (candidates.empty()) {
        if (aftercure::Log::GetLog() != nullptr) {
            LogInfo("TRACKING_V3_FCGF frame={} rejected coarse={} mapSupported={} pointToPlane={} validatorRejected={} lastRisk={}",
                    request.frameId, matches.size(), counts.mapSupported, counts.pointToPlane,
                    counts.validatorRejected, static_cast<int>(counts.lastReason));
        }
        return result;
    }

    const Eigen::Vector3f queryCentroid = computePointsCentroid(points, count);
    const auto scoreLess = [](const auto& a, const auto& b) {
        return a.candidate.overlap / (1.0 + a.candidate.residual / 0.5) <
            b.candidate.overlap / (1.0 + b.candidate.residual / 0.5);
    };
    const auto agrees = [&](const Eigen::Matrix4f& a, const Eigen::Matrix4f& b) {
        return surfaceDistance(a, b, queryCentroid) <= 2.0F && rotationDistance(a, b) <= 0.20;
    };

    // 连续两帧交叉验证：仅计算一次相机系短步，再在所有暂存盆地中检查是否有唯一确认盆地
    const bool consecutive = !previousList.empty() &&
        previousList.front().frameId + 1 == request.frameId;
    std::vector<Refined> confirmedBasins;
    bool hasLocalStep = false;
    bool hasSeedRefined = false;
    if (consecutive) {
        const auto relativeStep = predictFromAdjacentFrame(request, previousList.front());
        hasLocalStep = relativeStep.has_value();
        if (relativeStep) {
            for (const auto& prev : previousList) {
                if (cancelled_.load(std::memory_order_relaxed)) return result;
                const Eigen::Matrix4f temporalSeed = prev.pose * (*relativeStep);
                const auto confirmation = refine(map_, request, temporalSeed, counts);
                if (!confirmation) continue;
                hasSeedRefined = true;
                if (!agrees(temporalSeed, confirmation->candidate.pose)) continue;
                auto basinBest = candidates.end();
                for (auto it = candidates.begin(); it != candidates.end(); ++it) {
                    if (agrees(temporalSeed, it->candidate.pose) &&
                        agrees(confirmation->candidate.pose, it->candidate.pose) &&
                        (basinBest == candidates.end() || scoreLess(*basinBest, *it))) {
                        basinBest = it;
                    }
                }
                if (basinBest != candidates.end()) {
                    const bool duplicateBasin = std::any_of(
                        confirmedBasins.begin(), confirmedBasins.end(),
                        [&](const Refined& existing) {
                            return agrees(existing.candidate.pose, basinBest->candidate.pose);
                        });
                    if (!duplicateBasin) {
                        confirmedBasins.push_back(*basinBest);
                    }
                }
            }
        }
    }

    const bool uniquelyConfirmed = confirmedBasins.size() == 1U;
    if (uniquelyConfirmed) {
        auto& best = confirmedBasins.front().candidate;
        if (aftercure::Log::GetLog() != nullptr) {
            LogInfo("TRACKING_V3_FCGF frame={} confirmed=true coarse={} fine={} overlap={:.3f} residualMm={:.4f}",
                    request.frameId, matches.size(), candidates.size(), best.overlap, best.residual);
        }
        ReLOCResult recovered = result.value;
        recovered.status = TrackingStatusCode::Ok;
        recovered.failureStage = ReLOCFailureStage::Accepted;
        recovered.accepted = true;
        recovered.candidateCount = 1;
        best.selectable = true;
        recovered.candidates.push_back(best);
        recovered.nativeAlignment = confirmedBasins.front().alignment;
        return TrackingResult<ReLOCResult>::success(std::move(recovered));
    }

    // 未能唯一确认时，按得分降序提取最多 3 个互异盆地暂存给下一帧做独立双帧裁决，绝不单帧提交
    std::vector<Refined> sorted = candidates;
    std::sort(sorted.begin(), sorted.end(), [&](const Refined& a, const Refined& b) {
        return scoreLess(b, a);
    });
    constexpr std::size_t kMaxPendingBasins = 3U;
    for (const auto& item : sorted) {
        const bool sameBasin = std::any_of(pending_.begin(), pending_.end(), [&](const Pending& p) {
            return agrees(p.pose, item.candidate.pose);
        });
        if (!sameBasin) {
            pending_.push_back(Pending{request.frameId, request.lastAcceptedFrameId, item.candidate.pose, *request.frame});
            if (pending_.size() >= kMaxPendingBasins) break;
        }
    }

    if (aftercure::Log::GetLog() != nullptr) {
        if (confirmedBasins.size() > 1U) {
            LogInfo("TRACKING_V3_FCGF frame={} rejected ambiguous confirmedBasins={} fine={} consecutive={} localStep={} seedRefined={}",
                    request.frameId, confirmedBasins.size(), candidates.size(), consecutive, hasLocalStep, hasSeedRefined);
        } else {
            const auto& top = sorted.front().candidate;
            LogInfo("TRACKING_V3_FCGF frame={} confirmed=false coarse={} fine={} pendingBasins={} overlap={:.3f} residualMm={:.4f}",
                    request.frameId, matches.size(), candidates.size(), pending_.size(), top.overlap, top.residual);
        }
    }
    return result;
}

} // namespace aidite::slam::tracking_v3
