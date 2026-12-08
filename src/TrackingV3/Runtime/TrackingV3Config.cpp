#include "TrackingV3/Runtime/TrackingV3Config.h"
#include "TrackingV3/Fcgf/FcgfJson.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <thread>
#include <utility>

namespace aidite::slam::tracking_v3 {
namespace {

std::string normalizeToken(const std::string& value)
{
    std::string token;
    token.reserve(value.size());
    for (const unsigned char character : value) {
        if ((character >= 'A' && character <= 'Z') ||
            (character >= 'a' && character <= 'z') ||
            (character >= '0' && character <= '9')) {
            token.push_back(static_cast<char>(std::tolower(character)));
        }
    }
    return token;
}

bool isTrackingV3Backend(const std::string& value)
{
    const std::string token = normalizeToken(value);
    return token == "trackingv3" || token == "v3";
}

bool isLegacyBackend(const std::string& value)
{
    const std::string token = normalizeToken(value);
    return token == "legacy" || token == "legacytracking" || token == "teethslam";
}

std::string configDigest(const nlohmann::json& root)
{
    const std::string canonical = root.dump();
    uint64_t hash = 1469598103934665603ULL;
    for (const unsigned char character : canonical) {
        hash ^= static_cast<uint64_t>(character);
        hash *= 1099511628211ULL;
    }

    std::ostringstream stream;
    stream << std::hex << std::setfill('0') << std::setw(16) << hash;
    return stream.str();
}

bool readSlamInterfaceBackendSelection(const nlohmann::json& root)
{
    bool useSlamInterface = false;
    if (root.contains("trackingV3") && root["trackingV3"].is_object()) {
        const auto& trackingV3 = root["trackingV3"];
        if (trackingV3.contains("slamInterfaceBackend") &&
            trackingV3["slamInterfaceBackend"].is_string()) {
            const std::string backend = trackingV3["slamInterfaceBackend"].get<std::string>();
            useSlamInterface = isTrackingV3Backend(backend) ||
                (!isLegacyBackend(backend) && useSlamInterface);
        }
    }
    if (root.contains("slamInterface") && root["slamInterface"].is_object()) {
        const auto& interfaceConfig = root["slamInterface"];
        if (interfaceConfig.contains("trackingBackend") &&
            interfaceConfig["trackingBackend"].is_string()) {
            const std::string backend = interfaceConfig["trackingBackend"].get<std::string>();
            useSlamInterface = isTrackingV3Backend(backend) ||
                (!isLegacyBackend(backend) && useSlamInterface);
        }
    }
    return useSlamInterface;
}

FusionEligibilityOptions readFusionEligibilityOptions(const nlohmann::json& root)
{
    FusionEligibilityOptions options;
    // Preserve the established V3 reference-map policy: an accepted sparse
    // frame may still contribute to the raycast TSDF instead of starving it.
    options.bypassFusionMapGateForInsufficientPoints = true;
    if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
        return options;
    }
    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("fusionEligibility") ||
        !trackingV3["fusionEligibility"].is_object()) {
        return options;
    }

    const auto& eligibility = trackingV3["fusionEligibility"];
    if (eligibility.contains("minValidPointCount") &&
        eligibility["minValidPointCount"].is_number_integer()) {
        const auto value = eligibility["minValidPointCount"].get<long long>();
        options.minValidPointCount = static_cast<std::size_t>(std::max<long long>(value, 0));
    }
    if (eligibility.contains("minValidRatio") && eligibility["minValidRatio"].is_number()) {
        options.minValidRatio = eligibility["minValidRatio"].get<double>();
    }
    if (eligibility.contains("requireFineAlignmentAfterBootstrap") &&
        eligibility["requireFineAlignmentAfterBootstrap"].is_boolean()) {
        options.requireFineAlignmentAfterBootstrap =
            eligibility["requireFineAlignmentAfterBootstrap"].get<bool>();
    }
    if (eligibility.contains("requireStableAlignmentAfterBootstrap") &&
        eligibility["requireStableAlignmentAfterBootstrap"].is_boolean()) {
        options.requireStableAlignmentAfterBootstrap =
            eligibility["requireStableAlignmentAfterBootstrap"].get<bool>();
    }
    if (eligibility.contains("minOverlap") && eligibility["minOverlap"].is_number()) {
        options.minOverlap = eligibility["minOverlap"].get<double>();
    }
    if (eligibility.contains("minCorrespondenceCount") &&
        eligibility["minCorrespondenceCount"].is_number_integer()) {
        options.minCorrespondenceCount =
            std::max(eligibility["minCorrespondenceCount"].get<int>(), 0);
    }
    if (eligibility.contains("maxResidualMm") && eligibility["maxResidualMm"].is_number()) {
        options.maxResidualMm = eligibility["maxResidualMm"].get<double>();
    }
    if (eligibility.contains("maxPoseUpdateTranslationMm") &&
        eligibility["maxPoseUpdateTranslationMm"].is_number()) {
        options.maxPoseUpdateTranslationMm =
            eligibility["maxPoseUpdateTranslationMm"].get<double>();
    }
    if (eligibility.contains("maxPoseUpdateRotationRad") &&
        eligibility["maxPoseUpdateRotationRad"].is_number()) {
        options.maxPoseUpdateRotationRad =
            eligibility["maxPoseUpdateRotationRad"].get<double>();
    }
    if (eligibility.contains("allowLargePoseUpdateRecovery") &&
        eligibility["allowLargePoseUpdateRecovery"].is_boolean()) {
        options.allowLargePoseUpdateRecovery =
            eligibility["allowLargePoseUpdateRecovery"].get<bool>();
    }
    if (eligibility.contains("maxLargePoseUpdateRecoveryStepFromLastFusionMm") &&
        eligibility["maxLargePoseUpdateRecoveryStepFromLastFusionMm"].is_number()) {
        options.maxLargePoseUpdateRecoveryStepFromLastFusionMm =
            eligibility["maxLargePoseUpdateRecoveryStepFromLastFusionMm"].get<double>();
    }
    if (eligibility.contains("maxStepFromLastFusionMm") &&
        eligibility["maxStepFromLastFusionMm"].is_number()) {
        options.maxStepFromLastFusionMm =
            eligibility["maxStepFromLastFusionMm"].get<double>();
    }
    if (eligibility.contains("routineFusionFrameStride") &&
        eligibility["routineFusionFrameStride"].is_number_integer()) {
        options.routineFusionFrameStride =
            std::max(eligibility["routineFusionFrameStride"].get<int>(), 1);
    }
    if (eligibility.contains("gateFusionMapIntegration") &&
        eligibility["gateFusionMapIntegration"].is_boolean()) {
        options.gateFusionMapIntegration =
            eligibility["gateFusionMapIntegration"].get<bool>();
    }
    if (eligibility.contains("bypassFusionMapGateForInsufficientPoints") &&
        eligibility["bypassFusionMapGateForInsufficientPoints"].is_boolean()) {
        options.bypassFusionMapGateForInsufficientPoints =
            eligibility["bypassFusionMapGateForInsufficientPoints"].get<bool>();
    }
    return options;
}

TrackingFusionReferenceOptions readReferenceOptions(const nlohmann::json& root)
{
    TrackingFusionReferenceOptions options;
    if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
        return options;
    }
    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("reference") || !trackingV3["reference"].is_object()) {
        return options;
    }
    const auto& reference = trackingV3["reference"];
    const auto readBool = [&](const char* name, bool& value) {
        if (reference.contains(name) && reference[name].is_boolean()) {
            value = reference[name].get<bool>();
        }
    };
    const auto readInt = [&](const char* name, int& value, int minimum) {
        if (reference.contains(name) && reference[name].is_number_integer()) {
            value = std::max(reference[name].get<int>(), minimum);
        }
    };
    const auto readSize = [&](const char* name, std::size_t& value, std::size_t minimum) {
        if (reference.contains(name) && reference[name].is_number_integer()) {
            const auto parsed = reference[name].get<long long>();
            value = static_cast<std::size_t>(std::max<long long>(parsed, static_cast<long long>(minimum)));
        }
    };
    const auto readDouble = [&](const char* name, double& value) {
        if (reference.contains(name) && reference[name].is_number()) {
            value = reference[name].get<double>();
        }
    };

    readBool("useTsdfRaycastReferenceCandidate", options.useTsdfRaycastReferenceCandidate);
    readBool("selectTsdfRaycastReference", options.selectTsdfRaycastReference);
    readBool("allowTsdfRaycastReferenceRescue", options.allowTsdfRaycastReferenceRescue);
    readInt("minTsdfRaycastReferenceValidCount", options.minTsdfRaycastReferenceValidCount, 1);
    readDouble("minTsdfRaycastReferenceOverlap", options.minTsdfRaycastReferenceOverlap);
    readDouble("minTsdfRaycastWeakPointMapRescueOverlap", options.minTsdfRaycastWeakPointMapRescueOverlap);
    readDouble("maxTsdfRaycastReferenceOverlapDropFromPointMap", options.maxTsdfRaycastReferenceOverlapDropFromPointMap);
    readBool("useGuideFrameReferenceCandidate", options.useGuideFrameReferenceCandidate);
    readBool("selectGuideFrameReference", options.selectGuideFrameReference);
    readBool("requireLastFusionEligibleForGuideFrameReference", options.requireLastFusionEligibleForGuideFrameReference);
    readBool("allowGuideFrameFusionRiskRescue", options.allowGuideFrameFusionRiskRescue);
    readBool("allowGuideFramePointMapRescue", options.allowGuideFramePointMapRescue);
    readBool("allowGuideFrameStaleRestartRecovery", options.allowGuideFrameStaleRestartRecovery);
    readDouble("maxPointMapOverlapForGuideFrameFusionRiskRescue", options.maxPointMapOverlapForGuideFrameFusionRiskRescue);
    readInt("minGuideFrameReferenceValidCount", options.minGuideFrameReferenceValidCount, 1);
    readDouble("minGuideFrameReferenceOverlap", options.minGuideFrameReferenceOverlap);
    readDouble("maxGuideFrameReferenceOverlapDropFromPointMap", options.maxGuideFrameReferenceOverlapDropFromPointMap);
    readDouble("maxGuideFramePredictedStepMm", options.maxGuideFramePredictedStepMm);
    readDouble("maxGuideFramePredictedRotationRad", options.maxGuideFramePredictedRotationRad);
    readInt("maxConsecutiveGuideFrameReferences", options.maxConsecutiveGuideFrameReferences, 0);
    readDouble("maxGuideFrameStaleRestartStepMm", options.maxGuideFrameStaleRestartStepMm);
    readDouble("maxGuideFrameStaleRestartRotationRad", options.maxGuideFrameStaleRestartRotationRad);
    readInt("minGuideFrameStaleRestartFrameGap", options.minGuideFrameStaleRestartFrameGap, 0);
    readBool("useMapProjectiveReferenceCandidate", options.useMapProjectiveReferenceCandidate);
    readBool("selectMapProjectiveReference", options.selectMapProjectiveReference);
    readBool("allowMapProjectiveReferenceRescue", options.allowMapProjectiveReferenceRescue);
    readInt("maxPointMapRetainedFrames", options.maxPointMapRetainedFrames, 0);
    readSize("maxPointMapRetainedPoints", options.maxPointMapRetainedPoints, 0U);
    readSize("maxPointMapSpatialIndexPoints", options.maxPointMapSpatialIndexPoints, 1U);
    readSize("maxPointMapSpatialIndexPointsPerVoxel", options.maxPointMapSpatialIndexPointsPerVoxel, 0U);
    readDouble("pointMapSpatialIndexVoxelSizeMm", options.pointMapSpatialIndexVoxelSizeMm);
    readBool("pointMapUpdateFollowsFusionMap", options.pointMapUpdateFollowsFusionMap);
    readBool("useDedicatedTrackingReferenceTsdfMap", options.useDedicatedTrackingReferenceTsdfMap);
    readBool("useTrackingReferenceTsdfConsistencyFilter", options.useTrackingReferenceTsdfConsistencyFilter);
    readBool("integrateRoutineCadenceTrackingReferenceMap", options.integrateRoutineCadenceTrackingReferenceMap);
    readBool("deferRoutineCadenceTrackingReferenceGuideRefresh", options.deferRoutineCadenceTrackingReferenceGuideRefresh);
    readBool("deferFinalFusionGuideRefreshWhenTrackingReferenceReady", options.deferFinalFusionGuideRefreshWhenTrackingReferenceReady);
    readBool("skipFinalFusionConsistencyAfterTrackingReferenceReady", options.skipFinalFusionConsistencyAfterTrackingReferenceReady);
    readBool("useTrackingReferenceMapForFinalMesh", options.useTrackingReferenceMapForFinalMesh);
    readBool("useTrackingReferenceMapForDeferredFinalMesh", options.useTrackingReferenceMapForDeferredFinalMesh);
    readBool("asyncFusionMapIntegration", options.asyncFusionMapIntegration);
    readBool("asyncTrackingReferenceOctree", options.asyncTrackingReferenceOctree);
    readBool("deferFinalFusionVolumeAfterTrackingReferenceReady", options.deferFinalFusionVolumeAfterTrackingReferenceReady);
    readInt("maxAsyncFusionMapQueueSize", options.maxAsyncFusionMapQueueSize, 1);
    return options;
}

const nlohmann::json* objectMember(const nlohmann::json& root, const char* name)
{
    if (!root.contains(name) || !root[name].is_object()) {
        return nullptr;
    }
    return &root[name];
}

const nlohmann::json* trackingV3Section(const nlohmann::json& root, const char* name)
{
    const auto* trackingV3 = objectMember(root, "trackingV3");
    return trackingV3 == nullptr ? nullptr : objectMember(*trackingV3, name);
}

void readBool(const nlohmann::json& object, const char* name, bool& value)
{
    if (object.contains(name) && object[name].is_boolean()) {
        value = object[name].get<bool>();
    }
}

void readInt(const nlohmann::json& object, const char* name, int& value, int minimum)
{
    if (object.contains(name) && object[name].is_number_integer()) {
        value = std::max(object[name].get<int>(), minimum);
    }
}

void readSize(const nlohmann::json& object,
              const char* name,
              std::size_t& value,
              std::size_t minimum)
{
    if (object.contains(name) && object[name].is_number_integer()) {
        const auto parsed = object[name].get<long long>();
        value = static_cast<std::size_t>(
            std::max<long long>(parsed, static_cast<long long>(minimum)));
    }
}

void readDouble(const nlohmann::json& object, const char* name, double& value)
{
    if (object.contains(name) && object[name].is_number()) {
        value = object[name].get<double>();
    }
}

void readFloat(const nlohmann::json& object, const char* name, float& value)
{
    if (object.contains(name) && object[name].is_number()) {
        value = object[name].get<float>();
    }
}

void readVector2(const nlohmann::json& object,
                 const char* name,
                 Eigen::Vector2f& value)
{
    if (object.contains(name) && object[name].is_array() &&
        object[name].size() >= 2 && object[name][0].is_number() &&
        object[name][1].is_number()) {
        value = Eigen::Vector2f(object[name][0].get<float>(),
                                object[name][1].get<float>());
    }
}

TrackingV3FallbackPolicy readFallbackPolicy(const nlohmann::json& root)
{
    const auto parse = [](const std::string& value) {
        const std::string token = normalizeToken(value);
        if (token == "legacytsdfreferencerescue" ||
            token == "legacyreferencerescue" ||
            token == "tsdfreferencerescue") {
            return TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue;
        }
        if (token == "legacyguideframereferencerescue" ||
            token == "guideframereferencerescue" ||
            token == "guidereferencerescue") {
            return TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue;
        }
        if (token == "legacyraycastparticlereferencerescue" ||
            token == "raycastparticlereferencerescue" ||
            token == "legacytsdfparticlereferencerescue" ||
            token == "tsdfparticlereferencerescue") {
            return TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue;
        }
        return TrackingV3FallbackPolicy::Default;
    };

    const auto* trackingV3 = objectMember(root, "trackingV3");
    if (trackingV3 == nullptr) {
        return TrackingV3FallbackPolicy::Default;
    }
    if (trackingV3->contains("fallbackPolicy") &&
        (*trackingV3)["fallbackPolicy"].is_string()) {
        return parse((*trackingV3)["fallbackPolicy"].get<std::string>());
    }
    const auto* reference = objectMember(*trackingV3, "reference");
    if (reference != nullptr && reference->contains("fallbackPolicy") &&
        (*reference)["fallbackPolicy"].is_string()) {
        return parse((*reference)["fallbackPolicy"].get<std::string>());
    }
    return TrackingV3FallbackPolicy::Default;
}

OptimizationMode readOptimizationMode(const nlohmann::json& root)
{
    const auto parse = [](const std::string& value) {
        const std::string token = normalizeToken(value);
        if (token == "off" || token == "none" || token == "disabled" ||
            token == "mode00" || token == "00") {
            return OptimizationMode::Mode00;
        }
        if (token == "on" || token == "manual" || token == "batch" ||
            token == "batchend" || token == "mode01" || token == "01") {
            return OptimizationMode::Mode01;
        }
        if (token == "continuous" || token == "realtime" ||
            token == "mode10" || token == "10") {
            return OptimizationMode::Mode10;
        }
        if (token == "both" || token == "continuousbatch" ||
            token == "continuousandbatchend" ||
            token == "continuousbatchend" || token == "batchcontinuous" ||
            token == "mode11" || token == "11") {
            return OptimizationMode::Mode11;
        }
        return OptimizationMode::Mode00;
    };

    if (const auto* globalOptimization =
            trackingV3Section(root, "globalOptimization")) {
        if (globalOptimization->contains("mode") &&
            (*globalOptimization)["mode"].is_string()) {
            return parse((*globalOptimization)["mode"].get<std::string>());
        }
    }
    if (const auto* trackingV3 = objectMember(root, "trackingV3")) {
        if (trackingV3->contains("optimizationMode") &&
            (*trackingV3)["optimizationMode"].is_string()) {
            return parse((*trackingV3)["optimizationMode"].get<std::string>());
        }
    }
    return OptimizationMode::Mode00;
}

OnlineLoopOptions readOnlineLoopOptions(const nlohmann::json& optimization)
{
    OnlineLoopOptions options;
    const auto mode = optimization.find("mode");
    if (mode != optimization.end() && mode->is_string()) {
        const auto token = normalizeToken(mode->get<std::string>());
        options.finalizeBatchEnd = token == "onlineautowithbatchend";
        options.enabled = options.finalizeBatchEnd || token == "onlineauto";
    }
    readSize(optimization, "framesPerSubmap", options.framesPerSubmap, 4);
    options.framesPerSubmap = std::min<std::size_t>(options.framesPerSubmap, 128);

    const auto readRange = [](const nlohmann::json& object, const char* key,
                              double& value, double min, double max) {
        double parsed = value;
        readDouble(object, key, parsed);
        if (std::isfinite(parsed)) value = std::clamp(parsed, min, max);
    };
    readRange(optimization, "submapVoxelMm", options.submapVoxelMm, 0.05, 5.0);
    if (const auto* online = objectMember(optimization, "online")) {
        readBool(*online, "enableLoopClosureTrigger", options.enableLoopClosureTrigger);
        readBool(*online, "enablePostRelocTrigger", options.enablePostRelocTrigger);
        readBool(*online, "enableDriftBudgetTrigger", options.enableDriftBudgetTrigger);
        readBool(*online, "enableIdleOpportunisticTrigger", options.enableIdleOpportunisticTrigger);
        readInt(*online, "minLoopFrameGap", options.minLoopFrameGap, 1);
        readSize(*online, "minNewEdgesToTrigger", options.minNewEdgesToTrigger, 1);
        readInt(*online, "coalesceWindowMs", options.coalesceWindowMs, 0);
        readInt(*online, "cooldownMs", options.cooldownMs, 0);
        readRange(*online, "minPreSurfaceErrorMm", options.minLoopSurfaceErrorMm, 0.0, 100.0);
        readRange(*online, "urgentSurfaceErrorMm", options.emergencySurfaceErrorMm, 0.0, 100.0);
        readRange(*online, "maxPostSurfaceErrorMm", options.maxPostSurfaceErrorMm, 0.01, 0.5);
        readSize(*online, "postRelocStableFrames", options.postRelocStableFrames, 1);
        readSize(*online, "driftBudgetFrames", options.driftBudgetFrames, 1);
        readRange(*online, "driftBudgetPathMm", options.driftBudgetPathMm, 0.01, 10000.0);
        readRange(*online, "driftBudgetRotationDeg", options.driftBudgetRotationDeg, 0.01, 10000.0);
        readSize(*online, "idleConsecutiveFrames", options.idleConsecutiveFrames, 1);
        readRange(*online, "idleMaxStepTranslationMm", options.idleMaxStepTranslationMm, 0.0, 100.0);
        readRange(*online, "idleMaxStepRotationDeg", options.idleMaxStepRotationDeg, 0.0, 180.0);
    }
    if (const auto* final = objectMember(optimization, "batchEnd")) {
        bool enableFinalSolve = true;
        readBool(*final, "enableFinalSolve", enableFinalSolve);
        options.finalizeBatchEnd = options.finalizeBatchEnd && enableFinalSolve;
        readBool(*final, "enableFinalTsdfRefusion", options.enableFinalTsdfRefusion);
    }
    if (const auto* visuals = objectMember(optimization, "visualization")) {
        readBool(*visuals, "enableOptimizationEvents", options.enableOptimizationEvents);
    }
    return options;
}

void applyFallbackPolicy(TrackingV3FallbackPolicy policy,
                         TrackingFusionReferenceOptions& options)
{
    switch (policy) {
    case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
        options.useTsdfRaycastReferenceCandidate = true;
        options.selectTsdfRaycastReference = false;
        options.allowTsdfRaycastReferenceRescue = true;
        return;
    case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
        options.useTsdfRaycastReferenceCandidate = true;
        options.selectTsdfRaycastReference = false;
        options.allowTsdfRaycastReferenceRescue = true;
        options.useMapProjectiveReferenceCandidate = true;
        return;
    case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
        options.useGuideFrameReferenceCandidate = true;
        options.selectGuideFrameReference = true;
        options.allowGuideFramePointMapRescue = true;
        return;
    case TrackingV3FallbackPolicy::Default:
        return;
    }
}

void applyFallbackPolicy(TrackingV3FallbackPolicy policy,
                         SequentialSurfacePoseProviderOptions& options)
{
    if (policy == TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue) {
        options.useLegacyParticleFallback = true;
        options.largeLkStepParticleFallbackThresholdMm = 2.0;
        options.useTrackingOnlyPriorChain = true;
    }
}

void applyFallbackPolicy(TrackingV3FallbackPolicy policy,
                         BasicTrackingPipelineOptions& options)
{
    switch (policy) {
    case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
        options.retryRecoverableWithTsdfRaycastReference = true;
        return;
    case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
        options.preferTsdfRaycastReference = true;
        options.retryRecoverableWithTsdfRaycastReference = true;
        options.retryRecoverableWithLegacyIcpReference = true;
        options.retryParticlePriorBeforeReferenceRescue = true;
        options.arbitrateAcceptedUngroundedReference = true;
        options.diagnoseLegacyIcpReferenceForRelocTrigger = true;
        options.triggerRelocOnSustainedLegacyIcpFailure = true;
        return;
    case TrackingV3FallbackPolicy::Default:
    case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
        return;
    }
}

SequentialSurfacePoseProviderOptions readMotionPriorOptions(const nlohmann::json& root)
{
    SequentialSurfacePoseProviderOptions options;
    if (const auto* track = objectMember(root, "track")) {
        if (track->contains("icpDis") && (*track)["icpDis"].is_array() &&
            (*track)["icpDis"].size() >= 2 && (*track)["icpDis"][1].is_number()) {
            options.legacyParticleInterDistanceMm = (*track)["icpDis"][1].get<float>();
        }
        if (track->contains("icpRataRay") && (*track)["icpRataRay"].is_array() &&
            !(*track)["icpRataRay"].empty() && (*track)["icpRataRay"][0].is_number()) {
            options.legacyParticleCorrRatio = (*track)["icpRataRay"][0].get<float>();
        }
    }
    if (const auto* fusion = objectMember(root, "fusion")) {
        readInt(*fusion, "codeNumSet", options.legacyParticleCodeNum, 1);
    }
    if (const auto* common = objectMember(root, "common")) {
        int sample = 0;
        readInt(*common, "sampleRata", sample, 1);
        if (sample > 0) {
            options.legacyParticleSampleX = sample;
            options.legacyParticleSampleY = sample;
        }
        readVector2(*common, "leftUpCoor", options.legacyParticleLeftUpCoor);
    }
    const auto* motionPrior = trackingV3Section(root, "motionPrior");
    if (motionPrior == nullptr) {
        return options;
    }
#define READ_MOTION_BOOL(field) readBool(*motionPrior, #field, options.field)
#define READ_MOTION_INT(field, minimum) readInt(*motionPrior, #field, options.field, minimum)
#define READ_MOTION_DOUBLE(field) readDouble(*motionPrior, #field, options.field)
#define READ_MOTION_FLOAT(field) readFloat(*motionPrior, #field, options.field)
    READ_MOTION_INT(maxLkFeatures, 1);
    READ_MOTION_DOUBLE(lkQualityLevel);
    options.lkQualityLevel = std::clamp(options.lkQualityLevel, 0.0, 1.0);
    READ_MOTION_DOUBLE(lkMinDistancePx);
    options.lkMinDistancePx = std::max(options.lkMinDistancePx, 0.0);
    READ_MOTION_INT(lkWindowSizePx, 1);
    READ_MOTION_INT(lkMaxLevel, 0);
    READ_MOTION_DOUBLE(maxForwardBackwardErrorPx);
    options.maxForwardBackwardErrorPx = std::max(options.maxForwardBackwardErrorPx, 0.0);
    READ_MOTION_INT(minCorrespondences, 1);
    READ_MOTION_DOUBLE(maxRawPairDistanceMm);
    READ_MOTION_BOOL(useOrderedRigidFallback);
    READ_MOTION_INT(orderedFallbackStridePx, 1);
    READ_MOTION_INT(maxOrderedFallbackPairs, 1);
    READ_MOTION_DOUBLE(trimResidualPercentile);
    READ_MOTION_DOUBLE(minTrimResidualMm);
    READ_MOTION_DOUBLE(maxTrimResidualMm);
    READ_MOTION_DOUBLE(maxAcceptedResidualMm);
    options.maxAcceptedResidualMm = std::max(options.maxAcceptedResidualMm, 0.0);
    READ_MOTION_DOUBLE(minAcceptedConfidence);
    READ_MOTION_DOUBLE(maxAcceptedStepTranslationMm);
    READ_MOTION_DOUBLE(maxAcceptedStepRotationRad);
    READ_MOTION_DOUBLE(forcedParticleRecoveryMaxStepTranslationMm);
    options.forcedParticleRecoveryMaxStepTranslationMm =
        std::max(options.forcedParticleRecoveryMaxStepTranslationMm, 0.0);
    READ_MOTION_DOUBLE(forcedParticleRecoveryMaxStepRotationRad);
    options.forcedParticleRecoveryMaxStepRotationRad =
        std::max(options.forcedParticleRecoveryMaxStepRotationRad, 0.0);
    READ_MOTION_DOUBLE(constantVelocityFallbackConfidence);
    READ_MOTION_BOOL(useLegacyParticleFallback);
    READ_MOTION_DOUBLE(largeLkStepParticleFallbackThresholdMm);
    options.largeLkStepParticleFallbackThresholdMm =
        std::max(options.largeLkStepParticleFallbackThresholdMm, 0.0);
    READ_MOTION_INT(legacyParticlePointSampleCount, 1);
    READ_MOTION_FLOAT(legacyParticleInterDistanceMm);
    READ_MOTION_INT(legacyParticleInterNum, 1);
    READ_MOTION_INT(legacyParticleCodeNum, 1);
    READ_MOTION_FLOAT(legacyParticleCorrRatio);
    READ_MOTION_FLOAT(legacyParticleCorrDeleteRatio);
    READ_MOTION_INT(legacyParticleSampleX, 1);
    READ_MOTION_INT(legacyParticleSampleY, 1);
    READ_MOTION_BOOL(useTrackingOnlyPriorChain);
#undef READ_MOTION_FLOAT
#undef READ_MOTION_DOUBLE
#undef READ_MOTION_INT
#undef READ_MOTION_BOOL
    return options;
}

PriorPoseFineAlignerOptions readFineAlignerOptions(const nlohmann::json& root)
{
    PriorPoseFineAlignerOptions options;
    if (const auto* track = objectMember(root, "track")) {
        int iterations = 0;
        readInt(*track, "icpIterNum", iterations, 1);
        if (iterations > 0) {
            options.maxIterations = iterations;
            options.legacyIcpIterations = iterations;
        }
        readInt(*track, "icpInterNumFixed", options.legacyIcpFixedIterations, 0);
        readVector2(*track, "icpDis", options.legacyIcpDistanceMm);
        readFloat(*track, "icpDisAvgThread", options.legacyIcpResidualThresholdMm);
        readFloat(*track, "icpDisAvgThreadMax", options.legacyIcpResidualThresholdMaxMm);
        readVector2(*track, "icpRataRay", options.legacyIcpRataRay);
        readFloat(*track, "icpRataRayMax", options.legacyIcpRataRayMax);
    }
    if (const auto* fusion = objectMember(root, "fusion")) {
        readVector2(*fusion, "viewBox", options.legacyIcpViewBoxMm);
    }
    const auto* fine = trackingV3Section(root, "fineAligner");
    if (fine == nullptr) {
        return options;
    }
    const auto mode = fine->find("mode");
    options.useCudaColoredDirectTsdf = mode != fine->end() && mode->is_string() &&
        normalizeToken(mode->get<std::string>()) == "cudacoloreddirecttsdf";
    readInt(*fine, "coloredIterations", options.coloredIterations, 1);
    options.coloredIterations = std::min(options.coloredIterations, 20);
    readDouble(*fine, "coloredPhotoScale", options.coloredPhotoScale);
    options.coloredPhotoScale = std::isfinite(options.coloredPhotoScale)
        ? std::clamp(options.coloredPhotoScale, 0.0, 25.0) : 5.0;
#define READ_FINE_BOOL(field) readBool(*fine, #field, options.field)
#define READ_FINE_INT(field, minimum) readInt(*fine, #field, options.field, minimum)
#define READ_FINE_DOUBLE(field) readDouble(*fine, #field, options.field)
    READ_FINE_INT(maxIterations, 1);
    READ_FINE_INT(minCorrespondences, 1);
    READ_FINE_INT(maxSourcePoints, 1);
    READ_FINE_INT(maxReferencePoints, 1);
    READ_FINE_DOUBLE(maxCorrespondenceDistanceMm);
    READ_FINE_DOUBLE(trimResidualPercentile);
    READ_FINE_DOUBLE(convergenceTranslationMm);
    READ_FINE_DOUBLE(convergenceRotationRad);
    READ_FINE_DOUBLE(maxPoseUpdateTranslationMm);
    READ_FINE_DOUBLE(maxPoseUpdateRotationRad);
    READ_FINE_BOOL(fallbackToInitialPoseOnLargeUpdate);
    READ_FINE_BOOL(preferPointToPlane);
    READ_FINE_BOOL(fallbackToPointToPoint);
    READ_FINE_DOUBLE(pointToPlaneRequiredResidualRatio);
    READ_FINE_BOOL(useInitialGeometryFastAccept);
    READ_FINE_BOOL(useCoarseInitialGeometryFastAccept);
    READ_FINE_BOOL(useOrderedReferenceIcp);
    READ_FINE_BOOL(selectOrderedReferenceIcp);
    READ_FINE_BOOL(evaluateNonPreferredOrderedReferenceIcp);
    READ_FINE_BOOL(useLegacyProjectiveGuideAlignment);
    READ_FINE_BOOL(selectLegacyProjectiveGuideAlignment);
    READ_FINE_BOOL(legacyProjectiveFallbackToPointToPoint);
    READ_FINE_INT(legacyProjectiveStridePx, 1);
    READ_FINE_INT(legacyProjectiveSearchRadiusPx, 0);
    READ_FINE_INT(legacyProjectiveMinCorrespondences, 1);
    READ_FINE_DOUBLE(legacyProjectiveMaxCorrespondenceDistanceMm);
    READ_FINE_DOUBLE(legacyProjectiveMaxResidualMm);
    READ_FINE_DOUBLE(legacyProjectiveMinOverlap);
    READ_FINE_DOUBLE(legacyProjectiveMinNormalDot);
    READ_FINE_DOUBLE(legacyProjectiveMaxPoseUpdateTranslationMm);
    READ_FINE_DOUBLE(legacyProjectiveMaxPoseUpdateRotationRad);
    READ_FINE_DOUBLE(legacyProjectiveMaxStepFromLastAcceptedTranslationMm);
    READ_FINE_DOUBLE(legacyProjectiveMaxStepFromLastAcceptedRotationRad);
    READ_FINE_INT(legacyProjectiveMaxStepFromLastAcceptedFrameGap, 0);
    READ_FINE_BOOL(useLegacyIcpReferenceAlignment);
    READ_FINE_BOOL(selectLegacyIcpReferenceAlignment);
    READ_FINE_INT(legacyIcpIterations, 1);
    READ_FINE_INT(legacyIcpFixedIterations, 0);
    READ_FINE_INT(legacyIcpCodeNum, 1);
    READ_FINE_BOOL(legacyIcpUseBoxDepth);
    READ_FINE_INT(legacyParticleReferencePointSampleCount, 1);
    readFloat(*fine, "legacyParticleReferenceInterDistanceMm",
              options.legacyParticleReferenceInterDistanceMm);
    READ_FINE_INT(legacyParticleReferenceInterNum, 1);
    READ_FINE_INT(legacyParticleReferenceCodeNum, 1);
    readFloat(*fine, "legacyParticleReferenceCorrRatio",
              options.legacyParticleReferenceCorrRatio);
    readFloat(*fine, "legacyParticleReferenceCorrDeleteRatio",
              options.legacyParticleReferenceCorrDeleteRatio);
    READ_FINE_INT(legacyParticleReferenceSampleX, 1);
    READ_FINE_INT(legacyParticleReferenceSampleY, 1);
    READ_FINE_DOUBLE(legacyParticleReferenceMaxResidualMm);
    READ_FINE_DOUBLE(legacyParticleReferenceMaxPoseUpdateTranslationMm);
    READ_FINE_DOUBLE(legacyParticleReferenceMaxPoseUpdateRotationRad);
    READ_FINE_BOOL(legacyParticleReferenceUsePredictedPoseSearchCenter);
    READ_FINE_BOOL(legacyParticleReferenceAllowParticleFallbackPredictedPoseSearchCenter);
    READ_FINE_BOOL(legacyParticleReferenceAllowNonContiguousParticleFallbackPredictedPoseSearchCenter);
    READ_FINE_BOOL(usePclGicp);
    READ_FINE_BOOL(selectPclGicp);
    READ_FINE_BOOL(pclGicpRequireGroundedReference);
    READ_FINE_BOOL(selectPclGicpOnLargeInternalUpdate);
    READ_FINE_BOOL(selectPclGicpRecovery);
    READ_FINE_BOOL(selectGroundedLargeUpdateRecovery);
    READ_FINE_DOUBLE(groundedLargeUpdateMaxResidualMm);
    READ_FINE_DOUBLE(groundedLargeUpdateMinOverlap);
    READ_FINE_INT(groundedLargeUpdateMinCorrespondences, 1);
    READ_FINE_DOUBLE(pclGicpRecoveryMaxResidualMm);
    READ_FINE_DOUBLE(pclGicpRecoveryMinOverlap);
    READ_FINE_INT(pclGicpRecoveryMinCorrespondences, 1);
    READ_FINE_DOUBLE(pclGicpRecoveryRequiredResidualRatio);
    READ_FINE_DOUBLE(pclGicpRecoveryMaxPoseUpdateTranslationMm);
    READ_FINE_DOUBLE(pclGicpRecoveryMaxPoseUpdateRotationRad);
    READ_FINE_DOUBLE(pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm);
    READ_FINE_DOUBLE(pclGicpRecoveryMaxStepFromLastAcceptedRotationRad);
    READ_FINE_INT(pclGicpMaxReferencePoints, 1);
    READ_FINE_INT(pclGicpCorrespondenceRandomness, 1);
    READ_FINE_DOUBLE(pclGicpRequiredResidualRatio);
    READ_FINE_DOUBLE(pclGicpFitnessEpsilon);
    READ_FINE_DOUBLE(pclGicpMaxPoseUpdateTranslationMm);
    READ_FINE_DOUBLE(pclGicpMaxPoseUpdateRotationRad);
    READ_FINE_DOUBLE(pclGicpMaxExtraUpdateTranslationMm);
    READ_FINE_DOUBLE(pclGicpMaxExtraUpdateRotationRad);
    READ_FINE_DOUBLE(pclGicpMaxUpdateTranslationGrowthRatio);
    READ_FINE_DOUBLE(pclGicpMaxUpdateRotationGrowthRatio);
    READ_FINE_DOUBLE(pclGicpMinOverlapRatio);
    READ_FINE_DOUBLE(pclGicpMinCorrespondenceRatio);
#undef READ_FINE_DOUBLE
#undef READ_FINE_INT
#undef READ_FINE_BOOL
    return options;
}

BasicTrackingPipelineOptions readPipelineOptions(const nlohmann::json& root)
{
    BasicTrackingPipelineOptions options;
    const auto* pipeline = trackingV3Section(root, "pipeline");
    if (pipeline == nullptr) {
        return options;
    }
#define READ_PIPELINE_BOOL(field) readBool(*pipeline, #field, options.field)
#define READ_PIPELINE_INT(field, minimum) readInt(*pipeline, #field, options.field, minimum)
    READ_PIPELINE_BOOL(preferTsdfRaycastReference);
    READ_PIPELINE_BOOL(retryRecoverableWithTsdfRaycastReference);
    READ_PIPELINE_BOOL(retryRecoverableWithLegacyIcpReference);
    READ_PIPELINE_BOOL(retryRecoverableWithParticlePrior);
    READ_PIPELINE_BOOL(retryParticlePriorBeforeReferenceRescue);
    READ_PIPELINE_BOOL(arbitrateAcceptedUngroundedReference);
    READ_PIPELINE_BOOL(diagnoseLegacyIcpReferenceForRelocTrigger);
    READ_PIPELINE_BOOL(triggerRelocOnSustainedLegacyIcpFailure);
    READ_PIPELINE_BOOL(boundFeatureRelocToLostRecoveryEpisode);
    READ_PIPELINE_BOOL(dropAcceptedPoseOnRelocFailure);
    READ_PIPELINE_BOOL(deferPrimaryCoarseAlignment);
    READ_PIPELINE_BOOL(skipLkWhenPrimaryCoarseAlignment);
    READ_PIPELINE_BOOL(useLightweightPriorWhenPrimaryCoarseDeferred);
    READ_PIPELINE_BOOL(usePrimaryCoarseArbiter);
    READ_PIPELINE_BOOL(useNativePrimaryInitializerArbiter);
    READ_PIPELINE_INT(nativePrimaryInitializerMaxConsecutiveBypassAccepted, 0);
    READ_PIPELINE_BOOL(stageLowObservableParticleAfterArbiterBypassAsPendingRecovery);
    READ_PIPELINE_BOOL(validateAcceptedLowObservableLegacyIcpWithParticlePrior);
    READ_PIPELINE_BOOL(reuseRetainedFrameForMotionPriorNotify);
    READ_PIPELINE_BOOL(validateAcceptedLocalBasinWithCoarseAlignment);
    READ_PIPELINE_BOOL(validateLowObservableLegacyIcpWithCoarseAlignment);
    READ_PIPELINE_BOOL(useLostRecoveryFastReject);
    READ_PIPELINE_BOOL(useLostRecoveryLightweightReacquisition);
    READ_PIPELINE_BOOL(skipLegacyIcpInLostRecoveryLightweightReacquisition);
    READ_PIPELINE_BOOL(prioritizePendingRecoveryConfirmation);
    READ_PIPELINE_BOOL(skipAcceptedOrderedPrimaryPriorHypothesis);
    READ_PIPELINE_BOOL(skipLegacyIcpInParticlePriorRetry);
    READ_PIPELINE_BOOL(skipLegacyIcpInRescuePriorHypothesis);
    READ_PIPELINE_BOOL(skipOrderedIcpInParticlePriorRetry);
    READ_PIPELINE_BOOL(skipOrderedIcpInRescuePriorHypothesis);
    READ_PIPELINE_INT(lostRecoveryLightweightReacquisitionStride, 1);
    READ_PIPELINE_INT(lostRecoveryLightweightReacquisitionMinDeferredFrames, 0);
    READ_PIPELINE_INT(legacyIcpFailureRelocThreshold, 0);
    readSize(*pipeline, "legacyIcpFailureRelocMinValidPoints",
             options.legacyIcpFailureRelocMinValidPoints, 0U);
#undef READ_PIPELINE_INT
#undef READ_PIPELINE_BOOL
    return options;
}

SurfacePoseValidatorOptions readPoseValidatorOptions(
    const nlohmann::json& root,
    const FusionEligibilityOptions& fusionEligibilityOptions)
{
    SurfacePoseValidatorOptions options;
    options.minOverlap = fusionEligibilityOptions.minOverlap;
    options.minCorrespondenceCount = fusionEligibilityOptions.minCorrespondenceCount;
    options.maxResidualMm = fusionEligibilityOptions.maxResidualMm;
    options.maxPoseUpdateTranslationMm = fusionEligibilityOptions.maxPoseUpdateTranslationMm;
    options.maxPoseUpdateRotationRad = fusionEligibilityOptions.maxPoseUpdateRotationRad;
    options.minFrameValidRatio = fusionEligibilityOptions.minValidRatio;
    const auto* validator = trackingV3Section(root, "poseValidator");
    if (validator == nullptr) {
        return options;
    }
#define READ_VALIDATOR_BOOL(field) readBool(*validator, #field, options.field)
#define READ_VALIDATOR_INT(field, minimum) readInt(*validator, #field, options.field, minimum)
#define READ_VALIDATOR_DOUBLE(field) readDouble(*validator, #field, options.field)
    READ_VALIDATOR_DOUBLE(minConfidence);
    READ_VALIDATOR_DOUBLE(minOverlap);
    READ_VALIDATOR_INT(minCorrespondenceCount, 0);
    READ_VALIDATOR_DOUBLE(maxResidualMm);
    READ_VALIDATOR_DOUBLE(maxPoseUpdateTranslationMm);
    READ_VALIDATOR_DOUBLE(maxPoseUpdateRotationRad);
    READ_VALIDATOR_DOUBLE(maxUngroundedReferencePoseUpdateTranslationMm);
    READ_VALIDATOR_DOUBLE(maxUngroundedReferencePoseUpdateRotationRad);
    READ_VALIDATOR_DOUBLE(maxUngroundedReferenceStepFromLastAcceptedTranslationMm);
    READ_VALIDATOR_DOUBLE(maxUngroundedReferenceStepFromLastAcceptedRotationRad);
    READ_VALIDATOR_INT(minUngroundedReferenceStepFromLastAcceptedFrameGap, 0);
    READ_VALIDATOR_DOUBLE(maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm);
    READ_VALIDATOR_DOUBLE(maxStaleAcceptedPoseStepFromLastAcceptedRotationRad);
    READ_VALIDATOR_INT(minStaleAcceptedPoseStepFromLastAcceptedFrameGap, 0);
    READ_VALIDATOR_DOUBLE(maxGroundedReferencePoseUpdateTranslationMm);
    READ_VALIDATOR_DOUBLE(maxGroundedReferencePoseUpdateRotationRad);
    READ_VALIDATOR_DOUBLE(maxPclGicpRecoveryPoseUpdateTranslationMm);
    READ_VALIDATOR_DOUBLE(maxPclGicpRecoveryPoseUpdateRotationRad);
    READ_VALIDATOR_INT(minLargeStepCorrespondenceCount, 0);
    READ_VALIDATOR_DOUBLE(largeStepLowCorrespondenceTranslationMm);
    READ_VALIDATOR_DOUBLE(largeStepLowCorrespondenceRotationRad);
    readSize(*validator, "minFrameValidPointCount", options.minFrameValidPointCount, 0U);
    READ_VALIDATOR_DOUBLE(minFrameValidRatio);
    READ_VALIDATOR_BOOL(allowBootstrapWithoutGeometry);
    READ_VALIDATOR_BOOL(requireStableAlignment);
    READ_VALIDATOR_BOOL(acceptStableLegacyIcpTrackingPose);
#undef READ_VALIDATOR_DOUBLE
#undef READ_VALIDATOR_INT
#undef READ_VALIDATOR_BOOL
    return options;
}

SurfaceFrameIslandFilterOptions readIslandFilterOptions(const nlohmann::json& root)
{
    SurfaceFrameIslandFilterOptions options;
    const nlohmann::json* common = &root;
    if (const auto* commonSection = objectMember(root, "common")) {
        common = commonSection;
    }
    readInt(*common, "frameIslandRange", options.neighborhoodRadius, 0);
    readFloat(*common, "frameIslandDist", options.distanceThresholdMm);
    readInt(*common, "frameIslandThre", options.minComponentSize, 0);
    return options;
}

LegacyOctreeTsdfBackendOptions readLegacyOctreeOptions(const nlohmann::json& root)
{
    LegacyOctreeTsdfBackendOptions options;
    options.codeNum = static_cast<int>(std::max(1U, std::thread::hardware_concurrency()));

    if (const auto* fusion = objectMember(root, "fusion")) {
        readInt(*fusion, "treeDepth", options.treeDepth, 1);
        readFloat(*fusion, "pointDis", options.pointDisMm);
        const auto viewBox = fusion->find("viewBox");
        if (viewBox != fusion->end() && viewBox->is_array() && viewBox->size() >= 2U &&
            (*viewBox)[0].is_number() && (*viewBox)[1].is_number()) {
            options.minDepthMm = (*viewBox)[0].get<float>();
            options.maxDepthMm = (*viewBox)[1].get<float>();
            options.useDepthRangeFilter = options.maxDepthMm > options.minDepthMm;
        }
    }
    if (const auto* track = objectMember(root, "track")) {
        readFloat(*track, "disUniform", options.consistencyDeleteDistanceMm);
        readInt(*track, "frameConsistencyQueueSize", options.consistencyQueueSize, 2);
        readFloat(*track, "frameConsistencyCorrDistance", options.consistencyCorrDistanceMm);
        readBool(*track, "useFrameConsistencyFilter", options.useFrameConsistencyFilter);
    }
    if (const auto* common = objectMember(root, "common")) {
        int sample = 0;
        readInt(*common, "sampleRata", sample, 1);
        if (sample > 0) {
            options.sampleX = sample;
            options.sampleY = sample;
        }
        readVector2(*common, "leftUpCoor", options.leftUpCoor);
        if (const auto* camera = objectMember(*common, "camPar")) {
            bool hasFx = false;
            bool hasFy = false;
            if (camera->contains("fx") && (*camera)["fx"].is_number()) {
                options.fallbackCamera.fx = (*camera)["fx"].get<double>();
                hasFx = true;
            }
            if (camera->contains("fy") && (*camera)["fy"].is_number()) {
                options.fallbackCamera.fy = (*camera)["fy"].get<double>();
                hasFy = true;
            }
            if (camera->contains("cx") && (*camera)["cx"].is_number()) {
                options.fallbackCamera.cx = (*camera)["cx"].get<double>();
            }
            if (camera->contains("cy") && (*camera)["cy"].is_number()) {
                options.fallbackCamera.cy = (*camera)["cy"].get<double>();
            }
            options.fallbackCamera.valid = hasFx && hasFy && options.fallbackCamera.fx > 0.0 &&
                options.fallbackCamera.fy > 0.0;
        }
    }
    const auto* legacy = trackingV3Section(root, "legacyOctreeTsdf");
    if (legacy == nullptr) {
        return options;
    }
    readInt(*legacy, "minRaycastReferenceValidCount", options.minRaycastReferenceValidCount, 1);
    readFloat(*legacy, "raycastGuideDistanceVoxels", options.raycastGuideDistanceVoxels);
    readInt(*legacy, "codeNum", options.codeNum, 1);
    readBool(*legacy, "useRaycastReferenceMapQuality", options.useRaycastReferenceMapQuality);
    readBool(*legacy, "useCudaOrderedReferenceQuality", options.useCudaOrderedReferenceQuality);
    readBool(*legacy, "useCudaTsdfIntegrationPrepass", options.useCudaTsdfIntegrationPrepass);
    readBool(*legacy, "useSpaceContributionStats", options.useSpaceContributionStats);
    return options;
}

CudaTsdfSurfaceStateOptions readCudaTsdfSurfaceStateOptions(const nlohmann::json& root)
{
    CudaTsdfSurfaceStateOptions options;
    const auto* state = trackingV3Section(root, "cudaTsdfSurfaceState");
    if (state == nullptr) {
        return options;
    }
    readBool(*state, "useCudaTsdfSurfaceState", options.useCudaTsdfSurfaceState);
    readBool(*state, "useResidentReferenceOutput", options.useResidentReferenceOutput);
    readBool(*state, "allowResidentReferenceAsPrimaryTsdf", options.allowResidentReferenceAsPrimaryTsdf);
    readBool(*state, "useOccupancyFirstHitRaycast", options.useOccupancyFirstHitRaycast);
    readInt(*state, "requestedDevice", options.requestedDevice, 0);
    readFloat(*state, "voxelSizeMm", options.voxelSizeMm);
    options.voxelSizeMm = std::max(options.voxelSizeMm, 0.0F);
    readFloat(*state, "truncationDistanceMm", options.truncationDistanceMm);
    options.truncationDistanceMm = std::max(options.truncationDistanceMm, options.voxelSizeMm);
    readInt(*state, "gridDimX", options.gridDimX, 0);
    readInt(*state, "gridDimY", options.gridDimY, 0);
    readInt(*state, "gridDimZ", options.gridDimZ, 0);
    readInt(*state, "minResidentReferenceValidCount", options.minResidentReferenceValidCount, 1);
    readInt(*state, "residentReferenceSubsample", options.residentReferenceSubsample, 1);
    return options;
}

void readDiagnosticLkMotionPrior(const nlohmann::json& root,
                                 LkMotionPriorEstimatorOptions& options,
                                 bool& useCandidate)
{
    const auto* motionPrior = trackingV3Section(root, "motionPrior");
    if (motionPrior == nullptr) {
        return;
    }
    readBool(*motionPrior, "useDiagnosticLkCandidate", useCandidate);
    bool useForPrior = !options.diagnosticOnly;
    readBool(*motionPrior, "useDiagnosticLkCandidateForPrior", useForPrior);
    options.diagnosticOnly = !useForPrior;
}

void applyMotionPriorExplicitOverrides(const nlohmann::json& root,
                                       SequentialSurfacePoseProviderOptions& options)
{
    const auto* motionPrior = trackingV3Section(root, "motionPrior");
    if (motionPrior == nullptr) {
        return;
    }
    readBool(*motionPrior, "useLegacyParticleFallback",
             options.useLegacyParticleFallback);
    readDouble(*motionPrior, "largeLkStepParticleFallbackThresholdMm",
               options.largeLkStepParticleFallbackThresholdMm);
    options.largeLkStepParticleFallbackThresholdMm =
        std::max(options.largeLkStepParticleFallbackThresholdMm, 0.0);
    readBool(*motionPrior, "useTrackingOnlyPriorChain",
             options.useTrackingOnlyPriorChain);
}

CoarseAlignerMode parseCoarseAlignerMode(const std::string& raw)
{
    const std::string token = normalizeToken(raw);
    if (token == "ndt" || token == "gpundt" || token == "cudandt") {
        return CoarseAlignerMode::GpuNdt;
    }
    if (token == "fcgf" || token == "gpufcgf") {
        return CoarseAlignerMode::GpuFcgf;
    }
    if (token == "ndtthenfcgf" || token == "gpundtthenfcgf" || token == "cascade" || token == "hybrid") {
        return CoarseAlignerMode::GpuNdtThenFcgf;
    }
    return CoarseAlignerMode::LegacyParticle;
}

GpuCoarseAlignerOptions readGpuCoarseAlignerOptions(
    const nlohmann::json& root,
    int defaultCudaDevice)
{
    GpuCoarseAlignerOptions options;
    options.mode = CoarseAlignerMode::LegacyParticle;
    options.ndt.requestedDevice = defaultCudaDevice;
    const auto* v3 = objectMember(root, "trackingV3");
    if (v3 == nullptr) {
        return options;
    }
    // 默认优先沿用 reloc 中的模型目录，显式设置 coarseAligner.fcgf.modelDirectory 时以显式为准。
    if (const auto* reloc = objectMember(*v3, "reloc")) {
        if (reloc->contains("modelDirectory") && (*reloc)["modelDirectory"].is_string()) {
            options.fcgf.modelDirectory = (*reloc)["modelDirectory"].get<std::string>();
        }
    }
    const auto* coarse = objectMember(*v3, "coarseAligner");
    if (coarse == nullptr) {
        return options;
    }
    if (coarse->contains("mode") && (*coarse)["mode"].is_string()) {
        options.mode = parseCoarseAlignerMode((*coarse)["mode"].get<std::string>());
    }
    readDouble(*coarse, "residualConfidenceScaleMm", options.residualConfidenceScaleMm);
    readDouble(*coarse, "cascadeNdtMinConfidence", options.cascadeNdtMinConfidence);
    readDouble(*coarse, "cascadeFcgfFallbackMaxPredictedStepMm",
               options.cascadeFcgfFallbackMaxPredictedStepMm);

    if (const auto* ndt = objectMember(*coarse, "ndt")) {
        if (ndt->contains("voxelSizesMm") && (*ndt)["voxelSizesMm"].is_array()) {
            std::vector<float> levels;
            for (const auto& item : (*ndt)["voxelSizesMm"]) {
                if (item.is_number()) {
                    const float v = item.get<float>();
                    if (std::isfinite(v) && v >= 0.4F) {
                        levels.push_back(v);
                    }
                }
            }
            if (!levels.empty()) {
                options.ndt.voxelSizesMm = std::move(levels);
            }
        }
        readInt(*ndt, "maxIterationsPerLevel", options.ndt.maxIterationsPerLevel, 1);
        readInt(*ndt, "maxSourcePoints", options.ndt.maxSourcePoints, 64);
        readInt(*ndt, "maxTargetPoints", options.ndt.maxTargetPoints, 256);
        readInt(*ndt, "minPointsPerVoxel", options.ndt.minPointsPerVoxel, 2);
        readInt(*ndt, "minValidTargetVoxels", options.ndt.minValidTargetVoxels, 4);
        readFloat(*ndt, "outlierRatio", options.ndt.outlierRatio);
        readDouble(*ndt, "stepStopTranslationMm", options.ndt.stepStopTranslationMm);
        readDouble(*ndt, "stepStopRotationRad", options.ndt.stepStopRotationRad);
        readDouble(*ndt, "minInlierRatio", options.ndt.minInlierRatio);
        readDouble(*ndt, "maxMeanResidualMm", options.ndt.maxMeanResidualMm);
        readBool(*ndt, "usePredictedPoseInitialGuess", options.ndt.usePredictedPoseInitialGuess);
        readInt(*ndt, "requestedDevice", options.ndt.requestedDevice, 0);
    }

    if (const auto* fcgf = objectMember(*coarse, "fcgf")) {
        if (fcgf->contains("modelDirectory") && (*fcgf)["modelDirectory"].is_string()) {
            options.fcgf.modelDirectory = (*fcgf)["modelDirectory"].get<std::string>();
        }
        readFloat(*fcgf, "voxelSizeMm", options.fcgf.voxelSizeMm);
        readFloat(*fcgf, "similarityThreshold", options.fcgf.similarityThreshold);
        readInt(*fcgf, "fgrIterations", options.fcgf.fgrIterations, 1);
        readFloat(*fcgf, "fgrInitialMu", options.fcgf.fgrInitialMu);
        readFloat(*fcgf, "fgrFinalMu", options.fcgf.fgrFinalMu);
        readFloat(*fcgf, "geometricInlierDistanceMm", options.fcgf.geometricInlierDistanceMm);
        readInt(*fcgf, "maxPointsPerCloud", options.fcgf.maxPointsPerCloud, 256);
        readInt(*fcgf, "maxCurrentPointsForMatching", options.fcgf.maxCurrentPointsForMatching, 64);
        readInt(*fcgf, "maxReferencePointsForMatching", options.fcgf.maxReferencePointsForMatching, 64);
        readInt(*fcgf, "minCorrespondences", options.fcgf.minCorrespondences, 3);
        readBool(*fcgf, "preferHighPriority", options.fcgf.preferHighPriority);
    }
    return options;
}

} // namespace

const char* trackingV3FallbackPolicyName(TrackingV3FallbackPolicy policy) noexcept
{
    switch (policy) {
    case TrackingV3FallbackPolicy::Default:
        return "default";
    case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
        return "legacyTsdfReferenceRescue";
    case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
        return "legacyGuideFrameReferenceRescue";
    case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
        return "legacyRaycastParticleReferenceRescue";
    }
    return "default";
}

const nlohmann::json& TrackingV3Config::root() const noexcept
{
    return root_;
}

const nlohmann::json* TrackingV3Config::trackingV3() const noexcept
{
    if (!root_.contains("trackingV3") || !root_["trackingV3"].is_object()) {
        return nullptr;
    }
    return &root_["trackingV3"];
}

const std::string& TrackingV3Config::sourceJson() const noexcept
{
    return sourceJson_;
}

const std::string& TrackingV3Config::digest() const noexcept
{
    return digest_;
}

const std::string& TrackingV3Config::componentGraphDigest() const noexcept
{
    return componentGraphDigest_;
}

bool TrackingV3Config::usesSlamInterface() const noexcept
{
    return usesSlamInterface_;
}

OptimizationMode TrackingV3Config::optimizationMode() const noexcept
{
    return optimizationMode_;
}

bool TrackingV3Config::deferRoutineRevisits() const noexcept
{
    return deferRoutineRevisits_;
}

TrackingV3FallbackPolicy TrackingV3Config::fallbackPolicy() const noexcept
{
    return fallbackPolicy_;
}

const FusionEligibilityOptions& TrackingV3Config::fusionEligibilityOptions() const noexcept
{
    return fusionEligibilityOptions_;
}

const TrackingFusionReferenceOptions& TrackingV3Config::referenceOptions() const noexcept
{
    return referenceOptions_;
}

const SequentialSurfacePoseProviderOptions& TrackingV3Config::motionPriorOptions() const noexcept
{
    return motionPriorOptions_;
}

const LkMotionPriorEstimatorOptions& TrackingV3Config::diagnosticLkMotionPriorOptions() const noexcept
{
    return diagnosticLkMotionPriorOptions_;
}

bool TrackingV3Config::usesDiagnosticLkMotionPrior() const noexcept
{
    return usesDiagnosticLkMotionPrior_;
}

const PriorPoseFineAlignerOptions& TrackingV3Config::fineAlignerOptions() const noexcept
{
    return fineAlignerOptions_;
}

const BasicTrackingPipelineOptions& TrackingV3Config::pipelineOptions() const noexcept
{
    return pipelineOptions_;
}

const SurfacePoseValidatorOptions& TrackingV3Config::poseValidatorOptions() const noexcept
{
    return poseValidatorOptions_;
}

const SurfaceFrameIslandFilterOptions& TrackingV3Config::islandFilterOptions() const noexcept
{
    return islandFilterOptions_;
}

const LegacyOctreeTsdfBackendOptions& TrackingV3Config::legacyOctreeOptions() const noexcept
{
    return legacyOctreeOptions_;
}

const CudaTsdfSurfaceStateOptions& TrackingV3Config::cudaTsdfSurfaceStateOptions() const noexcept
{
    return cudaTsdfSurfaceStateOptions_;
}

TrackingResult<TrackingV3Config> TrackingV3ConfigLoader::load(std::string jsonConfig)
{
    TrackingV3Config config;
    config.sourceJson_ = std::move(jsonConfig);
    if (!config.sourceJson_.empty()) {
        config.root_ = nlohmann::json::parse(config.sourceJson_, nullptr, false);
        if (config.root_.is_discarded() || !config.root_.is_object()) {
            return TrackingResult<TrackingV3Config>::failure(
                TrackingStatusCode::InvalidInput,
                "TrackingV3ConfigLoader",
                "Tracking V3 configuration must be a JSON object");
        }
    }

    config.digest_ = configDigest(config.root_);
    config.usesSlamInterface_ = readSlamInterfaceBackendSelection(config.root_);
    config.optimizationMode_ = readOptimizationMode(config.root_);
    if (const auto* optimization =
            trackingV3Section(config.root_, "globalOptimization")) {
        config.onlineLoopOptions_ = readOnlineLoopOptions(*optimization);
        if (config.onlineLoopOptions_.enabled) {
            config.optimizationMode_ = config.onlineLoopOptions_.finalizeBatchEnd
                ? OptimizationMode::Mode11 : OptimizationMode::Mode10;
        }
        const auto defer = optimization->find("deferRoutineRevisits");
        if (defer != optimization->end() && defer->is_boolean()) {
            config.deferRoutineRevisits_ = defer->get<bool>();
        }
    }
    config.fallbackPolicy_ = readFallbackPolicy(config.root_);
    config.fusionEligibilityOptions_ = readFusionEligibilityOptions(config.root_);
    config.referenceOptions_ = readReferenceOptions(config.root_);
    applyFallbackPolicy(config.fallbackPolicy_, config.referenceOptions_);
    config.motionPriorOptions_ = readMotionPriorOptions(config.root_);
    applyFallbackPolicy(config.fallbackPolicy_, config.motionPriorOptions_);
    applyMotionPriorExplicitOverrides(config.root_, config.motionPriorOptions_);
    config.diagnosticLkMotionPriorOptions_.poseProviderOptions =
        config.motionPriorOptions_;
    config.diagnosticLkMotionPriorOptions_.diagnosticOnly = true;
    readDiagnosticLkMotionPrior(config.root_, config.diagnosticLkMotionPriorOptions_,
                                config.usesDiagnosticLkMotionPrior_);
    config.fineAlignerOptions_ = readFineAlignerOptions(config.root_);
    config.pipelineOptions_ = readPipelineOptions(config.root_);
    applyFallbackPolicy(config.fallbackPolicy_, config.pipelineOptions_);
    config.poseValidatorOptions_ =
        readPoseValidatorOptions(config.root_, config.fusionEligibilityOptions_);
    config.islandFilterOptions_ = readIslandFilterOptions(config.root_);
    config.legacyOctreeOptions_ = readLegacyOctreeOptions(config.root_);
    config.cudaTsdfSurfaceStateOptions_ = readCudaTsdfSurfaceStateOptions(config.root_);
    config.gpuCoarseAlignerOptions_ = readGpuCoarseAlignerOptions(
        config.root_, config.cudaTsdfSurfaceStateOptions_.requestedDevice);
    if (const auto* v3 = config.trackingV3()) {
        const auto reloc = v3->find("reloc");
        if (reloc != v3->end() && reloc->is_object() &&
            reloc->contains("mode") && (*reloc)["mode"] == "fcgf") {
            try {
                config.fcgfRelocOptions_ = readFcgfOptions(*reloc);
                // Frontend FCGF priority is independent of an optional online
                // detector; its lower-priority stream is configured separately.
                config.fcgfRelocOptions_->preferHighPriority = true;
            } catch (const std::exception& error) {
                return TrackingResult<TrackingV3Config>::failure(
                    TrackingStatusCode::InvalidInput, "TrackingV3Config", error.what());
            }
        }
    }
    nlohmann::json componentGraph = {
        {"session", "TrackingSession"},
        {"pipeline", "BasicTrackingPipeline"},
        {"reference", "TrackingReferenceMapService"},
        {"prior", config.usesDiagnosticLkMotionPrior_
                      ? "Sequential+DiagnosticLk"
                      : "Sequential"},
        {"fine", "PriorPoseFineAligner"},
        {"coarse", coarseAlignerModeName(config.gpuCoarseAlignerOptions_.mode)},
        {"validator", "SurfacePoseValidator"},
        {"reloc", config.fcgfRelocOptions_ ? "FcgfReLOCAdapter" : "LegacyFeatureReLOCAdapter"},
        {"optimizationMode", static_cast<int>(config.optimizationMode_)},
        {"fallbackPolicy", static_cast<int>(config.fallbackPolicy_)},
    };
    if (config.onlineLoopOptions_.enabled) {
        componentGraph["onlineLoopClosure"] = true;
    }
    config.componentGraphDigest_ = configDigest(componentGraph);
    return TrackingResult<TrackingV3Config>::success(std::move(config));
}

} // namespace aidite::slam::tracking_v3
