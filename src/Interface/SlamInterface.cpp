#include "SlamInterface.h"
#include <iostream>
#include <fstream>
#include <filesystem>
#include "FusionParIScan.h"
#include "ParamsJson.h"
#include "ContinuousRegistration.h"
#include "FusionAlgoManagerTeeth.h"
#include "Workers/AddFrameWorker.h"
#include "SlamBuffer.hpp"
#include "ScanData.h"
#include "CommonParameter.h"
#include "PointImage.h"
#include "CloudWithWeight.h"
#include "ReturnDataRebuildTeeth.h"
#include "FusionDataTeeth.h"
#include "ReturnDataFusionTeeth.h"
#include "Log.h"
#include "TrackingV3/Align/PriorPoseFineAligner.h"
#include "TrackingV3/Coarse/LegacyRaycastParticleCoarseAligner.h"
#include "TrackingV3/Commit/HistoryStateCommitStage.h"
#include "TrackingV3/Init/HighestConfidencePoseInitializer.h"
#include "TrackingV3/Map/LegacyOctreeTsdfBackend.h"
#include "TrackingV3/Map/PointCloudSurfaceMap.h"
#include "TrackingV3/Map/TrackingFusionSurfaceMap.h"
#include "TrackingV3/Pipeline/BasicTrackingPipeline.h"
#include "TrackingV3/Pose/SequentialSurfacePoseProvider.h"
#include "TrackingV3/Preprocess/PassThroughPreprocessStage.h"
#include "TrackingV3/Preprocess/SurfaceFrameIslandFilter.h"
#include "TrackingV3/Prior/SequentialMotionPriorEstimator.h"
#include "TrackingV3/Quality/StaticFrameQualityEvaluator.h"
#include "TrackingV3/Recovery/LegacyFeatureReLOCAdapter.h"
#include "TrackingV3/Reference/CpuSurfaceMapTrackingReferenceMapService.h"
#include "TrackingV3/Reference/SurfaceMapReferenceProvider.h"
#include "TrackingV3/Reference/TrackingReferenceRecoverySurfaceMap.h"
#include "TrackingV3/Reference/TrackingReferenceSurfaceMapService.h"
#include "TrackingV3/Surface/SurfaceFrame.h"
#include "TrackingV3/Surface/SurfaceTensor.h"
#include "TrackingV3/TrackingFacade.h"
#include "TrackingV3/Validate/SurfacePoseValidator.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <cstddef>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <unordered_map>
#include <utility>

static void DefaultMapCallback(void*, PointImage*, RigidMatrix) {}

namespace {

std::string ToEnvString(double value)
{
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

std::string ToEnvString(int value)
{
    return std::to_string(value);
}

void SetPairEnv(const char* name, const std::string& value)
{
    _putenv_s(name, value.c_str());
}

void ClearPairEnv(const char* name)
{
    _putenv_s(name, "");
}

std::string NormalizePreset(std::string preset)
{
    std::transform(preset.begin(), preset.end(), preset.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return preset;
}

void ClearPairStrategyEnvironment()
{
    const char* names[] = {
        "SLAM_PAIR_DISTANCE_CAP",
        "SLAM_PAIR_BAND_TOPK_POLICY",
        "SLAM_PAIR_GRAPH_PROTECT",
        "SLAM_PAIR_LONG_RANGE_RESERVE",
        "SLAM_PAIR_LONG_RANGE_THRESHOLD",
        "SLAM_PAIR_LONG_RANGE_PER_GROUP",
        "SLAM_PAIR_QUALITY_POLICY",
        "SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE",
        "SLAM_PAIR_RUNTIME_QUALITY_FILTER",
        "SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO",
        "SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO",
        "SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE",
        "SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS",
        "SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF",
        "SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS",
        "SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD",
        "SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD"
    };
    for (const char* name : names) {
        ClearPairEnv(name);
    }
}

void ApplyPairStrategyConfig(const PairStrategyOption& cfg)
{
    if (!cfg.configured) {
        LogInfo("PairStrategyConfig: no pairStrategy in JSON; using environment/default pair strategy.");
        return;
    }

    ClearPairStrategyEnvironment();

    bool enableDistanceCap = false;
    double distanceCap = cfg.distanceCap;
    std::string bandTopKPolicy = cfg.bandTopKPolicy;
    bool enableGraphProtect = cfg.enableGraphProtect;
    bool enableLongRangeReserve = false;
    double longRangeThreshold = cfg.longRangeThreshold;
    int longRangePerGroup = cfg.longRangePerGroup;
    std::string qualityPolicy;
    int qualityMinGroupDegree = cfg.qualityMinGroupDegree;
    std::string runtimeQualityFilter;
    double runtimeLowWeightRatio = cfg.runtimeLowWeightRatio;
    double runtimeHighErrRatio = cfg.runtimeHighErrRatio;
    int runtimeMinGroupDegree = cfg.runtimeMinGroupDegree;
    int runtimeMaxGroupPairs = cfg.runtimeMaxGroupPairs;
    double runtimeDownweightCoef = cfg.runtimeDownweightCoef;
    int runtimeMinEvidenceHits = cfg.runtimeMinEvidenceHits;
    double runtimeLongRangeProtectThreshold = cfg.runtimeLongRangeProtectThreshold;
    double runtimeLocalSupportThreshold = cfg.runtimeLocalSupportThreshold;

    const std::string preset = NormalizePreset(cfg.preset);
    if (preset.empty() || preset == "default" || preset == "no-cap" || preset == "none") {
        // Intentionally empty: clearing the env above selects the default behavior.
    } else if (preset == "cap80") {
        enableDistanceCap = true;
        distanceCap = cfg.distanceCap > 0.0 ? cfg.distanceCap : 80.0;
    } else if (preset == "bandtopk-d70") {
        bandTopKPolicy = "d70_all_d80_k5";
    } else if (preset == "quality-v1") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
    } else if (preset == "downweight8" || preset == "quality-v1-runtime-downweight8") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
        runtimeQualityFilter = "low_weight_high_err_downweight_v1";
        runtimeLowWeightRatio = 0.25;
        runtimeHighErrRatio = 2.0;
        runtimeMinGroupDegree = 4;
        runtimeMaxGroupPairs = 8;
        runtimeDownweightCoef = 0.35;
    } else if (preset == "stable8lr" || preset == "quality-v1-runtime-downweight-stable8-lrprotect") {
        qualityPolicy = "distance_rank_v1";
        enableLongRangeReserve = true;
        longRangeThreshold = 80.0;
        longRangePerGroup = 1;
        runtimeQualityFilter = "low_weight_high_err_downweight_longrange_aware_v1";
        runtimeLowWeightRatio = 0.25;
        runtimeHighErrRatio = 2.0;
        runtimeMinGroupDegree = 4;
        runtimeMaxGroupPairs = 8;
        runtimeDownweightCoef = 0.35;
        runtimeMinEvidenceHits = 2;
        runtimeLongRangeProtectThreshold = 80.0;
    } else if (preset != "custom") {
        LogWarn("PairStrategyConfig: unknown preset '{}'; applying explicit custom fields only.", cfg.preset);
    }

    if (cfg.enableDistanceCap) {
        enableDistanceCap = true;
        distanceCap = cfg.distanceCap;
    }
    if (!cfg.bandTopKPolicy.empty()) {
        bandTopKPolicy = cfg.bandTopKPolicy;
    }
    if (cfg.enableGraphProtect) {
        enableGraphProtect = true;
    }
    if (cfg.enableLongRangeReserve) {
        enableLongRangeReserve = true;
        longRangeThreshold = cfg.longRangeThreshold;
        longRangePerGroup = cfg.longRangePerGroup;
    }
    if (!cfg.qualityPolicy.empty()) {
        qualityPolicy = cfg.qualityPolicy;
    }
    if (!cfg.runtimeQualityFilter.empty()) {
        runtimeQualityFilter = cfg.runtimeQualityFilter;
    }

    if (enableDistanceCap) {
        SetPairEnv("SLAM_PAIR_DISTANCE_CAP", ToEnvString(distanceCap));
    }
    if (!bandTopKPolicy.empty()) {
        SetPairEnv("SLAM_PAIR_BAND_TOPK_POLICY", bandTopKPolicy);
    }
    if (enableGraphProtect) {
        SetPairEnv("SLAM_PAIR_GRAPH_PROTECT", "1");
    }
    if (enableLongRangeReserve) {
        SetPairEnv("SLAM_PAIR_LONG_RANGE_RESERVE", "1");
        SetPairEnv("SLAM_PAIR_LONG_RANGE_THRESHOLD", ToEnvString(longRangeThreshold));
        SetPairEnv("SLAM_PAIR_LONG_RANGE_PER_GROUP", ToEnvString(longRangePerGroup));
    }
    if (!qualityPolicy.empty()) {
        SetPairEnv("SLAM_PAIR_QUALITY_POLICY", qualityPolicy);
    }
    if (qualityMinGroupDegree > 0) {
        SetPairEnv("SLAM_PAIR_QUALITY_MIN_GROUP_DEGREE", ToEnvString(qualityMinGroupDegree));
    }
    if (!runtimeQualityFilter.empty()) {
        SetPairEnv("SLAM_PAIR_RUNTIME_QUALITY_FILTER", runtimeQualityFilter);
        SetPairEnv("SLAM_PAIR_RUNTIME_LOW_WEIGHT_RATIO", ToEnvString(runtimeLowWeightRatio));
        SetPairEnv("SLAM_PAIR_RUNTIME_HIGH_ERR_RATIO", ToEnvString(runtimeHighErrRatio));
        SetPairEnv("SLAM_PAIR_RUNTIME_MIN_GROUP_DEGREE", ToEnvString(runtimeMinGroupDegree));
        SetPairEnv("SLAM_PAIR_RUNTIME_MAX_GROUP_PAIRS", ToEnvString(runtimeMaxGroupPairs));
        SetPairEnv("SLAM_PAIR_RUNTIME_DOWNWEIGHT_COEF", ToEnvString(runtimeDownweightCoef));
        SetPairEnv("SLAM_PAIR_RUNTIME_MIN_EVIDENCE_HITS", ToEnvString(runtimeMinEvidenceHits));
        SetPairEnv("SLAM_PAIR_RUNTIME_LONG_RANGE_PROTECT_THRESHOLD", ToEnvString(runtimeLongRangeProtectThreshold));
        SetPairEnv("SLAM_PAIR_RUNTIME_LOCAL_SUPPORT_THRESHOLD", ToEnvString(runtimeLocalSupportThreshold));
    }

    LogInfo(
        "PairStrategyConfig: applied from JSON preset='{}', distanceCapEnabled={}, distanceCap={}, bandTopKPolicy='{}', graphProtect={}, qualityPolicy='{}', longRangeReserve={}, longRangeThreshold={}, longRangePerGroup={}, runtimeFilter='{}', runtimeMaxGroupPairs={}, runtimeMinGroupDegree={}, runtimeDownweightCoef={}",
        cfg.preset, enableDistanceCap, distanceCap, bandTopKPolicy, enableGraphProtect, qualityPolicy, enableLongRangeReserve,
        longRangeThreshold, longRangePerGroup, runtimeQualityFilter, runtimeMaxGroupPairs,
        runtimeMinGroupDegree, runtimeDownweightCoef);
}

std::string LowerAscii(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

std::string NormalizePolicyToken(std::string value)
{
    value = LowerAscii(std::move(value));
    value.erase(std::remove_if(value.begin(), value.end(),
        [](unsigned char c) {
            return c == '-' || c == '_' || std::isspace(c) != 0;
        }), value.end());
    return value;
}

enum class TrackingV3FallbackPolicy {
    Default,
    LegacyTsdfReferenceRescue,
    LegacyGuideFrameReferenceRescue,
    LegacyRaycastParticleReferenceRescue,
};

TrackingV3FallbackPolicy ParseTrackingV3FallbackPolicy(const std::string& policyName)
{
    const std::string token = NormalizePolicyToken(policyName);
    if (token.empty() || token == "default" || token == "conservative" || token == "none") {
        return TrackingV3FallbackPolicy::Default;
    }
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
    LogWarn("SlamInterface TrackingV3: unknown fallbackPolicy='{}'; using default.", policyName);
    return TrackingV3FallbackPolicy::Default;
}

bool IsBackendTokenTrackingV3(const std::string& token)
{
    const std::string normalized = NormalizePolicyToken(token);
    return normalized == "trackingv3" || normalized == "v3";
}

bool IsBackendTokenLegacy(const std::string& token)
{
    const std::string normalized = NormalizePolicyToken(token);
    return normalized == "legacy" || normalized == "legacytracking" ||
        normalized == "teethslam";
}

bool IsTrackingV3SlamInterfaceEnabled(const std::string& jsonConfig)
{
    if (jsonConfig.empty()) {
        return false;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.is_object()) {
        return false;
    }

    bool enabled = false;
    if (root.contains("trackingV3") && root["trackingV3"].is_object()) {
        const auto& trackingV3 = root["trackingV3"];
        if (trackingV3.contains("enableSlamInterface") &&
            trackingV3["enableSlamInterface"].is_boolean()) {
            enabled = trackingV3["enableSlamInterface"].get<bool>();
        }
        if (trackingV3.contains("slamInterfaceBackend") &&
            trackingV3["slamInterfaceBackend"].is_string()) {
            const std::string backend = trackingV3["slamInterfaceBackend"].get<std::string>();
            if (IsBackendTokenTrackingV3(backend)) {
                enabled = true;
            } else if (IsBackendTokenLegacy(backend)) {
                enabled = false;
            }
        }
    }

    if (root.contains("slamInterface") && root["slamInterface"].is_object()) {
        const auto& slamInterface = root["slamInterface"];
        if (slamInterface.contains("trackingBackend") &&
            slamInterface["trackingBackend"].is_string()) {
            const std::string backend = slamInterface["trackingBackend"].get<std::string>();
            if (IsBackendTokenTrackingV3(backend)) {
                enabled = true;
            } else if (IsBackendTokenLegacy(backend)) {
                enabled = false;
            }
        }
    }

    return enabled;
}

TrackingV3FallbackPolicy LoadTrackingV3FallbackPolicy(const std::string& jsonConfig)
{
    if (jsonConfig.empty()) {
        return TrackingV3FallbackPolicy::Default;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.contains("trackingV3") ||
        !root["trackingV3"].is_object()) {
        return TrackingV3FallbackPolicy::Default;
    }

    const auto& trackingV3 = root["trackingV3"];
    if (trackingV3.contains("fallbackPolicy") &&
        trackingV3["fallbackPolicy"].is_string()) {
        return ParseTrackingV3FallbackPolicy(trackingV3["fallbackPolicy"].get<std::string>());
    }
    if (trackingV3.contains("reference") &&
        trackingV3["reference"].is_object()) {
        const auto& reference = trackingV3["reference"];
        if (reference.contains("fallbackPolicy") &&
            reference["fallbackPolicy"].is_string()) {
            return ParseTrackingV3FallbackPolicy(reference["fallbackPolicy"].get<std::string>());
        }
    }
    return TrackingV3FallbackPolicy::Default;
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::TrackingFusionReferenceOptions& options)
{
    switch (policy) {
    case TrackingV3FallbackPolicy::Default:
        return;
    case TrackingV3FallbackPolicy::LegacyTsdfReferenceRescue:
        options.tsdfRaycastReferenceEnabled = true;
        options.adoptTsdfRaycastReference = false;
        options.allowTsdfRaycastReferenceRescue = true;
        return;
    case TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue:
        options.tsdfRaycastReferenceEnabled = true;
        options.adoptTsdfRaycastReference = false;
        options.allowTsdfRaycastReferenceRescue = true;
        options.mapProjectiveReferenceEnabled = true;
        return;
    case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
        options.guideFrameReferenceEnabled = true;
        options.adoptGuideFrameReference = true;
        options.allowGuideFramePointMapRescue = true;
        return;
    }
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::PriorPoseFineAlignerOptions& options)
{
    (void)policy;
    (void)options;
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::BasicTrackingPipelineOptions& options)
{
    switch (policy) {
    case TrackingV3FallbackPolicy::Default:
    case TrackingV3FallbackPolicy::LegacyGuideFrameReferenceRescue:
        return;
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
    }
}

void ApplyTrackingV3FallbackPolicy(
    TrackingV3FallbackPolicy policy,
    aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions& options)
{
    if (policy == TrackingV3FallbackPolicy::LegacyRaycastParticleReferenceRescue) {
        options.enableLegacyParticleFallback = true;
        options.largeLkStepParticleFallbackThresholdMm = 2.0;
        options.enableTrackingOnlyPriorChain = true;
    }
}

aidite::slam::tracking_v3::SurfaceCameraModel CameraModelFromCommon(
    const CommonParameter& common)
{
    const CameraInParam& camera = common.get_camPar();
    aidite::slam::tracking_v3::SurfaceCameraModel model;
    model.fx = camera.get_fx();
    model.fy = camera.get_fy();
    model.cx = camera.get_cx();
    model.cy = camera.get_cy();
    model.valid = model.fx > 0.0 && model.fy > 0.0;
    return model;
}

aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions
MakeLegacyOctreeOptions(const CommonParameter& common,
    const std::string& jsonConfig)
{
    aidite::slam::tracking_v3::LegacyOctreeTsdfBackendOptions options;
    options.sampleX = std::max(common.sampleRata, 1);
    options.sampleY = std::max(common.sampleRata, 1);
    options.leftUpCoor = common.leftUpCoor;
    options.fallbackCamera = CameraModelFromCommon(common);

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (!root.is_discarded() &&
        root.contains("trackingV3") &&
        root["trackingV3"].is_object() &&
        root["trackingV3"].contains("legacyOctreeTsdf") &&
        root["trackingV3"]["legacyOctreeTsdf"].is_object()) {
        const auto& legacyTsdf = root["trackingV3"]["legacyOctreeTsdf"];
        if (legacyTsdf.contains("minRaycastReferenceValidCount") &&
            legacyTsdf["minRaycastReferenceValidCount"].is_number_integer()) {
            options.minRaycastReferenceValidCount =
                std::max(legacyTsdf["minRaycastReferenceValidCount"].get<int>(), 1);
        }
        if (legacyTsdf.contains("raycastGuideDistanceVoxels") &&
            legacyTsdf["raycastGuideDistanceVoxels"].is_number()) {
            options.raycastGuideDistanceVoxels =
                legacyTsdf["raycastGuideDistanceVoxels"].get<float>();
        }
        if (legacyTsdf.contains("codeNum") &&
            legacyTsdf["codeNum"].is_number_integer()) {
            options.codeNum = std::max(legacyTsdf["codeNum"].get<int>(), 1);
        }
        if (legacyTsdf.contains("enableRaycastReferenceMapQuality") &&
            legacyTsdf["enableRaycastReferenceMapQuality"].is_boolean()) {
            options.enableRaycastReferenceMapQuality =
                legacyTsdf["enableRaycastReferenceMapQuality"].get<bool>();
        }
        if (legacyTsdf.contains("enableSpaceContributionStats") &&
            legacyTsdf["enableSpaceContributionStats"].is_boolean()) {
            options.enableSpaceContributionStats =
                legacyTsdf["enableSpaceContributionStats"].get<bool>();
        }
    }
    return options;
}

aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions
MakeIslandFilterOptions(const CommonParameter& common)
{
    aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions options;
    options.neighborhoodRadius = common.frameIslandRange;
    options.distanceThresholdMm = common.frameIslandDist;
    options.minComponentSize = common.frameIslandThre;
    return options;
}

aidite::slam::tracking_v3::FusionEligibilityOptions
LoadTrackingV3FusionEligibilityOptions(const std::string& jsonConfig)
{
    aidite::slam::tracking_v3::FusionEligibilityOptions options;
    if (jsonConfig.empty()) {
        return options;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.contains("trackingV3") ||
        !root["trackingV3"].is_object()) {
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
        options.minValidPointCount =
            static_cast<std::size_t>(std::max<long long>(value, 0));
    }
    if (eligibility.contains("minValidRatio") &&
        eligibility["minValidRatio"].is_number()) {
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
    if (eligibility.contains("minOverlap") &&
        eligibility["minOverlap"].is_number()) {
        options.minOverlap = eligibility["minOverlap"].get<double>();
    }
    if (eligibility.contains("minCorrespondenceCount") &&
        eligibility["minCorrespondenceCount"].is_number_integer()) {
        options.minCorrespondenceCount =
            std::max(eligibility["minCorrespondenceCount"].get<int>(), 0);
    }
    if (eligibility.contains("maxResidualMm") &&
        eligibility["maxResidualMm"].is_number()) {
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
    return options;
}

aidite::slam::tracking_v3::TrackingFusionReferenceOptions
LoadTrackingV3ReferenceOptions(const std::string& jsonConfig)
{
    aidite::slam::tracking_v3::TrackingFusionReferenceOptions options;
    if (jsonConfig.empty()) {
        return options;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.contains("trackingV3") ||
        !root["trackingV3"].is_object()) {
        return options;
    }

    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("reference") ||
        !trackingV3["reference"].is_object()) {
        return options;
    }

    const auto& reference = trackingV3["reference"];
    if (reference.contains("tsdfRaycastReferenceEnabled") &&
        reference["tsdfRaycastReferenceEnabled"].is_boolean()) {
        options.tsdfRaycastReferenceEnabled =
            reference["tsdfRaycastReferenceEnabled"].get<bool>();
    }
    if (reference.contains("adoptTsdfRaycastReference") &&
        reference["adoptTsdfRaycastReference"].is_boolean()) {
        options.adoptTsdfRaycastReference =
            reference["adoptTsdfRaycastReference"].get<bool>();
    }
    if (reference.contains("allowTsdfRaycastReferenceRescue") &&
        reference["allowTsdfRaycastReferenceRescue"].is_boolean()) {
        options.allowTsdfRaycastReferenceRescue =
            reference["allowTsdfRaycastReferenceRescue"].get<bool>();
    }
    if (reference.contains("minTsdfRaycastReferenceValidCount") &&
        reference["minTsdfRaycastReferenceValidCount"].is_number_integer()) {
        options.minTsdfRaycastReferenceValidCount =
            std::max(reference["minTsdfRaycastReferenceValidCount"].get<int>(), 1);
    }
    if (reference.contains("minTsdfRaycastReferenceOverlap") &&
        reference["minTsdfRaycastReferenceOverlap"].is_number()) {
        options.minTsdfRaycastReferenceOverlap =
            reference["minTsdfRaycastReferenceOverlap"].get<double>();
    }
    if (reference.contains("minTsdfRaycastWeakPointMapRescueOverlap") &&
        reference["minTsdfRaycastWeakPointMapRescueOverlap"].is_number()) {
        options.minTsdfRaycastWeakPointMapRescueOverlap =
            reference["minTsdfRaycastWeakPointMapRescueOverlap"].get<double>();
    }
    if (reference.contains("maxTsdfRaycastReferenceOverlapDropFromPointMap") &&
        reference["maxTsdfRaycastReferenceOverlapDropFromPointMap"].is_number()) {
        options.maxTsdfRaycastReferenceOverlapDropFromPointMap =
            reference["maxTsdfRaycastReferenceOverlapDropFromPointMap"].get<double>();
    }
    if (reference.contains("guideFrameReferenceEnabled") &&
        reference["guideFrameReferenceEnabled"].is_boolean()) {
        options.guideFrameReferenceEnabled =
            reference["guideFrameReferenceEnabled"].get<bool>();
    }
    if (reference.contains("adoptGuideFrameReference") &&
        reference["adoptGuideFrameReference"].is_boolean()) {
        options.adoptGuideFrameReference =
            reference["adoptGuideFrameReference"].get<bool>();
    }
    if (reference.contains("requireLastFusionEligibleForGuideFrameReference") &&
        reference["requireLastFusionEligibleForGuideFrameReference"].is_boolean()) {
        options.requireLastFusionEligibleForGuideFrameReference =
            reference["requireLastFusionEligibleForGuideFrameReference"].get<bool>();
    }
    if (reference.contains("allowGuideFrameFusionRiskRescue") &&
        reference["allowGuideFrameFusionRiskRescue"].is_boolean()) {
        options.allowGuideFrameFusionRiskRescue =
            reference["allowGuideFrameFusionRiskRescue"].get<bool>();
    }
    if (reference.contains("allowGuideFramePointMapRescue") &&
        reference["allowGuideFramePointMapRescue"].is_boolean()) {
        options.allowGuideFramePointMapRescue =
            reference["allowGuideFramePointMapRescue"].get<bool>();
    }
    if (reference.contains("allowGuideFrameStaleRestartRecovery") &&
        reference["allowGuideFrameStaleRestartRecovery"].is_boolean()) {
        options.allowGuideFrameStaleRestartRecovery =
            reference["allowGuideFrameStaleRestartRecovery"].get<bool>();
    }
    if (reference.contains("maxPointMapOverlapForGuideFrameFusionRiskRescue") &&
        reference["maxPointMapOverlapForGuideFrameFusionRiskRescue"].is_number()) {
        options.maxPointMapOverlapForGuideFrameFusionRiskRescue =
            reference["maxPointMapOverlapForGuideFrameFusionRiskRescue"].get<double>();
    }
    if (reference.contains("minGuideFrameReferenceValidCount") &&
        reference["minGuideFrameReferenceValidCount"].is_number_integer()) {
        options.minGuideFrameReferenceValidCount =
            std::max(reference["minGuideFrameReferenceValidCount"].get<int>(), 1);
    }
    if (reference.contains("minGuideFrameReferenceOverlap") &&
        reference["minGuideFrameReferenceOverlap"].is_number()) {
        options.minGuideFrameReferenceOverlap =
            reference["minGuideFrameReferenceOverlap"].get<double>();
    }
    if (reference.contains("maxGuideFrameReferenceOverlapDropFromPointMap") &&
        reference["maxGuideFrameReferenceOverlapDropFromPointMap"].is_number()) {
        options.maxGuideFrameReferenceOverlapDropFromPointMap =
            reference["maxGuideFrameReferenceOverlapDropFromPointMap"].get<double>();
    }
    if (reference.contains("maxGuideFramePredictedStepMm") &&
        reference["maxGuideFramePredictedStepMm"].is_number()) {
        options.maxGuideFramePredictedStepMm =
            reference["maxGuideFramePredictedStepMm"].get<double>();
    }
    if (reference.contains("maxGuideFramePredictedRotationRad") &&
        reference["maxGuideFramePredictedRotationRad"].is_number()) {
        options.maxGuideFramePredictedRotationRad =
            reference["maxGuideFramePredictedRotationRad"].get<double>();
    }
    if (reference.contains("maxConsecutiveGuideFrameReferences") &&
        reference["maxConsecutiveGuideFrameReferences"].is_number_integer()) {
        options.maxConsecutiveGuideFrameReferences =
            std::max(reference["maxConsecutiveGuideFrameReferences"].get<int>(), 0);
    }
    if (reference.contains("maxGuideFrameStaleRestartStepMm") &&
        reference["maxGuideFrameStaleRestartStepMm"].is_number()) {
        options.maxGuideFrameStaleRestartStepMm =
            reference["maxGuideFrameStaleRestartStepMm"].get<double>();
    }
    if (reference.contains("maxGuideFrameStaleRestartRotationRad") &&
        reference["maxGuideFrameStaleRestartRotationRad"].is_number()) {
        options.maxGuideFrameStaleRestartRotationRad =
            reference["maxGuideFrameStaleRestartRotationRad"].get<double>();
    }
    if (reference.contains("minGuideFrameStaleRestartFrameGap") &&
        reference["minGuideFrameStaleRestartFrameGap"].is_number_integer()) {
        options.minGuideFrameStaleRestartFrameGap =
            std::max(reference["minGuideFrameStaleRestartFrameGap"].get<int>(), 0);
    }
    if (reference.contains("mapProjectiveReferenceEnabled") &&
        reference["mapProjectiveReferenceEnabled"].is_boolean()) {
        options.mapProjectiveReferenceEnabled =
            reference["mapProjectiveReferenceEnabled"].get<bool>();
    }
    if (reference.contains("adoptMapProjectiveReference") &&
        reference["adoptMapProjectiveReference"].is_boolean()) {
        options.adoptMapProjectiveReference =
            reference["adoptMapProjectiveReference"].get<bool>();
    }
    if (reference.contains("allowMapProjectiveReferenceRescue") &&
        reference["allowMapProjectiveReferenceRescue"].is_boolean()) {
        options.allowMapProjectiveReferenceRescue =
            reference["allowMapProjectiveReferenceRescue"].get<bool>();
    }
    if (reference.contains("maxPointMapRetainedFrames") &&
        reference["maxPointMapRetainedFrames"].is_number_integer()) {
        options.maxPointMapRetainedFrames =
            std::max(reference["maxPointMapRetainedFrames"].get<int>(), 0);
    }
    if (reference.contains("maxPointMapRetainedPoints") &&
        reference["maxPointMapRetainedPoints"].is_number_integer()) {
        const auto value =
            reference["maxPointMapRetainedPoints"].get<long long>();
        options.maxPointMapRetainedPoints =
            static_cast<std::size_t>(std::max<long long>(value, 0LL));
    }
    if (reference.contains("maxPointMapSpatialIndexPoints") &&
        reference["maxPointMapSpatialIndexPoints"].is_number_integer()) {
        const auto value =
            reference["maxPointMapSpatialIndexPoints"].get<long long>();
        options.maxPointMapSpatialIndexPoints =
            static_cast<std::size_t>(std::max<long long>(value, 1LL));
    }
    if (reference.contains("maxPointMapSpatialIndexPointsPerVoxel") &&
        reference["maxPointMapSpatialIndexPointsPerVoxel"].is_number_integer()) {
        const auto value =
            reference["maxPointMapSpatialIndexPointsPerVoxel"].get<long long>();
        options.maxPointMapSpatialIndexPointsPerVoxel =
            static_cast<std::size_t>(std::max<long long>(value, 0LL));
    }
    if (reference.contains("pointMapSpatialIndexVoxelSizeMm") &&
        reference["pointMapSpatialIndexVoxelSizeMm"].is_number()) {
        options.pointMapSpatialIndexVoxelSizeMm =
            reference["pointMapSpatialIndexVoxelSizeMm"].get<double>();
    }
    if (reference.contains("pointMapUpdateFollowsFusionMap") &&
        reference["pointMapUpdateFollowsFusionMap"].is_boolean()) {
        options.pointMapUpdateFollowsFusionMap =
            reference["pointMapUpdateFollowsFusionMap"].get<bool>();
    }
    if (reference.contains("useDedicatedTrackingReferenceTsdfMap") &&
        reference["useDedicatedTrackingReferenceTsdfMap"].is_boolean()) {
        options.useDedicatedTrackingReferenceTsdfMap =
            reference["useDedicatedTrackingReferenceTsdfMap"].get<bool>();
    }
    if (reference.contains("enableTrackingReferenceTsdfConsistencyFilter") &&
        reference["enableTrackingReferenceTsdfConsistencyFilter"].is_boolean()) {
        options.enableTrackingReferenceTsdfConsistencyFilter =
            reference["enableTrackingReferenceTsdfConsistencyFilter"].get<bool>();
    }
    if (reference.contains("integrateRoutineCadenceTrackingReferenceMap") &&
        reference["integrateRoutineCadenceTrackingReferenceMap"].is_boolean()) {
        options.integrateRoutineCadenceTrackingReferenceMap =
            reference["integrateRoutineCadenceTrackingReferenceMap"].get<bool>();
    }
    if (reference.contains("suppressRoutineCadenceTrackingReferenceGuideRefresh") &&
        reference["suppressRoutineCadenceTrackingReferenceGuideRefresh"].is_boolean()) {
        options.suppressRoutineCadenceTrackingReferenceGuideRefresh =
            reference["suppressRoutineCadenceTrackingReferenceGuideRefresh"].get<bool>();
    }
    if (reference.contains("suppressFinalFusionGuideRefreshWhenTrackingReferenceReady") &&
        reference["suppressFinalFusionGuideRefreshWhenTrackingReferenceReady"].is_boolean()) {
        options.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady =
            reference["suppressFinalFusionGuideRefreshWhenTrackingReferenceReady"].get<bool>();
    }
    if (reference.contains("suppressFinalFusionGuideAfterTrackingReferenceReady") &&
        reference["suppressFinalFusionGuideAfterTrackingReferenceReady"].is_boolean()) {
        options.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady =
            reference["suppressFinalFusionGuideAfterTrackingReferenceReady"].get<bool>();
    }
    if (reference.contains("skipFinalFusionConsistencyAfterTrackingReferenceReady") &&
        reference["skipFinalFusionConsistencyAfterTrackingReferenceReady"].is_boolean()) {
        options.skipFinalFusionConsistencyAfterTrackingReferenceReady =
            reference["skipFinalFusionConsistencyAfterTrackingReferenceReady"].get<bool>();
    }
    if (reference.contains("useTrackingReferenceMapForFinalMesh") &&
        reference["useTrackingReferenceMapForFinalMesh"].is_boolean()) {
        options.useTrackingReferenceMapForFinalMesh =
            reference["useTrackingReferenceMapForFinalMesh"].get<bool>();
    }
    if (reference.contains("useTrackingReferenceMapForDeferredFinalMesh") &&
        reference["useTrackingReferenceMapForDeferredFinalMesh"].is_boolean()) {
        options.useTrackingReferenceMapForDeferredFinalMesh =
            reference["useTrackingReferenceMapForDeferredFinalMesh"].get<bool>();
    }
    if (reference.contains("asyncFusionMapIntegration") &&
        reference["asyncFusionMapIntegration"].is_boolean()) {
        options.asyncFusionMapIntegration =
            reference["asyncFusionMapIntegration"].get<bool>();
    }
    if (reference.contains("deferFinalFusionVolumeAfterTrackingReferenceReady") &&
        reference["deferFinalFusionVolumeAfterTrackingReferenceReady"].is_boolean()) {
        options.deferFinalFusionVolumeAfterTrackingReferenceReady =
            reference["deferFinalFusionVolumeAfterTrackingReferenceReady"].get<bool>();
    }
    return options;
}

aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions
LoadTrackingV3MotionPriorOptions(const std::string& jsonConfig)
{
    aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions options;
    if (jsonConfig.empty()) {
        return options;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded()) {
        LogWarn("SlamInterface TrackingV3: failed to parse algPara.json for motion prior; using defaults.");
        return options;
    }

    if (root.contains("track") && root["track"].is_object()) {
        const auto& track = root["track"];
        if (track.contains("icpDis") && track["icpDis"].is_array() &&
            track["icpDis"].size() >= 2 && track["icpDis"][1].is_number()) {
            options.legacyParticleInterDistanceMm = track["icpDis"][1].get<float>();
        }
        if (track.contains("icpRataRay") && track["icpRataRay"].is_array() &&
            !track["icpRataRay"].empty() && track["icpRataRay"][0].is_number()) {
            options.legacyParticleCorrRatio = track["icpRataRay"][0].get<float>();
        }
    }
    if (root.contains("fusion") && root["fusion"].is_object()) {
        const auto& fusion = root["fusion"];
        if (fusion.contains("codeNumSet") && fusion["codeNumSet"].is_number_integer()) {
            options.legacyParticleCodeNum = std::max(fusion["codeNumSet"].get<int>(), 1);
        }
    }
    if (root.contains("common") && root["common"].is_object()) {
        const auto& common = root["common"];
        if (common.contains("sampleRata") && common["sampleRata"].is_number_integer()) {
            const int sample = std::max(common["sampleRata"].get<int>(), 1);
            options.legacyParticleSampleX = sample;
            options.legacyParticleSampleY = sample;
        }
        if (common.contains("leftUpCoor") && common["leftUpCoor"].is_array() &&
            common["leftUpCoor"].size() >= 2) {
            options.legacyParticleLeftUpCoor = Eigen::Vector2f(
                common["leftUpCoor"][0].get<float>(),
                common["leftUpCoor"][1].get<float>());
        }
    }

    if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
        return options;
    }
    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("motionPrior") ||
        !trackingV3["motionPrior"].is_object()) {
        return options;
    }

    const auto& motionPrior = trackingV3["motionPrior"];
    if (motionPrior.contains("maxLkFeatures") &&
        motionPrior["maxLkFeatures"].is_number_integer()) {
        options.maxLkFeatures = std::max(motionPrior["maxLkFeatures"].get<int>(), 1);
    }
    if (motionPrior.contains("lkQualityLevel") &&
        motionPrior["lkQualityLevel"].is_number()) {
        options.lkQualityLevel =
            std::clamp(motionPrior["lkQualityLevel"].get<double>(), 0.0, 1.0);
    }
    if (motionPrior.contains("lkMinDistancePx") &&
        motionPrior["lkMinDistancePx"].is_number()) {
        options.lkMinDistancePx =
            std::max(motionPrior["lkMinDistancePx"].get<double>(), 0.0);
    }
    if (motionPrior.contains("lkWindowSizePx") &&
        motionPrior["lkWindowSizePx"].is_number_integer()) {
        options.lkWindowSizePx = std::max(motionPrior["lkWindowSizePx"].get<int>(), 1);
    }
    if (motionPrior.contains("lkMaxLevel") &&
        motionPrior["lkMaxLevel"].is_number_integer()) {
        options.lkMaxLevel = std::max(motionPrior["lkMaxLevel"].get<int>(), 0);
    }
    if (motionPrior.contains("maxForwardBackwardErrorPx") &&
        motionPrior["maxForwardBackwardErrorPx"].is_number()) {
        options.maxForwardBackwardErrorPx =
            std::max(motionPrior["maxForwardBackwardErrorPx"].get<double>(), 0.0);
    }
    if (motionPrior.contains("maxRawPairDistanceMm") &&
        motionPrior["maxRawPairDistanceMm"].is_number()) {
        options.maxRawPairDistanceMm =
            std::max(motionPrior["maxRawPairDistanceMm"].get<double>(), 0.0);
    }
    if (motionPrior.contains("maxAcceptedResidualMm") &&
        motionPrior["maxAcceptedResidualMm"].is_number()) {
        options.maxAcceptedResidualMm =
            std::max(motionPrior["maxAcceptedResidualMm"].get<double>(), 0.0);
    }
    if (motionPrior.contains("enableOrderedRigidFallback") &&
        motionPrior["enableOrderedRigidFallback"].is_boolean()) {
        options.enableOrderedRigidFallback =
            motionPrior["enableOrderedRigidFallback"].get<bool>();
    }
    if (motionPrior.contains("orderedFallbackStridePx") &&
        motionPrior["orderedFallbackStridePx"].is_number_integer()) {
        options.orderedFallbackStridePx =
            std::max(motionPrior["orderedFallbackStridePx"].get<int>(), 1);
    }
    if (motionPrior.contains("maxOrderedFallbackPairs") &&
        motionPrior["maxOrderedFallbackPairs"].is_number_integer()) {
        options.maxOrderedFallbackPairs =
            std::max(motionPrior["maxOrderedFallbackPairs"].get<int>(), 1);
    }
    if (motionPrior.contains("minCorrespondences") &&
        motionPrior["minCorrespondences"].is_number_integer()) {
        options.minCorrespondences =
            std::max(motionPrior["minCorrespondences"].get<int>(), 1);
    }
    if (motionPrior.contains("minAcceptedConfidence") &&
        motionPrior["minAcceptedConfidence"].is_number()) {
        options.minAcceptedConfidence = motionPrior["minAcceptedConfidence"].get<double>();
    }
    if (motionPrior.contains("maxAcceptedStepTranslationMm") &&
        motionPrior["maxAcceptedStepTranslationMm"].is_number()) {
        options.maxAcceptedStepTranslationMm =
            motionPrior["maxAcceptedStepTranslationMm"].get<double>();
    }
    if (motionPrior.contains("maxAcceptedStepRotationRad") &&
        motionPrior["maxAcceptedStepRotationRad"].is_number()) {
        options.maxAcceptedStepRotationRad =
            motionPrior["maxAcceptedStepRotationRad"].get<double>();
    }
    if (motionPrior.contains("forcedParticleRecoveryMaxStepTranslationMm") &&
        motionPrior["forcedParticleRecoveryMaxStepTranslationMm"].is_number()) {
        options.forcedParticleRecoveryMaxStepTranslationMm =
            std::max(motionPrior["forcedParticleRecoveryMaxStepTranslationMm"].get<double>(),
                     0.0);
    }
    if (motionPrior.contains("forcedParticleRecoveryMaxStepRotationRad") &&
        motionPrior["forcedParticleRecoveryMaxStepRotationRad"].is_number()) {
        options.forcedParticleRecoveryMaxStepRotationRad =
            std::max(motionPrior["forcedParticleRecoveryMaxStepRotationRad"].get<double>(),
                     0.0);
    }
    if (motionPrior.contains("constantVelocityFallbackConfidence") &&
        motionPrior["constantVelocityFallbackConfidence"].is_number()) {
        options.constantVelocityFallbackConfidence =
            motionPrior["constantVelocityFallbackConfidence"].get<double>();
    }
    if (motionPrior.contains("enableLegacyParticleFallback") &&
        motionPrior["enableLegacyParticleFallback"].is_boolean()) {
        options.enableLegacyParticleFallback =
            motionPrior["enableLegacyParticleFallback"].get<bool>();
    }
    if (motionPrior.contains("largeLkStepParticleFallbackThresholdMm") &&
        motionPrior["largeLkStepParticleFallbackThresholdMm"].is_number()) {
        options.largeLkStepParticleFallbackThresholdMm = std::max(
            motionPrior["largeLkStepParticleFallbackThresholdMm"].get<double>(),
            0.0);
    }
    if (motionPrior.contains("legacyParticlePointSampleCount") &&
        motionPrior["legacyParticlePointSampleCount"].is_number_integer()) {
        options.legacyParticlePointSampleCount =
            std::max(motionPrior["legacyParticlePointSampleCount"].get<int>(), 1);
    }
    if (motionPrior.contains("legacyParticleInterDistanceMm") &&
        motionPrior["legacyParticleInterDistanceMm"].is_number()) {
        options.legacyParticleInterDistanceMm =
            motionPrior["legacyParticleInterDistanceMm"].get<float>();
    }
    if (motionPrior.contains("legacyParticleInterNum") &&
        motionPrior["legacyParticleInterNum"].is_number_integer()) {
        options.legacyParticleInterNum =
            std::max(motionPrior["legacyParticleInterNum"].get<int>(), 1);
    }
    if (motionPrior.contains("legacyParticleCodeNum") &&
        motionPrior["legacyParticleCodeNum"].is_number_integer()) {
        options.legacyParticleCodeNum =
            std::max(motionPrior["legacyParticleCodeNum"].get<int>(), 1);
    }
    if (motionPrior.contains("legacyParticleCorrRatio") &&
        motionPrior["legacyParticleCorrRatio"].is_number()) {
        options.legacyParticleCorrRatio =
            motionPrior["legacyParticleCorrRatio"].get<float>();
    }
    if (motionPrior.contains("legacyParticleCorrDeleteRatio") &&
        motionPrior["legacyParticleCorrDeleteRatio"].is_number()) {
        options.legacyParticleCorrDeleteRatio =
            motionPrior["legacyParticleCorrDeleteRatio"].get<float>();
    }
    if (motionPrior.contains("legacyParticleSampleX") &&
        motionPrior["legacyParticleSampleX"].is_number_integer()) {
        options.legacyParticleSampleX =
            std::max(motionPrior["legacyParticleSampleX"].get<int>(), 1);
    }
    if (motionPrior.contains("legacyParticleSampleY") &&
        motionPrior["legacyParticleSampleY"].is_number_integer()) {
        options.legacyParticleSampleY =
            std::max(motionPrior["legacyParticleSampleY"].get<int>(), 1);
    }
    if (motionPrior.contains("enableTrackingOnlyPriorChain") &&
        motionPrior["enableTrackingOnlyPriorChain"].is_boolean()) {
        options.enableTrackingOnlyPriorChain =
            motionPrior["enableTrackingOnlyPriorChain"].get<bool>();
    }
    if (motionPrior.contains("advanceTransientStateOnEstimate") &&
        motionPrior["advanceTransientStateOnEstimate"].is_boolean()) {
        options.advanceTransientStateOnEstimate =
            motionPrior["advanceTransientStateOnEstimate"].get<bool>();
    }

    return options;
}

void ApplyTrackingV3MotionPriorExplicitOverrides(
    const std::string& jsonConfig,
    aidite::slam::tracking_v3::SequentialSurfacePoseProviderOptions& options)
{
    if (jsonConfig.empty()) {
        return;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.contains("trackingV3") ||
        !root["trackingV3"].is_object() ||
        !root["trackingV3"].contains("motionPrior") ||
        !root["trackingV3"]["motionPrior"].is_object()) {
        return;
    }

    const auto& motionPrior = root["trackingV3"]["motionPrior"];
    if (motionPrior.contains("enableLegacyParticleFallback") &&
        motionPrior["enableLegacyParticleFallback"].is_boolean()) {
        options.enableLegacyParticleFallback =
            motionPrior["enableLegacyParticleFallback"].get<bool>();
    }
    if (motionPrior.contains("largeLkStepParticleFallbackThresholdMm") &&
        motionPrior["largeLkStepParticleFallbackThresholdMm"].is_number()) {
        options.largeLkStepParticleFallbackThresholdMm = std::max(
            motionPrior["largeLkStepParticleFallbackThresholdMm"].get<double>(),
            0.0);
    }
    if (motionPrior.contains("enableTrackingOnlyPriorChain") &&
        motionPrior["enableTrackingOnlyPriorChain"].is_boolean()) {
        options.enableTrackingOnlyPriorChain =
            motionPrior["enableTrackingOnlyPriorChain"].get<bool>();
    }
}

aidite::slam::tracking_v3::PriorPoseFineAlignerOptions
LoadTrackingV3FineAlignerOptions(const std::string& jsonConfig)
{
    aidite::slam::tracking_v3::PriorPoseFineAlignerOptions options;
    options.enablePclGicp = true;
    options.adoptPclGicp = false;
    if (jsonConfig.empty()) {
        return options;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded()) {
        LogWarn("SlamInterface TrackingV3: failed to parse algPara.json for fine aligner; using defaults.");
        return options;
    }

    if (root.contains("track") && root["track"].is_object()) {
        const auto& track = root["track"];
        if (track.contains("icpIterNum") && track["icpIterNum"].is_number_integer()) {
            options.maxIterations = std::max(track["icpIterNum"].get<int>(), 1);
            options.legacyIcpIterations = options.maxIterations;
        }
        if (track.contains("icpInterNumFixed") &&
            track["icpInterNumFixed"].is_number_integer()) {
            options.legacyIcpFixedIterations =
                std::max(track["icpInterNumFixed"].get<int>(), 0);
        }
        if (track.contains("icpDis") && track["icpDis"].is_array() &&
            !track["icpDis"].empty() && track["icpDis"][0].is_number()) {
            const double fineMaxDistanceMm = track["icpDis"][0].get<double>();
            if (fineMaxDistanceMm > 0.0) {
                options.maxCorrespondenceDistanceMm = fineMaxDistanceMm;
                options.legacyProjectiveMaxCorrespondenceDistanceMm =
                    fineMaxDistanceMm;
                options.legacyIcpDistanceMm =
                    Eigen::Vector2f(static_cast<float>(fineMaxDistanceMm),
                                    static_cast<float>(fineMaxDistanceMm));
            }
        }
        if (track.contains("icpDisAvgThread") &&
            track["icpDisAvgThread"].is_number()) {
            options.legacyIcpResidualThresholdMm =
                track["icpDisAvgThread"].get<float>();
        }
        if (track.contains("icpDisAvgThreadMax") &&
            track["icpDisAvgThreadMax"].is_number()) {
            options.legacyIcpResidualThresholdMaxMm =
                track["icpDisAvgThreadMax"].get<float>();
        }
        if (track.contains("icpRataRay") && track["icpRataRay"].is_array() &&
            track["icpRataRay"].size() >= 2) {
            options.legacyIcpRataRay = Eigen::Vector2f(
                track["icpRataRay"][0].get<float>(),
                track["icpRataRay"][1].get<float>());
        }
        if (track.contains("icpRataRayMax") &&
            track["icpRataRayMax"].is_number()) {
            options.legacyIcpRataRayMax = track["icpRataRayMax"].get<float>();
        }
    }

    if (root.contains("fusion") && root["fusion"].is_object()) {
        const auto& fusion = root["fusion"];
        if (fusion.contains("viewBox") && fusion["viewBox"].is_array() &&
            fusion["viewBox"].size() >= 2) {
            options.legacyIcpViewBoxMm = Eigen::Vector2f(
                fusion["viewBox"][0].get<float>(),
                fusion["viewBox"][1].get<float>());
        }
    }

    if (!root.contains("trackingV3") || !root["trackingV3"].is_object()) {
        return options;
    }
    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("fineAligner") ||
        !trackingV3["fineAligner"].is_object()) {
        return options;
    }

    const auto& fineAligner = trackingV3["fineAligner"];
    if (fineAligner.contains("maxIterations") &&
        fineAligner["maxIterations"].is_number_integer()) {
        options.maxIterations =
            std::max(fineAligner["maxIterations"].get<int>(), 1);
    }
    if (fineAligner.contains("maxSourcePoints") &&
        fineAligner["maxSourcePoints"].is_number_integer()) {
        options.maxSourcePoints =
            std::max(fineAligner["maxSourcePoints"].get<int>(), 1);
    }
    if (fineAligner.contains("maxReferencePoints") &&
        fineAligner["maxReferencePoints"].is_number_integer()) {
        options.maxReferencePoints =
            std::max(fineAligner["maxReferencePoints"].get<int>(), 1);
    }
    if (fineAligner.contains("pclGicpMaxReferencePoints") &&
        fineAligner["pclGicpMaxReferencePoints"].is_number_integer()) {
        options.pclGicpMaxReferencePoints =
            std::max(fineAligner["pclGicpMaxReferencePoints"].get<int>(), 1);
    }
    if (fineAligner.contains("maxCorrespondenceDistanceMm") &&
        fineAligner["maxCorrespondenceDistanceMm"].is_number()) {
        options.maxCorrespondenceDistanceMm =
            fineAligner["maxCorrespondenceDistanceMm"].get<double>();
    }
    if (fineAligner.contains("maxPoseUpdateTranslationMm") &&
        fineAligner["maxPoseUpdateTranslationMm"].is_number()) {
        options.maxPoseUpdateTranslationMm =
            fineAligner["maxPoseUpdateTranslationMm"].get<double>();
    }
    if (fineAligner.contains("maxPoseUpdateRotationRad") &&
        fineAligner["maxPoseUpdateRotationRad"].is_number()) {
        options.maxPoseUpdateRotationRad =
            fineAligner["maxPoseUpdateRotationRad"].get<double>();
    }
    if (fineAligner.contains("preferPointToPlane") &&
        fineAligner["preferPointToPlane"].is_boolean()) {
        options.preferPointToPlane =
            fineAligner["preferPointToPlane"].get<bool>();
    }
    if (fineAligner.contains("fallbackToPointToPoint") &&
        fineAligner["fallbackToPointToPoint"].is_boolean()) {
        options.fallbackToPointToPoint =
            fineAligner["fallbackToPointToPoint"].get<bool>();
    }
    if (fineAligner.contains("fallbackToInitialPoseOnLargeUpdate") &&
        fineAligner["fallbackToInitialPoseOnLargeUpdate"].is_boolean()) {
        options.fallbackToInitialPoseOnLargeUpdate =
            fineAligner["fallbackToInitialPoseOnLargeUpdate"].get<bool>();
    }
    if (fineAligner.contains("pointToPlaneRequiredResidualRatio") &&
        fineAligner["pointToPlaneRequiredResidualRatio"].is_number()) {
        options.pointToPlaneRequiredResidualRatio =
            fineAligner["pointToPlaneRequiredResidualRatio"].get<double>();
    }
    if (fineAligner.contains("enableLegacyProjectiveGuideAlignment") &&
        fineAligner["enableLegacyProjectiveGuideAlignment"].is_boolean()) {
        options.enableLegacyProjectiveGuideAlignment =
            fineAligner["enableLegacyProjectiveGuideAlignment"].get<bool>();
    }
    if (fineAligner.contains("adoptLegacyProjectiveGuideAlignment") &&
        fineAligner["adoptLegacyProjectiveGuideAlignment"].is_boolean()) {
        options.adoptLegacyProjectiveGuideAlignment =
            fineAligner["adoptLegacyProjectiveGuideAlignment"].get<bool>();
    }
    if (fineAligner.contains("legacyProjectiveFallbackToPointToPoint") &&
        fineAligner["legacyProjectiveFallbackToPointToPoint"].is_boolean()) {
        options.legacyProjectiveFallbackToPointToPoint =
            fineAligner["legacyProjectiveFallbackToPointToPoint"].get<bool>();
    }
    if (fineAligner.contains("legacyProjectiveStridePx") &&
        fineAligner["legacyProjectiveStridePx"].is_number_integer()) {
        options.legacyProjectiveStridePx =
            std::max(fineAligner["legacyProjectiveStridePx"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyProjectiveSearchRadiusPx") &&
        fineAligner["legacyProjectiveSearchRadiusPx"].is_number_integer()) {
        options.legacyProjectiveSearchRadiusPx =
            std::max(fineAligner["legacyProjectiveSearchRadiusPx"].get<int>(), 0);
    }
    if (fineAligner.contains("legacyProjectiveMinCorrespondences") &&
        fineAligner["legacyProjectiveMinCorrespondences"].is_number_integer()) {
        options.legacyProjectiveMinCorrespondences =
            std::max(fineAligner["legacyProjectiveMinCorrespondences"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyProjectiveMaxCorrespondenceDistanceMm") &&
        fineAligner["legacyProjectiveMaxCorrespondenceDistanceMm"].is_number()) {
        options.legacyProjectiveMaxCorrespondenceDistanceMm =
            fineAligner["legacyProjectiveMaxCorrespondenceDistanceMm"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxResidualMm") &&
        fineAligner["legacyProjectiveMaxResidualMm"].is_number()) {
        options.legacyProjectiveMaxResidualMm =
            fineAligner["legacyProjectiveMaxResidualMm"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMinOverlap") &&
        fineAligner["legacyProjectiveMinOverlap"].is_number()) {
        options.legacyProjectiveMinOverlap =
            fineAligner["legacyProjectiveMinOverlap"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMinNormalDot") &&
        fineAligner["legacyProjectiveMinNormalDot"].is_number()) {
        options.legacyProjectiveMinNormalDot =
            fineAligner["legacyProjectiveMinNormalDot"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxPoseUpdateTranslationMm") &&
        fineAligner["legacyProjectiveMaxPoseUpdateTranslationMm"].is_number()) {
        options.legacyProjectiveMaxPoseUpdateTranslationMm =
            fineAligner["legacyProjectiveMaxPoseUpdateTranslationMm"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxPoseUpdateRotationRad") &&
        fineAligner["legacyProjectiveMaxPoseUpdateRotationRad"].is_number()) {
        options.legacyProjectiveMaxPoseUpdateRotationRad =
            fineAligner["legacyProjectiveMaxPoseUpdateRotationRad"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedTranslationMm") &&
        fineAligner["legacyProjectiveMaxStepFromLastAcceptedTranslationMm"].is_number()) {
        options.legacyProjectiveMaxStepFromLastAcceptedTranslationMm =
            fineAligner["legacyProjectiveMaxStepFromLastAcceptedTranslationMm"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedRotationRad") &&
        fineAligner["legacyProjectiveMaxStepFromLastAcceptedRotationRad"].is_number()) {
        options.legacyProjectiveMaxStepFromLastAcceptedRotationRad =
            fineAligner["legacyProjectiveMaxStepFromLastAcceptedRotationRad"].get<double>();
    }
    if (fineAligner.contains("legacyProjectiveMaxStepFromLastAcceptedFrameGap") &&
        fineAligner["legacyProjectiveMaxStepFromLastAcceptedFrameGap"].is_number_integer()) {
        options.legacyProjectiveMaxStepFromLastAcceptedFrameGap =
            std::max(fineAligner["legacyProjectiveMaxStepFromLastAcceptedFrameGap"].get<int>(), 0);
    }
    if (fineAligner.contains("enableLegacyIcpReferenceAlignment") &&
        fineAligner["enableLegacyIcpReferenceAlignment"].is_boolean()) {
        options.enableLegacyIcpReferenceAlignment =
            fineAligner["enableLegacyIcpReferenceAlignment"].get<bool>();
    }
    if (fineAligner.contains("adoptLegacyIcpReferenceAlignment") &&
        fineAligner["adoptLegacyIcpReferenceAlignment"].is_boolean()) {
        options.adoptLegacyIcpReferenceAlignment =
            fineAligner["adoptLegacyIcpReferenceAlignment"].get<bool>();
    }
    if (fineAligner.contains("legacyIcpIterations") &&
        fineAligner["legacyIcpIterations"].is_number_integer()) {
        options.legacyIcpIterations =
            std::max(fineAligner["legacyIcpIterations"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyIcpUseBoxDepth") &&
        fineAligner["legacyIcpUseBoxDepth"].is_boolean()) {
        options.legacyIcpUseBoxDepth =
            fineAligner["legacyIcpUseBoxDepth"].get<bool>();
    }
    if (fineAligner.contains("legacyParticleReferencePointSampleCount") &&
        fineAligner["legacyParticleReferencePointSampleCount"].is_number_integer()) {
        options.legacyParticleReferencePointSampleCount = std::max(
            fineAligner["legacyParticleReferencePointSampleCount"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyParticleReferenceInterDistanceMm") &&
        fineAligner["legacyParticleReferenceInterDistanceMm"].is_number()) {
        options.legacyParticleReferenceInterDistanceMm =
            fineAligner["legacyParticleReferenceInterDistanceMm"].get<float>();
    }
    if (fineAligner.contains("legacyParticleReferenceInterNum") &&
        fineAligner["legacyParticleReferenceInterNum"].is_number_integer()) {
        options.legacyParticleReferenceInterNum =
            std::max(fineAligner["legacyParticleReferenceInterNum"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyParticleReferenceCodeNum") &&
        fineAligner["legacyParticleReferenceCodeNum"].is_number_integer()) {
        options.legacyParticleReferenceCodeNum =
            std::max(fineAligner["legacyParticleReferenceCodeNum"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyParticleReferenceCorrRatio") &&
        fineAligner["legacyParticleReferenceCorrRatio"].is_number()) {
        options.legacyParticleReferenceCorrRatio =
            fineAligner["legacyParticleReferenceCorrRatio"].get<float>();
    }
    if (fineAligner.contains("legacyParticleReferenceCorrDeleteRatio") &&
        fineAligner["legacyParticleReferenceCorrDeleteRatio"].is_number()) {
        options.legacyParticleReferenceCorrDeleteRatio =
            fineAligner["legacyParticleReferenceCorrDeleteRatio"].get<float>();
    }
    if (fineAligner.contains("legacyParticleReferenceSampleX") &&
        fineAligner["legacyParticleReferenceSampleX"].is_number_integer()) {
        options.legacyParticleReferenceSampleX =
            std::max(fineAligner["legacyParticleReferenceSampleX"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyParticleReferenceSampleY") &&
        fineAligner["legacyParticleReferenceSampleY"].is_number_integer()) {
        options.legacyParticleReferenceSampleY =
            std::max(fineAligner["legacyParticleReferenceSampleY"].get<int>(), 1);
    }
    if (fineAligner.contains("legacyParticleReferenceMaxResidualMm") &&
        fineAligner["legacyParticleReferenceMaxResidualMm"].is_number()) {
        options.legacyParticleReferenceMaxResidualMm =
            fineAligner["legacyParticleReferenceMaxResidualMm"].get<double>();
    }
    if (fineAligner.contains("legacyParticleReferenceMaxPoseUpdateTranslationMm") &&
        fineAligner["legacyParticleReferenceMaxPoseUpdateTranslationMm"].is_number()) {
        options.legacyParticleReferenceMaxPoseUpdateTranslationMm =
            fineAligner["legacyParticleReferenceMaxPoseUpdateTranslationMm"].get<double>();
    }
    if (fineAligner.contains("legacyParticleReferenceMaxPoseUpdateRotationRad") &&
        fineAligner["legacyParticleReferenceMaxPoseUpdateRotationRad"].is_number()) {
        options.legacyParticleReferenceMaxPoseUpdateRotationRad =
            fineAligner["legacyParticleReferenceMaxPoseUpdateRotationRad"].get<double>();
    }
    if (fineAligner.contains("enablePclGicp") &&
        fineAligner["enablePclGicp"].is_boolean()) {
        options.enablePclGicp = fineAligner["enablePclGicp"].get<bool>();
    }
    if (fineAligner.contains("adoptPclGicp") &&
        fineAligner["adoptPclGicp"].is_boolean()) {
        options.adoptPclGicp = fineAligner["adoptPclGicp"].get<bool>();
    }
    if (fineAligner.contains("pclGicpRequireGroundedReference") &&
        fineAligner["pclGicpRequireGroundedReference"].is_boolean()) {
        options.pclGicpRequireGroundedReference =
            fineAligner["pclGicpRequireGroundedReference"].get<bool>();
    }
    if (fineAligner.contains("adoptPclGicpOnLargeInternalUpdate") &&
        fineAligner["adoptPclGicpOnLargeInternalUpdate"].is_boolean()) {
        options.adoptPclGicpOnLargeInternalUpdate =
            fineAligner["adoptPclGicpOnLargeInternalUpdate"].get<bool>();
    }
    if (fineAligner.contains("adoptPclGicpRecovery") &&
        fineAligner["adoptPclGicpRecovery"].is_boolean()) {
        options.adoptPclGicpRecovery =
            fineAligner["adoptPclGicpRecovery"].get<bool>();
    }
    if (fineAligner.contains("adoptGroundedLargeUpdateRecovery") &&
        fineAligner["adoptGroundedLargeUpdateRecovery"].is_boolean()) {
        options.adoptGroundedLargeUpdateRecovery =
            fineAligner["adoptGroundedLargeUpdateRecovery"].get<bool>();
    }
    if (fineAligner.contains("pclGicpRecoveryMaxResidualMm") &&
        fineAligner["pclGicpRecoveryMaxResidualMm"].is_number()) {
        options.pclGicpRecoveryMaxResidualMm =
            fineAligner["pclGicpRecoveryMaxResidualMm"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMinOverlap") &&
        fineAligner["pclGicpRecoveryMinOverlap"].is_number()) {
        options.pclGicpRecoveryMinOverlap =
            fineAligner["pclGicpRecoveryMinOverlap"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMinCorrespondences") &&
        fineAligner["pclGicpRecoveryMinCorrespondences"].is_number_integer()) {
        options.pclGicpRecoveryMinCorrespondences =
            std::max(fineAligner["pclGicpRecoveryMinCorrespondences"].get<int>(), 1);
    }
    if (fineAligner.contains("pclGicpRecoveryRequiredResidualRatio") &&
        fineAligner["pclGicpRecoveryRequiredResidualRatio"].is_number()) {
        options.pclGicpRecoveryRequiredResidualRatio =
            fineAligner["pclGicpRecoveryRequiredResidualRatio"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMaxPoseUpdateTranslationMm") &&
        fineAligner["pclGicpRecoveryMaxPoseUpdateTranslationMm"].is_number()) {
        options.pclGicpRecoveryMaxPoseUpdateTranslationMm =
            fineAligner["pclGicpRecoveryMaxPoseUpdateTranslationMm"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMaxPoseUpdateRotationRad") &&
        fineAligner["pclGicpRecoveryMaxPoseUpdateRotationRad"].is_number()) {
        options.pclGicpRecoveryMaxPoseUpdateRotationRad =
            fineAligner["pclGicpRecoveryMaxPoseUpdateRotationRad"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm") &&
        fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm"].is_number()) {
        options.pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm =
            fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedTranslationMm"].get<double>();
    }
    if (fineAligner.contains("pclGicpRecoveryMaxStepFromLastAcceptedRotationRad") &&
        fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedRotationRad"].is_number()) {
        options.pclGicpRecoveryMaxStepFromLastAcceptedRotationRad =
            fineAligner["pclGicpRecoveryMaxStepFromLastAcceptedRotationRad"].get<double>();
    }

    return options;
}

struct TrackingV3RealtimeMeshOptions {
    bool enabled = true;
    int intervalAcceptedFrames = 5;
    int minIntegratedFrames = 1;
    int snapshotChunkId = 0;
};

TrackingV3RealtimeMeshOptions LoadTrackingV3RealtimeMeshOptions(
    const std::string& jsonConfig)
{
    TrackingV3RealtimeMeshOptions options;
    if (jsonConfig.empty()) {
        return options;
    }

    const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
    if (root.is_discarded() || !root.contains("trackingV3") ||
        !root["trackingV3"].is_object()) {
        return options;
    }

    const auto& trackingV3 = root["trackingV3"];
    if (!trackingV3.contains("slamInterfaceRealtimeMesh") ||
        !trackingV3["slamInterfaceRealtimeMesh"].is_object()) {
        return options;
    }

    const auto& realtimeMesh = trackingV3["slamInterfaceRealtimeMesh"];
    if (realtimeMesh.contains("enabled") &&
        realtimeMesh["enabled"].is_boolean()) {
        options.enabled = realtimeMesh["enabled"].get<bool>();
    }
    if (realtimeMesh.contains("intervalAcceptedFrames") &&
        realtimeMesh["intervalAcceptedFrames"].is_number_integer()) {
        options.intervalAcceptedFrames = std::max(
            realtimeMesh["intervalAcceptedFrames"].get<int>(), 1);
    }
    if (realtimeMesh.contains("minIntegratedFrames") &&
        realtimeMesh["minIntegratedFrames"].is_number_integer()) {
        options.minIntegratedFrames = std::max(
            realtimeMesh["minIntegratedFrames"].get<int>(), 1);
    }
    if (realtimeMesh.contains("snapshotChunkId") &&
        realtimeMesh["snapshotChunkId"].is_number_integer()) {
        options.snapshotChunkId = realtimeMesh["snapshotChunkId"].get<int>();
    }
    return options;
}

struct TrackingV3OwnedFrame {
    cv::Mat depth;
    cv::Mat normal;
    cv::Mat color;
    cv::Mat mask;
    std::vector<unsigned char> validity;
    std::vector<unsigned char> colorsRgb;
    aidite::slam::tracking_v3::SurfaceFrame surfaceFrame;
};

bool IsValidXyz(const cv::Vec3f& xyz)
{
    return std::isfinite(xyz[0]) && std::isfinite(xyz[1]) &&
        std::isfinite(xyz[2]) && xyz[2] > 0.0f;
}

bool BuildTrackingV3Frame(TrackingV3OwnedFrame& frame,
    cv::Mat& imgDepth,
    cv::Mat& imgColor,
    cv::Mat& imgNorm,
    cv::Mat& imgMask,
    int id,
    const CommonParameter& common,
    const aidite::slam::tracking_v3::SurfaceFrameIslandFilterOptions& islandOptions)
{
    using namespace aidite::slam::tracking_v3;

    if (imgDepth.empty() || imgColor.empty() || imgNorm.empty()) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=empty_input", id);
        return false;
    }
    if (imgDepth.type() != CV_32FC3 || imgNorm.type() != CV_32FC3 ||
        imgColor.type() != CV_8UC3) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=unsupported_mat_type depthType={} normalType={} colorType={}",
            id, imgDepth.type(), imgNorm.type(), imgColor.type());
        return false;
    }
    if (imgDepth.rows != imgNorm.rows || imgDepth.cols != imgNorm.cols ||
        imgDepth.rows != imgColor.rows || imgDepth.cols != imgColor.cols) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=extent_mismatch", id);
        return false;
    }

    frame.depth = imgDepth.clone();
    frame.normal = imgNorm.clone();
    frame.color = imgColor.clone();
    if (!imgMask.empty() && imgMask.type() == CV_8UC1 &&
        imgMask.rows == imgDepth.rows && imgMask.cols == imgDepth.cols) {
        frame.mask = imgMask.clone();
    }

    const int rows = frame.depth.rows;
    const int cols = frame.depth.cols;
    const std::size_t pixelCount =
        static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
    frame.validity.assign(pixelCount, 0);
    frame.colorsRgb.assign(pixelCount * 3U, 0);

    std::size_t rawValidCount = 0;
    for (int v = 0; v < rows; ++v) {
        const auto* depthRow = frame.depth.ptr<cv::Vec3f>(v);
        const auto* colorRow = frame.color.ptr<cv::Vec3b>(v);
        auto* validRow = frame.validity.data() +
            static_cast<std::size_t>(v) * static_cast<std::size_t>(cols);
        auto* rgbRow = frame.colorsRgb.data() +
            static_cast<std::size_t>(v) * static_cast<std::size_t>(cols) * 3U;
        for (int u = 0; u < cols; ++u) {
            validRow[u] = IsValidXyz(depthRow[u]) ? 1U : 0U;
            if (validRow[u] != 0U) {
                ++rawValidCount;
            }
            const cv::Vec3b& bgr = colorRow[u];
            const std::size_t base = static_cast<std::size_t>(u) * 3U;
            rgbRow[base] = bgr[2];
            rgbRow[base + 1U] = bgr[1];
            rgbRow[base + 2U] = bgr[0];
        }
    }

    SurfaceFrameIslandFilterInput islandInput;
    islandInput.positions = reinterpret_cast<const float*>(frame.depth.ptr<cv::Vec3f>(0));
    islandInput.width = cols;
    islandInput.height = rows;
    islandInput.positionChannels = 3;
    islandInput.validity = frame.validity.data();
    islandInput.validityChannels = 1;
    islandInput.options = islandOptions;
    const auto islandResult = filterSurfaceFrameIslands(islandInput);
    if (!islandResult) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=island_filter_failed code={} detail={}",
            id, static_cast<int>(islandResult.code), islandResult.error.reason);
        return false;
    }

    const SurfaceCameraModel cameraModel = CameraModelFromCommon(common);
    SurfaceFrameDescriptor descriptor;
    descriptor.frameId = id;
    descriptor.timestampNs = static_cast<int64_t>(id) * static_cast<int64_t>(1000000);
    descriptor.extent.width = cols;
    descriptor.extent.height = rows;
    descriptor.extent.packedCount = rows * cols;
    descriptor.camera = cameraModel;
    descriptor.residency = FrameResidency::HostOnly;
    descriptor.source.kind = SurfaceSourceKind::SurfaceTensor;
    descriptor.source.sourceFrame = frame.depth.data;
    descriptor.source.legacyFrame = frame.depth.data;
    descriptor.source.legacyPointImageFrame = nullptr;
    descriptor.source.ownerToken = &frame;

    SurfaceFrame surfaceFrame(descriptor);
    const auto image3 = SurfaceTensorShape::image(rows, cols, 3);
    const auto image1 = SurfaceTensorShape::image(rows, cols, 1);
    const bool tensorsAttached =
        surfaceFrame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Positions, SurfaceScalarType::Float32, image3,
            frame.depth.ptr<void>(0), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        surfaceFrame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Normals, SurfaceScalarType::Float32, image3,
            frame.normal.ptr<void>(0), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        surfaceFrame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Colors, SurfaceScalarType::UInt8, image3,
            frame.colorsRgb.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok &&
        surfaceFrame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Validity, SurfaceScalarType::UInt8, image1,
            frame.validity.data(), FrameResidency::HostOnly)) == TrackingStatusCode::Ok;
    if (!tensorsAttached) {
        LogWarn("TRACKING_V3_INTERFACE_FRAME_REJECT frameId={} reason=tensor_attach_failed", id);
        return false;
    }
    if (!frame.mask.empty()) {
        (void)surfaceFrame.storage().setTensor(SurfaceTensor::external(
            SurfaceAttributeKey::Labels, SurfaceScalarType::UInt8, image1,
            frame.mask.ptr<void>(0), FrameResidency::HostOnly));
    }

    frame.surfaceFrame = surfaceFrame;
    LogDebug("TRACKING_V3_INTERFACE_FRAME_BUILT frameId={} rawValid={} filteredValid={} removed={}",
        id, rawValidCount, islandResult.value.outputValidCount,
        islandResult.value.removedPointCount);
    return true;
}

Eigen::Vector3f TransformTrackingV3Point(const Eigen::Matrix4f& pose,
    const Eigen::Vector3f& point)
{
    const Eigen::Vector4f homogeneous(point.x(), point.y(), point.z(), 1.0F);
    return (pose * homogeneous).head<3>();
}

Eigen::Vector3f TransformTrackingV3Normal(const Eigen::Matrix3f& rotation,
    const Eigen::Vector3f& normal)
{
    Eigen::Vector3f transformed = rotation * normal;
    const float norm = transformed.norm();
    if (norm > 1.0e-6F &&
        std::isfinite(transformed.x()) &&
        std::isfinite(transformed.y()) &&
        std::isfinite(transformed.z())) {
        transformed /= norm;
        return transformed;
    }
    return Eigen::Vector3f(0.0F, 0.0F, 1.0F);
}

mastercontrol::ScanChunkMesh BuildTrackingV3RealtimeChunkMesh(
    const TrackingV3OwnedFrame& frame,
    const Eigen::Matrix4f& frameToMapPose,
    int chunkId,
    int sampleStride)
{
    mastercontrol::ScanChunkMesh chunkMesh;
    if (frame.depth.empty() || frame.normal.empty() || frame.color.empty()) {
        return chunkMesh;
    }

    const int rows = frame.depth.rows;
    const int cols = frame.depth.cols;
    if (rows <= 1 || cols <= 1) {
        return chunkMesh;
    }

    sampleStride = std::max(sampleStride, 1);
    const std::size_t pixelCount =
        static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
    if (frame.validity.size() < pixelCount ||
        frame.colorsRgb.size() < pixelCount * 3U) {
        return chunkMesh;
    }

    std::vector<int> indexMap(pixelCount, -1);
    mastercontrol::MeshData mesh;
    auto& vertices = std::get<0>(mesh);
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    auto& faces = std::get<3>(mesh);

    const std::size_t sampledCapacity =
        ((static_cast<std::size_t>(rows) + static_cast<std::size_t>(sampleStride) - 1U) /
            static_cast<std::size_t>(sampleStride)) *
        ((static_cast<std::size_t>(cols) + static_cast<std::size_t>(sampleStride) - 1U) /
            static_cast<std::size_t>(sampleStride));
    vertices.reserve(sampledCapacity);
    colors.reserve(sampledCapacity);
    normals.reserve(sampledCapacity);
    faces.reserve(sampledCapacity * 2U);

    const Eigen::Matrix3f rotation = frameToMapPose.block<3, 3>(0, 0);
    for (int v = 0; v < rows; v += sampleStride) {
        const auto* depthRow = frame.depth.ptr<cv::Vec3f>(v);
        const auto* normalRow = frame.normal.ptr<cv::Vec3f>(v);
        for (int u = 0; u < cols; u += sampleStride) {
            const std::size_t pixelIndex =
                static_cast<std::size_t>(v) * static_cast<std::size_t>(cols) +
                static_cast<std::size_t>(u);
            if (frame.validity[pixelIndex] == 0U || !IsValidXyz(depthRow[u])) {
                continue;
            }

            const Eigen::Vector3f sourcePoint(depthRow[u][0], depthRow[u][1], depthRow[u][2]);
            const Eigen::Vector3f mappedPoint =
                TransformTrackingV3Point(frameToMapPose, sourcePoint);
            if (!std::isfinite(mappedPoint.x()) ||
                !std::isfinite(mappedPoint.y()) ||
                !std::isfinite(mappedPoint.z())) {
                continue;
            }

            const int mappedIndex = static_cast<int>(vertices.size());
            indexMap[pixelIndex] = mappedIndex;
            vertices.push_back(mappedPoint);

            const std::size_t colorBase = pixelIndex * 3U;
            colors.emplace_back(frame.colorsRgb[colorBase] / 255.0F,
                frame.colorsRgb[colorBase + 1U] / 255.0F,
                frame.colorsRgb[colorBase + 2U] / 255.0F);

            const Eigen::Vector3f sourceNormal(
                normalRow[u][0], normalRow[u][1], normalRow[u][2]);
            normals.push_back(TransformTrackingV3Normal(rotation, sourceNormal));
        }
    }

    auto mappedIndexAt = [&](int v, int u) -> int {
        if (v < 0 || u < 0 || v >= rows || u >= cols) {
            return -1;
        }
        return indexMap[static_cast<std::size_t>(v) * static_cast<std::size_t>(cols) +
            static_cast<std::size_t>(u)];
    };

    for (int v = 0; v + sampleStride < rows; v += sampleStride) {
        for (int u = 0; u + sampleStride < cols; u += sampleStride) {
            const int i00 = mappedIndexAt(v, u);
            const int i10 = mappedIndexAt(v, u + sampleStride);
            const int i01 = mappedIndexAt(v + sampleStride, u);
            const int i11 = mappedIndexAt(v + sampleStride, u + sampleStride);

            if (i00 >= 0 && i10 >= 0 && i01 >= 0) {
                faces.emplace_back(i00, i10, i01);
            }
            if (i10 >= 0 && i11 >= 0 && i01 >= 0) {
                faces.emplace_back(i10, i11, i01);
            }
        }
    }

    if (!vertices.empty() && !faces.empty()) {
        chunkMesh.emplace(chunkId, std::move(mesh));
    }
    return chunkMesh;
}

namespace tracking_v3 = aidite::slam::tracking_v3;

void NormalizeTrackingV3MeshVectors(mastercontrol::MeshData& mesh)
{
    const auto vertexCount = std::get<0>(mesh).size();
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    if (colors.size() < vertexCount) {
        colors.resize(vertexCount, Eigen::Vector3f(0.72F, 0.72F, 0.72F));
    }
    if (normals.size() < vertexCount) {
        normals.resize(vertexCount, Eigen::Vector3f(0.0F, 0.0F, 1.0F));
    }
}

mastercontrol::MeshData BuildMeshDataFromTrackingV3Mesh(
    tracking_v3::SurfaceMapMeshResult mesh)
{
    mastercontrol::MeshData out;
    std::get<0>(out) = std::move(mesh.vertices);
    std::get<1>(out) = std::move(mesh.colors);
    std::get<2>(out) = std::move(mesh.normals);
    std::get<3>(out) = std::move(mesh.faces);
    NormalizeTrackingV3MeshVectors(out);
    return out;
}

mastercontrol::ScanChunkMesh BuildTrackingV3MeshSnapshotChunk(
    tracking_v3::SurfaceMapMeshResult mesh,
    int snapshotChunkId)
{
    mastercontrol::ScanChunkMesh chunks;
    if (mesh.vertices.empty() || mesh.faces.empty()) {
        return chunks;
    }
    chunks.emplace(snapshotChunkId,
        BuildMeshDataFromTrackingV3Mesh(std::move(mesh)));
    return chunks;
}

bool WriteTrackingV3MeshCache(const std::string& path,
    const mastercontrol::MeshData& mesh,
    const Eigen::Matrix4f& resumePose)
{
    const auto& vertices = std::get<0>(mesh);
    const auto& colors = std::get<1>(mesh);
    const auto& normals = std::get<2>(mesh);
    const auto& faces = std::get<3>(mesh);
    if (vertices.empty() || faces.empty()) {
        return false;
    }

    const std::filesystem::path filePath(path);
    if (filePath.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(filePath.parent_path(), ec);
    }

    std::ofstream out(path, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        return false;
    }

    out << "AIDITE_TRACKING_V3_MESH_CACHE 1\n";
    out << std::setprecision(9);
    out << "pose\n";
    for (int r = 0; r < 4; ++r) {
        out << resumePose(r, 0) << ' ' << resumePose(r, 1) << ' '
            << resumePose(r, 2) << ' ' << resumePose(r, 3) << '\n';
    }
    out << "counts " << vertices.size() << ' ' << colors.size() << ' '
        << normals.size() << ' ' << faces.size() << '\n';
    out << "vertices\n";
    for (const auto& v : vertices) {
        out << v.x() << ' ' << v.y() << ' ' << v.z() << '\n';
    }
    out << "colors\n";
    for (const auto& c : colors) {
        out << c.x() << ' ' << c.y() << ' ' << c.z() << '\n';
    }
    out << "normals\n";
    for (const auto& n : normals) {
        out << n.x() << ' ' << n.y() << ' ' << n.z() << '\n';
    }
    out << "faces\n";
    for (const auto& f : faces) {
        out << f.x() << ' ' << f.y() << ' ' << f.z() << '\n';
    }
    return out.good();
}

bool ReadTrackingV3MeshCache(const std::string& path,
    mastercontrol::MeshData& mesh,
    Eigen::Matrix4f& resumePose)
{
    std::get<0>(mesh).clear();
    std::get<1>(mesh).clear();
    std::get<2>(mesh).clear();
    std::get<3>(mesh).clear();
    resumePose = Eigen::Matrix4f::Identity();

    std::ifstream in(path);
    if (!in.is_open()) {
        return false;
    }

    std::string header;
    int version = 0;
    if (!(in >> header >> version) ||
        header != "AIDITE_TRACKING_V3_MESH_CACHE" ||
        version != 1) {
        return false;
    }

    std::string token;
    if (!(in >> token) || token != "pose") {
        return false;
    }
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!(in >> resumePose(r, c))) {
                return false;
            }
        }
    }

    std::size_t vertexCount = 0;
    std::size_t colorCount = 0;
    std::size_t normalCount = 0;
    std::size_t faceCount = 0;
    if (!(in >> token) || token != "counts" ||
        !(in >> vertexCount >> colorCount >> normalCount >> faceCount)) {
        return false;
    }

    auto& vertices = std::get<0>(mesh);
    auto& colors = std::get<1>(mesh);
    auto& normals = std::get<2>(mesh);
    auto& faces = std::get<3>(mesh);
    vertices.resize(vertexCount);
    colors.resize(colorCount);
    normals.resize(normalCount);
    faces.resize(faceCount);

    if (!(in >> token) || token != "vertices") {
        return false;
    }
    for (auto& v : vertices) {
        if (!(in >> v.x() >> v.y() >> v.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "colors") {
        return false;
    }
    for (auto& c : colors) {
        if (!(in >> c.x() >> c.y() >> c.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "normals") {
        return false;
    }
    for (auto& n : normals) {
        if (!(in >> n.x() >> n.y() >> n.z())) {
            return false;
        }
    }

    if (!(in >> token) || token != "faces") {
        return false;
    }
    for (auto& f : faces) {
        if (!(in >> f.x() >> f.y() >> f.z())) {
            return false;
        }
    }

    return in.good() || in.eof();
}

bool ShouldEmitTrackingV3RealtimeMeshSnapshot(
    std::size_t acceptedFrameCount,
    const TrackingV3RealtimeMeshOptions& options) noexcept
{
    if (!options.enabled || acceptedFrameCount == 0U) {
        return false;
    }
    if (acceptedFrameCount == 1U) {
        return true;
    }
    return acceptedFrameCount %
        static_cast<std::size_t>(options.intervalAcceptedFrames) == 0U;
}

struct SlamInterfaceTrackingV3Session {
    tracking_v3::TrackingFacade facade;
    tracking_v3::PointCloudSurfaceMap pointMap;
    tracking_v3::LegacyOctreeTsdfBackend legacyOctreeMap;
    tracking_v3::LegacyOctreeTsdfBackend trackingReferenceOctreeMap;
    tracking_v3::LegacyOctreeTsdfBackend nativeReferenceRecoveryOctreeMap;
    tracking_v3::TrackingFusionSurfaceMap surfaceMap;
    tracking_v3::TrackingReferenceSurfaceMapServiceOptions
        trackingReferenceServiceOptions;
    tracking_v3::TrackingReferenceSurfaceMapService trackingReferenceService;
    tracking_v3::TrackingReferenceRecoverySurfaceMap recoverySurfaceMap;
    tracking_v3::PassThroughPreprocessStage preprocessStage;
    tracking_v3::StaticFrameQualityEvaluator qualityEvaluator;
    tracking_v3::SurfaceMapReferenceProvider referenceProvider;
    tracking_v3::SequentialSurfacePoseProviderOptions poseProviderOptions;
    tracking_v3::SequentialSurfacePoseProvider poseProvider;
    tracking_v3::SequentialMotionPriorEstimator motionPrior;
    tracking_v3::HighestConfidencePoseInitializer poseInitializer;
    tracking_v3::PriorPoseFineAlignerOptions fineAlignerOptions;
    tracking_v3::LegacyRaycastParticleCoarseAlignerOptions coarseAlignerOptions;
    tracking_v3::LegacyRaycastParticleCoarseAligner coarseAligner;
    tracking_v3::PriorPoseFineAligner fineAligner;
    tracking_v3::SurfacePoseValidator poseValidator;
    tracking_v3::LegacyFeatureReLOCAdapterOptions relocAdapterOptions;
    tracking_v3::LegacyFeatureReLOCAdapter relocAdapter;
    tracking_v3::HistoryStateCommitStage stateCommit;
    tracking_v3::BasicTrackingPipeline pipeline;
    tracking_v3::ComputeContext context;
    tracking_v3::SurfaceFrameIslandFilterOptions islandFilterOptions;
    TrackingV3RealtimeMeshOptions realtimeMeshOptions;
    std::shared_ptr<TrackingV3OwnedFrame> retainedAcceptedFrame;
    mastercontrol::MeshData loadedMeshCache;
    Eigen::Matrix4f lastAcceptedPose = Eigen::Matrix4f::Identity();
    Eigen::Matrix4f loadedResumePose = Eigen::Matrix4f::Identity();
    bool hasLastAcceptedPose = false;
    bool hasLoadedMeshCache = false;
    bool hasLoadedResumePose = false;
    bool initialized = false;
    bool running = false;
    bool paused = false;
    std::size_t processedFrameCount = 0;
    std::size_t acceptedFrameCount = 0;
    std::size_t rejectedFrameCount = 0;

    SlamInterfaceTrackingV3Session(const CommonParameter& common,
        const std::string& jsonConfig)
        : legacyOctreeMap(MakeLegacyOctreeOptions(common, jsonConfig))
        , trackingReferenceOctreeMap(
            MakeTrackingReferenceOctreeOptions(common, jsonConfig))
        , nativeReferenceRecoveryOctreeMap(
            MakeTrackingReferenceOctreeOptions(common, jsonConfig))
        , surfaceMap(pointMap,
            legacyOctreeMap,
            trackingReferenceOctreeMap,
            LoadTrackingV3FusionEligibilityOptions(jsonConfig),
            MakeReferenceOptions(jsonConfig))
        , trackingReferenceServiceOptions(
            MakeTrackingReferenceServiceOptions(jsonConfig))
        , trackingReferenceService(pointMap,
                                   trackingReferenceOctreeMap,
                                   legacyOctreeMap,
                                   LoadTrackingV3FusionEligibilityOptions(jsonConfig),
                                   trackingReferenceServiceOptions,
                                   nullptr,
                                   &nativeReferenceRecoveryOctreeMap)
        , recoverySurfaceMap(trackingReferenceService)
        , referenceProvider(trackingReferenceService)
        , poseProviderOptions(MakePoseProviderOptions(jsonConfig))
        , poseProvider(poseProviderOptions)
        , motionPrior(poseProvider)
        , fineAlignerOptions(MakeFineAlignerOptions(jsonConfig))
        , coarseAlignerOptions(MakeCoarseAlignerOptions(fineAlignerOptions))
        , coarseAligner(coarseAlignerOptions)
        , fineAligner(fineAlignerOptions)
        , poseValidator(MakePoseValidatorOptions())
        , relocAdapterOptions(
            tracking_v3::makeLegacyFeatureReLOCAdapterOptions(
                coarseAlignerOptions,
                fineAlignerOptions))
        , relocAdapter(relocAdapterOptions)
        , stateCommit(facade.defaultComponents().history())
        , pipeline(preprocessStage,
            qualityEvaluator,
            referenceProvider,
            coarseAligner,
            motionPrior,
            poseInitializer,
            fineAligner,
            poseValidator,
            relocAdapter,
            stateCommit,
            facade.defaultComponents().metricsSink(),
            facade.defaultComponents().publisher(),
            facade.defaultComponents().scheduler(),
            nullptr,
            MakePipelineOptions(jsonConfig),
            &trackingReferenceService,
            &recoverySurfaceMap)
        , islandFilterOptions(MakeIslandFilterOptions(common))
        , realtimeMeshOptions(LoadTrackingV3RealtimeMeshOptions(jsonConfig))
    {
        context.requestedResidency = tracking_v3::FrameResidency::HostOnly;
        context.preferredBackend = tracking_v3::ComputeBackendKind::Cpu;
        context.allowCpuFallback = true;
        const auto& referenceOptions = surfaceMap.referenceOptions();
        LogInfo("TRACKING_V3_INTERFACE_REFERENCE_OPTIONS tsdfRaycastReferenceEnabled={} adoptTsdfRaycastReference={} allowTsdfRaycastReferenceRescue={} guideFrameReferenceEnabled={} adoptGuideFrameReference={} allowGuideFramePointMapRescue={} allowGuideFrameStaleRestartRecovery={} mapProjectiveReferenceEnabled={} adoptMapProjectiveReference={} allowMapProjectiveReferenceRescue={}",
            referenceOptions.tsdfRaycastReferenceEnabled,
            referenceOptions.adoptTsdfRaycastReference,
            referenceOptions.allowTsdfRaycastReferenceRescue,
            referenceOptions.guideFrameReferenceEnabled,
            referenceOptions.adoptGuideFrameReference,
            referenceOptions.allowGuideFramePointMapRescue,
            referenceOptions.allowGuideFrameStaleRestartRecovery,
            referenceOptions.mapProjectiveReferenceEnabled,
            referenceOptions.adoptMapProjectiveReference,
            referenceOptions.allowMapProjectiveReferenceRescue);
        LogInfo("TRACKING_V3_INTERFACE_POINT_MAP_OPTIONS retainedFrames={} retainedPoints={} indexPoints={} indexPointsPerVoxel={} voxelSizeMm={:.3f} updateFollowsFusionMap={} dedicatedTrackingReferenceTsdfMap={} trackingReferenceTsdfConsistencyFilter={} integrateRoutineCadenceTrackingReferenceMap={}",
            referenceOptions.maxPointMapRetainedFrames,
            referenceOptions.maxPointMapRetainedPoints,
            referenceOptions.maxPointMapSpatialIndexPoints,
            referenceOptions.maxPointMapSpatialIndexPointsPerVoxel,
            referenceOptions.pointMapSpatialIndexVoxelSizeMm,
            referenceOptions.pointMapUpdateFollowsFusionMap,
            referenceOptions.useDedicatedTrackingReferenceTsdfMap,
            referenceOptions.enableTrackingReferenceTsdfConsistencyFilter,
            referenceOptions.integrateRoutineCadenceTrackingReferenceMap);
        LogInfo("TRACKING_V3_INTERFACE_TRACKING_REFERENCE_GUIDE_REFRESH_OPTIONS suppressRoutineCadenceTrackingReferenceGuideRefresh={} suppressFinalFusionGuideRefreshWhenTrackingReferenceReady={}",
            referenceOptions.suppressRoutineCadenceTrackingReferenceGuideRefresh,
            referenceOptions.suppressFinalFusionGuideRefreshWhenTrackingReferenceReady);
        LogInfo("TRACKING_V3_INTERFACE_PIPELINE_OPTIONS preferTsdfRaycastReference={} retryRecoverableWithTsdfRaycastReference={} retryRecoverableWithLegacyIcpReference={} retryRecoverableWithParticlePrior={} retryParticlePriorBeforeReferenceRescue={} arbitrateAcceptedUngroundedReference={} diagnoseLegacyIcpReferenceForRelocTrigger={} triggerRelocOnSustainedLegacyIcpFailure={} boundFeatureRelocToLostRecoveryEpisode={} legacyIcpFailureRelocThreshold={} legacyIcpFailureRelocMinValidPoints={} dropAcceptedPoseOnRelocFailure={} deferPrimaryCoarseAlignment={} suppressLkWhenPrimaryCoarseAlignment={} enablePrimaryCoarseArbiter={} enableNativePrimaryInitializerArbiter={} nativePrimaryInitializerMaxConsecutiveBypassAccepted={} confirmAcceptedLowObservableLegacyIcpWithParticlePrior={} reuseRetainedFrameForMotionPriorNotify={} probeAcceptedLocalBasinWithCoarseAlignment={} probeLowObservableLegacyIcpWithCoarseAlignment={} enableLostRecoveryFastReject={} enableLostRecoveryLightweightReacquisition={} suppressLegacyIcpInLostRecoveryLightweightReacquisition={} prioritizePendingRecoveryConfirmation={} suppressAcceptedOrderedPrimaryPriorHypothesis={} suppressLegacyIcpInParticlePriorRetry={} suppressLegacyIcpInRescuePriorHypothesis={} suppressOrderedIcpInParticlePriorRetry={} suppressOrderedIcpInRescuePriorHypothesis={} lostRecoveryLightweightReacquisitionStride={} lostRecoveryLightweightReacquisitionMinSuppressedFrames={}",
            pipeline.options().preferTsdfRaycastReference,
            pipeline.options().retryRecoverableWithTsdfRaycastReference,
            pipeline.options().retryRecoverableWithLegacyIcpReference,
            pipeline.options().retryRecoverableWithParticlePrior,
            pipeline.options().retryParticlePriorBeforeReferenceRescue,
            pipeline.options().arbitrateAcceptedUngroundedReference,
            pipeline.options().diagnoseLegacyIcpReferenceForRelocTrigger,
            pipeline.options().triggerRelocOnSustainedLegacyIcpFailure,
            pipeline.options().boundFeatureRelocToLostRecoveryEpisode,
            pipeline.options().legacyIcpFailureRelocThreshold,
            pipeline.options().legacyIcpFailureRelocMinValidPoints,
            pipeline.options().dropAcceptedPoseOnRelocFailure,
            pipeline.options().deferPrimaryCoarseAlignment,
            pipeline.options().suppressLkWhenPrimaryCoarseAlignment,
            pipeline.options().enablePrimaryCoarseArbiter,
            pipeline.options().enableNativePrimaryInitializerArbiter,
            pipeline.options().nativePrimaryInitializerMaxConsecutiveBypassAccepted,
            pipeline.options().confirmAcceptedLowObservableLegacyIcpWithParticlePrior,
            pipeline.options().reuseRetainedFrameForMotionPriorNotify,
            pipeline.options().probeAcceptedLocalBasinWithCoarseAlignment,
            pipeline.options().probeLowObservableLegacyIcpWithCoarseAlignment,
            pipeline.options().enableLostRecoveryFastReject,
            pipeline.options().enableLostRecoveryLightweightReacquisition,
            pipeline.options().suppressLegacyIcpInLostRecoveryLightweightReacquisition,
            pipeline.options().prioritizePendingRecoveryConfirmation,
            pipeline.options().suppressAcceptedOrderedPrimaryPriorHypothesis,
            pipeline.options().suppressLegacyIcpInParticlePriorRetry,
            pipeline.options().suppressLegacyIcpInRescuePriorHypothesis,
            pipeline.options().suppressOrderedIcpInParticlePriorRetry,
            pipeline.options().suppressOrderedIcpInRescuePriorHypothesis,
            pipeline.options().lostRecoveryLightweightReacquisitionStride,
            pipeline.options().lostRecoveryLightweightReacquisitionMinSuppressedFrames);
        LogInfo("TRACKING_V3_INTERFACE_COARSE_ALIGNER_OPTIONS source=LegacyRaycastParticle pointSampleCount={} interDistanceMm={:.3f} interNum={} codeNum={} corrRatio={:.3f} corrDeleteRatio={:.3f} sampleX={} sampleY={} residualConfidenceScaleMm={:.3f}",
            coarseAlignerOptions.pointSampleCount,
            coarseAlignerOptions.interDistanceMm,
            coarseAlignerOptions.interNum,
            coarseAlignerOptions.codeNum,
            coarseAlignerOptions.corrRatio,
            coarseAlignerOptions.corrDeleteRatio,
            coarseAlignerOptions.sampleX,
            coarseAlignerOptions.sampleY,
            coarseAlignerOptions.residualConfidenceScaleMm);
        LogInfo("TRACKING_V3_INTERFACE_FINE_ALIGNER_OPTIONS enablePclGicp={} adoptPclGicp={} pclGicpRequireGroundedReference={} adoptPclGicpRecovery={} enableLegacyProjectiveGuideAlignment={} adoptLegacyProjectiveGuideAlignment={} legacyProjectiveMaxPoseUpdateMm={:.3f} legacyProjectiveMaxPoseUpdateRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedMm={:.3f} legacyProjectiveMaxStepFromLastAcceptedRad={:.6f} legacyProjectiveMaxStepFromLastAcceptedFrameGap={} enableLegacyIcpReferenceAlignment={} adoptLegacyIcpReferenceAlignment={} maxIterations={} maxSourcePoints={} maxCorrespondenceDistanceMm={:.3f} maxPoseUpdateMm={:.3f} maxPoseUpdateRad={:.6f} legacyParticleReferenceMaxResidualMm={:.3f} legacyParticleReferenceMaxPoseUpdateMm={:.3f} legacyParticleReferenceMaxPoseUpdateRad={:.6f}",
            fineAlignerOptions.enablePclGicp,
            fineAlignerOptions.adoptPclGicp,
            fineAlignerOptions.pclGicpRequireGroundedReference,
            fineAlignerOptions.adoptPclGicpRecovery,
            fineAlignerOptions.enableLegacyProjectiveGuideAlignment,
            fineAlignerOptions.adoptLegacyProjectiveGuideAlignment,
            fineAlignerOptions.legacyProjectiveMaxPoseUpdateTranslationMm,
            fineAlignerOptions.legacyProjectiveMaxPoseUpdateRotationRad,
            fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedTranslationMm,
            fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedRotationRad,
            fineAlignerOptions.legacyProjectiveMaxStepFromLastAcceptedFrameGap,
            fineAlignerOptions.enableLegacyIcpReferenceAlignment,
            fineAlignerOptions.adoptLegacyIcpReferenceAlignment,
            fineAlignerOptions.maxIterations,
            fineAlignerOptions.maxSourcePoints,
            fineAlignerOptions.maxCorrespondenceDistanceMm,
            fineAlignerOptions.maxPoseUpdateTranslationMm,
            fineAlignerOptions.maxPoseUpdateRotationRad,
            fineAlignerOptions.legacyParticleReferenceMaxResidualMm,
            fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateTranslationMm,
            fineAlignerOptions.legacyParticleReferenceMaxPoseUpdateRotationRad);
        LogInfo("TRACKING_V3_INTERFACE_MOTION_PRIOR_OPTIONS enableLegacyParticleFallback={} largeLkStepParticleFallbackThresholdMm={:.3f} enableTrackingOnlyPriorChain={} advanceTransientStateOnEstimate={} maxAcceptedStepTranslationMm={:.3f} maxAcceptedStepRotationRad={:.6f} forcedParticleRecoveryMaxStepTranslationMm={:.3f} forcedParticleRecoveryMaxStepRotationRad={:.6f} minCorrespondences={} legacyParticlePointSampleCount={}",
            poseProviderOptions.enableLegacyParticleFallback,
            poseProviderOptions.largeLkStepParticleFallbackThresholdMm,
            poseProviderOptions.enableTrackingOnlyPriorChain,
            poseProviderOptions.advanceTransientStateOnEstimate,
            poseProviderOptions.maxAcceptedStepTranslationMm,
            poseProviderOptions.maxAcceptedStepRotationRad,
            poseProviderOptions.forcedParticleRecoveryMaxStepTranslationMm,
            poseProviderOptions.forcedParticleRecoveryMaxStepRotationRad,
            poseProviderOptions.minCorrespondences,
            poseProviderOptions.legacyParticlePointSampleCount);
    }

    static tracking_v3::TrackingFusionReferenceOptions MakeReferenceOptions(
        const std::string& jsonConfig)
    {
        auto options = LoadTrackingV3ReferenceOptions(jsonConfig);
        ApplyTrackingV3FallbackPolicy(LoadTrackingV3FallbackPolicy(jsonConfig), options);
        return options;
    }

    static tracking_v3::TrackingReferenceSurfaceMapServiceOptions
    MakeTrackingReferenceServiceOptions(const std::string& jsonConfig)
    {
        const auto referenceOptions = MakeReferenceOptions(jsonConfig);
        tracking_v3::TrackingReferenceSurfaceMapServiceOptions options;
        options.pointMapUpdateFollowsTrackingMap =
            referenceOptions.pointMapUpdateFollowsFusionMap;
        options.updatePointMapInHotPath = false;
        options.allowPointMapReferenceFallback = false;
        options.updateFinalFusionInHotPath = false;
        options.preferTrackingMapForFinalMesh = true;
        return options;
    }

    static tracking_v3::LegacyOctreeTsdfBackendOptions MakeTrackingReferenceOctreeOptions(
        const CommonParameter& common,
        const std::string& jsonConfig)
    {
        auto options = MakeLegacyOctreeOptions(common, jsonConfig);
        const auto referenceOptions = MakeReferenceOptions(jsonConfig);
        options.enableFrameConsistencyFilter =
            referenceOptions.enableTrackingReferenceTsdfConsistencyFilter;
        options.enableRaycastReferenceMapQuality = false;
        return options;
    }

    static tracking_v3::SequentialSurfacePoseProviderOptions MakePoseProviderOptions(
        const std::string& jsonConfig)
    {
        auto options = LoadTrackingV3MotionPriorOptions(jsonConfig);
        ApplyTrackingV3FallbackPolicy(LoadTrackingV3FallbackPolicy(jsonConfig), options);
        ApplyTrackingV3MotionPriorExplicitOverrides(jsonConfig, options);
        return options;
    }

    static tracking_v3::PriorPoseFineAlignerOptions MakeFineAlignerOptions(
        const std::string& jsonConfig)
    {
        auto options = LoadTrackingV3FineAlignerOptions(jsonConfig);
        ApplyTrackingV3FallbackPolicy(LoadTrackingV3FallbackPolicy(jsonConfig), options);
        return options;
    }

    static tracking_v3::LegacyRaycastParticleCoarseAlignerOptions MakeCoarseAlignerOptions(
        const tracking_v3::PriorPoseFineAlignerOptions& fineAlignerOptions)
    {
        tracking_v3::LegacyRaycastParticleCoarseAlignerOptions options;
        options.pointSampleCount =
            fineAlignerOptions.legacyParticleReferencePointSampleCount;
        options.interDistanceMm =
            fineAlignerOptions.legacyParticleReferenceInterDistanceMm;
        options.interNum =
            fineAlignerOptions.legacyParticleReferenceInterNum;
        options.codeNum =
            fineAlignerOptions.legacyParticleReferenceCodeNum;
        options.corrRatio =
            fineAlignerOptions.legacyParticleReferenceCorrRatio;
        options.corrDeleteRatio =
            fineAlignerOptions.legacyParticleReferenceCorrDeleteRatio;
        options.sampleX =
            fineAlignerOptions.legacyParticleReferenceSampleX;
        options.sampleY =
            fineAlignerOptions.legacyParticleReferenceSampleY;
        options.residualConfidenceScaleMm =
            fineAlignerOptions.legacyParticleReferenceMaxResidualMm;
        return options;
    }

    static tracking_v3::BasicTrackingPipelineOptions MakePipelineOptions(
        const std::string& jsonConfig)
    {
        tracking_v3::BasicTrackingPipelineOptions options;
        ApplyTrackingV3FallbackPolicy(LoadTrackingV3FallbackPolicy(jsonConfig), options);
        const auto root = nlohmann::json::parse(jsonConfig, nullptr, false);
        if (!root.is_discarded() &&
            root.contains("trackingV3") &&
            root["trackingV3"].is_object() &&
            root["trackingV3"].contains("pipeline") &&
            root["trackingV3"]["pipeline"].is_object()) {
            const auto& pipeline = root["trackingV3"]["pipeline"];
            if (pipeline.contains("preferTsdfRaycastReference") &&
                pipeline["preferTsdfRaycastReference"].is_boolean()) {
                options.preferTsdfRaycastReference =
                    pipeline["preferTsdfRaycastReference"].get<bool>();
            }
            if (pipeline.contains("retryRecoverableWithTsdfRaycastReference") &&
                pipeline["retryRecoverableWithTsdfRaycastReference"].is_boolean()) {
                options.retryRecoverableWithTsdfRaycastReference =
                    pipeline["retryRecoverableWithTsdfRaycastReference"].get<bool>();
            }
            if (pipeline.contains("retryRecoverableWithLegacyIcpReference") &&
                pipeline["retryRecoverableWithLegacyIcpReference"].is_boolean()) {
                options.retryRecoverableWithLegacyIcpReference =
                    pipeline["retryRecoverableWithLegacyIcpReference"].get<bool>();
            }
            if (pipeline.contains("retryRecoverableWithParticlePrior") &&
                pipeline["retryRecoverableWithParticlePrior"].is_boolean()) {
                options.retryRecoverableWithParticlePrior =
                    pipeline["retryRecoverableWithParticlePrior"].get<bool>();
            }
            if (pipeline.contains("retryParticlePriorBeforeReferenceRescue") &&
                pipeline["retryParticlePriorBeforeReferenceRescue"].is_boolean()) {
                options.retryParticlePriorBeforeReferenceRescue =
                    pipeline["retryParticlePriorBeforeReferenceRescue"].get<bool>();
            }
            if (pipeline.contains("arbitrateAcceptedUngroundedReference") &&
                pipeline["arbitrateAcceptedUngroundedReference"].is_boolean()) {
                options.arbitrateAcceptedUngroundedReference =
                    pipeline["arbitrateAcceptedUngroundedReference"].get<bool>();
            }
            if (pipeline.contains("diagnoseLegacyIcpReferenceForRelocTrigger") &&
                pipeline["diagnoseLegacyIcpReferenceForRelocTrigger"].is_boolean()) {
                options.diagnoseLegacyIcpReferenceForRelocTrigger =
                    pipeline["diagnoseLegacyIcpReferenceForRelocTrigger"].get<bool>();
            }
            if (pipeline.contains("triggerRelocOnSustainedLegacyIcpFailure") &&
                pipeline["triggerRelocOnSustainedLegacyIcpFailure"].is_boolean()) {
                options.triggerRelocOnSustainedLegacyIcpFailure =
                    pipeline["triggerRelocOnSustainedLegacyIcpFailure"].get<bool>();
            }
            if (pipeline.contains("boundFeatureRelocToLostRecoveryEpisode") &&
                pipeline["boundFeatureRelocToLostRecoveryEpisode"].is_boolean()) {
                options.boundFeatureRelocToLostRecoveryEpisode =
                    pipeline["boundFeatureRelocToLostRecoveryEpisode"].get<bool>();
            }
            if (pipeline.contains("dropAcceptedPoseOnRelocFailure") &&
                pipeline["dropAcceptedPoseOnRelocFailure"].is_boolean()) {
                options.dropAcceptedPoseOnRelocFailure =
                    pipeline["dropAcceptedPoseOnRelocFailure"].get<bool>();
            }
            if (pipeline.contains("deferPrimaryCoarseAlignment") &&
                pipeline["deferPrimaryCoarseAlignment"].is_boolean()) {
                options.deferPrimaryCoarseAlignment =
                    pipeline["deferPrimaryCoarseAlignment"].get<bool>();
            }
            if (pipeline.contains("suppressLkWhenPrimaryCoarseAlignment") &&
                pipeline["suppressLkWhenPrimaryCoarseAlignment"].is_boolean()) {
                options.suppressLkWhenPrimaryCoarseAlignment =
                    pipeline["suppressLkWhenPrimaryCoarseAlignment"].get<bool>();
            }
            if (pipeline.contains("enablePrimaryCoarseArbiter") &&
                pipeline["enablePrimaryCoarseArbiter"].is_boolean()) {
                options.enablePrimaryCoarseArbiter =
                    pipeline["enablePrimaryCoarseArbiter"].get<bool>();
            }
            if (pipeline.contains("enableNativePrimaryInitializerArbiter") &&
                pipeline["enableNativePrimaryInitializerArbiter"].is_boolean()) {
                options.enableNativePrimaryInitializerArbiter =
                    pipeline["enableNativePrimaryInitializerArbiter"].get<bool>();
            }
            if (pipeline.contains("nativePrimaryInitializerMaxConsecutiveBypassAccepted") &&
                pipeline["nativePrimaryInitializerMaxConsecutiveBypassAccepted"].is_number_integer()) {
                options.nativePrimaryInitializerMaxConsecutiveBypassAccepted =
                    std::max(pipeline["nativePrimaryInitializerMaxConsecutiveBypassAccepted"].get<int>(), 0);
            }
            if (pipeline.contains("probeAcceptedLocalBasinWithCoarseAlignment") &&
                pipeline["probeAcceptedLocalBasinWithCoarseAlignment"].is_boolean()) {
                options.probeAcceptedLocalBasinWithCoarseAlignment =
                    pipeline["probeAcceptedLocalBasinWithCoarseAlignment"].get<bool>();
            }
            if (pipeline.contains("probeLowObservableLegacyIcpWithCoarseAlignment") &&
                pipeline["probeLowObservableLegacyIcpWithCoarseAlignment"].is_boolean()) {
                options.probeLowObservableLegacyIcpWithCoarseAlignment =
                    pipeline["probeLowObservableLegacyIcpWithCoarseAlignment"].get<bool>();
            }
            if (pipeline.contains("enableLostRecoveryFastReject") &&
                pipeline["enableLostRecoveryFastReject"].is_boolean()) {
                options.enableLostRecoveryFastReject =
                    pipeline["enableLostRecoveryFastReject"].get<bool>();
            }
            if (pipeline.contains("enableLostRecoveryLightweightReacquisition") &&
                pipeline["enableLostRecoveryLightweightReacquisition"].is_boolean()) {
                options.enableLostRecoveryLightweightReacquisition =
                    pipeline["enableLostRecoveryLightweightReacquisition"].get<bool>();
            }
            if (pipeline.contains("suppressLegacyIcpInLostRecoveryLightweightReacquisition") &&
                pipeline["suppressLegacyIcpInLostRecoveryLightweightReacquisition"].is_boolean()) {
                options.suppressLegacyIcpInLostRecoveryLightweightReacquisition =
                    pipeline["suppressLegacyIcpInLostRecoveryLightweightReacquisition"].get<bool>();
            }
            if (pipeline.contains("prioritizePendingRecoveryConfirmation") &&
                pipeline["prioritizePendingRecoveryConfirmation"].is_boolean()) {
                options.prioritizePendingRecoveryConfirmation =
                    pipeline["prioritizePendingRecoveryConfirmation"].get<bool>();
            }
            if (pipeline.contains("suppressAcceptedOrderedPrimaryPriorHypothesis") &&
                pipeline["suppressAcceptedOrderedPrimaryPriorHypothesis"].is_boolean()) {
                options.suppressAcceptedOrderedPrimaryPriorHypothesis =
                    pipeline["suppressAcceptedOrderedPrimaryPriorHypothesis"].get<bool>();
            }
            if (pipeline.contains("suppressLegacyIcpInParticlePriorRetry") &&
                pipeline["suppressLegacyIcpInParticlePriorRetry"].is_boolean()) {
                options.suppressLegacyIcpInParticlePriorRetry =
                    pipeline["suppressLegacyIcpInParticlePriorRetry"].get<bool>();
            }
            if (pipeline.contains("suppressLegacyIcpInRescuePriorHypothesis") &&
                pipeline["suppressLegacyIcpInRescuePriorHypothesis"].is_boolean()) {
                options.suppressLegacyIcpInRescuePriorHypothesis =
                    pipeline["suppressLegacyIcpInRescuePriorHypothesis"].get<bool>();
            }
            if (pipeline.contains("suppressOrderedIcpInParticlePriorRetry") &&
                pipeline["suppressOrderedIcpInParticlePriorRetry"].is_boolean()) {
                options.suppressOrderedIcpInParticlePriorRetry =
                    pipeline["suppressOrderedIcpInParticlePriorRetry"].get<bool>();
            }
            if (pipeline.contains("suppressOrderedIcpInRescuePriorHypothesis") &&
                pipeline["suppressOrderedIcpInRescuePriorHypothesis"].is_boolean()) {
                options.suppressOrderedIcpInRescuePriorHypothesis =
                    pipeline["suppressOrderedIcpInRescuePriorHypothesis"].get<bool>();
            }
            if (pipeline.contains("lostRecoveryLightweightReacquisitionStride") &&
                pipeline["lostRecoveryLightweightReacquisitionStride"].is_number_integer()) {
                options.lostRecoveryLightweightReacquisitionStride =
                    pipeline["lostRecoveryLightweightReacquisitionStride"].get<int>();
            }
            if (pipeline.contains("lostRecoveryLightweightReacquisitionMinSuppressedFrames") &&
                pipeline["lostRecoveryLightweightReacquisitionMinSuppressedFrames"].is_number_integer()) {
                options.lostRecoveryLightweightReacquisitionMinSuppressedFrames =
                    pipeline["lostRecoveryLightweightReacquisitionMinSuppressedFrames"].get<int>();
            }
            if (pipeline.contains("confirmAcceptedLowObservableLegacyIcpWithParticlePrior") &&
                pipeline["confirmAcceptedLowObservableLegacyIcpWithParticlePrior"].is_boolean()) {
                options.confirmAcceptedLowObservableLegacyIcpWithParticlePrior =
                    pipeline["confirmAcceptedLowObservableLegacyIcpWithParticlePrior"].get<bool>();
            }
            if (pipeline.contains("reuseRetainedFrameForMotionPriorNotify") &&
                pipeline["reuseRetainedFrameForMotionPriorNotify"].is_boolean()) {
                options.reuseRetainedFrameForMotionPriorNotify =
                    pipeline["reuseRetainedFrameForMotionPriorNotify"].get<bool>();
            }
            if (pipeline.contains("legacyIcpFailureRelocThreshold") &&
                pipeline["legacyIcpFailureRelocThreshold"].is_number_integer()) {
                options.legacyIcpFailureRelocThreshold =
                    std::max(pipeline["legacyIcpFailureRelocThreshold"].get<int>(), 0);
            }
            if (pipeline.contains("legacyIcpFailureRelocMinValidPoints") &&
                pipeline["legacyIcpFailureRelocMinValidPoints"].is_number_unsigned()) {
                options.legacyIcpFailureRelocMinValidPoints =
                    pipeline["legacyIcpFailureRelocMinValidPoints"].get<std::size_t>();
            }
        }
        return options;
    }

    static tracking_v3::SurfacePoseValidatorOptions MakePoseValidatorOptions()
    {
        tracking_v3::SurfacePoseValidatorOptions options;
        options.maxUngroundedReferenceStepFromLastAcceptedTranslationMm = 8.0;
        options.maxUngroundedReferenceStepFromLastAcceptedRotationRad = 0.5;
        options.minUngroundedReferenceStepFromLastAcceptedFrameGap = 8;
        options.maxStaleAcceptedPoseStepFromLastAcceptedTranslationMm = 8.0;
        options.maxStaleAcceptedPoseStepFromLastAcceptedRotationRad = 0.15;
        options.minStaleAcceptedPoseStepFromLastAcceptedFrameGap = 8;
        return options;
    }
};

struct SlamInterfaceV3State {
    bool enabled = false;
    std::string jsonConfig;
    std::unique_ptr<SlamInterfaceTrackingV3Session> session;
    std::mutex mutex;
};

std::mutex gSlamInterfaceV3StatesMutex;
std::unordered_map<SlamInterface*, std::shared_ptr<SlamInterfaceV3State>> gSlamInterfaceV3States;

std::shared_ptr<SlamInterfaceV3State> EnsureV3State(SlamInterface* instance)
{
    std::lock_guard<std::mutex> lock(gSlamInterfaceV3StatesMutex);
    auto& state = gSlamInterfaceV3States[instance];
    if (!state) {
        state = std::make_shared<SlamInterfaceV3State>();
    }
    return state;
}

std::shared_ptr<SlamInterfaceV3State> FindV3State(SlamInterface* instance)
{
    std::lock_guard<std::mutex> lock(gSlamInterfaceV3StatesMutex);
    const auto it = gSlamInterfaceV3States.find(instance);
    return it == gSlamInterfaceV3States.end() ? nullptr : it->second;
}

void RemoveV3State(SlamInterface* instance)
{
    std::lock_guard<std::mutex> lock(gSlamInterfaceV3StatesMutex);
    gSlamInterfaceV3States.erase(instance);
}

bool IsV3Enabled(SlamInterface* instance)
{
    const auto state = FindV3State(instance);
    return state && state->enabled;
}

SlamInterfaceTrackingV3Session* EnsureV3Session(
    const std::shared_ptr<SlamInterfaceV3State>& state,
    const CommonParameter& common)
{
    if (!state->session) {
        state->session = std::make_unique<SlamInterfaceTrackingV3Session>(
            common, state->jsonConfig);
        const auto& fusionOptions =
            state->session->surfaceMap.fusionEligibilityOptions();
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SessionConfig fusionMinValidPointCount={} fusionMinValidRatio={:.6f} fusionMinOverlap={:.3f} fusionMinCorrespondence={} realtimeMeshEnabled={} realtimeMeshInterval={} realtimeMeshMinFrames={}",
            fusionOptions.minValidPointCount,
            fusionOptions.minValidRatio,
            fusionOptions.minOverlap,
            fusionOptions.minCorrespondenceCount,
            state->session->realtimeMeshOptions.enabled,
            state->session->realtimeMeshOptions.intervalAcceptedFrames,
            state->session->realtimeMeshOptions.minIntegratedFrames);
    }
    return state->session.get();
}

} // namespace

SlamInterface::SlamInterface()
{
}

SlamInterface::~SlamInterface()
{
	Stop();
}

/*---------------------------------------
 * 初始化系统
 * @param jsonConfig: JSON格式的配置字符串，若为空则使用默认参数
 ---------------------------------------*/
bool SlamInterface::Init(const std::string& jsonConfig, bool print)
{
    auto v3State = EnsureV3State(this);
    {
        std::lock_guard<std::mutex> lock(v3State->mutex);
        v3State->enabled = IsTrackingV3SlamInterfaceEnabled(jsonConfig);
        v3State->jsonConfig = jsonConfig;
        v3State->session.reset();
    }

	// 1) 先用默认值初始化参数
	FusionParameter fusionPar;    fusionPar.set_default_parameter();
	TrackParameter trackPar;      trackPar.set_default_parameter();
	CommonParameter commonPar;    commonPar.set_default_parameter();
	RealtimeRegistPar regPar;
	DeleteIslandPar deletePar = { 0, 0, 0, false }; 

	// 2) 如果提供了JSON配置，从JSON字符串加载参数并覆盖默认值 (一次性加载所有参数)
	if (!jsonConfig.empty()) {
		std::string err;
		if (!LoadAlgParamsFromString(jsonConfig, fusionPar, trackPar, commonPar, regPar, deletePar, &err)) {
			// 继续使用默认参数
			LogError("SlamInterface Init: Failed to load params from JSON: " + err);
		}
	}

    ApplyPairStrategyConfig(regPar.opt.pairStrategy);

	// 3)组装 FusionParIScan
	FusionParIScan allPar(fusionPar, trackPar, commonPar, regPar, deletePar);

	if (print) {
		// 打印当前配置参数到控制台
		LogInfo("SlamInterface Init---> Current config parameters: ");
		commonPar.Print(std::cout);
		fusionPar.Print(std::cout);
		trackPar.Print(std::cout);
	}

    if (_commonParam) {
        delete _commonParam;
        _commonParam = nullptr;
    }

	// 保存 CommonParameter 供 InputFrameMat 使用
	_commonParam = new CommonParameter(commonPar);

    if (v3State->enabled) {
        _fusionMgr.reset();
        _addFrameWorker.reset();
        pSlamBuffer = nullptr;
        _isRunning = false;
        _resumePendingAfterLoad = false;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Init enabledByJson=true");
        LogInfo("SlamInterface---> Init success (TrackingV3 backend).");
        return true;
    }

	_fusionMgr = std::make_shared<FusionAlgoManagerTeeth>();

	// 4) 初始化算法
	if (!_fusionMgr->ini(&allPar)) {
		LogError("SlamInterface Init---> manager ini() failed");
		return false;
	}
	if (!_fusionMgr->is_algorithim_initialized()) {
		LogError("SlamInterface Init---> manager ini() failed");
		return false;
	}

	LogInfo("SlamInterface---> Init success.");

	return true;
}

/*---------------------------------------
 * 开始
 ---------------------------------------*/
bool SlamInterface::Start()
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !_commonParam) {
            LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed reason=not_initialized");
            return false;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        auto* session = EnsureV3Session(state, *_commonParam);
        if (!session->initialized ||
            session->facade.lifecycleState() == tracking_v3::ScanLifecycleState::Idle) {
            const auto initStatus = session->facade.init();
            if (initStatus != tracking_v3::TrackingStatusCode::Ok) {
                LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed initStatus={}",
                    static_cast<int>(initStatus));
                return false;
            }
            session->initialized = true;
        }
        const auto startStatus = session->facade.start();
        if (startStatus != tracking_v3::TrackingStatusCode::Ok) {
            LogError("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=failed startStatus={}",
                static_cast<int>(startStatus));
            return false;
        }
        session->running = true;
        session->paused = false;
        _isRunning = true;
        _resumePendingAfterLoad = false;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Start status=running processed={} accepted={} rejected={}",
            session->processedFrameCount, session->acceptedFrameCount, session->rejectedFrameCount);
        return true;
    }

	if (_resumePendingAfterLoad) {
		LogInfo("SlamInterface---> Start: resume pending after load, calling fusion_resume.");
		_fusionMgr->fusion_resume();
		pSlamBuffer = _fusionMgr->get_fusion_buffer();
		_isRunning = true;
		_resumePendingAfterLoad = false;
		return true;
	}

	// 如果已经在运行（即：处于启动或暂停状态），则执行恢复逻辑
	if (_isRunning) {
		LogInfo("SlamInterface---> Start called while running, resuming existing session.");
		_fusionMgr->fusion_resume();
		if (!pSlamBuffer) {
			pSlamBuffer = _fusionMgr->get_fusion_buffer();
		}
		return true;
	}

	// Register callbacks with _fusionMgr before starting
	// This allows callbacks set after Init() but before Start() to be properly registered
	_fusionMgr->set_chunk_mesh_call_back(_chunkColorMeshCallback);
	_fusionMgr->set_tracking_status_call_back(_trackingCallback);
	_fusionMgr->set_global_optimization_pointcloud_call_back(_globalOptimizationPointCloudCallback);
	_fusionMgr->set_global_optimization_framert_call_back(_globalOptimizationFrameRtCallback);


	_fusionMgr->fusion_start();
	// 获取融合缓冲区指针// 需要在 fusion_start 之后获取，因为 fusion_buffer 在 ini 过程中创建
	pSlamBuffer = _fusionMgr->get_fusion_buffer();
	
	_isRunning = true;
	LogInfo("SlamInterface---> Start: New scan session initiated.");
	return true;
}

/*---------------------------------------
 * 暂停
 ---------------------------------------*/
bool SlamInterface::Pause()
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !state->session) {
            return false;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        const auto status = state->session->facade.pause();
        if (status != tracking_v3::TrackingStatusCode::Ok) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Pause status=failed code={}",
                static_cast<int>(status));
            return false;
        }
        state->session->paused = true;
        state->session->running = false;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=Pause status=paused");
        return true;
    }

	_fusionMgr->fusion_pause();

	LogInfo("SlamInterface---> Pause.");
	return true;
}


bool SlamInterface::Finish(int timeout_ms)
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !state->session) {
            return false;
        }
        tracking_v3::TrackingStatusCode status = tracking_v3::TrackingStatusCode::InvalidInput;
        tracking_v3::PointCloudSurfaceMapSnapshot snapshot;
        std::size_t processed = 0;
        std::size_t accepted = 0;
        std::size_t rejected = 0;
        int mapFrames = 0;
        std::size_t mapVertices = 0;
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            status = state->session->facade.finish(timeout_ms);
            snapshot = state->session->pointMap.snapshot();
            processed = state->session->processedFrameCount;
            accepted = state->session->acceptedFrameCount;
            rejected = state->session->rejectedFrameCount;
            mapFrames = state->session->pointMap.integratedFrameCount();
            mapVertices = state->session->pointMap.vertexCount();
        }
        if (_globalOptimizationPointCloudCallback) {
            std::vector<Eigen::Vector3f> vertices = snapshot.vertices;
            std::vector<Eigen::Vector3f> normals = snapshot.normals;
            _globalOptimizationPointCloudCallback(vertices, normals);
        }
        LogInfo("TRACKING_V3_INTERFACE_SUMMARY stage=Finish status={} processed={} accepted={} rejected={} mapFrames={} mapVertices={}",
            static_cast<int>(status),
            processed,
            accepted,
            rejected,
            mapFrames,
            mapVertices);
        return status == tracking_v3::TrackingStatusCode::Ok;
    }

	if (!_fusionMgr) return false;
	bool ret = _fusionMgr->wait_for_processing(timeout_ms);
	if (ret) {
		LogInfo("SlamInterface---> Finish: Front pipeline drained.");
	}

	// 停止扫描后，仅在完全排空缓冲区的前提下（未超时），才执行一次最终收尾同步。
	// ContinuousRegistration 模式下，这里只负责消费 pending update；
	// TeethScanOptDirectImpl 模式下，显式全局优化仍由独立接口控制。
	if (_fusionMgr) {
		if (ret) {
			LogInfo("SlamInterface---> Finish: Triggering final optimization finalization...");
			_fusionMgr->finalize_pending_optimization_update();
			LogInfo("SlamInterface---> Finish: Final optimization finalization completed.");
		} else {
			LogWarn("SlamInterface---> Finish: Front pipeline drain timed out. Skipping final optimization finalization to avoid deadlock and preserve responsiveness.");
		}
	}

	return ret;
}

/*---------------------------------------
 * 停止
 ---------------------------------------*/
bool SlamInterface::Stop()
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (state) {
            std::lock_guard<std::mutex> lock(state->mutex);
            if (state->session) {
                const auto status = state->session->facade.stop();
                LogInfo("TRACKING_V3_INTERFACE_SUMMARY stage=Stop status={} processed={} accepted={} rejected={} mapFrames={} mapVertices={}",
                    static_cast<int>(status),
                    state->session->processedFrameCount,
                    state->session->acceptedFrameCount,
                    state->session->rejectedFrameCount,
                    state->session->pointMap.integratedFrameCount(),
                    state->session->pointMap.vertexCount());
                state->session->running = false;
                state->session->paused = false;
            }
        }
        _isRunning = false;
        _resumePendingAfterLoad = false;
        if (_commonParam) {
            delete _commonParam;
            _commonParam = nullptr;
        }
        RemoveV3State(this);
        LogInfo("SlamInterface---> Stop (TrackingV3 backend).");
        return true;
    }

	if (!_fusionMgr) return false;

	_fusionMgr->fusion_end();
	_fusionMgr->release();
	_isRunning = false;
	_resumePendingAfterLoad = false;

	// 清理 CommonParameter
	if (_commonParam) {
		delete _commonParam;
		_commonParam = nullptr;
	}

	LogInfo("SlamInterface---> Stop.");
    RemoveV3State(this);
	return true;
}

/*---------------------------------------
 * 触发全局优化
 ---------------------------------------*/
bool SlamInterface::GlobalOptimization()
{
    if (IsV3Enabled(this)) {
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=GlobalOptimization status=noop trackingOnly=true");
        return true;
    }

    if (!_fusionMgr) return false;

    return _fusionMgr->global_optimization();
}

bool SlamInterface::IsPaused()
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        return state && state->session && state->session->paused;
    }
    if (!_fusionMgr) return false;
    return !_fusionMgr->is_scan_running();
}

bool SlamInterface::RunFullFrameICPWhenPaused()
{
    return RunFullFrameICPWhenPaused(
        kDefaultFficpSimpleRate,
        kDefaultFficpMaxDistance,
        kDefaultFficpDeleteThr,
        kDefaultFficpAccurateMode,
        kDefaultFficpLeastNum);
}

bool SlamInterface::RunFullFrameICPWhenPaused(int simpleRate, double maxDistance, double deleteThr,
    bool accurateMode, int leastNum)
{
    (void)simpleRate;
    (void)maxDistance;
    (void)deleteThr;
    (void)accurateMode;
    (void)leastNum;
    return true;
}

/*---------------------------------------
 * 设置全局优化模式
 * @param useTeethScanOptDirectImpl: true=DirectImpl方法, false=标志位方法
 ---------------------------------------*/
void SlamInterface::SetOptimizationMode(bool useTeethScanOptDirectImpl)
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (state && state->session) {
            const auto mode = useTeethScanOptDirectImpl
                ? tracking_v3::OptimizationMode::Mode01
                : tracking_v3::OptimizationMode::Mode00;
            (void)state->session->facade.setOptimizationMode(mode);
        }
        return;
    }

    if (_fusionMgr) {
        _fusionMgr->set_optimization_mode(useTeethScanOptDirectImpl);
    }
}

void SlamInterface::SetTeethScanOptEngine(const std::string& engine)
{
    (void)engine;
}

void SlamInterface::ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
    double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
    ConfigureTeethScanOptDirectImpl(simpleRate, maxDistance, centerDiffThr,
        45.0, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
}

/*---------------------------------------
 * 配置 TeethScanOptDirectImpl 参数
 ---------------------------------------*/
void SlamInterface::ConfigureTeethScanOptDirectImpl(int simpleRate, double maxDistance, double centerDiffThr,
    double angleDiffThr, double adjMeanDisThr, double deleteThr, bool accurateMode, int leastNum, int adjPairNumThr)
{
    if (_fusionMgr) {
        _fusionMgr->configure_teeth_scan_opt_direct_impl(simpleRate, maxDistance, centerDiffThr,
            angleDiffThr, adjMeanDisThr, deleteThr, accurateMode, leastNum, adjPairNumThr);
    }
}

void SlamInterface::ConfigureFullFrameICP(int simpleRate, double maxDistance, double deleteThr,
    bool accurateMode, int leastNum)
{
    (void)simpleRate;
    (void)maxDistance;
    (void)deleteThr;
    (void)accurateMode;
    (void)leastNum;
}

/*---------------------------------------
 * 单独设置相机参数
 ---------------------------------------*/
void SlamInterface::SetCameraMatrix(cv::Mat& cameraparam) {
    if (!_commonParam) {
        LogWarn("SlamInterface---> SetCameraMatrix ignored before Init.");
        return;
    }
	CameraInParam camParam;
	camParam.set_param(cameraparam.at<double>(2, 3), cameraparam.at<double>(2, 3),  // fx = fy
		-cameraparam.at<double>(0, 3), -cameraparam.at<double>(1, 3));              // c_x'，// c_y'

	_commonParam->set_cameraInparam(camParam);
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (state) {
            std::lock_guard<std::mutex> lock(state->mutex);
            if (!state->session) {
                LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SetCameraMatrix status=stored fx={:.6f} fy={:.6f} cx={:.6f} cy={:.6f}",
                    camParam.get_fx(), camParam.get_fy(), camParam.get_cx(), camParam.get_cy());
            } else {
                LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SetCameraMatrix status=late_change_ignored_for_existing_session");
            }
        }
    }
	return;
}

/*---------------------------------------
 * 添加帧（帧ID：外部调用者赋值）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, cv::Mat& imgMask, int id)
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !_commonParam) {
            LogWarn("TRACKING_V3_INTERFACE_FRAME frameId={} status=rejected reason=not_initialized", id);
            return false;
        }

        const auto trackingCallback = _trackingCallback;
        const auto chunkColorMeshCallback = _chunkColorMeshCallback;
        bool accepted = false;
        bool invokeTrackingCallback = false;
        bool logFrameResult = false;
        int resultCode = static_cast<int>(tracking_v3::TrackingStatusCode::NotImplemented);
        int pipelineStatus = static_cast<int>(tracking_v3::TrackingStatusCode::NotImplemented);
        bool completed = false;
        int decisionReason = static_cast<int>(tracking_v3::TrackingRiskReason::None);
        int preRelocDecisionType =
            static_cast<int>(tracking_v3::TrackingDecisionType::Dropped);
        int preRelocDecisionReason =
            static_cast<int>(tracking_v3::TrackingRiskReason::None);
        int priorSource = static_cast<int>(tracking_v3::MotionPriorSource::None);
        int referenceSource = static_cast<int>(tracking_v3::ReferenceSource::None);
        double alignmentResidual = 0.0;
        double alignmentOverlap = 0.0;
        int alignmentCorrespondenceCount = 0;
        double poseUpdateTranslationMm = 0.0;
        double poseUpdateRotationRad = 0.0;
        double alignmentConfidence = 0.0;
        bool alignmentStable = false;
        bool alignmentLargeUpdateRecoveryUsed = false;
        bool legacyProjectiveUsed = false;
        bool legacyIcpUsed = false;
        bool legacyParticleReferenceUsed = false;
        bool pclGicpUsed = false;
        bool pclGicpRecoveryUsed = false;
        int pclGicpDecision = 0;
        bool legacyIcpRelocEligible = false;
        int legacyIcpFailureCount = 0;
        bool legacyIcpRelocTriggered = false;
        bool relocAttempted = false;
        bool relocAccepted = false;
        bool coarseAttempted = false;
        bool coarseUsed = false;
        int coarseSource = 0;
        double coarseResidual = 0.0;
        int coarseCorrespondenceCount = 0;
        int coarseReferenceSource = 0;
        int coarseReferenceFrameId = -1;
        double coarseInitialToRefinedMm = 0.0;
        double coarseInitialToRefinedRad = 0.0;
        int referenceValidCount = 0;
        double referenceOverlap = 0.0;
        bool referenceSupportsLargeUpdateRecovery = false;
        bool selectedFromGuideFrame = false;
        std::size_t frameValidPointCount = 0;
        double frameValidRatio = 0.0;
        int lastAcceptedFrameId = -1;
        int mapFrames = 0;
        std::size_t mapVertices = 0;
        Eigen::Matrix4f realtimePose = Eigen::Matrix4f::Identity();
        mastercontrol::ScanChunkMesh realtimeChunkMesh;
        bool realtimeMeshAttempted = false;
        int realtimeMeshStatus =
            static_cast<int>(tracking_v3::TrackingStatusCode::NotImplemented);
        int realtimeMeshIntegratedFrames = 0;
        std::size_t realtimeMeshVertices = 0;
        std::size_t realtimeMeshFaces = 0;

        {
            std::lock_guard<std::mutex> lock(state->mutex);
            auto* session = EnsureV3Session(state, *_commonParam);
            if (!session->running) {
                LogWarn("TRACKING_V3_INTERFACE_FRAME frameId={} status=rejected reason=not_running", id);
                return false;
            }

            auto ownedFrame = std::make_shared<TrackingV3OwnedFrame>();
            if (!BuildTrackingV3Frame(*ownedFrame, imgDepth, imgColor, imgNorm, imgMask,
                id, *_commonParam, session->islandFilterOptions)) {
                ++session->processedFrameCount;
                ++session->rejectedFrameCount;
                invokeTrackingCallback = true;
            } else {
                const auto frameResult = session->facade.processFrame(
                    ownedFrame->surfaceFrame, session->pipeline, session->context);
                accepted =
                    frameResult.value.decision.type == tracking_v3::TrackingDecisionType::Accepted &&
                    frameResult.value.decision.poseValid;

                ++session->processedFrameCount;
                if (accepted) {
                    ++session->acceptedFrameCount;
                    realtimePose = frameResult.value.decision.pose;
                    session->lastAcceptedPose = realtimePose;
                    session->hasLastAcceptedPose = true;
                    session->retainedAcceptedFrame = ownedFrame;
                    if (ShouldEmitTrackingV3RealtimeMeshSnapshot(
                        session->acceptedFrameCount,
                        session->realtimeMeshOptions)) {
                        realtimeMeshAttempted = true;
                        auto mesh =
                            session->trackingReferenceService.extractFinalMesh();
                        realtimeMeshStatus = static_cast<int>(mesh.code);
                        if (mesh) {
                            realtimeMeshIntegratedFrames =
                                mesh.value.integratedFrameCount;
                            realtimeMeshVertices = mesh.value.vertices.size();
                            realtimeMeshFaces = mesh.value.faces.size();
                            if (mesh.value.integratedFrameCount >=
                                session->realtimeMeshOptions.minIntegratedFrames) {
                                realtimeChunkMesh =
                                    BuildTrackingV3MeshSnapshotChunk(
                                        std::move(mesh.value),
                                        session->realtimeMeshOptions.snapshotChunkId);
                            }
                        }
                    }
                } else {
                    ++session->rejectedFrameCount;
                }

                invokeTrackingCallback = true;
                logFrameResult = true;
                resultCode = static_cast<int>(frameResult.code);
                pipelineStatus = static_cast<int>(frameResult.value.status);
                completed = frameResult.value.completed;
                decisionReason = static_cast<int>(frameResult.value.decision.reason);
                const auto& frameSummaries =
                    session->facade.defaultComponents().metricsSink().frameSummaries();
                if (!frameSummaries.empty()) {
                    const auto& summary = frameSummaries.back();
                    if (summary.frameId == id) {
                        preRelocDecisionType =
                            static_cast<int>(summary.preRelocDecisionType);
                        preRelocDecisionReason =
                            static_cast<int>(summary.preRelocDecisionReason);
                        priorSource = static_cast<int>(summary.priorSource);
                        referenceSource = static_cast<int>(summary.referenceSource);
                        alignmentResidual = summary.residual;
                        alignmentOverlap = summary.overlap;
                        alignmentCorrespondenceCount = summary.correspondenceCount;
                        poseUpdateTranslationMm =
                            summary.poseUpdateTranslationMm;
                        poseUpdateRotationRad =
                            summary.poseUpdateRotationRad;
                        alignmentConfidence = summary.alignmentConfidence;
                        alignmentStable = summary.alignmentStable;
                        alignmentLargeUpdateRecoveryUsed =
                            summary.alignmentLargeUpdateRecoveryUsed;
                        legacyProjectiveUsed = summary.legacyProjectiveUsed;
                        legacyIcpUsed = summary.legacyIcpUsed;
                        legacyParticleReferenceUsed =
                            summary.legacyParticleReferenceUsed;
                        pclGicpUsed = summary.pclGicpUsed;
                        pclGicpRecoveryUsed = summary.pclGicpRecoveryUsed;
                        pclGicpDecision = summary.pclGicpDecision;
                        legacyIcpRelocEligible = summary.legacyIcpRelocEligible;
                        legacyIcpFailureCount = summary.legacyIcpFailureCount;
                        legacyIcpRelocTriggered = summary.legacyIcpRelocTriggered;
                        relocAttempted = summary.relocAttempted;
                        relocAccepted = summary.relocAccepted;
                        coarseAttempted = summary.coarseAttempted;
                        coarseUsed = summary.coarseUsed;
                        coarseSource = static_cast<int>(summary.coarseSource);
                        coarseResidual = summary.coarseResidual;
                        coarseCorrespondenceCount =
                            summary.coarseCorrespondenceCount;
                        coarseReferenceSource =
                            static_cast<int>(summary.coarseReferenceSource);
                        coarseReferenceFrameId =
                            summary.coarseReferenceFrameId;
                        coarseInitialToRefinedMm =
                            summary.coarseInitialToRefinedMm;
                        coarseInitialToRefinedRad =
                            summary.coarseInitialToRefinedRad;
                        referenceValidCount = summary.referenceValidCount;
                        referenceOverlap = summary.referenceOverlap;
                        referenceSupportsLargeUpdateRecovery =
                            summary.referenceSupportsLargeUpdateRecovery;
                        selectedFromGuideFrame = summary.selectedFromGuideFrame;
                        frameValidPointCount = summary.frameValidPointCount;
                        frameValidRatio = summary.frameValidRatio;
                        lastAcceptedFrameId = summary.lastAcceptedFrameId;
                    }
                }
                mapFrames = session->pointMap.integratedFrameCount();
                mapVertices = session->pointMap.vertexCount();
            }
        }

        if (invokeTrackingCallback && trackingCallback) {
            trackingCallback(accepted);
        }

        if (logFrameResult) {
            LogInfo("TRACKING_V3_INTERFACE_FRAME frameId={} resultCode={} pipelineStatus={} completed={} accepted={} reason={} preType={} preReason={} residual={:.6f} overlap={:.6f} corr={} poseStepT={:.3f} poseStepR={:.6f} conf={:.3f} stable={} largeRec={} refValid={} refOverlap={:.6f} refLarge={} guide={} legacyProj={} legacyIcp={} legacyParticle={} gicp={} gicpRec={} gicpDecision={} legacyIcpRelocEligible={} legacyIcpFailureCount={} legacyIcpRelocTriggered={} relocAttempted={} relocAccepted={} coarseAttempted={} coarseUsed={} coarseSource={} coarseResidual={:.6f} coarseCorr={} coarseReferenceSource={} coarseReferenceFrameId={} coarseInitialToRefinedMm={:.6f} coarseInitialToRefinedRad={:.6f} validPoints={} validRatio={:.6f} lastAcceptedFrameId={} prior={} reference={} mapFrames={} mapVertices={}",
                id,
                resultCode,
                pipelineStatus,
                completed,
                accepted,
                decisionReason,
                preRelocDecisionType,
                preRelocDecisionReason,
                alignmentResidual,
                alignmentOverlap,
                alignmentCorrespondenceCount,
                poseUpdateTranslationMm,
                poseUpdateRotationRad,
                alignmentConfidence,
                alignmentStable,
                alignmentLargeUpdateRecoveryUsed,
                referenceValidCount,
                referenceOverlap,
                referenceSupportsLargeUpdateRecovery,
                selectedFromGuideFrame,
                legacyProjectiveUsed,
                legacyIcpUsed,
                legacyParticleReferenceUsed,
                pclGicpUsed,
                pclGicpRecoveryUsed,
                pclGicpDecision,
                legacyIcpRelocEligible,
                legacyIcpFailureCount,
                legacyIcpRelocTriggered,
                relocAttempted,
                relocAccepted,
                coarseAttempted,
                coarseUsed,
                coarseSource,
                coarseResidual,
                coarseCorrespondenceCount,
                coarseReferenceSource,
                coarseReferenceFrameId,
                coarseInitialToRefinedMm,
                coarseInitialToRefinedRad,
                frameValidPointCount,
                frameValidRatio,
                lastAcceptedFrameId,
                priorSource,
                referenceSource,
                mapFrames,
                mapVertices);
        }

        if (accepted && realtimeMeshAttempted && chunkColorMeshCallback) {
            if (!realtimeChunkMesh.empty()) {
                LogInfo("TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot frameId={} chunks={} vertices={} faces={} integratedFrames={}",
                    id,
                    realtimeChunkMesh.size(),
                    realtimeMeshVertices,
                    realtimeMeshFaces,
                    realtimeMeshIntegratedFrames);
                chunkColorMeshCallback(realtimeChunkMesh, realtimePose, id);
            } else {
                LogInfo("TRACKING_V3_INTERFACE_CHUNK_CALLBACK kind=tsdfMeshSnapshot frameId={} status=skipped extractStatus={} vertices={} faces={} integratedFrames={}",
                    id,
                    realtimeMeshStatus,
                    realtimeMeshVertices,
                    realtimeMeshFaces,
                    realtimeMeshIntegratedFrames);
            }
        }
        return true;
    }

	PointImage* ptImg = new PointImage();

	// 使用配置参数初始化 PointImage
	ptImg->ini(_commonParam->imageSize(0), _commonParam->imageSize(1));
	ptImg->setZero();
	ptImg->set_camPar(_commonParam->get_camPar());
	ptImg->set_leftupcoor(_commonParam->leftUpCoor);
	ptImg->set_sampleX(_commonParam->sampleRata);
	ptImg->set_sampleY(_commonParam->sampleRata);

	ptImg->enable_vFlag();
	ptImg->enable_vWeight();
	ptImg->enable_vNormal();
	ptImg->enable_vColor();

	//对应扫描帧ID
	ptImg->set_id(id);

	std::vector<Eigen::Vector3f>& vNrvs = ptImg->get_vNrvs();
	std::vector<float>& vWeights = ptImg->get_vWeights();

	const int rows = imgDepth.rows;
	const int cols = imgDepth.cols;

	const cv::Vec3f* pDepth = imgDepth.ptr<cv::Vec3f>(0);
	const cv::Vec3f* pNorm = imgNorm.ptr<cv::Vec3f>(0);
	const cv::Vec3b* pColor = imgColor.ptr<cv::Vec3b>(0);
	
	// Check if mask is valid and compatible
	bool hasMask = !imgMask.empty() && imgMask.rows == rows && imgMask.cols == cols && imgMask.type() == CV_8UC1;
	const uchar* pMask = hasMask ? imgMask.ptr<uchar>(0) : nullptr;

	for (int v = 0; v < rows; ++v)
	{
		for (int u = 0; u < cols; ++u)
		{
			const int m = v * cols + u;
			const cv::Vec3f& xyz = pDepth[m];

			// 提前跳过无效点，避免后续不必要的计算
			if (xyz[2] <= 0) {
				continue;
			}

			const cv::Vec3f& nxnynz = pNorm[m];
			ptImg->get_vCoord(m) = Eigen::Vector3f(xyz[0], xyz[1], xyz[2]);
			vNrvs[m] = Eigen::Vector3f(nxnynz[0], nxnynz[1], nxnynz[2]);
			vWeights[m] = 1.0f;

			Eigen::Vector3f color(pColor[m][2] / 255.0f, pColor[m][1] / 255.0f, pColor[m][0] / 255.0f);
			ptImg->set_vColor(m, color);

			// AI Flag Setting from Mask
			if (hasMask) {
				uchar maskVal = pMask[m];
				if (maskVal > 0) {
					// Assuming maskVal maps directly to AI Flag (1=Teeth, 2=Gum)
					ptImg->get_vFlag(m).set_ai_flag(maskVal);
				}
			}
		}
	}

	CloudWithWeight* pWCloud = new CloudWithWeight();
	pWCloud->enable_vWeight();
	pWCloud->set_vWeights(ptImg->get_vWeights());

	ptImg->delete_island(_commonParam->frameIslandRange, _commonParam->frameIslandDist, _commonParam->frameIslandThre);

	ReturnDataRebuildTeeth* pRebuildRetData = new ReturnDataRebuildTeeth();
	pRebuildRetData->set_picture_id(id);
	pRebuildRetData->set_current_frame(ptImg, pWCloud, id);

	FusionDataTeeth* pFusionData = new FusionDataTeeth();
	pFusionData->set_fusion_param(false, true, 300, 30);
	pFusionData->_frameId = id;

	std::shared_ptr<ScanData> pScanData = std::make_shared<ScanData>();
	pScanData->set_rebuild_return_data(pRebuildRetData);
	pScanData->set_fusion_data(pFusionData);
	pScanData->set_fusion_return_data(new ReturnDataFusionTeeth());

	if (pSlamBuffer) {
		// [Branch_1229:帧计数逻辑修改] 在放入缓冲区之前，增加待处理帧计数器
		FusionTrackWorker* worker = _fusionMgr->get_fusionTrackWorker_handle();
		if (worker) {
			worker->increment_pending_frames(id);
		}
		pSlamBuffer->put(pScanData);
	}

	// 旧版兼容回调
	if (_cloudCallback)
	{
		std::vector<Eigen::Vector3f> Coords, normals; //_zhou_1106 确定新版本要用的话再在前面声明并逐个赋值
		Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
		_cloudCallback(Coords, normals, pose);
	}

	return true;
}

/*---------------------------------------
 * 添加帧（兼容接口，无AI_Flag mask）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, int id)
{
	cv::Mat imgMask; // Empty mask
	return InputFrameMat(imgDepth, imgColor, imgNorm, imgMask, id);
}

/*---------------------------------------
 * 输出点云结果
 ---------------------------------------*/
 // 借鉴老版本接口结构
void SlamInterface::OutputPointClouds(std::vector<Eigen::Vector3f>& points,
	std::vector<Eigen::Vector3f>& normals,
	std::vector<Eigen::Vector3f>& colors,
	bool isMesh,
	bool isFront)
{
    if (IsV3Enabled(this)) {
        (void)isMesh;
        (void)isFront;
        const auto state = FindV3State(this);
        if (!state || !state->session) {
            return;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        const auto snapshot = state->session->pointMap.snapshot();
        points = snapshot.vertices;
        colors = snapshot.colors;
        normals = snapshot.normals;
        LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=pointCloud vertices={} normals={} colors={} mapFrames={}",
            points.size(), normals.size(), colors.size(), snapshot.integratedFrameCount);
        return;
    }

	if (!_fusionMgr) return;

	mastercontrol::MeshData meshData;
	// Retrieve fusion data (points, normals, colors)
	if (_fusionMgr->get_fusion_data(meshData, isMesh, isFront)) {
		points = std::get<0>(meshData);
		colors = std::get<1>(meshData);
		normals = std::get<2>(meshData);
	}

	return;
}

/*---------------------------------------
 * 保存 Mesh（简单保存点云为txt）
 ---------------------------------------*/
bool SlamInterface::SaveMesh(const std::string& path)
{
	std::vector<Eigen::Vector3f> pts, normals, colors;
	OutputPointClouds(pts, normals, colors);

	if (pts.empty())
		return false;

	std::ofstream out(path);
	if (!out.is_open()) return false;

	for (size_t i = 0; i < pts.size(); ++i)
	{
		Eigen::Vector3f p = pts[i];
		Eigen::Vector3f c = (i < colors.size()) ? colors[i] : Eigen::Vector3f(0.7f, 0.7f, 0.7f);
		out << p.x() << " " << p.y() << " " << p.z() << " "
			<< c.x() << " " << c.y() << " " << c.z() << "\n";
	}
	out.close();

	std::cout << "SlamInterface---> Mesh saved to " << path << std::endl;
	return true;
}

bool SlamInterface::SaveIncrementalMesh(const std::string& path)
{
    (void)path;
    return false;
}

bool SlamInterface::GetResumePose(Eigen::Matrix4f& pose)
{
    if (IsV3Enabled(this)) {
        pose = Eigen::Matrix4f::Identity();
        const auto state = FindV3State(this);
        if (!state || !state->session) {
            return false;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->session->hasLoadedResumePose) {
            pose = state->session->loadedResumePose;
            return true;
        }
        if (state->session->hasLastAcceptedPose) {
            pose = state->session->lastAcceptedPose;
            return true;
        }
        return false;
    }
	if (!_fusionMgr) return false;
	return _fusionMgr->get_resume_pose(pose);
}

/*---------------------------------------
 * 回调注册
 ---------------------------------------*/
void SlamInterface::SetPointCloudCallback(mastercontrol::PointCloudCallBackPtr cb)
{
	_cloudCallback = cb;
}

void SlamInterface::SetMeshCallback(mastercontrol::MarchingCubeMeshCallBack cb)
{
	_meshCallback = cb;
}

void SlamInterface::SetChunkMeshCallback(mastercontrol::MarchingCubeChunkMeshCallBack cb)
{
	_chunkMeshCallback = cb;
}

void SlamInterface::SetTrackingStatusCallback(mastercontrol::TrackingStatusCallBack cb)
{
	_trackingCallback = cb;
}

void SlamInterface::SetChunkColorMeshCallback(mastercontrol::MCChunkColorMeshCallBack cb)
{
	_chunkColorMeshCallback = cb;
}

void SlamInterface::SetGlobalOptimizationPointCloudCallback(mastercontrol::GlobalOptimizationPointCloudCallbackPtr cb)
{
	_globalOptimizationPointCloudCallback = cb;
}

void SlamInterface::SetGlobalOptimizationFrameRtCallback(mastercontrol::GlobalOptimizationFrameRtCallbackPtr cb)
{
	_globalOptimizationFrameRtCallback = cb;
}

/*---------------------------------------
 * 主动读取前台场或者后台场SLAM数据
 * outData:输出的数据  isMesh:网格或点云  isFront:前台场或者后台场
 ---------------------------------------*/
bool SlamInterface::GetFusionData(mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
    if (IsV3Enabled(this)) {
        (void)isFront;
        const auto state = FindV3State(this);
        std::get<0>(outData).clear();
        std::get<1>(outData).clear();
        std::get<2>(outData).clear();
        std::get<3>(outData).clear();
        if (!state || !state->session) {
            return false;
        }
        std::lock_guard<std::mutex> lock(state->mutex);
        if (isMesh) {
            if (state->session->hasLoadedMeshCache &&
                state->session->pointMap.integratedFrameCount() == 0 &&
                !std::get<0>(state->session->loadedMeshCache).empty() &&
                !std::get<3>(state->session->loadedMeshCache).empty()) {
                outData = state->session->loadedMeshCache;
                LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=loadedMeshCache vertices={} normals={} colors={} faces={}",
                    std::get<0>(outData).size(),
                    std::get<2>(outData).size(),
                    std::get<1>(outData).size(),
                    std::get<3>(outData).size());
                return true;
            }
            auto mesh =
                state->session->trackingReferenceService.extractFinalMesh();
            if (mesh && !mesh.value.vertices.empty() && !mesh.value.faces.empty()) {
                const int integratedFrames = mesh.value.integratedFrameCount;
                const std::size_t vertexCount = mesh.value.vertices.size();
                const std::size_t normalCount = mesh.value.normals.size();
                const std::size_t colorCount = mesh.value.colors.size();
                const std::size_t faceCount = mesh.value.faces.size();
                outData = BuildMeshDataFromTrackingV3Mesh(std::move(mesh.value));
                LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=mesh vertices={} normals={} colors={} faces={} integratedFrames={}",
                    vertexCount,
                    normalCount,
                    colorCount,
                    faceCount,
                    integratedFrames);
                return true;
            }
            const int extractStatus = static_cast<int>(mesh.code);
            const std::size_t vertexCount = mesh.value.vertices.size();
            const std::size_t faceCount = mesh.value.faces.size();
            LogWarn("TRACKING_V3_INTERFACE_OUTPUT kind=mesh status=fallback_point_map extractStatus={} vertices={} faces={} integratedFrames={}",
                extractStatus,
                vertexCount,
                faceCount,
                mesh.value.integratedFrameCount);
            if (state->session->hasLoadedMeshCache &&
                !std::get<0>(state->session->loadedMeshCache).empty() &&
                !std::get<3>(state->session->loadedMeshCache).empty()) {
                outData = state->session->loadedMeshCache;
                LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=loadedMeshCache vertices={} normals={} colors={} faces={}",
                    std::get<0>(outData).size(),
                    std::get<2>(outData).size(),
                    std::get<1>(outData).size(),
                    std::get<3>(outData).size());
                return true;
            }
        }

        const auto snapshot = state->session->pointMap.snapshot();
        std::get<0>(outData) = snapshot.vertices;
        std::get<1>(outData) = snapshot.colors;
        std::get<2>(outData) = snapshot.normals;
        LogInfo("TRACKING_V3_INTERFACE_OUTPUT kind=pointCloud vertices={} normals={} colors={} faces=0 mapFrames={}",
            std::get<0>(outData).size(),
            std::get<2>(outData).size(),
            std::get<1>(outData).size(),
            snapshot.integratedFrameCount);
        return true;
    }

	if (!_fusionMgr) return false;

	return _fusionMgr->get_fusion_data(outData, isMesh, isFront);
}

bool SlamInterface::GetIncrementalFusionData(mastercontrol::MeshData& outData, bool isMesh)
{
    (void)isMesh;
    std::get<0>(outData).clear();
    std::get<1>(outData).clear();
    std::get<2>(outData).clear();
    std::get<3>(outData).clear();
    return true;
}

bool SlamInterface::SaveTsdfVolume(const std::string& path)
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !state->session) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SaveTsdfVolume status=failed reason=no_session path={}", path);
            return false;
        }

        mastercontrol::MeshData meshData;
        Eigen::Matrix4f resumePose = Eigen::Matrix4f::Identity();
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            auto mesh =
                state->session->trackingReferenceService.extractFinalMesh();
            if (mesh && !mesh.value.vertices.empty() && !mesh.value.faces.empty()) {
                meshData = BuildMeshDataFromTrackingV3Mesh(std::move(mesh.value));
            } else if (state->session->hasLoadedMeshCache) {
                meshData = state->session->loadedMeshCache;
            }
            if (state->session->hasLastAcceptedPose) {
                resumePose = state->session->lastAcceptedPose;
            } else if (state->session->hasLoadedResumePose) {
                resumePose = state->session->loadedResumePose;
            }
        }

        const bool ok = WriteTrackingV3MeshCache(path, meshData, resumePose);
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=SaveTsdfVolume status={} path={} vertices={} faces={}",
            ok ? "saved_mesh_cache" : "failed",
            path,
            std::get<0>(meshData).size(),
            std::get<3>(meshData).size());
        return ok;
    }
	if (!_fusionMgr) return false;
	return _fusionMgr->save_tsdf_volume(path);
}

bool SlamInterface::LoadTsdfVolume(const std::string& path)
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (!state || !_commonParam) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=failed reason=not_initialized path={}", path);
            return false;
        }

        mastercontrol::MeshData meshData;
        Eigen::Matrix4f resumePose = Eigen::Matrix4f::Identity();
        if (!ReadTrackingV3MeshCache(path, meshData, resumePose)) {
            LogWarn("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=failed reason=read_mesh_cache path={}", path);
            return false;
        }
        NormalizeTrackingV3MeshVectors(meshData);

        {
            std::lock_guard<std::mutex> lock(state->mutex);
            auto* session = EnsureV3Session(state, *_commonParam);
            session->loadedMeshCache = std::move(meshData);
            session->loadedResumePose = resumePose;
            session->hasLoadedMeshCache = true;
            session->hasLoadedResumePose = true;
        }

        pSlamBuffer = nullptr;
        _isRunning = false;
        _resumePendingAfterLoad = true;
        LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=LoadTsdfVolume status=loaded_mesh_cache path={}", path);
        return true;
    }
	if (!_fusionMgr) return false;

	const bool loadOk = _fusionMgr->load_tsdf_volume(path);
	if (!loadOk) {
		return false;
	}

	pSlamBuffer = nullptr;
	_isRunning = false;
	_resumePendingAfterLoad = true;
	LogInfo("SlamInterface---> LoadTsdfVolume: loaded TSDF and marked resume pending for next Start.");
	return true;
}

bool SlamInterface::LoadTsdfVolume(const std::string& path, Eigen::Matrix4f& resumePose, bool& hasResumePose)
{
	hasResumePose = false;
	resumePose = Eigen::Matrix4f::Identity();

	if (!LoadTsdfVolume(path))
	{
		return false;
	}

	hasResumePose = GetResumePose(resumePose);
	if (hasResumePose)
	{
		LogInfo("SlamInterface---> LoadTsdfVolume(overload): resumePoseT=({:.3f},{:.3f},{:.3f})",
			resumePose(0, 3), resumePose(1, 3), resumePose(2, 3));
	}
	else
	{
		LogWarn("SlamInterface---> LoadTsdfVolume(overload): no resume pose available.");
	}

	return true;
}

bool SlamInterface::ClearTsdfVolume()
{
    if (IsV3Enabled(this)) {
        const auto state = FindV3State(this);
        if (state) {
            std::lock_guard<std::mutex> lock(state->mutex);
            if (state->session) {
                state->session.reset();
                LogInfo("SLAM_INTERFACE_TRACKING_BACKEND backend=TrackingV3 stage=ClearTsdfVolume status=session_reset");
            }
        }
        return true;
    }
	if (!_fusionMgr) return false;
	return _fusionMgr->clear_tsdf_volume();
}

bool SlamInterface::DeleteFusionData(const std::vector<Eigen::Vector3f>& vertices)
{
    (void)vertices;
    return true;
}

void SlamInterface::EnableSelectiveFusionMode(bool enable)
{
    (void)enable;
}

void SlamInterface::ClearDeletedRegions()
{
}

bool SlamInterface::IsSelectiveFusionMode()
{
    return false;
}
