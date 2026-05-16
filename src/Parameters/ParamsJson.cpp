#include "ParamsJson.h"
#include "json.hpp"
using nlohmann::json;
#include <fstream>

namespace json_util {

// Helper converters (array -> Eigen)
Eigen::Vector2i to_vec2i(const json& j, const Eigen::Vector2i& defVal) {
    if (!j.is_array() || j.size() !=2) return defVal;
    return Eigen::Vector2i(j[0].get<int>(), j[1].get<int>());
}

Eigen::Vector2f to_vec2f(const json& j, const Eigen::Vector2f& defVal) {
    if (!j.is_array() || j.size() !=2) return defVal;
    return Eigen::Vector2f(static_cast<float>(j[0].get<double>()), static_cast<float>(j[1].get<double>()));
}

Eigen::Vector3f to_vec3f(const json& j, const Eigen::Vector3f& defVal) {
    if (!j.is_array() || j.size() !=3) return defVal;
    return Eigen::Vector3f(
        static_cast<float>(j[0].get<double>()),
        static_cast<float>(j[1].get<double>()),
        static_cast<float>(j[2].get<double>())
    );
}

Eigen::Vector3d to_vec3d(const json& j, const Eigen::Vector3d& defVal) {
    if (!j.is_array() || j.size() !=3) return defVal;
    return Eigen::Vector3d(j[0].get<double>(), j[1].get<double>(), j[2].get<double>());
}

// Local helper for Vector3i
static Eigen::Vector3i to_vec3i(const json& j, const Eigen::Vector3i& defVal) {
    if (!j.is_array() || j.size() !=3) return defVal;
    try { return Eigen::Vector3i(j[0].get<int>(), j[1].get<int>(), j[2].get<int>()); }
    catch (...) { return defVal; }
}

Eigen::Vector4i to_vec4i(const json& j, const Eigen::Vector4i& defVal) {
    if (!j.is_array() || j.size() !=4) return defVal;
    return Eigen::Vector4i(j[0].get<int>(), j[1].get<int>(), j[2].get<int>(), j[3].get<int>());
}

Eigen::Matrix3d to_mat3d(const json& j, const Eigen::Matrix3d& defVal) {
    if (!j.is_array() || j.size() !=9) return defVal;
    Eigen::Matrix3d m;
    m.setIdentity();
    try {
        for (int r =0; r <3; ++r) {
            for (int c =0; c <3; ++c) {
                m(r, c) = j[r *3 + c].get<double>();
            }
        }
        return m;
    } catch (...) {
        return defVal;
    }
}

// Get-or helpers with key
Eigen::Vector2i vec2i_or(const json& j, const char* key, const Eigen::Vector2i& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end()) return defVal;
    return to_vec2i(*it, defVal);
}

Eigen::Vector2f vec2f_or(const json& j, const char* key, const Eigen::Vector2f& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end()) return defVal;
    return to_vec2f(*it, defVal);
}

Eigen::Vector3f vec3f_or(const json& j, const char* key, const Eigen::Vector3f& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end()) return defVal;
    return to_vec3f(*it, defVal);
}

Eigen::Vector3d vec3d_or(const json& j, const char* key, const Eigen::Vector3d& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end()) return defVal;
    return to_vec3d(*it, defVal);
}

Eigen::Vector4i vec4i_or(const json& j, const char* key, const Eigen::Vector4i& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end()) return defVal;
    return to_vec4i(*it, defVal);
}

Eigen::Matrix3d mat3d_or(const json& j, const Eigen::Matrix3d& defVal) {
    return to_mat3d(j, defVal);
}

RigidMatrix rigid_or(const json& j, const char* key, const RigidMatrix& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end() || !it->is_object()) return defVal;

    Eigen::Matrix3d r = defVal.get_rotation();
    Eigen::Vector3d t = defVal.get_translation();

    if (it->contains("rot")) r = mat3d_or((*it)["rot"], r);
    if (it->contains("trans")) t = to_vec3d((*it)["trans"], t);

    return RigidMatrix(r, t);
}

CameraInParam cam_or(const json& j, const char* key, const CameraInParam& defVal) {
    if (!j.is_object()) return defVal;
    auto it = j.find(key);
    if (it == j.end() || !it->is_object()) return defVal;

    CameraInParam c = defVal;
    try {
        double fx = get_or<double>(*it, "fx", defVal.get_fx());
        double fy = get_or<double>(*it, "fy", defVal.get_fy());
        double cx = get_or<double>(*it, "cx", defVal.get_cx());
        double cy = get_or<double>(*it, "cy", defVal.get_cy());
        c.set_param(fx, fy, cx, cy);
    } catch (...) {}
    return c;
}

} // namespace json_util

#include "Log.h" // Ensure Log.h is in include path

// [Helper] Safe parameter reading with type validation and error logging
template <typename T>
static void read_param(const json& j, const char* key, T& target) {
    if (!j.contains(key)) return; // Key missing: use default

    if (j[key].is_null()) return; // Null: use default

    try {
        target = j[key].get<T>();
    }
    catch (const std::exception& e) {
        // Log warning and keep default value
        LogWarn("Config Warning: Parameter '{}' exists but has invalid type/format. Using default value. Error: {}", key, e.what());
    }
}

// [Helper] Safe parameter reading with converter
template <typename T, typename Func>
static void read_param_convert(const json& j, const char* key, T& target, Func converter) {
    if (!j.contains(key)) return;
    if (j[key].is_null()) return;

    try {
        target = converter(j[key], target);
    }
    catch (const std::exception& e) {
         LogWarn("Config Warning: Parameter '{}' exists but has invalid type/format. Using default value. Error: {}", key, e.what());
    }
}

static void apply_to(FusionParameter& p, const json& j) {
    read_param(j, "treeDepth", p.treeDepth);
    read_param(j, "pointDis", p.pointDis);
    read_param_convert(j, "fusionDataSize", p.fusionDataSize, json_util::to_vec2i);
    read_param(j, "currPointOffsetShow", p.currPointOffsetShow);
    read_param_convert(j, "viewBox", p.viewBox, json_util::to_vec2f);
    read_param(j, "fusionLimitNum", p.fusionLimitNum);
    read_param(j, "fusionLimitNumFeature", p.fusionLimitNumFeature);
    read_param_convert(j, "colorInvaildPoint", p.colorInvaildPoint, json_util::to_vec3f);
    read_param(j, "codeNumSet", p.codeNumSet);
    read_param_convert(j, "colorImageRange", p.colorImageRange, json_util::to_vec4i);
    read_param_convert(j, "colorImagePar", p.colorImagePar, json_util::mat3d_or); // mat3d_or handles key internally? No, mat3d_or(j, def) reads j directly.
   
    
    if (j.contains("tranLeftToColor")) {
        try { p.tranLeftToColor = json_util::rigid_or(j, "tranLeftToColor", p.tranLeftToColor); } 
        catch (std::exception& e) { LogWarn("Config Warning: tranLeftToColor invalid. {}", e.what()); }
    }

    read_param_convert(j, "colorImageSize", p.colorImageSize, json_util::to_vec2i);
    read_param(j, "velocityThre", p.velocityThre);
    read_param(j, "repeatFrameRate", p.repeatFrameRate);
    read_param(j, "fusionSampleRata", p.fusionSampleRata);
    read_param(j, "frequencyOfDeleteIsland", p.frequencyOfDeleteIsland);
    read_param(j, "fusionRange", p.fusionRange);
    read_param(j, "fusionGroupSizeLimit", p.fusionGroupSizeLimit);
    read_param(j, "FusionWithTexture", p.FusionWithTexture);

    if (j.contains("colorFusionPar") && j["colorFusionPar"].is_object()) {
        const auto& cj = j["colorFusionPar"];
        read_param_convert(cj, "moulageColor", p.colorFusionPar.moulageColor, json_util::to_vec3f);
        read_param(cj, "texSampleRata", p.colorFusionPar.texSampleRata);
        
        if (cj.contains("cam2texRT")) {
             try { p.colorFusionPar.cam2texRT = json_util::rigid_or(cj, "cam2texRT", p.colorFusionPar.cam2texRT); }
             catch(std::exception& e) { LogWarn("Config Warning: colFusion cam2texRT invalid. {}", e.what()); }
        }

        read_param_convert(cj, "texImgSize", p.colorFusionPar.texImgSize, json_util::to_vec2i);

        if (cj.contains("texCamPar")) {
             try { 
                CameraInParam tmp = json_util::cam_or(cj, "texCamPar", p.colorFusionPar.get_texcamPar());
                p.colorFusionPar.set_TexCameraInparam(tmp);
             } catch(std::exception& e) { LogWarn("Config Warning: texCamPar invalid. {}", e.what()); }
        }
    }
}

static void apply_to(TrackParameter& p, const json& j) {
    read_param(j, "icpIterNum", p.icpIterNum);
    read_param(j, "icpInterNumFixed", p.icpInterNumFixed);
    read_param_convert(j, "icpDis", p.icpDis, json_util::to_vec2f);
    read_param_convert(j, "icpDisFeature", p.icpDisFeature, json_util::to_vec2f);
    read_param(j, "icpDisAvgThread", p.icpDisAvgThread);
    read_param(j, "icpDisAvgThreadMax", p.icpDisAvgThreadMax);
    read_param(j, "icpDisAvgFeatureThread", p.icpDisAvgFeatureThread);
    read_param_convert(j, "icpRataRay", p.icpRataRay, json_util::to_vec2f);
    read_param(j, "icpRataRayMax", p.icpRataRayMax);
    read_param_convert(j, "icpRataRayFeature", p.icpRataRayFeature, json_util::to_vec2f);
    read_param(j, "icpParticleSize", p.icpParticleSize);
    read_param(j, "icpPoorDisRate", p.icpPoorDisRate);
    read_param(j, "minTrackPointCount", p.minTrackPointCount);
    read_param(j, "disUniform", p.disUniform);
    read_param(j, "particleTrackPtAfterSample", p.particleTrackPtAfterSample);
    read_param_convert(j, "particleCubeDistribution", p.particleCubeDistribution, json_util::to_vec3i);
    read_param_convert(j, "particleDis", p.particleDis, json_util::to_vec3f);
    
    read_param(j, "particleEllipsoid", p.particleEllipsoid);
    read_param(j, "particleTrackCorrDelRate", p.particleTrackCorrDelRate);
    read_param(j, "particleTrackDiagnostics", p.particleTrackDiagnostics);
    read_param(j, "relocPrecheckMode", p.relocPrecheckMode);
    read_param(j, "relocSelectedDeltaMax", p.relocSelectedDeltaMax);
    read_param(j, "relocReferValidExtraMin", p.relocReferValidExtraMin);
    read_param(j, "relocTriggerFailOffset", p.relocTriggerFailOffset);
    read_param(j, "relocExternalTrialMode", p.relocExternalTrialMode);
read_param(j, "relocMultiCandidateEnable", p.relocMultiCandidateEnable);
    read_param(j, "relocMaxCandidates", p.relocMaxCandidates);
    read_param(j, "relocCandidateSparseScoreEnable", p.relocCandidateSparseScoreEnable);
    read_param(j, "relocCandidateSparseScoreStride", p.relocCandidateSparseScoreStride);
    read_param(j, "relocCandidateSparseScoreMinValid", p.relocCandidateSparseScoreMinValid);
    read_param(j, "relocCandidateSparseScoreFallbackFull", p.relocCandidateSparseScoreFallbackFull);
    read_param(j, "relocRaycastParallelEnable", p.relocRaycastParallelEnable);
    read_param(j, "planeRateForTrack", p.planeRateForTrack);
    read_param(j, "planerateforfeaturealign", p.planeRateForFeatureAlign);
    read_param(j, "use_cuda", p.use_cuda);
    read_param(j, "raycast_sample", p.raycast_sample);
    read_param(j, "consecutiveFailClearThreshold", p.consecutiveFailClearThreshold);
}

static void apply_to(CommonParameter& p, const json& j) {
    read_param_convert(j, "imageSize", p.imageSize, json_util::to_vec2i);
    read_param_convert(j, "colorImageSize", p.colorImageSize, json_util::to_vec2i);
    read_param(j, "sampleRata", p.sampleRata);
    read_param(j, "rawPointDis", p.rawPointDis);
    read_param(j, "outputPath", p.outputPath);
    read_param(j, "edgePointWeight", p.edgePointWeight);
    
    if (j.contains("cam2texRT")) {
         try { p.cam2texRT = json_util::rigid_or(j, "cam2texRT", p.cam2texRT); } 
         catch (std::exception& e) { LogWarn("Config Warning: cam2texRT invalid. {}", e.what()); }
    }

    read_param(j, "texSampleRata", p.texSampleRata);

    if (j.contains("camPar")) {
        try {
            CameraInParam tmp = json_util::cam_or(j, "camPar", p.get_camPar());
            p.set_cameraInparam(tmp);
        } catch(std::exception& e) { LogWarn("Config Warning: camPar invalid. {}", e.what()); }
    }

    read_param_convert(j, "leftUpCoor", p.leftUpCoor, json_util::to_vec2f);
    read_param(j, "frameIslandThre", p.frameIslandThre);
    read_param(j, "frameIslandRange", p.frameIslandRange);
    read_param(j, "frameIslandDist", p.frameIslandDist);
}

static void apply_to(DeleteIslandPar& p, const json& j) {
    read_param(j, "rayCastDeleteNoiseFreq", p.rayCastDeleteNoiseFreq);
    read_param(j, "showDataDeleteIslandFreq", p.showDataDeleteIslandFreq);
    read_param(j, "showDataDeleteIslandNumTH", p.showDataDeleteIslandNumTH);
    p.setFlag = true;
}

void from_json(const json& j, FusionParameter& p) { apply_to(p, j); }
void from_json(const json& j, TrackParameter& p) { apply_to(p, j); }
void from_json(const json& j, CommonParameter& p) { apply_to(p, j); }
void from_json(const json& j, DeleteIslandPar& p) { apply_to(p, j); }

bool LoadAlgParamsFromJson(
    const json& root,
    FusionParameter& fusionPar,
    TrackParameter& trackPar,
    CommonParameter& commonPar,
    RealtimeRegistPar& realTimePar,
    DeleteIslandPar& deletePar,
    std::string* errMsg) {
    try {
        if (root.contains("fusion") && root["fusion"].is_object()) fusionPar = root["fusion"].get<FusionParameter>();
        if (root.contains("track") && root["track"].is_object()) trackPar = root["track"].get<TrackParameter>();
        if (root.contains("common") && root["common"].is_object()) commonPar = root["common"].get<CommonParameter>();
        
        if (root.contains("realTimeReg") && root["realTimeReg"].is_object()) {
            realTimePar = root["realTimeReg"].get<RealtimeRegistPar>();
        }
        if (root.contains("deleteIsland") && root["deleteIsland"].is_object()) {
            deletePar = root["deleteIsland"].get<DeleteIslandPar>();
        }

        return true;
    } catch (const std::exception& e) {
        if (errMsg) *errMsg = e.what();
        return false;
    }
}

bool LoadAlgParamsFromFile(
    const std::filesystem::path& jsonPath,
    FusionParameter& fusionPar,
    TrackParameter& trackPar,
    CommonParameter& commonPar,
    RealtimeRegistPar& realTimePar,
    DeleteIslandPar& deletePar,
    std::string* errMsg) {
    try {
        std::ifstream ifs(jsonPath);
        if (!ifs.is_open()) {
            if (errMsg) *errMsg = "open file failed";
            return false;
        }
        json root;
        ifs >> root;
        return LoadAlgParamsFromJson(root, fusionPar, trackPar, commonPar, realTimePar, deletePar, errMsg);
    } catch (const std::exception& e) {
        if (errMsg) *errMsg = e.what();
        return false;
    }
}

bool LoadAlgParamsFromString(
    const std::string& jsonText,
    FusionParameter& fusionPar,
    TrackParameter& trackPar,
    CommonParameter& commonPar,
    RealtimeRegistPar& realTimePar,
    DeleteIslandPar& deletePar,
    std::string* errMsg) {
    try {
        json root = json::parse(jsonText);
        return LoadAlgParamsFromJson(root, fusionPar, trackPar, commonPar, realTimePar, deletePar, errMsg);
    } catch (const std::exception& e) {
        if (errMsg) *errMsg = e.what();
        return false;
    }
}



static void apply_to(ContinuousRegistrationOption& p, const json& j) {
    read_param(j, "combineDistance", p.combineDistance);
    read_param(j, "threadSafe", p.threadSafe);
    read_param(j, "simpleRate", p.simpleRate);
    read_param(j, "updateDis", p.updateDis);
    read_param(j, "leastUpdateThre", p.leastUpdateThre);
    read_param(j, "maxUpdateThre", p.maxUpdateThre);
    read_param(j, "isIntraoral", p.isIntraoral);
    read_param(j, "reduceShift", p.reduceShift);
    read_param(j, "useGInfo", p.useGInfo);
    read_param(j, "selectFirstIfFramesTooMuch", p.selectFirstIfFramesTooMuch);
    read_param(j, "switchFrameThreshold", p.switchFrameThreshold);
    read_param(j, "minSeedZThre", p.minSeedZThre);

    if (j.contains("grouping") && j["grouping"].is_object()) {
        const auto& g = j["grouping"];
        read_param(g, "adjPairNumThr", p.grouping.adjPairNumThr);
        read_param(g, "adjMeanDisThr", p.grouping.adjMeanDisThr);
        read_param(g, "centerDiffThr", p.grouping.centerDiffThr);
        read_param(g, "angleDiffThr", p.grouping.angleDiffThr);
        read_param(g, "maxDistance", p.grouping.maxDistance);
        read_param(g, "searchRadius", p.grouping.searchRadius);
    }
    if (j.contains("pairStrategy") && j["pairStrategy"].is_object()) {
        const auto& ps = j["pairStrategy"];
        p.pairStrategy.configured = true;
        read_param(ps, "preset", p.pairStrategy.preset);
        read_param(ps, "enableDistanceCap", p.pairStrategy.enableDistanceCap);
        read_param(ps, "distanceCap", p.pairStrategy.distanceCap);
        read_param(ps, "bandTopKPolicy", p.pairStrategy.bandTopKPolicy);
        read_param(ps, "enableGraphProtect", p.pairStrategy.enableGraphProtect);
        read_param(ps, "enableLongRangeReserve", p.pairStrategy.enableLongRangeReserve);
        read_param(ps, "longRangeThreshold", p.pairStrategy.longRangeThreshold);
        read_param(ps, "longRangePerGroup", p.pairStrategy.longRangePerGroup);
        read_param(ps, "qualityPolicy", p.pairStrategy.qualityPolicy);
        read_param(ps, "qualityMinGroupDegree", p.pairStrategy.qualityMinGroupDegree);
        read_param(ps, "runtimeQualityFilter", p.pairStrategy.runtimeQualityFilter);
        read_param(ps, "runtimeLowWeightRatio", p.pairStrategy.runtimeLowWeightRatio);
        read_param(ps, "runtimeHighErrRatio", p.pairStrategy.runtimeHighErrRatio);
        read_param(ps, "runtimeMinGroupDegree", p.pairStrategy.runtimeMinGroupDegree);
        read_param(ps, "runtimeMaxGroupPairs", p.pairStrategy.runtimeMaxGroupPairs);
        read_param(ps, "runtimeDownweightCoef", p.pairStrategy.runtimeDownweightCoef);
        read_param(ps, "runtimeMinEvidenceHits", p.pairStrategy.runtimeMinEvidenceHits);
        read_param(ps, "runtimeLongRangeProtectThreshold", p.pairStrategy.runtimeLongRangeProtectThreshold);
        read_param(ps, "runtimeLocalSupportThreshold", p.pairStrategy.runtimeLocalSupportThreshold);
    }
}

static void apply_to(RealtimeRegistPar& p, const json& j) {
    read_param(j, "bEnable", p.bEnable);
    read_param(j, "isApplayRealtimeReg", p.isApplayRealtimeReg);
    read_param(j, "precomputeFinderExtraDuringScan", p.precomputeFinderExtraDuringScan);
    apply_to(p.opt, j);

    // Nested parsing (legacy support)
    if (j.contains("option") && j["option"].is_object()) {
        apply_to(p.opt, j["option"]);
    }
}

void from_json(const json& j, ContinuousRegistrationOption& p) { apply_to(p, j); }
void from_json(const json& j, RealtimeRegistPar& p) { apply_to(p, j); }
