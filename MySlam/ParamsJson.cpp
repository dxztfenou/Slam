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

static void apply_to(FusionParameter& p, const json& j) {
    try {
        if (j.contains("treeDepth")) p.treeDepth = j["treeDepth"].get<int>();
        if (j.contains("pointDis")) p.pointDis = static_cast<float>(j["pointDis"].get<double>());
        if (j.contains("fusionDataSize")) p.fusionDataSize = json_util::to_vec2i(j["fusionDataSize"], p.fusionDataSize);
        if (j.contains("currPointOffsetShow")) p.currPointOffsetShow = static_cast<float>(j["currPointOffsetShow"].get<double>());
        if (j.contains("viewBox")) p.viewBox = json_util::to_vec2f(j["viewBox"], p.viewBox);
        if (j.contains("fusionLimitNum")) p.fusionLimitNum = j["fusionLimitNum"].get<int>();
        if (j.contains("fusionLimitNumFeature")) p.fusionLimitNumFeature = j["fusionLimitNumFeature"].get<int>();
        if (j.contains("colorInvaildPoint")) p.colorInvaildPoint = json_util::to_vec3f(j["colorInvaildPoint"], p.colorInvaildPoint);
        if (j.contains("codeNumSet")) p.codeNumSet = j["codeNumSet"].get<int>();
        if (j.contains("colorImageRange")) p.colorImageRange = json_util::to_vec4i(j["colorImageRange"], p.colorImageRange);
        if (j.contains("colorImagePar")) p.colorImagePar = json_util::mat3d_or(j["colorImagePar"], p.colorImagePar);
        if (j.contains("tranLeftToColor")) p.tranLeftToColor = json_util::rigid_or(j, "tranLeftToColor", p.tranLeftToColor);
        if (j.contains("colorImageSize")) p.colorImageSize = json_util::to_vec2i(j["colorImageSize"], p.colorImageSize);
        if (j.contains("velocityThre")) p.velocityThre = static_cast<float>(j["velocityThre"].get<double>());
        if (j.contains("repeatFrameRate")) p.repeatFrameRate = static_cast<float>(j["repeatFrameRate"].get<double>());
        if (j.contains("fusionSampleRata")) p.fusionSampleRata = j["fusionSampleRata"].get<int>();
        if (j.contains("frequencyOfDeleteIsland")) p.frequencyOfDeleteIsland = j["frequencyOfDeleteIsland"].get<int>();
        if (j.contains("fusionRange")) p.fusionRange = j["fusionRange"].get<int>();
        if (j.contains("fusionGroupSizeLimit")) p.fusionGroupSizeLimit = j["fusionGroupSizeLimit"].get<int>();
        if (j.contains("FusionWithTexture")) p.FusionWithTexture = j["FusionWithTexture"].get<bool>();

        // nested color fusion param
        if (j.contains("colorFusionPar") && j["colorFusionPar"].is_object()) {
            const auto& cj = j["colorFusionPar"];
            if (cj.contains("moulageColor")) p.colorFusionPar.moulageColor = json_util::to_vec3f(cj["moulageColor"], p.colorFusionPar.moulageColor);
            if (cj.contains("texSampleRata")) p.colorFusionPar.texSampleRata = cj["texSampleRata"].get<int>();
            if (cj.contains("cam2texRT")) p.colorFusionPar.cam2texRT = json_util::rigid_or(cj, "cam2texRT", p.colorFusionPar.cam2texRT);
            if (cj.contains("texImgSize")) p.colorFusionPar.texImgSize = json_util::to_vec2i(cj["texImgSize"], p.colorFusionPar.texImgSize);
            if (cj.contains("texCamPar")) {
                CameraInParam tmp = json_util::cam_or(cj, "texCamPar", p.colorFusionPar.get_texcamPar());
                p.colorFusionPar.set_TexCameraInparam(tmp);
            }
        }
    } catch (...) {}
}

static void apply_to(TrackParameter& p, const json& j) {
    try {
        if (j.contains("icpIterNum")) p.icpIterNum = j["icpIterNum"].get<int>();
        if (j.contains("icpInterNumFixed")) p.icpInterNumFixed = j["icpInterNumFixed"].get<int>();
        if (j.contains("icpDis")) p.icpDis = json_util::to_vec2f(j["icpDis"], p.icpDis);
        if (j.contains("icpDisFeature")) p.icpDisFeature = json_util::to_vec2f(j["icpDisFeature"], p.icpDisFeature);
        if (j.contains("icpDisAvgThread")) p.icpDisAvgThread = static_cast<float>(j["icpDisAvgThread"].get<double>());
        if (j.contains("icpDisAvgThreadMax")) p.icpDisAvgThreadMax = static_cast<float>(j["icpDisAvgThreadMax"].get<double>());
        if (j.contains("icpDisAvgFeatureThread")) p.icpDisAvgFeatureThread = static_cast<float>(j["icpDisAvgFeatureThread"].get<double>());
        if (j.contains("icpRataRay")) p.icpRataRay = json_util::to_vec2f(j["icpRataRay"], p.icpRataRay);
        if (j.contains("icpRataRayMax")) p.icpRataRayMax = static_cast<float>(j["icpRataRayMax"].get<double>());
        if (j.contains("icpRataRayFeature")) p.icpRataRayFeature = json_util::to_vec2f(j["icpRataRayFeature"], p.icpRataRayFeature);
        if (j.contains("icpParticleSize")) p.icpParticleSize = static_cast<float>(j["icpParticleSize"].get<double>());
        if (j.contains("icpPoorDisRate")) p.icpPoorDisRate = static_cast<float>(j["icpPoorDisRate"].get<double>());
        if (j.contains("disUniform")) p.disUniform = static_cast<float>(j["disUniform"].get<double>());
        if (j.contains("particleTrackPtAfterSample")) p.particleTrackPtAfterSample = j["particleTrackPtAfterSample"].get<int>();
        if (j.contains("particleCubeDistribution")) p.particleCubeDistribution = json_util::to_vec3i(j["particleCubeDistribution"], p.particleCubeDistribution);
        if (j.contains("particleEllipsoid")) p.particleEllipsoid = j["particleEllipsoid"].get<bool>();
        if (j.contains("particleTrackCorrDelRate")) p.particleTrackCorrDelRate = static_cast<float>(j["particleTrackCorrDelRate"].get<double>());
        if (j.contains("planeRateForTrack")) p.planeRateForTrack = static_cast<float>(j["planeRateForTrack"].get<double>());
        if (j.contains("planeRateForFeatureAlign")) p.planeRateForFeatureAlign = static_cast<float>(j["planeRateForFeatureAlign"].get<double>());
        if (j.contains("use_cuda")) p.use_cuda = j["use_cuda"].get<bool>();
        if (j.contains("raycast_sample")) p.raycast_sample = j["raycast_sample"].get<bool>();
    } catch (...) {}
}

static void apply_to(CommonParameter& p, const json& j) {
    try {
        if (j.contains("imageSize")) p.imageSize = json_util::to_vec2i(j["imageSize"], p.imageSize);
        if (j.contains("colorImageSize")) p.colorImageSize = json_util::to_vec2i(j["colorImageSize"], p.colorImageSize);
        if (j.contains("sampleRata")) p.sampleRata = j["sampleRata"].get<int>();
        if (j.contains("rawPointDis")) p.rawPointDis = static_cast<float>(j["rawPointDis"].get<double>());
        if (j.contains("outputPath")) p.outputPath = j["outputPath"].get<std::string>();
        if (j.contains("edgePointWeight")) p.edgePointWeight = static_cast<float>(j["edgePointWeight"].get<double>());
        if (j.contains("cam2texRT")) p.cam2texRT = json_util::rigid_or(j, "cam2texRT", p.cam2texRT);
        if (j.contains("texSampleRata")) p.texSampleRata = j["texSampleRata"].get<int>();
  
        // InputFrame ²ÎÊý½âÎö
        if (j.contains("inputFrameSize")) p.inputFrameSize = json_util::to_vec2i(j["inputFrameSize"], p.inputFrameSize);
        if (j.contains("inputFrameCamPar")) {
            CameraInParam tmp = json_util::cam_or(j, "inputFrameCamPar", p.inputFrameCamPar);
            p.inputFrameCamPar = tmp;
        }
        if (j.contains("inputFrameLeftUpCoor")) p.inputFrameLeftUpCoor = json_util::to_vec2f(j["inputFrameLeftUpCoor"], p.inputFrameLeftUpCoor);
        if (j.contains("inputFrameSampleX")) p.inputFrameSampleX = j["inputFrameSampleX"].get<int>();
        if (j.contains("inputFrameSampleY")) p.inputFrameSampleY = j["inputFrameSampleY"].get<int>();
    } catch (...) {}
}

void from_json(const json& j, FusionParameter& p) { apply_to(p, j); }
void from_json(const json& j, TrackParameter& p) { apply_to(p, j); }
void from_json(const json& j, CommonParameter& p) { apply_to(p, j); }

bool LoadAlgParamsFromJson(
    const json& root,
    FusionParameter& fusionPar,
    TrackParameter& trackPar,
    CommonParameter& commonPar,
    std::string* errMsg) {
    try {
        if (root.contains("fusion") && root["fusion"].is_object()) fusionPar = root["fusion"].get<FusionParameter>();
        if (root.contains("track") && root["track"].is_object()) trackPar = root["track"].get<TrackParameter>();
        if (root.contains("common") && root["common"].is_object()) commonPar = root["common"].get<CommonParameter>();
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
    std::string* errMsg) {
    try {
        std::ifstream ifs(jsonPath);
        if (!ifs.is_open()) {
            if (errMsg) *errMsg = "open file failed";
            return false;
        }
        json root;
        ifs >> root;
        return LoadAlgParamsFromJson(root, fusionPar, trackPar, commonPar, errMsg);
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
    std::string* errMsg) {
    try {
        json root = json::parse(jsonText);
        return LoadAlgParamsFromJson(root, fusionPar, trackPar, commonPar, errMsg);
    } catch (const std::exception& e) {
        if (errMsg) *errMsg = e.what();
        return false;
    }
}
