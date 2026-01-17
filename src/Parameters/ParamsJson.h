#pragma once
#include <string>
#include <filesystem>
#include <Eigen/Core>
#include "json.hpp"
#include "FusionParameter.h"
#include "TrackParameter.h"
#include "CommonParameter.h"
#include "CameraInParam.h"
#include "RigidMatrix.h"
#include "GlobalRegistration/GlobalRegistPar.h"
#include "DeleteIslandPar.h"

namespace json_util {

// 基础取值（存在则取并转换，不存在返回默认）
template <typename T>
inline T get_or(const nlohmann::json& j, const char* key, const T& defVal) {
 if (!j.is_object()) return defVal;
 auto it = j.find(key);
 if (it == j.end() || it->is_null()) return defVal;
 try { return it->get<T>(); } catch (...) { return defVal; }
}

// Only declare/define helpers when json.h is available
Eigen::Vector2i vec2i_or(const nlohmann::json& j, const char* key, const Eigen::Vector2i& defVal);
Eigen::Vector2f vec2f_or(const nlohmann::json& j, const char* key, const Eigen::Vector2f& defVal);
Eigen::Vector3f vec3f_or(const nlohmann::json& j, const char* key, const Eigen::Vector3f& defVal);
Eigen::Vector3d vec3d_or(const nlohmann::json& j, const char* key, const Eigen::Vector3d& defVal);
Eigen::Vector4i vec4i_or(const nlohmann::json& j, const char* key, const Eigen::Vector4i& defVal);
Eigen::Matrix3d mat3d_or(const nlohmann::json& j, const Eigen::Matrix3d& defVal);

// 无 key 的直接解析（数组）
Eigen::Vector2i to_vec2i(const nlohmann::json& j, const Eigen::Vector2i& defVal);
Eigen::Vector2f to_vec2f(const nlohmann::json& j, const Eigen::Vector2f& defVal);
Eigen::Vector3f to_vec3f(const nlohmann::json& j, const Eigen::Vector3f& defVal);
Eigen::Vector3d to_vec3d(const nlohmann::json& j, const Eigen::Vector3d& defVal);
Eigen::Vector4i to_vec4i(const nlohmann::json& j, const Eigen::Vector4i& defVal);
Eigen::Matrix3d to_mat3d(const nlohmann::json& j, const Eigen::Matrix3d& defVal);

// RigidMatrix / CameraInParam
RigidMatrix rigid_or(const nlohmann::json& j, const char* key, const RigidMatrix& defVal);
CameraInParam cam_or(const nlohmann::json& j, const char* key, const CameraInParam& defVal);

} // namespace json_util

// ADL from_json适配（非成员，全局命名空间）
void from_json(const nlohmann::json& j, FusionParameter& p);
void from_json(const nlohmann::json& j, TrackParameter& p);
void from_json(const nlohmann::json& j, CommonParameter& p);
void from_json(const nlohmann::json& j, ContinuousRegistrationOption& p);
void from_json(const nlohmann::json& j, RealtimeRegistPar& p);
void from_json(const nlohmann::json& j, DeleteIslandPar& p);

// 加载文件工具
bool LoadAlgParamsFromFile(const std::filesystem::path& jsonPath,
 FusionParameter& fusionPar,
 TrackParameter& trackPar,
 CommonParameter& commonPar,
 RealtimeRegistPar& realTimePar,
 DeleteIslandPar& deletePar,
 std::string* errMsg = nullptr);

//直接从 JSON 对象加载（供前端软件内存传参）
bool LoadAlgParamsFromJson(const nlohmann::json& root,
 FusionParameter& fusionPar,
 TrackParameter& trackPar,
 CommonParameter& commonPar,
 RealtimeRegistPar& realTimePar,
 DeleteIslandPar& deletePar,
 std::string* errMsg = nullptr);

// 从 JSON 字符串加载（支持 socket/加密数据等文本）
bool LoadAlgParamsFromString(const std::string& jsonText,
 FusionParameter& fusionPar,
 TrackParameter& trackPar,
 CommonParameter& commonPar,
 RealtimeRegistPar& realTimePar,
 DeleteIslandPar& deletePar,
 std::string* errMsg = nullptr);