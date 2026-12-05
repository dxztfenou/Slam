#pragma once

#include <stddef.h>
#include <stdint.h>


#ifdef __cplusplus
#define AIDITE_FCGF_DEFAULT(value) = value
#else
#define AIDITE_FCGF_DEFAULT(value)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* FCGF 运行时的不透明句柄，负责持有 TensorRT、CUDA 流和匹配工作区。 */
typedef struct AiditeFcgfHandleImpl* AiditeFcgfHandle;
/* GPU 常驻帧特征缓存；必须在所属 AiditeFcgfHandle 销毁前释放。 */
typedef struct AiditeFcgfFeatureCacheImpl* AiditeFcgfFeatureCache;

/* C API 的统一状态码；只有 SUCCESS 表示输出数据可用。 */
typedef enum AiditeFcgfStatus {
  AIDITE_FCGF_SUCCESS = 0,             /* 调用成功。 */
  AIDITE_FCGF_INVALID_ARGUMENT = 1,    /* 输入指针、数量或配置非法。 */
  AIDITE_FCGF_ENGINE_ERROR = 2,        /* TensorRT 引擎加载或执行失败。 */
  AIDITE_FCGF_CUDA_ERROR = 3,          /* CUDA 分配、拷贝或核函数失败。 */
  AIDITE_FCGF_INTERNAL_ERROR = 4,      /* 未归类的内部异常。 */
  /* 特征匹配或 FGR 无法给出有效刚体变换。 */
  AIDITE_FCGF_REGISTRATION_ERROR = 5
} AiditeFcgfStatus;

/* FCGF 提取、GPU 匹配和 FGR 粗配准共用的创建参数。 */
typedef struct AiditeFcgfConfig {
  /* 包含 model_fcgf_sm89.engine 与 model_fcgf_sm120.engine 的目录。 */
  const char* engine_path AIDITE_FCGF_DEFAULT(nullptr);
  /* 离线训练的 VLAD 码本；为空时不启用帧描述向量。 */
  const char* vlad_codebook_path AIDITE_FCGF_DEFAULT(nullptr);
  /* 体素化边长，单位与输入点坐标保持一致。 */
  float voxel_size AIDITE_FCGF_DEFAULT(0.05F);
  /* 互为最近邻匹配的余弦相似度必须严格高于该值。 */
  float similarity_threshold AIDITE_FCGF_DEFAULT(0.20F);
  /* FGR 的最大迭代次数。 */
  int32_t fgr_iterations AIDITE_FCGF_DEFAULT(20);
  /* 归一化点云坐标系中的鲁棒核初始/终止尺度。 */
  float fgr_initial_mu AIDITE_FCGF_DEFAULT(1.0F);
  float fgr_final_mu AIDITE_FCGF_DEFAULT(0.0025F);
  /* 单个输入点云随机采样后的最大点数。 */
  int64_t max_points_per_cloud AIDITE_FCGF_DEFAULT(20000);
  /* 特征匹配前当前帧/第一帧的最大采样点数。 */
  int64_t max_current_frame_points_for_matching AIDITE_FCGF_DEFAULT(2000);
  /* 特征匹配前参考帧/第二帧的最大采样点数。 */
  int64_t max_reference_frame_points_for_matching AIDITE_FCGF_DEFAULT(10000);
  /* 少于该数量的几何内点将被拒绝；配置值不得小于 3。 */
  int64_t min_correspondence_count AIDITE_FCGF_DEFAULT(120);
  /* FGR 位姿下的欧氏距离不超过该值时计为几何内点。 */
  float geometric_inlier_distance AIDITE_FCGF_DEFAULT(0.15F);
  /* 前端重定位与后台回环并行时，优先调度本实例的 CUDA 工作。 */
  int32_t high_priority_stream AIDITE_FCGF_DEFAULT(0);
} AiditeFcgfConfig;

/* 主机侧输入点云视图；调用结束后不会保留 xyz 指针。 */
typedef struct AiditeFcgfPointCloud {
  /* 交错排列的 float32 XYZ：x0,y0,z0,x1,y1,z1,... */
  const float* xyz;
  int64_t point_count;
} AiditeFcgfPointCloud;

/* 源点云（第一帧）到目标点云（第二帧）的行主序刚体变换。 */
typedef struct AiditeFcgfPose {
  float source_to_target[16];
  /* FGR 位姿下通过几何距离过滤的内点数量。 */
  int64_t correspondence_count;
  /* 几何内点的均方根残差，单位与输入点坐标一致。 */
  float geometric_residual;
} AiditeFcgfPose;

/* 返回 C/C++ 共用默认配置；调用方只需补充 engine_path。 */
AiditeFcgfConfig aidite_fcgf_default_config(void);

/* 按配置创建并预热一个同步粗配准实例。 */
AiditeFcgfStatus aidite_fcgf_create(
    const AiditeFcgfConfig* config, AiditeFcgfHandle* handle,
    char* error_message, size_t error_message_capacity);

/* 释放运行时及其 CUDA/TensorRT 资源；调用前须先销毁所有帧缓存。 */
void aidite_fcgf_destroy(AiditeFcgfHandle handle);

/*
 * 提取并在 GPU 保存参考帧的采样点、体素映射和 FP16 描述子。
 * 返回缓存只读，可供多个查询帧复用，无需重复推理或把描述子搬回 CPU。
 */
AiditeFcgfStatus aidite_fcgf_cache_reference(
    AiditeFcgfHandle handle,
    const AiditeFcgfPointCloud* reference,
    AiditeFcgfFeatureCache* cache,
    char* error_message,
    size_t error_message_capacity);

/* 使用当前帧匹配预算提取查询帧，缓存布局与参考帧完全一致。 */
AiditeFcgfStatus aidite_fcgf_cache_query(
    AiditeFcgfHandle handle,
    const AiditeFcgfPointCloud* query,
    AiditeFcgfFeatureCache* cache,
    char* error_message,
    size_t error_message_capacity);

/*
 * 正常跟踪专用入口：一次 batch=2 推理后直接用临时 current descriptor 完成
 * GPU 匹配，只持久化 raycast reference 的 GPU 缓存供后续重定位复用。
 * reference_cache 可以为空，此时不执行持久化或额外设备拷贝。
 * 即使返回 REGISTRATION_ERROR，只要 reference_cache 非空，参考特征仍有效。
 */
AiditeFcgfStatus
aidite_fcgf_register_pair_cached_reference(
    AiditeFcgfHandle handle,
    const AiditeFcgfPointCloud* current,
    const AiditeFcgfPointCloud* reference,
    AiditeFcgfFeatureCache* reference_cache,
    AiditeFcgfPose* pose,
    char* error_message,
    size_t error_message_capacity);

/* 释放单帧 GPU 特征缓存；空指针可安全传入。 */
void aidite_fcgf_destroy_feature_cache(
    AiditeFcgfFeatureCache cache);

/* 返回当前码本产生的 VLAD 向量长度；未配置码本时返回 0。 */
int64_t aidite_fcgf_vlad_dimension(
    AiditeFcgfHandle handle);

/*
 * 对 GPU 常驻的局部 FCGF 描述子执行 VLAD 聚合。最近码字分配、残差累积、
 * 簇内归一化、signed-square-root 和全局 L2 归一化均在 GPU 完成，仅最终
 * 紧凑向量复制到调用方提供的主机缓冲。
 */
AiditeFcgfStatus aidite_fcgf_compute_vlad(
    AiditeFcgfHandle handle,
    AiditeFcgfFeatureCache cache,
    float* descriptor,
    int64_t descriptor_capacity,
    char* error_message,
    size_t error_message_capacity);

/* 直接配准两个 GPU 常驻帧缓存；重定位主路径不会重复执行特征提取。 */
AiditeFcgfStatus aidite_fcgf_register_cached_pair(
    AiditeFcgfHandle handle,
    AiditeFcgfFeatureCache query_cache,
    AiditeFcgfFeatureCache reference_cache,
    AiditeFcgfPose* pose,
    char* error_message,
    size_t error_message_capacity);

#ifdef __cplusplus
}
#endif

#undef AIDITE_FCGF_DEFAULT
