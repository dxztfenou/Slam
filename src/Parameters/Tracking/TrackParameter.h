#pragma once
#include <Eigen/Core>
#include <iostream>

class TrackParameter
{
public:
    TrackParameter();
    void set_default_parameter();
    std::ostream& Print(std::ostream& o) const;

public:
    int                 icpIterNum;                 //<icp最大迭代次数
    int                 icpInterNumFixed;           //<icp最小迭代次数
    Eigen::Vector2f     icpDis;                     //<icp查找最近点距离准则icpDis(0)为最小距离， icpDis(1)为最大距离
    Eigen::Vector2f     icpDisFeature;              //<在特征拼接验证是否拼接正确时找对应点距离收敛
    float               icpDisAvgThread;            //<icp收敛是否正确判定准则，所有点的平均误差。
    float               icpDisAvgThreadMax;         //<对于单帧噪声大，无法达到_disAvgThread的收敛条件时，如果平均残差小于_disAvgThreadMax，且达到对应点的重叠率达到_rataRayMax，则认为收敛。目前只在齿科ICP中应用。
    float               icpDisAvgFeatureThread;     //<特征拼接时，icp收敛是否正确判定准则，所有点的平均误差特征拼接的时候的阈值。
    Eigen::Vector2f     icpRataRay;                 //<icp收敛是否正确的判定准则icpRataRay(0)为对应点个数占不动点比例（1）对应点个数占浮动点比例
    float               icpRataRayMax;              //<平均残差大于_disAvgThread，小于_disAvgThreadMax要求的当前帧对应点的重叠率，目前只在齿科ICP中应用。
    Eigen::Vector2f     icpRataRayFeature;          //<在特征拼接时，icp收敛是否正确的判定准则icpRataRay(0)为对应点个数占不动点比例（1）对应点个数占浮动点比例。
    float               icpParticleSize;            //<跟踪时，跟踪粒子之间的距离
    float               icpPoorDisRate;             // ICP判定为POOR时误差阈值的扩大倍率。<=1表示不启用该功能
    float               disUniform;                 //<深度一致性阈值，在跟踪的时候如果发现连续帧之间深度不一致达到这个阈值将判断这些点为杂点
    // 粒子粗配准默认候选参数：
    //   当前成功率优先候选 particle-dense: [9,9,3] + [1.0,1.0,0.05] + 2000。
    //   上一版低耗时基线 particle-baseline: [7,7,3] + [2.0,2.0,0.1] + 1500。
    // 调参取舍：增大 particleTrackPtAfterSample、扩大 particleCubeDistribution、减小 particleDis
    // 通常提升 ICP successRate，但会增加粗配准搜索/采样成本；反向调整更适合降低耗时。
    int                 particleTrackPtAfterSample = 2000;      // 粒子滤波目标点数：2000 偏成功率；1500 偏低耗时
    Eigen::Vector3i     particleCubeDistribution;               // 粒子滤波分布：[9,9,3] 偏成功率；[7,7,3] 偏低耗时
    Eigen::Vector3f     particleDis;                            // 粒子滤波粒子间距：[1,1,0.05] 偏成功率；[2,2,0.1] 偏低耗时
    bool                particleEllipsoid;                      // 粒子播撒范围是否为椭球形。false为立方体
    float               particleTrackCorrDelRate = 0.8f;
    bool                particleTrackDiagnostics = false;       // 是否输出粒子粗配准诊断日志
    int                 relocPrecheckMode = 0;                  // ReLOC 外部预检模式：0=off(历史行为), 1=observe, 2=gate
    float               relocSelectedDeltaMax = -1.0f;          // ReLOC 候选与当前位姿距离上限(mm)，<=0 表示不启用
    int                 relocReferValidExtraMin = 0;            // ReLOC referValid 最小额外门槛，0 表示沿用 _icpLimitNum
    int                 relocTriggerFailOffset = 0;             // ReLOC 触发失败计数偏移，0 表示历史行为
int                 relocExternalTrialMode = 0;             // ReLOC 外部候选扩展：0=off, 1=small9 raycast best, 2=yaw-only
    bool                relocMultiCandidateEnable = false;      // ReLOC 多候选路径运行时开关；仅在 SLAM_RELOC_MULTI_CANDIDATE 编译宏开启时有效
    int                 relocMaxCandidates = 3;                 // ReLOC 多候选路径最多输出的候选数
    bool                relocCandidateSparseScoreEnable = false; // ReLOC 保守稀疏评分开关：对候选做稀疏快速初筛后再对胜者做完整raycast
    int                 relocCandidateSparseScoreStride = 4;      // 稀疏采样步长，>=1，1表示不稀疏
    int                 relocCandidateSparseScoreMinValid = 10;   // 稀疏评分有效点数下限，>=1，低于此值且fallbackFull=true时退化为完整遍历
    bool                relocCandidateSparseScoreFallbackFull = true; // 稀疏分不足时是否退化为完整逐候选raycast
    bool                relocRaycastParallelEnable = false;        // ReLOC raycast 并行开关：候选raycast和trial raycast并行执行
    float               planeRateForTrack = 0.3f;
    float               planeRateForFeatureAlign = 0.6f;
    bool                use_cuda = false;                       // 跟踪融合是否使用GPU
    bool                raycast_sample = false;                 // 开启跳帧策略时，raycast要不要也参与
    int                 minTrackPointCount;                     // 跟踪所需的最小点数阈值
    int                 consecutiveFailClearThreshold = 50;     // 连续拼接失败清空 buffer 的阈值。
};
