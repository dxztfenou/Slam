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
    int                 particleTrackPtAfterSample = 1500;      // 粒子滤波目标点数
    Eigen::Vector3i     particleCubeDistribution;               // 粒子滤波分布
    bool                particleEllipsoid;                      // 粒子播撒范围是否为椭球形。false为立方体
    float               particleTrackCorrDelRate = 0.8f;
    float               planeRateForTrack = 0.3f;
    float               planeRateForFeatureAlign = 0.6f;
    bool                use_cuda = false;                       // 跟踪融合是否使用GPU
    bool                raycast_sample = false;                 // 开启跳帧策略时，raycast要不要也参与
    int                 minTrackPointCount;                     // 跟踪所需的最小点数阈值
    int                 consecutiveFailClearThreshold = 50;     // 连续拼接失败清空 buffer 的阈值。
};