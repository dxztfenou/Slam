#pragma once
#include "FusionData.h"

class FusionDataTeeth : public FusionData
{
public:
    FusionDataTeeth();
    ~FusionDataTeeth() {}

    void set_fusion_param(bool isRayCastDelete, bool isNeed, const int spaceConNum, const int isLandThreshold, const float reduceWeightRatio = 1.0f);
    bool is_leagal() const;
    void release();
    void clean_before_restock();

    int get_frameId() { return _frameId; }
    bool get_isRayCastDelete() { return _isRayCastDelete; }
    bool get_isNeed() { return _isNeed; }
    void set_isNeed(bool isNeed) { _isNeed = isNeed; }
    int get_spaceConNum() { return _spaceConNum; }
    int get_isLandThreshold() { return _isLandThreshold; }

public:
    int _frameId = 0;///<当前帧数据对应的图片ID
    bool _isRayCastDelete; ///<当前单帧融合时，是否需要删点
    bool _isNeed; ///<当前帧点云是否需要融合，如果为真，则需要融合；如果为假，则通过计算当前帧的的贡献，阈值比较是否加入融合， 返回值为判断后是否融合。
    int _spaceConNum; ///<当前帧点云贡献大小阈值,如果大于该阈值，那么则加入融合 ，返回值为此次空间贡献大小。
    int _isLandThreshold; ///<判定孤岛的阈值
    float _reduceWeightRatio;    //<权重反融合削减的比例，越大削减越快
};
