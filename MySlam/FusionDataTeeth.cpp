#include "FusionDataTeeth.h"

FusionDataTeeth::FusionDataTeeth()
{
    _frameId = 0;
    _isRayCastDelete = false;
    _isNeed = false;
    _spaceConNum = 300;
    _isLandThreshold = 30;
    _reduceWeightRatio = 1.0;  //´ýÑéÖ¤
}

void FusionDataTeeth::set_fusion_param(bool isRayCastDelete, bool isNeed, const int spaceConNum, const int isLandThreshold, const float reduceWeightRatio)
{
    _isRayCastDelete = isRayCastDelete;
    _isNeed = isNeed;
    _spaceConNum = spaceConNum;
    _isLandThreshold = isLandThreshold;
    _reduceWeightRatio = reduceWeightRatio;
}

bool FusionDataTeeth::is_leagal() const
{
    return true;
}

void FusionDataTeeth::release() { }

void FusionDataTeeth::clean_before_restock() { }
