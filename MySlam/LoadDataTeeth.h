#pragma once
#include <vector>
#include "PointImage.hpp"
class LoadDataTeeth
{
public:
    LoadDataTeeth();
    ~LoadDataTeeth();

public:
    bool isClearField;//加载数据是否清理原始场
    const std::vector<PointImage*>* _loadFrames;
    const std::vector<RigidMatrix>* _frameRt;
    std::vector<int> needDeltFrameId;//加载后需要删除的单帧id
};
