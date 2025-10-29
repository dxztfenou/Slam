#pragma once
#include "PointImage.hpp"
#include "RangeImageHalf.h"
#include "RigidMatrix.h"
#include <vector>

class RealtimeRegistWorker
{
public:
    RealtimeRegistWorker(void* p) {};
    void addFrames(const std::vector<PointImage*> vptImg, const std::vector<RigidMatrix> vRt, std::vector<int> vidx) {};
    const std::vector<RigidMatrix>& get_last_deltaRts(bool b = true) { return std::vector<RigidMatrix>(); };
    bool add_frame(PointImage* ptImg, RigidMatrix rt, bool b) { return true; };
    const std::vector<RigidMatrix>& get_current_deltaRts() { return _deltaRts; };
    const std::vector<RigidMatrix>& get_fast_regNewDeltaRts(std::vector<RangeImageHalf*> in) { return _deltaRts; };

private:
    std::vector<RigidMatrix> _deltaRts;
};
