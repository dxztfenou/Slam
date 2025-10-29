#pragma once
#include "PointImage.hpp"
#include "RigidMatrix.h"

struct  AddFrameData
{
    PointImage* currentFrame;
    RigidMatrix currentPose;
    bool fusionSuccess = false;
};
