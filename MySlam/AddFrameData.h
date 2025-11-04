#pragma once
#include "PointImage.h"
#include "RigidMatrix.h"

struct AddFrameData
{
    PointImage* currentFrame;
    RigidMatrix currentPose;
    bool fusionSuccess = false;
};
