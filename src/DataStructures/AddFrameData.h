#pragma once
#include "PointImage.h"
#include "RigidMatrix.h"

#include "ScanData.h"

struct AddFrameData
{
    PointImage* currentFrame;
    RigidMatrix currentPose;
    bool fusionSuccess = false;
    ptrScanData scanData; // Keep ScanData alive
};
