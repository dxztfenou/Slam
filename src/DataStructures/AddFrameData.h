#pragma once
#include "PointImage.h"
#include "RigidMatrix.h"

#include "ScanData.h"

struct AddFrameData
{
    PointImage* currentFrame;
    RigidMatrix currentPose;
    bool fusionSuccess = false;
    int frameId = -1;
    ptrScanData scanData; // Keep ScanData alive
};
