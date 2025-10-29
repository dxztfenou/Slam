#pragma once
class ScanResultData
{
public:
    virtual ~ScanResultData() {};
    enum resultType
    {
        resultNonType = 0,
        resultMesh = 1,
        showCloud = 2,
        fusionField = 3,
        skeletonPointSet = 4,
        leafMemory = 5,
        generateMeshMem = 6,
        exportField = 7,
        smoothShowCloud = 8,
        markerNumAndIsMatchTemp = 9,
        nir100CloudNum = 10,
        mandibularAutoReco = 11,

        //TeethScan
        deltaRtOfRealReg = 12,    //获取实时优化后的deltaRt
        infoOfResultMesh = 13,    //获取mesh的有效点数和面片数
        meshOfField = 14,        //从场里更新网格后返回
        cloudOfField = 15,        //从场里更新cloud后返回
        markerSkipPar = 16,
    };

};
