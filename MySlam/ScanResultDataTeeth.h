#pragma once
#include "RigidMatrix.h"
#include "Cloud.h"
#include "ScanResultData.h"
#include <vector>

class ScanResultDataTeeth : public ScanResultData
{
public:
    ScanResultDataTeeth() {}
    ~ScanResultDataTeeth() {};

    const std::vector<float>*& get_scanMesh_PointWeight() { return _pointsWeight; }
    const Cloud*& get_scanCloud() { return _scanCloud; }
    const std::vector<RigidMatrix>*& get_deltaRtOfRealReg() { return _deltaRtOfRealReg; }
    int& get_validNumPoints() { return validNumPoints; }
    int& get_validNumFaces() { return validNumFaces; }
    std::vector<ScanResultData::resultType>& get_result_list() { return _mGetResultList; }

protected:
    std::vector<ScanResultData::resultType> _mGetResultList;
    const std::vector<float>* _pointsWeight;            //_scanMesh对应的顶点权重，大小与_scanMesh 的大小一致
    const Cloud* _scanCloud;                            //扫描暂停或结束后的点云
    const std::vector<RigidMatrix>* _deltaRtOfRealReg;    //扫描进行时实时优化后的deltaRt
    int validNumPoints;                                    //网格有效点数
    int validNumFaces;                                    //网格有效面片数
};
