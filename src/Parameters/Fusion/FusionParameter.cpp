#include "FusionParameter.h"
#include <thread>

FusionParameter::FusionParameter()
{
    treeDepth = 13;
    pointDis = 0.2f;
    fusionDataSize = Eigen::Vector2i(424, 400);
    currPointOffsetShow = 0.1f;
    viewBox = Eigen::Vector2f(90.0, 115.0);
    fusionLimitNum = 3000;
    fusionLimitNumFeature = 3000;
    fusionSampleRata = 1;
    codeNumSet = std::thread::hardware_concurrency() - 2;
    if (codeNumSet <= 0) {
        codeNumSet = 1;
    }
    colorImageRange.setZero();
    colorImagePar.setZero();
    frequencyOfDeleteIsland = 30;
}

void FusionParameter::set_default_parameter(bool b)
{
    if (b)
    {
        treeDepth = 13;
        pointDis = 0.5;
        fusionDataSize = Eigen::Vector2i(320, 256);
        currPointOffsetShow = 3.0;
        viewBox = Eigen::Vector2f(300, 700);
        fusionLimitNum = 5000;
        fusionLimitNumFeature = 8000;
        colorInvaildPoint = Eigen::Vector3f(0, 0, 0);
        codeNumSet = std::thread::hardware_concurrency() - 2;
        if (codeNumSet <= 0)
        {
            codeNumSet = 1;
        }
        colorImagePar.setZero();
        fusionSampleRata = 2;
    }
    colorInvaildPoint = Eigen::Vector3f(0, 0, 0);
    colorImageRange.setZero();
}

std::ostream& FusionParameter::Print(std::ostream& o) const {
    const auto& fusionPar = *this;
    o << std::endl << std::endl << std::endl;
    o << "FusionParameter output" << std::endl;
    o << "treeDepth = " << fusionPar.treeDepth << std::endl;
    o << "pointDis = " << fusionPar.pointDis << std::endl;
    o << "fusionDataSize = " << fusionPar.fusionDataSize(0) << "\t" << fusionPar.fusionDataSize(1) << std::endl;
    o << "currPointOffsetShow = " << fusionPar.currPointOffsetShow << std::endl;
    o << "viewBox = " << fusionPar.viewBox(0) << "\t" << fusionPar.viewBox(1) << std::endl;
    o << "fusionLimitNum = " << fusionPar.fusionLimitNum << std::endl;
    o << "fusionLimitNumFeature = " << fusionPar.fusionLimitNumFeature << std::endl;
    o << "color on Invaild Point = " << fusionPar.colorInvaildPoint(0) << "\t" << fusionPar.colorInvaildPoint(1) << "\t" << fusionPar.colorInvaildPoint(2) << std::endl;
    o << "codeNumSet = " << fusionPar.codeNumSet << std::endl;
    o << "colorImageRange(0) = " << fusionPar.colorImageRange(0) << "\t" << "colorImageRange(1) = " << fusionPar.colorImageRange(1) << "\t" << "colorImageRange(2) = " << fusionPar.colorImageRange(2) << "\t" << "colorImageRange(3) = " << fusionPar.colorImageRange(3) << std::endl;
    o << "colorImagePar" << std::endl;
    o << fusionPar.colorImagePar << std::endl << std::endl;
    o << "tranLeftToColor " << std::endl;
    o << fusionPar.tranLeftToColor.get_rotation() << std::endl << std::endl;
    o << fusionPar.tranLeftToColor.get_translation().transpose() << std::endl << std::endl;
    o << "colorImageSize(0) =  " << fusionPar.colorImageSize(0) << "\t" << "colorImageSize(1) =  " << fusionPar.colorImageSize(1) << std::endl;
    o << "fusionSampleRata = " << fusionPar.fusionSampleRata << std::endl;
    o << "frequencyOfDeleteIsland" << fusionPar.frequencyOfDeleteIsland << std::endl << std::endl;
    return o;
}
