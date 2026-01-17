#include "CommonParameter.h"

CommonParameter::CommonParameter()
{
    set_default_parameter();
}

void CommonParameter::set_default_parameter()
{
    imageSize = Eigen::Vector2i(424, 400);
    colorImageSize = Eigen::Vector2i(1280, 1024);
    sampleRata = 4;
    rawPointDis = 0.6f;
    outputPath = " ";
    edgePointWeight = 0.1f;
    camPar.set_param(0, 0, 0, 0);
    leftUpCoor = Eigen::Vector2f(-0.5f, -0.5f);
    texSampleRata = 3;
    frameIslandThre = 2000;
    frameIslandRange = 3;
    frameIslandDist = 0.3f;
}

std::ostream& CommonParameter::Print(std::ostream& o) const {
    const auto& parSet = *this;
    o << std::endl << std::endl << std::endl;
    o << "common parameter output" << std::endl;
    o << "imageSize = " << parSet.imageSize(0) << "\t" << parSet.imageSize(1) << std::endl;
    o << "colorImageSize = " << parSet.colorImageSize(0) << "\t" << parSet.colorImageSize(1) << std::endl;
    o << "sample = " << parSet.sampleRata << std::endl;
    o << "rawPointDis = " << parSet.rawPointDis << std::endl;
    o << "outputPath = " << parSet.outputPath << std::endl;
    o << "campar = " << parSet.camPar.get_cx() << "\t" << parSet.camPar.get_cy() << "\t" << parSet.camPar.get_fx() << "\t" << parSet.camPar.get_fy() << std::endl;
    o << "leftUpCoor = " << parSet.leftUpCoor(0) << "\t" << parSet.leftUpCoor(1) << std::endl;
    o << "frameIslandThre = " << parSet.frameIslandThre << std::endl;
    o << "frameIslandRange = " << parSet.frameIslandRange << std::endl;
    o << "frameIslandDist = " << parSet.frameIslandDist << std::endl;

    return o;
}

CameraInParam CommonParameter::get_camPar_sample() const
{
    CameraInParam camparSample;
    camparSample.set_param(
        camPar.get_fx() / float(sampleRata),
        camPar.get_fy() / float(sampleRata),
        camPar.get_cx() / float(sampleRata),
        camPar.get_cy() / float(sampleRata)
    );

    return camparSample;
}
