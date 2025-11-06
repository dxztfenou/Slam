#include "CommonParameter.h"

CommonParameter::CommonParameter()
{
    imageSize = Eigen::Vector2i(0, 0);
    colorImageSize = Eigen::Vector2i(0, 0);
    sampleRata = 1;
    rawPointDis = 0.1f;
    outputPath = " ";
    camPar.set_param(0, 0, 0, 0);
    edgePointWeight = 0.1f;
    texSampleRata = 3;

    // InputFrame 默认参数
    inputFrameSize = Eigen::Vector2i(424, 400);
    inputFrameCamPar.set_param(3114.5987, 3114.5987, 199.63, 259.62);
    inputFrameLeftUpCoor = Eigen::Vector2f(0.0f, 0.0f);
    inputFrameSampleX = 2;
    inputFrameSampleY = 2;
}

void CommonParameter::set_default_parameter()
{
    if (true)
    {
        imageSize = Eigen::Vector2i(1280, 1024);
        colorImageSize = Eigen::Vector2i(1280, 1024);
        sampleRata = 4;
        rawPointDis = 0.6f;
        outputPath = " ";
        edgePointWeight = 0.1f;

        // InputFrame 默认参数
        inputFrameSize = Eigen::Vector2i(424, 400);
        inputFrameCamPar.set_param(3114.5987, 3114.5987, 199.63, 259.62);
        inputFrameLeftUpCoor = Eigen::Vector2f(0.0f, 0.0f);
        inputFrameSampleX = 2;
        inputFrameSampleY = 2;
    }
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
    o << "inputFrameSize = " << parSet.inputFrameSize(0) << "\t" << parSet.inputFrameSize(1) << std::endl;
    o << "inputFrameCamPar = fx:" << parSet.inputFrameCamPar.get_fx() << " fy:" << parSet.inputFrameCamPar.get_fy() 
      << " cx:" << parSet.inputFrameCamPar.get_cx() << " cy:" << parSet.inputFrameCamPar.get_cy() << std::endl;
    o << "inputFrameLeftUpCoor = " << parSet.inputFrameLeftUpCoor(0) << "\t" << parSet.inputFrameLeftUpCoor(1) << std::endl;
    o << "inputFrameSampleX = " << parSet.inputFrameSampleX << std::endl;
    o << "inputFrameSampleY = " << parSet.inputFrameSampleY << std::endl;
    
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
