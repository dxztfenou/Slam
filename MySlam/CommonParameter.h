#pragma once
#include "CameraInParam.h"
#include "RigidMatrix.h"
#include <Eigen/Core>
#include <iostream>

class CommonParameter
{
public:
    CommonParameter();
    void set_default_parameter();
    std::ostream& Print(std::ostream& o) const;
    CameraInParam get_camPar_sample() const;

    void set_cameraInparam(const CameraInParam& camInParInput) { camPar = camInParInput; }
    void set_TexCameraInparam(const CameraInParam& camInParInput) { texCamPar = camInParInput; }
    CameraInParam& get_camPar() { return camPar; }
    const CameraInParam& get_camPar() const { return camPar; }
    CameraInParam& get_texcamPar() { return texCamPar; }
    const CameraInParam& get_texcamPar() const { return texCamPar; }

public:
    Eigen::Vector2i        imageSize;            //<图片的分辨率,imageSize(0)为图片宽度， imageSize(1)为图片高度
    Eigen::Vector2i        colorImageSize;        //<彩色相机的分辨率
    int                    sampleRata;            //<图片采样率
    float                rawPointDis;        //<原始模型的点距
    std::string            outputPath;            //<扫描中间数据输出路径
    float                edgePointWeight;    //<边缘点的权重设置
    RigidMatrix            cam2texRT;            //<深度相机到纹理相机刚体矩阵
    int                    texSampleRata;        //<纹理图采样率

    // InputFrame 相关参数
    Eigen::Vector2i      inputFrameSize;        //<输入帧图像尺寸 (宽度, 高度)
    CameraInParam        inputFrameCamPar;    //<输入帧相机内参
    Eigen::Vector2f        inputFrameLeftUpCoor; //<输入帧左上角坐标
    int            inputFrameSampleX;    //<输入帧X方向采样率
    int          inputFrameSampleY;    //<输入帧Y方向采样率

private:
    CameraInParam        camPar;                //<重建相机的相机参数
    CameraInParam        texCamPar;            //<纹理相机的相机参数
};
