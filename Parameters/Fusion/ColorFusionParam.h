#pragma once
#include "RigidMatrix.h"
#include "CameraInParam.h"
#include <Eigen/Core>
struct ColorFusionParam
{
public:
	ColorFusionParam()
	{
		moulageColor.setZero();
		texSampleRata = 4;
		cam2texRT.set_identity();
		texCamPar.set_param(0, 0, 0, 0);
	}

	void ini()
	{
		moulageColor.setZero();
		texSampleRata = 4;
		cam2texRT.set_identity();
		texCamPar.set_param(0, 0, 0, 0);
	}

	void set_TexCameraInparam(const CameraInParam& camInParInput)
	{
		texCamPar = camInParInput;
	}

	CameraInParam& get_texcamPar()
	{
		return texCamPar;
	}

	const CameraInParam& get_texcamPar() const
	{
		return texCamPar;
	}

public:
	Eigen::Vector3f		moulageColor = Eigen::Vector3f(0, 0, 0);// 印模融合颜色
	RigidMatrix			cam2texRT;			//<深度相机到纹理相机刚体矩阵
	int					texSampleRata;		//<纹理图采样率
	Eigen::Vector2i		texImgSize;			//<纹理图像原图分辨率

private:
	CameraInParam		texCamPar;				//<纹理相机的相机参数（全分辨率）

};