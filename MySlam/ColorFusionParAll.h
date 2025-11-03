#pragma once
#include "RigidMatrix.h"

struct ColorFusionParAll//后台场使用
{
public:
	ColorFusionParAll()
	{
		texSampleRata = 1;
		cam2tex2Img.set_identity();
		imgHTs = 0;
		imgWTs = 0;
		cxT = 0;
		cyT = 0;
	}

public:
	RigidMatrix cam2tex2Img;//重建相机坐标系到纹理图坐标系(全分辨率)
	RigidMatrix cam2texRT;//重建相机坐标系到纹理相机坐标系

	int imgHTs;
	int imgWTs;
	float cxT;
	float cyT;
	int texSampleRata;
};