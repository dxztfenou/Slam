#pragma once
#include "RigidMatrix.h"

struct ColorFusionPar
{
public:
	ColorFusionPar()
	{
		world2ImgC.set_identity();
		world2ImgT.set_identity();
	}

public:
	RigidMatrix world2ImgC;//世界坐标系到相机图坐标系
	RigidMatrix world2ImgT;//世界坐标系到纹理图坐标系
};