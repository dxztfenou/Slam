#pragma once
#include "PointImage.hpp"
#include <vector>

struct FusionparallelInputDataTeeth
{
	FusionparallelInputDataTeeth()
	{
		_currentFrame = nullptr;
		_colorImage = nullptr;
		_frameId = 0;
		_isRayCastDelete = false;
		_isNeed = false;
		_spaceConNum = 300;
		_isLandThreshold = 2000;
		_isDeleteIsland = false;
		_reduceWeightRatio = 1.0;
	}

	void release()
	{
		if (_currentFrame != nullptr) {
			delete _currentFrame; _currentFrame = nullptr;
		}

		if (_colorImage != nullptr) {
			delete _colorImage; _colorImage = nullptr;
		}
	}

	void ini(PointImage* currentFrame, const unsigned char* colorImage, const int frameId, const bool isRayCastDelete, const bool isNeed,
		const int spaceConNum, const bool isDeleteIsland, const int isLandThreshold, const float reduceWeightRatio = 1.0f)
	{
		_currentFrame = currentFrame;
		_colorImage = colorImage;
		_frameId = frameId;
		_isRayCastDelete = isRayCastDelete;
		_isNeed = isNeed;
		_spaceConNum = spaceConNum;
		_isDeleteIsland = isDeleteIsland;
		_isLandThreshold = isLandThreshold;
		_reduceWeightRatio = reduceWeightRatio;
	}

	PointImage*					_currentFrame;		//<当前帧数据
	const unsigned char*		_colorImage;		//<当前帧数据所对应的彩色图片		
	int							_frameId;			//<当前帧数据对应的图片ID
	bool						_isRayCastDelete;	//<当前单帧融合时，是否需要删点
	bool						_isNeed;			//<当前帧点云是否需要融合，如果为真，则需要融合；如果为假，则通过计算当前帧的的贡献，阈值比较是否加入融合， 返回值为判断后是否融合。
	int							_spaceConNum;		//<当前帧点云贡献大小阈值,如果大于该阈值，那么则加入融合 ，返回值为此次空间贡献大小。
	bool						_isDeleteIsland;	//<是否删除孤岛
	int							_isLandThreshold;	//<判定孤岛的阈值
	float						_reduceWeightRatio;	//<权重反融合削减的比例，越大削减越快
	std::vector<int>			_outOfScanRangeId;	//<锁定、范围、区域扫描模式下，当前单帧超出扫描范围点的id
};
