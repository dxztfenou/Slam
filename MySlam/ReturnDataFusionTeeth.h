#pragma once
#include "ReturnDataFusion.h"
#include "RigidMatrix.h"
#include <vector>

class ReturnDataFusionTeeth : public ReturnDataFusion
{
public:
	~ReturnDataFusionTeeth() {}
	bool is_leagal() const;

	void release();

	void clean_before_restock();

	/*void set_fusion_result(bool isFeatureAlign, RigidMatrix& currentFramRT, BaseTriMesh* showMesh, std::vector<float>* vertexsWeight,
		int validVertexsNum, int validFacesNum, std::vector<int>* changeVertexId, std::vector<int>* changeFaceId, std::vector<int>* AIFlag);*/

	inline std::vector<int>* get_outOfScanRangeId() { return &_outOfScanRangeId; }

	bool _isFeatureAlign;//是否为特征拼接
	RigidMatrix _currentFramRT;//fusion 结束后给出跟踪的rt

	std::vector<int> _outOfScanRangeId;	//<锁定、范围、区域扫描模式下，当前单帧超出扫描范围点的id

	//BaseTriMesh* _showMesh;//fusion后用于显示的网格
	std::vector<float>* _vertexsWeight;//网格顶点权重
	int _validVertexsNum;//网格有效顶点数量
	int _validFacesNum; //网格有效面片数量
	std::vector<int>* _changeVertexId; //改变的顶点Id
	std::vector<int>* _changeFaceId; //改变的面片Id
	std::vector<int>* _AIFlag; //网格AI信息

	int	_currRegionIndex;	//<练习模式下，当前扫描区域是否扫描完成
};