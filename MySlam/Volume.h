#pragma once
#include "CameraInParam.h"
#include "FusionTsdf.hpp"
#include "RigidMatrix.h"
#include "MiddleTree.h"
#include "LeafTSDFTeeth.h"
#include "FusionAttach.hpp"
#include "CloudForParallel.h"
#include <tbb/concurrent_vector.h>

struct Volume
{
	Volume& operator=(const Volume& other)
	{
		if (!_pFusion) {
			_pFusion = new FusionTsdf<LeafTSDFTeeth>(other._pFusion->get_treeDepth(), other._pFusion->get_pointDis(), 1.5,/*5*/3, other._pFusion->get_code_Num(), 1, 7, 20U, true);
		}

		*_pFusion = *other._pFusion;
		_rtRecord = other._rtRecord;
		_changeIdTbb.clear(); _changeIdTbb.reserve(1e6);
		_changeMTreeNodeIdTbb.clear();
		_changeMTreeNodeIdTbb.reserve(1e6);

		return *this;
	}

	void ini_Volume(const int treeDepth, const float pointDis, const int codeNum)
	{
		_pFusion = new FusionTsdf<LeafTSDFTeeth>(treeDepth, pointDis, 1.5, /*5*/3, codeNum, 1, 7, 20U, true);//reeDepth, pointDis, 1.5, 5, codeNum
		//_fusionMarchingCube = new Fusion::Realtime_Marching_Cube<LeafTSDFTeeth>(100000, 500000, 200000, codeNum, false);///<现在建了两个场，一般情况下一口牙也就20万~30万的网格，所以现在只搞500000个网格就很够了。
		_pFusionshow = new FusionAttach<LeafTSDFTeeth>();
		_cloudparashow = new CloudForParallel;
		_cloudparashow->ini(500, 200000, 200000);
		_changeIdTbb.clear(); _changeIdTbb.reserve(1e6);
		_rtRecord.clear();
		_changeMTreeNodeIdTbb.clear();
		_changeMTreeNodeIdTbb.reserve(1e6);
	}

	~Volume()
	{
		if (_pFusion != NULL)
		{
			delete _pFusion; _pFusion = NULL;
		}

		if (_cloudparashow)
		{
			delete _cloudparashow;
			_cloudparashow = nullptr;
		}

		if (_pFusionshow)
		{
			delete _pFusionshow;
			_pFusionshow = nullptr;
		}

		reset_rtRecord_and_changeId();
	}

	//初始化 树节点更新信息  位置信息。
	void reset_rtRecord_and_changeId()
	{
		_changeIdTbb.clear();
		_rtRecord.clear();
		_changeMTreeNodeIdTbb.clear();
	}

	//初始化 清洗整颗树信息 树节点更新信息  位置信息,整棵树的树结构也被初始化
	void reset()
	{
		_pFusion->reset();
		reset_rtRecord_and_changeId();
		//_fusionMarchingCube->reset();
	}

	//初始化 清洗整颗树信息 保持之前的树结构，把位置和volumeID清洗干净,只是把之前的相关信息清洗掉
	void reset_clean()
	{
		//("Volume reset clean");
		_pFusion->reset_leaf();
		reset_rtRecord_and_changeId();
		//_fusionMarchingCube->clean();
	}

	//清楚树中没有锁定的节点
	void reset_clean_without_lock()
	{
		//("Volume reset clean without lock");
		//vector<int> delVertexIndexOfMesh;
		//delVertexIndexOfMesh.reserve(_fusionMarchingCube->_meshshow.get_vaild_meshnum_vert());
		//_pFusion->delete_leaf_without_lock(delVertexIndexOfMesh);
		reset_rtRecord_and_changeId();

		//不删除整个网格，标记删除非锁定区域网格的顶点和面片
		//_fusionMarchingCube->clean();
		//BaseTriMesh& mesh = _fusionMarchingCube->_meshshow.get_mesh();

		//VertFaceList& vertFace = _fusionMarchingCube->_vert_face_list;
		//const vector<VertFaceList::IntAndLock>& v2f = vertFace.get_v2f();
		//const vector<int>& f2f = vertFace.get_f2f();
		//for (int vId : delVertexIndexOfMesh)
		//{
		//	mesh.get_vFlag(vId).Deleted = true;
		//	//标记删除顶点相关的面片
		//	int v2fId = v2f[vId]._idx;
		//	while (v2fId >= 0) {
		//		int fId = v2fId / 3;
		//		mesh.get_fFlag(fId).Deleted = true;
		//		v2fId = f2f[v2fId];
		//	}
		//}
	}

	void reset_code_Num(const int codeNum)
	{
		_pFusion->reset_code_Num(codeNum);
		//_fusionMarchingCube->reset_code_Num(codeNum);
	}

	void set_pFusion_texParam(const int texSampleRata, const RigidMatrix& cam2texRT, 
		const CameraInParam& texCamPar, const Eigen::Vector2i& texImgSize,
		const Eigen::Vector3f& moulageColor)
	{
		_pFusion->set_tex_params(texSampleRata, cam2texRT, texCamPar, texImgSize, moulageColor);
	}

	FusionTsdf<LeafTSDFTeeth>* _pFusion;//融合类指针
	tbb::concurrent_vector<int>_changeIdTbb;//用于标记那些被更新过需要在显示阶段被显示的体块
	std::vector<RigidMatrix>_rtRecord;//记录所有相机位置的对象
	//Fusion::Realtime_Marching_Cube<LeafTSDFTeeth>*_fusionMarchingCube;
	FusionAttach<LeafTSDFTeeth>* _pFusionshow;
	CloudForParallel* _cloudparashow;
	tbb::concurrent_vector<MiddleTree::middleTreeNode*> _changeMTreeNodeIdTbb;//新的融合，记录改变的中间树结点
};

typedef Volume volume, *volumePointer;
