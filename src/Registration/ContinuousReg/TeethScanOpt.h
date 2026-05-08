#ifndef ALGORITHM_REGISTRATION_TEETH_SCAN_OPT_H
#define ALGORITHM_REGISTRATION_TEETH_SCAN_OPT_H

#include <common/commonTool.h>
#include <common/nearestSearch.h>
#include <RangeImage.h>
#include <BoundingBox.h>
#include "../Abstraction/Finders/FinderForRangeImage.h"

#include <stdio.h>
#include <set>

	class RegProcessCallBack;

	///人体扫描的全局优化
	class TeethScanOpt
	{
	public:
		TeethScanOpt();

		void set_simpleRate(int r) { _simpleRate = r; }
		void set_maxDistance(double maxD) {
			assert(maxD > 0);
			_maxDistance = maxD;
		}
		void set_center_diff_thr(double c) { _centerDiffThr = c; }
		void set_angle_diff_thr(double a) { _angleDiffThr = a; }
		void set_adj_mean_dis_thr(double a) { _adjMeanDisThr = a; }
		void set_delete_thr(double d) { _deleteThr = d; }
		void set_mode(bool b){ _accrateMode = b; }
		void set_leastNum(int num){ _leastNum = num; }
		void set_adj_pair_num_thr(int num) { _adjPairNumThr = num; }

		RetVal registration(const std::vector<const RangeImage*>& datas, std::vector<RigidMatrix>& deltaRigids, std::vector<bool>& isDel, RegProcessCallBack* callBack, const FinderForRangeImage::ImageExtraInfo* extraInfo);
	
	protected:
	
	    int     m_maxIter;			///< 最大迭代次数.默认值50
		double  m_infoConverge;		///< 迭代收敛值（点对ERROR）.默认值0.0
		//优化参数
		double	_percentage;		///< 对应点 使用率。默认值90
		double  _normProduct;   ///<视角与法向的夹角。默认值0.7
		int     _simpleRate;    ///<简化比例。默认值5
		double  _maxDistance;		///< 最大距离阀值。默认值5
		double _deleteThr;       ///<删除的单片数目不能超过百分之该值。默认值10
		double _refWeight;      ///<标志点占普通点的权重
		bool   _accrateMode;	///<找点方式
		int    _leastNum;		///<至少迭代多少次

		//分组参数
		double _centerDiffThr; ///< 重心变化阈值。默认值90
		double _angleDiffThr; //< 相机朝向角度阈值 (角度制).默认值60
		double _adjMeanDisThr; ///<相邻帧平均点距阈值.默认值0.5
		int _adjPairNumThr;  ///<相邻帧关联点对数.默认值10
		

		std::vector<const RangeImage*> _datas; ///<被全局优化的数据
		std::vector<Eigen::MatrixXi> _maps;   ///< 数据的点位置map
		std::vector<BoundingBox> _localBoxs; ///< 数据的局部包围盒
		std::vector<Eigen::Vector3f> _localCenter; ///<数据的局部重心
	};



#endif
