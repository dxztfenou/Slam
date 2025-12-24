#ifndef ALGORITHM_TEETH_SCAN_GROUPER_H
#define ALGORITHM_TEETH_SCAN_GROUPER_H

#include "DefaultGrouper.h"
#include "../RegistrationObject.h"
#include <RigidMatrix.h>
#include <Image.h>
#include <RangeData.h>
#include <map>

	class IFinder;
	// 原理：时间序上相邻的帧如果满足一定约束，则归为一组。是固定分组
	class TeethScanGrouper : public RegistrationObject, public IGrouper
	{
	public:
		struct Option
		{
			Option()
			{
			}
			//用来控制删帧的
			DefaultGrouper::Option defaultOption;

			//用来初始化分组的
			double adjPairNumThr = 0;
			double adjMeanDisThr = 0;
			double centerDiffThr = 0;
			double angleDiffThr = 0;
			double maxDistance = 0;
		};
		TeethScanGrouper() = delete;
		/**	@brief			初始化分组，只能调用一次
		*	@param[in]		RTs					相机坐标系到空间坐标系
		*	@param[in]		cams				相机参数
		*	@param[in]		finder				帧之间相交判定
		*	@param[in]		opt					参数
		*	@param[in]		parent				父对象
		*	@return			int
		*/
		TeethScanGrouper(const std::vector<RigidMatrix>& RTs, 
			IFinder* finder,
			Option opt, 
			RegistrationObject* parent = 0,
			const std::vector<std::vector<int>>* pregrouped = nullptr);
		TeethScanGrouper(const std::vector<RigidMatrix>& RTs,
			IFinder* finder,
			const std::vector<bool>& validFlag,
			Option opt,
			RegistrationObject* parent = 0,
			const std::vector<std::vector<int>>* pregrouped = nullptr);
		
		//override 代理模式
		const std::vector<Eigen::Vector3d>& centers() override;
		int update_center(IFinder* finder) override;
		const std::vector<std::vector<int>>& group_info() override;
		bool check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions) override;
		bool update_groups(const std::vector<std::vector<int>>& regions) override;
		std::set<int> deleted_frames() override;

	protected:
		Option opt;
		IGrouper* grouper = 0;
	};


#endif 
