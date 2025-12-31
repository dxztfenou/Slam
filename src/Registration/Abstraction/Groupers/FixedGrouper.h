#ifndef ALGORITHM_FIXED_GROUPER_H
#define ALGORITHM_FIXED_GROUPER_H

#include "../InterFaces/IGrouper.h"
#include "../RegistrationObject.h"

	// 固定分组，实现 check_connections 和 deleted_frames 这两个接口。
	class FixedGrouper : public IGrouper
	{
	public:

		/*--------------------- IGrouper ------------------------*/
		const std::vector<Eigen::Vector3d>& centers() override;
		int update_center(IFinder* finder) override;
		const std::vector<std::vector<int>>& group_info() override;
		//调用is_accepted来判断返回值
		bool check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions) override;
		std::set<int> deleted_frames() override;
		/*-------------------- end IGrouper ---------------------*/

		// check_connections 会调用这个接口来判断区域是否可接受。
		virtual bool is_accepted(const std::vector<std::vector<int>>& regions) = 0;

	protected:
		std::vector<Eigen::Vector3d> m_groupCenters;	//< 组中心
		std::vector<std::vector<int>> m_groupInfo;		//< 分组信息
		std::set<int> m_deletes;						//< 已删除的帧

	public:
		static int compute_region(int groupSz, const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions);
	};


#endif 
