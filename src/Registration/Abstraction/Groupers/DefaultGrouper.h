#ifndef ALGORITHM_DEFAULT_GROUPER_H
#define ALGORITHM_DEFAULT_GROUPER_H

#include "../InterFaces/IGrouper.h"
#include "FixedGrouper.h"
#include "../RegistrationObject.h"

	class IFinder;
	// 默认分组是固定分组，并可选择支持/不支持多通
	class DefaultGrouper : public RegistrationObject, public FixedGrouper
	{
	public:
		struct Option
		{
			bool supportMultiRegion = false;		//< 是否支持多通
			
			//删除帧在supportMultiRegion为false时生效
			double maxDeleteFrameRate = 0.1;		//< 最多删掉多少比例的帧，为负时不生效 (-infinite, 0.5]
			int maxDeleteFrameNum = -1;				//< 最多删掉多上帧，为负时不生效(-infinite, +infinite)
		};
		DefaultGrouper() = delete;
		//默认构造函数，每一组都只有一帧,Option不可改变
		DefaultGrouper(IFinder* finder, Option opt, RegistrationObject* parent = 0);
		DefaultGrouper(IFinder* finder, const std::vector<bool>& validFlag, Option opt, RegistrationObject* parent = 0);
		//强制指定分组信息
		DefaultGrouper(IFinder* finder, const std::vector<std::vector<int>>& groupInfo, Option opt, RegistrationObject* parent = 0);
		//reimplement
		bool is_accepted(const std::vector<std::vector<int>>& regions) override;
		bool update_groups(const std::vector<std::vector<int>>& regions) override;

	protected:
		Option opt;
		int m_totalFrameSize = -1;
	};

	class NullGrouper : public RegistrationObject, public IGrouper
	{
	public:
		NullGrouper(RegistrationObject* parent = 0);

		const std::vector<Eigen::Vector3d>& centers() override;
		int update_center(IFinder* finder) override;
		const std::vector<std::vector<int>>& group_info() override;
		bool check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions) override;
		std::set<int> deleted_frames() override;
		bool update_groups(const std::vector<std::vector<int>>& regions) override;

	private:
		std::vector<Eigen::Vector3d> nullCenter;
		std::vector<std::vector<int>> nullGroup;
		std::set<int> nullSet;
	};

#endif
