#ifndef ALGORITHM_EXTREME_GROUPER_H
#define ALGORITHM_EXTREME_GROUPER_H

#include "DefaultGrouper.h"
#include "../RegistrationObject.h"
#include <common/baseType/RigidMatrix.h>
#include <common/baseType/Image.h>

	class IFinder;
	// 根据相机位置分组
	class ExtremeGrouper : public RegistrationObject, public IGrouper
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
			double kRadius = -1;		// 每一组大概多少帧
			double minDradius = 4.0;	// 至少分组
			int minCorrPointNum = 10;	// 至少多少对应点
			double errThre = 0.5;		// 组内帧的误差阈值
			double maxThre = 999.0;		// 对应点最大误差
			double dotVal = 0.5;		// 组内帧的法向阈值
			double initPlus = -1;

			bool silence = false;
			bool sort = false;
			bool noDeltaRT = true;
			bool refCheck = false;
			int refCheckN = 3;
		};
		ExtremeGrouper() = delete;
		/**	@brief			初始化分组，只能调用一次
		*	@param[in]		RTs					相机坐标系到空间坐标系
		*	@param[in]		cams				相机参数
		*	@param[in]		finder				帧之间相交判定
		*	@param[in]		opt					参数
		*	@param[in]		parent				父对象
		*	@return			int
		*/
		ExtremeGrouper(const std::vector<RigidMatrix>& RTs,
			const std::vector<CameraInParam>& cams,
			IFinder* finder,
			Option opt, 
			RegistrationObject* parent = 0,
			const std::vector<std::vector<int>>* pregrouped = nullptr);
		/**	@brief			初始化分组，只能调用一次
		*	@param[in]		RTs					相机坐标系到空间坐标系
		*	@param[in]		cams				相机参数
		*	@param[in]		finder				帧之间相交判定
		*	@param[in]		validFlag			有效的帧
		*	@param[in]		opt					参数
		*	@param[in]		parent				父对象
		*	@return			int
		*/
		ExtremeGrouper(const std::vector<RigidMatrix>& RTs,
			const std::vector<CameraInParam>& cams,
			IFinder* finder,
			const std::vector<bool>& validFlag,
			Option opt,
			RegistrationObject* parent = 0,
			const std::vector<std::vector<int>>* pregrouped = nullptr,
			bool useRefWithId = false);

		//override 代理模式
		const std::vector<Eigen::Vector3d>& centers() override;
		int update_center(IFinder* finder) override;
		const std::vector<std::vector<int>>& group_info() override;
		bool check_connections(const std::vector<std::vector<bool>>& connections, std::vector<std::vector<int>>& regions) override;
		bool update_groups(const std::vector<std::vector<int>>& regions) override;
		std::set<int> deleted_frames() override;

	private:
		void init(const std::vector<RigidMatrix>& RTs,
			const std::vector<CameraInParam>& cams,
			IFinder* finder,
			const std::vector<bool>& validFlag,
			Option opt,
			const std::vector<std::vector<int>>*,
			bool useRefWithId = false);

	protected:
		Option opt;
		IGrouper* grouper = 0;
	};

#endif 
