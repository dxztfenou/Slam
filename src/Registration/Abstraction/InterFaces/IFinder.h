#ifndef ALGORITHM_IFINDER_H
#define ALGORITHM_IFINDER_H

#include <set>
#include <Eigen/Core>
#include <RigidMatrix.h>
#include <map>
#include <mutex>
#include <common/AlignedStruct.h>
#include <array>
#include "ErrorType.h"
#include <common/memory/MemFunc.h>

namespace RegistrationTest
{
	class ICloud;
}

	class FinderBuffer;

	// 抽象找点，部分接口需要线程安全
	class IFinder
	{
	public:
		typedef struct IFinderOutput
		{
			std::array<AlignedVecForAvx<Eigen::Vector4d>, 3> pAndDPAndDnorm;
			std::vector<float> weights;

			bool has_weight() const { return pAndDPAndDnorm.size() == weights.size() && weights.size() > 0; }

			void clear() { for (auto& data : pAndDPAndDnorm)data.clear(); weights.clear(); }
			AlignedVecForAvx<Eigen::Vector4d>& operator[](int id){ return pAndDPAndDnorm[id]; }
			const AlignedVecForAvx<Eigen::Vector4d>& operator[](int id) const{ return pAndDPAndDnorm[id]; }

			AlignedVecForAvx<Eigen::Vector4d>& at(int id){ return pAndDPAndDnorm[id]; }
			const AlignedVecForAvx<Eigen::Vector4d>& at(int id) const{ return pAndDPAndDnorm[id]; }
		}Output;
		virtual ~IFinder(){};

		// 返回所有支持的类型
		virtual std::set<CorrPointType> support_types() = 0;

		// 是否支持特定类型
		virtual bool support_type(CorrPointType t);

		// 两帧间是否有对应点，相对于get_corr_points_d较快。类型为 CorrPointClass_e::CLASS_CLOUD。不改变成员的情况下必须线程安全
		virtual bool has_connection(int site1, int site2) = 0;
		
		// get_corr_points_d是否需要缓存。不需要时，调用时不传入缓存。需要时，调用方可提供也可不提供
		virtual bool need_buffer() = 0;

		/**	@brief			获取数据
		*	@param[in]		siteid1				site1的id，注意不是groupId
		*	@param[in]		siteid2				site2的id，注意不是groupId
		*	@param[in]		t					见CorrPointType
		*	@param[out]		datas				TYPE_DIS时为对应点，datas的大小必须不小于2；TYPE_NORMAL_DIS时为对应点以及方向，datas的大小必须不小于3
												第一维表示点集，含义依次是：源点、目标点、目标法向（归一化）
		*	@param[in]		buffer				如果计算对应点需要用到比较大的缓存，则使用这个参数。注意，只有再need_buffer为false时，这个量始终为0
		*	@note			不改变成员的情况下必须线程安全
		*	@return			int					非0表示失败
		*/
		virtual int get_corr_points_d(int siteid1, int siteid2, CorrPointType t, Output& datas, FinderBuffer& pbuffer) = 0;

		/**	@brief			计算误差，有默认实现
		*	@param[in]		datas				详情见get_corr_points_d的定义
		*	@param[in]		t					见CorrPointType
		*	@param[in]		weights				权重
		*	@note			不改变成员的情况下必须线程安全
		*	@note			注意：计算的是总误差，而不是均值。(省掉除法)
		*	@note			权重不可为空
		*	@return			double				误差
		*/
		virtual double cal_error_value_d(const Output& datas, CorrPointErrorType_e t, const std::vector<double>& weights) = 0;

		/**	@brief			更新rt
		*	@param[in]		frameid				帧号
		*	@param[in]		deltaRt				增量RT
		*	@note			每次迭代后会调用这个接口更新rt
		*	@return			int					非0表示失败
		*/
		virtual int update_delta_rt(int frameid, const RigidMatrix& deltaRt) = 0;

		/**	@brief			更新rt
		*	@param[in]		frameid				帧号
		*	@param[in]		rt					RT
		*	@return			int					非0表示失败
		*/
		virtual int set_rt(int frameid, const RigidMatrix& rt) = 0;

		/**	@brief			更新搜索半径
		*	@param[in]		radius				搜索半径
		*	@return			int					非0表示失败
		*/
		virtual int update_search_radius(double radius) = 0;

		/**	@brief			更新找点比例
		*	@param[in]		percentage			取值[50-100]
		*	@note			如果不支持，返回0即可
		*	@return			int					非0表示失败
		*/
		virtual int update_percentage(double percentage) = 0;

		/**	@brief			获取Delta RT
		*	@param[in]		frameid				帧号
		*	@return			RigidMatrix			相对于拼接开始时的增量RT
		*/
		virtual RigidMatrix get_delta_rt(int frameid) = 0;

		/**	@brief			返回初始中心位置
		*	@param[in]		frameid				帧号
		*	@note			返回的是帧的当前重心(考虑了DeltaRT)
		*	@return			Eigen::Vector3d		重心
		*/
		virtual Eigen::Vector3d center(int frameid) = 0;

		/**	@brief			返回帧半径（大致）
		*	@param[in]		frameid				帧号
		*	@return			double				帧半径
		*/
		virtual double frame_radiaus(int frameid) = 0;

		/**	@brief			frame size
		*	@return			int					总帧数
		*/
		virtual int frame_size() = 0;

		/**	@brief			更新点对
		*	@return			int					0表示成功
		*	@note			为另一种找点方式提供接口，不是必须实现的接口
		*/
		virtual int init_corr_points(){ return 0; }

		// dump支持
		virtual RegistrationTest::ICloud* to_cloud(){ return nullptr; }
	};


	inline bool IFinder::support_type(CorrPointType t)
	{
		auto types = support_types();
		bool ret = types.find(t) != types.end();
		return ret;
	}

#include "IFinder.inl"

#endif 
