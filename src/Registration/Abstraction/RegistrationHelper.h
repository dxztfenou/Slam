#ifndef ALGORITHM_REGISTRATION_HELPER_H
#define ALGORITHM_REGISTRATION_HELPER_H


// 
// ContinuousReg 使用的功能：
// 1. RegistrationHelper::exec() - 核心配准执行流程
// 2. RegistrationHelper::tbb_run() - 并行执行工具
// 3. RegistrationHelper::ExecOption - 执行选项结构体
//
// 未使用的功能（已删除）：
// - convert_range_data_to_images() - RangeData 转 3DImage（ContinuousReg 使用 RangeImage）
// - create_finder_for_rangedata() - 创建 RangeData Finder（ContinuousReg 使用 FinderForRangeImage）
// - corr_point_of_ref_without_id() - 参考点对应点查找
// - dump_rt_to_vec() - 调试用 RT 转 vector
// - calc_models_average_distance() 的 AlignedCloud 版本 - 未使用
// - remove_finder_delta_rt() - 移除 Finder delta RT
// - simple_pair_ref_reg() - 简单配对配准
// - simple_pair_ref_reg_ordered() - 有序简单配对配准

#include <common/baseType/Traits.h>
#include "InterFaces/IFinder.h"
#include "InterFaces/IGrouper.h"
#include "InterFaces/IRegistration.h"
#include "InterFaces/IMatSolver.h"
#include "InterFaces/IRunningPairs.h"
#include "InterFaces/IConverge.h"
#include "InterFaces/IGroupCut.h"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include "ProcessCallback/ProcessCallback.h"
#include "../RegistrationDefines.h"

	class RegistrationHelper
	{
	public:
		// ========== 必须保留：ExecOption 结构体 ==========
		// 用于传递 exec() 的执行参数
		struct ExecOption
		{
			ExecOption(){}
			ExecOption(
				double maxR, double minR = -1.0, 
				RegProcessCallBack* p = nullptr,
				RegistrationObject* logObj = nullptr, 
				std::vector<std::vector<int>>* pRegion = nullptr,
				std::function<bool(void)> interrup = nullptr,
				bool reduceGlobalSift = false)
				:maxRadius(maxR), minRadius(minR), callBack(p), logObj(logObj), pRegion(pRegion), interrup(interrup), reduceGlobalSift(reduceGlobalSift){}

			double maxRadius = 2.0;
			double minRadius = -1.0;
			RegProcessCallBack* callBack = nullptr;
			RegistrationObject* logObj = nullptr;
			std::vector<std::vector<int>>* pRegion = nullptr;
			std::function<bool(void)> interrup;
			double decreaseTime = 5.0;
			bool reduceGlobalSift = false;
		};

		// ========== 必须保留：exec() 核心配准流程 ==========
		// ContinuousReg 中多处调用（第1798, 2155, 2324, 2757, 2973行）
		static RetVal exec(IRegistration* matGen,
			IGrouper* grouper, 
			IFinder* finder, 
			IRunningPairs* pairs,
			IGroupCut* groupCut,
			IMatSolver* solver, 
			IConverge* con, 
			ExecOption opt = ExecOption(),
			double* err = nullptr);

		// ========== 必须保留：tbb_run() 并行执行工具 ==========
		// ContinuousReg 中调用（第3115行）
		/**	@brief			对tbb使用的内核数作了限制
		*	@param[in]		start				起始索引
		*	@param[in]		end					结束索引
		*	@param[in]		func				要运行的对象
		*	@param[in]		k					要使用的核心数，不大于0时由API决定具体数量
		*	@return			int
		*/
		static int default_thread_num();
		static int tbb_run(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k = -1);
		static int tbb_run_with_buf(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t, int)> func, int k = -1);
		static int tbb_run(int dim, uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k = -1);

		// ========== 内部使用：gen_seed() ==========
		// 被 calc_models_average_distance() 使用（生成随机种子）
		/** @breif			根据特征值生成随机种子
		 *	@param[in]		feature				特征值
		 *	@return			int					随机数种子
		 */
		static unsigned int gen_seed(uint64_t feature);

		// ========== 内部使用：point_to_matrix() ==========
		// 只在 exec() 内部使用（reduceGlobalSift 功能）
		// 如果 ContinuousReg 不使用 reduceGlobalSift，可以删除
		static RigidMatrix point_to_matrix(const VectorRef<Eigen::Vector3d> p1s, const VectorRef<Eigen::Vector3d> r1s, bool& status, RigidMatrix initPos, int num = 1, double* pV = nullptr);

		// ========== 必须保留：calc_models_average_distance() ==========
		// 虽然不在 ContinuousReg 中直接调用，但被 FinderForRangeImage 使用
		// FinderForRangeImage::init() 中调用（第733行），用于计算 m_meanDis 和 m_meanThre
		// m_meanThre 用于找对应点时的距离阈值判断（第1032行）
		static float calc_models_average_distance(
			const std::vector<const RangeImage *>& rangeModels,
			const std::vector<const Eigen::MatrixXi*>& maps);

		// ========== 已删除的功能 ==========
		// 以下功能 ContinuousReg 未使用，已删除：
		// - convert_range_data_to_images() - RangeData 转 3DImage
		// - create_finder_for_rangedata() - 创建 RangeData Finder
		// - corr_point_of_ref_without_id() - 参考点对应点查找
		// - dump_rt_to_vec() - 调试用 RT 转 vector
		// - calc_models_average_distance() 的 AlignedCloud 版本 - 未使用
		// - remove_finder_delta_rt() - 移除 Finder delta RT
		// - simple_pair_ref_reg() - 简单配对配准
		// - simple_pair_ref_reg_ordered() - 有序简单配对配准
	};

#endif //
