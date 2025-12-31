#ifndef ALGORITHM_REGISTRATION_HELPER_H
#define ALGORITHM_REGISTRATION_HELPER_H

#include <Traits.h>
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
#include "GlobalRegistPar.h"
#include <common/AlignedStruct.h>

namespace RegistrationTest{
	class ICloud;
}

class RangeImage;
class RegistrationHelper
{
public:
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
			:maxRadius(maxR), minRadius(minR), callBack(p), logObj(logObj), pRegion(pRegion), interrup(interrup), reduceGlobalSift(reduceGlobalSift) {
		}

		double maxRadius = 2.0;
		double minRadius = -1.0;
		RegProcessCallBack* callBack = nullptr;
		RegistrationObject* logObj = nullptr;
		std::vector<std::vector<int>>* pRegion = nullptr;
		std::function<bool(void)> interrup;
		double decreaseTime = 5.0;
		bool reduceGlobalSift = false;
	};
	// 一个简单的拼接流程实现
	static RetVal exec(IRegistration* matGen,
		IGrouper* grouper, 
		IFinder* finder, 
		IRunningPairs* pairs,
		IGroupCut* groupCut,
		IMatSolver* solver, 
		IConverge* con, 
		ExecOption opt = ExecOption(),
		double* err = nullptr);
		
	static int tbb_run(uint64_t start, uint64_t end, std::function<void(uint64_t, uint64_t)> func, int k = -1);

	/** @breif			根据特征值生成随机种子
		*	@param[in]		feature				特征值
		*	@return			int					随机数种子
		*/
	static unsigned int gen_seed(uint64_t feature);
		
	/// 计算模型点距平均值
	static float calc_models_average_distance(
		const std::vector<const RangeImage *>& rangeModels,
		const std::vector<const Eigen::MatrixXi*>& maps);

	class Deletable
	{
	public:
		virtual ~Deletable() {}
	};
	static std::shared_ptr<Deletable> remove_finder_delta_rt(IFinder* finder);

	static RigidMatrix point_to_matrix(const std::vector<Eigen::Vector3d>& p1s, const std::vector<Eigen::Vector3d>& r1s, bool& status, RigidMatrix initPos, int num = 1, double* pV = nullptr);
};


#endif
