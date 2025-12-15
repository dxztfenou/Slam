#ifndef SN3D_ALGORITHM_SN3D_FAST_RUNNING_PAIRS_H
#define SN3D_ALGORITHM_SN3D_FAST_RUNNING_PAIRS_H

#include "../InterFaces/IRunningPairs.h"
#include "../RegistrationObject.h"

namespace Sn3DAlgorithm
{
	class IGrouper;

	// 快速点对
	class SN3D_REGISTRATION_CLASS FastRunningPairs : public RegistrationObject, public IRunningPairs
	{
	public:
		struct Option
		{
			double camDotVal = 0.7;		//< 相机法向约束
			double fastPairInGroupDisThre = 20.0;
			bool skipZeroGroup = false;
		};
		struct DTP{
			Eigen::Vector3d dir;
			Eigen::Vector3d top;
			Eigen::Vector3d pos;
		};

		FastRunningPairs() = delete;
		FastRunningPairs(IFinder* finder, IGrouper* grouper, Option opt, const sn_vector<std::pair<int, int>>& chainPairs, RegistrationObject* parent = 0);

		// 直接使用了m_default的实现
		bool has_next() override;
		int next_buf(PairInfo** ppInfo, int num) override;
		int pairs_size() override;
		bool reset() override;
		// 这个类实现了update
		bool update(IFinder* finder, IGrouper* grouper) override;

	protected:
		int gen_running_pairs(IFinder* finder, IGrouper* grouper, bool skipZeroGroup);
		void gen_neighbors(IFinder* finder, IGrouper* grouper);

	protected:
		Option opt;
		std::shared_ptr<sn_vector<PairInfo>> m_pairs;	//< 与 m_default 共享这个主要数据成员
		IRunningPairs* m_default = 0;
		IFinder* m_finder = 0;
		IGrouper* m_grouper = 0;
		sn_vector <sn_vector<int>> m_neighbors;
	};
	
}// namespace Sn3DAlgorithm

#endif // SN3D_ALGORITHM_SN3D_FAST_RUNNING_PAIRS_H
