#ifndef SN3D_ALGORITHM_SN3D_ONE_PER_GROUP_PAIR_H
#define SN3D_ALGORITHM_SN3D_ONE_PER_GROUP_PAIR_H

#include "../InterFaces/IRunningPairs.h"
#include "../RegistrationObject.h"

namespace Sn3DAlgorithm
{
	class IGrouper;

	// 每次重新计算所有帧对，每一帧与特定组只会有一个运行帧对（特定组中最解决该帧的帧）。
	class SN3D_REGISTRATION_CLASS OnePerGroupPair : public RegistrationObject, public IRunningPairs
	{
	public:
		struct Option
		{
			double camDotVal = 0.7;		//< 相机法向约束
		};

		OnePerGroupPair() = delete;
		OnePerGroupPair(IFinder* finder, IGrouper* grouper, Option opt, RegistrationObject* parent = 0);

		// 直接使用了m_default的实现
		bool has_next() override;
		int next_buf(PairInfo** ppInfo, int num) override;
		int pairs_size() override;
		bool reset() override;
		// 这个类实现了update
		bool update(IFinder* finder, IGrouper* grouper) override;

	private:
		void get_range_image_pairs(const sn_vector<int>& group1, const sn_vector<int>& group2, sn_vector<std::pair<int, int>>& pairs);

	protected:
		Option opt;
		std::shared_ptr<sn_vector<PairInfo>> m_pairs;	//< 与 m_default 共享这个主要数据成员
		IRunningPairs* m_default = 0;
		IFinder* m_finder = 0;
		IGrouper* m_grouper = 0;
		sn_vector <sn_vector<int>> m_neighbors;
	};
	
}// namespace Sn3DAlgorithm

#endif // SN3D_ALGORITHM_SN3D_ONE_PER_GROUP_PAIR_H
