#ifndef ALGORITHM_ONE_PER_GROUP_PAIR_H
#define ALGORITHM_ONE_PER_GROUP_PAIR_H

#include "../InterFaces/IRunningPairs.h"
#include "../RegistrationObject.h"

	class IGrouper;

	// 每次重新计算所有帧对，每一帧与特定组只会有一个运行帧对（特定组中最解决该帧的帧）。
	class OnePerGroupPair : public RegistrationObject, public IRunningPairs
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
		struct PairBuildStats;
		void get_range_image_pairs(const std::vector<int>& group1, const std::vector<int>& group2,
			std::vector<std::pair<int, int>>& pairs, std::vector<double>& distances, PairBuildStats* stats = nullptr);

	protected:
		Option opt;
		std::shared_ptr<std::vector<PairInfo>> m_pairs;	//< 与 m_default 共享这个主要数据成员
		IRunningPairs* m_default = 0;
		IFinder* m_finder = 0;
		IGrouper* m_grouper = 0;
		std::vector <std::vector<int>> m_neighbors;
	};

#endif 
