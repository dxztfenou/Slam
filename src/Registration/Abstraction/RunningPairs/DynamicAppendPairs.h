#ifndef ALGORITHM_DYNAMIC_APPEND_PAIRS_H
#define ALGORITHM_DYNAMIC_APPEND_PAIRS_H

#include "../InterFaces/IRunningPairs.h"
#include "../RegistrationObject.h"

	class IGrouper;

	// 动态添加运行帧对。
	class DynamicAppendPairs : public RegistrationObject, public IRunningPairs
	{
	public:
		struct Option
		{
			double camDotVal = 0.7;		//< 相机法向约束
			bool skipZeroGroup = false;
			bool noRefCheck = false;
			bool alWaysUseAllCorrType = false;
			double searchRadius = 35.0;	//< 跨组帧对搜索半径 [1.0, 4.0]，0 会导致约束大量缺失
		};
		struct DTP{
			Eigen::Vector3d dir;
			Eigen::Vector3d top;
			Eigen::Vector3d pos;
		};

		DynamicAppendPairs() = delete;
		DynamicAppendPairs(IFinder* finder, IGrouper* grouper, Option opt, RegistrationObject* parent = 0);

		// 直接使用了m_default的实现
		bool has_next() override;
		int next_buf(PairInfo** ppInfo, int num) override;
		int pairs_size() override;
		bool reset() override;
		// 这个类实现了update
		bool update(IFinder* finder, IGrouper* grouper) override;

	protected:
		int gen_running_pairs(IFinder* finder, IGrouper* grouper, bool append, bool skipZeroGroup);
		void gen_neighbors(IFinder* finder, IGrouper* grouper);

	protected:
		Option opt;
		std::shared_ptr<std::vector<PairInfo>> m_pairs;	//< 与 m_default 共享这个主要数据成员
		std::vector<PairInfo> m_rejected;
		IRunningPairs* m_default = 0;
		IFinder* m_finder = 0;
		IGrouper* m_grouper = 0;
		std::vector <std::vector<int>> m_neighbors;
	};

#endif 
