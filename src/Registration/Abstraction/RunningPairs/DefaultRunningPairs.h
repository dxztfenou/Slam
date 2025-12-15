#ifndef ALGORITHM_DEFAULT_RUNNINTPAIRS_H
#define ALGORITHM_DEFAULT_RUNNINTPAIRS_H

#include "../InterFaces/IRunningPairs.h"
#include "../RegistrationObject.h"

	// 这个类实现IRunningPairs中的获取API，传入m_pairs即可。可作为代理或者直接传入一个不变的运行帧对
	class DefaultRunningPairs : public RegistrationObject, public IRunningPairs
	{
	public:
		DefaultRunningPairs() = delete;
		DefaultRunningPairs(int frameSz, std::set<CorrPointType> types, RegistrationObject* parent = 0);
		DefaultRunningPairs(std::shared_ptr<std::vector<PairInfo>> pairs, RegistrationObject* parent = 0);

		// IRunningPairs 的获取部分，已实现
		bool has_next() override;
		int next_buf(PairInfo** ppInfo, int num) override;
		int pairs_size() override;
		bool reset() override;
		
		// DefaultRunningPairs不会update，外部可以通过修改m_pairs实现修改
		bool update(IFinder* finder, IGrouper* grouper) override;
		
	protected:
		std::shared_ptr<std::vector<PairInfo>> m_pairs;		//< 当前运行帧对及类型
		int m_current = 0;
	};

#endif 
