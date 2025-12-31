#ifndef ALGORITHM_REGISTRATION_IN_GROUP_REGISTRATION_H
#define ALGORITHM_REGISTRATION_IN_GROUP_REGISTRATION_H
#include <vector>
	class IGrouper;
	class IFinder;
	//组内优化
	class InGroupRegistration
	{
	public:
		InGroupRegistration(IFinder* finder, IGrouper* grouper);
		void process_ingroup(bool useTbb, bool slideCheck, bool useRef = false, double refWeight = 0.3, int iterNum = 5, int dumpStartId = -1, bool dumpOnce = true);
		void process_ingroup(int cloudConnectedSize, bool useTbb, double refWeight, int iterNum, int dumpStartId = -1);
		int dump_id();

	protected:
		void process_once(const std::vector<bool>& slideFlag, bool useRef = false);
	private:
		IFinder* finder;
		IGrouper* grouper;
		bool useTbb;
		bool slideCheck;
		double refWeight;
		int cloudConnectedSize = -1;
		int dumpId = 0;
		std::vector<float> errs;
	};


#endif //ALGORITHM_REGISTRATION_IN_GROUP_REGISTRATION_H
