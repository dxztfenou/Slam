#ifndef ALGORITHM_NULL_GROUP_CUT_H
#define ALGORITHM_NULL_GROUP_CUT_H

#include "../InterFaces/IGroupCut.h"
#include "../RegistrationObject.h"

	class NullGroupCut : public RegistrationObject, public IGroupCut
	{
	public:
		NullGroupCut(RegistrationObject* parent = nullptr);
		/*---------------------implement of IGroupCut-------------------------*/
		bool is_cutted(int groupId1, int groupId2) override;
		bool update(IGrouper* grouper, IRunningPairs* pairs) override;
		/*---------------------end implement of IGroupCut-------------------------*/
	};

#endif 
