#include "NullGroupCut.h"

NullGroupCut::NullGroupCut(RegistrationObject* parent)
	:RegistrationObject(parent)
{

}

bool NullGroupCut::is_cutted(int groupId1, int groupId2)
{
	if (groupId1 == groupId2)
		return true;
	return false;
}

bool NullGroupCut::update(IGrouper* gouper, IRunningPairs* pairs)
{
	return true;
}
