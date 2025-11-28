#include "RegistrationInclude.h"
#include "ContinuousRegistrationTestImp.h"

namespace Algorithm
{
	ContinuousRegistration::Instance ContinuousRegistration::create_test(
		CallBackEx callBack, Version_e /*version*/, Option /*opt*/)
	{
		return Instance(new RegContinousInfoTestImp(callBack));
	}
}

