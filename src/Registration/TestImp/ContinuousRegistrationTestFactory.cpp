#include "ContinuousRegistration.h"
#include "ContinuousRegistrationTestImp.h"

ContinuousRegistration::Instance ContinuousRegistration::create_test(
	CallBackEx callBack, Version_e /*version*/, Option /*opt*/)
{
	return Instance(new RegContinousInfoTestImp(callBack));
}