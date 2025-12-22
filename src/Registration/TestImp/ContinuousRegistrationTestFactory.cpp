#include "ContinuousRegistration.h"
#include "ContinuousRegistrationTestImp.h"

// 对于 ContinuousRegistration::create 的实现，使用测试实现
ContinuousRegistration::Instance ContinuousRegistration::create(
	ContinuousRegistration::CallBackEx callBack, ContinuousRegistration::Version_e /*version*/, ContinuousRegistration::Option opt)
{
	return Instance(new RegContinousInfoTestImp(callBack, opt));
}