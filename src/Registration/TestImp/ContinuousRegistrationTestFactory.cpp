#include "ContinuousRegistration.h"
#include "ContinuousRegistrationTestImp.h"

ContinuousRegistration::Instance ContinuousRegistration::create_test(
	ContinuousRegistration::CallBackEx callBack, ContinuousRegistration::Version_e /*version*/, ContinuousRegistration::Option opt)
{
	return Instance(new RegContinousInfoTestImp(callBack, opt));
}

// 对于 ContinuousRegistration::create 的实现，暂时使用测试实现
ContinuousRegistration::Instance ContinuousRegistration::create(
	ContinuousRegistration::CallBack callBack, ContinuousRegistration::Version_e version, ContinuousRegistration::Option opt)
{
	return create_test(callBack, version, opt);
}