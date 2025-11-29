#include "ContinuousRegistration.h"
#include "ContinuousRegistrationTestImp.h"

ContinuousRegistration::Instance ContinuousRegistration::create_test(
	ContinuousRegistration::CallBackEx callBack, ContinuousRegistration::Version_e /*version*/, ContinuousRegistration::Option /*opt*/)
{
	return Instance(new RegContinousInfoTestImp(callBack));
}

// 这是对 ContinuousRegistration::create 的重载，用于创建临时测试实例。
ContinuousRegistration::Instance ContinuousRegistration::create(
	ContinuousRegistration::CallBack callBack, ContinuousRegistration::Version_e version, ContinuousRegistration::Option opt)
{
	return create_test(callBack, version, opt);
}