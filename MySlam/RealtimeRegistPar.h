#pragma once
#include "ContinuousRegistration.h"
struct RealtimeRegistPar
{
    bool bEnable; //是否开启实时优化
    ContinuousRegistration::Option opt;
    //是否应用实时优化结果，如果为false,仍进行后场融合，不进行后场切换
    bool isApplayRealtimeReg;
    bool setFlag = false;
};
