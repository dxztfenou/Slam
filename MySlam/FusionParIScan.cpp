#include "FusionParIScan.h"

#include "FusionAlgoManagerTeeth.h"

FusionParIScan::FusionParIScan()
{
    _fusionAlgoManager = std::unique_ptr<FusionAlgoManagerTeeth>(new FusionAlgoManagerTeeth());
}

FusionParIScan::FusionParIScan(
    FusionParameter& fusionParam,
    TrackParameter& trackParam,
    CommonParameter& commonParam,
    MAP_FUSION_RESULT_CALLBACK map_success_result_data_callBack
)
    : _fusionParam(fusionParam)
    , _trackParam(trackParam)
    , _commonParam(commonParam)
    , _map_success_result_data_callBack(map_success_result_data_callBack)
{
    _fusionAlgoManager = std::unique_ptr<FusionAlgoManagerTeeth>(new FusionAlgoManagerTeeth());
}

FusionParIScan::~FusionParIScan()
{
}

std::shared_ptr<FusionAlgoManagerTeeth> FusionParIScan::get_fusionAlgoManager()
{
    return std::move(_fusionAlgoManager);
}

bool FusionParIScan::is_leagal() const
{
    return true;
}

void FusionParIScan::set_fusion_param(FusionParameter& fusionParam, TrackParameter& trackParam, CommonParameter& commonParam)
{
    _fusionParam = fusionParam;
    _trackParam = trackParam;
    _commonParam = commonParam;
}

void FusionParIScan::set_mapSuccessResultData_callback(MAP_FUSION_RESULT_CALLBACK map_success_result_data_callBack)
{
    _map_success_result_data_callBack = map_success_result_data_callBack;
}

MAP_FUSION_RESULT_CALLBACK FusionParIScan::get_mapSuccessResultData_callback()
{
    return _map_success_result_data_callBack;
}

void FusionParIScan::set_deleteFramesForResource_callback(SCAN_DELETE_FRAMES_RESOURCE_CALLBACK delete_frames_for_resource_callback)
{
    _delete_frame_for_resource_callback = delete_frames_for_resource_callback;
}

SCAN_DELETE_FRAMES_RESOURCE_CALLBACK FusionParIScan::get_deleteFramesForResource_callback()
{
    return _delete_frame_for_resource_callback;
}

void FusionParIScan::set_realTimeRegPar(bool isEable, ContinuousRegistration::Option& opt, bool isApplayRealTimeReg)
{
    _realTimeRegPar.bEnable = isEable;
    _realTimeRegPar.opt = opt;
    _realTimeRegPar.isApplayRealtimeReg = isApplayRealTimeReg;

    _realTimeRegPar.setFlag = true;
}

void FusionParIScan::set_deleteIsLandPara(int rayCastDeleteNoiseFreq, int showDataDeleteIslandFreq, int showDataDeleteIslandNumTH)
{
    _deleteIsLandPara.rayCastDeleteNoiseFreq = rayCastDeleteNoiseFreq;
    _deleteIsLandPara.showDataDeleteIslandFreq = showDataDeleteIslandFreq;
    _deleteIsLandPara.showDataDeleteIslandNumTH = showDataDeleteIslandNumTH;

    _deleteIsLandPara.setFlag = true;
}