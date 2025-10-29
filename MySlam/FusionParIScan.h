#pragma once
#include "FusionParameter.h"
#include "TrackParameter.h"
#include "CommonParameter.h"
#include "ContinuousRegistrationOption.h"
#include "RealtimeRegistPar.h"
#include "DeleteIslandPar.h"
#include "PointImage.hpp"
#include "RigidMatrix.h"

#include <vector>
#include <memory>

class FusionAlgoManagerTeeth;

typedef std::function<void(void*, PointImage*, RigidMatrix)> MAP_FUSION_RESULT_CALLBACK;  // Todo
typedef std::function<void(std::vector<int>&)> SCAN_DELETE_FRAMES_RESOURCE_CALLBACK;

class FusionParIScan
{
public:
    FusionParIScan();
    FusionParIScan(
        FusionParameter& fusionParam,
        TrackParameter& trackParam,
        CommonParameter& commonParam,
        MAP_FUSION_RESULT_CALLBACK map_success_result_data_callBack);

    ~FusionParIScan();

    CameraInParam& get_cam_par() { return _commonParam.get_camPar(); };

    bool is_leagal() const;
    void print_out() {};

    void set_fusion_param(FusionParameter& fusionParam, TrackParameter& trackParam, CommonParameter& commonParam);

    const FusionParameter& get_fusion_param() { return _fusionParam; };
    const TrackParameter& get_track_param() { return _trackParam; };
    const CommonParameter& get_common_param() { return _commonParam; };

    void set_mapSuccessResultData_callback(MAP_FUSION_RESULT_CALLBACK map_success_result_data_callBack);
    MAP_FUSION_RESULT_CALLBACK get_mapSuccessResultData_callback();

    void set_deleteFramesForResource_callback(SCAN_DELETE_FRAMES_RESOURCE_CALLBACK delete_frames_for_resource_callback);
    SCAN_DELETE_FRAMES_RESOURCE_CALLBACK get_deleteFramesForResource_callback();

    void set_realTimeRegPar(bool isEable, ContinuousRegistrationOption& opt, bool isApplayRealTimeReg);
    const RealtimeRegistPar& get_realTimeRegPar() { return _realTimeRegPar; }

    void set_deleteIsLandPara(int rayCastDeleteNoiseFreq, int showDataDeleteIslandFreq, int showDataDeleteIslandNumTH);
    const DeleteIslandPar& get_deleteIsLandPara() { return _deleteIsLandPara; }

    virtual std::shared_ptr<FusionAlgoManagerTeeth> get_fusionAlgoManager();
private:

    MAP_FUSION_RESULT_CALLBACK _map_success_result_data_callBack;//数据映射到数据管理端
    SCAN_DELETE_FRAMES_RESOURCE_CALLBACK _delete_frame_for_resource_callback;

    //param
    FusionParameter _fusionParam;
    TrackParameter _trackParam;
    CommonParameter _commonParam;

    DeleteIslandPar _deleteIsLandPara;
    RealtimeRegistPar _realTimeRegPar;

    std::unique_ptr<FusionAlgoManagerTeeth> _fusionAlgoManager;
};
