#pragma once
#include "FusionParameter.h"
#include "TrackParameter.h"
#include "CommonParameter.h"
#include "GlobalRegistPar.h"
#include "DeleteIslandPar.h"
#include "PointImage.h"
#include "RigidMatrix.h"
#include "ContinuousRegistration.h"
#include <vector>
#include <memory>

class FusionAlgoManagerTeeth;

class FusionParIScan
{
public:
    FusionParIScan();
    FusionParIScan(FusionParameter& fusionParam, TrackParameter& trackParam, CommonParameter& commonParam, RealtimeRegistPar& realTimeRegPar, DeleteIslandPar& deleteIslandPar);

    ~FusionParIScan();

    CameraInParam& get_cam_par() { return _commonParam.get_camPar(); };

    bool is_leagal() const;
    void print_out() {};

    void set_fusion_param(FusionParameter& fusionParam, TrackParameter& trackParam, CommonParameter& commonParam);

    const FusionParameter& get_fusion_param() { return _fusionParam; };
    const TrackParameter& get_track_param() { return _trackParam; };
    const CommonParameter& get_common_param() { return _commonParam; };

    void set_realTimeRegPar(bool isEable, ContinuousRegistration::Option& opt, bool isApplayRealTimeReg);
    const RealtimeRegistPar& get_realTimeRegPar() { return _realTimeRegPar; }

    void set_deleteIsLandPara(int rayCastDeleteNoiseFreq, int showDataDeleteIslandFreq, int showDataDeleteIslandNumTH);
    const DeleteIslandPar& get_deleteIsLandPara() { return _deleteIsLandPara; }

    virtual std::shared_ptr<FusionAlgoManagerTeeth> get_fusionAlgoManager();
private:

    //param
    FusionParameter _fusionParam;
    TrackParameter _trackParam;
    CommonParameter _commonParam;

    DeleteIslandPar _deleteIsLandPara;
    RealtimeRegistPar _realTimeRegPar;

    std::unique_ptr<FusionAlgoManagerTeeth> _fusionAlgoManager;
};
