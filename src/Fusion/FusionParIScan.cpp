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
	RealtimeRegistPar& realTimeRegPar,
	DeleteIslandPar& deleteIslandPar
)
	: _fusionParam(fusionParam)
	, _trackParam(trackParam)
	, _commonParam(commonParam)
	, _realTimeRegPar(realTimeRegPar)
	, _deleteIsLandPara(deleteIslandPar)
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

void FusionParIScan::set_realTimeRegPar(bool isEnable, ContinuousRegistration::Option& opt, bool isApplayRealTimeReg)
{
	_realTimeRegPar.bEnable = isEnable;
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