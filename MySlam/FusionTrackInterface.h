#pragma once
#include "ScanData.h"
#include "CommonParameter.h"
#include "TrackParameter.h"
#include "FusionParameter.h"
#include <functional>

void* fusion_and_track_ini_teeth(CommonParameter commomPar, TrackParameter trackPar, FusionParameter fusionPar);
void set_fusion_success_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun);
void set_fusion_fail_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun);
int fusion_reset_parallel_teeth(void* p);
int fusiontrack_release_teeth(void* p);
void fusion_parallel_start_teeth(void* p);
