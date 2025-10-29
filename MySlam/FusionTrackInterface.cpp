#include "FusionTrackInterface.h"

void* fusion_and_track_ini_teeth(CommonParameter commomPar, TrackParameter trackPar, FusionParameter fusionPar)
{
    int* pDummy = new(int);
    return (void*)(pDummy);
}

void set_fusion_success_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun)
{
}

void set_fusion_fail_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun)
{
}

int fusion_reset_parallel_teeth(void* p)
{
    return 0;
}

int fusiontrack_release_teeth(void* p)
{
    return 0;
}

void fusion_parallel_start_teeth(void* p)
{
}
