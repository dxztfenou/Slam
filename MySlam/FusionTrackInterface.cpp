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

int check_track_is_stable_teeth(void* p, PointImage ptImg, RigidMatrix rt)
{
    return 0;
}

int fusion_and_track_parallel_teeth(void* p, ptrScanData data)
{
    return 0;
}

void get_fusion_scan_state_teeth(void* p, bool& b)
{
}

int fusion_paralle_pause_teeth(void* p)
{
    return 0;
}

int fusion_paralle_start_teeth(void* p)
{
    return 0;
}

void set_frequency_of_delete_island_teeth(void* p, int nFreq)
{
}

void fusion_without_track_with_middleNode_teeth_parallel(void* p, std::vector<PointImage*> vptImg, std::vector<RigidMatrix> vRt)
{
}

void get_show_data_teeth_mesh_with_middleNode(void* p, std::vector<float>* pointsWeight, int validVertexNum, int validFaceNum, bool b, int n, std::vector<int> vMeshFaceIds, std::vector<int> vMeshVertexIds, int timeCost)
{
}

void get_mesh_after_switch_volume(void* p, int n, std::vector<float>* pointWeight, int validVertexNum, int validFaceNum, std::vector<int>* vertexAIFlag)
{
}

int switch_volume_only_fusion_frames(void* p, std::vector<RangeImageHalf*> newRangeImages, std::vector<RigidMatrix> deltaRTs, int n)
{
    return 0;
}

void reset_code_num_teeth(void* p, int n)
{
}

int ini_volume_and_fusion_all_frame_teeth(void* p, std::vector<RangeImageHalf*> allPointImages, std::vector<RigidMatrix> DeltaRTs, int parallelNum)
{
    return 0;
}

int delete_single_frame_point_teeth(void* p, RangeImageHalf hfImg, RigidMatrix rt, float disToIso)
{
    return 0;
}
