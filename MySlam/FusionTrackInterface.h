#pragma once
#include "ScanData.h"
#include "CommonParameter.h"
#include "TrackParameter.h"
#include "FusionParameter.h"

#include "PointImage.hpp"
#include "RigidMatrix.h"
#include "RangeImageHalf.h"
#include <functional>
#include <vector>

// ----FusionAlgoManagerTeeth----
// Caller: FusionAlgoManagerTeeth::ini()
void* fusion_and_track_ini_teeth(CommonParameter commomPar, TrackParameter trackPar, FusionParameter fusionPar);
void set_fusion_success_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun);
void set_fusion_fail_call_back_teeth(void* p, std::function<void(ptrScanData)> cbFun);

// Caller: FusionAlgoManagerTeeth::reset_scan_i(), FusionAlgoManagerTeeth::release()
int fusion_reset_parallel_teeth(void* p);
// FusionAlgoManagerTeeth::release()
int fusiontrack_release_teeth(void* p);

// FusionAlgoManagerTeeth::fusion_start()
void fusion_parallel_start_teeth(void* p);

// ----FusionTrackWorker----
// FusionTrackWorker::fusion_operator()
int check_track_is_stable_teeth(void* p, PointImage ptImg, RigidMatrix rt);
int fusion_and_track_parallel_teeth(void* p, ptrScanData data);

// FusionTrackWorker::check_fusionAlgo_Pause()
void get_fusion_scan_state_teeth(void* p, bool& b);

// FusionTrackWorker::set_fusionAlgo_pause()
int fusion_paralle_pause_teeth(void* p);
int fusion_paralle_start_teeth(void* p);

// FusionTrackWorker::set_whether_delete_island()
void set_frequency_of_delete_island_teeth(void* p, int nFreq);

// ----PoseFusionWorker----
// PoseFusionWorker::load_frames_From_Group()
void fusion_without_track_with_middleNode_teeth_parallel(void* p, std::vector<PointImage*> vptImg, std::vector<RigidMatrix> vRt);
void get_show_data_teeth_mesh_with_middleNode(void* p, std::vector<float>* pointsWeight, int validVertexNum, int validFaceNum,
    bool b, int n, std::vector<int> vMeshFaceIds, std::vector<int> vMeshVertexIds, int timeCost);

// PoseFusionWorker::switch_scan_fields_ifNeeded(), PoseFusionWorker::fusion_scan_backField_waitSwitch()
void reset_code_num_teeth(void* p, int n);
void get_mesh_after_switch_volume(void* p, int n, std::vector<float>* pointWeight, int validVertexNum, int validFaceNum, std::vector<int>* vertexAIFlag);

// PoseFusionWorker::switch_scan_back_field()
int switch_volume_only_fusion_frames(void* p, std::vector<RangeImageHalf*> newRangeImages, std::vector<RigidMatrix> deltaRTs, int n);

// PoseFusionWorker::fusion_scan_backField_waitSwitch()
int ini_volume_and_fusion_all_frame_teeth(void* p, std::vector<RangeImageHalf*> allPointImages, std::vector<RigidMatrix> DeltaRTs, int parallelNum);

// PoseFusionWorker::delete_frames_parallel()
int delete_single_frame_point_teeth(void* p, RangeImageHalf hfImg, RigidMatrix rt, float disToIso);
