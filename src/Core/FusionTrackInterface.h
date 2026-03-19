#pragma once
#include "ScanData.h"
#include "CommonParameter.h"
#include "TrackParameter.h"
#include "FusionParameter.h"

#include "PointImage.h"
#include "RigidMatrix.h"
#include "RangeImage.h"
//#include "RetVal.h"
#include "Traits.h"
#include "RealtimeMarchingCubes.h"
#include <functional>
#include <vector>
#include <thread>
#include <future>
#include <memory>

// ----FusionAlgoManagerTeeth----
// FusionAlgoManagerTeeth::ini()
void* fusion_and_track_ini_teeth(const CommonParameter& commomPar, const TrackParameter& trackPar, const FusionParameter& fusionPar);
void set_fusion_success_call_back_teeth(void* pFusionTrack, std::function<void(ptrScanData)> cbFun);
void set_fusion_fail_call_back_teeth(void* pFusionTrack, std::function<void(ptrScanData)> cbFun);
void set_fusion_color_mesh_call_back_teeth(void* pFusionTrack, mastercontrol::MCChunkColorMeshCallBack cbFun);
void set_tracking_status_call_back_teeth(void* pFusionTrack, mastercontrol::TrackingStatusCallBack cbFun);
void set_global_optimization_pointcloud_call_back_teeth(void* pFusionTrack, mastercontrol::GlobalOptimizationPointCloudCallbackPtr cbFun);
void set_force_optimization_call_back_teeth(void* pFusionTrack, std::function<void(std::shared_ptr<std::promise<void>>)> cbFun);
void set_global_optimization_framert_call_back_teeth(void* pFusionTrack, mastercontrol::GlobalOptimizationFrameRtCallbackPtr cbFun);

// FusionAlgoManagerTeeth::reset_scan_i(), release()
RetVal fusion_reset_parallel_teeth(void* pFusionTrack);
// FusionAlgoManagerTeeth::release()
RetVal fusiontrack_release_teeth(void* pFusionTrack);

// FusionAlgoManagerTeeth::fusion_start(), FusionTrackWorker::set_fusionAlgo_pause()
RetVal fusion_parallel_start_teeth(void* pFusionTrack);

// ----FusionTrackWorker----
// FusionTrackWorker::fusion_operator()
RetVal check_track_is_stable_teeth(void* pFusionTrack, const PointImage& ptImg, RigidMatrix& rt);
RetVal fusion_and_track_parallel_teeth(void* pFusionTrack, ptrScanData data);

// FusionTrackWorker::check_fusionAlgo_Pause()
RetVal get_fusion_scan_state_teeth(void* pFusionTrack, bool& b);

// FusionTrackWorker::set_fusionAlgo_pause()
RetVal fusion_parallel_pause_teeth(void* pFusionTrack);

// FusionTrackWorker::set_whether_delete_island()
RetVal set_frequency_of_delete_island_teeth(void* pFusionTrack, int nFreq);

// ----PoseFusionWorker----
// PoseFusionWorker::load_frames_From_Group()
int fusion_without_track_with_middleNode_teeth_parallel(void* pFusionTrack, const std::vector<PointImage*>& vptImg, const std::vector<RigidMatrix>& vRt, std::vector<unsigned char*>* vImgColor = nullptr, bool isIntegrate = true, const int codeNum = std::thread::hardware_concurrency());
const mastercontrol::AdtMesh& get_show_data_teeth_mesh_with_middleNode(void* pFusionTrack, std::vector<float>*& pointsWeight, int& validVertexNum, int& validFaceNum,
	const bool bDeleteIsland, const int nThread, std::vector<int>& vMeshFaceIds, std::vector<int>& vMeshVertexIds, int& timeCost, bool bUsevolumeFront);

// PoseFusionWorker::switch_scan_fields_ifNeeded(), PoseFusionWorker::fusion_scan_backField_waitSwitch()
RetVal reset_code_num_teeth(void* pFusionTrack, int n);
RetVal get_mesh_after_switch_volume(void* pFusionTrack, bool isDelIsland, mastercontrol::AdtMesh*& resultMesh,
	std::vector<float>*& pointWeight, int& validNum, int& validFaces, const std::vector<int>* AIFlag);

// PoseFusionWorker::switch_scan_back_field()
RetVal switch_volume_only_fusion_frames(void* pFusionTrack, std::vector<PointImage*>& pointImageSet,
	const std::vector<RigidMatrix>& rt, const int codeNum, std::vector<unsigned char*>* colorImageSet = nullptr);

// PoseFusionWorker::fusion_scan_backField_waitSwitch()
RetVal ini_volume_and_fusion_all_frame_teeth(void* pFusionTrack, std::vector<PointImage*>& pointImageSet,
	const std::vector<RigidMatrix>& rt, const int codeNum, int& fusionTimeCost, std::vector<unsigned char*>* colorImageSet = nullptr);

// PoseFusionWorker::delete_frames_parallel()
RetVal delete_single_frame_point_teeth(void* pFusionTrack, PointImage& oneOriData, const RigidMatrix& thisRt, const float disToIso, int sampleRate = 1);

// PoseFusionWorker::delete_frames_parallel()  RangeImage overload
RetVal delete_single_frame_point_teeth(void* pFusionTrack, RangeImage& oneOriData, const RigidMatrix& thisRt, const float disToIso, int sampleRate = 1);

bool    fusion_global_optimization(void* pFusionTrack);

//get fusion data
bool	get_volume_fusion_data(void* pFusionTrack, mastercontrol::MeshData& outData, bool isMesh, bool isFront);
	bool	fusion_save_volume_teeth(void* pFusionTrack, const char* path);
	bool	fusion_load_volume_teeth(void* pFusionTrack, const char* path);
	bool	fusion_clear_volume_teeth(void* pFusionTrack);