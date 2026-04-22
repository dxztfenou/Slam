#include "FusionTrackInterface.h"
#include "TeethSlam.h"

#include <iostream>

void* fusion_and_track_ini_teeth(const CommonParameter& commomPar, const TrackParameter& trackPar, const FusionParameter& fusionPar)
{
	TeethSLAM* pTeethSLAM = new TeethSLAM(commomPar, trackPar, fusionPar);

	if (!pTeethSLAM->is_ini_success()) {
		std::cout << "fusion_and_track_ini false";
		delete pTeethSLAM;
		pTeethSLAM = nullptr;
		return nullptr;
	}
	else {
		return  pTeethSLAM;
	}
}

void set_fusion_success_call_back_teeth(void* pFusionTrack, std::function<void(ptrScanData)> cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->fusion_success_call_back_bundle(cbFun);

	return;
}

void set_fusion_fail_call_back_teeth(void* pFusionTrack, std::function<void(ptrScanData)> cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->fusion_fail_call_back_bundle(cbFun);

	return;
}

RetVal fusion_reset_parallel_teeth(void* pFusionTrack)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	bool bRet = static_cast<TeethSLAM*>(pFusionTrack)->reset_fusion_thread();

	return bRet ? RetVal_OK : RetVal_FINISHED;
}

RetVal fusiontrack_release_teeth(void* pFusionTrack)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	TeethSLAM* pFT = static_cast<TeethSLAM*>(pFusionTrack);
	if (pFT) {
		delete pFT;
		pFT = nullptr;
	}

	pFusionTrack = nullptr;

	return RetVal_OK;
}

RetVal fusion_parallel_start_teeth(void* pFusionTrack)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->fusion_start();

	return RetVal_OK;
}

RetVal check_track_is_stable_teeth(void* pFusionTrack, const PointImage& ptImg, RigidMatrix& rt)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->check_track_is_stable(ptImg, rt);
}

RetVal fusion_and_track_parallel_teeth(void* pFusionTrack, ptrScanData data)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->fusion_and_track_parallel(data);
}

RetVal get_fusion_scan_state_teeth(void* pFusionTrack, bool& b)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	b = static_cast<TeethSLAM*>(pFusionTrack)->get_isPause();

	return RetVal_OK;
}

RetVal fusion_parallel_pause_teeth(void* pFusionTrack)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->fusion_pause();
}

RetVal set_frequency_of_delete_island_teeth(void* pFusionTrack, int nFreq)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->set_frequency_of_delete_island(nFreq);

	return RetVal_OK;
}

int fusion_without_track_with_middleNode_teeth_parallel(void* pFusionTrack, const std::vector<PointImage*>& vptImg, const std::vector<RigidMatrix>& vRt, std::vector<unsigned char*>* vImgColor, bool isIntegrate, const int codeNum)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->fusion_without_track_with_middleNode_parallel(vptImg, vRt, vImgColor, isIntegrate, codeNum);
}

const mastercontrol::AdtMesh& get_show_data_teeth_mesh_with_middleNode(void* pFusionTrack, std::vector<float>*& pointsWeight, int& validVertexNum, int& validFaceNum,
	const bool bDeleteIsland, const int nThread, std::vector<int>& vMeshFaceIds, std::vector<int>& vMeshVertexIds, int& timeCost, bool bUsevolumeFront)
{
	TeethSLAM* pFT = static_cast<TeethSLAM*>(pFusionTrack);
	if (!pFT) {
		std::cout << "pFusionTrack NULL" << std::endl;
	}

	return pFT->get_show_data_Mesh_with_middleNode(pointsWeight, validVertexNum, validFaceNum, bDeleteIsland, nThread, vMeshFaceIds, vMeshVertexIds, timeCost, bUsevolumeFront);
}

RetVal get_mesh_after_switch_volume(void* pFusionTrack, bool isDelIsland, mastercontrol::AdtMesh*& resultMesh,
	std::vector<float>*& pointWeight, int& validNum, int& validFaces, const std::vector<int>* AIFlag)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->get_mesh_after_switch_volume(isDelIsland, resultMesh, pointWeight, validNum, validFaces, AIFlag);

	return RetVal_OK;
}

RetVal switch_volume_only_fusion_frames(void* pFusionTrack, std::vector<PointImage*>& pointImageSet,
	const std::vector<RigidMatrix>& rt, const int codeNum, std::vector<unsigned char*>* colorImageSet)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->switch_volume_only_fusion_frames(pointImageSet, rt, colorImageSet, codeNum);
}

RetVal reset_code_num_teeth(void* pFusionTrack, int n)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->reset_code_Num(n);

	return RetVal_OK;
}

RetVal ini_volume_and_fusion_all_frame_teeth(void* pFusionTrack, std::vector<PointImage*>& pointImageSet,
	const std::vector<RigidMatrix>& rt, const int codeNum, int& fusionTimeCost, std::vector<unsigned char*>* colorImageSet)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->ini_volume_and_fusion_all_frame(pointImageSet, rt, codeNum, fusionTimeCost, colorImageSet);
}

RetVal delete_single_frame_point_teeth(void* pFusionTrack, PointImage& oneOriData, const RigidMatrix& thisRt, const float disToIso, int sampleRate)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->delete_single_frame_through_distoIso(oneOriData, thisRt, disToIso, sampleRate);
}

RetVal delete_single_frame_point_teeth(void* pFusionTrack, RangeImage& oneOriData, const RigidMatrix& thisRt, const float disToIso, int sampleRate)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return RetVal_ILLEGAL_INPUT;
	}

	return static_cast<TeethSLAM*>(pFusionTrack)->delete_single_frame_through_distoIso(oneOriData, thisRt, disToIso, sampleRate);
}

void set_fusion_color_mesh_call_back_teeth(void* pFusionTrack, mastercontrol::MCChunkColorMeshCallBack cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->register_chunk_color_mesh_callback(cbFun);
}

void set_tracking_status_call_back_teeth(void* pFusionTrack, mastercontrol::TrackingStatusCallBack cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->register_tracking_status_callback(cbFun);
}

void set_global_optimization_pointcloud_call_back_teeth(void* pFusionTrack, mastercontrol::GlobalOptimizationPointCloudCallbackPtr cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->register_global_optimization_pointcloud_callback(cbFun);
}

void set_force_optimization_call_back_teeth(void* pFusionTrack, std::function<void(std::shared_ptr<std::promise<void>>)> cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}
	static_cast<TeethSLAM*>(pFusionTrack)->register_force_optimization_callback(cbFun);
}

bool    fusion_global_optimization(void* pFusionTrack)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return false;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->global_optimization();
}

bool    get_volume_fusion_data(void* pFusionTrack, mastercontrol::MeshData& outData, bool isMesh, bool isFront)
{
	if (!pFusionTrack) {
		return false;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->get_fusion_data(outData, isMesh, isFront);
}

bool    fusion_save_volume_teeth(void* pFusionTrack, const char* path)
{
	if (!pFusionTrack || !path) {
		return false;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->save_volume_teeth(path);
}

bool    fusion_load_volume_teeth(void* pFusionTrack, const char* path)
{
	if (!pFusionTrack || !path) {
		return false;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->load_volume_teeth(path);
}

bool    fusion_clear_volume_teeth(void* pFusionTrack)
{
	if (!pFusionTrack) {
		return false;
	}
	return static_cast<TeethSLAM*>(pFusionTrack)->clear_tsdf_volume();
}

void set_global_optimization_framert_call_back_teeth(void* pFusionTrack, mastercontrol::GlobalOptimizationFrameRtCallbackPtr cbFun)
{
	if (!pFusionTrack) {
		std::cout << "pFusionTrack NULL" << std::endl;
		return;
	}

	static_cast<TeethSLAM*>(pFusionTrack)->register_global_optimization_framert_callback(cbFun);
}