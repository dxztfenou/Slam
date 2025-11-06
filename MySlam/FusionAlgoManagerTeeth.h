#pragma once
#include "FusionParIScan.h"
#include "LoadDataTeeth.h"
#include "ScanResultDataTeeth.h"
#include "RangeImageHalf.h"

#include "AddFrameWorker.h"
#include "FusionTrackWorker.h"
#include "PoseFusionWorker.h"

#include <Eigen/Core>
#include <vector>
#include <mutex>

typedef void* pfusiontrack;
typedef std::function<void(ptrScanData InputData)> SCAN_SUCCESS_CALLBACK;
typedef std::function<void(ptrScanData InputData)> SCAN_FAIL_CALLBACK;

class FusionAlgoManagerTeeth
{
public:
    FusionAlgoManagerTeeth();
    ~FusionAlgoManagerTeeth();

    bool is_algorithim_initialized() const;
    bool ini(FusionParIScan* fusionPar);
    bool release();

    void fusion_start();
    void fusion_pause();
    void fusion_end();

    void reset_scan();
    bool load_data(LoadDataTeeth* pLoadData);

    const std::vector<float>& get_scanMesh_pointsWeight() { return _pointsWeight; }
    const Cloud& get_scanCloud() { return _scanCloud; }
    const unsigned int get_groupId() { return _groupId; }
    pfusiontrack get_fusiontrack_handle() { return _pFusionTrack; }
    bool get_isScanPlant() { return _isScanPlant; }
    FusionTrackWorker* get_fusionTrackWorker_handle() { return _fusionTrackWorker; }
    AddFrameWorker* get_addFrameWorker_handle() { return _addFrameWorker; }
    PoseFusionWorker* get_poseFusionWorker_handle() { return _poseFusionWorker; }
    const FusionParameter get_fusionParam() { return _fusionParam; }
    bool get_scan_result(ScanResultDataTeeth* resultData);

    void set_success_call_back(SCAN_SUCCESS_CALLBACK successCallBack) { _successCallBack = successCallBack; };
    SCAN_SUCCESS_CALLBACK get_success_callback() { return _successCallBack; }
    void set_fail_call_back(SCAN_FAIL_CALLBACK failCallBack) { _failCallBack = failCallBack; };
    SCAN_FAIL_CALLBACK get_fail_callback() { return _failCallBack; }

    SlamBuffer<ScanData>* get_fusion_buffer() const { return _fusionBuffer.get(); }

    //从扫描场里更新数据
    void update_scanMesh(bool isDelIsland);
    void update_scanCloud();

    //获取扫描过程实时优化后的delta rts
    const std::vector<RigidMatrix>& get_deltaRts_of_regist();

    //记录跟踪融合成功的单帧及其RT
    void record_track_result(PointImage* pImg, RigidMatrix rt);
    void get_record_track_result(std::vector<RangeImageHalf*>& rImgs);   //@@@@@@@@@@@
    void delete_Frames_form_record(std::vector<int>& deleteIndex);       //@@@@@@@@@@@

    MAP_FUSION_RESULT_CALLBACK get_mapSuccessResultData_callback() { return _map_success_result_data_callBack; }
    SCAN_DELETE_FRAMES_RESOURCE_CALLBACK get_deleteFramesResource_callback() { return _delete_frame_for_resource_callback; }

    const RealtimeRegistPar& get_realTimeRegParam() { return _realTimeRegPar; }
    const DeleteIslandPar& get_deleteIsLandParam() { return _deleteIsLandPar; }

private:
    void pause_scan_i();
    void restart_scan_i();
    void stop_scan_i();
    void update_scanMesh_i(bool isDelIsland = false);
    void update_scanCloud_i();

    bool reset_scan_i();

    std::vector<Eigen::Vector3f> refine_ScanMesh_i(bool deleteIsland, bool deleteBuccalLingual);

private:
    FusionTrackWorker* _fusionTrackWorker;
    AddFrameWorker* _addFrameWorker;
    PoseFusionWorker* _poseFusionWorker;

    std::thread* _fusionTrackThread;
    std::thread* _addFrameThread;

    CommonParameter _commonParam;
    FusionParameter _fusionParam;
    TrackParameter _trackParam;

    MAP_FUSION_RESULT_CALLBACK _map_success_result_data_callBack;//数据映射到数据管理端
    SCAN_DELETE_FRAMES_RESOURCE_CALLBACK _delete_frame_for_resource_callback;//删除数据管理中（即映射到文件中的数据）的需要删除的单帧，因为这些单帧洗单片后被删除。

    //实时优化的参数
    RealtimeRegistPar _realTimeRegPar;
    //删除杂数据，孤岛参数
    DeleteIslandPar _deleteIsLandPar;

    std::unique_ptr<SlamBuffer<ScanData>> _fusionBuffer;
    SCAN_SUCCESS_CALLBACK _successCallBack = nullptr;
    SCAN_FAIL_CALLBACK _failCallBack = nullptr;

    ///扫描、暂停网格,已经resize
    std::vector<float> _pointsWeight; //_scanMesh对应的顶点权重，大小与_scanMesh 的大小一致
    Cloud _scanCloud;

    //// 参与融合的PointImage转RangeImage保存，用于更新优化池和后场融合.目前先用pointimage
    std::vector<RangeImageHalf*> _rangeImgs;
    bool _isScanPlant; //是否扫描种植杆
    //当前扫描对应的groupId
    unsigned int _groupId;

    bool _isIni;
    pfusiontrack _pFusionTrack;//扫描跟踪融合句柄
    std::mutex _mtxForReq;//外部请求改变状态的接口锁
};
