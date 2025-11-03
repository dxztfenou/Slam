#include "PoseFusionWorker.h"
#include "FusionAlgoManagerTeeth.h"
#include "FusionTrackInterface.h"
#include "ReturnDataFusionTeeth.h"
#include "ReturnDataRebuildTeeth.h"
#include "RealtimeMarchingCubes.h"
#include "RangeImageHalf.h"
#include "RigidMatrix.h"
#include <utility>


PoseFusionWorker::PoseFusionWorker(void* parentPtr)
{
    _parentPtr = (FusionAlgoManagerTeeth*)parentPtr;
    _groupId = _parentPtr->get_groupId();

    _enableBackFieldFusion = true;
    _needSwitch = false;

    //初始化_pRealReg
    if (_parentPtr->get_realTimeRegParam().bEnable)
        _pRealReg = new RealtimeRegistWorker(parentPtr);
}

PoseFusionWorker::~PoseFusionWorker()
{
    clear();
    _parentPtr = nullptr;
}

void PoseFusionWorker::enable_back_field_fusion(bool enable)
{
    _enableBackFieldFusion = enable;
}

bool PoseFusionWorker::load_frames_From_Group(LoadDataTeeth* pLoadData)
{
    const std::vector<PointImage*>* allPointImages = pLoadData->_loadFrames;
    const std::vector<RigidMatrix>* allRTs = pLoadData->_frameRt;

    if (_pRealReg) {
        _pRealReg->addFrames(*allPointImages, *allRTs, pLoadData->needDeltFrameId);
    }

    fusion_without_track_with_middleNode_teeth_parallel(_parentPtr->get_fusiontrack_handle(), *allPointImages, *allRTs);

    std::vector<int> vMeshFaceIds;
    std::vector<int> vMeshVertexIds;
    int validVertexNum = 0;
    int validFaceNum = 0;
    int timeCost = 0;
    std::vector<float>* pointsWeight = nullptr;

    // Luo: Todo
    get_show_data_teeth_mesh_with_middleNode(_parentPtr->get_fusiontrack_handle(), pointsWeight, validVertexNum, validFaceNum,
        false, 1000, vMeshFaceIds, vMeshVertexIds, timeCost, false);

    if (validVertexNum > 0)
    {
        //融合场内有数据
    }
    else
    {
        //融合场内无数据
    }

    ////记录load的单片即对应的RT
    for (int i = 0; i < allPointImages->size(); ++i)
    {
        _parentPtr->record_track_result((*allPointImages)[i], (*allRTs)[i]);
    }

    return true;
}

void PoseFusionWorker::clear()
{
    _mtxForFrameBuffer.lock();
    for (auto& data : _newAddFrameBuffer)
    {
        if (data.currentFrame)
        {
            //删除data
        }
    }
    _newAddFrameBuffer.clear();
    _mtxForFrameBuffer.unlock();

    if (_pRealReg)
    {
        delete _pRealReg;
        _pRealReg = nullptr;
    }
}

const std::vector<RigidMatrix>& PoseFusionWorker::get_deltaRts_of_regist()
{
    if (_pRealReg)
        return _pRealReg->get_last_deltaRts(true);//需要等reg的callback返回
    return std::vector<RigidMatrix>();
}


//“把一帧送进后台优化池” 的非阻塞入口：
//先缓存，再抢锁；
//抢到了就一次性把缓存里所有帧倒入优化池；
//抢不到就继续攒着，等下次再抢——绝不阻塞融合线程。

void PoseFusionWorker::add_frame_to_group(ptrScanData buildFusionData, bool isFusionSuccess)
{
    add_frame_to_buffer(buildFusionData, isFusionSuccess);  //先把当前帧（含成败标志）塞进 _newAddFrameBuffer。

    //非阻塞抢锁：
    //成功 → updating=true → 表示当前没有人在做“切换场”或“squeeze”；
    //失败 → updating=false → 直接返回，帧只留在缓存里。
    bool updating = _mtxForUpdata.try_lock();//如果获取失败，表示被其他占用;如果获取成功，bUpdating == true;
    int frameNumInBuffer = 0; //get new frame number in buffer
    //获取成功表示线程没有正在后台场更新，直接从buffer中把数据加入优化池及DataManager;
    //如果在更新，数据暂时积累在buffer中
    if (updating)
    {
        //_newAddFrameBuffer 中的数据加入到优化池
        frameNumInBuffer = add_frames_from_buffer();
        _mtxForUpdata.unlock();
    }
}

bool PoseFusionWorker::switch_scan_fields_ifNeeded()
{
    _enableBackFieldFusion = false;
    _mtxForUpdata.lock(); //后场融合完毕，该锁释放，m_bNeedSwith = true
    if (_needSwitch && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
    {
        int frameNumInBuffer = add_frames_from_buffer();
        switch_scan_back_field(frameNumInBuffer);
        _mtxForGetMesh.lock();
        //获取切换完场后的网格
        int validFaceNum = 0;
        int validVertexNum = 0;
        std::vector<float>* pointWeight = nullptr;
        AdtMesh* scanMesh = nullptr;
        std::vector<int>* vertexAIFlag = nullptr;
        get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
            scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);
        _mtxForGetMesh.unlock();
        _switchSemaphore.post();
    }
    _mtxForUpdata.unlock();

    //等待网格获取完成
    //这里调用get_mesh_after_switch_volume后，fusion_scan_backField_waitSwitch 在调用get_mesh_after_switch_volume导致崩溃
    /*_mtxForGetMesh.lock();
    //获取切换完场后的网格
    int validFaceNum = 0;
    int validVertexNum = 0;
    vector<float>*pointWeight = nullptr;
    Algorithm::AdtMesh *scanMesh = nullptr;
    vector<int>* vertexAIFlag;
    get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
        scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);
    _mtxForGetMesh.unlock();*/
    return true;
}

bool PoseFusionWorker::switch_fields()
{
    //新拼接逻辑下，switchFields与addFrameToGroup在不同线程调用，可能导致此时frameNumInBuffer不等于实际switch时需要传入的帧数，
    //在switchScanBackField中根据实际的Fast的帧数进行Switch;
    int frameNumInBuffer = add_frames_from_buffer();

    switch_scan_back_field(frameNumInBuffer);

    //通知优化线程完成前后场切换
    _switchSemaphore.post();
    return true;
}

int PoseFusionWorker::add_frames_from_buffer()
{
    std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
    int addFramesCount = 0;
    for (auto& frameData : _newAddFrameBuffer)
    {
        if (!frameData.currentFrame)
            continue;

        if (_pRealReg)
        {
            //添加数据到优化池；这里先将数据添加到优化池，再根据添加的结果决定是否将数据移交给业务单去映射文件
            //note：如果后续文件映射失败，添加到优化池里的数据吐不出来。需要确定是否存在类似情况
            if (_pRealReg->add_frame(
                frameData.currentFrame, frameData.currentPose, frameData.fusionSuccess))
            {
                ++addFramesCount;
                //记录跟踪后的单片即对应的RT
                _parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose);
            }
            else
            {

            }
        }
        else
        {
            ++addFramesCount;
            //记录跟踪后的单片即对应的RT
            _parentPtr->record_track_result(frameData.currentFrame, frameData.currentPose);
        }
    }
    _newAddFrameBuffer.clear();
    return addFramesCount;
}


//加载一帧数据
void PoseFusionWorker::add_frame_to_buffer(ptrScanData buildFusionData, bool isFusionSuccess)
{
    ReturnDataFusionTeeth* returnDataFusion = dynamic_cast<ReturnDataFusionTeeth*>(buildFusionData->get_fusion_return_data());
    ReturnDataRebuildTeeth* returnDataBuild = dynamic_cast<ReturnDataRebuildTeeth*>(buildFusionData->get_rebuild_return_data());

    _mtxForFrameBuffer.lock();
    AddFrameData frameData;   //加入到后场的数据结构 包含pointimage和rt
    frameData.currentFrame = returnDataBuild->get_PointImage_ptr();
    frameData.currentPose = returnDataFusion->_currentFramRT;
    frameData.fusionSuccess = isFusionSuccess;
    _newAddFrameBuffer.push_back(frameData);
    _mtxForFrameBuffer.unlock();
}

bool PoseFusionWorker::switch_scan_back_field(int newFrameNum)
{
    fastReg_and_deleteNoise(newFrameNum, -1);
    std::vector<RangeImageHalf*> newRangeImages;
    std::vector<PointImage*> newRangeImages_dummy;  // Todo:Luo
    std::vector<RigidMatrix> deltaRTs;
    get_frame_and_rt(newFrameNum, newRangeImages, deltaRTs);

    int validFaceNum = 0;
    int validVertexNum = 0;
    std::vector<float>* pointWeight = nullptr;
    int timeCost = 0;
    int ret = switch_volume_only_fusion_frames(_parentPtr->get_fusiontrack_handle(),
        newRangeImages_dummy, deltaRTs, 8);
    /*if (RetVal_OK != switch_front_behind_volume_parallel_teeth(_parentPtr->get_fusiontrack_handle(),
        newPointImages, newRTs, 8, scanMesh, pointWeight, validVertexNum, validFaceNum, timeCost))*/
    if (ret != 0)
    {
        return false;
    }

    _parentPtr->get_fusionTrackWorker_handle()->enable_reSynchDeltaInfo();

    _needSwitch = false;
    return true;
}

bool PoseFusionWorker::fusion_scan_backField_waitSwitch()
{
    _mtxForUpdata.lock();
    if (_enableBackFieldFusion && _parentPtr->get_realTimeRegParam().isApplayRealtimeReg)
    {
        //防止在后场融合期间前场删除杂数据，导致前后场切换后数据不一致
        _parentPtr->get_fusionTrackWorker_handle()->set_whether_delete_island(false);

        //降低前场融合的并行核数
        reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), 2);
        //int parallelNum = omp_get_max_threads() > 10 ? 4 : 3;
        int parallelNum = 3;
        int frameNum = -1;
        fastReg_and_deleteNoise(frameNum, parallelNum);

        std::vector<RangeImageHalf*> allPointImages;
        std::vector<PointImage*> allPointImages_dummy;  //Luo:Todo
        std::vector<RigidMatrix> DeltaRTs;
        get_frame_and_rt(-1, allPointImages, DeltaRTs);

        int time = 0;
        if (RetVal_OK != ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), allPointImages_dummy, DeltaRTs, parallelNum, time))
        {
            _mtxForUpdata.unlock();
            return false;
        }
        int frameNumInBuffer = get_frame_number_in_buffer();
        while (frameNumInBuffer > 10) //如果当前核数大于10帧，只进行后场融合。小于10帧时才进行切换
        {
            int newAddedNum = add_frames_from_buffer();
            fastReg_and_deleteNoise(newAddedNum, parallelNum);

            //获取新扫的数据
            std::vector<RangeImageHalf*> newRangeImages;
            std::vector<PointImage*> newRangeImages_dummy;  //Luo:Todo
            std::vector<RigidMatrix> newDeltaRTs;
            get_frame_and_rt(newAddedNum, newRangeImages, newDeltaRTs);

            if (0 != ini_volume_and_fusion_all_frame_teeth(_parentPtr->get_fusiontrack_handle(), newRangeImages_dummy, newDeltaRTs, parallelNum, time))
            {
                _mtxForUpdata.unlock();
                return false;
            }
            frameNumInBuffer = get_frame_number_in_buffer();
        }
        _needSwitch = true;
        _mtxForUpdata.unlock();


        _switchSemaphore.wait();//等待完成前后场切换

        _mtxForGetMesh.lock();
        //获取切换完场后的网格
        int validFaceNum = 0;
        int validVertexNum = 0;
        std::vector<float>* pointWeight = nullptr;
        AdtMesh* scanMesh = nullptr;
        std::vector<int>* vertexAIFlag = nullptr;
        get_mesh_after_switch_volume(_parentPtr->get_fusiontrack_handle(), 1,
            scanMesh, pointWeight, validVertexNum, validFaceNum, vertexAIFlag);


        //goto 更新fusion线程中的整体点云

        _parentPtr->get_fusionTrackWorker_handle()->set_whether_delete_island(true); //swtich 结束后开启杂数据删除
        reset_code_num_teeth(_parentPtr->get_fusiontrack_handle(), _parentPtr->get_fusionParam().codeNumSet);
        _mtxForGetMesh.unlock();
        return true;
    }
    else
    {
        _mtxForUpdata.unlock();
        return false;
    }
}

void PoseFusionWorker::fastReg_and_deleteNoise(int& deleteFrameNum, int parallelNum)
{
    {
        std::vector<RangeImageHalf*> resourceRangeImages;
        _parentPtr->get_record_track_result(resourceRangeImages);
        //_parentPtr->get_pointImagesFromResource_callback()(resourcePointImages);
        int sizeOldRegFrame = (int)_pRealReg->get_current_deltaRts().size();
        //const std::vector<RigidMatrix>& deltaRT_new = _pRealReg->get_fast_regNewDeltaRts(resourceRangeImages);
        const std::vector<RigidMatrix>& deltaRT_new = _pRealReg->get_fast_regNewDeltaRts(std::vector<PointImage*>());

        int faseRegSize = (int)deltaRT_new.size() - sizeOldRegFrame;
        if (deleteFrameNum >= 0 && faseRegSize >= 0)
        {
            deleteFrameNum = faseRegSize;
            //cout << "deleteFrameNum= " << deleteFrameNum << "is modified to fastedSize= " << faseRegSize << endl;
        }
    }
    delete_frame_noisy_points(deleteFrameNum, parallelNum);
}

bool PoseFusionWorker::delete_frame_noisy_points(int updataFrameNum, int parallelNum)
{
    std::vector<RangeImageHalf*> rangeImages;
    //_parentPtr->get_pointImagesFromResource_callback()(pointImages); //Resource 里的pointImages已经转换到世界坐标系下
    _parentPtr->get_record_track_result(rangeImages);

    const std::vector<RigidMatrix>& lastDeltaRTs = _pRealReg->get_last_deltaRts();
    int startIdx = 0;
    if (updataFrameNum < 0)
        startIdx = 0;
    else
        startIdx = updataFrameNum > (int)rangeImages.size() ? 0 : ((int)rangeImages.size() - updataFrameNum);

    std::vector<RangeImageHalf*> RangeImages2DelPoints(rangeImages.begin() + startIdx, rangeImages.end());
    std::vector<RigidMatrix> deltaRts;
    int pointImageSize = (int)rangeImages.size() - startIdx;
    //RigidMatrix identityRT; identityRT.set_identity();
    deltaRts.reserve(pointImageSize);
    int currIdx = startIdx;
    for (; currIdx < lastDeltaRTs.size(); ++currIdx)
    {
        deltaRts.push_back(lastDeltaRTs[currIdx]);
    }
    for (; currIdx < rangeImages.size(); ++currIdx)
    {
        RigidMatrix rt; rt.set_identity();
        deltaRts.push_back(std::move(rt));
    }

    if (!delete_frames_parallel(RangeImages2DelPoints, deltaRts, parallelNum))
    {
        return false;
    }

    //updata Image in reg
    {
        for (int i = startIdx; i < rangeImages.size(); ++i)
        {
            bool ret(false);
            if (rangeImages[i]->get_vn() < 2500)
                ret = true;
        }
    }
    return true;
}

bool PoseFusionWorker::delete_frames_parallel(std::vector<RangeImageHalf*>& oriDataSet, const std::vector<RigidMatrix>& deltaRts,
    int parallelNum, const float disToIso)
{
    if (oriDataSet.size() != deltaRts.size())
    {
        return false;
    }
#if 0
    auto func = [&](const tbb::blocked_range<size_t>& br)
        {
            for (size_t idx = br.begin(); idx < br.end(); ++idx)
            {
                if (oriDataSet[idx]->get_vn() > 0)
                    if (delete_single_frame_point_teeth(
                        _parentPtr->get_fusiontrack_handle(), *oriDataSet[idx], deltaRts[idx], disToIso) == RetVal_OK)
                        oriDataSet[idx]->squeeze(false);
            }
        };

    tbb::task_arena threadLimit(parallelNum);
    threadLimit.execute([&]
        {
            tbb::parallel_for(tbb::blocked_range<size_t>(0, oriDataSet.size()), func, tbb::auto_partitioner());
        });
#else
    for (int idx = 0; idx < oriDataSet.size(); idx++) {
        if (oriDataSet[idx]->get_vn() > 0) {
            if (delete_single_frame_point_teeth(_parentPtr->get_fusiontrack_handle(), *oriDataSet[idx], deltaRts[idx], disToIso) == 0) {
                oriDataSet[idx]->squeeze(false);
            }
        }
    }
#endif

    return true;
}

void PoseFusionWorker::get_frame_and_rt(int framesNum, std::vector<RangeImageHalf*>& rangeImages, std::vector<RigidMatrix>& deltaRts)
{
    std::vector<RangeImageHalf*> allRangeImages;
    //_parentPtr->get_pointImagesFromResource_callback()(allPointImages);
    _parentPtr->get_record_track_result(allRangeImages);

    int pImagSize = (int)allRangeImages.size();
    const std::vector<RigidMatrix>& deltaRTs = _pRealReg->get_current_deltaRts();
    int startIdx = 0;
    if (framesNum < 0)
        startIdx = 0;
    else
        startIdx = pImagSize - framesNum;
    int fSize = pImagSize - startIdx;
    rangeImages.clear(); rangeImages.resize(fSize);
    copy(allRangeImages.begin() + startIdx, allRangeImages.end(), rangeImages.begin());
    deltaRts.clear(); deltaRts.reserve(fSize);
    int currIdx = startIdx;
    for (; currIdx < deltaRTs.size(); ++currIdx)
    {
        deltaRts.push_back(deltaRTs[currIdx]);
    }
    for (; currIdx < pImagSize; ++currIdx)
    {
        RigidMatrix rt; rt.set_identity();
        deltaRts.push_back(std::move(rt));
    }

}

int PoseFusionWorker::get_frame_number_in_buffer()
{
    std::lock_guard<std::mutex> lockFuard(_mtxForFrameBuffer);
    return (int)_newAddFrameBuffer.size();
}