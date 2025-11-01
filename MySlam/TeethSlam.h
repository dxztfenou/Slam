#pragma once
#include "SlamBuffer.h"
#include "SynchronizedQueue.h"
#include "PointImage.hpp"
#include "RetVal.h"
#include "ScanData.h"
#include "CommonParameter.h"
#include "TrackParameter.h"
#include "FusionParameter.h"
#include "MiddleTree.h"
#include "FusionTsdf.h"
#include "FusionparallelInputDataTeeth.hpp"
#include "Volume.hpp"
#include "RawDataQueue.h"
#include <functional>
#include <Eigen/Core>
#include <map>
#include <condition_variable>
#include <tbb/concurrent_vector.h>

#define PART

typedef int AdtMesh;
class TeethSLAM
{
    typedef std::function<void(std::vector<Eigen::Vector3f>&, std::vector<Eigen::Vector3f>&, Eigen::Matrix4f&)> PointCloudCallBack;
    typedef std::function<void(AdtMesh& mesh, Eigen::Matrix4f&)> MarchingCubeMeshCallBack;
    typedef std::function<void(std::map<int, AdtMesh>& mesh, Eigen::Matrix4f&)> MarchingCubeChunkMeshCallBack;
    typedef std::function<void(bool tracking)> TrackingStatusCallBack;

    typedef std::function<void(ptrScanData buildFusionData)> FUSION_SUCCESS_CALLBACK_TEETH;
    typedef std::function<void(ptrScanData buildFusionData)> FUSION_FAIL_CALLBACK_TEETH;

public:
    struct MiddleDataForTrack
    {
        MiddleDataForTrack()
        {
            _picId = 0;
            _globalPos.set_identity();
            _referFrame.setZero();
        }

        ~MiddleDataForTrack() {}

        void ini(const PointImage& referCloud, const RigidMatrix& referPos, const int debugId)
        {
            _referFrame = referCloud;
            _globalPos = referPos;
            _picId = debugId;
        }

        PointImage _referFrame;  //单帧数据，这个数据在相机坐标系之下
        RigidMatrix _globalPos;  //这个数据从相机坐标系变换到世界坐标系之下的变换
        int _picId;  //当前帧的帧号。
    };

    struct MiddleDataForShowFA
    {
        MiddleDataForShowFA()
        {
            _fusionInputData = NULL;
            _currentPos.set_identity();
            _isUse = false;
        }

        ~MiddleDataForShowFA() {}

        void clear()
        {
            _fusionInputData = NULL;
            _currentPos.set_identity();
            _changeIdTbb.clear();
            _isUse = false;
        }

        void ini(ptrScanData fusionInputData, const RigidMatrix& currentPos)
        {
            _fusionInputData = fusionInputData;
            _currentPos = currentPos;
        }

        ptrScanData _fusionInputData;		//融合的时候输入的数据
        RigidMatrix _currentPos;					//当前帧到世界坐标系的变换矩阵
        tbb::concurrent_vector<MiddleTree::middleTreeNode*> _changeIdTbb;			///<用于标记那些被更新过需要在显示阶段被显示的体块
        //UniformVoxel<typename AdOctree::Leaf<LeafTSDFTeeth>::LeafNode>* _currentUniformVoxel;	///<融合当前帧使用的UniformVoxel

        bool _isUse;								//<当前数据正在被使用
    };

    struct MiddleDataForFusion//里面放的是当前帧数据，以及经过拼接当前帧数据在世界坐标系下的坐标。
    {
        MiddleDataForFusion()
        {
            _globalPos.set_identity();
            _guildFrame.setZero();
            _fusionInPutData = NULL;
            _fusionSeq = 0;
        }

        ~MiddleDataForFusion()
        {
        }

        void ini(const PointImage& guildFrame, const RigidMatrix& referPos, const PointImage& mapPre,
            FusionparallelInputDataTeeth* fusionInPutData, const int fusionSeq)
        {
            _fusionInPutData = fusionInPutData;
            _guildFrame = guildFrame;
            _mapPre = mapPre;
            _globalPos = referPos;
            _fusionSeq = fusionSeq;
        }

        FusionparallelInputDataTeeth* _fusionInPutData;//启动
        PointImage _guildFrame;//单帧数据，用于指导光线投射
        PointImage _mapPre;//光线投射出来，拼接过程中的不动点
        RigidMatrix _globalPos;//这个数据从相机坐标系变换到世界坐标系之下的变换
        int _fusionSeq;//当前片点在整个fusion中序列中图片的ID号。
    };
    /**********************用于多线程并行的中间数据结构************************/

public:
    TeethSLAM() {}
    TeethSLAM(const CommonParameter& commPar, const TrackParameter& trackPar, const FusionParameter& fusionPar);
    virtual ~TeethSLAM();

    void ini(const int treeDepth, const float pointDis, const CameraInParam& cameraInParam, const Eigen::Vector2i& fusionImageSize,
        const int iterNum, const int iterNumFixed, const Eigen::Vector2f& icpDis, const Eigen::Vector2f& icpDisFeature, const float disAvgThread,
        const float disAvgThreadMax, const Eigen::Vector2f& IcpRataRay, const float rataRayMax, const int limitNum, const float currPointOffsetShow,
        const Eigen::Vector2f& viewBox, const int sample, const float rawPointDis, const std::string& outputPath, const float pointBelieveThread,
        const float particleSize, const int particleSample, const float rayCastDis, const int codeNumSet, const float disUniform,
        const float icpDisAvgFeatureThreshold, const Eigen::Vector2f icpRataRayFeature, int fusionLimitNumFeature, int frequencyOfDeleteIsland);

    void reset_fusion_and_track_param(const TrackParameter& trackPar, const FusionParameter& fusionPar);

    RetVal fusion_and_track_parallel(ptrScanData inputData);

    void get_register_par(std::vector<float>& registerPar);

    void reset_code_Num(const int codeNum);

    void output_whole_tree(const std::string& outputPath, const bool isCompact);

    void find_points_of_inconsistent_depth(PointImage& oneFrame, RigidMatrix currPos);

    bool is_ini_success();

    void reset_fusion();

    bool reset_fusion_thread();

    void fusion_start();

    RetVal fusion_pause();

    /**  \brief 判断当前扫描是否稳定，如果连续五帧拼接成功返回RetVal_OK表示稳定，可以开始正式拼接
            *   \param[in] oneFrame								用于验证稳定的当前帧。
            *   \param[out] resultRt							当前帧拼接后得到的RT。
            */
    RetVal check_track_is_stable(const PointImage& oneFrame, RigidMatrix& resultRt); //暂未实现

    /**  \brief 设置扫描进行时时，删除网格孤岛的频率
    *   \param[in] frequencyOfDeleteIsland                           扫描进行时时，删除网格孤岛的频率
    */
    void set_frequency_of_delete_island(int frequencyOfDeleteIsland);


    /**  \brief 输入相机位置以及单片对数据进行融合,fusion按中间结点记录
    *   \param[in] pFusionTrack                         功能类指针
    *   \param[in] oneFrame                             用于融合和跟踪的单片点
    *   \param[in] rt                                   外部输入的当前的相机位置
    *   \param[in] isIntegrate                          當前是否進行融合還是抽取（1）融合（0）抽取
    */
    int fusion_without_track_with_middleNode_parallel(const std::vector<PointImage*>& allsuccessPointImage,
        const std::vector<RigidMatrix>& allSuccessPos, std::vector<unsigned char*>* colorImageSet, const bool isIntergrate, const int codeNum);


    /**  \brief 获得扫描中的面片数据,利用fusion时记录的middle node changeId
*    \param[out] istable                            用于获取点是否得到稳定的vector标识符
*    \param[in] isTexScan                           是否为纹理扫描
*    \param[in] fetchWeight                         获取点云的权重
*    \param[out] vaildNum                           Mesh中有效的点个数
*    \param[out] validFaces                         Mesh中有效的面片个数
*    \param[in] isDeleteIsland                      该功能开启时，算法会依据显示的数据进行孤岛数据删除，并且映射到体块中去
*    \param[in] numThread                           删除孤岛时，判定孤岛的阈值，小于numThread定义为孤岛，当numThread设置为0时，只保留最大的那个岛
*    \param[in] changeId                            告诉软件端被修改点的Id
*    \param[in] colorImage                          用于给场着色的纹理图片指针
*    \param[in] rtToColCor                          这个rt可以将整体模型转到彩色相机坐标系之下
*    \param[in] colorImageSize                      纹理图片的分辨率
*    \param[in] timeCost                            函數執行時間消耗
*    \param[in] isUsevolumeFront                    是否使用前台场
*/
    const AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
        const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, bool isUsevolumeFront = true);
    const AdtMesh& get_show_data_Mesh_with_middleNode(std::vector<float>*& istable, int& vaildNum, int& validFaces, const bool isDeleteIsland,
        const int numThread, std::vector<int>& changeFaceId, std::vector<int>& changeVid, int& timeCost, std::vector<int>*& AIFlag, bool isUsevolumeFront = true);

    /**  \brief 切换完场后，获取网格。
    *   \param[in] isDelIsland                         是否对网格进行删孤岛操作
    *   \param[out] resultMesh                         返回后台场的 mesh 结果
    *   \param[out] pointWeight                        mesh中每个点的权重，也就是每个点的可靠性。
    *   \param[out] vaildNum                           Mesh中有效的点个数
    *   \param[out] validFaces                         Mesh中有效的面片个数
    *   \param[out] timeCost                           算法运行时间
    *   \param[out] AIFlag                             网格顶点的AI信息
    */
    void get_mesh_after_switch_volume(bool isDelIsland, AdtMesh*& resultMesh, std::vector<float>*& pointWeight,
        int& validNum, int& validFaces, const std::vector<int>* AIFlag);


    /**  \brief 并行拼接切换前后场接口,只融合但这不获取网格
    *   \param[in] pointimageSet                       输入的用于融合的点云
    *   \param[in] rt                                  用于融合的点云数据的相机位置
    *   \param[in] codeNum                             执行该函数并行的核数
    */
    RetVal switch_volume_only_fusion_frames(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet,
        const int codeNum);


    /**  \brief 在后台场中融合单帧。
    *   \param[in] pointimageSet                       输入的用于融合的点云
    *   \param[in] rt                                  用于融合的点云数据的相机位置
    *   \param[in] codeNum                             执行该函数并行的核数
    */
    RetVal fusion_frames_in_behind_volume(const std::vector<PointImage*>& pointImageSet,
        const std::vector<RigidMatrix>& rt, const std::vector<unsigned char*>* colorImageSet, const int codeNum);


    /**  \brief 该函数融合全局优化后全部的帧，此时前台场继续实时扫描。在这个函数操作的时候已经默认后台场在场切换过程中被清理干净。
    *   \param[in] pointimageSet                       输入的用于融合的点云
    *   \param[in] rt                                  用于融合的点云数据的相机位置
    *   \param[in] codeNum                             执行该函数并行的核数
    */
    RetVal ini_volume_and_fusion_all_frame(std::vector<PointImage*>& pointImageSet, const std::vector<RigidMatrix>& rt,
        const int codeNum, int& timeCost, std::vector<unsigned char*>* colorImageSet = NULL);

    /**  \brief 根据融合后得到的距离场确定哪些点是杂点，进行距离场的比对，并且将这些杂点标记出来
    *    \param[in] oriDataSet                                 单片点
    *    \param[in] rtSet                                      单片点变换到全局坐标系下的变换
    *    \param[in] disToIso                                   点到等值面阈值，大于这个阈值就删除这个点
    *    \param[in] sampleRate                                 洗单片时，单片的采样率。后台场融合对单片进行4采样，多以后台场融合前的洗单片需要设置为2
    *    \param[in] isUseVolumeBehind                          是否用后台场洗单帧，默认为否，用前台场洗
    */
    RetVal delete_single_frame_through_distoIso(PointImage& oriData, const RigidMatrix& rtSet, const float disToIso, int sampleRate, bool isUseVolumeBehind = false);

    /**  \brief 设置扫描进行时时，删除网格孤岛的频率
            *   \param[in] frequencyOfDeleteIsland                           扫描进行时时，删除网格孤岛的频率
            */
    void set_frequency_of_delete_island(int frequencyOfDeleteIsland);

    bool get_isPause() { return _isPause; }
    const std::vector<RigidMatrix>& get_all_rt() { return _volumeFront->_rtRecord; }
    bool get_isIniSuccess() { return _isIniSuccess; }

    void save_Leaf_teeth(const std::string& savePath, const bool isCompact) const;

    void rigidMatrix_regularization(RigidMatrix& rtForRegu);

    const RigidMatrix& get_current_rt();

    void reset_Point_dis(const float pointDis);


    const Octree<LeafTSDFTeeth>& get_volumeFront_octree() const { return _volumeFront->_pFusion->get_fusion_tree(); }

    void set_cameraInParam(const CameraInParam& camparSetIn);

    void set_icpStableThreadhold(const float stableThreadhold);

    void set_icpStableThresholdFeature(const float stableThreadhold);

    void set_icpStable_ratioTH(const Eigen::Vector2f& stableRatioTH);

    void set_icp_check_threshold(const float validNumMoveOfDisAvgLarge, const float allDisAvgTh, const Eigen::Vector2f& rataRay,
        const float disAvgThOfStable, const Eigen::Vector2f& rataRayOfStable);

    void fusion_success_call_back_bundle(FUSION_SUCCESS_CALLBACK_TEETH successCallBack) { _successCallBack = successCallBack; }
    void fusion_fail_call_back_bundle(FUSION_FAIL_CALLBACK_TEETH failCallBack) { _failCallBack = failCallBack; }

    void close_scan_range_mode();

    RetVal set_scan_range(const std::vector<float>& scanRange);

    std::vector<float> get_scan_range() { return _scanRange; }
    void is_scan_range_mode(bool& isLocalRange) { isLocalRange = _isLocalRange; }

    void get_delete_range_pos(std::vector<int>& deletePointId);

    bool is_lock_volume_mode() { return _isLockVolume; }

    float get_lock_volume_expand_range() { return _lockExpandRange; }

    void close_lock_volume();

    RetVal set_range_scan(const float scanRadius);

    void close_range_scan();

    bool get_is_range_scan() { return _isRangeScan; };

    void ini_range_scan_center_coord();

    inline void enable_scan_plant(bool flag)
    {
        _isScanPlant = flag;
        LeafTSDFTeeth::set_isNonRigid(flag);
    }

    inline void enable_scan_staticLine(bool flag) { _isStaticLineScan = flag; };

    RetVal raycast(const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const bool usePCA = false);

    void set_frame_roi(const Eigen::Vector4i& roi) { _frameROI = roi; }

    void set_texParams(const CameraInParam& texcameraInParam, const RigidMatrix& cam2texRT, const Eigen::Vector2i& texImgSize, const int texSampleRata, const Eigen::Vector3f& moulageColor);

    volumePointer get_volumeFront() { return _volumeFront; }

    void clear_volume(bool isClearFront, bool isClearBehind);

    void register_pointcloud_callback(PointCloudCallBack ptr, MarchingCubeMeshCallBack meshptr, MarchingCubeChunkMeshCallBack chunkmeshptr);
    void register_tracking_status_callback(TrackingStatusCallBack ptr);

    template<typename Derived>
    std::string eigen_to_string(const Eigen::MatrixBase<Derived>& mat) const
    {
        Eigen::IOFormat fmt(Eigen::FullPrecision, 0, " ", "\n", "", "");
        std::ostringstream oss;
        oss << mat.format(fmt);
        return oss.str();
    }

    bool kill_all_thread_and_buffer();

    int  get_current_track_frameid();

    AdtMesh	get_fulljaw_mesh();
    AdtMesh get_frame_mesh(const PointImage& oneFrame, const RigidMatrix& rt);

    void get_fulljaw_meshdata(std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
    void get_frame_meshdata(const PointImage& oneFrame, const RigidMatrix& rt, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);

protected:
    bool get_select_pos_range(PointImage& oneFrame, const RigidMatrix& rt);

    bool get_select_pos_volume(PointImage& oneFrame, const RigidMatrix& rt);

    bool get_select_pos_scan_Range(PointImage& oneFrame, const RigidMatrix& rt);


    /**  \brief 多线程中用于删除杂点的函数
    *   \param[in] frameId                          用于删除杂点的参考帧在_rawDataQueue 中的Id
    *   \param[in] posRT                            删除杂点的当前帧到世界坐标系的变换矩阵
    *   \param[in] frameId                          删除杂点的当前帧
    */
    void delete_frame_thread(int frameId, const RigidMatrix& posRT, PointImage& frameData);

    /**	\brief 通过光线投射的方法找到模型中的杂数据，通过削减权重的方式累积
    *    \param[in] octreeObject                                      输入的树对象
    *    \param[in] mesh											  输入的当前的网格
    *    \param[in] viewPoint                                         当前相机位置
    *    \param[in] guildFrame                                        正确的那片点
    *    \param[out] changeMiddleNodePtr                              权重更新的树节点
    *    \param[out] reWeightRatio                                    削减权重的比例，越大削减越快
    *    \param[in] isPlant											  当前是否为种植杆模式（单帧存在解码错误的数据，会导致误删除）
    */
    void reduce_weight_of_volume_through_raycast(const PointImage& currentFrame, const RigidMatrix& viewPoint,
        tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio);

    /**  \brief 多线程中用于获取光线投射的指导帧
    *    \param[out] _projectGuid                       用于指导光线投射的点云
    *    \param[in] _mapPre                             当前用于融合的点云
    *    \param[in] rtBeFrame                           指导点云移动的RT
    */
    void get_projectguid_thread(const RigidMatrix& rtBeFrame, const PointImage& mapCurr, const PointImage& mapPre, PointImage& projectGuid);

    /**	 \brief 融合
    */
    void fusion(ptrScanData currFrame, const RigidMatrix& rtToglobalPos, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& changeIdTbb, bool isRayCastBothWay = false);

    /**  \brief 粗拼接，并且刪除當前幀的噪声数据
    */
    bool groud_regist_and_delete_noise(const PointImage& mapPre, PointImage& currFrame, int& pointsNum, int frameId);

    /**  \brief 精配准
    */
    bool fine_regist(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame);

    /**  \brief 精配准, 口内种植杆，无牙颌精拼接
    */
    bool fine_regist_nonRigid(const PointImage& referFrame, const PointImage& currFrame, const int currFramePointsNum, float& residual, int frameId, bool& isTrackWithPreFrame);

    /** \brief 光线投射
    */
    void rayCast(const PointImage& currFrame, const RigidMatrix& currRt);

    /**  \brief删除当前单帧井深以外的数据
    */
    void deletePointsOfOutDepth(PointImage& currentFrame);

    bool feature_align_updata_dataForTrack(ptrScanData currentFrameData, MiddleDataForTrack& dataForTrack);
    bool feature_align_and_check(const ptrScanData thisFrameData, const Cloud* cloud, RigidMatrix& featureAlignResult);
    bool feature_align(const ptrScanData thisFrameData, const Cloud* cloud, std::vector<RigidMatrix>& featureAlignResult);

    /**  \brief 跟踪融合线程函数
    */
    virtual void track_and_fusion_thread_function();

    /*	\brief 融合的线程函数
    */
    void fusion_thread_function();

    /**  \brief 抽网格线程函数
    */
    void get_show_thread_function();

    /////////////////isdebug//////////////
    void debug_Printf_Frame(const PointImage& currFrame, const PointImage& referFrame, const RigidMatrix& rtToGlobal,
        const RigidMatrix& rt, bool isTrackSuccess, const RigidMatrix& groudrt, float avgDis);

protected:
    volume _volumeFirst, _volumeSecond;//两个场
    volumePointer _volumeFront, _volumeBehind;//前台场 后台场的指针
    FusionTsdf<LeafTSDFTeeth>* _pFusionOneFrame = nullptr; //单帧体素场

#ifndef PART
    ParticleTrack* _particleTrackRough;//粒子滤波跟踪类指针粗拼接			
    IcpBaseOnCam* _pIcpRough;//用于粗拼接的Icp指针			
    IcpBaseOnCam* _pIcpFine;//用于精拼接的Icp指针
#endif // !PART


    int _frequencyOfDeleteIsland; //扫描进行时时，删除孤岛的频率
    int _icpLimitNum;//输入用于融合的点最小点个数限制，小于数，点太少不可靠，不进行跟踪和融合

    Eigen::Vector2f _icpDisFeature;///<记录在验证特征拼接icp在迭代过程中距离的收敛参数
    PointImage _currFrame;//当前输入点的拷贝，用於作爲最終融合點的拷貝
    PointImage _mapPre;//光线投射出来，拼接过程中的不动点

    bool _isIniSuccess;//判定初始化是否成功

    CameraInParam _cameraInParam;//采集数据相机内参
    Eigen::Vector2i _fusionImageSize;//相机分辨率
    Eigen::Vector2f _viewBox;//该变量用于控制光线投射的距离（0）为最短距离（1）为最长距离
    RigidMatrix _icpIniPosition, _groudIcpResult;//（1）粒子跟踪后得到的位置，用于icp跟踪的初始位置（2）粗拼接結果
    Eigen::Vector4i _frameROI;//单帧数据在像平面的ROI,wMin,wMax,hMin,hMax

    FusionAttach<LeafTSDFTeeth>* _fusionAttach;

    int _normalRange;//在光线投射出来的那片点求法相时，用于拟合平面的临域大小
    float _disThread;//在拟合平面时，如果点和中心在相机Z轴方向上的差距大于该值时，该点不参与拟合
    float _pointBelieveThread;//可靠点的权重，一般是大于非边缘点的权重

    std::string _outputPath;//调试变量，调试打印输出的路径

    tbb::concurrent_vector<Eigen::Vector3i>_deleteVolume;///<在光线投射删点过程中，用于记录那些被设定为杂点的体块ID

    int _debugPic;//调试时输入的图片id号
    float _rayCastDis;//光线投射时，在指导点前后_rayCastDis距离内进行光线投射

    PointImage _oneFrameCopy;//用于拷贝当前帧数据
    RigidMatrix _rtTwoFrame;//两帧之间求得rt的结果

    float _corrDisThr;//在找对应点时，判断两个点是否为对应点时的距离阈值
    float _noisyDetectAngelThreshold;//运动夹角和运动主方向夹角阈值，大于这个阈值就判断为杂点
    int _numForDelNosi;//参与杂点删除的帧数，即用当前点后多少帧点删除杂点
    float _deleteDisThread;//在删除杂点时对应点之间距离阈值，大于这个值这组对应点将会被删除
    float _deleteDisIcpThread;//在删除杂点时对应点之间距离阈值，大于这个值这组对应点将会在Icp过程中被隐藏			
    bool _isDebug;//是否进入调试模式的变量

    bool _isScanPlant;//<是否在扫描种植牙
    float _icpStableThreadholdFeature;//is_feature_aline_right 阶段 icpStableThreadhold 的值

    int _isNoisyThreshold;//评判一个点是否为杂点的阈值，只有当有大于_isNoisyThreshold片点认为这个点是杂点，这个点才会被删除

    RawDataQueue _rawDataQueue;//原始精拼接后數據的隊列
    RawDataQueue::rawData _nowRawData;///<公用的精拼接位置數據
    PointImage _projectGuid;///<光线投射指引点
    int _deleteRefFrameId;///<用於刪點的那個幅面ID

    int _codeNumSet;//设置cpu并行核心数
    int _trackCostTime;//跟踪和拼接所消耗的时间微妙
    bool _isGrougRegSuccess;//判断粗拼接是否成功的变量
    float _whyFeatureAlinFail;//输出特征拼接为什么失败

    bool _isLocalRange;//是否是全范围扫描 初始化为true
    std::vector<float> _scanRange; //区域扫描模式下体块的包围核大小。[0]xMin  [1]xMax  [2]yMin  [3]yMax  [4]zMin  [5]zMax
    std::vector<int> _deletePointId;//在区域锁定以及范围扫描下，在锁定区域外的单片点的ID

    bool _isLockVolume;//是否开启体块锁定模式
    float _lockExpandRange; //以某点为中心，锁定的体块范围

    RigidMatrix _rtForReturn;//在get_Current_rt时专门用来在_rtRecord.size() == 0时用来返回的。
    PointImage _theLastFrame;//用于记录在后台场融合时的最后一帧，用于在后太场切换之后从场中光线投射一帧数据用于后续扫描。

    bool _isRangeScan;//是否开启区域扫描
    float _rangeScanRadius;//区域扫描的半径

    Eigen::Vector3f _rangeCenterCoord;///当前场的质心
    Eigen::Vector3f _maxCoord; ///当前场的最大坐标点
    Eigen::Vector3f _minCoord; ///当前场的最小坐标点

    bool _isStaticLineScan; //是否是肌静力线扫描，（后续可用于非刚体扫描）

    //单帧的有效区域
    Eigen::Vector2i _limitWidth; //像素X的有效起始坐标和结束坐标
    Eigen::Vector2i _limitHeight;//像素Y的有效起始坐标和结束坐标

    PointImage _framePre; ///<记录前一帧数据，拼接失败后和前一帧进行拼接
    RigidMatrix _rtToGlobalOfFramePre; ///<前一帧数据到世界坐标系的RT

    PointCloudCallBack _pointCloudcb = nullptr;
    MarchingCubeMeshCallBack _mcMeshcb = nullptr;
    MarchingCubeChunkMeshCallBack _mcChunkMeshcb = nullptr;
    TrackingStatusCallBack		_trackingStatuscb = nullptr;

    bool _isSwitching; //是否正在进行后场切换
    tbb::concurrent_vector<MiddleTree::middleTreeNode*> _ChangeIdDuringSwitching; //switch 期间fusion产生的changid

    Eigen::Vector2f _icpRataFeature;///<用于特征拼接icp验证阶段是否正确的收敛准则
    float _disAvgThreadFeature;///<用于特征拼接icp验证阶段收敛阈值
    int _pointsNumThresholdFeature;///<用于特征拼接icp验证阶段 判断用于进行ICP的固定帧有效点数阈值
    Cloud _objCloud; // 用于特征拼接的当前单帧点云
    Cloud _refCloud; // 用于特征拼接的整体点云
    bool _isUpdateWholeCloud; ///<特征拼接时，是否更新整体点云

    bool _isPause;
    bool _isClearBufferForTrack; ///<是否清理 _bufferForTrack中的参考帧
    MiddleDataForTrack _dataForTrack; ///<用于跟踪的参考帧

    //MTBuffer::MtBuffer<MiddleDataForFusion>*_bufferForFusion;///<记录了单帧数据，单帧数据变换到全局坐标系下的变换,以及用于光线投射的指导帧。
    //MTBuffer::MtBuffer<FusionparallelInputDataTeeth>*_bufferCurrentFrame;///<记录将要用于跟踪的单数帧。
    //AdSlam::SlamBuffer<AdSlam::ScanData>* _bufferCurrentFrame;///<记录将要用于跟踪的单数帧。
    SynchronizedQueue<ptrScanData>  _bufferCurrentFrame;

    SlamBuffer<MiddleDataForShowFA>* _bufferForFusion;///<用于融合的数据
    SlamBuffer<MiddleDataForShowFA>* _bufferForShow;///<记录了回调函数要交给软件端获取的数据
    std::vector<MiddleDataForShowFA> _dataForShowArray; //此案成间MiddleDataForShowFA传递的内存池

    std::mutex _lockForScanState;///<为了防止重复写扫描状态
    std::mutex _lockForShow;///<<防止fusion与获取显示数据同时操作的锁，防止同时读写
    std::mutex _lockForRayCast;///<防止fusion与光线投射同时操作的锁，防止同时读写
    std::mutex _lockForGetResult;///<为了防止软件端在获取融合结果时和fusion同时读写	
    std::mutex _lockForChangeMesh; ///<防止对_volumeFront->_fusionMarchingCube->_meshshow 同时读写
    std::mutex _lockForRawDataQueue;///<防止对数据队列变量 _rawDataQueue 同时读写
    std::mutex _lockForDelFrame;//<防止洗单帧操作时同时修改网格
    std::condition_variable_any _delFramesCond;
    bool _isRunGetShow = false;

    std::thread* _trackThread;///<跟踪线程
    std::thread* _fusionThread;///<融合线程
    std::thread* _getShowThread;///<显示线程

    FUSION_SUCCESS_CALLBACK_TEETH _successCallBack;///<跟踪成功回调函数对象
    FUSION_FAIL_CALLBACK_TEETH _failCallBack;///<跟踪失败回调函数对象
    //ILLEGAL_INPUT_CALLBACK_TEETH _illegalInputCallBack;///<无效值输入回调
    //FEATURE_ALINE_SUCCESS_CALLBACK_TEETH _featureAlineSuccessCallBack; ///<特征拼接成功后的回调函数



    //bool _isShowCostTime;
    bool _printfFrameWithTrackFaild;
    bool _printfFrameWithTrackSuccess;
    bool _printfFrameWithfeatureAlignSuccess;
    bool _printfFrameWithFeatureFaild;

    std::atomic<int>	 _currentTrackFrameid = 0;
};
