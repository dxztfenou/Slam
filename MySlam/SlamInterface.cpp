#include "SlamInterface.h"
#include <iostream>
#include <fstream>
#include <filesystem>
#include "FusionParIScan.h"
#include "ParamsJson.h"
#include "ContinuousRegistration.h"

static void DefaultMapCallback(void*, PointImage*, RigidMatrix) {}

SlamInterface::SlamInterface()
{
}

SlamInterface::~SlamInterface()
{
    Stop();
}

/*---------------------------------------
 * 初始化系统
 * @param jsonConfig: JSON格式的配置字符串，若为空则使用默认参数
 ---------------------------------------*/
bool SlamInterface::Init(const std::string& jsonConfig)
{
    _fusionMgr = std::make_shared<FusionAlgoManagerTeeth>();

    // 1)先用默认值初始化参数
    FusionParameter fusionPar;    fusionPar.set_default_parameter();
    TrackParameter trackPar;      trackPar.set_default_parameter();
    CommonParameter commonPar;    commonPar.set_default_parameter();

    // 2) 如果提供了JSON配置，从JSON字符串加载参数并覆盖默认值
    //if (!jsonConfig.empty()) {
    //std::string err;
    //    if (!LoadAlgParamsFromString(jsonConfig, fusionPar, trackPar, commonPar, &err)) {
    //        // 继续使用默认参数
    //        std::cerr << "SlamInterface Init: Failed to load params from JSON: " << err << std::endl;
    //    }
    //}

            std::filesystem::path jsonPath = std::filesystem::current_path() / "algPara.json";
        std::string err;
        if (std::filesystem::exists(jsonPath)) {
            if (LoadAlgParamsFromFile(jsonPath, fusionPar, trackPar, commonPar, &err)) {
                std::cout << "已从 JSON 载入参数: " << jsonPath.string() << std::endl;
            }
            else {
                std::cerr << "读取 algPara.json 失败，沿用默认参数。原因: " << err << std::endl;
            }
        }
        else {
            std::cout << "未找到 algPara.json，沿用默认参数。查找路径: " << jsonPath.string() << std::endl;
        }

        // 3) 打印当前配置参数到控制台
        std::cout << "================ 当前配置参数 ================\n";
        commonPar.Print(std::cout);
        fusionPar.Print(std::cout);
        trackPar.Print(std::cout);
        std::cout << "=============================================\n" << std::endl;

    // 3)组装 FusionParIScan，并设置实时/删孤岛参数
    ContinuousRegistration::Option opt = ContinuousRegistration::Option::defaul();
    FusionParIScan allPar(fusionPar, trackPar, commonPar, DefaultMapCallback);
    allPar.set_realTimeRegPar(false, opt, false);
    allPar.set_deleteIsLandPara(0,0,0);

    // 4) 初始化算法并启动融合线程与缓冲
    if (!_fusionMgr->ini(&allPar)) {
        std::cerr << "SlamInterface Init---> manager ini() failed" << std::endl;
        return false;
    }

    // 5) 获取融合缓冲区指针
    pSlamBuffer = _fusionMgr->get_fusion_buffer();

    if (!_fusionMgr->is_algorithim_initialized()) {
        std::cerr << "SlamInterface Init---> manager ini() failed" << std::endl;
        return false;
    }

    std::cout << "SlamInterface---> Init success." << std::endl;

    if (_trackingCallback)
        _trackingCallback(false);  // 通知：初始化完成，但还未开始跟踪

    _fusionMgr->fusion_start();

    return true;
}

/*---------------------------------------
 * 开始
 ---------------------------------------*/
bool SlamInterface::Start()
{
    //_fusionMgr->fusion_start();
    std::cout << "SlamInterface---> start." << std::endl;
    return true;
}

/*---------------------------------------
 * 暂停
 ---------------------------------------*/
bool SlamInterface::Pause()
{
    _fusionMgr->fusion_pause();

    if (_trackingCallback)
        _trackingCallback(false);  // 通知：跟踪已停止

    std::cout << "SlamInterface---> start." << std::endl;
    return true;
}

/*---------------------------------------
 * 停止
 ---------------------------------------*/
bool SlamInterface::Stop()
{
    if (!_fusionMgr) return false;

    _fusionMgr->fusion_end();
    _fusionMgr->release();
    _addFrameWorker->set_stop(true);
    _poseFusionWorker->enable_back_field_fusion(false);
    _isRunning = false;

    if (_trackingCallback)
        _trackingCallback(false); // 通知：跟踪已停止

    std::cout << "SlamInterface---> Stop." << std::endl;
    return true;
}

/*---------------------------------------
 * 添加帧（帧ID：外部调用者赋值）
 ---------------------------------------*/
bool SlamInterface::InputFrameMat(cv::Mat& imgDepth, cv::Mat& imgColor, cv::Mat& imgNorm, int id)
{
    PointImage* ptImg = new PointImage();

    // zhou_1106 注意后面要改成参数化
    ptImg->ini(424, 400);
    ptImg->setZero();
    ptImg->set_camPar(CameraInParam(3114.5987, 3114.5987, 199.63, 259.62));
    ptImg->set_leftupcoor(Eigen::Vector2f({ 0.0f, 0.0f }));
    ptImg->set_sampleX(2);
    ptImg->set_sampleY(2);

    ptImg->enable_vFlag();
    ptImg->enable_vWeight();
    ptImg->enable_vNormal();

    for (int v = 0; v < imgDepth.rows; ++v)
    {
        for (int u = 0; u < imgDepth.cols; ++u)
        {
            const cv::Vec3f& xyz = imgDepth.at<cv::Vec3f>(v, u);
            const cv::Vec3f& nxnynz = imgNorm.at<cv::Vec3f>(v, u);
            if (xyz[2] <= 0) {
                continue;
            }

            Eigen::Vector3f Coord({ xyz[0], xyz[1], xyz[2] });
            Eigen::Vector3f normal(nxnynz[0], nxnynz[1], nxnynz[2]);

            int m = v * imgDepth.cols + u;

            ptImg->set_vCoord(m, Coord);
            ptImg->set_vNrv(m, normal);
            ptImg->set_vWeight(m, 1);
        }
    }

    CloudWithWeight* pWCloud = new CloudWithWeight();
    pWCloud->enable_vWeight();
    pWCloud->set_vWeights(ptImg->get_vWeights());

    ReturnDataRebuildTeeth* pRebuildRetData = new ReturnDataRebuildTeeth();
    pRebuildRetData->set_current_frame(ptImg, pWCloud);
    pRebuildRetData->set_picture_id(id);

    FusionDataTeeth* pFusionData = new FusionDataTeeth();
    pFusionData->set_fusion_param(false, true, 300, 30);
    pFusionData->_frameId = id;

    std::shared_ptr<ScanData> pScanData = std::make_shared<ScanData>();
    pScanData->set_rebuild_return_data(pRebuildRetData);
    pScanData->set_fusion_data(pFusionData);
    pScanData->set_fusion_return_data(new ReturnDataFusionTeeth());
    
    if (pSlamBuffer)
        pSlamBuffer->put(pScanData);

    // 旧版兼容回调
    if (_cloudCallback)
    {
        std::vector<Eigen::Vector3f> Coords, normals; //_zhou_1106 确定新版本要用的话再在前面声明并逐个赋值
        Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
        _cloudCallback(Coords, normals, pose);
    }

    if (_trackingCallback)
        _trackingCallback(true);


    return true;
}

/*---------------------------------------
 * 输出点云结果
 ---------------------------------------*/
 // 借鉴老版本接口结构
void SlamInterface::OutputPointClouds(std::vector<Eigen::Vector3f>& points,
    std::vector<Eigen::Vector3f>& normals,
    std::vector<Eigen::Vector3f>& colors)
{
    // _zhou_1106_从 FusionAlgoManagerTeeth 导出融合后的结果（若有可替换成实际函数）
    //_fusionMgr->export_reconstructed_points(points, normals, colors);

    return;
}

/*---------------------------------------
 * 保存 Mesh（简单保存点云为txt）
 ---------------------------------------*/
bool SlamInterface::SaveMesh(const std::string& path)
{
    std::vector<Eigen::Vector3f> pts, normals, colors;
    OutputPointClouds(pts, normals, colors);

    if (pts.empty())
        return false;

    std::ofstream out(path);
    if (!out.is_open()) return false;

    for (size_t i = 0; i < pts.size(); ++i)
    {
        Eigen::Vector3f p = pts[i];
        Eigen::Vector3f c = (i < colors.size()) ? colors[i] : Eigen::Vector3f(0.7f, 0.7f, 0.7f);
        out << p.x() << " " << p.y() << " " << p.z() << " "
            << c.x() << " " << c.y() << " " << c.z() << "\n";
    }
    out.close();

    std::cout << "SlamInterface---> Mesh saved to " << path << std::endl;
    return true;
}

/*---------------------------------------
 * 回调注册
 ---------------------------------------*/
void SlamInterface::SetPointCloudCallback(mastercontrol::PointCloudCallBackPtr cb)
{
    _cloudCallback = cb;
}

void SlamInterface::SetMeshCallback(mastercontrol::MarchingCubeMeshCallBack cb)
{
    _meshCallback = cb;
}

void SlamInterface::SetChunkMeshCallback(mastercontrol::MarchingCubeChunkMeshCallBack cb)
{
    _chunkMeshCallback = cb;
}

void SlamInterface::SetTrackingStatusCallback(mastercontrol::TrackingStatusCallBack cb)
{
    _trackingCallback = cb;
}
