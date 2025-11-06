//#include "FusionParIScan.h"
//#include "FusionAlgoManagerTeeth.h"
//#include "CloudWithWeight.h"
//#include "ReturnDataRebuildTeeth.h"
//#include "FusionDataTeeth.h"
//#include "ReturnDataFusionTeeth.h"
//#include "ParamsJson.h"
//#include <opencv2/opencv.hpp>
//#include <iostream>
//#include <memory>
//#include <filesystem>
//#include <string>
//
//void foo(void*, PointImage*, RigidMatrix)
//{
//    std::cout << "foo_FusionTrackWorker::add_frame_after_fusion. \n";
//    return;
//}
//
//int main(int argc, char* argv[])
//{
//    // Command-line: frames_dir startIdx count
//    if (argc < 4) {
//        std::cout << "Usage: " << argv[0] << " <frames_dir> <startIdx> <count>" << std::endl;
//        return -1;
//    }
//
//    std::string path = argv[1]; // set your frames directory here
//    int startIdx = std::stoi(argv[2]);                      // start frame index
//    int count = std::stoi(argv[3]);                       // number of frames to process
//
//    // 1) 先用默认值初始化
//    FusionParameter fusionPar;
//    fusionPar.set_default_parameter();
//
//    TrackParameter trackPar;
//    trackPar.set_default_parameter();
//
//    CommonParameter commonPar;
//    commonPar.set_default_parameter();
//
//    // 2) 尝试读取 ./algPara.json 并覆盖默认值（缺失字段不影响默认）
//    {
//        std::filesystem::path jsonPath = std::filesystem::current_path() / "algPara.json";
//        std::string err;
//        if (std::filesystem::exists(jsonPath)) {
//            if (LoadAlgParamsFromFile(jsonPath, fusionPar, trackPar, commonPar, &err)) {
//                std::cout << "已从 JSON 载入参数: " << jsonPath.string() << std::endl;
//            }
//            else {
//                std::cerr << "读取 algPara.json 失败，沿用默认参数。原因: " << err << std::endl;
//            }
//        }
//        else {
//            std::cout << "未找到 algPara.json，沿用默认参数。查找路径: " << jsonPath.string() << std::endl;
//        }
//
//        // 3) 打印当前配置参数到控制台
//        std::cout << "================ 当前配置参数 ================\n";
//        commonPar.Print(std::cout);
//        fusionPar.Print(std::cout);
//        trackPar.Print(std::cout);
//        std::cout << "=============================================\n" << std::endl;
//    }
//
//    FusionParIScan allPar(fusionPar, trackPar, commonPar, foo);
//    {
//        ContinuousRegistration::Option opt = ContinuousRegistration::Option::defaul();
//        allPar.set_realTimeRegPar(false, opt, false);
//        allPar.set_deleteIsLandPara(0, 0, 0);
//    }
//
//    FusionAlgoManagerTeeth mgr;
//    mgr.ini(&allPar);
//    mgr.fusion_start();
//    SlamBuffer<ScanData>* pSlamBuffer = mgr.get_fusion_buffer();
//
//    for (int i = startIdx; i < count; i++)
//    {
//        std::filesystem::path folder = path + "/" + std::to_string(i);
//        std::filesystem::path fileDepth = folder / "0.exr";
//        std::filesystem::path fileNorm = folder / "1.exr";
//        cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
//        cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);
//
//        PointImage* ptImg = new PointImage();
//
//        ptImg->ini(424, 400);
//        ptImg->setZero();
//        ptImg->set_camPar(CameraInParam(3114.5987, 3114.5987, 199.63, 259.62));
//        ptImg->set_leftupcoor(Eigen::Vector2f({ 0.0f, 0.0f }));
//        ptImg->set_sampleX(2);
//        ptImg->set_sampleY(2);
//
//        ptImg->enable_vFlag();
//        ptImg->enable_vWeight();
//        ptImg->enable_vNormal();
//
//        for (int v = 0; v < imgDepth.rows; ++v)
//        {
//            for (int u = 0; u < imgDepth.cols; ++u)
//            {
//                const cv::Vec3f& xyz = imgDepth.at<cv::Vec3f>(v, u);
//                const cv::Vec3f& nxnynz = imgNorm.at<cv::Vec3f>(v, u);
//                if (xyz[2] <= 0) {
//                    continue;
//                }
//
//                Eigen::Vector3f Coord({ xyz[0], xyz[1], xyz[2] });
//                Eigen::Vector3f normal(nxnynz[0], nxnynz[1], nxnynz[2]);
//
//                int m = v * imgDepth.cols + u;
//
//                ptImg->set_vCoord(m, Coord);
//                ptImg->set_vNrv(m, normal);
//                ptImg->set_vWeight(m, 1);
//            }
//        }
//
//        CloudWithWeight* pWCloud = new CloudWithWeight();
//        pWCloud->enable_vWeight();
//        pWCloud->set_vWeights(ptImg->get_vWeights());
//
//        ReturnDataRebuildTeeth* pRebuildRetData = new ReturnDataRebuildTeeth();
//        pRebuildRetData->set_current_frame(ptImg, pWCloud);
//        pRebuildRetData->set_picture_id(i - startIdx);
//
//        FusionDataTeeth* pFusionData = new FusionDataTeeth();
//        pFusionData->set_fusion_param(false, true, 300, 30);
//        pFusionData->_frameId = i - startIdx;
//
//        std::shared_ptr<ScanData> pScanData = std::make_shared<ScanData>();
//        pScanData->set_rebuild_return_data(pRebuildRetData);
//        pScanData->set_fusion_data(pFusionData);
//        pScanData->set_fusion_return_data(new ReturnDataFusionTeeth());
//
//        pSlamBuffer->put(pScanData);
//    }
//    // 收尾：停止内部线程并释放资源
//    mgr.fusion_end();
//    mgr.release();
//
//    return 0;
//}
