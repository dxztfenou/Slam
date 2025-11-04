#include "FusionParIScan.h"
#include "FusionAlgoManagerTeeth.h"
#include "CloudWithWeight.h"
#include "ReturnDataRebuildTeeth.h"
#include "FusionDataTeeth.h"
#include "ReturnDataFusionTeeth.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <memory>
#include <filesystem>

void foo(void*, PointImage*, RigidMatrix)
{
    std::cout << "foo\n";
    return;
}

int main()
{
    std::cout << "Hello world!\n";

    FusionParameter fusionPar;
    fusionPar.set_default_parameter(false);

    TrackParameter trackPar;
    trackPar.set_default_parameter();

    CommonParameter commonPar;

    FusionParIScan allPar(fusionPar, trackPar, commonPar, foo);

    FusionAlgoManagerTeeth mgr;
    mgr.ini(&allPar);
    mgr.fusion_start();
    SlamBuffer<ScanData>* pSlamBuffer = mgr.get_fusion_buffer();

    std::filesystem::path root = std::filesystem::path(R"(D:\DataSet\FileServerShared\DataSet\output)");

    for (int i = 0; i < 20; i++)
    {
        std::filesystem::path folder = root / std::to_string(i);
        std::filesystem::path fileDepth = folder / "0.exr";
        std::filesystem::path fileNorm = folder / "1.exr";
        cv::Mat imgDepth = cv::imread(fileDepth.string(), cv::IMREAD_UNCHANGED);
        cv::Mat imgNorm = cv::imread(fileNorm.string(), cv::IMREAD_UNCHANGED);

        PointImage* ptImg = new PointImage();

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
        pRebuildRetData->set_picture_id(i);

        FusionDataTeeth* pFusionData = new FusionDataTeeth();
        pFusionData->set_fusion_param(false, true, 300, 30);
        pFusionData->_frameId = i;

        std::shared_ptr<ScanData> pScanData = std::make_shared<ScanData>();
        pScanData->set_rebuild_return_data(pRebuildRetData);
        pScanData->set_fusion_data(pFusionData);
        pScanData->set_fusion_return_data(new ReturnDataFusionTeeth());

        pSlamBuffer->put(pScanData);
    }
    // gr
}
