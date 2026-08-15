#pragma once
//#include "RetVal.h"
#include "Traits.h"
#include "Octree.hpp"
#include "Leaf.hpp"
#include "CloudForParallel.h"
#include "BottomTreeCoordShiftAndLeafShift8leaf.h"
#include "MiddleNodeNeighbors.h"
#include "PointImage.h"
#include "RigidMatrix.h"
#include <Eigen/Core>
#include <tbb/concurrent_vector.h>
#include <tbb/concurrent_unordered_map.h>
#include <array>
#include <thread>
#include <iostream>

#define GET_WEIGHT(t0,w0,t1,w1) weight = (w0 * std::fabs(t1) + w1 * std::fabs(t0)) / (std::fabs(t0) + std::fabs(t1));

#define GET_LEAF_INFO(l) \
    if (l) { \
        leafVector.push_back(l->get_tsdf()); \
        leafWeight.push_back(l->get_weight()); \
        isLock |= l->get_isLock(); \
    } else { \
        leafVector.push_back(0); \
        leafWeight.push_back(0); \
    }

#define GET_LEAF_INFO_AT(l, idx) \
    if (l) { \
        leafVector[idx] = l->get_tsdf(); \
        leafWeight[idx] = l->get_weight(); \
        isLock |= l->get_isLock(); \
    } else { \
        leafVector[idx] = 0; \
        leafWeight[idx] = 0; \
    }

template<class LeafData> class RayDelete;
template<class LeafData> class RayCastNormal;
template<class LeafData> class RayCastPoint;
template<class LeafData> class RayCastCloud;

template<class LeafData>
class FusionAttach
{
public:
    FusionAttach<LeafData>(int codeNumSet = std::thread::hardware_concurrency()) { _codeNumSet = codeNumSet; }

    RetVal raycast(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
        const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild,
        const Eigen::Vector2f& viewBox, const int normalRange, const float disThread,
        const float guildDis, const bool usePCA = false);

    RetVal raycast_teeth(const Octree<LeafData>& octreeObject, const PointImage& guideFrame,
        const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuide,
        const Eigen::Vector2f& viewBox, const int normalRange, const float disThread,
        const float guildDis, bool isStaticLineScan = false, const bool usePCA = false);

    void raycast_cloud_guild(const Octree<LeafData>& octreeObject, const Cloud& guildCloud,
        const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis);

    void raycast_exactPoint_tbb(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
        const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild,
        const Eigen::Vector2f& viewBox, const std::vector<int>& vaildIds, const int idd, const float guildDis);

    void raycast_exactPoint_teeth_tbb(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
        const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild,
        const Eigen::Vector2f& viewBox, const int pN, const float guildDis, bool isStaticLineScan);

    void raycast_exactPoint_teeth_foreach(const int pN, const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
        const RigidMatrix& viewPoint, const bool ifGuild,
        const Eigen::Vector2f& viewBox, const float guildDis, bool isStaticLineScan, int volumeLimit, float timestep, const Eigen::Vector3f rayStart, PointImage& resultFrame);

    //void raycast_exactCloud_tbb(const Octree<LeafData>& octreeObject, const Cloud& guildCloud,
    //    const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis, const int pN);

    void get_raycast_box(float& timeBegin, float& timeEnd, const Eigen::Vector3f& rayStartOri,
        const Eigen::Vector3f& rayDir, const Octree<LeafData>& octreeObject);

    void count_normal_cross_tbb(PointImage& resultFrame, const int vaildID, const float disthres);

    RetVal delete_noisy_through_rayCast(const Octree<LeafData>& octreeObject, const RigidMatrix& viewPoint,
        const PointImage& guildFrame, const Eigen::Vector2f& viewBox, tbb::concurrent_vector<Eigen::Vector3i>& deleteVolume);

    void reduce_weight_through_raycast(Octree<LeafData>& octreeObject, const RigidMatrix& viewPoint, const PointImage& guildFrame,
        tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio, const bool isPlant = false);

    void get_noisy_onray_tbb(const Octree<LeafData>& octreeObject, const RigidMatrix& viewPoint, const PointImage& guildFrame,
        const Eigen::Vector2f& viewBox, tbb::concurrent_vector<Eigen::Vector3i>& deleteVolumep, const int pN, const float nearDepth);

    void count_normal_cross_parallel(PointImage& resultFrame, const float disThres);

    float get_tsdf_value(const Octree<LeafData>& octreeObject, const Eigen::Vector3i& volumeId);

    float get_tsdf_value_using_parentId(const Octree<LeafData>& octreeObject, const Eigen::Vector3i& volumeId,
        const typename Leaf<LeafData>::LeafNode* beginleafNode);

    float interpolate_trilineary(const Octree<LeafData>& octreeObject, const Eigen::Vector3f& interPoint, const int volumeLimit);

    void get_show_data(Octree<LeafData>& octreeObject, CloudForParallel& showCloud, const float fetchWeight,
        const Eigen::Vector3f& camDir, const tbb::concurrent_vector<MiddleTree::middleTreeNode*>& volumeChangedId);

    float interpolate_trilineary_teeth(const Octree<LeafData>& octreeObject, const Eigen::Vector3f& interPoint,
        const int volumeLimit, float& weight, bool& isLock);

    void reset_code_Num(const int codeNum) { _codeNumSet = codeNum < 1 ? 1 : codeNum; }

private:

    void raycast_exact_point(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
        const RigidMatrix& viewPoint, PointImage& resultFrame);

    void raycast_exactPoint_parallel(const Octree<LeafData>& octreeObject, const PointImage& guildFrame, const RigidMatrix& viewPoint,
        PointImage& resultFrame, const bool ifGuild, const Eigen::Vector2f& viewBox, const float guildDis);

    void get_raycast_begin(float& beginTime, float endTime, const Eigen::Vector3f& rayStartOri,
        const Eigen::Vector3f& rayDir, const Octree<LeafData>& octreeObject);

    Eigen::Vector3f computer_coord_ray_across_plane(const Eigen::Vector3f& rayCurrentposition,
        const Eigen::Vector3f& cobeCoord, const Eigen::Vector3f& rayDirect, float pointDis);

    //float get_tsdf_value_vector_field(const Octree<LeafData>& octreeObject, const Eigen::Vector3i& volumeId);

private:
    //Octree<IsVaildCube>* _isVaildTree;
    int _codeNumSet = std::thread::hardware_concurrency(); ///<cpu并行线程数控制
    //Parallel _parallel;
    BottomTreeCoordShiftAndLeafShift8leaf _8leafShift;
};

#include "RayCastCloud.h"
#include "RayDelete.h"
#include "RayCastNormal.h"
#include "RayCastPoint.h"

template<class LeafData>
RetVal FusionAttach<LeafData>::raycast(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
    const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const Eigen::Vector2f& viewBox,
    const int normalRange, const float disThread, const float guildDis, const bool usePCA)
{
    if (ifGuild)
    {
        if (resultFrame.get_vn() != guildFrame.get_vn())
        {
            std::cout << "resultFrame.get_vn() != guildFrame.get_vn()" << std::endl;
            std::cout << "resultFrame.get_vn() = " << resultFrame.get_vn() << std::endl;
            std::cout << "guildFrame.get_vn() = " << guildFrame.get_vn() << std::endl;
            return RetVal_ILLEGAL_INPUT;
        }
    }
    resultFrame.enable_vNormal();
    RigidMatrix rtLocal = viewPoint;
    bool isTbb = true;
    if (isTbb)
    {
        raycast_exactPoint_parallel(octreeObject, guildFrame, rtLocal, resultFrame, ifGuild, viewBox, guildDis);
        resultFrame.set_rt(viewPoint);
    }
    else
    {
        raycast_exact_point(octreeObject, guildFrame, rtLocal, resultFrame);
        resultFrame.set_rt(viewPoint);
    }

    if (usePCA)
    {
        resultFrame.update_VNrv(normalRange, normalRange + 1, disThread);
    }
    else
    {
        count_normal_cross_parallel(resultFrame, disThread);
    }
    return RetVal_OK;
}

template<class LeafData>
RetVal FusionAttach<LeafData>::raycast_teeth(const Octree<LeafData>& octreeObject, const PointImage& guideFrame,
    const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuide, const Eigen::Vector2f& viewBox,
    const int normalRange, const float disThread, const float guildDis, bool isStaticLineScan, const bool usePCA)
{
    int guildFrameNum = guideFrame.get_vn();
    if (ifGuide)
    {
        if (resultFrame.get_vn() != guildFrameNum)
        {
            std::cout << "resultFrame.get_vn() != guildFrame.get_vn()" << std::endl;
            std::cout << "resultFrame.get_vn() = " << resultFrame.get_vn() << std::endl;
            std::cout << "guildFrame.get_vn() = " << guildFrameNum << std::endl;
            return RetVal_ILLEGAL_INPUT;
        }
    }
    resultFrame.enable_vNormal();
    resultFrame.disable_vWeight(); resultFrame.enable_vWeight();
    resultFrame.disable_vFlag(); resultFrame.enable_vFlag();
    //resultFrame.disable_vColor(); resultFrame.enable_vColor();//为了debug可视化
    RigidMatrix rtLocal = viewPoint;
    bool isTbb = 1;
    if (isTbb)
    {
#if 0
        tbb::task_arena threadLimit(_codeNumSet);
        threadLimit.execute([&]
            {
                tbb::parallel_for(0, guildFrameNum, [&](int pN)
                    {
                        this->raycast_exactPoint_teeth_tbb(octreeObject, guideFrame, rtLocal, resultFrame,
                            ifGuide, viewBox, pN, guildDis, isStaticLineScan);
                    }, tbb::auto_partitioner());
            });
#endif
        {
            const int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
            const float timeStep = octreeObject.get_pointDis() * 0.5F;
            const Eigen::Vector3f rayStart = viewPoint.get_translation().cast<float>();

            if (_codeNumSet <= 1)
            {
                // ponytail: serial path for deterministic smoke runs; keep par_unseq for normal throughput.
                for (int pN = 0; pN < guildFrameNum; ++pN)
                {
                    this->raycast_exactPoint_teeth_foreach(pN, octreeObject, guideFrame, rtLocal,
                        ifGuide, viewBox, guildDis, isStaticLineScan, volumeLimit, timeStep, rayStart, resultFrame);
                }
            }
            else
            {
                tbb::global_control gc(tbb::global_control::max_allowed_parallelism, _codeNumSet);
                std::vector<int> indices(guildFrameNum);
                std::iota(indices.begin(), indices.end(), 0);
                std::for_each(std::execution::par_unseq, indices.begin(), indices.end(),
                [&](int pN) {
                this->raycast_exactPoint_teeth_foreach(pN, octreeObject, guideFrame, rtLocal,
                        ifGuide, viewBox, guildDis, isStaticLineScan, volumeLimit, timeStep, rayStart, resultFrame);
                });
            }
        }
        resultFrame.set_rt(viewPoint);
    }
    else
    {
        raycast_exact_point(octreeObject, guideFrame, rtLocal, resultFrame);
        resultFrame.set_rt(viewPoint);
    }
    if (usePCA)
    {
        resultFrame.update_VNrv(normalRange, normalRange + 1, disThread);
    }
    else
    {
        count_normal_cross_parallel(resultFrame, disThread);
    }

    return RetVal_OK;
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_cloud_guild(const Octree<LeafData>& octreeObject, const Cloud& guildCloud,
    const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis)
{
    resultCloud.resize_vn(guildCloud.get_vn());
    RayCastCloud<LeafData> text(octreeObject, guildCloud, viewPoint, resultCloud, guildDis, this);
    tbb::parallel_for(tbb::blocked_range<size_t>(0, guildCloud.get_vn()), text, tbb::auto_partitioner());
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_exactPoint_tbb(const Octree<LeafData>& octreeObject,
    const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame,
    const bool ifGuild, const Eigen::Vector2f& viewBox, const std::vector<int>& vaildIds, const int idd, const float guildDis)
{
    int pN = vaildIds[idd];
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
    resultFrame.get_vCoord(pN).setZero();
    //以体块大小*0.5作为光线飞行的距离
    float timestep = octreeObject.get_pointDis() * 0.5;
    //该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
    const CameraInParam& inParam = resultFrame.get_camPar();
    float cx = inParam.get_cx();
    float cy = inParam.get_cy();
    float fx = inParam.get_fx();
    float fy = inParam.get_fy();

    int y = pN / resultFrame.get_image_width();
    int x = pN - y * resultFrame.get_image_width();

    float _viewRadialX = resultFrame.get_viewRadialX();
    float _viewRadialY = resultFrame.get_viewRadialY();

    Eigen::Vector3f rayDirect = Eigen::Vector3f((x + _viewRadialX - cx) / fx, (y + _viewRadialY - cy) / fy, 1.0);
    //Eigen::Vector3f rayDirect = resultFrame.get_ray_direct(pN);
    //配合每个像素光线投射下的距离,保证大家都在一条直线上前进
    float ray = rayDirect.norm();
    //表示光线开始投射和结束投射的位置
    float timeBegin(0), timeEnd(0);
    ///<光线投射光线飞行的起点
    const Eigen::Vector3f& rayStart = viewPoint.get_translation().cast<float>();
    float t = 1 / ray;
    rayDirect.x() *= t;
    rayDirect.y() *= t;
    rayDirect.z() *= t;
    //rayDirect.normalize();
    //该像素射出的光线在全局坐标系下的方向
    const Eigen::Vector3f& rayDirectGlobal = viewPoint.transform_normal(rayDirect);
    if (ifGuild)
    {
        const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(pN);
        if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
        {
            return;
        }
        else
        {
            float Dis = pointTemp.norm();
            timeBegin = Dis - guildDis * timestep;
            timeEnd = Dis + guildDis * timestep;
        }
    }
    else
    {
        timeBegin = viewBox(0) * ray;
        timeEnd = viewBox(1) * ray;
        get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
        if (timeBegin > timeEnd)
        {
            return;
        }
    }
    Eigen::Vector3i beginVolume;
    octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);

    //如果查找起始点已经超出体块位置则放弃该点的计算
    if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
        beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
        beginVolume(2) >= volumeLimit)
    {
        return;
    }

    float tsdf = get_tsdf_value(octreeObject, beginVolume);
    //timeBegin += timestep;
    float tsdfPre(0);

    //在空间中顺序查找，直到该光线和距离场相交得到一个点
    for (; timeBegin <= timeEnd; timeBegin += timestep)
    {
        tsdfPre = tsdf;
        octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
        if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
            beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
        {
            return;
        }
        tsdf = get_tsdf_value(octreeObject, beginVolume);
        if (tsdfPre > 0.f && tsdf < 0.f)
        {
            //三线性插值求空间中远点tsdf值
            float tsdfFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit);
            if (tsdfFar > 0 && !isnan(tsdfFar))
            {
                ///<之所以原点还会是一个正数，说明远点落入了一个负数体块的影响区域内，但是在实际的场中它还处在一个正数值场位置
                float tsdfFarFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit);
                if (!std::isnan(tsdfFarFar) && tsdfFarFar < 0)
                {
                    float iter = tsdfFar / (tsdfFar - tsdfFarFar);
                    float iterValue = timeBegin + timestep + iter * timestep;
                    const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                    if (!std::isnan(temp(0)))
                    {
                        resultFrame.set_vCoord(pN, temp);
                        return;
                    }
                }
            }
            //三线性插值求空间中近点tsdf值
            float tsdfNear = interpolate_trilineary(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit);
            if (tsdfNear < 0 && !isnan(tsdfNear))
            {
                ///<之所以原点还会是一个正数，说明远点落入了一个正数体块的影响区域内，但是在实际的场中它还处在一个负数值场位置
                float tsdfNearNear = interpolate_trilineary(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit);
                if (!std::isnan(tsdfNearNear) && tsdfNearNear > 0)
                {
                    float iter = tsdfNearNear / (tsdfNearNear - tsdfNear);
                    float iterValue = timeBegin - timestep + iter * timestep;
                    const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                    if (!std::isnan(temp(0)))
                    {
                        resultFrame.set_vCoord(pN, temp);
                        return;
                    }
                }
            }
            if (tsdfNear > 0 && tsdfFar < 0 && !isnan(tsdfNear) && !isnan(tsdfFar))
            {
                float iter = tsdfNear / (tsdfNear - tsdfFar);
                float iterValue = timeBegin + iter * timestep;
                const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                if (!std::isnan(temp(0)))
                {
                    resultFrame.set_vCoord(pN, temp);
                    return;
                }
            }
            resultFrame.get_vCoord(pN).setZero();
            return;
        }
    }
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_exactPoint_teeth_tbb(const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
    const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const Eigen::Vector2f& viewBox,
    const int pN, const float guildDis, bool isStaticLineScan)
{
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
    //resultFrame.get_vCoord(pN).setZero(); //<raycast 没有检测到点用当前帧的点
    //以体块大小*0.5作为光线飞行的距离
    float timestep = octreeObject.get_pointDis() * 0.5;
    //该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
    Eigen::Vector3f rayDirect = resultFrame.get_ray_direct(pN);
    //配合每个像素光线投射下的距离,保证大家都在一条直线上前进
    float ray = rayDirect.norm();
    //表示光线开始投射和结束投射的位置
    float timeBegin(0), timeEnd(0);
    ///<光线投射光线飞行的起点
    const Eigen::Vector3f& rayStart = viewPoint.get_translation().cast<float>();
    rayDirect.normalize();
    //该像素射出的光线在全局坐标系下的方向
    const Eigen::Vector3f& rayDirectGlobal = viewPoint.transform_normal(rayDirect);
    if (ifGuild)
    {
        const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(pN);
        if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
        {
            return;
        }
        else
        {
            float Dis = pointTemp.norm();
            timeBegin = Dis - guildDis * timestep;
            timeEnd = Dis + guildDis * timestep;
        }
    }
    else
    {
        timeBegin = viewBox(0) * ray;
        timeEnd = viewBox(1) * ray;
        get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
        if (timeBegin > timeEnd)
        {
            return;
        }
    }
    Eigen::Vector3i beginVolume;
    octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);

    //如果查找起始点已经超出体块位置则放弃该点的计算
    if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
        beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
        beginVolume(2) >= volumeLimit)
    {
        return;
    }
    float tsdf = get_tsdf_value(octreeObject, beginVolume);
    //timeBegin += timestep;
    float tsdfPre(0);

    float weight(0);

    //在空间中顺序查找，直到该光线和距离场相交得到一个点
    for (; timeBegin <= timeEnd; timeBegin += timestep)
    {
        tsdfPre = tsdf;
        octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
        if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
            beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
        {
            return;
        }
        tsdf = get_tsdf_value(octreeObject, beginVolume);
        //if (tsdfPre > 0.f && tsdf < 0.f)
        if (tsdfPre * tsdf < 0.f)
        {
            //三线性插值求空间中远点tsdf值
            float weightFar(0); bool isLock = false;
            float tsdfFar = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit, weightFar, isLock);
            //if (tsdfFar > 0 && !isnan(tsdfFar))
            if (!isnan(tsdfFar) && tsdfFar * tsdfPre > 0.f)
            {
                // 可能存在类似下图的情况
                // ┌──────┬──────┐
                // │   +  │  +   │
                // │  ↘   │      │
                // ├──────┼──────┤
                // │     ↘│      │
                // │   -  │↘  +  │
                // └──────┴──────┘
                float weightFarFar(0);
                float tsdfFarFar = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit, weightFarFar, isLock);
                //if (!std::isnan(tsdfFarFar) && tsdfFarFar < 0)
                if (!std::isnan(tsdfFarFar) && tsdfFar * tsdfFarFar < 0.f)
                {
                    float iter = tsdfFar / (tsdfFar - tsdfFarFar);
                    float iterValue = timeBegin + timestep + iter * timestep;
                    const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                    if (!std::isnan(temp(0)))
                    {
                        resultFrame.set_vCoord(pN, temp);

                        if (!isStaticLineScan)
                        {//获取融合场里的权重
                            GET_WEIGHT(tsdfFar, weightFar, tsdfFarFar, weightFarFar);
                            resultFrame.set_vWeight(pN, weight);
                        }
                        else
                        {//锁定区域增加权重
                            resultFrame.get_vFlag(pN).Selected = isLock; //测试锁定区域映射到单帧
                            if (isLock)
                            {
                                resultFrame.set_vWeight(pN, 200);
                                //resultFrame.set_vColor(pN, Vector3f(100, 0, 0)); //debug可视化
                            }
                            else
                            {
                                resultFrame.set_vWeight(pN, 1);
                                //resultFrame.set_vColor(pN, Vector3f(0, 0, 0)); //debug可视化
                            }
                        }
                        return;
                    }
                }
            }
            //三线性插值求空间中近点tsdf值
            float weightNear(0); isLock = false;
            float tsdfNear = interpolate_trilineary_teeth(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit, weightNear, isLock);
            //if (tsdfNear < 0 && !isnan(tsdfNear))
            if (!isnan(tsdfNear) && tsdfPre * tsdfNear < 0.f)
            {
                ///<之所以原点还会是一个正数，说明远点落入了一个正数体块的影响区域内，但是在实际的场中它还处在一个负数值场位置
                float weightNearNear(0);
                float tsdfNearNear = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit, weightNearNear, isLock);
                //if (!std::isnan(tsdfNearNear) && tsdfNearNear > 0)
                if (!std::isnan(tsdfNearNear) && tsdfNear * tsdfNearNear < 0.f)
                {
                    float iter = tsdfNearNear / (tsdfNearNear - tsdfNear);
                    float iterValue = timeBegin - timestep + iter * timestep;
                    const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                    if (!std::isnan(temp(0)))
                    {
                        resultFrame.set_vCoord(pN, temp);
                        if (!isStaticLineScan)
                        {//获取融合场里的权重
                            GET_WEIGHT(tsdfNear, weightNear, tsdfNearNear, weightNearNear);
                            resultFrame.set_vWeight(pN, weight);
                        }
                        else
                        {//锁定区域增加权重
                            resultFrame.get_vFlag(pN).Selected = isLock; //测试锁定区域映射到单帧
                            if (isLock)
                            {
                                resultFrame.set_vWeight(pN, 200);
                                //resultFrame.set_vColor(pN, Vector3f(100, 0, 0)); //debug可视化
                            }
                            else
                            {
                                resultFrame.set_vWeight(pN, 1);
                                //resultFrame.set_vColor(pN, Vector3f(0, 0, 0)); //debug可视化
                            }
                        }
                        return;
                    }
                }
            }
            //if (tsdfNear > 0 && tsdfFar < 0 && !isnan(tsdfNear) && !isnan(tsdfFar))
            if (!isnan(tsdfNear) && !isnan(tsdfFar) && tsdfNear * tsdfFar < 0.f)
            {
                float iter = tsdfNear / (tsdfNear - tsdfFar);
                float iterValue = timeBegin + iter * timestep;
                const Eigen::Vector3f& temp = rayStart + rayDirectGlobal * iterValue;
                if (!std::isnan(temp(0)))
                {
                    resultFrame.set_vCoord(pN, temp);
                    if (!isStaticLineScan)
                    {//获取融合场里的权重
                        GET_WEIGHT(tsdfNear, weightNear, tsdfFar, weightFar);
                        resultFrame.set_vWeight(pN, weight);
                    }
                    else
                    {//锁定区域增加权重
                        resultFrame.get_vFlag(pN).Selected = isLock; //测试锁定区域映射到单帧
                        if (isLock)
                        {
                            resultFrame.set_vWeight(pN, 200);
                            //resultFrame.set_vColor(pN, Vector3f(100, 0, 0)); //debug可视化
                        }
                        else
                        {
                            resultFrame.set_vWeight(pN, 1);
                            //resultFrame.set_vColor(pN, Vector3f(0, 0, 0)); //debug可视化
                        }
                    }
                    return;
                }
            }
            //resultFrame.get_vCoord(pN).setZero(); //<raycast 没有检测到点用当前帧的点
            resultFrame.set_vWeight(pN, 0);
            return;
        }
    }
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_exactPoint_teeth_foreach(const int pN, const Octree<LeafData>& octreeObject, const PointImage& guildFrame,
    const RigidMatrix& viewPoint, const bool ifGuild, const Eigen::Vector2f& viewBox,
    const float guildDis, bool isStaticLineScan, int volumeLimit, float timestep, const Eigen::Vector3f rayStart, PointImage& resultFrame)
{
    Eigen::Vector3f rayDirect = resultFrame.get_ray_direct(pN);
    float ray = rayDirect.norm();
    rayDirect.normalize();
    const Eigen::Vector3f& rayDirectGlobal = viewPoint.transform_normal(rayDirect);

    float timeBegin(0), timeEnd(0);

    if (ifGuild)
    {
        const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(pN);
        if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
        {
            return;
        }
        else
        {
            float Dis = pointTemp.norm();
            timeBegin = Dis - guildDis * timestep;
            timeEnd = Dis + guildDis * timestep;
        }
    }
    else
    {
        timeBegin = viewBox(0) * ray;
        timeEnd = viewBox(1) * ray;
        get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
        if (timeBegin > timeEnd)
        {
            return;
        }
    }

    Eigen::Vector3i beginVolume;
    octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);

    if (beginVolume(0) <= 0 || beginVolume(0) >= volumeLimit ||
        beginVolume(1) <= 0 || beginVolume(1) >= volumeLimit ||
        beginVolume(2) <= 0 || beginVolume(2) >= volumeLimit)
    {
        return;
    }

    float tsdf = get_tsdf_value(octreeObject, beginVolume);
    float tsdfPre(0), weight(0);

    for (; timeBegin <= timeEnd; timeBegin += timestep)
    {
        tsdfPre = tsdf;
        octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
        if (beginVolume(0) <= 0 || beginVolume(0) >= volumeLimit ||
            beginVolume(1) <= 0 || beginVolume(1) >= volumeLimit ||
            beginVolume(2) <= 0 || beginVolume(2) >= volumeLimit)
        {
            return;
        }

        tsdf = get_tsdf_value(octreeObject, beginVolume);

        if (tsdfPre * tsdf < 0.f)
            break;
    }

    // 没找到满足条件的点
    if (timeBegin > timeEnd)
        return;

    bool bFound(false);
    bool isLock(false);
    Eigen::Vector3f temp = Eigen::Vector3f::Zero();

    float weightFar(0), weightNear(0);
    float tsdfFar = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit, weightFar, isLock);
    float tsdfNear = interpolate_trilineary_teeth(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit, weightNear, isLock);

    if (!bFound && !isnan(tsdfNear) && !isnan(tsdfFar) && tsdfNear * tsdfFar < 0.f)
    {
        float iter = tsdfNear / (tsdfNear - tsdfFar);
        float iterValue = timeBegin + iter * timestep;
        temp = rayStart + rayDirectGlobal * iterValue;
        if (!std::isnan(temp(0)))
        {
            bFound = true;
            GET_WEIGHT(tsdfNear, weightNear, tsdfFar, weightFar);
        }
    }

    if (!bFound && !isnan(tsdfFar) && tsdfFar * tsdfPre > 0.f)
    {
        float weightFarFar(0);
        float tsdfFarFar = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit, weightFarFar, isLock);

        if (!std::isnan(tsdfFarFar) && tsdfFar * tsdfFarFar < 0.f)
        {
            float iter = tsdfFar / (tsdfFar - tsdfFarFar);
            float iterValue = timeBegin + timestep + iter * timestep;
            temp = rayStart + rayDirectGlobal * iterValue;

            if (!std::isnan(temp(0)))
            {
                bFound = true;
                GET_WEIGHT(tsdfFar, weightFar, tsdfFarFar, weightFarFar);
            }
        }
    }

    if (!bFound && !isnan(tsdfNear) && tsdfPre * tsdfNear < 0.f)
    {
        float weightNearNear(0);
        float tsdfNearNear = interpolate_trilineary_teeth(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit, weightNearNear, isLock);

        if (!std::isnan(tsdfNearNear) && tsdfNear * tsdfNearNear < 0.f)
        {
            float iter = tsdfNearNear / (tsdfNearNear - tsdfNear);
            float iterValue = timeBegin - timestep + iter * timestep;
            temp = rayStart + rayDirectGlobal * iterValue;

            if (!std::isnan(temp(0)))
            {
                bFound = true;
                GET_WEIGHT(tsdfNear, weightNear, tsdfNearNear, weightNearNear);
            }
        }
    }

    if (bFound)
    {
        resultFrame.set_vCoord(pN, temp);
        if (!isStaticLineScan)
        {
            resultFrame.set_vWeight(pN, weight);
        }
        else
        {
            resultFrame.get_vFlag(pN).Selected = isLock;
            resultFrame.set_vWeight(pN, isLock ? 200 : 1);
        }
    }
    else
    {
        //resultFrame.get_vCoord(pN).setZero();
        resultFrame.set_vWeight(pN, 0);
    }

    return;
}

#if 0
template<class LeafData>
void FusionAttach<LeafData>::raycast_exactCloud_tbb(const Octree<LeafData>& octreeObject,
    const Cloud& guildCloud, const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis, const int pN)
{
    resultCloud.get_vCoord(pN).setZero();
    ///<如果这个点是无效的，这个点就不光线投射了
    const Eigen::Vector3f& pointTemp = guildCloud.get_vCoord(pN);
    if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
    {
        return;
    }
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
    //以体块大小作为光线飞行的距离
    float timestep = octreeObject.get_pointDis() * 0.5;
    //表示光线开始投射和结束投射的位置
    float timeBegin(0), timeEnd(0);
    ///<光线投射光线飞行的起点
    const Eigen::Vector3f rayStart = viewPoint.get_translation().cast<float>();
    Eigen::Vector3f rayDirect = pointTemp; rayDirect.normalize();
    //该像素射出的光线在全局坐标系下的方向
    Eigen::Vector3f rayDirectGlobal = viewPoint.transform_normal(rayDirect);

    float Dis = pointTemp.norm();
    timeBegin = Dis - guildDis * timestep;
    timeEnd = Dis + guildDis * timestep;

    Eigen::Vector3i beginVolume;
    octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);

    //如果查找起始点已经超出体块位置则放弃该点的计算
    if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
        beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
        beginVolume(2) >= volumeLimit)
    {
        return;
    }
    float tsdf = get_tsdf_value(octreeObject, beginVolume, 1, 0);
    //timeBegin += timestep;
    float tsdfPre(0);

    //在空间中顺序查找，直到该光线和距离场相交得到一个点
    for (; timeBegin <= timeEnd; timeBegin += timestep)
    {
        tsdfPre = tsdf;
        octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
        if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
            beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
        {
            return;
        }
        tsdf = get_tsdf_value(octreeObject, beginVolume, 1, 0);
        if (tsdfPre > 0.f && tsdf < 0.f)
        {
            //三线性插值求空间中远点tsdf值
            float tsdfFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit, 1, 0);
            if (std::isnan(tsdfFar))
            {
                return;
            }
            if (tsdfFar > 0)
            {
                ///<之所以原点还会是一个正数，说明远点落入了一个负数体块的影响区域内，但是在实际的场中它还处在一个正数值场位置
                float tsdfFarFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit, 1, 0);
                if (std::isnan(tsdfFarFar) || tsdfFarFar > 0)
                {
                    return;
                }
                float iter = tsdfFar / (tsdfFar - tsdfFarFar);
                float iterValue = timeBegin + timestep + iter * timestep;
                Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
                if (std::isnan(temp(0)))
                {
                    resultCloud.get_vCoord(pN).setZero();
                    return;
                }
                resultCloud.set_vCoord(pN, temp);
                return;
            }
            //三线性插值求空间中近点tsdf值
            float tsdfNear = interpolate_trilineary(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit, 1, 0);
            if (std::isnan(tsdfNear))
            {
                return;
            }
            if (tsdfNear < 0)
            {
                ///<之所以原点还会是一个正数，说明远点落入了一个正数体块的影响区域内，但是在实际的场中它还处在一个负数值场位置
                float tsdfNearNear = interpolate_trilineary(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit, 1, 0);
                if (std::isnan(tsdfNearNear) || tsdfNearNear < 0)
                {
                    return;
                }
                float iter = tsdfNearNear / (tsdfNearNear - tsdfNear);
                float iterValue = timeBegin - timestep + iter * timestep;
                Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
                if (std::isnan(temp(0)))
                {
                    resultCloud.get_vCoord(pN).setZero();
                    return;
                }
                resultCloud.set_vCoord(pN, temp);
                return;
            }
            float iter = tsdfNear / (tsdfNear - tsdfFar);
            float iterValue = timeBegin + iter * timestep;
            Eigen::Vector3f temp = rayStart + rayDirectGlobal * iterValue;
            if (std::isnan(temp(0)))
            {
                resultCloud.get_vCoord(pN).setZero();
                return;
            }
            resultCloud.set_vCoord(pN, temp);
            return;
        }
    }
}
#endif

template<class LeafData>
void FusionAttach<LeafData>::get_raycast_box(float& timeBegin, float& timeEnd, const Eigen::Vector3f& rayStartOri,
    const Eigen::Vector3f& rayDir, const Octree<LeafData>& octreeObject)
{
    Eigen::Vector3f rayStart = octreeObject.get_local_coor(rayStartOri);

    float volumeSize = octreeObject.get_pointDis() * (1 << octreeObject.get_tree_depth());
    if (fabs(rayDir(1)) < 1e-6 && fabs(rayDir(2)) < 1e-6 && rayStart(1) > 0 && rayStart(1) < volumeSize && rayStart(2) > 0 && rayStart(2) < volumeSize)
    {
        float begin = rayStart(0) + timeBegin;
        if ((begin > volumeSize && rayDir(0) > 0) || (begin < 0 && rayDir(0) < 0))
        {
            timeBegin = -1e9;
        }
        if ((rayDir(0) > 0 && begin < 0 && (rayStart(0) + timeEnd) > 0) || (rayDir(0) < 0 && begin > volumeSize && (rayStart(0) + timeEnd) < volumeSize))
        {
            if (rayDir(0) > 0)
            {
                timeBegin = -rayStart(0);
            }
            if (rayDir(0) < 0)
            {
                timeBegin = volumeSize - rayStart(0);
            }
        }
    }
    if (fabs(rayDir(0)) < 1e-6 && fabs(rayDir(2)) < 1e-6 && rayStart(0) > 0 && rayStart(0) < volumeSize && rayStart(2) > 0 && rayStart(2) < volumeSize)
    {
        float begin = rayStart(1) + timeBegin;
        if ((begin > volumeSize && rayDir(1) > 0) || (begin < 0 && rayDir(1) < 0))
        {
            timeBegin = -1e9;
        }
        if ((rayDir(1) > 0 && begin < 0 && (rayStart(1) + timeEnd) > 0) || (rayDir(1) < 0 && begin > volumeSize && (rayStart(1) + timeEnd) < volumeSize))
        {
            if (rayDir(1) > 0)
            {
                timeBegin = -rayStart(1);
            }
            if (rayDir(1) < 0)
            {
                timeBegin = volumeSize - rayStart(1);
            }
        }
    }
    if (fabs(rayDir(0)) < 1e-6 && fabs(rayDir(1)) < 1e-6 && rayStart(0) > 0 && rayStart(0) < volumeSize && rayStart(1) > 0 && rayStart(1) < volumeSize)
    {
        float begin = rayStart(2) + timeBegin;
        if ((begin > volumeSize && rayDir(2) > 0) || (begin < 0 && rayDir(2) < 0))
        {
            timeBegin = -1e9;
        }
        if ((rayDir(2) > 0 && begin < 0 && (rayStart(2) + timeEnd) > 0) || (rayDir(2) < 0 && begin > volumeSize && (rayStart(2) + timeEnd) < volumeSize))
        {
            if (rayDir(2) > 0)
            {
                timeBegin = -rayStart(2);
            }
            if (rayDir(2) < 0)
            {
                timeBegin = volumeSize - rayStart(2);
            }
        }
    }

    ///<求射线和X ， Y ， Z = 0，的面相交时射线走过的距离
    float zerox = (rayDir(0) > 0 ? -rayStart(0) : rayStart(0)) / fabs(rayDir(0));
    float zeroy = (rayDir(1) > 0 ? -rayStart(1) : rayStart(1)) / fabs(rayDir(1));
    float zeroz = (rayDir(2) > 0 ? -rayStart(2) : rayStart(2)) / fabs(rayDir(2));

    ///<求射线和X ， Y ， Z = volumeSize的面相交时射线走过的距离
    float maxx = (rayDir(0) > 0 ? volumeSize - rayStart(0) : rayStart(0) - volumeSize) / fabs(rayDir(0));
    float maxy = (rayDir(1) > 0 ? volumeSize - rayStart(1) : rayStart(1) - volumeSize) / fabs(rayDir(1));
    float maxz = (rayDir(2) > 0 ? volumeSize - rayStart(2) : rayStart(2) - volumeSize) / fabs(rayDir(2));

    float xBegin, yBegin, zBegin, xEnd, yEnd, zEnd;
    if (rayDir(0) > 0)
    {
        xBegin = zerox;
        xEnd = maxx;
    }
    else
    {
        xBegin = maxx;
        xEnd = zerox;
    }
    if (rayDir(1) > 0)
    {
        yBegin = zeroy;
        yEnd = maxy;
    }
    else
    {
        yBegin = maxy;
        yEnd = zeroy;
    }
    if (rayDir(2) > 0)
    {
        zBegin = zeroz;
        zEnd = maxz;
    }
    else
    {
        zBegin = maxz;
        zEnd = zeroz;
    }

    float inVolume = std::max(std::max(xBegin, yBegin), zBegin);
    float outVolume = std::min(std::min(xEnd, yEnd), zEnd);
    if (inVolume > outVolume || timeBegin > outVolume)
    {
        timeBegin = -1e9;
        return;
    }
    if (timeBegin < inVolume && timeEnd > inVolume)
    {
        timeBegin = inVolume;
        return;
    }
}

template<class LeafData>
void FusionAttach<LeafData>::count_normal_cross_tbb(PointImage& resultFrame, const int vaildID, const float disthres)
{
    const Eigen::Vector3f& middlePoint = resultFrame.get_vCoord(vaildID);
    int imageWidth = resultFrame.get_image_width();
    int imageHeight = resultFrame.get_image_height();
    int yCorrd = vaildID / imageWidth;
    int xCorrd = vaildID - yCorrd * imageWidth;
    if (yCorrd >= imageHeight - 1 || yCorrd < 1 || xCorrd < 1 || xCorrd >= imageWidth - 1)
    {
        return;
    }
    Eigen::Vector3f leftUpDirect, leftDownDirect, rightUpDirect, rightDownDirect;///<获取四个方向上的法向
    bool isLeftUp(false);
    const Eigen::Vector3f& pointLeftUp = resultFrame.get_vCoord(vaildID - imageWidth - 1);
    if (fabs(pointLeftUp(2) - middlePoint(2)) < disthres)
    {
        isLeftUp = true;
        leftUpDirect = pointLeftUp - middlePoint;
    }
    bool isLeftDown(false);
    const Eigen::Vector3f& pointLeftDown = resultFrame.get_vCoord(vaildID + imageWidth - 1);
    if (fabs(pointLeftDown(2) - middlePoint(2)) < disthres)
    {
        isLeftDown = true;
        leftDownDirect = pointLeftDown - middlePoint;
    }
    bool isRightUp(false);
    const Eigen::Vector3f& pointRightUp = resultFrame.get_vCoord(vaildID - imageWidth + 1);
    if (fabs(pointRightUp(2) - middlePoint(2)) < disthres)
    {
        isRightUp = true;
        rightUpDirect = pointRightUp - middlePoint;
    }
    bool isRightDown(false);
    const Eigen::Vector3f& pointRightDown = resultFrame.get_vCoord(vaildID + imageWidth + 1);
    if (fabs(pointRightDown(2) - middlePoint(2)) < disthres)
    {
        isRightDown = true;
        rightDownDirect = pointRightDown - middlePoint;
    }
    int vaildNum(0);
    Eigen::Vector3f directAdd; directAdd.setZero();
    if (isRightUp && isLeftUp)
    {
        vaildNum++;
        directAdd += rightUpDirect.cross(leftUpDirect);
    }
    if (isLeftUp && isLeftDown)
    {
        vaildNum++;
        directAdd += leftUpDirect.cross(leftDownDirect);
    }
    if (isLeftDown && isRightDown)
    {
        vaildNum++;
        directAdd += leftDownDirect.cross(rightDownDirect);
    }
    if (isRightDown && isRightUp)
    {
        vaildNum++;
        directAdd += rightDownDirect.cross(rightUpDirect);
    }
    if (!vaildNum)
    {
        ///<如果用这种方式不能计算法向，考虑另外四个方向计算
        Eigen::Vector3f topDirect, leftDirect, rightDirect, buttonDirect;///<获取四个方向上的法向
        bool isVaildTop = false;
        const Eigen::Vector3f& pointTop = resultFrame.get_vCoord(vaildID - imageWidth);
        if (fabs(pointTop(2) - middlePoint(2)) < disthres)
        {
            isVaildTop = true;
            topDirect = pointTop - middlePoint;
        }
        bool isVaildRight = false;
        const Eigen::Vector3f& pointRight = resultFrame.get_vCoord(vaildID + 1);
        if (fabs(pointRight(2) - middlePoint(2)) < disthres)
        {
            isVaildRight = true;
            rightDirect = pointRight - middlePoint;
        }
        bool isVaildButton = false;
        const Eigen::Vector3f& pointButton = resultFrame.get_vCoord(vaildID + imageWidth);
        if (fabs(pointButton(2) - middlePoint(2)) < disthres)
        {
            isVaildButton = true;
            buttonDirect = pointButton - middlePoint;
        }
        bool isVaildLeft = false;
        const Eigen::Vector3f& pointLeft = resultFrame.get_vCoord(vaildID - 1);
        if (fabs(pointLeft(2) - middlePoint(2)) < disthres)
        {
            isVaildLeft = true;
            leftDirect = pointLeft - middlePoint;
        }

        if (isVaildTop && isVaildRight)
        {
            ++vaildNum;
            directAdd += rightDirect.cross(topDirect);
        }
        if (isVaildTop && isVaildLeft)
        {
            ++vaildNum;
            directAdd += topDirect.cross(leftDirect);
        }
        if (isVaildLeft && isVaildButton)
        {
            ++vaildNum;
            directAdd += leftDirect.cross(buttonDirect);
        }
        if (isVaildButton && isVaildRight)
        {
            ++vaildNum;
            directAdd += buttonDirect.cross(rightDirect);
        }

        if (!vaildNum)
        {
            return;
        }
    }
    directAdd.normalize();
    resultFrame.set_vNrv(vaildID, directAdd);
}

template<class LeafData>
RetVal FusionAttach<LeafData>::delete_noisy_through_rayCast(const Octree<LeafData>& octreeObject,
    const RigidMatrix& viewPoint, const PointImage& guildFrame, const Eigen::Vector2f& viewBox,
    tbb::concurrent_vector<Eigen::Vector3i>& deleteVolume)
{
    float nearDepth(1e6);
    int pointNum = guildFrame.get_vn();
    PointImage guildFrameCopy = guildFrame;
    ///<删除边缘点，边缘翘边什么的。
    guildFrameCopy.find_egde_point(4, 0.5, 50);
    for (int pointId = 0; pointId < pointNum; ++pointId)
    {
        if (guildFrameCopy.get_vFlag(pointId).Boundary)
        {
            guildFrameCopy.get_vCoord(pointId).setZero();
        }
    }
    ///<删除点云中的小孤岛
    guildFrameCopy.delete_island_through_depth(3, 0.3, 50);
    for (int pointId = 0; pointId < pointNum; ++pointId)
    {
        const Eigen::Vector3f& pointTemp = guildFrameCopy.get_vCoord(pointId);
        const Eigen::Vector3f& normalTemp = guildFrameCopy.get_vNrv(pointId);
        if (pointTemp(2) < 1e-6 || abs(normalTemp(2)) < 1e-6)
        {
            continue;
        }
        if (pointTemp(2) < nearDepth)
        {
            nearDepth = pointTemp(2);
        }
    }
    if (abs(nearDepth - 1e6) <= 1e-6)
    {
        return RetVal_ILLEGAL_INPUT;
    }
    nearDepth -= 0.1;
    RayDelete<LeafData> text(octreeObject, viewPoint, guildFrameCopy, viewBox, deleteVolume, this, nearDepth);
    tbb::task_arena threadLimit(_codeNumSet);
    threadLimit.execute([&]
        {
            tbb::parallel_for(tbb::blocked_range<size_t>(0, guildFrameCopy.get_vn()), text, tbb::auto_partitioner());
        });
    return RetVal_OK;
}

template<class LeafData>
void FusionAttach<LeafData>::reduce_weight_through_raycast(Octree<LeafData>& octreeObject,
    const RigidMatrix& viewPoint, const PointImage& guildFrame,
    tbb::concurrent_vector<MiddleTree::middleTreeNode*>* changeMiddleNodePtr, const float reWeightRatio, const bool isPlant)
{
    int pointNum = guildFrame.get_vn();
    PointImage guildFrameCopy = guildFrame;

    ///处理由于单帧解码错误数据，导致种植杆误删除的问题
    if (isPlant) {
        for (int pointId = 0; pointId < pointNum; ++pointId)
        {
            if (guildFrameCopy.get_vFlag(pointId).Selected) {
                guildFrameCopy.get_vCoord(pointId).setZero();
            }
        }
    }

    ///<删除边缘点，边缘翘边什么的。
    guildFrameCopy.find_egde_point(2, 0.5, 50);
    for (int pointId = 0; pointId < pointNum; ++pointId)
    {
        if (guildFrameCopy.get_vFlag(pointId).Boundary)
        {
            guildFrameCopy.get_vCoord(pointId).setZero();
        }
    }
    ///<删除点云中的小孤岛
    guildFrameCopy.delete_island_through_depth(3, 0.3, 50);

    bool isImpressionFrame = false;// 默认不是印模数据

    int sub(3);
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - sub;
    int imageWidth = guildFrameCopy.get_image_width();
    const CameraInParam& thisCamPar = guildFrameCopy.get_camPar();
    float pointDis = octreeObject.get_pointDis();

    const Eigen::Vector3f& treeShift = octreeObject.get_treeShift();
    const float shiftDis(0.5 * pointDis);
    const Eigen::Vector3f shiftCoord(shiftDis, shiftDis, shiftDis);

    float reduceRatio = std::max(1.0f, reWeightRatio);

    //已经被标记删除的体块
    tbb::concurrent_unordered_map<long long, bool> markedDeletion;
    auto reduceWeightOfNode = [&](typename Leaf<LeafData>::LeafNode* leafNode, typename MiddleTree::middleTreeNode* middleTreeNode, float deltaWeight)
        {
            if (leafNode->leafData.get_isLock()) return;

            ///<有印模扫描触发的删除，不删除 isTeeth == 1 的leafData
            if (isImpressionFrame && leafNode->leafData.get_isTeeth()) return;

            leafNode->leafData.set_isupdata(1);
            if (middleTreeNode->set_update())
                changeMiddleNodePtr->push_back(middleTreeNode);
            float leafWeight = leafNode->leafData.get_weight();
            leafNode->leafData.set_weight(leafWeight - deltaWeight * reduceRatio);
        };

    auto get_noisy = [&](const tbb::blocked_range<size_t>& br)
        {
            for (size_t pN = br.begin(); pN != br.end(); ++pN)
            {
                const Eigen::Vector3f& pointTemp = guildFrameCopy.get_vCoord(pN);
                const Eigen::Vector3f& normalTemp = guildFrameCopy.get_vNrv(pN);
                if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)) || guildFrameCopy.get_vFlag(pN).Boundary || abs(normalTemp(2)) < 1e-5 || std::isnan(normalTemp(2)))
                {
                    continue;
                }
                int height = pN / imageWidth;
                int width = pN - height * imageWidth;
                Eigen::Vector3f thisPoint;
                thisCamPar.depth_to_point(pointTemp(2) - 1, Eigen::Vector2f(float(width + 0.5), float(height + 0.5)), thisPoint);

                //该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
                Eigen::Vector3f rayDirect = guildFrameCopy.get_ray_direct(pN);
                rayDirect.normalize();
                //该像素射出的光线在全局坐标系下的方向
                const Eigen::Vector3f& rayDirectGlobal = viewPoint.transform_normal(rayDirect);
                //表示光线开始投射和结束投射的位置
                float timeBegin(0), timeEnd(0);
                ///<光线投射光线飞行的起点
                const Eigen::Vector3f& rayStart = viewPoint.get_translation().cast<float>();
                ///<之所以要這麽做爲了在刪除雜點的時候只刪除在當前片上方的點，當前片中間的某些點可能會判斷不準確，所以不參與刪除
                timeEnd = thisPoint.norm();

                timeBegin = timeEnd - 75 * pointDis;
                get_raycast_begin(timeBegin, timeEnd, rayStart, rayDirectGlobal, octreeObject);
                if (timeBegin > timeEnd)
                {
                    continue;
                }

                Eigen::Vector3f rayCurrentposition = rayStart + timeBegin * rayDirectGlobal;

                LeafData* leafDataTemp(NULL);
                MiddleTree::middleTreeNode* middleTreeNode;
                typename Leaf<LeafData>::LeafNode* leafNode;

                const Eigen::Vector3f& stepDis = pointDis * rayDirectGlobal;//光线每一步步长
                while (timeBegin < timeEnd)
                {
                    const Eigen::Vector3i& cubeID = ((rayCurrentposition - treeShift - shiftCoord) / pointDis).cast<int>();

                    //如果查找起始点已经超出体块位置则放弃该点的计算
                    if (cubeID(0) <= 0 || cubeID(1) <= 0 || cubeID(2) <= 0 ||
                        cubeID(0) >= volumeLimit || cubeID(1) >= volumeLimit ||
                        cubeID(2) >= volumeLimit)
                    {
                        break;
                    }
                    leafNode = octreeObject.get_node_and_midtree_without_create_parallel(
                        cubeID, &middleTreeNode);
                    leafDataTemp = leafNode ? &leafNode->leafData : NULL;

                    if (leafDataTemp && leafDataTemp->get_scantime() > 0)
                    {
                        //如果LeafData::_isUpdata 为1，则说明该结点已经被确定删除，所以不在做判断
                        if (leafDataTemp->get_isupdata())
                        {
                            break;
                        }
                        // 直接视为“需要删除”，走邻域权重衰减逻辑
                        float pointWeight = guildFrame.get_vWeight(pN);
                        if ((timeEnd - timeBegin) < 2.0f * pointDis)
                            pointWeight *= 100.0f;

                        if (!leafDataTemp->get_isLock())
                        {
                            // 标记已处理
                            leafDataTemp->set_isupdata(1);

                            // 获取当前节点及其 3×3×3 邻域
                            MiddleNodeNeighbors& mnNeighbor =
                                octreeObject.get_MiddleNodeNeighbors_of_middleNode(middleTreeNode);

                            typename Leaf<LeafData>::LeafNode* nNode[3][3][3] = { nullptr };
                            MiddleTree::middleTreeNode* nMid[3][3][3] = { nullptr };

                            octreeObject.get_neighbors3_of_currentNode_by_octreeMiddleNodesNeighbors(
                                mnNeighbor, cubeID, nNode, nMid);

                            // 对中心及其 7 个关键邻域节点统一衰减权重
                            reduceWeightOfNode(nNode[1][1][1], nMid[1][1][1], pointWeight);
                            reduceWeightOfNode(nNode[2][1][1], nMid[2][1][1], pointWeight);
                            reduceWeightOfNode(nNode[2][2][1], nMid[2][2][1], pointWeight);
                            reduceWeightOfNode(nNode[2][2][2], nMid[2][2][2], pointWeight);
                            reduceWeightOfNode(nNode[1][2][2], nMid[1][2][2], pointWeight);
                            reduceWeightOfNode(nNode[1][1][2], nMid[1][1][2], pointWeight);
                            reduceWeightOfNode(nNode[2][1][2], nMid[2][1][2], pointWeight);
                            reduceWeightOfNode(nNode[1][2][1], nMid[1][2][1], pointWeight);
                        }
                        break;   // 该像素处理完毕
                    }

                    timeBegin += pointDis;
                    rayCurrentposition += stepDis;/*pointDis * rayDirectGlobal*/
                }
            }
        };

    tbb::task_arena threadLimit(_codeNumSet);
    threadLimit.execute([&]
        {
            tbb::parallel_for(tbb::blocked_range<size_t>(0, guildFrameCopy.get_vn()), get_noisy, tbb::auto_partitioner());
        });
}

template<class LeafData>
void FusionAttach<LeafData>::get_noisy_onray_tbb(const Octree<LeafData>& octreeObject,
    const RigidMatrix& viewPoint, const PointImage& guildFrame, const Eigen::Vector2f& viewBox,
    tbb::concurrent_vector<Eigen::Vector3i>& deleteVolumep, const int pN, const float nearDepth)
{
    int sub = 3;
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - sub;
    const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(pN);
    const Eigen::Vector3f& normalTemp = guildFrame.get_vNrv(pN);
    if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)) || guildFrame.get_vFlag(pN).Boundary || abs(normalTemp(2)) < 1e-5 || std::isnan(normalTemp(2)))
    {
        return;
    }
    int imageWidth = guildFrame.get_image_width();
    int height = pN / imageWidth;
    int width = pN - height * imageWidth;
    const CameraInParam& thisCamPar = guildFrame.get_camPar();
    Eigen::Vector3f thisPoint;
    thisCamPar.depth_to_point(nearDepth, Eigen::Vector2f(float(width + 0.5), float(height + 0.5)), thisPoint);
    //以体块大小作为光线飞行的距离
    float timestep = octreeObject.get_pointDis();
    //该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
    Eigen::Vector3f rayDirect = guildFrame.get_ray_direct(pN);
    //配合每个像素光线投射下的距离,保证大家都在一条直线上前进
    float ray = rayDirect.norm();
    //表示光线开始投射和结束投射的位置
    float timeBegin(0), timeEnd(0);
    ///<光线投射光线飞行的起点
    Eigen::Vector3f rayStart = viewPoint.get_translation().cast<float>();
    rayDirect.normalize();
    //该像素射出的光线在全局坐标系下的方向
    Eigen::Vector3f rayDirectGlobal = viewPoint.transform_normal(rayDirect);
    timeEnd = thisPoint.norm();///<之所以要這麽做爲了在刪除雜點的時候只刪除在當前片上方的點，當前片中間的某些點可能會判斷不準確，所以不參與刪除
    timeBegin = timeEnd - 75 * timestep;
    get_raycast_box(timeBegin, timeEnd, rayStart, rayDirect, octreeObject);
    if (timeBegin > timeEnd)
    {
        return;
    }
    Eigen::Vector3i beginVolume;
    octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);
    //如果查找起始点已经超出体块位置则放弃该点的计算
    if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
        beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
        beginVolume(2) >= volumeLimit)
    {
        return;
    }
    float tsdf = get_tsdf_value(octreeObject, beginVolume);
    timeBegin += timestep;
    float tsdfPre(0), tsdfFar(0), tsdfNear(0);

    const LeafData* pleafNode;
    rayDirect *= -1;
    RigidMatrix viewPointInver = viewPoint.inverse();
    Eigen::Vector3f global, local; global.setZero();
    //在空间中顺序查找，直到该光线和距离场相交得到一个点
    for (; timeBegin < timeEnd; timeBegin += timestep)
    {
        tsdfPre = tsdf;
        octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
        if (beginVolume(0) <= sub || beginVolume(1) <= sub || beginVolume(2) <= sub ||
            beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
        {
            return;
        }
        tsdf = get_tsdf_value(octreeObject, beginVolume);
        if (tsdfPre * tsdf < 0.f)
        {
            //三线性插值求空间中近点tsdf值
            tsdfFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit);
            tsdfNear = interpolate_trilineary(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit);
            if (!isnan(tsdfFar) && !isnan(tsdfNear) && tsdfFar * tsdfNear < 0)
            {
                ///<把要删除的点计算出来，如果这个要删除的点在当前幅面点之下，那么这个点不能删除
                float iter = abs(tsdfNear) / abs(tsdfNear - tsdfFar);
                float iterValue = timeBegin + iter * timestep;
                global = rayStart + rayDirectGlobal * iterValue;///<得到当前点在相机坐标系下的坐标
                local = viewPointInver * global;///<得到当前点在相机坐标系下的坐标
                if (local(2) > nearDepth)
                {
                    return;
                }
                octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);
                if (beginVolume(0) <= sub || beginVolume(1) <= sub || beginVolume(2) <= sub ||
                    beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
                {
                    return;
                }
                deleteVolumep.push_back(beginVolume);
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2)));
                return;
            }

            float tsdfFarFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep * 2) * rayDirectGlobal, volumeLimit);
            if (!isnan(tsdfFarFar) && !isnan(tsdfFar) && tsdfFarFar * tsdfFar < 0)
            {
                float iter = abs(tsdfFar) / abs(tsdfFar - tsdfFarFar);
                float iterValue = timeBegin + timestep + iter * timestep;
                global = rayStart + rayDirectGlobal * iterValue;///<得到当前点在相机坐标系下的坐标
                local = viewPointInver * global;///<得到当前点在相机坐标系下的坐标
                if (local(2) > nearDepth)
                {
                    return;
                }
                octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
                if (beginVolume(0) <= sub || beginVolume(1) <= sub || beginVolume(2) <= sub ||
                    beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
                {
                    return;
                }
                deleteVolumep.push_back(beginVolume);
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2)));
                return;
            }

            float tsdfNearNear = interpolate_trilineary(octreeObject, rayStart + (timeBegin - timestep) * rayDirectGlobal, volumeLimit);
            if (!isnan(tsdfNearNear) && !isnan(tsdfNear) && tsdfNear * tsdfNearNear < 0)
            {
                ///<把要删除的点计算出来，如果这个要删除的点在当前幅面点之下，那么这个点不能删除
                float iter = abs(tsdfNearNear) / abs(tsdfNearNear - tsdfNear);
                float iterValue = timeBegin - timestep + iter * timestep;
                global = rayStart + rayDirectGlobal * iterValue;///<得到当前点在相机坐标系下的坐标
                local = viewPointInver * global;///<得到当前点在相机坐标系下的坐标
                if (local(2) > nearDepth)
                {
                    return;
                }
                octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);
                if (beginVolume(0) <= sub || beginVolume(1) <= sub || beginVolume(2) <= sub ||
                    beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
                {
                    return;
                }
                deleteVolumep.push_back(beginVolume);
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2)));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0) + 1, beginVolume(1), beginVolume(2) + 1));
                deleteVolumep.push_back(Eigen::Vector3i(beginVolume(0), beginVolume(1) + 1, beginVolume(2)));
                return;
            }
        }
    }
}

template<class LeafData>
void FusionAttach<LeafData>::count_normal_cross_parallel(PointImage& resultFrame, const float disThres)
{
    int pointNum = resultFrame.get_vn();
    std::vector<int>vaildPointId; vaildPointId.reserve(pointNum);
    for (int pointId = 0; pointId < pointNum; ++pointId)
    {
        const Eigen::Vector3f& pointTemp = resultFrame.get_vCoord(pointId);
        resultFrame.get_vNrv(pointId).setZero();
        if (fabs(pointTemp(2)) > 1e-6)
        {
            vaildPointId.push_back(pointId);
        }
    }
    pointNum = vaildPointId.size();
    RayCastNormal<LeafData> text(resultFrame, this, vaildPointId, disThres);
    if (_codeNumSet <= 1)
    {
        text(tbb::blocked_range<size_t>(0, static_cast<size_t>(pointNum)));
    }
    else
    {
        tbb::task_arena threadLimit(_codeNumSet);
        threadLimit.execute([&]
        {
            tbb::parallel_for(tbb::blocked_range<size_t>(0, pointNum), text, tbb::auto_partitioner());
        });
    }
    //vector<int>vaildPointIdTemp;
    //vaildPointId.swap(vaildPointIdTemp);
}

template<class LeafData>
float FusionAttach<LeafData>::get_tsdf_value(const Octree<LeafData>& octreeObject, const Eigen::Vector3i& volumeId)
{
    const LeafData* temp = octreeObject.get_node_without_create(volumeId);
    if (!temp)
    {
        return 0;
    }
    return temp->get_tsdf();
}

template<class LeafData>
float FusionAttach<LeafData>::get_tsdf_value_using_parentId(const Octree<LeafData>& octreeObject,
    const Eigen::Vector3i& volumeId, const typename Leaf<LeafData>::LeafNode* beginleafNode)
{
    const LeafData* temp = octreeObject.get_node_without_create(volumeId, beginleafNode);
    if (!temp)
    {
        return 0;
    }
    return temp->get_tsdf();
}

template<class LeafData>
float FusionAttach<LeafData>::interpolate_trilineary(const Octree<LeafData>& octreeObject,
    const Eigen::Vector3f& interPoint, const int volumeLimit)
{
    Eigen::Vector3f pointVolume;
    octreeObject.global_to_local(interPoint, pointVolume);

    Eigen::Vector3i volumeId(int(pointVolume(0)), int(pointVolume(1)), int(pointVolume(2)));
    if (volumeId(0) <= 0 || volumeId(0) > volumeLimit || volumeId(1) <= 0 || volumeId(1) > volumeLimit || volumeId(2) <= 0 || volumeId(2) > volumeLimit)
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    //要理解该段先理解volume和TSDFVolume的区别
    //TSDFvolume的角点为Volume的中心

    float a = pointVolume(0) - (float(volumeId(0)) + 0.5f);
    if (a < 0)
    {
        --volumeId(0); a += 1.0f;
    };
    float b = pointVolume(1) - (float(volumeId(1)) + 0.5f);
    if (b < 0)
    {
        --volumeId(1); b += 1.0f;
    };
    float c = pointVolume(2) - (float(volumeId(2)) + 0.5f);
    if (c < 0)
    {
        --volumeId(2); c += 1.0f;
    };

    float leafVector[8];
    int leafIdLocal = (volumeId(0) & 1) + ((volumeId(1) & 1) << 1) + ((volumeId(2) & 1) << 2);
    const auto& parentshfit = _8leafShift._eachLeafParent[leafIdLocal];
    int iniLeafId[8];
    const int parentshiftsize = parentshfit.size();
    for (size_t index = 0; index < parentshiftsize; ++index)
        octreeObject.get_node_parent_without_create_parallel(Eigen::Vector3i(parentshfit[index] + volumeId), iniLeafId[index]);

    const auto& leafPool = octreeObject.get_leaf().leaf;
    const auto& leafShift = _8leafShift._eachLeafShiftAndCoorParent[leafIdLocal];
    for (size_t index = 0; index < 8; index++)
    {
        int& iniid = iniLeafId[leafShift[index].first];
        const int leafIndex = iniid + leafShift[index].second;
        if (iniid < 0 || leafIndex < 0 || leafIndex >= static_cast<int>(leafPool.size()))
        {
            leafVector[index] = 0;
        }
        else
        {
            auto& leafNode = leafPool[leafIndex];
            if (leafNode.leafCoor(0) < 0)
            {
                leafVector[index] = 0;
            }
            else
                leafVector[index] = leafNode.leafData.get_tsdf();
        }
        if (fabs(leafVector[index]) < 1e-6)
            return (std::numeric_limits<float>::quiet_NaN());
    }

    float res = (1 - a) * (
        (1 - b) * (
            leafVector[0] * (1 - c) +
            leafVector[1] * c
            )
        + b * (
            leafVector[2] * (1 - c) +
            leafVector[3] * c
            )
        )
        + a * (
            (1 - b) * (
                leafVector[4] * (1 - c) +
                leafVector[5] * c
                )
            + b * (
                leafVector[6] * (1 - c) +
                leafVector[7] * c
                )
            )
        ;
    return res;
}

template<class LeafData>
void FusionAttach<LeafData>::get_show_data(Octree<LeafData>& octreeObject,
    CloudForParallel& showCloud, const float fetchWeight, const Eigen::Vector3f& camDir,
    const tbb::concurrent_vector<MiddleTree::middleTreeNode*>& volumeChangedId)
{
    tbb::concurrent_vector<int>changeIdTbb;
    tbb::task_arena threadLimit(_codeNumSet);
    int needUpDataLeafNum = volumeChangedId.size();
    //LeafIdShiftAndSignLookUpTable3 lookuptable;
    Eigen::Vector3f centerShift = Eigen::Vector3f(0.5, 0.5, 0.5);
    float pointDis = octreeObject.get_pointDis();
    float halfptdis = pointDis * 0.5;

    threadLimit.execute([&]
        {
            tbb::parallel_for(0, needUpDataLeafNum, [&](size_t midtreeid)
                {
                    MiddleTree::middleTreeNode* midtreenode = volumeChangedId[midtreeid];
                    if (midtreenode == NULL || !midtreenode->need_update())
                    {
                        return;
                    }
                    midtreenode->reset_update();
                    int cubeIniLeafId = midtreenode->index;

                    for (int i = 0; i < 8; i++)
                    {
                        //auto& leafNode = octreeObject.get_leaf().leaf[cubeIniLeafId + i];
                        typename Leaf<LeafData>::LeafNode& leafNode = octreeObject.get_leaf().leaf[cubeIniLeafId + i];

                        //if (!leafNode.leafData._leafFlag._isUpdata)
                        if (!leafNode.leafData.get_isupdata())
                        {
                            continue;
                        }
                        leafNode.leafData.set_isupdata(0);

                        int thisresultId = leafNode.leafData.get_resultId();
                        bool depthOri = false;
                        //保存一开始的深度
                        if (thisresultId >= 0)
                        {
                            const Eigen::Vector3f& onePoint = showCloud.get_cloud().get_vCoord(thisresultId);
                            depthOri = (fabs(onePoint(0)) > 1e-6 || fabs(onePoint(1)) > 1e-6 || fabs(onePoint(2)) > 1e-6);
                        }

                        float thisTsdf = leafNode.leafData.get_tsdf();

                        //if (fabs(thisTsdf) > 1.73205 * pointDis || leafNode.leafData._scanTime < fetchWeight)
                        if (fabs(thisTsdf) > 1.73205 * pointDis || leafNode.leafData.get_scantime() < fetchWeight)
                        {
                            //如果这个点还没有达到抽取阈值，或者这个点的tsdf值在更新时变得离谱，且这个点之前能够抽取出显示点来，那么说明这个点是有问题的可以删除。
                            if (thisresultId >= 0)
                            {
                                showCloud.set_cloud_point(thisresultId, Eigen::Vector3f(0, 0, 0));
                                showCloud.set_cloud_normal(thisresultId, Eigen::Vector3f(0, 0, 0));

                                changeIdTbb.push_back(thisresultId);

                                if (depthOri)
                                {
                                    showCloud.decrease_valid();
                                }
                            }
                            continue;
                        }

                        Eigen::Vector3f pointNormal(0, 0, 0);//<点的法向通过计算周边体块tsdf和该体块的梯度得到

                        const Eigen::Vector3<int16_t>& vpSI = leafNode.leafCoor;
                        const Eigen::Vector3i vP = Eigen::Vector3i(int(vpSI(0)), int(vpSI(1)), int(vpSI(2)));
                        const Eigen::Vector3f thisPoint = Eigen::Vector3f(float(vP(0)) + 0.5, float(vP(1)) + 0.5, float(vP(2)) + 0.5) * pointDis;// (vP.cast<float>() + centerShift)*pointDis;
                        Eigen::Vector3f pointResult;   pointResult.setZero();
                        float Vn(0), d_inv(0);
                        Eigen::Vector3f singleResult;
                        float tsdfLeaf(0);
                        int localPoint(0);
                        bool isGetResult = false;
                        ///<此处切勿returen ，因为防止一些点距离场被平滑但是显示没有置0
                        //LeafIdShiftAndSign3& shifttable = lookuptable.get_shift_and_sign(i);
                        std::pair<int, int>* shiftandsign = nullptr;// = &shifttable._LeafIdShfitandSign[0];
                        const LeafData* pleafNode;// = &((shiftandsign->first + leafNode)->leafData);

                        Eigen::Vector3f vecValid; vecValid.setZero();
                        pleafNode = octreeObject.get_node_without_create(Eigen::Vector3i(vP(0) + 1, vP(1), vP(2)));
                        if (pleafNode && pleafNode->get_scantime() >= fetchWeight)
                        {
                            tsdfLeaf = pleafNode->get_tsdf();
                            if (abs(tsdfLeaf) > 1e-6)
                            {
                                pointNormal(0) = tsdfLeaf - thisTsdf;
                            }
                            if (thisTsdf * tsdfLeaf < -1e-6)
                            {
                                vecValid[0] = fabs(tsdfLeaf);
                                isGetResult = true;
                            }
                        }

                        pleafNode = octreeObject.get_node_without_create(Eigen::Vector3i(vP(0), vP(1) + 1, vP(2)));
                        if (pleafNode && pleafNode->get_scantime() > fetchWeight)
                        {
                            tsdfLeaf = pleafNode->get_tsdf();
                            if (abs(tsdfLeaf) > 1e-6)
                            {
                                pointNormal(1) = tsdfLeaf - thisTsdf;
                            }
                            if (thisTsdf * tsdfLeaf < -1e-6)
                            {
                                vecValid[1] = fabs(tsdfLeaf);
                                isGetResult = true;
                            }
                        }

                        pleafNode = octreeObject.get_node_without_create(Eigen::Vector3i(vP(0), vP(1), vP(2) + 1));
                        if (pleafNode && pleafNode->get_scantime() >= fetchWeight)
                        {
                            tsdfLeaf = pleafNode->get_tsdf();
                            if (abs(tsdfLeaf) > 1e-6)
                            {
                                pointNormal(2) = tsdfLeaf - thisTsdf;
                            }
                            if (thisTsdf * tsdfLeaf < -1e-6)
                            {
                                vecValid[2] = fabs(tsdfLeaf);
                                isGetResult = true;
                            }
                        }

                        float dotTemp = pointNormal.dot(camDir);
                        ///<此处切勿returen ，因为防止一些点距离场被平滑,但是显示没有置0
                        if (!isGetResult || dotTemp > 0 ||
                            abs(pointNormal(0)) < 1e-6 ||
                            abs(pointNormal(1)) < 1e-6 ||
                            abs(pointNormal(2)) < 1e-6)
                        {
                            if (thisresultId >= 0)
                            {
                                changeIdTbb.push_back(thisresultId);
                                showCloud.set_cloud_zero(thisresultId);
                                if (depthOri)
                                {
                                    showCloud.decrease_valid();
                                }
                            }
                            continue;
                        }

                        ///显示的点为一个节点和它周边三个节点抽取出得点的平均作为显示使用
                        pointNormal.normalize();

                        Eigen::Vector3f nrvValid; nrvValid.setZero();
                        pointResult = thisPoint;

                        float maxPt = 0;
                        for (size_t i = 0; i < 3; ++i)
                        {
                            if (vecValid[i] > 1e-6)
                                nrvValid[i] = 1;

                            if (vecValid[i] > maxPt)
                            {
                                maxPt = vecValid[i];
                            }
                        }
                        nrvValid.normalize();
                        maxPt = pointDis * fabs(thisTsdf) / (maxPt + fabs(thisTsdf));
                        pointResult += nrvValid * maxPt;

                        const Eigen::Vector3f& treeShift = octreeObject.get_treeShift();
                        pointResult += treeShift;

                        if (thisresultId < 0)
                        {
                            thisresultId = showCloud.add_and_getnum();

                            if (thisresultId < 0)///<如果返回值小于0，说明显示数组需要开空间了，直接推掉，免得外面发现changeID。
                            {
                                leafNode.leafData.set_isupdata(1);
                                continue;
                            }

                            changeIdTbb.push_back(thisresultId);
                            showCloud.set_cloud_point(thisresultId, pointResult);
                            showCloud.set_cloud_normal(thisresultId, pointNormal);
                            leafNode.leafData.set_resultId(thisresultId);
                            showCloud.increase_valid();
                        }
                        else
                        {
                            changeIdTbb.push_back(thisresultId);
                            showCloud.set_cloud_point(thisresultId, pointResult);
                            showCloud.set_cloud_normal(thisresultId, pointNormal);
                            if (!depthOri)
                            {
                                showCloud.increase_valid();
                            }
                        }
                    }
                }
            , tbb::auto_partitioner());
        });

    /////客户端增量显示ID
    //int changeSize = changeIdTbb.size();
    //changeId.reserve(changeId.size() + changeSize);
    //for (int pointId = 0; pointId < changeSize; ++pointId)
    //{
    //	changeId.push_back(changeIdTbb[pointId]);
    //}

    showCloud.remalloc_cloud();
}

template<class LeafData>
float FusionAttach<LeafData>::interpolate_trilineary_teeth(const Octree<LeafData>& octreeObject,
    const Eigen::Vector3f& interPoint, const int volumeLimit, float& weight, bool& isLock)
{
    Eigen::Vector3f pointVolume;
    octreeObject.global_to_local(interPoint, pointVolume);
    Eigen::Vector3i volumeId = pointVolume.cast<int>();
    if (pointVolume[0] < 0) --volumeId[0];
    if (pointVolume[1] < 0) --volumeId[1];
    if (pointVolume[2] < 0) --volumeId[2];
    if (volumeId(0) <= 0 || volumeId(0) > volumeLimit || volumeId(1) <= 0 || volumeId(1) > volumeLimit || volumeId(2) <= 0 || volumeId(2) > volumeLimit)
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    //要理解该段先理解volume和TSDFVolume的区别
    //TSDFvolume的角点为Volume的中心
    float a = pointVolume(0) - (float(volumeId(0)) + 0.5f);
    if (a < 0)
    {
        --volumeId(0); a += 1.0f;
    };
    float b = pointVolume(1) - (float(volumeId(1)) + 0.5f);
    if (b < 0)
    {
        --volumeId(1); b += 1.0f;
    };
    float c = pointVolume(2) - (float(volumeId(2)) + 0.5f);
    if (c < 0)
    {
        --volumeId(2); c += 1.0f;
    };

    std::array<float, 8> leafVector{};
    std::array<float, 8> leafWeight{};
    MiddleTree::middleTreeNode* middleNodePtr;
    octreeObject.get_midtree_without_create_parallel(Eigen::Vector3i(volumeId(0) >> 1, volumeId(1) >> 1, volumeId(2) >> 1), &middleNodePtr);
    const MiddleNodeNeighbors* middleNodeNeighbors = octreeObject.get_MiddleNodeNeighbors_of_middleNode(middleNodePtr);
    const LeafData* leafData = NULL;

    //testbug  测试崩溃输出
    //if (middleNodeNeighbors && (!(middleNodeNeighbors->currentNode) || middleNodeNeighbors->currentNode->index < 0))
        //SN_LOG(info) << "middleNodeNeighbors->currentNode = NULL || middleNodeNeighbors->currentNode->index = " << middleNodeNeighbors->currentNode->index;

    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(0, 0, 0));
    GET_LEAF_INFO_AT(leafData, 0); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(0, 0, 1));
    GET_LEAF_INFO_AT(leafData, 1); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(0, 1, 0));
    GET_LEAF_INFO_AT(leafData, 2); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(0, 1, 1));
    GET_LEAF_INFO_AT(leafData, 3); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(1, 0, 0));
    GET_LEAF_INFO_AT(leafData, 4); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(1, 0, 1));
    GET_LEAF_INFO_AT(leafData, 5); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(1, 1, 0));
    GET_LEAF_INFO_AT(leafData, 6); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);
    leafData = octreeObject.get_neighbor_leafData_without_create_by_octreeMiddleNodesNeighbors(middleNodeNeighbors, volumeId, Eigen::Vector3i(1, 1, 1));
    GET_LEAF_INFO_AT(leafData, 7); //leafVector.push_back(leafData ? leafData->get_tsdf() : 0);

    for (int pointId = 0; pointId < 8; ++pointId)
    {
        if (fabs(leafVector[pointId]) < 1e-6)
        {
            return (std::numeric_limits<float>::quiet_NaN());
        }
    }

    float res = (1 - a) * (
        (1 - b) * (
            leafVector[0] * (1 - c) +
            leafVector[1] * c
            )
        + b * (
            leafVector[2] * (1 - c) +
            leafVector[3] * c
            )
        )
        + a * (
            (1 - b) * (
                leafVector[4] * (1 - c) +
                leafVector[5] * c
                )
            + b * (
                leafVector[6] * (1 - c) +
                leafVector[7] * c
                )
            )
        ;

    weight = 0;
    for (float w : leafWeight)
        weight += w;
    weight /= 8.0f;
    return res;
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_exact_point(const Octree<LeafData>& octreeObject,
    const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame)
{
    int volumeLimit = (1 << octreeObject.get_tree_depth()) - 2;
    for (int pointId = 0; pointId < guildFrame.get_vn(); ++pointId)
    {
        //若该点无效，则设置为0
        resultFrame.get_vCoord(pointId).setZero();
        const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(pointId);
        if (pointTemp(2) < 1e-5)
        {
            continue;
        }
        float timestep = 0.5f * octreeObject.get_pointDis() * 2.1f;
        //表示光线开始投射和结束投射的位置
        float timeBegin(0), timeEnd(0);
        //该像素在相机坐标系下光线射出的方向和在Z轴方向下的单位长度
        Eigen::Vector3f rayDirect = guildFrame.get_ray_direct(pointId);
        rayDirect.normalize();
        timestep = timestep / rayDirect(2);
        //相机的当前位置，光心位置,也是每道光线射出的位置
        Eigen::Vector3f rayStart = viewPoint.get_translation().cast<float>();
        //该像素射出的光线在全局坐标系下的方向
        Eigen::Vector3f rayDirectGlobal = viewPoint.transform_normal(rayDirect);

        //获取获取到的点到光心的距离，用于指导光线投射
        float Dis = pointTemp.norm();
        //已知空间点可能存在的位置可以缩小查找范围节省时间
        timeBegin = Dis - 3.5 * timestep;
        timeEnd = Dis + 3.5 * timestep;
        Eigen::Vector3i beginVolume;
        octreeObject.global_to_local(rayStart + timeBegin * rayDirectGlobal, beginVolume);
        //如果查找起始点已经超出体块位置则放弃该点的计算
        if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
            beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit ||
            beginVolume(2) >= volumeLimit)
        {
            continue;
        }
        float tsdf = get_tsdf_value(octreeObject, beginVolume);
        timeBegin += timestep;
        float tsdfPre(0);
        //在空间中顺序查找，直到该光线和距离场相交得到一个点
        for (; timeBegin < timeEnd; timeBegin += timestep)
        {
            tsdfPre = tsdf;
            octreeObject.global_to_local(rayStart + (timeBegin + timestep) * rayDirectGlobal, beginVolume);
            if (beginVolume(0) <= 0 || beginVolume(1) <= 0 || beginVolume(2) <= 0 ||
                beginVolume(0) >= volumeLimit || beginVolume(1) >= volumeLimit || beginVolume(2) >= volumeLimit)
            {
                continue;
            }
            tsdf = get_tsdf_value(octreeObject, beginVolume);
            if (tsdfPre > 0.f && tsdf < 0.f)
            {
                //三线性插值求空间中远点tsdf值
                float tsdfFar = interpolate_trilineary(octreeObject, rayStart + (timeBegin + timestep) * rayDirectGlobal, volumeLimit);
                if (std::isnan(tsdfFar) || tsdfFar > 0)
                {
                    break;
                }
                //三线性插值求空间中近点tsdf值
                float tsdfNear = interpolate_trilineary(octreeObject, rayStart + timeBegin * rayDirectGlobal, volumeLimit);
                if (std::isnan(tsdfNear) || tsdfNear < 0)
                {
                    break;
                }
                float iter = tsdfNear / (tsdfFar - tsdfNear);
                float iterValue = timeBegin - iter * timestep;
                resultFrame.set_vCoord(pointId, rayStart + rayDirectGlobal * iterValue + octreeObject.get_treeShift());
                break;
            }
        }
    }
}

template<class LeafData>
void FusionAttach<LeafData>::raycast_exactPoint_parallel(const Octree<LeafData>& octreeObject,
    const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild,
    const Eigen::Vector2f& viewBox, const float guildDis)
{
    std::vector<int> validIds;
    validIds.reserve(guildFrame.get_vn());
    for (int i = 0; i < guildFrame.get_vn(); ++i) {
        const Eigen::Vector3f& pointTemp = guildFrame.get_vCoord(i);
        if (pointTemp(2) < 1e-5 || std::isnan(pointTemp(2)))
        {
            continue;
        }
        validIds.push_back(i);
    }
    RayCastPoint<LeafData> text(octreeObject, guildFrame, viewPoint, resultFrame, ifGuild, viewBox, this, validIds, guildDis);
    tbb::task_arena threadLimit(_codeNumSet);

    threadLimit.execute([&]
        {
            tbb::parallel_for(tbb::blocked_range<size_t>(0, validIds.size()), text, tbb::auto_partitioner());
        });
}

template<class LeafData>
void FusionAttach<LeafData>::get_raycast_begin(float& beginTime, float endTime, const Eigen::Vector3f& rayStartOri,
    const Eigen::Vector3f& rayDir, const Octree<LeafData>& octreeObject)
{
    const Eigen::Vector3f& rayStart = octreeObject.get_local_coor(rayStartOri);
    float  volumeSize = octreeObject.get_pointDis() * (1 << octreeObject.get_tree_depth());

    ///<求射线和X,Y,Z = 0，的面相交时射线走过的距离
    float zerox = (rayDir(0) > 0 ? -rayStart(0) : rayStart(0)) / fabs(rayDir(0));
    float zeroy = (rayDir(1) > 0 ? -rayStart(1) : rayStart(1)) / fabs(rayDir(1));
    float zeroz = (rayDir(2) > 0 ? -rayStart(2) : rayStart(2)) / fabs(rayDir(2));

    ///<求射线和X ， Y ， Z = volumeSize的面相交时射线走过的距离
    float maxx = (rayDir(0) > 0 ? volumeSize - rayStart(0) : rayStart(0) - volumeSize) / fabs(rayDir(0));
    float maxy = (rayDir(1) > 0 ? volumeSize - rayStart(1) : rayStart(1) - volumeSize) / fabs(rayDir(1));
    float maxz = (rayDir(2) > 0 ? volumeSize - rayStart(2) : rayStart(2) - volumeSize) / fabs(rayDir(2));

    float xBegin, yBegin, zBegin, xEnd, yEnd, zEnd;
    if (rayDir(0) > 0)
    {
        xBegin = zerox;
        xEnd = maxx;
    }
    else
    {
        xBegin = maxx;
        xEnd = zerox;
    }
    if (rayDir(1) > 0)
    {
        yBegin = zeroy;
        yEnd = maxy;
    }
    else
    {
        yBegin = maxy;
        yEnd = zeroy;
    }
    if (rayDir(2) > 0)
    {
        zBegin = zeroz;
        zEnd = maxz;
    }
    else
    {
        zBegin = maxz;
        zEnd = zeroz;
    }
    float inVolume = std::max(std::max(xBegin, yBegin), zBegin);
    float outVolume = std::min(std::min(xEnd, yEnd), zEnd);
    if (inVolume > outVolume || beginTime > outVolume)
    {
        beginTime = -1e9;
        return;
    }
    if (beginTime < inVolume && endTime > inVolume)
    {
        beginTime = inVolume;
    }
}

template<class LeafData>
Eigen::Vector3f FusionAttach<LeafData>::computer_coord_ray_across_plane(const Eigen::Vector3f& rayCurrentposition,
    const Eigen::Vector3f& cobeCoord, const Eigen::Vector3f& rayDirect, float pointDis)
{
    //计算光线穿过cube面的坐标
    //从当前点沿光线方向向前到达cube的三个面，谁的步数少，那光线就从哪个面进入
    float xStep = (rayDirect(0) > 0 ? (cobeCoord(0) + pointDis - rayCurrentposition(0)) : (cobeCoord(0) - rayCurrentposition(0))) / rayDirect(0);
    float yStep = (rayDirect(1) > 0 ? (cobeCoord(1) + pointDis - rayCurrentposition(1)) : (cobeCoord(1) - rayCurrentposition(1))) / rayDirect(1);
    float zStep = (rayDirect(2) > 0 ? (cobeCoord(2) + pointDis - rayCurrentposition(2)) : (cobeCoord(2) - rayCurrentposition(2))) / rayDirect(2);
    float step = std::min(xStep, std::min(yStep, zStep));

    return rayCurrentposition + step * rayDirect;
}

#if 0
template<class LeafData>
float FusionAttach<LeafData>::get_tsdf_value_vector_field(const Octree<LeafData>& octreeObject, const Eigen::Vector3i& volumeId)
{
    const LeafData* temp = octreeObject.get_node_without_create(volumeId);
    if (!temp)
    {
        return 0;
    }
    LeafData* leafNode = const_cast<LeafData*>(temp);
    Eigen::Vector3f nodeNormal = leafNode->get_normal();
    if (nodeNormal.isZero())
        return 0;
    Eigen::Vector3f d = leafNode->_d / leafNode->get_dWeight();
    float tsdf = d.dot(nodeNormal);
    return tsdf;
}
#endif
