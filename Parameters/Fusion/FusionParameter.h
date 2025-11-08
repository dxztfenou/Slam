#pragma once
#include "ColorFusionParam.h"
#include "RigidMatrix.h"
#include <Eigen/Core>
#include <iostream>

class FusionParameter
{
public:
    FusionParameter();
    void set_default_parameter(bool b = true);
    std::ostream& Print(std::ostream&) const;

public:
    int                 treeDepth;                  //<构建融合树的深度
    float               pointDis;                   //<栅格大小，模型融合点距
    Eigen::Vector2i     fusionDataSize;             //<用于融合的数据的分辨率
    float               currPointOffsetShow;        //<当前点显示时在法线方向的偏移量
    Eigen::Vector2f     viewBox;                    //<扫描景深
    int                 fusionLimitNum;             //<用于判断当前点是否能够参与fusion的点的最小个数
    int                 fusionLimitNumFeature;      //<特征拼接时，用于判断光线投射出来的点的最小个数阈值，如果点数小于这个阈值，那么认为特征拼接失败。
    Eigen::Vector3f     colorInvaildPoint;          //<无法着上色的点的颜色
    int                 codeNumSet;                 //<tbb并行线程数
    Eigen::Vector4i     colorImageRange = Eigen::Vector4i(0, 0, 0, 0);      //<纹理图片着色的时候图像有效区域(0)(1)分别为X轴的起始和停止 （2）（3）位Y轴的起始和停止
    Eigen::Matrix3d     colorImagePar;              //<纹理相机内参。
    RigidMatrix         tranLeftToColor;            //<从做相机坐标系变换到纹理相机坐标系的变换
    Eigen::Vector2i     colorImageSize;             //<纹理图片的分辨率
    float               velocityThre;               //速度阈值
    float               repeatFrameRate;            //重帧率
    int                 fusionSampleRata;           //<fusion数据采样率，为了加速, 一般扫描建议设置为2，E7时序条纹设置为1
    int                 frequencyOfDeleteIsland;    //<扫描进行时时，删除孤岛的频率
    int                 fusionRange = 3;            //后处理融合时的融合半径
    int                 fusionGroupSizeLimit = -1;  //融合组大小上限默认无限制
    bool                FusionWithTexture = false;
    ColorFusionParam    colorFusionPar;
};