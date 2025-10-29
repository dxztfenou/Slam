#pragma once
struct ContinuousRegistrationOption
{
    double combineDistance = 0.02;      //< 分组间距，建议使用默认值。待实际测试后修改默认值
    bool threadSafe = false;            //< 是否提供多线程访问保护。true会影响性能
    int simpleRate = 4;                 //< 简化比例
    double updateDis = 0.3;             //< 定位误差提示更新阈值，改参数越小，越容易提示更新。
    unsigned int leastUpdateThre = 100;     //< 多少次以内不再重复提示更新，调用done_update()会重置
    unsigned int maxUpdateThre = 500;       //< 每超过这个次数一定会提示更新，调用done_update()会重置
    bool isIntraoral = false;               //< 是否口内环境。口内噪声多，后台会尽可能作优化
    bool reduceShift = true;                //< 是否降低全局抖动。开启后，第0帧将不是单位矩阵
    bool useGInfo = false;                      //< 是否对关键进行分组。旧版本没有
    bool selectFirstIfFramesTooMuch = true;     //< 帧数过多时，优化流程，先选关键帧。

    static ContinuousRegistrationOption Default() { return ContinuousRegistrationOption(); }
};