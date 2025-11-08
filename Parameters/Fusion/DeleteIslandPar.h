#pragma once
struct DeleteIslandPar
{
    //fusion 光线投射删除杂数据的频率
    int rayCastDeleteNoiseFreq;
    //边扫边去孤岛 删除频率
    int showDataDeleteIslandFreq;
    //删除孤岛时，判定孤岛的阈值
    int showDataDeleteIslandNumTH;

    bool setFlag = false;
};
