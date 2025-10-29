#pragma once
#include "RebuildData.h"
#include "ReturnDataRebuild.h"
#include "FusionData.h"
#include "ReturnDataFusion.h"
#include <memory>

class ScanData
{
public:
    ScanData()
    {
        _pRebuild = nullptr;
        _pFusion = nullptr;
        _pFusionReturn = nullptr;
        _pRebuildReturn = nullptr;
        _attachInfo = nullptr;
    }

    ~ScanData()
    {
        if (_pRebuild)
        {
            delete _pRebuild;
            _pRebuild = nullptr;
        }
        if (_pFusion)
        {
            delete _pFusion;
            _pFusion = nullptr;
        }
        if (_pFusionReturn)
        {
            delete _pFusionReturn;
            _pFusionReturn = nullptr;
        }
        if (_pRebuildReturn)
        {
            delete _pRebuildReturn;
            _pRebuildReturn = nullptr;
        }
        _attachInfo = nullptr;
    }

    bool ini(RebuildData* rebData, ReturnDataRebuild* rebretData, FusionData* fusData, ReturnDataFusion* fusretData)
    {
        if (rebData == nullptr || rebretData == nullptr || fusData == nullptr || fusretData == nullptr)
        {
            return false;
        }
        _pRebuild = rebData;
        _pFusion = fusData;
        _pRebuildReturn = rebretData;
        _pFusionReturn = fusretData;
        return true;
    }

    void set_attachinfo(void* attachinfo)
    {
        _attachInfo = attachinfo;
    }

    RebuildData*& get_rebuild_data()
    {
        return _pRebuild;
    }

    FusionData*& get_fusion_data()
    {
        return _pFusion;
    }

    ReturnDataRebuild*& get_rebuild_return_data()
    {
        return _pRebuildReturn;
    }

    ReturnDataFusion*& get_fusion_return_data()
    {
        return _pFusionReturn;
    }

    void set_rebuild_data(RebuildData* rebData)
    {
        _pRebuild = rebData;
    }

    void set_rebuild_return_data(ReturnDataRebuild* rebretData)
    {
        _pRebuildReturn = rebretData;
    }

    void set_fusion_data(FusionData* fusData)
    {
        _pFusion = fusData;
    }

    void set_fusion_return_data(ReturnDataFusion* fusretData)
    {
        _pFusionReturn = fusretData;
    }

    void* get_attachinfo()
    {
        return _attachInfo;
    }

private:
    RebuildData* _pRebuild;
    ReturnDataRebuild* _pRebuildReturn;
    FusionData* _pFusion;
    ReturnDataFusion* _pFusionReturn;
    void* _attachInfo;
};

typedef std::shared_ptr<ScanData> ptrScanData;
