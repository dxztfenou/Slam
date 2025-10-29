#include "ReturnDataRebuildTeeth.h"

ReturnDataRebuildTeeth::ReturnDataRebuildTeeth()
    : _timeCost(0)
    , _imageRange(Eigen::Vector4i(0, 0, 0, 0))
    , _picId(0)
{
    _p3dFusion = nullptr;
    _p3d = nullptr;
    _texImage = nullptr;
}

ReturnDataRebuildTeeth::~ReturnDataRebuildTeeth()
{
    if (_p3dFusion) {
        delete _p3dFusion;
        _p3dFusion = nullptr;
    }

    if (_p3d) {
        delete _p3d;
        _p3d = nullptr;
    }

    _timeCost = 0;
    _imageRange = Eigen::Vector4i(0, 0, 0, 0);
    _picId = 0;
    _lastErrMsg = 0;

    if (_texImage) {
        _texImage = nullptr;
    }
}

bool ReturnDataRebuildTeeth::is_leagal() const
{
    if (_p3dFusion == nullptr || _p3d == nullptr) {
        return false;
    }
    else {
        return true;
    }
}

void ReturnDataRebuildTeeth::release()
{
    clean_before_restock();
}

bool ReturnDataRebuildTeeth::set_current_frame(PointImage* p3dFusion, CloudWithWeight* p3d, const int& picId)
{
    if (p3dFusion == nullptr || p3d == nullptr) {
        return false;
    }

    _p3dFusion = p3dFusion;
    _p3d = p3d;
    _picId = picId;
    return true;
}

bool ReturnDataRebuildTeeth::get_current_frame(PointImage* p3dFusion, CloudWithWeight* p3d, int& picId)
{
    if (!is_leagal()) {
        return false;
    }

    p3dFusion = _p3dFusion;
    p3d = _p3d;
    picId = _picId;
    return true;
}



