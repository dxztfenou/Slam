#include "Cloud.h"

Cloud::Cloud()
{
    _vCoords.clear();
    _hasVNrv = false;
    _vNrvs.clear();
    _hasVColor = false;
    _vColors.clear();
    _hasVFlag = false;
    _vFlags.clear();
}

Cloud::Cloud(const std::vector<Eigen::Vector3f>& vCoords)
{
    _vCoords.clear();
    _hasVNrv = false;
    _vNrvs.clear();
    _hasVColor = false;
    _vColors.clear();
    _hasVFlag = false;
    _vFlags.clear();
    _vCoords = vCoords;
}

Cloud::~Cloud() = default;

void Cloud::rigid_transformation(const RigidMatrix& mat)
{
    if (_vCoords.empty())
        return;

    std::vector<Eigen::Vector3f> transformedCoords(_vCoords.size());

    for (size_t i = 0; i < _vCoords.size(); ++i) {
        transformedCoords[i] = mat * _vCoords[i];
    }

    _vCoords.swap(transformedCoords);

    // 如果启用了法向量，则对法向量进行变换
    if (is_enable_vNormal()) {
        std::vector<Eigen::Vector3f> transformedNrvs(_vNrvs.size());
        for (size_t i = 0; i < _vNrvs.size(); ++i) {
            transformedNrvs[i] = mat.transform_normal(_vNrvs[i]);
        }
        _vNrvs.swap(transformedNrvs);
    }
}

size_t Cloud::get_vn() const
{
    return _vCoords.size();
}

const std::vector<Eigen::Vector3f>& Cloud::get_vCoords() const
{
    return _vCoords;
}

void Cloud::get_vCoords(std::vector<Eigen::Vector3f>& vCoords) const
{
    vCoords = _vCoords;
}

const Eigen::Vector3f& Cloud::get_vCoord(size_t id) const
{
    assert(get_vn() > id);
    return _vCoords[id];
}

Eigen::Vector3f& Cloud::get_vCoord(size_t id)
{
    assert(get_vn() > id);
    return _vCoords[id];
}

void Cloud::set_vCoord(size_t id, const Eigen::Vector3f& vCoord)
{
    assert(get_vn() > id);
    _vCoords[id] = vCoord;
}

void Cloud::reserve_vn(size_t num)
{
    _vCoords.reserve(num);
    if (is_enable_vNormal()) _vNrvs.reserve(num);
    if (is_enable_vColor()) _vColors.reserve(num);
    if (is_enable_vFlag()) _vFlags.reserve(num);
}

void Cloud::clear()
{
    _vNrvs.clear();
    _vColors.clear();
    _vFlags.clear();
    _vCoords.clear();
}

void Cloud::set_vCoords(const std::vector<Eigen::Vector3f>& vCoords)
{
    _vCoords = vCoords;
    disable_vNormal();
    disable_vColor();
    disable_vFlag();
}

void Cloud::set_vCoords(std::vector<Eigen::Vector3f>&& vCoords)
{
    _vCoords = std::move(vCoords);
    disable_vNormal();
    disable_vColor();
    disable_vFlag();
}

void Cloud::enable_vColor()
{
    if (!is_enable_vColor()) {
        _hasVColor = true;
        _vColors.resize(get_vn());
    }
}

void Cloud::disable_vColor()
{
    if (is_enable_vColor()) {
        _hasVColor = false;
        std::vector<Eigen::Vector3f>().swap(_vColors);
    }
}

bool Cloud::is_enable_vColor() const
{
    return _hasVColor;
}

const std::vector<Eigen::Vector3f>& Cloud::get_vColors() const
{
    return _vColors;
}

void Cloud::get_vColors(std::vector<Eigen::Vector3f>& vColors) const
{
    vColors = _vColors;
}

const Eigen::Vector3f& Cloud::get_vColor(size_t id) const
{
    assert(_vColors.size() > id);
    return _vColors[id];
}

Eigen::Vector3f& Cloud::get_vColor(size_t id)
{
    assert(_vColors.size() > id);
    return _vColors[id];
}

void Cloud::set_vColor(size_t id, const Eigen::Vector3f& vColor)
{
    assert(_vColors.size() > id);
    _vColors[id] = vColor;
}

int Cloud::set_vColors(const std::vector<Eigen::Vector3f>& vColors)
{
    if (vColors.size() == _vCoords.size()) {
        _hasVColor = true;
        _vColors = vColors;
        return 0;
    }
    return -1;
}

int Cloud::set_vColors(std::vector<Eigen::Vector3f>&& vColors)
{
    if (vColors.size() == _vCoords.size()) {
        _hasVColor = true;
        _vColors = std::move(vColors);
        return 0;
    }
    return -1;
}

void Cloud::enable_vNormal()
{
    if (!is_enable_vNormal()) {
        _hasVNrv = true;
        _vNrvs.resize(get_vn());
    }
}

void Cloud::disable_vNormal()
{
    if (is_enable_vNormal()) {
        _hasVNrv = false;
        std::vector<Eigen::Vector3f>().swap(_vNrvs);
    }
}

bool Cloud::is_enable_vNormal() const
{
    return _hasVNrv;
}

const std::vector<Eigen::Vector3f>& Cloud::get_vNrvs() const
{
    return _vNrvs;
}

std::vector<Eigen::Vector3f>& Cloud::get_vNrvs()
{
    return _vNrvs;
}

void Cloud::get_vNrvs(std::vector<Eigen::Vector3f>& vNrvs) const
{
    vNrvs = _vNrvs;
}

const Eigen::Vector3f& Cloud::get_vNrv(size_t id) const
{
    assert(_vNrvs.size() > id);
    return _vNrvs[id];
}

Eigen::Vector3f& Cloud::get_vNrv(size_t id)
{
    assert(_vNrvs.size() > id);
    return _vNrvs[id];
}

void Cloud::set_vNrv(size_t id, const Eigen::Vector3f& vNrv)
{
    assert(_vNrvs.size() > id);
    _vNrvs[id] = vNrv;
}

int Cloud::set_vNrvs(const std::vector<Eigen::Vector3f>& vNrvs)
{
    if (vNrvs.size() == _vCoords.size()) {
        _hasVNrv = true;
        _vNrvs = vNrvs;
        return 0;
    }
    return -1;
}

int Cloud::set_vNrvs(std::vector<Eigen::Vector3f>&& vNrvs)
{
    if (vNrvs.size() == _vCoords.size()) {
        _hasVNrv = true;
        _vNrvs = std::move(vNrvs);
        return 0;
    }
    return -1;
}

void Cloud::enable_vFlag()
{
    if (!is_enable_vFlag())
    {
        _hasVFlag = true;
        _vFlags.resize(get_vn(), VertexFlag());
    }
}

void Cloud::disable_vFlag()
{
    if (is_enable_vFlag())
    {
        _hasVFlag = false;
        std::vector<VertexFlag>().swap(_vFlags);
    }
}

bool Cloud::is_enable_vFlag() const
{
    return _hasVFlag;
}

const std::vector<VertexFlag>& Cloud::get_vFlags() const
{
    return _vFlags;
}

void Cloud::get_vFlags(std::vector<VertexFlag>& vFlags) const
{
    vFlags = _vFlags;
}

const VertexFlag& Cloud::get_vFlag(size_t id) const
{
    assert(_vFlags.size() > id);
    return _vFlags[id];
}

VertexFlag& Cloud::get_vFlag(size_t id)
{
    assert(_vFlags.size() > id);
    return _vFlags[id];
}

void Cloud::set_vFlag(size_t id, const VertexFlag& vFlag)
{
    assert(_vFlags.size() > id);
    _vFlags[id] = vFlag;
}

int Cloud::set_vFlags(const std::vector<VertexFlag>& vFlags)
{
    if (vFlags.size() == _vCoords.size()) {
        _hasVFlag = true;
        _vFlags = vFlags;
        return 0;
    }
    return -1;

}
int Cloud::set_vFlags(std::vector<VertexFlag>&& vFlags)
{
    if (vFlags.size() == _vCoords.size()) {
        _hasVFlag = true;
        _vFlags = std::move(vFlags);
        return 0;
    }
    return -1;
}

bool Cloud::get_vDeleted(size_t id) const
{
    if (!_hasVFlag) {
        return false;
    }
    assert(_vFlags.size() > id);
    return _vFlags[id].Deleted;
}

void Cloud::set_vDeleted(size_t id, bool flag)
{
    assert(_vFlags.size() > id);
    _vFlags[id].Deleted = flag;
}

void Cloud::squeeze(bool disable_flag)
{
    if (disable_flag) {
        _vCoords.shrink_to_fit();
        if (_hasVNrv) _vNrvs.shrink_to_fit();
        if (_hasVColor) _vColors.shrink_to_fit();
        if (_hasVFlag) _vFlags.shrink_to_fit();
    }
}

size_t Cloud::add_vCoord(const Eigen::Vector3f& vCoord)
{
    _vCoords.push_back(vCoord);
    if (is_enable_vNormal()) _vNrvs.push_back(Eigen::Vector3f(0, 0, -1));
    if (is_enable_vColor()) _vColors.push_back(Eigen::Vector3f(0, 0, 0));
    if (is_enable_vFlag()) _vFlags.push_back(VertexFlag());
    return _vCoords.size() - 1;
}

void Cloud::resize_vn(size_t num)
{
    _vCoords.resize(num);
    if (is_enable_vNormal()) _vNrvs.resize(num);
    if (is_enable_vColor()) _vColors.resize(num);
    if (is_enable_vFlag()) _vFlags.resize(num);
}

template<typename T>
void Cloud::squeeze_vector(std::vector<T>& vec) const
{
    size_t v_num = vec.size();
    if (!is_enable_vFlag() || v_num != _vFlags.size()) return;
    int begin = 0, end = _vFlags.size() - 1;
    for (; begin <= end;)
    {
        for (; begin <= end && !get_vDeleted(begin); ++begin);
        for (; begin <= end && get_vDeleted(end); --end);
        if (end > begin)
        {
            vec[begin] = vec[end];
            ++begin;
            --end;
        }
    }
    vec.resize(end + 1);
}
