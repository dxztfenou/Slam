#include "RigidMatrix.h"
#include <Eigen/LU>
#include "Traits.h"
#include <Eigen/Eigenvalues>
#include <cmath>

void rodrigures(const Eigen::Matrix3d& rot, Eigen::Vector3d& rVec) {
    const double epsilon = 1e-12;
    double trace = rot.trace();
    double theta = std::acos(std::max(-1.0, std::min(1.0, (trace - 1.0) / 2.0)));

    if (theta < epsilon) { // 处理小角度情况
        rVec.setZero();
        return;
    }

    Eigen::Matrix3d skew = (rot - rot.transpose()) / (2 * std::sin(theta));
    rVec << skew(2, 1), skew(0, 2), skew(1, 0); // 提取反对称矩阵元素
    rVec *= theta;
}

void rodrigures(const Eigen::Vector3d& rVec, Eigen::Matrix3d& rot) {
    double theta = rVec.norm();
    if (theta < 1e-12) { // 零旋转向量
        rot.setIdentity();
        return;
    }

    Eigen::Vector3d axis = rVec / theta;
    Eigen::Matrix3d K;
    K << 0, -axis.z(), axis.y(),
        axis.z(), 0, -axis.x(),
        -axis.y(), axis.x(), 0;

    // 罗德里格斯公式
    rot = Eigen::Matrix3d::Identity()
        + std::sin(theta) * K
        + (1 - std::cos(theta)) * K * K;
}

void regularizationRT(RigidMatrix& rt)
{
    Eigen::Matrix3d& thisRoation = rt.get_rotation();
    Eigen::Vector3d tempVector;
    rodrigures(thisRoation, tempVector);
    rodrigures(tempVector, thisRoation);
}

RigidMatrix::RigidMatrix()
{
    _rot = Eigen::Matrix3d::Identity();
    _trans = Eigen::Vector3d::Zero();
}

RigidMatrix::RigidMatrix(const Eigen::Matrix3d& rot, const Eigen::Vector3d& vec)
{
    _rot = rot;
    _trans = vec;
}

RigidMatrix& RigidMatrix::operator=(RigidMatrix&& other) noexcept
{
    _rot = std::move(other._rot);
    _trans = std::move(other._trans);
    return *this;
}

void RigidMatrix::set_identity()
{
    _rot.setIdentity();
    _trans.setZero();
}

Eigen::Matrix4f RigidMatrix::matrixf() const
{
    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    m.block<3, 3>(0, 0) = _rot.cast<float>();
    m.block<3, 1>(0, 3) = _trans.cast<float>();
    return m;
}

void RigidMatrix::inverseSelf()
{
    _rot.transposeInPlace();
    _trans = -_rot * _trans;
}

RigidMatrix RigidMatrix::inverse() const
{
    RigidMatrix mat;
    mat._rot = _rot.transpose();
    mat._trans = -mat._rot * _trans;
    return mat;
}

RigidMatrix RigidMatrix::accurate_inverse() const
{
    RigidMatrix mat;
    mat._rot = _rot.inverse();
    mat._trans = -mat._rot * _trans;
    return mat;
}

Eigen::Vector3d RigidMatrix::operator*(const Eigen::Vector3d& ptCoord) const
{
    return _rot * ptCoord + _trans;
}

Eigen::Vector3f RigidMatrix::operator*(const Eigen::Vector3f& ptCoord) const
{
    return (_rot * ptCoord.cast<double>() + _trans).cast<float>();
}

Eigen::Vector4d RigidMatrix::operator*(const Eigen::Vector4d& ptCoord) const
{
    Eigen::Vector4d ret;
    ret[3] = ptCoord[3];
    *reinterpret_cast<Eigen::Vector3d*>(&ret) = _rot * (*reinterpret_cast<const Eigen::Vector3d*>(&ptCoord)) + _trans * ptCoord[3];
    return std::move(ret);
}

RigidMatrix RigidMatrix::operator*(const RigidMatrix& mat) const
{
    RigidMatrix temp;
    temp._rot = _rot * mat._rot;
    temp._trans = _rot * mat._trans + _trans;
    return temp;
}

Eigen::Vector3d RigidMatrix::transform_normal(const Eigen::Vector3d& nrv) const
{
    return _rot * nrv;
}

Eigen::Vector3f RigidMatrix::transform_normal(const Eigen::Vector3f& nrv) const
{
    return (_rot * nrv.cast<double>()).cast<float>();
}

void RigidMatrix::right_multiply(const RigidMatrix& mat)
{
    _trans += _rot * mat._trans;
    _rot = _rot * mat._rot;
}

void RigidMatrix::left_multiply(const RigidMatrix& mat)
{
    _trans = mat._rot * _trans + mat._trans;
    _rot = mat._rot * _rot;
}

bool RigidMatrix::is_legal() const {
    Eigen::Matrix3d product = _rot * _rot.transpose();
    bool isOrthogonal = product.isApprox(Eigen::Matrix3d::Identity(), 1e-6);
    bool detIsOne = std::abs(_rot.determinant() - 1.0) < 1e-6;
    bool transValid = _trans.allFinite();
    return isOrthogonal && detIsOne && transValid;
}

bool RigidMatrix::is_identity() const {
    return _rot.isApprox(Eigen::Matrix3d::Identity(), 1e-9) && _trans.isZero(1e-9);
}
