#pragma once
#include <Eigen/Core>
#include <Eigen/Eigenvalues>

void rodrigures(const Eigen::Matrix3d& rot, Eigen::Vector3d& rVec);
void rodrigures(const Eigen::Vector3d& rVec, Eigen::Matrix3d& rot);

class RigidMatrix
{
public:
    RigidMatrix();
    RigidMatrix(const Eigen::Matrix3d& rot, const Eigen::Vector3d& vec);
    RigidMatrix(const RigidMatrix& from) = default;

    // 访问与修改
    const Eigen::Matrix3d& get_rotation() const { return _rot; }
    const Eigen::Vector3d& get_translation() const { return _trans; }
    Eigen::Matrix3d& get_rotation() { return _rot; }
    Eigen::Vector3d& get_translation() { return _trans; }
    void set_rotation(const Eigen::Matrix3d& rot) { _rot = rot; }
    void set_translation(const Eigen::Vector3d& trans) { _trans = trans; }

    RigidMatrix& operator=(const RigidMatrix& other) = default;
    RigidMatrix& operator=(RigidMatrix&& other) noexcept;

    void set_identity();
    Eigen::Matrix4f matrixf() const;

    void inverseSelf();
    RigidMatrix inverse() const;
    RigidMatrix accurate_inverse() const;

    Eigen::Vector3d operator* (const Eigen::Vector3d& ptCoord) const;
    Eigen::Vector3f operator* (const Eigen::Vector3f& ptCoord) const;
    Eigen::Vector4d operator* (const Eigen::Vector4d& ptCoord) const;
    RigidMatrix operator* (const RigidMatrix& mat) const;

    Eigen::Vector3d transform_normal(const Eigen::Vector3d& nrv) const;
    Eigen::Vector3f transform_normal(const Eigen::Vector3f& nrv) const;

    void right_multiply(const RigidMatrix& mat);
    void left_multiply(const RigidMatrix& mat);

    bool is_legal() const;
    bool is_identity() const;

protected:
    Eigen::Matrix3d _rot;  ///< 旋转矩阵
    Eigen::Vector3d _trans; ///< 平移向量
};

void regularizationRT(RigidMatrix& rt);
