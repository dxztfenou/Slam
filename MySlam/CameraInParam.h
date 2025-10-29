#pragma once
#include <Eigen/Core>

class CameraInParam
{
public:
    CameraInParam();
    CameraInParam(double fx, double fy, double cx, double cy);
    void set_param(double fx, double fy, double cx, double cy);

    double get_fx() const { return _fx; }
    double get_fy() const { return _fy; }
    double get_cx() const { return _cx; }
    double get_cy() const { return _cy; }

    //空间坐标->图像坐标
    inline void point_to_image(const Eigen::Vector3f& coord, Eigen::Vector2f& imageCoord) const;
    inline void point_to_image(const Eigen::Vector3d& coord, Eigen::Vector2d& imageCoord) const;

    ///图像坐标->空间坐标
    inline void image_to_point(const Eigen::Vector2f& imageCoord, float z, Eigen::Vector3f& coord) const;
    inline void image_to_point(const Eigen::Vector2d& imageCoord, double z, Eigen::Vector3d& coord) const;

    ///图像深度->空间三维点
    inline void depth_to_point(const float depth, const Eigen::Vector2f& pixId, Eigen::Vector3f& point) const;
    inline void depth_to_point(const double depth, const Eigen::Vector2d& pixId, Eigen::Vector3d& point) const;

protected:
    double _fx, _fy, _cx, _cy;
};
