#include "CameraInParam.h"

CameraInParam::CameraInParam()
{
    _fx = 0.0;
    _fy = 0.0;
    _cx = 0.0;
    _cy = 0.0;
};

CameraInParam::CameraInParam(double fx, double fy, double cx, double cy)
{
    _fx = fx;
    _fy = fy;
    _cx = cx;
    _cy = cy;
};

void CameraInParam::set_param(double fx, double fy, double cx, double cy)
{
    _fx = fx;
    _fy = fy;
    _cx = cx;
    _cy = cy;
}

void CameraInParam::point_to_image(const Eigen::Vector3f& coord, Eigen::Vector2f& imageCoord) const
{
    imageCoord[0] = (coord[0] / coord[2] * (float)_fx + (float)_cx);
    imageCoord[1] = (coord[1] / coord[2] * (float)_fy + (float)_cy);
}

void CameraInParam::point_to_image(const Eigen::Vector3d& coord, Eigen::Vector2d& imageCoord) const
{
    imageCoord[0] = (coord[0] / coord[2] * double(_fx) + double(_cx));
    imageCoord[1] = (coord[1] / coord[2] * double(_fy) + double(_cy));
}

inline void CameraInParam::image_to_point(const Eigen::Vector2f& imageCoord, float z, Eigen::Vector3f& coord) const
{
    coord[2] = z;
    coord[0] = ((imageCoord[0] - (float)_cx) / (float)_fx * z);
    coord[1] = ((imageCoord[1] - (float)_cy) / (float)_fy * z);
}

inline void CameraInParam::image_to_point(const Eigen::Vector2d& imageCoord, double z, Eigen::Vector3d& coord) const
{
    coord[2] = z;
    coord[0] = ((imageCoord[0] - double(_cx)) / double(_fx) * z);
    coord[1] = ((imageCoord[1] - double(_cy)) / double(_fy) * z);
}

inline void CameraInParam::depth_to_point(const float depth, const Eigen::Vector2f& pixId, Eigen::Vector3f& point) const
{
    point(0) = (depth * (pixId(0) - (float)_cx) / (float)_fx);
    point(1) = (depth * (pixId(1) - (float)_cy) / (float)_fy);
    point(2) = (depth);
}

inline void CameraInParam::depth_to_point(const double depth, const Eigen::Vector2d& pixId, Eigen::Vector3d& point) const
{
    point(0) = (depth * (pixId(0) - double(_cx)) / double(_fx));  // ÐÞ¸ÄÃüÃû¿Õ¼ä
    point(1) = (depth * (pixId(1) - double(_cy)) / double(_fy));
    point(2) = (depth);
}
