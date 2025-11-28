/***********************************************
 * Image 类实现说明
 * 
 * 注意：Image 是模板类，所有实现都在 Image.h 头文件中
 * 模板类的实现必须在头文件中，因为编译器需要看到完整的模板定义才能实例化
 * 
 * 本文件主要用于说明，不包含实际的实现代码
 ***********************************************/

#include "Image.h"

namespace Algorithm
{
	// ============================================================
	// Image 模板类实现说明
	// ============================================================
	//
	// Image<Type, T> 是一个模板类，所有函数都是内联实现的
	// 实现位置：Image.h 头文件中
	//
	// 已实现的功能：
	//   1. 构造函数和析构函数（默认、参数、拷贝、移动）
	//   2. 尺寸管理（set_size, get_height, get_width, get_channel_num）
	//   3. 像素访问（get_pixel, set_pixel, operator()）
	//   4. 图像初始化（set_constant）
	//   5. 数据访问（get_data）
	//
	// 已排除的功能（已注释，但保留代码）：
	//   1. 序列化（read_archive, write_archive）
	//   2. 元数据（Property get_property）
	//
	// ============================================================
	// CameraInParam 类实现说明
	// ============================================================
	//
	// CameraInParam 的所有函数都是内联实现的
	// 实现位置：Image.h 头文件中
	//
	// 已实现的功能：
	//   1. 参数设置和获取（set_param, get_fx, get_fy, get_cx, get_cy）
	//   2. 坐标转换：
	//      - point_to_image: 3D点转2D图像坐标
	//      - image_to_point: 2D图像坐标转3D点
	//      - depth_to_point: 深度转3D点
	//
	// 已排除的功能（已注释，但保留代码）：
	//   1. 序列化（read_archive, write_archive）
	//
	// ============================================================
	// 使用示例
	// ============================================================
	//
	// // 创建灰度图
	// ImageGreyb greyImage(480, 640);
	// greyImage.set_pixel(100, 200, 128);
	//
	// // 创建RGB图
	// ImageRGBf rgbImage(480, 640);
	// Eigen::Vector3f bluePixel(1.0f, 0.0f, 0.0f);  // BGR顺序
	// rgbImage.set_pixel(100, 200, bluePixel);
	//
	// // 相机内参
	// CameraInParam camera;
	// camera.set_param(800.0, 800.0, 320.0, 240.0);
	// Eigen::Vector3f point3d(1.0, 2.0, 5.0);
	// Eigen::Vector2 imageCoord;
	// camera.point_to_image(point3d, imageCoord);
	//
	// ============================================================

} // namespace Algorithm

