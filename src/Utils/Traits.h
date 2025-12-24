/***********************************************
 * 定义所有的底层数据结构
 * 现代化 C++ 版本 (C++17+)
 ***********************************************/

#pragma once
#ifndef ALGORITHM_TRAIST_H
#define ALGORITHM_TRAIST_H

 //#include <OpenMesh/Core/Mesh/TriMesh_ArrayKernelT.hh>
 //#include <OpenMesh/Core/Mesh/PolyMesh_ArrayKernelT.hh>
#include "RetVal.h"
#include "GetSet.h"
#include <Eigen/Core>
#include <Eigen/StdVector>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <string>
#include <type_traits>

// 避免 Windows 等平台头文件定义的 min/max 宏污染 std::min/std::max
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

// ============================================================================
// 异常规范宏
// ============================================================================
#define NOEXCEPT noexcept

// ============================================================================
// 核心命名空间和类型定义
// ============================================================================

using Byte = unsigned char;
using uint = unsigned int;

//! @brief 算法运行进度的回调函数类型
//! @param[in] 算法运行的进度，范围[0,100]
//! @return 返回0表示程序继续运行，返回非0表示终止程序
using CallbackProc = int (*)(int);
using CallbackProcFun = std::function<int(int)>;

// ========================================================================
// 数学常量和工具函数
// ========================================================================
inline constexpr double PI = 3.14159265358979323846;

/// 获得最小值
#ifdef Ad_min
#undef Ad_min
#endif
template <typename T>
[[nodiscard]] constexpr T Ad_min(const T& a, const T& b) noexcept
{
	return std::min(a, b);
}

/// 获得最大值
#ifdef Ad_max
#undef Ad_max
#endif
template <typename T>
[[nodiscard]] constexpr T Ad_max(const T& a, const T& b) noexcept
{
	return std::max(a, b);
}

/**
 * 该库使用的基本的浮点类型.
 * 这样定义方便float和double之间切换
 */
using Scalar = float;

inline constexpr float Ad_S_EPS_VALUE = 1e-5f;
inline constexpr float Ad_F_EPS_VALUE = 1e-5f;
inline constexpr double Ad_D_EPS_VALUE = 1e-8;

// ============================================================================
// 全局常量宏定义（向后兼容）
// ============================================================================

#ifndef Ad_S_EPS
inline constexpr float Ad_S_EPS = Ad_S_EPS_VALUE;
#endif

#ifndef Ad_F_EPS
inline constexpr float Ad_F_EPS = Ad_F_EPS_VALUE;
#endif

#ifndef Ad_D_EPS
inline constexpr double Ad_D_EPS = Ad_D_EPS_VALUE;
#endif

// ============================================================================
// 浮点数比较函数
// ============================================================================

[[nodiscard]] inline bool equal_scalar(float a, float b) noexcept
{
	const float diff = a - b;
	return diff >= -Ad_F_EPS_VALUE && diff <= Ad_F_EPS_VALUE;
}

[[nodiscard]] inline bool equal_scalar(double a, double b) noexcept
{
	const double diff = a - b;
	return diff >= -Ad_D_EPS_VALUE && diff <= Ad_D_EPS_VALUE;
}

[[nodiscard]] inline bool less_scalar(float a, float b) noexcept
{
	return (a - b) < -Ad_F_EPS_VALUE;
}

[[nodiscard]] inline bool less_scalar(double a, double b) noexcept
{
	return (a - b) < -Ad_D_EPS_VALUE;
}

// ============================================================================
// Eigen 类型别名（使用 C++17 嵌套命名空间语法）
// ============================================================================

// EigenAliases
//{
//	// 矩阵类型
//	using Matrix2 = Eigen::Matrix<Scalar, 2, 2>;
//	using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;
//	using Matrix4 = Eigen::Matrix<Scalar, 4, 4>;
//	using Matrix5 = Eigen::Matrix<Scalar, 5, 5>;
//	using Matrix6 = Eigen::Matrix<Scalar, 6, 6>;
//	using MatrixX = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>;
//
//	// 向量类型
//	using Vector2 = Eigen::Matrix<Scalar, 2, 1>;
//	using Vector3 = Eigen::Matrix<Scalar, 3, 1>;
//	using Vector4 = Eigen::Matrix<Scalar, 4, 1>;
//	using Vector5 = Eigen::Matrix<Scalar, 5, 1>;
//	using Vector6 = Eigen::Matrix<Scalar, 6, 1>;
//	using VectorX = Eigen::Matrix<Scalar, Eigen::Dynamic, 1>;
//
//	// 行向量类型
//	using RowVector2 = Eigen::Matrix<Scalar, 1, 2>;
//	using RowVector3 = Eigen::Matrix<Scalar, 1, 3>;
//	using RowVector4 = Eigen::Matrix<Scalar, 1, 4>;
//	using RowVector5 = Eigen::Matrix<Scalar, 1, 5>;
//	using RowVector6 = Eigen::Matrix<Scalar, 1, 6>;
//	using RowVectorX = Eigen::Matrix<Scalar, 1, Eigen::Dynamic>;
//
//	// size_t 矩阵类型
//	using Matrix2s = Eigen::Matrix<std::size_t, 2, 2>;
//	using Matrix3s = Eigen::Matrix<std::size_t, 3, 3>;
//	using Matrix4s = Eigen::Matrix<std::size_t, 4, 4>;
//	using Matrix5s = Eigen::Matrix<std::size_t, 5, 5>;
//	using Matrix6s = Eigen::Matrix<std::size_t, 6, 6>;
//	using MatrixXs = Eigen::Matrix<std::size_t, Eigen::Dynamic, Eigen::Dynamic>;
//
//	// size_t 向量类型
//	using Vector2s = Eigen::Matrix<std::size_t, 2, 1>;
//	using Vector3s = Eigen::Matrix<std::size_t, 3, 1>;
//	using Vector4s = Eigen::Matrix<std::size_t, 4, 1>;
//	using Vector5s = Eigen::Matrix<std::size_t, 5, 1>;
//	using Vector6s = Eigen::Matrix<std::size_t, 6, 1>;
//	using VectorXs = Eigen::Matrix<std::size_t, Eigen::Dynamic, 1>;
//
//	// size_t 行向量类型
//	using RowVector2s = Eigen::Matrix<std::size_t, 1, 2>;
//	using RowVector3s = Eigen::Matrix<std::size_t, 1, 3>;
//	using RowVector4s = Eigen::Matrix<std::size_t, 1, 4>;
//	using RowVector5s = Eigen::Matrix<std::size_t, 1, 5>;
//	using RowVector6s = Eigen::Matrix<std::size_t, 1, 6>;
//	using RowVectorXs = Eigen::Matrix<std::size_t, 1, Eigen::Dynamic>;
//
//	// 特殊类型
//	using Matrix34f = Eigen::Matrix<float, 3, 4>;
//	using char3 = Eigen::Matrix<unsigned char, 3, 1>;
//	using Vector3si = Eigen::Matrix<short, 3, 1>;
//}

// ============================================================================
// RetValHelper 宏定义（放在命名空间外，避免命名空间污染）
// ============================================================================

// ============================================================================
// 将类型别名导入到 Eigen 命名空间（向后兼容）
// ============================================================================

//namespace Eigen
//{
//	using EigenAliases::Matrix2;
//	using EigenAliases::Matrix3;
//	using EigenAliases::Matrix4;
//	using EigenAliases::Matrix5;
//	using EigenAliases::Matrix6;
//	using EigenAliases::MatrixX;
//
//	using EigenAliases::Vector2;
//	using EigenAliases::Vector3;
//	using EigenAliases::Vector4;
//	using EigenAliases::Vector5;
//	using EigenAliases::Vector6;
//	using EigenAliases::VectorX;
//
//	using EigenAliases::RowVector2;
//	using EigenAliases::RowVector3;
//	using EigenAliases::RowVector4;
//	using EigenAliases::RowVector5;
//	using EigenAliases::RowVector6;
//	using EigenAliases::RowVectorX;
//
//	using EigenAliases::Matrix2s;
//	using EigenAliases::Matrix3s;
//	using EigenAliases::Matrix4s;
//	using EigenAliases::Matrix5s;
//	using EigenAliases::Matrix6s;
//	using EigenAliases::MatrixXs;
//
//	using EigenAliases::Vector2s;
//	using EigenAliases::Vector3s;
//	using EigenAliases::Vector4s;
//	using EigenAliases::Vector5s;
//	using EigenAliases::Vector6s;
//	using EigenAliases::VectorXs;
//
//	using EigenAliases::RowVector2s;
//	using EigenAliases::RowVector3s;
//	using EigenAliases::RowVector4s;
//	using EigenAliases::RowVector5s;
//	using EigenAliases::RowVector6s;
//	using EigenAliases::RowVectorXs;
//
//	using EigenAliases::Matrix34f;
//	using EigenAliases::char3;
//	using EigenAliases::Vector3si;
//}
//
//// Eigen STL 容器特化
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::Vector2)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::Vector2d)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::RowVector2)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::RowVector2d)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::Vector4)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::Vector4d)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::RowVector4)
//EIGEN_DEFINE_STL_VECTOR_SPECIALIZATION(Eigen::RowVector4d)

// ============================================================================
// OpenMesh 类型别名
// ============================================================================

// namespace OpenMesh
// {
	/// 表示三角网格的数据类型
	// using OpenTriMesh = TriMesh_ArrayKernelT<EigenFloatTraits>;
	/// 表示多边形网格的数据类型
	// using OpenPolyMesh = PolyMesh_ArrayKernelT<EigenFloatTraits>;

	//可能有bug存在
	// using OpenTriMeshD = TriMesh_ArrayKernelT<EigenDoubleTraits>;
	// using OpenPolyMeshD = PolyMesh_ArrayKernelT<EigenDoubleTraits>;
// }

// ============================================================================
// 断言宏
// ============================================================================
#define Ad_Ensure(st) assert(st)

#endif //ALGORITHM_TRAIST_H
