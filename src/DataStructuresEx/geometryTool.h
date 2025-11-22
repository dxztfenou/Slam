/***************************************************
 * 定义一些几何函数
 ***************************************************/

#ifndef ALGORITHM_COMMON_GEOMETRY_TOOL_H
#define ALGORITHM_COMMON_GEOMETRY_TOOL_H

#include "globalDef.h"
#include <iostream>

namespace Algorithm
{
	///计算一些点的法向量 T为float或者double, 点的个数必须大于等于N个
	template<typename T, int N>
	void compute_normal(const std::vector<Eigen::Matrix<T, N, 1> >& points, 
		const std::vector<T>& weight, Eigen::Matrix<T, N, 1>& center, 
		Eigen::Matrix<T, N, 1>& normal)
	{
		
		assert(points.size() == weight.size() && points.size() >= N);
		Eigen::Matrix<double, N, 1> centerd;
		centerd.setZero();
		double w = 0;
		for(size_t i = 0; i < points.size(); ++i)
		{
			//centerd += points[i].cast<double>()*weight[i];
			for (size_t j = 0; j < N; ++j)
				centerd[j] += points[i][j]*weight[i];
			w += weight[i];
		}
		centerd /= w;
		
		Eigen::Matrix<double, N, N> mat;
		mat.setZero();
		for(size_t i = 0; i < points.size(); ++i)
		{
			Eigen::Matrix<double, N, 1> temp/* = points[i].cast<double>()*/;
			for (size_t j = 0; j < N; ++j)
				temp[j] = points[i][j];
			temp -= centerd;
			mat += temp * temp.transpose() * weight[i];
		}
		Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> solver(mat);
		//normal = solver.eigenvectors().col(0).cast<T>();
		//center = centerd.cast<T>();
		for (size_t j = 0; j < N; ++j)
		{
			normal[j] = solver.eigenvectors().col(0)[j];
			center[j] = centerd[j];	
		}
	}

	///计算一些点的法向量 T为float或者double,点的个数必须大于等于N个
	template<typename T, int N>
	void compute_normal(const std::vector<Eigen::Matrix<T, N, 1> >& points, 
		Eigen::Matrix<T, N, 1>& center, Eigen::Matrix<T, N, 1>& normal)
	{
		std::vector<T> weight(points.size(), 1);
		compute_normal(points, weight, center, normal);
	}

	///直线拟合
	template<typename T, int N>
	void line_fitting(const std::vector<Eigen::Matrix<T, N, 1> >& points,
		Eigen::Matrix<T, N, 1>& center, Eigen::Matrix<T, N, 1>& dir)
	{
		assert(points.size() >= 3);
		Eigen::Matrix<double, N, 1> centerd;
		centerd.setZero();
		for (size_t i = 0; i < points.size(); ++i)
		{
			//centerd += points[i].cast<double>();
			for (size_t j = 0; j < N; ++j)
				centerd[j] += points[i][j];
		}
		centerd /= points.size();

		Eigen::Matrix<double, N, N> mat;
		mat.setZero();
		for (size_t i = 0; i < points.size(); ++i)
		{
			Eigen::Matrix<double, N, 1> temp/* = points[i].cast<double>()*/;
			for (size_t j = 0; j < N; ++j)
				temp[j] = points[i][j];
			temp -= centerd;
			mat += temp * temp.transpose();
		}
		//Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(mat);
		Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> solver(mat);
		//dir = solver.eigenvectors().col(N-1).cast<T>();
		//center = centerd.cast<T>();
		for (size_t j = 0; j < N; ++j)
		{
			dir[j] = solver.eigenvectors().col(N-1)[j];
			center[j] = centerd[j];
		}
	}
	

}//namespace

#endif //ALGORITHM_COMMON_GEOMETRY_TOOL_H
