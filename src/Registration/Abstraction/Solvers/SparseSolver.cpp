#include "SparseSolver.h"
#include <Eigen/Sparse>
#include <Eigen/Dense>
#include <Eigen/SparseCholesky>

	SparseSolver::SparseSolver(RegistrationObject* parent, bool useTbb)
		:RegistrationObject(parent), useTbb(useTbb)
	{
		// Eigen会自动使用OpenMP并行化（如果编译时启用了OpenMP）
		// 确保矩阵是对称的，SimplicialLDLT对对称正定矩阵最有效
	}

	int SparseSolver::solve(const Eigen::SparseMatrix<double>& AMat, const Eigen::MatrixXd& BMat, Eigen::MatrixXd& XMat)
	{
		// 优化1: 快速检查矩阵有效性
		if (AMat.rows() == 0 || AMat.cols() == 0 || BMat.rows() == 0)
		{
			return -1;
		}

		// 优化2: 确保矩阵是对称的（SimplicialLDLT要求对称矩阵）
		// 如果矩阵不是对称的，可以转换为对称形式：A = (A + A^T) / 2
		// 但这里假设输入矩阵已经是对称的，避免额外开销

		// 优化3: 使用SimplicialLDLT（对对称正定矩阵最快）
		// 如果矩阵不是正定的，可以考虑使用SimplicialLLT（Cholesky分解）
		// 或者SparseLU（适用于一般矩阵，但更慢）
		Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
		
		// 优化4: 对于大规模矩阵，可以分离analyzePattern和factorize
		// 如果矩阵结构不变，只需要重新factorize，可以节省时间
		// 但这里简化实现，直接compute（对于大多数情况已经足够快）
		solver.compute(AMat);
		
		if (solver.info() != Eigen::Success)
		{
			return -2;
		}
		
		// 优化5: Eigen的solve会自动并行化多列求解
		// 如果BMat有多列，Eigen会利用多线程加速
		XMat = solver.solve(BMat);
		
		if (solver.info() != Eigen::Success)
		{
			return -3;
		}

		return 0;
	}
