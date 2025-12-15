#ifndef ALGORITHM_MATSOLVER_H
#define ALGORITHM_MATSOLVER_H

#include <Eigen/Core>
#include <Eigen/SparseCore>

	// 矩阵求解定义
	class IMatSolver
	{
	public:
		virtual ~IMatSolver(){};

		/**	@brief			解矩阵
		*	@param[in]		AMat				稀疏AMat
		*	@param[in]		BMat				BMat
		*	@param[out]		XMat				运算结果
		*	@return			int					非0表示失败
		*/
		virtual int solve(const Eigen::SparseMatrix<double>& AMat, const Eigen::MatrixXd& BMat, Eigen::MatrixXd& XMat){ return -1; }
		virtual int solve(const Eigen::MatrixXd& AMat, const Eigen::MatrixXd& BMat, Eigen::MatrixXd& XMat){ return -1; }

		/**
		 *	@brief			获取支持的求解方式
		 */
		virtual bool support_dense(){ return false; }
		virtual bool support_sparse(){ return false; }
	};
#endif 
