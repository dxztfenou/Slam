#ifndef ALGORITHM_SPARSE_SOLVER_H
#define ALGORITHM_SPARSE_SOLVER_H

#include "../InterFaces/IMatSolver.h"
#include "../RegistrationObject.h"

	// 基于Eigen::SimplicialLDLT的求解器
	class SparseSolver : public RegistrationObject, public IMatSolver
	{
	public:
		SparseSolver(RegistrationObject* parent = 0, bool useTbb = false);

		int solve(const Eigen::SparseMatrix<double>& AMat, const Eigen::MatrixXd& BMat, Eigen::MatrixXd& XMat) override;
		bool support_sparse() override{ return true; }
		
	private:
		bool useTbb = false;
	};

#endif 
