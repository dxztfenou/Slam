#include "getIcpMat.h"
#include "IcpBaseOnCam.h"
#include "Eigen/Core"
#include <tbb/blocked_range.h>


getIcpMat::getIcpMat(getIcpMat& x, tbb::split)
{
	_pIcp = x._pIcp;
	_limit = x._limit;
	_isWithPenalty = x._isWithPenalty;
	_disFactor = x._disFactor;
	covMatB.setZero();
	covMat.setZero();
}

getIcpMat::getIcpMat(IcpBaseOnCam* pIcp, float limit, bool isWithPenalty, float disFactor)
{
	_limit = limit;
	_pIcp = pIcp;
	covMatB.setZero();
	covMat.setZero();
	_isWithPenalty = isWithPenalty;
	_disFactor = disFactor;
}

void getIcpMat::operator()(const tbb::blocked_range<size_t>& r)
{
	for (size_t pN = r.begin(); pN < r.end(); ++pN)
	{
		Eigen::Matrix<double, 6, 1> covMatBThread;   covMatBThread.setZero();
		Eigen::Matrix<double, 6, 6> covMatThread;  covMatThread.setZero();
		_isWithPenalty ? _pIcp->getmat_penalty_tbb(pN, _limit, _disFactor, covMatBThread, covMatThread) : _pIcp->getmat_tbb(pN, _limit, covMatBThread, covMatThread);
		covMatB += covMatBThread;
		covMat += covMatThread;
	}
}

void getIcpMat::join(const getIcpMat& y)
{
	covMatB += y.covMatB;
	covMat += y.covMat;
}
