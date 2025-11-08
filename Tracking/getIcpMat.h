#pragma once
#include <Eigen/Core>
#include <tbb/tbb.h>

class IcpBaseOnCam;
class getIcpMat
{
public:
	getIcpMat(getIcpMat& x, tbb::split);
	getIcpMat(IcpBaseOnCam* pIcp, float limit, bool isWithPenalty = false, float disFactor = 1);

	void operator()(const tbb::blocked_range<size_t>& r);
	void join(const getIcpMat& y);

public:
	Eigen::Matrix<double, 6, 1> covMatB;
	Eigen::Matrix<double, 6, 6> covMat;

private:
	IcpBaseOnCam* _pIcp;
	float _limit;
	bool _isWithPenalty;
	float _disFactor;
};