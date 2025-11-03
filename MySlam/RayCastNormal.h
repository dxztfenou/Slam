#pragma once
#include "FusionAttach.h"
#include "PointImage.hpp"
#include <vector>
#include <tbb/blocked_range.h>

template<class LeafData>
class RayCastNormal
{
public:
	RayCastNormal(PointImage& resultFrame, FusionAttach<LeafData>* FusionAttachPoint, const std::vector<int>& vaildPointId, const float disThres);
	void operator()(const tbb::blocked_range<size_t>& r) const;

protected:
	PointImage* _resultFrame;
	FusionAttach<LeafData>* _FusionAttachPoint;
	const std::vector<int>* _vaildPointId;
	float _disThres;
};

template<class LeafData>
inline RayCastNormal<LeafData>::RayCastNormal(PointImage& resultFrame, FusionAttach<LeafData>* FusionAttachPoint, const std::vector<int>& vaildPointId, const float disThres)
{
	_resultFrame = &resultFrame;
	_FusionAttachPoint = FusionAttachPoint;
	_vaildPointId = &vaildPointId;
	_disThres = disThres;
}

template<class LeafData>
inline void RayCastNormal<LeafData>::operator()(const tbb::blocked_range<size_t>& r) const
{
	for (size_t pN = r.begin(); pN < r.end(); ++pN)
	{
		_FusionAttachPoint->count_normal_cross_tbb(*_resultFrame, (*_vaildPointId)[pN], _disThres);
	}
}
