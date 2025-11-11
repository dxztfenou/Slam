#pragma once

#include "FusionAttach.hpp"
#include "Cloud.h"
#include "RigidMatrix.h"
#include "Octree.hpp"
#include <tbb/blocked_range.h>

template<class LeafData>
class RayCastCloud
{
public:
	RayCastCloud(const Octree<LeafData>& octreeObject, const Cloud& guildCloud, const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis, FusionAttach<LeafData>* FusionAttachPoint);
	void operator()(const tbb::blocked_range<size_t>& r);

protected:
	const Cloud* _guildCloud;
	const RigidMatrix* _viewPoint;
	Cloud* _resultCloud;
	FusionAttach<LeafData>* _FusionAttachPoint;
	const Octree<LeafData>* _ptree;
	float _guildDis;
};

template<class LeafData>
inline RayCastCloud<LeafData>::RayCastCloud(const Octree<LeafData>& octreeObject, const Cloud& guildCloud, const RigidMatrix& viewPoint, Cloud& resultCloud, const float guildDis, FusionAttach<LeafData>* FusionAttachPoint)
{
	_guildCloud = &guildCloud;
	_viewPoint = &viewPoint;
	_resultCloud = &resultCloud;
	_FusionAttachPoint = FusionAttachPoint;
	_ptree = &octreeObject;
	_guildDis = guildDis;
}

template<class LeafData>
inline void RayCastCloud<LeafData>::operator()(const tbb::blocked_range<size_t>& r)
{
	for (size_t pN = r.begin(); pN < r.end(); ++pN)
	{
		_FusionAttachPoint->raycast_exactCloud_tbb(*_ptree, *_guildCloud, *_viewPoint, *_resultCloud, _guildDis, pN);
	}
}
