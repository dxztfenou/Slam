#pragma once
#include "Octree.h"
#include "PointImage.hpp"
#include "RigidMatrix.h"
#include "FusionAttach.h"
#include "Eigen/Core"
#include "vector"
template<class LeafData>
class RayCastPoint
{
public:
	RayCastPoint(const Octree<LeafData>& octreeObject, const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild,
		const Eigen::Vector2f& viewBox, FusionAttach<LeafData>* FusionAttachPoint, const std::vector<int>& vaildIds, const float guildDis);

	void operator()(const tbb::blocked_range<size_t>& r) const;

protected:
	const PointImage* _guildFrame;
	const RigidMatrix* _viewPoint;
	PointImage* _resultFrame;
	FusionAttach<LeafData>* _FusionAttachPoint;
	bool _ifGuild;
	const Eigen::Vector2f* _viewBox;
	const AdOctree::Octree<LeafData>* _ptree;
	const std::vector<int>* _vaildIds;
	float _guildDis;
};

template<class LeafData>
inline RayCastPoint<LeafData>::RayCastPoint(const Octree<LeafData>& octreeObject, const PointImage& guildFrame, const RigidMatrix& viewPoint, PointImage& resultFrame, const bool ifGuild, const Eigen::Vector2f& viewBox, FusionAttach<LeafData>* FusionAttachPoint, const std::vector<int>& vaildIds, const float guildDis)
{
	_guildFrame = &guildFrame;
	_viewPoint = &viewPoint;
	_resultFrame = &resultFrame;
	_FusionAttachPoint = FusionAttachPoint;
	_ifGuild = ifGuild;
	_viewBox = &viewBox;
	_ptree = &octreeObject;
	_guildDis = guildDis;
	_vaildIds = &vaildIds;
}

template<class LeafData>
inline void RayCastPoint<LeafData>::operator()(const tbb::blocked_range<size_t>& r) const
{
	for (size_t pN = r.begin(); pN < r.end(); ++pN)
	{
		_FusionAttachPoint->raycast_exactPoint_tbb(*_ptree, *_guildFrame, *_viewPoint, *_resultFrame, _ifGuild, *_viewBox, *_vaildIds, pN, _guildDis);
	}
}
