#pragma once
#include "Octree.hpp"
#include "FusionAttach.hpp"
#include "RigidMatrix.h"
#include "PointImage.h"
#include <Eigen/Core>
#include <tbb/concurrent_vector.h>
#include <tbb/blocked_range.h>

template<class LeafData>
class RayDelete
{
public:
	RayDelete(const Octree<LeafData>& octreeObject, const RigidMatrix& viewPoint, const PointImage& guildFrame,
		const Eigen::Vector2f& viewBox, tbb::concurrent_vector<Eigen::Vector3i>& deleteVolumep,
		FusionAttach<LeafData>* FusionAttachPoint, const float nearDepth);
	void operator()(const tbb::blocked_range<size_t>& r) const;

protected:
	tbb::concurrent_vector<Eigen::Vector3i>* _deleteVolume;
	const RigidMatrix* _viewPoint;
	const PointImage* _guildFrame;
	FusionAttach<LeafData>* _FusionAttachPoint;
	const Eigen::Vector2f* _viewBox;
	const Octree<LeafData>* _ptree;
	float _nearDepth;
};

template<class LeafData>
inline RayDelete<LeafData>::RayDelete(const Octree<LeafData>& octreeObject, const RigidMatrix& viewPoint, const PointImage& guildFrame, const Eigen::Vector2f& viewBox, tbb::concurrent_vector<Eigen::Vector3i>& deleteVolumep, FusionAttach<LeafData>* FusionAttachPoint, const float nearDepth)
{
	_guildFrame = &guildFrame;
	_viewPoint = &viewPoint;
	_FusionAttachPoint = FusionAttachPoint;
	_viewBox = &viewBox;
	_ptree = &octreeObject;
	_deleteVolume = &deleteVolumep;
	_nearDepth = nearDepth;
}

template<class LeafData>
inline void RayDelete<LeafData>::operator()(const tbb::blocked_range<size_t>& r) const
{
	for (size_t pN = r.begin(); pN < r.end(); ++pN)
	{
		_FusionAttachPoint->get_noisy_onray_tbb(*_ptree, *_viewPoint, *_guildFrame, *_viewBox, *_deleteVolume, pN, _nearDepth);
	}
}
