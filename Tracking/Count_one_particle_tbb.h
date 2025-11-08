#pragma once
#include "RigidMatrix.h"
#include <vector>
#include <string>
#include <tbb/blocked_range.h>

class ParticleTrack;
class Count_one_particle_tbb
{
public:
	Count_one_particle_tbb(ParticleTrack* pParticle, const int interNum, const std::vector<RigidMatrix>& particleSet, std::vector<RigidMatrix>& particleResultSet,
		std::vector<float>& disAvgRecord, const int picNum, const bool isDebug, const int corrThread, const std::string& pathName);

	void operator()(const tbb::blocked_range<size_t>& r) const;

private:
	ParticleTrack* _pParticle;
	int _interNum;
	const std::vector<RigidMatrix>* _particleSet;
	std::vector<RigidMatrix>* _particleResultSet;
	std::vector<float>* _disAvgRecord;
	int _picNum;
	bool _isDebug;
	int _corrThread;
	std::string _pathName;
	//std::shared_ptr<AVXImp::Algorithmavx> functor;
};