#include "Count_one_particle_tbb.h"
#include "ParticleTrack.h"

Count_one_particle_tbb::Count_one_particle_tbb(ParticleTrack* pParticle, const int interNum, const std::vector<RigidMatrix>& particleSet, std::vector<RigidMatrix>& particleResultSet, std::vector<float>& disAvgRecord, const int picNum, const bool isDebug, const int corrThread, const std::string& pathName)
{
	_pParticle = pParticle;
	_interNum = interNum;
	_particleSet = &particleSet;
	_particleResultSet = &particleResultSet;
	_disAvgRecord = &disAvgRecord;
	_picNum = picNum;
	_isDebug = isDebug;
	_corrThread = corrThread;
	_pathName = pathName;
	//functor = AVXImp::create<AVXImp::Algorithmavx>(AVXInstance::instance());
}

void Count_one_particle_tbb::operator()(const tbb::blocked_range<size_t>& r) const
{
	ParticleTrackEvaluationBuffers buffers;
	for (size_t particleId = r.begin(); particleId < r.end(); ++particleId)
	{
		/*_pParticle->count_one_particle(_interNum, (*_particleSet)[particleId], (*_particleResultSet)[particleId], (*_disAvgRecord)[particleId],
			_picNum, particleId, _isDebug, _corrThread, _pathName, functor);*/
		_pParticle->count_one_particle(_interNum, (*_particleSet)[particleId], (*_particleResultSet)[particleId], (*_disAvgRecord)[particleId],
			_picNum, particleId, _isDebug, _corrThread, _pathName, buffers);
	}
}
