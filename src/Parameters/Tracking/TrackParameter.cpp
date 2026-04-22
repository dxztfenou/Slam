#include "TrackParameter.h"

TrackParameter::TrackParameter()
{
    icpIterNum = 8;
    icpInterNumFixed = 1;
    icpDis = Eigen::Vector2f(3, 10);
    icpDisFeature = Eigen::Vector2f(0.4, 0.4);;
    icpDisAvgThread = 0.05f;
    icpDisAvgThreadMax = 0.06f;
    icpDisAvgFeatureThread = 0.07f;
    icpRataRay = Eigen::Vector2f(0.2, 0.4);
    icpRataRayMax = 0.5;
    icpRataRayFeature = Eigen::Vector2f(0.3, 0.4);
    icpParticleSize = 0.7f;
    disUniform = 0.3f;
    particleCubeDistribution = Eigen::Vector3i(13, 13, 1);
    particleEllipsoid = false;
    icpPoorDisRate = 0.0f;
    use_cuda = false;
    raycast_sample = false;
    minTrackPointCount = 60000;
}

void TrackParameter::set_default_parameter()
{
    icpIterNum = 15;
    icpInterNumFixed = 1;
    icpDis = Eigen::Vector2f(5, 200);
    icpDisFeature = icpDis;
    icpDisAvgThread = 0.6f;
    icpDisAvgFeatureThread = icpDisAvgThread;
    icpRataRay = Eigen::Vector2f(0.2, 0.4);
    icpRataRayFeature = Eigen::Vector2f(0.5, 0.5);
    icpParticleSize = 10;
    disUniform = 0.3f;
}

std::ostream& TrackParameter::Print(std::ostream& o) const {
    const auto& traPar = *this;
    o << std::endl << std::endl << std::endl;
    o << "TrackParmeter output" << std::endl;
    o << "icpIterNum = " << traPar.icpIterNum << std::endl;
    o << "icpInterNumFixed = " << traPar.icpInterNumFixed << std::endl;
    o << "icpDis = " << traPar.icpDis(0) << "\t" << traPar.icpDis(1) << std::endl;
    o << "icpDisFeature = " << traPar.icpDisFeature(0) << "\t" << traPar.icpDisFeature(1) << std::endl;
    o << "icpDisAvgThread = " << traPar.icpDisAvgThread << std::endl;
    o << "disAvgThreadMax = " << traPar.icpDisAvgThreadMax << std::endl;
    o << "icpDisAvgFeatureThread = " << traPar.icpDisAvgFeatureThread << std::endl;
    o << "icpRataRay = " << traPar.icpRataRay(0) << "\t" << traPar.icpRataRay(1) << std::endl;
    o << "rataRayMax = " << traPar.icpRataRayMax << std::endl;
    o << "icpRataRayFeature = " << traPar.icpRataRayFeature(0) << "\t" << traPar.icpRataRayFeature(1) << std::endl;
    o << "icpParticleSize = " << traPar.icpParticleSize << std::endl;
    o << "icpPoorDisRate = " << traPar.icpPoorDisRate << std::endl;
    o << "particleEllipsoid = " << traPar.particleEllipsoid << std::endl;
    o << "disUniform = " << traPar.disUniform << std::endl;
    o << "use_cuda = " << traPar.use_cuda << std::endl;
    o << "raycast_sample = " << traPar.raycast_sample << std::endl;
    return o;
}
