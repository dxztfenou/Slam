#include "RawDataQueue.h"

RawDataQueue::RawDataQueue()
{
	assert(true);
}

RawDataQueue::RawDataQueue(int size, const Eigen::Vector2i& imageResolution)
{
	ini(size, imageResolution);
}

void RawDataQueue::ini_vote()
{
	std::atomic<int>zeroTemp; zeroTemp = 0;
	voteValue.assign(voteValue.size(), zeroTemp);
}



void RawDataQueue::reset()
{
	dataIndex = 0;
}

void RawDataQueue::ini(int size, const Eigen::Vector2i& imageResolution)
{
	containSize = size;
	rawDataQueue.resize(size);
	dataIndex = 0;

	int resolution = imageResolution(0) * imageResolution(1);
	std::atomic<int>zeroTemp; zeroTemp = 0;
	voteValue.resize(resolution, zeroTemp);
}

void RawDataQueue::clear()
{
	rawDataQueue.clear();
	rawDataQueue.resize(containSize);
	dataIndex = 0;
}
