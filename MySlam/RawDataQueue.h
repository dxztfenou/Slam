#pragma once
#include "PointImage.hpp"
#include "RigidMatrix.h"
#include <atomic>

class RawDataQueue
{
public:
	template<typename T>
	class AtomicList
	{
	public:
		AtomicList() {}

		~AtomicList()
		{
			if (data_) {
				delete[]data_;
				data_ = nullptr;
				size_ = 0;
			}
		}

		void resize(const size_t isize, const T& v)
		{
			if (capacity_ < isize) {
				delete[]data_;
				data_ = new std::atomic<T>[isize];
				size_ = isize;
				capacity_ = isize;
			}
			if (isize > size_) {
				for (size_t i = size_; i < isize; i++) {
					data_[i] = v;
				}
			}
			size_ = isize;
		}

		void assign(const size_t isize, const T& v)
		{
			if (capacity_ < isize) {
				delete[]data_;
				data_ = new std::atomic<T>[isize];
				size_ = isize;
				capacity_ = isize;
			}
			size_ = isize;

			for (size_t i = 0; i < size_; i++) {
				data_[i] = v;
			}
		}
	public:
		inline std::atomic<T>& operator[](const size_t index) { return data_[index]; }
		inline const std::atomic<T>& operator[](const size_t index) const { return data_[index]; }
		inline size_t size()const { return size_; }

	protected:
		std::atomic<T>* data_ = nullptr;
		size_t size_ = 0;
		size_t capacity_ = 0;
	};

public:
	struct rawData
	{
		rawData() { rawPos.set_identity(); }

		PointImage rawFrame;
		RigidMatrix rawPos;
	};

public:
	RawDataQueue();
	RawDataQueue(int size, const Eigen::Vector2i& imageResolution);

	void ini_vote();
	void reset();
	void ini(int size, const Eigen::Vector2i& imageResolution);
	void clear();

	int get_head_id() { return dataIndex % containSize - 1; }
	rawData& get_one_rawdata(const int rawDataIndex) { return rawDataQueue[rawDataIndex]; }
	AtomicList<int>& get_voteValue() { return voteValue; }
	void insert_data(const rawData oneData) { rawDataQueue[(dataIndex++) % containSize] = oneData; }
	void voteValue_ini() { voteValue.assign(voteValue.size(), std::atomic<int>(0)); }

public:
	int dataIndex;
	int containSize;
	std::vector<rawData>rawDataQueue;
	AtomicList<int> voteValue;
};