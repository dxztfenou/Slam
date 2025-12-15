#ifndef COMMON_STRUCTURE_H
#define COMMON_STRUCTURE_H

#include <memory>
#include <stdint.h>
#include <Eigen/Core>
#include <baseType/RigidMatrix.h>
#include <mutex>

	class RangeImage;
	namespace RegContinuousS
	{
		struct DataCap
		{
			int correspondingId = -1;
			int correspondingKeyfameId = -1;
			int currentId = -1;
			bool bReplace = false;
			uint64_t intime = 0;
			bool washed = false;
			bool updated = false;
			std::shared_ptr<RangeImage> data;
		};

		struct DataCap2
		{
			DataCap2(){}
			DataCap2(const DataCap& t)
			{
				correspondingId = t.correspondingId;
				currentId = t.currentId;
				data = t.data.get();
			}
			int correspondingId = -1;
			int currentId = -1;
			const RangeImage* data = nullptr;
		};

		class UpdateCheck
		{
		public:
			void add_frame(Eigen::Vector3d center, double w);
			void update_rt(const std::vector<RigidMatrix>&);
			bool need_update(std::string& comment);
			void reset();
			void set_thre(double d){ disThre = d; }

		private:
			std::vector<Eigen::Vector3d> centers;
			std::vector<double> ws;
			std::vector<RigidMatrix> lastRts;
			std::vector<RigidMatrix> currentRts;
			int counter = 0;
			double disThre = 1.0;
		};
		struct KeyFrameFlag
		{
			bool isKeyframe = false;
			int correspondingKeyFrame = -1;
			RigidMatrix deltaRtFromKeyFrame;
		};

		class UpdateConsole
		{
		public:
			void add_round_result(unsigned char roundV, int addNum, int difNum);
			void force_update();
			bool need_update(std::string& comment);
			void set_thre(int t){ thre = t; }
			void set_max_thre(int t){ maxThre = t; }
			void updated();

		private:
			int counter = 0;
			int curNum = 0;
			int lastNum = 0;
			int thre = 100, maxThre = 500;
			bool needUpdate = false;
			std::string lastCommet;
			std::mutex mtx;
		};
	}


#endif
