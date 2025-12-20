#include "CommonStructure.h"
#include <iostream>
#include <fstream>
#include <Traits.h>

using namespace std;
	namespace RegContinuousS
	{

		void UpdateCheck::add_frame(Eigen::Vector3d center, double w)
		{
			ws.push_back(w);
			centers.push_back(center);
			lastRts.push_back(RigidMatrix());
			currentRts.push_back(RigidMatrix());
		}

		void UpdateCheck::update_rt(const std::vector<RigidMatrix>& rts)
		{
			if (rts.size() < currentRts.size())
			{
				cout<<"need update_rt\n";
				return;
			}
			for (int i = 0; i < currentRts.size(); ++i)
			{
				currentRts[i] = rts[i];
			}
			++counter;
		}

		bool UpdateCheck::need_update(std::string& comment)
		{
			bool needUpdate = false;
			if (counter > 1000)
			{
				needUpdate = true;
			}
			else
			{
				//根据两个rt看是否需要更新
				double maxDis = 0;
				int maxIdx = 0;
				for (int i = 0; i < currentRts.size(); ++i)
				{
					double dis;
					if (i < lastRts.size())
						dis = (currentRts[i] * centers[i] - lastRts[i] * centers[i]).squaredNorm();
					else
						dis = (currentRts[i] * centers[i] - RigidMatrix() * centers[i]).squaredNorm();
					if (ws[i] == 0)
						dis = 0;
					if (dis >= maxDis)
						maxIdx = i;
					maxDis = std::max(dis, maxDis);
				}
				maxDis = std::sqrt(maxDis);
				//cout << "maxDis: " << maxDis << std::endl;
				needUpdate = false;
				if (maxDis > disThre)
				{
					needUpdate = true;
					comment = "total: " + std::to_string(currentRts.size())
						+ "\t maxId: " + std::to_string(maxIdx) + "\t dis: " + std::to_string(maxDis) + "\n";
				}
			}
			if (!needUpdate)
				return false;
			reset();
			return true;
		}

		void UpdateCheck::reset()
		{
			lastRts = currentRts;
			counter = 0;
		}

		void UpdateConsole::add_round_result(unsigned char roundV, int addNum, int difNum)
		{
			std::lock_guard<std::mutex> locker(mtx);
			curNum += addNum;//全局选关键帧撒点的数量
			lastCommet = "";
			if (roundV <= 0)
			{
				needUpdate = false;
				lastCommet = "no update";
			}
			else
			{
				auto tmp = curNum - lastNum;
				auto tmp2 = std::max(curNum * 0.1, 100.0);
				if ((double)tmp < tmp2)
				{
					needUpdate = false;
					lastCommet = "small update blocked " + std::to_string(curNum) + "/" + std::to_string(lastNum);
				}
				else
				{
					lastCommet = "small update " + std::to_string(curNum) + "/" + std::to_string(lastNum);
					needUpdate = true;
				}
			}
			int i1 = counter / maxThre;
			counter += difNum;
			int i2 = counter / maxThre;
			if (i1 != i2)
			{
				lastCommet += "\t maxThre reached";
				needUpdate = true;
			}
		}

		void UpdateConsole::force_update()
		{
			std::lock_guard<std::mutex> locker(mtx);
			lastCommet = "fored update";
			counter = std::max(thre + 1, counter + 1);
			needUpdate = true;
			return;
		}

		bool UpdateConsole::need_update(std::string& comment)
		{
			std::lock_guard<std::mutex> locker(mtx);
			comment = "current: " + std::to_string(counter) + " \t thre" + std::to_string(thre) + "\t needupdate: " + std::to_string(needUpdate);
			comment += "\t" + lastCommet;
			if (counter < thre)
			{
				needUpdate = false;
				return false;
			}
			return needUpdate;
		}

		void UpdateConsole::updated()
		{
			mtx.lock();
			counter = 0;
			lastNum = curNum;
			mtx.unlock();
		}
	}
