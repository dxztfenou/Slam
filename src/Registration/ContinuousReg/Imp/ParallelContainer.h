#ifndef PARALLEL_NO_MUTES_CONTAINER_H
#define PARALLEL_NO_MUTES_CONTAINER_H

#include <array>
#include <memory>
#include <vector>
#include <mutex>

	template<typename T, int dim = 1000>
	class ParallelContainer
	{
	public:
		struct DataT
		{
			DataT()
			{
				for (auto& v : data)
					v = nullptr;
			}
			std::array<std::shared_ptr<T>, dim> data;
			DataT* next = nullptr;
		};
		struct FlagT
		{
			FlagT()
			{
				for (auto& v : flag)
					v = 0;
			}
			std::array<char, dim> flag;
			char nextF = 0;
			FlagT* next = nullptr;
		};
		ParallelContainer()
		{

		}
		~ParallelContainer()
		{
			std::lock_guard<std::mutex> locker(mtx);
			auto p1 = datas0.next;
			while (p1)
			{
				auto v = p1;
				p1 = v->next;
				delete v;
			}
			auto p2 = flags.next;
			while (p2)
			{
				auto v = p2;
				p2 = v->next;
				delete v;
			}
		}

		void push(const T* p = nullptr)
		{
			std::lock_guard<std::mutex> locker(mtx);
			auto& curD = *currentP;
			auto& curF = *currentFlags;
			T* newDataP = nullptr;
			if (p)
				newDataP = new T(*p);
			else
				newDataP = new T;
			std::shared_ptr<T> newData(newDataP);

			if (lastPos < dim)
			{
				curD.data[lastPos] = newData;
				curF.flag[lastPos] = 1;
				++lastPos;
			}
			else
			{
				//重新开缓存
				auto nextData = new DataT;
				curD.next = nextData;
				nextData->data[0] = newData;
				lastPos = 1;
				currentP = nextData;
				//更新flag
				auto newFlag = new FlagT;
				newFlag->flag[0] = 1;
				currentFlags = newFlag;
				curF.next = newFlag;
				curF.nextF = 1;
			}
			return;
		}
		void push(const std::vector<const T*>& ps)
		{
			std::lock_guard<std::mutex> locker(mtx);
			if (ps.empty())
				return;
			auto backupF = currentFlags;
			auto originPos = lastPos;
			auto tLastpos = lastPos;
			for (auto& p : ps)
			{
				auto idx = &p - &ps.front();
				auto& curD = *currentP;
				auto& curF = *currentFlags;
				T* newDataP = nullptr;
				if (p)
					newDataP = new T(*p);
				else
					newDataP = new T;
				std::shared_ptr<T> newData(newDataP);

				if (tLastpos < dim)
				{
					curD.data[tLastpos] = newData;
					if (idx != 0)
						curF.flag[tLastpos] = 1;
					++tLastpos;
				}
				else
				{
					//重新开缓存
					auto nextData = new DataT;
					curD.next = nextData;
					nextData->data[0] = newData;
					tLastpos = 1;
					currentP = nextData;
					//更新flag
					auto newFlag = new FlagT;
					newFlag->flag[0] = 1;
					currentFlags = newFlag;
					curF.next = newFlag;
					if (idx != 0)
						curF.nextF = 1;
				}
			}

			if (lastPos < dim)
			{
				backupF->flag[originPos] = 1;
			}
			else
			{
				backupF->nextF = 1;
			}
			lastPos = tLastpos;
			return;
		}
		std::shared_ptr<T> pop()
		{
			std::lock_guard<std::mutex> locker(mtx);
			auto& curD = *accessP;
			auto& curF = *accessFlags;
			if (accessPos < dim)
			{
				if (!curF.flag[accessPos])
					return nullptr;
				auto ret = curD.data[accessPos];
				curD.data[accessPos] = nullptr;
				++accessPos;
				return ret;
			}
			else
			{
				if (!curF.nextF)
					return nullptr;
				accessPos = 0;
				accessP = accessP->next;
				accessFlags = accessFlags->next;
				auto ret = accessP->data[accessPos];
				accessP->data[accessPos] = nullptr;
				++accessPos;
				return ret;
			}
			return nullptr;
		}

	private:
		DataT datas0;
		FlagT flags;

		DataT* currentP = &datas0;
		FlagT* currentFlags = &flags;
		int lastPos = 0;

		DataT* accessP = &datas0;
		FlagT* accessFlags = &flags;
		int accessPos = 0;
		std::mutex mtx;


	private:
		ParallelContainer(const ParallelContainer<T>& other);
	};
	int testParallelContainer(int num = 999999);

#endif
