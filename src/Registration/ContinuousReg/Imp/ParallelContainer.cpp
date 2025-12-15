#include "ParallelContainer.h"
#include <thread>
#include <globalDef.h>


	int testParallelContainer(int num)
	{
		ParallelContainer<long long> data;
		int pushed = 0;
		int poped = 0;
		std::thread t1([&]()
		{
			for (int i = 0; i < num; ++i)
			{
				long long id = i;
				data.push(&id);
				++pushed;
			}
		});
		char stoped = 0;
		std::thread t2([&]()
		{
			while (true)
			{
				auto v = data.pop();
				if (!v)
				{
					if (stoped)
						break;
					continue;
				}
				*v = poped++;
			}
		});
		t1.join();
		stoped = 1;
		t2.join();
		if (pushed != poped)
		{
			//LogInfo("test failed.\n");
			return -1;
		}
		//logInfo("test passed.\n");
		return 0;
	}
