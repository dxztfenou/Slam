#include "ContinuousRegistration.h"

using namespace std;

int parallelCoreNumForRegistration = -1;
void set_parallel_core_num_for_registration(int num)
{
	parallelCoreNumForRegistration = num;
}