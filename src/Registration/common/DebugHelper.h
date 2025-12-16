/**
	辅助调试用，发布时这些代码不使用
*/
#ifndef ALGORITHM_DEBUGHELPER_H
#define ALGORITHM_DEBUGHELPER_H

#include "GlobalRegistPar.h"
#include <string>
#include <map>
#include <mutex>
#include <set>
#include <RigidMatrix.h>
#include <RangeImage.h>
#include <Viewer.h>
#define DEBUG_PATH_FOR_REGISTRATION "REGISTRATION_DEBUG_PATH"

class Cloud;
class RangeImage;
// 调试值传递
class DebugHelper
{
public:
	DebugHelper();
	std::string get_property(std::string) const;
	bool get_property_b(std::string) const;
	int get_property_i(std::string) const;
	double get_property_d(std::string) const;
	void set_property(std::string, std::string);
	std::map<std::string, std::string>& all_propertys();
	static std::map<std::string, std::string> default_propertys();

private:
	std::map<std::string, std::string> m_propertys;
	mutable std::mutex mtx;
};
extern DebugHelper regDebug;

std::string debug_path();

double rangeimage_compare(
	const RangeImage& v1, const RangeImage& v2, std::shared_ptr<void>& cache, double thre
);

#endif 
