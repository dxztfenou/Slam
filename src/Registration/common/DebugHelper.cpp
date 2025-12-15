#include "DebugHelper.h"
#include <common/test/globalCallBack.h>
#include <common/baseType/RigidMatrix.h>
#include <common/baseType/RangeImage.h>
#include <Registration/Viewer/viewer.h>

DebugHelper::DebugHelper()
{

}

void DebugHelper::set_property(std::string key, std::string str)
{
	mtx.lock();
	if (str.empty())
		m_propertys.erase(key);
	else
		m_propertys[key] = str;
	mtx.unlock();
}

std::map<std::string, std::string>& DebugHelper::all_propertys()
{
	return m_propertys;
}

std::map<std::string, std::string> DebugHelper::default_propertys()
{
	std::map<std::string, std::string> ret;

	ret["ElementBasedRegistration::Option::dump"]			= "enableDump(bool)";
	ret["ElementBasedRegistration::Option::dumpCorrPoint"] = "enableDumpCorrPoint(bool)";
	ret["ElementBasedRegistration::Option::dumpRefCorrPointOnly"] = "enableDumpRefCorrPointOnly(bool)";
	ret["ElementBasedRegistration::Option::dumpPath"]		= "dumpPath";
	
	ret["AxisRegistration::Option::dump"] = "dump(bool)";
	ret["AxisRegistration::Option::dumpPath"] = "dumpPath";
	
	ret["Force Extreme"] = "Force RegistrationPipelineImp use ExtremeOpt";
	ret["CutNeighbors::update::dump"] = "dump(bool)";
	ret["CutNeighbors::update::dumpPath"] = "dumpPath";
	ret["data not encryptoed"] = "data(bool)";

	ret["RegContinousWorker::registration"] = "dump(bool)";
	ret["RegContinousWorker::registration::dumpPath"] = "dumpPath";
	ret["RegContinousWorker::registration::dumpCorrPoint"] = "dumpPathCorrPoint(bool)";

	ret["sn3DRegistrationTest::Scene::WriteColor"] = "writeColor(bool), open at default";

	ret["FinderForRangeImage::DumpAIColor"] = "enable AI color, close at default";
	
	return ret;
}

std::string DebugHelper::get_property(std::string key) const
{
	std::string ret;
	mtx.lock();
	auto iter = m_propertys.find(key);
	if (iter != m_propertys.end())
		ret = iter->second;
	mtx.unlock();

	return ret;
}

bool DebugHelper::get_property_b(std::string key) const
{
	auto str = get_property(key);
	return str == std::string("true");
}

int DebugHelper::get_property_i(std::string key) const
{
	auto str = get_property(key);
	return atoi(str.c_str());
}

double DebugHelper::get_property_d(std::string key) const
{
	auto str = get_property(key);
	return atof(str.c_str());
}

	DebugHelper regDebug;

	std::string debug_path()
	{
		return regDebug.get_property(DEBUG_PATH_FOR_REGISTRATION);
	}
	double rangeimage_compare(
		const RangeImage& v1, const RangeImage& v2, std::shared_ptr<void>& _cache,
		double thre
	)
	{
		if (v1.get_is_encryption() || v2.get_is_encryption())
			return 0;
		typedef struct
		{
			Eigen::MatrixXi m1, m2;
		}Cache_t;
		if (!_cache)
			_cache.reset(new Cache_t);
		Cache_t& cache = *((Cache_t*)_cache.get());
		if (v1.get_width() != v2.get_width() || v1.get_height() != v2.get_height())
			return 0;
		if (!v1.is_enable_vNormal() || !v2.is_enable_vNormal())
			return 0;
		auto& m1 = cache.m1; auto& m2 = cache.m2;
		v1.create_vertices_index_map(m1);
		v2.create_vertices_index_map(m2);
		int t1 = 0, t2 = 0, crossN = 0, passN = 0;
		std::vector<double> errsP, errsW, errsN, errsD;
		auto bTest = Viewer::has_viewer_cb();
		for (int r = 0; r < m1.rows(); ++r)
		{
			for (int c = 0; c < m1.cols(); ++c)
			{
				auto a1 = m1(r, c);
				auto a2 = m2(r, c);
				if(a1 >= 0)
					++t1;
				if(a2 >= 0)
					++t2;
				if (a1 < 0 || a2 < 0)
					continue;
				++crossN;
				bool pass = true;
				auto p1 = v1.get_vCoords()[a1];
				auto p2 = v2.get_vCoords()[a2];
				auto n1 = v1.get_vNrvs()[a1];
				auto n2 = v2.get_vNrvs()[a2];
				auto dis2 = (p1 - p2).squaredNorm();
				if (bTest)
				{
					auto w1 = v1.get_ai_weight(a1);
					auto w2 = v2.get_ai_weight(a2);
					errsP.push_back(sqrt(dis2));
					errsD.push_back(std::abs(p1.z() - p2.z()));
					errsW.push_back(std::abs(w1 - w2));
					errsN.push_back((n1 - n2).norm());
				}
				if (dis2 > thre * thre)
					pass = false;
				if (!pass)
					continue;
				++passN;
			}
		}
		if (Viewer::has_viewer_cb())
		{
			static int jjj = 0;
			auto file = std::string("D:/tmp/2/") + std::to_string(jjj++) + ".png";
			Viewer::show_statics({ &errsP, &errsD, &errsW, &errsN }, { "errsP", "errsD", "errsW", "errsN" }, ""
				, false, file);
		}

		if (crossN < t1 / 2 || crossN < t1 / 2)
			return 0;
		if (passN < 200)
			return 0;
		return 1.0 * passN / crossN;
	}