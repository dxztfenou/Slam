#include "DumpDataStructure.h"
#include "../../Abstraction/InterFaces/ICloud.h"
#include <fstream>
#include <Abstraction/InterFaces/IGrouper.h>
#include <Abstraction/InterFaces/IRunningPairs.h>

using namespace RegistrationTest;
using namespace std;
#define HEADFILE "/CorrPointScnenes.txt"

static inline float& g(float* data, int row, int col)
{
	return data[row * 3 + col];
}

//只作内部调试使用(因此对效率无要求)。用来输出点云、stl数据
class RegDumpInternal : public ICloud
{
public:
	virtual ~RegDumpInternal(){}
	/**	@brief			获取原始点云数据
	*	@param[in]		frameId				帧号
	*	@param[out]		buf					数据输出，3个float一组表示一个点，如果needNormal为true，则按照p1-n1-p2-n2-p3-n3...-pm-nm排列
	*   @oaram[in]		needNormal			是否含有法向
	*	@return			int
	*/
	virtual int get_cloud(int frameId, std::vector<float>& buf, bool needNormal, bool needColor)
	{
		if (needColor)
			return -1;
		if (needNormal != _has)
			return -1;
		if (frameId < 0 || frameId >= _datas.size())
			return -1;
		buf = _datas[frameId];
		return 0;
	}

	virtual int get_mesh(int frameId, std::vector<float>& buf, bool needNormal)
	{
		return -1;
	}

	virtual int cloud_sz()
	{
		return _datas.size();
	}
	bool has_normal() override{ return _has; }
	bool has_color() override{ return false; }

	std::vector<std::vector<float>> _datas;
	bool _has;
};

void Scnene::set_property(std::string name, std::string prop)
{
	_property[name] = prop;
}

void Scnene::set_rts_init(const std::vector<float>& init)
{
	_rtsInit = init;
}

void Scnene::set_rts_delta(const std::vector<float>& delta)
{
	_rtsDelta = delta;
}

void Scnene::set_folder(std::string folder)
{
	_folder = folder;
}
std::vector<CorrPoints>& Scnene::get_corrpoints()
{
	return _corrPoints;
}


void Scnene::set_groupinfo(const std::vector<std::vector<int>>& groupInfo)
{
	_groupInfo = groupInfo;
}

void Scnene::set_cloud(ICloud* parser)
{
	_cloud = parser;
}

void Scnene::set_cloud(const std::vector<std::vector<float>>& cloud, bool has)
{
	if (!_internal)
		_internal = std::shared_ptr<ICloud>(new RegDumpInternal());
	auto& v = *dynamic_cast<RegDumpInternal*>(_internal.get());
	v._datas = cloud;
	v._has = has;
	_cloud = _internal.get();
}

void Scnene::set_id(int id)
{
	_id = id;
}

int Scnene::write_cloud()
{
	auto sz = _cloud->cloud_sz();
	std::vector<int> frames;
	for (int i = 0; i < sz; ++i)
		frames.push_back(i);
	return write_cloud(frames);
}

int Scnene::write_cloud(const std::vector<int>& frames)
{
	if (!_cloud || _folder.empty())
		return -1;
	uint32_t sz = _cloud->cloud_sz();
	if (sz == 0)
		return -1;
	std::vector<bool> fflag(sz, 0);
	for (auto& t : frames)
		fflag[t] = true;

	bool normal = _cloud->has_normal();
	bool color = _cloud->has_color();

	fstream fs;
	fs.open(_folder + HEADFILE, ios_base::out | ios_base::app);
	fs << "cloud.dat" << endl;
	fs.close();
	
	fs.open(_folder + "/cloud.dat", ios_base::out | ios_base::binary);
	if (!fs.is_open())
		return -1;
	std::vector<float> buf;
	std::vector<uint64_t> sizes;
	sizes.assign(sz, 0);
	uint32_t flag = normal ? 1 : 0;
	if (color) flag |= 2;
	fs.write((char*)&sz, sizeof(uint32_t));
	fs.write((char*)&flag, sizeof(uint32_t));
	fs.write((char*)&sizes.front(), sizes.size() * sizeof(uint64_t));
	for (int i = 0; i < sz; ++i)
	{
		auto ret = _cloud->get_cloud(i, buf, normal, color);
		if (ret != 0)
		{
			buf.clear();
		}
		if (!fflag[i])
			buf.clear();
		sizes[i] = buf.size() * sizeof(float);

		if (buf.size() > 0)
			fs.write((char*)&buf[0], buf.size() * sizeof(float));
	}
	fs.seekg(2 * sizeof(uint32_t));
	//rewrite sizes
	fs.write((char*)&sizes.front(), sizes.size() * sizeof(uint64_t));

	fs.close();
	return 0;
}

int Scnene::write_stl(bool normal)
{
	if (!_cloud || _folder.empty())
		return -1;
	uint32_t sz = _cloud->cloud_sz();
	if (sz == 0)
		return -1;

	fstream fs;

	fs.open(_folder + HEADFILE, ios_base::out | ios_base::app);
	fs << "mesh.dat" << endl;
	fs.close();

	fs.open(_folder + "/mesh.dat", ios_base::out | ios_base::binary);
	if (!fs.is_open())
		return -1;

	std::vector<float> buf;
	std::vector<uint64_t> sizes;
	sizes.assign(sz, 0);
	uint32_t flag = normal ? 1 : 0;
	fs.write((char*)&sz, sizeof(uint32_t));
	fs.write((char*)&flag, sizeof(uint32_t));
	fs.write((char*)&sizes.front(), sizes.size() * sizeof(uint64_t));
	for (int i = 0; i < sz; ++i)
	{
		auto ret = _cloud->get_mesh(i, buf, normal);
		if (ret != 0)
		{
			buf.clear();
		}
		sizes[i] = buf.size() * sizeof(float);
		if (buf.size() > 0)
			fs.write((char*)&buf[0], buf.size() * sizeof(float));
	}
	fs.seekg(2 * sizeof(uint32_t));
	//rewrite sizes
	fs.write((char*)&sizes.front(), sizes.size() * sizeof(uint64_t));

	fs.close();
	return 0;
}

const std::vector<float>& Scnene::init_mat()
{
	return _rtsInit;
}

const std::vector<float>& Scnene::delta_mat()
{
	return _rtsDelta;
}

int Scnene::write_corrpoint()
{
	if (_folder.empty())
		return -1;
	if (_rtsInit.size() % 12 != 0 || _rtsInit.empty())
		return -2;
	if (_rtsInit.size() != _rtsDelta.size())
		return -2;

	fstream fs;

	fs.open(_folder + HEADFILE, ios_base::out | ios_base::app);
	fs << to_string(_id) + ".scene" << endl;
	fs.close();

	fs.open(_folder + "/" + to_string(_id) + ".scene", ios_base::out | ios_base::binary);
	if (!fs.is_open())
		return -1;
	string version = "v1.0";
	auto write_int = [&](uint64_t k)
	{
		fs.write((char*)&k, sizeof(uint64_t));
	};
	auto write_string = [&](const std::string& str)
	{
		uint64_t sz = str.length() + 1;
		fs.write((char*)&sz, sizeof(uint64_t));
		fs.write(str.c_str(), sz);
	};
	auto write_data = [&](void* pData, uint64_t sz)
	{
		fs.write((char*)pData, sz);
	}; 
	write_string(version);
	write_int(_id);

	write_int(_property.size());
	for (auto& _prop : _property)
		write_string(_prop.first),
		write_string(_prop.second);

	write_int(_groupInfo.size());
	for (auto& g : _groupInfo)
		write_int(g.size()),
		write_data(&g.front(), g.size() * sizeof(int));

	write_int(_rtsInit.size());
	write_data(&_rtsInit[0], _rtsInit.size() * sizeof(float));
	//auto tmp = _rtsDelta;
	//tmp.assign(tmp.size(), 0.0f);
	//for (int idx = 0; idx < tmp.size(); idx += 12)
	//{
	//	auto r1 = &_rtsInit[idx];
	//	auto r2 = &_rtsDelta[idx];
	//	auto r = &tmp[idx];
	//	auto t1 = &_rtsInit[idx + 9];
	//	auto t2 = &_rtsDelta[idx + 9];
	//	auto t = &tmp[idx + 9];
	//	for (int row = 0; row < 3; ++row)
	//	{
	//		for (int col = 0; col < 3; ++col)
	//		{
	//			for (int v = 0; v < 3; ++v)
	//				g(r, row, col) += g(r2, row, v) * g(r1, v, col);
	//		}
	//	}
	//	for (int row = 0; row < 3; ++row)
	//	{
	//		t[row] = t2[row];
	//		for (int v = 0; v < 3; ++v)
	//		{
	//			t[row] += g(r2, row, v) * t1[v];
	//		}
	//	}
	//}
	write_int(_rtsDelta.size());
	write_data(&_rtsDelta[0], _rtsDelta.size() * sizeof(float));

	write_int(_corrPoints.size());
	for (auto& _corr : _corrPoints)
	{
		write_int(_corr.srcImageId);
		write_int(_corr.dstImageId);

		write_int(_corr.property.size());
		for (auto& _prop : _corr.property)
			write_string(_prop.first),
			write_string(_prop.second);
		write_int(_corr.points.size());
		if (_corr.points.size() <= 0)
			continue;
		write_data((void*)&_corr.points.front(), _corr.points.size() * sizeof(CorrPoint));
	}

	fs.close();

	return 0;
}

void Scnene::reset_folder(std::string folder, bool keepCloud)
{
	fstream fs;
	fs.open(folder + HEADFILE, ios_base::out);
	if (keepCloud)
	{
		fs << "cloud.dat" << endl;
	}
	fs.close();
}
