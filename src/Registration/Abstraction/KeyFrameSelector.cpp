#include "KeyFrameSelector.h"
#include <common/commonTool.h>
#include <common/baseType/BaseTriMesh.h>
#include <fstream>

#include "Abstraction/RegistrationHelper.h"
#include <common/baseType/BitFlagVec.h>

using namespace std;

#define UN_USED -9
#define NOISY_POINT -9999
#define KEY_FRAME -1

/// 评估分数，用于搜索下一个关键帧，分值高的优先
static float get_value(const KeyFrameSelector::ConnectionStatusData& t, float p1)
{
	float fCur = t.outCur;
	float fTotal = t.total;
	float v1 = fCur / fTotal;
	v1 = 1 - std::abs(v1 - p1);

	return v1 * v1;
}
/// 评估分数，用于搜索下一个关键帧，分值高的优先；这个api评估更严格，搜索关键帧可能无法覆盖所有点，之后采用上一个api
static float get_value(const KeyFrameSelector::ConnectionStatusData& t, float p1, float p2, bool bFirstRound)
{
	if (t.total - t.outLast < 3 || t.outLast == 0)
		return 0;
	if (t.outCur == t.outLast && !bFirstRound)
		return 0;

	float fLast = t.outLast;
	float fCur = t.outCur;
	float fTotal = t.total;
	float v1 = fLast / fTotal;
	v1 = 1 - std::abs(v1 - p1);

	if (bFirstRound)
		return v1 * v1;

	float v2 = fCur / fLast;
	v2 = 1 - std::abs(v2 - p2);

	return v1 * v2;
}

KeyFrameSelector::KeyFrameSelector()
	:pData(0)
{

}

int KeyFrameSelector::find_key_frame(const std::map<int, const SurfToPoint*>& surfs, std::set<int>& keyFrame, std::function<bool(int, int)> connectCheck)
{
	std::map<int, VectorRef<int>> _surfs;
	for (auto& t : surfs)
	{
		if (!t.second)
			continue;
		_surfs[t.first] = VectorRef<int>((std::vector<int>&)*t.second);
	}
	return find_key_frame(_surfs, keyFrame, connectCheck);
}
int KeyFrameSelector::find_key_frame(
	const std::map<int, VectorRef<int>>& surfs,
	std::set<int>& keyFrame,
	std::function<bool(int, int)> connectCheck)
{
	if (surfs.empty())
	{
		keyFrame.clear();
		return 0;
	}
	pData = &surfs;
	is_connect = connectCheck;
	_pointToSurf.clear();
	_dirty.clear();
	for (auto& s : surfs)
	{
		for (auto& p : s.second)
			_pointToSurf[p].push_back(s.first);
	}

	if (opt.percentage1 == 0.0 && opt.percentage2 == 0.0)
	{
		keyFrame.clear();
		for (auto& t : surfs)
			keyFrame.insert(t.first);
		return 0;
	}
	if (!_useInitKey)
		keyFrame.clear();
	else
	{
		if (keyFrame.size() > 0)
		{
			reset_flags();
			for (auto& key : keyFrame)
			{
				add_surface(key);
			}
			_dirty.clear();
		}
	}
	for (int i = 0; i < 3; i++)
	{
		std::set<int> next;
		int surfStart = surfs.begin()->first;//起点
		if (!keyFrame.empty())
		{
			surfStart = next_start_point();
		}
		if (0 != search_key_frame(keyFrame, next, surfStart))
			return -1;
		if (keyFrame.size() == next.size())
			break;
		keyFrame = next;
	}
	if (!_dirty.empty())
	{
		cout << "  Not all flag point is included.\n";
	}

	return 0;
}

int KeyFrameSelector::map_normal_to_key_frame(const std::set<int>& allKeyFrame, const std::vector<SurfToPoint>& surfToPoint, std::vector<std::vector<int>>& mapInfo, int minimumCorrPoint, std::function<bool(int, int)> connectCheck)
{
	mapInfo.clear();
	mapInfo.resize(surfToPoint.size());
	std::vector<int> keyMap(allKeyFrame.size(), -1);			//下标：surfId；值：如果非负，则表示对应的keyFrame Id
	int psz = -1;
	for (auto& s : surfToPoint)
		for (auto& v : s)
			psz = std::max(psz, v);
	++psz;
	std::vector<std::vector<int>> relation(psz, std::vector<int>());//虚拟点到面的映射
	int index = 0;
	for (auto& keyFrame : allKeyFrame)
	{
		for (auto& vIndex : surfToPoint[keyFrame])
			relation[vIndex].push_back(index);
		keyMap[index] = keyFrame;
		++index;
	}
	std::vector<pair<int, int>> buffer(allKeyFrame.size(), pair<int, int>(0, 0));
	for (int sIndex = 0; sIndex < surfToPoint.size(); ++sIndex)
	{
		if (allKeyFrame.find(sIndex) != allKeyFrame.end())
			continue;
		//非关键帧
		std::set<int> visited;
		for (int round = 0; round < 10; ++round)
		{
			for (int i = 0; i < buffer.size(); ++i)
			{
				buffer[i].first = 0;
				buffer[i].second = i;
			}
			for (auto vIndex : surfToPoint[sIndex])
			{
				if (visited.find(vIndex) != visited.end())
					continue;
				for (auto keyIndex : relation[vIndex])
					++buffer[keyIndex].first;
			}
			std::sort(buffer.begin(), buffer.end(), [](const pair<int, int>& p1, const pair<int, int>& p2)
			{
				return p1.first > p2.first;
			});
			std::vector<int> linkKeyFrames;
			for (auto& p : buffer)
			{
				if (p.first < minimumCorrPoint)
					break;
				if (!connectCheck(sIndex, keyMap[p.second]))
					continue;
				linkKeyFrames.push_back(keyMap[p.second]);
				if (round == 0 && linkKeyFrames.size() < 4)
					continue;//至少3帧对应帧，提高稳定性
				break;
			}
			if (linkKeyFrames.empty())
				break;
			for (auto& linkKeyFrame: linkKeyFrames)
				for (auto& v : surfToPoint[linkKeyFrame])
					visited.insert(v);
			for (auto& linkKeyFrame : linkKeyFrames)
				mapInfo[sIndex].push_back(linkKeyFrame);
		}
	}

	return 0;
}

int KeyFrameSelector::next_start_point()
{
	auto& vecKeyFrame = _keyFrames;
	int minIndex = -1, minValue = -1, minValueNum = -1;
	for (int i = vecKeyFrame.size() - 1; i >= 0; --i)
	{
		//下一个起始位置，value优先考虑，要小。valueNum的数量多者优先
		int index = vecKeyFrame[i], value = -1, valueNum = -1;
		if (pData->find(vecKeyFrame[i]) == pData->end())
		{
			FLOG_INFO("keyframe not found! %i", vecKeyFrame[i]);
			continue;
		}
		else
		{
			for (auto& vIndex : pData->at(vecKeyFrame[i]))
			{
				auto& flag = _pointFlag[vIndex];
				if (flag < 0)
					continue;
				if (flag == 0)
					throw - 1;
				if (value < 0 || value > flag)
				{
					value = flag;
					valueNum = 1;
					continue;
				}
				if (value < flag)
					continue;
				++valueNum;
			}
		}
		if (minIndex < 0 || minValue > value)
		{
			minIndex = index; minValue = value; minValueNum = valueNum;
			continue;
		}
		if (minValue < value)
			continue;
		if (minValueNum >= valueNum)
			continue;
		minIndex = index; minValue = value; minValueNum = valueNum;
	}
	return minIndex;
}

int KeyFrameSelector::search_key_frame(const std::set<int>& old, std::set<int>& out, int startSurf)
{
	reset_flags();
	add_surface(startSurf);

	//双层搜索，匹配较为严格，可能遗漏某些点(dirty)
	while (true)
	{
		std::vector<int> surfFlagLast(_surfFlag);
		bool next = find_next(old, surfFlagLast);
		if (!next)
			break;
	}
	//将上一次的关键帧加进来
	std::vector<int> tmp;
	for (auto& surfId : old)
		if (_surfFlag[surfId] != KEY_FRAME)
		{
			add_surface(surfId);
			_keyFrames.pop_back();
			tmp.push_back(surfId);
		}
	if (!tmp.empty())
	{
		for (auto& i : _keyFrames)
			tmp.push_back(i);
		_keyFrames = tmp;
	}
	//去掉所有dirty(因第一次双层搜索遗漏点导致，偶现)
	while (true)
	{
		std::vector<int> surfFlagLast;
		bool next = find_next(old, surfFlagLast);
		if (!next)
			break;
	}
	//获取结果
	out = old;
	for (auto& keyFrame : _keyFrames)
		out.insert(keyFrame);
	return 0;
}

/// 重置标志信息
void KeyFrameSelector::reset_flags()
{
	if (pData->empty())
		_surfFlagRaw.clear();
	else
		_surfFlagRaw.assign((--pData->end())->first + 1, UN_USED);
	_pointFlag.assign((--_pointToSurf.end())->first + 1, UN_USED);
	for (auto& pairData : _pointToSurf)	//vIndex = virtual index
	{
		auto& vIndex = pairData.first;
		_pointFlag[vIndex] = pairData.second.size() > 1 ? 0 : NOISY_POINT;
		if (_pointFlag[vIndex] == NOISY_POINT)
			continue;
		for (auto& surfId : pairData.second)
		{
			if (_surfFlagRaw[surfId] == UN_USED)
				_surfFlagRaw[surfId] = 1;
			else
				++_surfFlagRaw[surfId];
		}
	}
	_surfFlag = _surfFlagRaw;
	_keyFrames.clear();
}
/// 添加一个关键帧
void KeyFrameSelector::add_surface(int _surfId)
{
	if (pData->find(_surfId) == pData->end())
	{
		FLOG_ERR("keyframe not found! %i", _surfId);
	}
	else
	{
		for (auto& vIndex : pData->at(_surfId))
		{
			for (auto& surfId : _pointToSurf[vIndex])
			{
				if (_pointFlag[vIndex] > 0)
					continue;
				--_surfFlag[surfId];
				if (_surfFlag[surfId] <= 0)
					_dirty.erase(surfId);
				else
					_dirty.insert(surfId);
			}
			if (_pointFlag[vIndex] >= 0)
				++_pointFlag[vIndex];
		}
	}
	_surfFlag[_surfId] = KEY_FRAME;
	_keyFrames.push_back(_surfId);
}

bool KeyFrameSelector::find_next(const std::set<int>& lastKeyFrames, const std::vector<int>& surfFlagLast)
{
	bool bFirstRound = true;//如果这是第2+轮，那么第一帧的评估要特殊处理
	while (true)
	{
		ConnectionStatusData choose;
		bool bFound = false;
		for (auto& surfId : _dirty)
		{
			if (pData->find(surfId) == pData->end())
			{
				FLOG_ERR("keyframe not found! %i", surfId);
				continue;
			}
			ConnectionStatusData t;
			t.id = surfId;
			if (surfFlagLast.size() > 0)
				t.outLast = surfFlagLast[surfId];
			else
				t.outLast = 0;//没必要，仅仅是规避Coverity检测...
			t.outCur = _surfFlag[surfId];
			t.total = _surfFlagRaw[surfId];
			if(opt.fore3Points)
			{
				if (t.total - t.outCur < 3)
					continue;//保证与当前集合至少有三个对应点
			}
			//初始分数
			if (surfFlagLast.size() > 0)
			{
				//双层搜索
				t.value = get_value(t, opt.percentage1, opt.percentage2, bFirstRound);
				if (t.value < 0.1f)
					continue;
				if(opt.percentageCheck)
				{
					if ((float)t.outLast / t.total < opt.checkThre1)
						continue;
					if ((float)t.outCur / t.total < opt.checkThre2)
						continue;
				}
			}
			else
			{
				//去dirty
				t.value = get_value(t, opt.percentage1);
				if (opt.percentageCheck)
				{
					if ((float)t.outLast / t.total < 0.01)
						continue;
				}
			}
			bool bKeyFrame = lastKeyFrames.find(surfId) != lastKeyFrames.end();
			if (pPreferFlag && pPreferFlag->flag(surfId))
				bKeyFrame = true;
			if (bKeyFrame)
				t.value += 0.2f;	//第2+轮搜索，keyFrame增加权重（keyFrame优先）
			//完全可以注释，目的仅仅是提前收敛
			if (!has_neighbor(surfId))
			{
				continue;
			}
			if (t.value > 1.0f)
			{
				bFound = true;
				choose = t;
				break;
			}
			if (!bFound)
			{
				bFound = true;
				choose = t;
			}
			else
			{
				if (t.value > choose.value || t.value == choose.value && t.total > choose.total)
				{
					choose = t;
				}
			}
		}
		if (!bFound)
			break;

		add_surface(choose.id);
		bFirstRound = false;
	}
	return !bFirstRound;
}
/// 在关键帧中，是否有与surfId connect的帧
bool KeyFrameSelector::has_neighbor(int surfId)
{
	for (auto& keyFrame : _keyFrames)
	{
		if (keyFrame == surfId)
			continue;
		if (is_connect(surfId, keyFrame))
			return true;
	}
	return false;
}

std::vector<std::vector<int>> KeyFrameSelector::group(const std::vector<std::vector<int>>& mapInfo)
{
	std::map<int, std::vector<int>> groups;
	std::vector<int> buf;
	int maxV = 0;
	for (auto& info : mapInfo)
		for (auto& p : info)
			maxV = std::max(maxV, p);
	buf.assign(maxV + 1, -1);
	int gsz = 0;
	for (auto& labels : mapInfo)
	{
		if (labels.empty())
			continue;
		set<int> intersections;
		for (auto& label : labels)
			if (buf[label] >= 0)
			{
				intersections.insert(buf[label]);
			}
		if (intersections.empty())
		{
			int tmp = gsz++;
			for (auto& label : labels)
				buf[label] = tmp;
			continue;
		}
		for (auto& label : labels)
			buf[label] = *intersections.begin();
		if (intersections.size() == 1)
			continue;
		for (auto& t : buf)
		{
			if (intersections.find(t) == intersections.end())
				continue;
			t = *intersections.begin();
		}
	}
	for (auto& labels : mapInfo)
	{
		if (labels.empty())
			continue;
		int sid = &labels - &mapInfo.front();
		groups[buf[labels[0]]].push_back(sid);
	}
	std::vector<std::vector<int>> ret;
	for (auto& group : groups)
	{
		ret.push_back(group.second);
	}
	return ret;
}

static int connection_num(const std::vector<int>* p1, const std::vector<int>* p2)
{
	if (p1->size() <= 0 || p2->size() <= 0)
		return 0;
	int n = 0;
	auto iter1 = p1->begin();
	auto iter2 = p2->begin();
	while (true)
	{
		if (*iter1 == *iter2)
		{
			++n;
			++iter1; ++iter2;
		}
		else if (*iter1 > *iter2)
		{
			++iter2;
		}
		else
		{
			++iter1;
		}
		if (iter1 == p1->end() || iter2 == p2->end())
			break;
	}
	return n;
}

static bool is_vec_connect(const std::vector<int>* p1, const std::vector<int>* p2, int num)
{
	if (p1->size() < num || p2->size() < num)
		return false;
	int n = 0;
	auto iter1 = p1->begin();
	auto iter2 = p2->begin();
	while (true)
	{
		if (*iter1 == *iter2)
		{
			++n;
			if (n >= num)
				return true;
			++iter1; ++iter2;
		}
		else if (*iter1 > *iter2)
		{
			++iter2;
		}
		else
		{
			++iter1;
		}
		if (iter1 == p1->end() || iter2 == p2->end())
			break;
	}
	return false;
}

int KeyFrameSelectorWithInitval::find_key_frame(
	const std::map<int, const SurfToPoint*>& surfs, 
	std::set<int>& keyFrameIds, 
	std::function<bool(int, int)> connectCheck,
	std::function<bool(int, int)> isNearby)
{
	if (surfs.empty())
		return -1;
	std::map<int, VectorRef<int>> _surfs;
	for (auto& t : surfs)
	{
		if (!t.second)
			continue;
		_surfs[t.first] = VectorRef<int>((std::vector<int>&)*t.second);
	}

	pData = &_surfs;
	is_connect = connectCheck;
	_pointToSurf.clear();
	for (auto& s : surfs)
	{
		for (auto& p : *s.second)
			_pointToSurf[p].push_back(s.first);
	}
	
	_dirty.clear();
	reset_flags();
	if (keyFrameIds.empty())
		add_surface(surfs.begin()->first);
	else
		for (auto& s : keyFrameIds)
			add_surface(s);

	std::set<int> old;
	//双层搜索，匹配较为严格，可能遗漏某些点(dirty)
	while (true)
	{
		std::vector<int> surfFlagLast(_surfFlag);
		bool next = find_next(old, surfFlagLast);
		if (!next)
			break;
	}
	//去掉所有dirty(因第一次双层搜索遗漏点导致，偶现)
	while (true)
	{
		std::vector<int> surfFlagLast;
		bool next = find_next(old, surfFlagLast);
		if (!next)
			break;
	}

	//for (int i = 0; i < 2; i++)
	//{
	//	set<int> next;
	//	int surfStart = surfs.begin()->first;//起点
	//	surfStart = next_start_point();
	//	if (0 != search_key_frame(keyFrameIds, next, surfStart))
	//		return -1;
	//	if (keyFrameIds.size() == next.size())
	//		break;
	//	keyFrameIds = next;
	//}
	//if (!_dirty.empty())
	//{
	//	//cout << "  Not all flag point is included.\n";
	//}
	//return 0;

	//维持稳定的帧
	Eigen::Matrix<int, Eigen::Dynamic, Eigen::Dynamic> connectionFlag;
	//connect
	connectionFlag.resize(_keyFrames.size(), _keyFrames.size());
	connectionFlag.setConstant(0);
	for (int i = 0; i < _keyFrames.size(); ++i)
		for (int j = i + 1; j < _keyFrames.size(); ++j)
		{
			connectionFlag(i, j) = connectionFlag(j, i) = is_vec_connect(surfs.at(_keyFrames[i]), surfs.at(_keyFrames[j]), 4) ? 1: -9;
		}
	auto t0 = connectionFlag;
	auto ti = t0;

	std::fstream fs;
	bool dump = false;
	if (dump)
	{
		fs.open("D:/1.txt", ios_base::out);
		fs << t0 << endl << endl;
	}
	for (int i = 0; i < 5; ++i)
	{
		auto tLast = ti;
		for (int row = 0; row < t0.rows(); ++row)
		{
			for (int col = 0; col < t0.cols(); ++col)
			{
				if (row == col)
					continue;
				if (tLast(row, col) > 0)
					continue;
				auto r1 = row;
				auto r2 = col;
				bool found = false;
				for (int cr = 0; cr < t0.cols(); ++cr)
				{
					if (tLast(r1, cr) > 0 && t0(r2, cr) > 0)
					{
						found = true;
						break;
					}
				}
				if (!found)
					continue;
				ti(row, col) = i + 2;
			}
		}
		if (dump)
		{
			fs << ti << endl << endl;
		}
	}
	fs.close();
	for (auto& t : _keyFrames)
		keyFrameIds.insert(t);
	std::set<int> normalFrames;
	for (auto& t : surfs)
	{
		if (keyFrameIds.find(t.first) != keyFrameIds.end())
			continue;
		normalFrames.insert(t.first);
	}
	std::set<int> extraKeyFrame;
	for (int row = 0; row < t0.rows(); ++row)
	{
		for (int col = 0; col < t0.cols(); ++col)
		{
			if (ti(row, col) >= 0)
				continue;
			auto t1 = _keyFrames[row];
			auto t2 = _keyFrames[col];
			if (!isNearby(t1, t2))
				continue;
			bool found = false;
			for (auto& t : extraKeyFrame)
			{
				if (!isNearby(t1, t) || !isNearby(t2, t))
					continue;
				auto b1 = is_vec_connect(surfs.at(_keyFrames[row]), surfs.at(t), 4);
				auto b2 = is_vec_connect(surfs.at(_keyFrames[col]), surfs.at(t), 4);
				if (b1 && b2)
				{
					found = true;
					break;
				}
			}
			if (found)
				continue;
			int maxNum = 0;
			int maxId = -1;
			for (auto& t : normalFrames)
			{
				if (!isNearby(t, t1) || !isNearby(t, t2))
					continue;
				auto n1 = connection_num(surfs.at(_keyFrames[row]), surfs.at(t));
				auto n2 = connection_num(surfs.at(_keyFrames[col]), surfs.at(t));
				auto minNum = std::min(n1, n2);
				if (minNum < 4)
					continue;
				if (minNum <= maxNum)
					continue;
				maxId = t;
				maxNum = minNum;
			}
			if (maxId < 0)
				continue;
			extraKeyFrame.insert(maxId);
			normalFrames.erase(maxId);
		}
	}
	for (auto& t : extraKeyFrame)
		keyFrameIds.insert(t);
	
	return 0;
}

int KeyFrameSelectorWithInitval::map_normal_to_key_frame(const std::set<int>& allKeyFrame, const std::map<int, const SurfToPoint*> &surfToPoint, std::map<int, std::vector<int>>& mapInfo, int minimumCorrPoint, std::function<bool(int, int)> connectCheck)
{
	mapInfo.clear();
	std::vector<int> keyMap(allKeyFrame.size(), -1);			//下标：surfId；值：如果非负，则表示对应的keyFrame Id
	int psz = -1;
	for (auto& s : surfToPoint)
		for (auto& v : *s.second)
			psz = std::max(psz, v);
	++psz;
	std::vector<std::vector<int>> relation(psz, std::vector<int>());//虚拟点到面的映射
	int index = 0;
	for (auto& keyFrame : allKeyFrame)
	{
		for (auto& vIndex : *surfToPoint.at(keyFrame))
			relation[vIndex].push_back(index);
		keyMap[index] = keyFrame;
		++index;
	}
	std::vector<pair<int, int>> buffer(allKeyFrame.size(), pair<int, int>(0, 0));
	for (auto& pp : surfToPoint)
	{
		auto& sIndex = pp.first;
		if (allKeyFrame.find(sIndex) != allKeyFrame.end())
			continue;
		//非关键帧
		set<int> visited;
		for (int round = 0; round < 10; ++round)
		{
			for (int i = 0; i < buffer.size(); ++i)
			{
				buffer[i].first = 0;
				buffer[i].second = i;
			}
			for (auto vIndex : *surfToPoint.at(sIndex))
			{
				if (visited.find(vIndex) != visited.end())
					continue;
				for (auto keyIndex : relation[vIndex])
					++buffer[keyIndex].first;
			}
			std::sort(buffer.begin(), buffer.end(), [](const pair<int, int>& p1, const pair<int, int>& p2)
			{
				return p1.first > p2.first;
			});
			std::vector<int> linkKeyFrames;
			for (auto& p : buffer)
			{
				if (p.first <= minimumCorrPoint)
					break;
				if (!connectCheck(sIndex, keyMap[p.second]))
					continue;
				linkKeyFrames.push_back(keyMap[p.second]);
				if (round == 0 && linkKeyFrames.size() < 2)
					continue;//至少2帧对应帧，提高稳定性
				break;
			}
			if (linkKeyFrames.empty())
				break;
			for (auto& linkKeyFrame : linkKeyFrames)
				for (auto& v : *surfToPoint.at(linkKeyFrame))
					visited.insert(v);
			for (auto& linkKeyFrame : linkKeyFrames)
				mapInfo[sIndex].push_back(linkKeyFrame);
		}
	}

	return 0;
}