#include "ContinousSelectKeyFrame.h"
#include <Cloud.h>
#include <RangeImage.h>
#include <nearestSearch.h>
#include <fstream>
#include <set>
#include "KeyFrameSelector.h"
#include <memory>      // 需要 std::shared_ptr
#include <functional>  // 需要 std::function

using namespace std;

	void ContinousSelectKeyframe::set_frame(int id, std::shared_ptr<RangeImage> data)
	{
		// 基础合法性检查
		if (id < 0)
			return;
		if (data && data->get_vCoords().size() < 20)
			data = nullptr;
		while (id >= m_datas.size())
			m_datas.push_back(Data(nullptr));
		if (m_datas[id].flag == Data::NORMAL_FRAME)
			return;
		if (!data && m_datas[id].data)
		{
			//删除数据
			auto& c = m_datas[id];
			c.flag = Data::NORMAL_FRAME;
			c.correspondingIds.clear();
			c.seeds.clear();
			c.map.resize(0, 0);
		}

		m_datas[id].data = data;
		auto& c = m_datas[id];
		if (c.data)
			c.data->create_vertices_index_map(c.map);
		int dim = 12;
		int num = 0;
		// 每隔 dim 像素采样一个 seed，保证全局均匀
		for (int i = dim / 2; i < c.map.rows(); i += dim)
		{
			bool lastAccepted = false;
			for (int j = dim / 2; j < c.map.cols(); j += dim)
			{
				if (c.map(i, j) < 0)
				{
					lastAccepted = false;
					continue;
				}
				// 将局部顶点变换到世界系后作为候选 seed
				Eigen::Vector3f p = c.data->get_rigidMatrix() * c.data->get_vCoords()[c.map(i, j)];
				// 源码级过滤：只保留 Z 值在阈值以上的点
				if (p[2] < m_minSeedZThre)
				{
					lastAccepted = false;
					continue;
				}
				c.seeds.push_back(p);
				if (lastAccepted)
				{
					Eigen::Vector3d tmp = (c.seeds.back() - c.seeds[c.seeds.size() - 2]).cast<double>();
					tmp = c.data->get_rigidMatrix().get_rotation().inverse() * tmp;
					tmp[2] = 0;
					c.meanDis += tmp.norm();
					++num;
				}
				lastAccepted = true;
			}
		}
		if (num == 0)
			c.meanDis = 1.0;
		else
			c.meanDis /= (float)num;
		// 计算几何中心，后续用于近似 bounding sphere
		c.center.setZero();
		for (auto& t : c.data->get_vCoords())
			c.center += t;
		c.center /= (float)c.data->get_vCoords().size();
		c.radius = 0;
		for (auto& t : c.data->get_vCoords())
		{
			auto r2 = (t - c.center).squaredNorm();
			c.radius = std::max(c.radius, r2);
		}
		c.radius = sqrtf(c.radius);
		c.center = c.data->get_rigidMatrix() * c.center;
	}

	void ContinousSelectKeyframe::set_frame(int id, std::shared_ptr<RangeImage> data, Eigen::MatrixXi map, Eigen::Vector3d center, double radius)
	{
		auto log = [&](std::string str)
		{
			//auto& c = m_datas[id];
			//int rows = c.map.rows();
			//int cols = c.map.cols();
			//if (rows <= 0 || cols <= 0 || rows >= 9999 || cols >= 9999)
			//{
			//	str = "map is not valid: " + to_string(cols) + "x" + to_string(rows) + "\n"
			//		+ str;
			//}
			//str += "\n";
			//std::cout << str;
			//fstream fs;
			//fs.open("./zbttest.txt", ios_base::out | ios_base::app);
			//fs << str;
			//fs.close();
		};
		if (id < 0)
			return;
		if (id > 99999)
			log("id is to big: " + to_string(id));
		if (data && data->get_vCoords().size() < 20)
			data = nullptr;
		while (id >= m_datas.size())
			m_datas.push_back(Data(nullptr));
		if (m_datas[id].flag == Data::NORMAL_FRAME)
			return;
		if (!data && m_datas[id].data)
		{
			//删除数据
			auto& c = m_datas[id];
			c.flag = Data::NORMAL_FRAME;
			c.correspondingIds.clear();
			c.seeds.clear();
			c.map.resize(0, 0);
		}
		m_datas[id].data = data;
		auto& c = m_datas[id];
		if (c.data)
			c.map = map;
		int dim = 12;
		int num = 0;
		{
		}
		for (int i = dim / 2; i < c.map.rows(); i += dim)
		{
			bool lastAccepted = false;
			for (int j = dim / 2; j < c.map.cols(); j += dim)
			{
				if (c.map(i, j) < 0)
				{
					lastAccepted = false;
					continue;
				}
				if (!c.data || c.map(i, j) >= c.data->get_vCoords().size())
				{
					log("out of order: " + to_string((bool)c.data) + "\t" + "size: " + to_string(c.data->get_vCoords().size()) +
						"\t id:" + to_string(c.map(i, j)));
				}
				Eigen::Vector3f p = c.data->get_rigidMatrix() * c.data->get_vCoords()[c.map(i, j)];
				// 源码级过滤：只保留 Z 值在阈值以上的点
				if (p[2] < m_minSeedZThre)
				{
					lastAccepted = false;
					continue;
				}
				c.seeds.push_back(p);
				if (lastAccepted)
				{
					if (c.seeds.size() >= c.seeds.size() + 2 || c.seeds.size() < 2)
						log("error 1");
					Eigen::Vector3d tmp = (c.seeds.back() - c.seeds[c.seeds.size() - 2]).cast<double>();
					tmp = c.data->get_rigidMatrix().get_rotation().inverse() * tmp;
					tmp[2] = 0;
					c.meanDis += tmp.norm();
					++num;
				}
				lastAccepted = true;
			}
		}
		if (num == 0)
			c.meanDis = 1.0;
		else
			c.meanDis /= (float)num;
		if (!c.data)
			return;
		c.center = center.cast<float>();
		c.radius = radius;
	}

	void ContinousSelectKeyframe::update_delta_rt(int id, RigidMatrix rt)
	{
		if (id < 0 || id >= m_datas.size())
			return;
		m_datas[id].deltaRt = rt;
	}

	void ContinousSelectKeyframe::set_debug_dump_seeds(bool enable)
	{
		m_debugDumpSeeds = enable;
	}

	const std::vector<Eigen::Vector3f>& ContinousSelectKeyframe::get_debug_global_seeds() const
	{
		return m_debugGlobalSeeds;
	}

	const std::map<int, std::vector<int>>& ContinousSelectKeyframe::get_debug_frame_to_seed_ids() const
	{
		return m_debugFrameToSeedIds;
	}

	void ContinousSelectKeyframe::select(std::function<bool(int, int)> isConnect)
	{
		// 生成 frame -> seed 的全局映射表
		auto frameToSeedIds = gen_frame_to_seed();

		if (m_debugDumpSeeds)
			m_debugFrameToSeedIds = frameToSeedIds;

		std::vector<int> lastKeyFrame;
		for (auto& t : m_datas)
		{
			if (t.flag != Data::KEY_FRAME)
				continue;
			lastKeyFrame.push_back(&t - &m_datas.front());
		}
		std::vector<std::vector<int>> f2seeds;
		for (auto& t : frameToSeedIds)
		{
			f2seeds.resize(t.first + 1);
			f2seeds[t.first] = t.second;
		}
		auto _groups = KeyFrameSelector::group(f2seeds);
		std::vector<std::set<int>> gkeys(_groups.size());
		//TODO: 修复重叠率过低导致关键帧在关键节点断开 
		std::vector<bool> covered;
		for (auto& group : _groups)
		{
			KeyFrameSelectorWithInitval selector;
			auto& keyFrames = gkeys[&group - _groups.data()];
			for (auto& fid : group)
			{
				if (fid >= m_datas.size())
					continue;
				if (m_datas[fid].flag != Data::KEY_FRAME)
					continue;
				if (!m_datas[fid].data)
					continue;
				keyFrames.insert(fid);
			}
			std::map<int, const std::vector<int>*> buf;
			for (auto& fid : group)
			{
				if (frameToSeedIds.find(fid) == frameToSeedIds.end())
					continue;
				buf[fid] = &frameToSeedIds[fid];
			}
			if (buf.empty())
				continue;
			int maxId = 0;
			for (auto& t : buf)
				for (auto& v : *t.second)
					maxId = std::max(maxId, v);
			covered.assign(maxId + 1, false);
			for (auto& t : keyFrames)
			{
				auto& vec = *buf[t];
				for(auto& v : vec)
					covered[v] = true;
			}
			int maxKeyFrame = -1;
			if (keyFrames.size() > 0)
				maxKeyFrame = *(--keyFrames.end());
			std::vector<int> _exKeys;
			auto oldKeys = keyFrames;
			selector.find_key_frame(buf, keyFrames, isConnect,
				[&](int f1, int f2)
			{
				auto& c1 = m_datas[f1];
				auto& c2 = m_datas[f2];
				if (!c1.data || !c2.data)
					return false;
				auto dc = c1.center - c2.center;
				auto dr = c1.radius + c2.radius;
				if (dc.norm() > 0.8 * dr)
					return false;
				return true;
			});

			//补充维持稳定的keyframe
			auto calCover = [&](int fid)->double
			{
				auto& vec = *buf[fid];
				if (vec.empty())
					return 0.0;
				int i1 = 0;
				for (auto& v : vec)
					if (covered[v]) ++i1;
				double num = vec.size();
				double cover = i1 / num;
				return cover;
			};
			for (auto& fid : group)
			{
				if (fid <= maxKeyFrame)
					continue;
				auto& vec = *buf[fid];
				if (vec.empty())
					continue;
				// 刚选为关键帧
				if (keyFrames.find(fid) != keyFrames.end())
				{
					for (auto& v : vec)
						covered[v] = true;
					continue;
				}
				auto other = 0.0;
				for (auto& t : keyFrames)
					if (t > fid)
					{
						other = calCover(t);
						break;
					}
				if (other > 0.5)
					continue;//关键帧足够好
				auto cover1 = calCover(fid);
				if (cover1 > 0.5)
					continue;//不至于吧
				_exKeys.push_back(fid);
				for (auto& v : vec)
					covered[v] = true;
			}
			if (_exKeys.size() > 0)
			{
				for (auto& t : _exKeys)
					keyFrames.insert(t);
			}
		}

		std::set<int> keyFrames;
		for(auto& keys : gkeys)
			for (auto& t : keys)
			{
				m_datas[t].flag = Data::KEY_FRAME;
				keyFrames.insert(t);
			}
		std::map<int, const std::vector<int>*> buf;
		for (auto& t : frameToSeedIds)
		{
			buf[t.first] = &t.second;
		}

		//非关键帧到关键帧的映射
		std::map<int, std::vector<int>> maps;
		KeyFrameSelectorWithInitval selector;
		selector.map_normal_to_key_frame(keyFrames, buf, maps, 3, isConnect);
		for (auto& t : maps)
		{
			if (t.second.empty())
				continue;
			m_datas[t.first].correspondingIds = (t.second);
		}

		for (auto& t : m_datas)
			if (t.flag == Data::NOT_INIT)
			{
				t.flag = Data::NORMAL_FRAME;
				t.data = nullptr;
			}

		return;
	}

	std::vector<int> ContinousSelectKeyframe::keyframes()
	{
		std::vector<int> ret;
		for (int i = 0; i < m_datas.size(); ++i)
			if (m_datas[i].flag == Data::KEY_FRAME)
			{
				if (!m_datas[i].data)
					continue;
				ret.push_back(i);
			}
		return std::move(ret);
	}

	int ContinousSelectKeyframe::corresponding_keyframe(int id)
	{
		if (id < 0 || id >= m_datas.size())
			return -1;
		if (m_datas[id].flag == Data::KEY_FRAME)
			return -2;
		if (m_datas[id].correspondingIds.size() <= 0)
			return -3;
		for (auto& t : m_datas[id].correspondingIds)
		{
			if (m_datas[t].data)
				return t;
		}
		return -4;
	}

	std::vector<int> ContinousSelectKeyframe::cal_frame_contribute()
	{
		KdTree<Eigen::Vector3f> kdTree;
		std::vector<Eigen::Vector3f> globalSeeds;
		std::vector<int> pId;
		std::vector<KdTree<Eigen::Vector3f>::DistanceType> dis2;
		auto tmp = globalSeeds;
		std::vector<int> frameToSeedIds;
		frameToSeedIds.assign(m_datas.size(), 0);
		auto add = [&frameToSeedIds](int id)
		{
			++frameToSeedIds[id];
		};
		//优先从关键帧中使用对应点
		for (int i = 0; i < m_datas.size(); ++i)
		{
			auto& c = m_datas[i];
			if (!c.data)
				continue;
			if (c.flag != Data::KEY_FRAME)
				continue;
			if (tmp.size() != globalSeeds.size())
			{
				tmp = globalSeeds;
				kdTree.set_input_cloud(tmp);
			}
			for (auto& s : c.seeds)
			{
				Eigen::Vector3f rts = c.deltaRt * s;
				if (tmp.empty())
				{
					add(i);
					globalSeeds.push_back(rts);
					continue;
				}
				kdTree.radiusSearch(rts, c.meanDis, pId, dis2, 1);
				if (!pId.empty())
				{
					continue;
				}
				add(i);
				globalSeeds.push_back(rts);
			}
		}
		//从未作判断的帧中添加seed
		for (int i = 0; i < m_datas.size(); ++i)
		{
			auto& c = m_datas[i];
			if (!c.data)
				continue;
			if (c.flag != Data::NOT_INIT)
				continue;
			if (tmp.size() != globalSeeds.size())
			{
				tmp = globalSeeds;
				kdTree.set_input_cloud(tmp);
			}
			for (auto& s : c.seeds)
			{
				Eigen::Vector3f rts = c.deltaRt * s;
				if (tmp.empty())
				{
					add(i);
					globalSeeds.push_back(rts);
					continue;
				}
				kdTree.radiusSearch(rts, c.meanDis, pId, dis2, 1);
				if (!pId.empty())
				{
					continue;
				}
				add(i);
				globalSeeds.push_back(rts);
			}
		}

		return std::move(frameToSeedIds);
	}

	int ContinousSelectKeyframe::data_size()
	{
		return m_datas.size();
	}

	std::map<int, std::vector<int>> ContinousSelectKeyframe::gen_frame_to_seed()
	{
		KdTree<Eigen::Vector3f> kdTree;
		std::vector<Eigen::Vector3f> globalSeeds;
		std::vector<int> pId;
		std::vector<KdTree<Eigen::Vector3f>::DistanceType> dis2;
		auto tmp = globalSeeds;
		std::map<int, std::vector<int>> frameToSeedIds;
		//优先从关键帧中使用对应点
		for (int i = 0; i < m_datas.size(); ++i)
		{
			auto& c = m_datas[i];
			if (!c.data)
				continue;
			if (c.flag != Data::KEY_FRAME)
				continue;
			if (tmp.size() != globalSeeds.size())
			{
				tmp = globalSeeds;
				kdTree.set_input_cloud(tmp);
			}
			for (auto& s : c.seeds)
			{
				Eigen::Vector3f rts = c.deltaRt * s;
				if (tmp.empty())
				{
					frameToSeedIds[i].push_back(globalSeeds.size());
					globalSeeds.push_back(rts);
					continue;
				}
				kdTree.radiusSearch(rts, c.meanDis, pId, dis2, 1);
				if (!pId.empty())
				{
					frameToSeedIds[i].push_back(pId[0]);
					continue;
				}
				frameToSeedIds[i].push_back(globalSeeds.size());
				globalSeeds.push_back(rts);
			}
		}
		//从未作判断的帧中添加seed
		for (int i = 0; i < m_datas.size(); ++i)
		{
			auto& c = m_datas[i];
			if (!c.data)
				continue;
			if (c.flag != Data::NOT_INIT)
				continue;
			if (tmp.size() != globalSeeds.size())
			{
				tmp = globalSeeds;
				kdTree.set_input_cloud(tmp);
			}
			for (auto& s : c.seeds)
			{
				Eigen::Vector3f rts = c.deltaRt * s;
				if (tmp.empty())
				{
					frameToSeedIds[i].push_back(globalSeeds.size());
					globalSeeds.push_back(rts);
					continue;
				}
				kdTree.radiusSearch(rts, c.meanDis, pId, dis2, 1);
				if (!pId.empty())
				{
					frameToSeedIds[i].push_back(pId[0]);
					continue;
				}
				frameToSeedIds[i].push_back(globalSeeds.size());
				globalSeeds.push_back(rts);
			}
		}
		for (auto& t : frameToSeedIds)
			std::sort(t.second.begin(), t.second.end());

		if (m_debugDumpSeeds)
			m_debugGlobalSeeds = globalSeeds;

		return std::move(frameToSeedIds);
	}
