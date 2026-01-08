#include "realTimeRegistWorker.h"
#include "SlamManager/SlamTeethManager.h"
#include "poseFusionWorker.h"

namespace Algorithm
{
	using namespace AdSlam;
	using namespace SlamAlgorithmManager::SlamTeethManager;
	using namespace std;
	using namespace Eigen;
	
	namespace SlamTeethAlgorithm
	{
		RealtimeRegistWork::RealtimeRegistWork(void* parentPtr)
		{
			std::lock_guard<std::recursive_mutex> lk(m_regMtx);
			_parentPtr = (FusionAlgoManagerTeeth*)parentPtr;
			ContinuousRegistration::CallBack func = bind(
				&RealtimeRegistWork::realTime_regist_callBack, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3);
			_realTimeReg = ContinuousRegistration::create(
				func, Algorithm::ContinuousRegistration::KeyframeDentalVersion, _parentPtr->get_realTimeRegParam().opt);
			_fastReg = nullptr;
		}

		RealtimeRegistWork::~RealtimeRegistWork()
		{
			std::lock_guard<std::recursive_mutex> lk(m_regMtx);
			_realTimeReg = nullptr;
			cout<<"Destruct m_reg END!!" << endl;
			_parentPtr = nullptr;
		}

		void RealtimeRegistWork::realTime_regist_callBack(std::vector<RigidMatrix> deltaRts, std::vector<bool> validFrames,
			std::vector<bool> needPersists)
		{
			auto realTimeReg = _realTimeReg;
			if (realTimeReg != nullptr)
			{
				std::lock_guard<std::recursive_mutex> lk(m_regMtx);
				bool needUpdate = realTimeReg->need_update();
				//cout << "realtimeRegistCallBack need update = " << needUpdate << endl;
				if (needUpdate)
				{
					_deltaRTs_new = deltaRts;
					create_fast_regist_object();
					cout <<"开始后场切换函数" << endl;
					bool updated = _parentPtr->get_poseFusionWorker_handle()->fusion_scan_backField_waitSwitch();
					if (updated)
					{
						_deltaRTs = _deltaRTs_new;
						realTimeReg->done_update(deltaRts, needPersists);
					}
					delete_fast_regist_object();
				}
			}
		}

		inline Vector3f get_genter_of_gravity(const vector<Vector3f>& vCoords)
		{
			int sample = 4;
			Vector3f value(0, 0, 0);
			int num = vCoords.size();
			for (int i = 0; i < num; i += sample)
				value += vCoords[i];

			int sampleNum = num / sample;
			return value = value / (sampleNum*(1.0));
		}

		bool RealtimeRegistWork::add_frame(const PointImage* fusionFrame, const RigidMatrix& toGlobalRt, bool bFusionSuccess)
		{
			//RangeImage pRangeImage;
			//PointImage_convert_to_RangeImage(*fusionFrame, pRangeImage);   //以后需要数据类型转换，现在暂时不用，统一用Pointimage
			pRangeImage = *fusionFrame;
			pRangeImage.set_rigidMatrix(toGlobalRt);

			const Vector3f& gGravity = toGlobalRt * get_genter_of_gravity(pRangeImage.get_vCoords());
			_vFrameCogs.push_back(gGravity);                //把重心存起来，判断帧间关系用 cog识别标志
			const int index = _vFrameCogs.size() - 1;       
			int corrFrameId = index - 1;                   //默认把它跟 上一帧 建立图优化边。
			if (corrFrameId >= 0)   
			{
				const Vector3f cogLast = 
					(_deltaRTs.size() > corrFrameId) ? _deltaRTs[corrFrameId] * _vFrameCogs[corrFrameId] : _vFrameCogs[corrFrameId];
				const double dis = (gGravity - cogLast).norm();
				if (dis > 7)                              //重心差距大于7mm，则认为没有边连接
					bFusionSuccess = false;
			}
			_vFusionSuccess.push_back(bFusionSuccess);
			if (!bFusionSuccess)
				corrFrameId = get_corresponding_frameId(index);     //边断开，找最近的融合成功帧，连接边，不要让图断开。
			corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
			RetVal ret = _realTimeReg->add_frame(&pRangeImage, corrFrameId);     //realtimeRegist在registration模块里实现。真正把当前帧添加到优化图中
			if (ret != RetVal_OK)                             //回滚刚才压进去的重心与标志，当作这帧没来过。
			{
				_vFrameCogs.pop_back();
				_vFusionSuccess.pop_back();
				return false;
			}
			return true;
		}


		//批量续扫时，一次性给所有历史帧做重心跳变检查、找边、标成败，然后整包塞进图优化器，失败帧 ID 记下来留给外层删除。
		void RealtimeRegistWork::addFrames(const std::vector<PointImage*>& fusionFrames, const std::vector<RigidMatrix>& rtSet, std::vector<int>& needDeltFramesId)
		{
			needDeltFramesId.clear();    //准备记录 “哪些帧没能加入优化池” 的清单
			int ptImgSize = fusionFrames.size();
			if(!ptImgSize) return;
			vector<int> vCorrIds;
			vector<int> vFrames2Delete;
			vector<RangeImage> pRangeImgObjs; pRangeImgObjs.resize(ptImgSize);

			for (int i = 0; i < ptImgSize; ++i)                              //此循环对每一帧做重心跳变检测：
			{
				RangeImage& pRangeImage = pRangeImgObjs[i];
				//这里本来要有个pointimage转rangeimage的操作
				pRangeImage = *fusionFrames[i];
				pRangeImage.set_rigidMatrix(rtSet[i]);

				const Vector3f& gGravity = rtSet[i] * get_genter_of_gravity(pRangeImage.get_vCoords());
				_vFrameCogs.push_back(gGravity);
				const int index = _vFrameCogs.size() - 1;
				int corrFrameId = index - 1;        //默认边：当前帧 ————上一帧
				if (corrFrameId < 0)                //如果是 第一帧，没上一帧，直接标 成功 并继续
				{
					_vFusionSuccess.push_back(true);
					vCorrIds.push_back(corrFrameId);
					continue;
				}


				auto cogFrame = _vFrameCogs[index];
				auto cogFrame_cor = _vFrameCogs[corrFrameId];
				const double len = (cogFrame - cogFrame_cor).norm();
				if (len < 5)                        //小于5 mm，则认为 连续跟踪成功，用默认边
				{
					_vFusionSuccess.push_back(true);
					vCorrIds.push_back(corrFrameId);
				}
				else                                //大于5 mm，认为 跳变/丢帧，标失败，并重新找最近成功帧当边，防止图断裂。
				{
					_vFusionSuccess.push_back(false);
					corrFrameId = get_corresponding_frameId(index);
					corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
					vCorrIds.push_back(corrFrameId);
				}
			}
			vector<const RangeImage*> pRangeImgPtrObjs;
			for (const auto& rgImg : pRangeImgObjs)
				pRangeImgPtrObjs.push_back(&rgImg);
			auto ret = _realTimeReg->add_frames(pRangeImgPtrObjs, vCorrIds);    //全部塞进图优化器
		}

		const vector<RigidMatrix>& RealtimeRegistWork::get_last_deltaRts(bool isToLock)
		{
			std::unique_lock<std::recursive_mutex> lk(m_regMtx, defer_lock);
			if (isToLock)
				lk.lock();
			return _deltaRTs;
		}

		const vector<RigidMatrix>& RealtimeRegistWork::get_fast_regNewDeltaRts(const vector<RangeImageHalf*> &allRgImgs)
		{
			fast_regist_new_frames(allRgImgs);
			return _deltaRTs_new;
		}

		const vector<RigidMatrix>& RealtimeRegistWork::get_current_deltaRts()
		{
			return _deltaRTs_new;
		}
		
		
		//如果某帧点云在后续处理（洗片、去噪）后被改了，就通知实时优化器用新数据替换旧帧，否则把它标记为空帧
		bool RealtimeRegistWork::updata_frame_data(int idx, const RangeImage& rangeImage)
		{
			if (rangeImage.get_vn() < 2500)     //判断点数量
				return true;
			int vCoordNum = rangeImage.get_vCoords().size();
			int vNormalNum = rangeImage.get_vNrvs().size();
			if (vCoordNum > 0 && vNormalNum > 0)
			{
				auto ret = _realTimeReg->update_frame(idx, &rangeImage);
				if (ret != RetVal_OK)
				{
					return false;
				}
				return true;
			}
			else
			{
				_realTimeReg->update_frame(idx, nullptr);
				return false;
			}
		}
		
		
		//重心最近邻搜索，给丢帧（相较于前一帧重心跳变）去连接一个新的边，防止图优化断边。
		int RealtimeRegistWork::get_corresponding_frameId(int frameId)
		{
			int frameCount = _vFrameCogs.size();
			if (frameId >= frameCount)
				return frameCount - 1;

			if (_vFrameCogs.size() != frameCount)
			{
				return frameCount - 1;
			}

			Vector3f cogFrame = _vFrameCogs[frameId];
			if (frameId < _deltaRTs.size())
				cogFrame = _deltaRTs[frameId] * cogFrame;

			int corrFrameId = frameCount - 1;
			float disMin = FLT_MAX;
			for (int i = 0; i < frameId; ++i)
			{
				Vector3f cog = _vFrameCogs[i];
				if (i < _deltaRTs.size())
					cog = _deltaRTs[i] * cog;
				double dis = (cogFrame - cog).norm();
				if (dis < disMin)
				{
					disMin = dis;
					corrFrameId = i;
				}
			}
			return corrFrameId;
		}

		void RealtimeRegistWork::create_fast_regist_object()
		{
			if (!_realTimeReg) return;
			if (_fastReg) _fastReg = nullptr;
			_fastReg = _realTimeReg->create_fast_reg_object(_deltaRTs_new.size());
			if (!_fastReg)
				cout << "fastreg create fail" << endl;
		}
		void RealtimeRegistWork::delete_fast_regist_object()
		{
			if (_fastReg) _fastReg = nullptr;
		}
		
		//新增的帧做一下快速配准
		void RealtimeRegistWork::fast_regist_new_frames(const std::vector<PointImage*> &allRgImgs)
		{
			cout << "Fast regist new frames .." << endl;
			if (allRgImgs.size() <= _deltaRTs_new.size())        //只处理 “新增” 的帧，旧的不重复算。
				return;
			vector<RigidMatrix> bufDelta;
			
			
			if (_fastReg && _deltaRTs_new.size() > 0)
			{
				int allPImgSize = allRgImgs.size();      
				int lastNum = _deltaRTs_new.size();
				int newPImgSize = allPImgSize - lastNum;         //只处理新增帧数量，旧帧不再重复配准。

				if (newPImgSize > 0)
				{
					vector<const RangeImage*> buf;
					vector<int> bufIds;
					buf.reserve(newPImgSize);
					bufIds.reserve(newPImgSize);
					for (int i = lastNum; i < allRgImgs.size(); ++i)
					{
						RangeImage* rangeImage = new RangeImage();
						//转换
						*rangeImage = *allRgImgs[i];
						buf.push_back(rangeImage);
						if (i < 1)
						{
							bufIds.push_back(0);
							continue;
						}

						const Vector3f& cogFrame = _vFrameCogs[i];
						const Vector3f& cogFrameCor = _vFrameCogs[i - 1];
						double dis = (cogFrame - cogFrameCor).norm();
						if (_vFusionSuccess[i] && dis < 7)
						{
							bufIds.push_back(i - 1);
							continue;
						}
						int corrFrameId = get_corresponding_frameId(i);
						corrFrameId = corrFrameId < 0 ? 0 : corrFrameId;
						bufIds.push_back(corrFrameId);
					}

					_fastReg->fast_reg(buf, bufDelta, _deltaRTs_new, bufIds, true);

					DELETE_PTRS(buf);
				}
			}
			else
			{
				cout << "m_fast_reg is null or no registed back rts before!" << endl;
			}

			for (auto& rt : bufDelta)
			{
				_deltaRTs_new.push_back(rt); //对于_deltaRTs的更新在realtimecallback中
			}
		}
	}//SlamTeethAlgorithm
}//Algorithm
