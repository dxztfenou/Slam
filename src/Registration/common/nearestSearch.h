/***************************************************
 * 定义空间最近邻查找的类
 ***************************************************/

#ifndef SN3D_ALGORITHM_COMMON_NEAREST_SEARCH_H
#define SN3D_ALGORITHM_COMMON_NEAREST_SEARCH_H

#include <vector>
#include <queue>
#include <unordered_set>
#include <Eigen/Dense>
#include <iostream>
#include <memory>
#include "./baseType/Traits.h"
#include "globalDef.h"
#ifdef WIN32
#pragma warning(push)
 //error from flann
#pragma warning(disable:4244)
#pragma warning(disable:4267)
#pragma warning(disable:4334)
#endif
#include <flann/flann.hpp>
#ifdef WIN32
#pragma warning(pop)
#endif
// NOTE: BaseTriMeshSearch 相关功能已排除（仅注释保留）
//   如需使用 BaseTriMeshSearch，请取消以下注释以恢复 BaseTriMesh.h 的包含：
// #include "./baseType/BaseTriMesh.h"
#include "./baseType/RangeData.h"
#include "commonTool.h"
#include <float.h>

namespace Sn3DAlgorithm
{
	/** \brief 用kdTree寻找最近邻，使用flann库
	 *  \note typename T  为点的数据结构， 必须具有以下属性：
	 *        typedef XX  Scalar; 点坐标向量的标量值
	 *        int size() const;   点坐标向量的长度
	 *        const Scalar& operator[](int i) const; 得到点坐标向量第i位置的值
	 *        Scalar& operator[](int i);   得到点坐标向量第i位置的值           
	 */
	template<typename T>
	class KdTree
	{
	public:
		typedef typename T::Scalar ValueType;
		typedef typename flann::L2<ValueType> Distance;
		typedef typename flann::Index<Distance> Index;
		typedef typename Distance::ResultType  DistanceType;

		KdTree() : _numPoint(0), _dimension(0),_searchParams(-1),  _initialized(false) {}
		KdTree(const KdTree<T>& other){ *this = other; }
		KdTree<T>& operator=(const KdTree<T>& other)
		{
			_numPoint = other._numPoint;
			_dimension = other._dimension;
			_searchParams = other._searchParams;
			_initialized = other._initialized;
			if (_initialized)
			{
				_index.reset(new Index(*other._index));
			}
			return *this;
		}

		virtual ~KdTree() {}

		///设置得到的结果是否需要根据距离排序
		void set_sorted_results (bool sorted) { _searchParams.sorted = sorted; }

		/** \brief 设置需要查找的点云
		 *  \note points此处为浅拷贝
		 */
		void set_input_cloud(const std::vector<T>& points)
        {
            // SN_SCOPE_LOG_TRACE("kd_tree_init", points, "points") // 日志相关功能已停用
            if (points.empty())
            {
                _initialized = false;
                return;
            }

			_numPoint = points.size();
			_dimension = points[0].size();
			const flann::Matrix<ValueType> dataset(const_cast<ValueType*>(&(points[0][0])), _numPoint, _dimension);
			_index.reset(new Index(dataset, flann::KDTreeSingleIndexParams(15)));
			_index->buildIndex();
            _initialized = true;
		}

		void remove_point(size_t pointId)
		{
			if (!_initialized) return;
			_index->removePoint(pointId);
		}

		void remove_points(const std::vector<size_t>& pointIds)
		{
			for (int i = 0; i < pointIds.size(); ++i) remove_point(pointIds[i]);
		}
		
		/**  \brief 寻找k最近邻
		 *   \param[in] center    查询点
		 *   \param[in] k         寻找k最近邻
		 *   \param[out] pId      寻找到的最近邻id，按从小到大的顺序排列
		 *   \param[out] dis2     最近邻点到查询点的距离的平方
		 */
		int knnSearch(const T& center, size_t k, std::vector<int>& pId, std::vector<DistanceType>& dis2) const
        {
            if (!_initialized || k < 0)
            {
                pId.clear();
                dis2.clear();
                return  0;
            }

			pId.resize(k);
			dis2.resize(k);
			flann::Matrix<int> indices(&(pId[0]), 1, k);
			flann::Matrix<DistanceType> dist(&(dis2[0]), 1, k);
			const flann::Matrix<ValueType> query(const_cast<ValueType*>(&(center[0])), 1, _dimension);
			return _index->knnSearch(query, indices, dist, k, flann::SearchParams(-1));

		}
		
		/** \brief 寻找在一定半径内的最近点
		 *  \param[in] center   查询点
		 *  \param[in] maxLen   查找半径
		 *  \param[out] pId     寻找到的最近邻id。
		 *  \param[out] dis2    最近邻点到查询点的距离的平方
		 *  \param[in]  k       如果k==0，返回查找半径内所有最近点。如果k不等于0，返回查找半径内前k个最近点，
		 *                      如果查找半径内不足k个点，则返回查找半径内所有点
		 */
		int radiusSearch(const T& center, float radius, std::vector<int>& pId, std::vector<DistanceType>& dis2, int maxNum = 0) const
		{
			pId.clear();
			dis2.clear();
            if (!_initialized || radius < 0 || maxNum < 0)
            {            
                return  0;
            }

			std::vector<std::vector<int> > indices;
			std::vector<std::vector<DistanceType> > dist;
			flann::Matrix<ValueType> query(const_cast<ValueType*>(&(center[0])), 1, _dimension);

			flann::SearchParams params(_searchParams);
			if(maxNum) params.max_neighbors = maxNum;
			else params.max_neighbors = -1;

            int num = _index->radiusSearch(query, indices, dist, radius*radius, params);
            if (num>0)
            {
                pId = indices[0];
                dis2 = dist[0];
            }

			return num;
		}

		size_t size() const { return _numPoint; }
		size_t dimension() const { return _dimension; }
		

	protected:
		size_t _numPoint;
		size_t _dimension;
		flann::SearchParams _searchParams;
		std::unique_ptr<Index> _index;
        bool   _initialized;
	};

	/**	点云深拷贝，添加增点功能，保存kdtree内余点数量
	*/
	template<typename T>
	class KdTreeEx : public KdTree<T>
	{
	public:
		void set_input_cloud(std::vector<T>&& points)
		{
			_points = std::move(points);
			KdTree<T>::set_input_cloud(_points);
		}

		void add_points(const std::vector<T>& pts, Scalar rebuild_threshold = 2.0f)
		{
			int numPoint = pts.size();
			int dimension = pts[0].size();
			if (dimension != this->_dimension){
				return;
			}
			_addPoints.push_back(pts);
			const flann::Matrix<typename KdTree<T>::ValueType> dataset(const_cast<typename KdTree<T>::ValueType*>(&(_addPoints.back()[0][0])), numPoint, dimension);
			this->_index->addPoints(dataset, rebuild_threshold);

			this->_numPoint += numPoint;
		}

		void remove_point(size_t pointId)
		{
			KdTree<T>::remove_point(pointId);
			--this->_numPoint;
		}

		void remove_points(const std::vector<size_t>& pointIds)
		{
			KdTree<T>::remove_points(pointIds);
			this->_numPoint -= pointIds.size();
		}
	protected:
		std::vector<T> _points;
		std::vector<std::vector<T>> _addPoints;
	};



	typedef KdTree<Eigen::Vector3> PointKdTree;
	typedef KdTreeEx<Eigen::Vector3> PointKdTreeEx;


    //////////////////////////////////////////////////////////////////////////
    // BaseTriMeshSearch 类 - 已排除（仅注释保留，不删除）
    // 
    // 功能说明：
    //   BaseTriMeshSearch 用于三角网格的邻接关系查找，提供以下功能：
    //   - 点1环邻接面：v2fRing1
    //   - 点1环邻接点：v2vRing1
    //   - 点N环邻接点：v2vRingRadius
    //   - 面1环邻接面：f2fRing1
    //   - 面N环邻接面：f2fRingN
    //   - 获取边界点：getVertexBoundaries
    //   - 获取边界面：getFaceBoundaries
    //   - 重置顶点访问标志：resetVertexVisitedFlags
    //   - 重置面片访问标志：resetFaceVisitedFlags
    //
    // 排除原因：
    //   1. 依赖 BaseTriMesh 类，该类的头文件已被注释（见第28行）
    //   2. 包含日志相关功能（SN_SCOPE_LOG），已整体排除日志系统
    //   3. 包含 CQPMETHOD 性能分析宏，已整体排除
    //
    // 如需使用：
    //   1. 恢复第28行的 BaseTriMesh.h include
    //   2. 取消以下整段注释
    //   3. 恢复日志相关代码（如需要）
    //////////////////////////////////////////////////////////////////////////
/*
    // 注意：以下 BaseTriMeshSearch 类的完整实现（包括所有成员函数，第248-802行）已被注释
    class BaseTriMeshSearch
    {
    private:
        const BaseTriMesh*  m_mesh;   //三角网格
        int                 m_vertSize;//网格顶点数量
        int                 m_faceSize;//网格三角面片数量
        int                 m_thMaxNum;//CPU并行最大线程数量

        std::vector<int>    m_v2f;    //点邻接面
        std::vector<int>    m_v2v;    //点邻接点.注意：不重复，不包含本身
        std::vector<int>    m_f2f;    //面共点面.注意：不重复，不包含本身
		std::vector<int>    m_f2fe;   //面共线面
        std::vector<bool>   m_vBoundary;//顶点是否为边界，大小为m_vertSize

        //存储开始位置
        std::vector<int>    m_vfStart;     //大小为m_vertSize+1, m_vfStart[N+1]-m_vfStart[N]:第N个顶点的邻接面数量
        std::vector<int>    m_vvStart;     //大小为m_vertSize+1, m_vvStart[N+1]-m_vvStart[N]:第N个顶点的邻接点数量
        std::vector<int>    m_ffStart;     //大小为m_faceSize+1, m_ffStart[N+1]-m_ffStart[N]:第N个面片的邻接面数量
		std::vector<int>    m_ffeStart;    //大小为m_faceSize+1, m_ffStart[N+1]-m_ffStart[N]:第N个面片的邻接面数量
        mutable  std::vector<std::vector<int>>  m_vVisitFlag;//大小为omp_get_max_threads()
        mutable  std::vector<std::vector<int>>  m_fVisitFlag;  //大小为omp_get_max_threads()

	template<class T>
	void swapClear(T &obj)
	{
		T tmp;
		obj.swap(tmp);
	}
    public:
		BaseTriMeshSearch() : m_mesh(NULL), m_vertSize(0), m_faceSize(0), m_thMaxNum(omp_get_max_threads()){}
        //BaseTriMesh为浅拷贝
		BaseTriMeshSearch(const BaseTriMesh* mesh, int thMaxNum = omp_get_max_threads())
            :m_mesh(mesh),
            m_vertSize(int(m_mesh->get_vn())),
            m_faceSize(int(m_mesh->get_fn())),
            m_thMaxNum(thMaxNum)
        {
            // CQPMETHOD; // 性能分析相关功能已排除
            // SN_SCOPE_LOG("BaseTriMeshSearch_build", mesh, "mesh"); // 日志相关功能已排除
            int f = 0;
            int v = 0;
            int k = 0;
            int s = 0;
            int e = 0;
            m_vVisitFlag.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));
            m_fVisitFlag.assign(m_thMaxNum, std::vector<int>(m_faceSize, -1));
            m_vBoundary.assign(m_vertSize, false);

            //Sn_Printf("f2v...\n");
            std::vector<int>    f2v(m_faceSize*3, -1);//面邻接点
#pragma omp parallel for
            for (f = 0; f < m_faceSize; ++f)
            {
                f2v[f*3+0] = mesh->get_face(f).vId[0];
                f2v[f*3+1] = mesh->get_face(f).vId[1];
                f2v[f*3+2] = mesh->get_face(f).vId[2];
            }

            //Sn_Printf("v2f...\n");
            m_vfStart.assign(m_vertSize+1, 0);
            std::vector<int> vfCount(m_vertSize, 0);
            for (f = 0; f < m_faceSize*3; ++f)
            {
                vfCount[f2v[f]]++;
            }
            for (v = 1 ; v < m_vfStart.size(); ++v)
            {
                m_vfStart[v] = m_vfStart[v-1] + vfCount[v-1];
            }
			swapClear(vfCount);

            m_v2f.assign(m_vfStart[m_vfStart.size()-1], -1);
            for (f = 0; f < f2v.size(); ++f)
            {
                s = m_vfStart[ f2v[f] ];
                e = m_vfStart[ f2v[f] +1];
                for (v = s; v < e; ++v)
                {
                    if (-1==m_v2f[v])
                    {
                        m_v2f[v] = f/3;
                        break;
                    }
                }
            }

            //Sn_Printf("//v2v\n");
            m_v2v.clear();
            m_vvStart.assign(m_vertSize+1, 0);
            std::vector<int>  vvCount(m_vertSize, 0);
            std::map<int,int> visitedTimes;                //顶点访问次数
            for (v = 0; v < m_vertSize; ++v)
            {
                s = m_vfStart[v];
                e = m_vfStart[v + 1];
                m_vVisitFlag[0][v] = v;
                visitedTimes.clear();

                for (f = s; f < e; ++f)
                {
                    for (k=0; k < 3; ++k)
                    {
                        int vv = f2v[ m_v2f[f]*3 + k];
                        if (v == vv)   continue;

                        if (v!=m_vVisitFlag[0][vv])
                        {
                            //未被访问
                            vvCount[v]++;

                            m_vVisitFlag[0][vv] = v;
                            m_v2v.push_back(vv);
                            visitedTimes[vv] = 1;
                        }
                        else
                        {
                            //被访问过
                            visitedTimes[vv] = 2;
                        }
                    }
                }

                //顶点是否为边界点， 顶点到顶点的邻接对中存在奇数对
                for (std::map<int, int>::iterator it = visitedTimes.begin(); it != visitedTimes.end(); ++it)
                {
                    if ( it->second <=1 )
                    {
                        m_vBoundary[v] = true;
                        break;
                    }
                }
                if (v > 0) m_vvStart[v] = m_vvStart[v-1] + vvCount[v-1];
            }

            m_vvStart[m_vertSize] = m_vvStart[m_vertSize-1] + vvCount[m_vertSize-1];
            swapClear(visitedTimes);
            swapClear(vvCount);

            //生成点共面和边共面
            m_ffStart.assign(m_faceSize+1, 0);
			m_ffeStart.assign(m_faceSize + 1, 0);
            for (f = 0; f < m_faceSize; ++f)//每个面片
            {
                for (k = 0; k < 3; ++k)//面片的三个顶点
                {
                    s = m_vfStart[ f2v[f*3+k] ];
                    e = m_vfStart[ f2v[f*3+k] +1];
                    for (v = s; v <e; ++v)
                    {
                        int ff = m_v2f[v];
                        if (f == ff)    continue;

                        if (f!=m_fVisitFlag[0][ff])
                        {
                            m_fVisitFlag[0][ff] = f;
                            m_f2f.push_back(ff);
                        }
						else
						{

							m_f2fe.push_back(ff);
						}
                    }
                }//for k

				m_ffStart[f + 1] = m_f2f.size();
				m_ffeStart[f + 1] = m_f2fe.size();
            }

            //释放内存
            swapClear(f2v);

            //重置位-1
            m_vVisitFlag[0].assign(m_vertSize, -1);
            m_fVisitFlag[0].assign(m_faceSize, -1);
        }

    public:
        /**  查询对象支持的线程数量
        *  @return[int] 对象支持的线程数量
        */
		inline int max_thread_num() const { return m_thMaxNum; }

        /**  查询顶点的1环邻接面
        *  @para[in] idx, 待处理顶点
        *  @para[out] begin，邻接迭代器
        *  @para[out] end，邻接迭代器
        *  @return[int] 邻接面数量
        */
        inline const int v2fRing1(const int idx, std::vector<int>::const_iterator& begin, std::vector<int>::const_iterator& end) const
        {
            assert(m_vertSize>idx && idx >= 0);
            if (idx < 0 || idx >= m_vertSize)
            {
                Sn_Printf("v2fRing1: idx-%d illegal\n", idx);
                begin = end = m_vfStart.end();
                return 0;
            }

            begin = m_v2f.begin() + m_vfStart[idx];
            end   = m_v2f.begin() + m_vfStart[idx + 1];
            return m_vfStart[idx + 1]-m_vfStart[idx];
        }

        /*查询顶点的1环邻接顶点
        *  @para[in] idx, 待处理顶点
        *  @para[out] begin，邻接迭代器
        *  @para[out] end，邻接迭代器
        *  @return[int] 邻接点数量
        */
        inline const int v2vRing1(const int idx, std::vector<int>::const_iterator& begin, std::vector<int>::const_iterator& end) const
        {
            assert(m_vertSize>idx && idx >= 0);
            if (idx < 0 || idx >= m_vertSize)
            {
                Sn_Printf("v2vRing1: idx-%d illegal\n", idx);
                begin = end = m_vvStart.end();
                return 0;
            }

            begin = m_v2v.begin()+ m_vvStart[idx];
            end   = m_v2v.begin()+ m_vvStart[idx + 1];
            return m_vvStart[idx + 1] - m_vvStart[idx];
        }

        /*查询模型指定顶点的N环邻接内半径小于R的顶点
        *  @para[out] nbIdxes，邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，环数. 如果<1,则忽略此限制
        *  @para[in] radius，半径. 如果<FLT_EPSILON,则忽略此限制
        *  @para[in] thId，线程ID. 0 <= idx < omp_get_max_threads. idx= omp_get_thread_num()
        *  @return[void]
        *  @NOTE: 同一个顶点，不能连续调用此函数两次；或者在第二次调用前先调用resetVisitedFlags
        */
        inline const void v2vRingRadius(std::vector<int>& nbIdxes, const int idx, const int ring, const  Scalar radius, const int thId) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize)
            {
                Sn_Printf("v2vRingRadius: idx-%d illegal\n", idx);
                return;
            }
            if (thId < 0 || thId >= m_thMaxNum)
            {
                Sn_Printf("v2vRingRadius: thId-%d illegal\n", thId);
                return;
            }

            //参数处理
            bool    ringLess1 = (ring<1);
            bool    radiusLess0 = (radius <= FLT_EPSILON);//距离限制
            Scalar  radius2 = 0.0;
            if (!radiusLess0) radius2 = radius*radius;

            std::vector<int>::const_iterator begin;
            std::vector<int>::const_iterator end;
            nbIdxes.push_back(idx);
            m_vVisitFlag[thId][idx] = idx;

            int sidx = 0;
            int eidx = 1;
            int dispartIdx = 0;
            int tmpRing = ring;
            for (int k = 0; k < nbIdxes.size(); ++k)
            {
                v2vRing1(nbIdxes[k], begin, end);
                for (; begin!=end; ++begin)
                {
                    if (m_vVisitFlag[thId][*begin] == idx)    continue;
                    m_vVisitFlag[thId][*begin] = idx; //已经被访问
                    if (radiusLess0 || (!radiusLess0 && (m_mesh->get_vCoord(idx)-m_mesh->get_vCoord(*begin)).squaredNorm()<radius2) )
                    {
                        nbIdxes.push_back(*begin);
                    }//if
                }

                dispartIdx++;
                if ( dispartIdx==(eidx-sidx) )
                {
                    //新的邻接环
                    sidx = eidx;
                    eidx = nbIdxes.size();
                    dispartIdx = 0;

                    tmpRing--;
                    if (!ringLess1 && tmpRing < 1)
                    {
                        break;
                    }
                }
            }
            nbIdxes.erase(nbIdxes.begin());
        }

        /*查询模型指定顶点的N环邻接内半径小于R的顶点
        *  @para[out] nbIdxes，邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，环数. 如果<1,则忽略此限制
        *  @para[in] radius，半径. 如果<FLT_EPSILON,则忽略此限制
        *  @return[void]
        */
        inline const void v2vRingRadius(std::vector<int>& nbIdxes, const int idx, const int ring, const  Scalar radius) const 
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize)
            {
                Sn_Printf("v2vRingRadius: idx-%d illegal\n", idx);
                return;
            }

            //参数处理
            bool    ringLess1 = (ring<1);
            bool    radiusLess0 = (radius <= FLT_EPSILON);//距离限制
            Scalar  radius2 = 0.0;
            if (!radiusLess0) radius2 = radius*radius;

            std::vector<int>::const_iterator begin;
            std::vector<int>::const_iterator end;
            nbIdxes.push_back(idx);

            std::unordered_set<int>   visitedFlags;   //访问标志
            visitedFlags.insert(idx);

            int sidx = 0;
            int eidx = 1;
            int dispartIdx = 0;
            int tmpRing = ring;
            for (int k = 0; k < nbIdxes.size(); ++k)
            {
                v2vRing1(nbIdxes[k], begin, end);
                for (; begin!=end; ++begin)
                {
                    if (!visitedFlags.insert(*begin).second) continue;
                    if (radiusLess0 || (!radiusLess0 && (m_mesh->get_vCoord(idx)-m_mesh->get_vCoord(*begin)).squaredNorm()<radius2) )
                    {
                        nbIdxes.push_back(*begin);
                    }//if
                }

                dispartIdx++;
                if ( dispartIdx==(eidx-sidx) )
                {
                    //新的邻接环
                    sidx = eidx;
                    eidx = nbIdxes.size();
                    dispartIdx = 0;

                    tmpRing--;
                    if (!ringLess1 && tmpRing < 1)
                    {
                        break;
                    }
                }
            }
            nbIdxes.erase(nbIdxes.begin());
        }

        /**查询面的1环 共点 邻接面
        *  @para[in] idx, 待处理面片
        *  @para[out] begin，邻接迭代器
        *  @para[out] end，邻接迭代器
        *  @return[int] 邻接面数量
        */
        inline const int f2fRing1(const int idx, std::vector<int>::const_iterator& begin, std::vector<int>::const_iterator& end) const
        {
            assert(m_faceSize>idx && idx >= 0);
            if (idx < 0 || idx >= m_faceSize)
            {
                Sn_Printf("f2fRing1: idx-%d illegal\n", idx);
            }
            begin = m_f2f.begin()+ m_ffStart[idx];
            end   = m_f2f.begin()+ m_ffStart[idx + 1];
            return m_ffStart[idx + 1]-m_ffStart[idx];
        }

        /*查询指定面片的N环邻接面
        *  @para[out] nbIdxes，待处理面片ID
        *  @para[in] idx, 待处理面
        *  @para[in] ring，环数.
        *  @para[in] thId，线程ID. 0 <= idx < omp_get_max_threads. idx= omp_get_thread_num()
        *  @return[void]
        *  @NOTE: 同一个面，不能连续调用此函数两次；或者在第二次调用前先调用resetFaceVisitedFlags
        */
        inline const void f2fRingN(std::vector<int>& nbIdxes, const int idx, const int ring, const int thId) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_faceSize  || thId < 0 || thId >= m_thMaxNum || ring < 1)
            {
                Sn_Printf("f2fRingN: idx-%d, thId-%d, ring-%d illegal\n", idx, thId, ring);
                return;
            }

            std::vector<int>::const_iterator begin;
            std::vector<int>::const_iterator end;
            int sidx = 0;
            int eidx = 1;
            int dispartIdx = 0;
            int tmpRing = ring;

            nbIdxes.push_back(idx);
            m_fVisitFlag[thId][idx] = idx;

            for (int k = 0; k < nbIdxes.size(); ++k)
            {
                f2fRing1(nbIdxes[k], begin, end);
                for (; begin!=end; ++begin)
                {
                    if (m_fVisitFlag[thId][*begin] == idx)    continue;
                    m_fVisitFlag[thId][*begin] = idx; //已经被访问
                    nbIdxes.push_back(*begin);
                }

                dispartIdx++;
                if ( dispartIdx==(eidx-sidx) )
                {
                    //新的邻接环
                    sidx = eidx;
                    eidx = nbIdxes.size();
                    dispartIdx = 0;

                    tmpRing--;
                    if (tmpRing < 1)
                    {
                        break;
                    }
                }
            }
            nbIdxes.erase(nbIdxes.begin());
        }

        /*查询指定面片的N环邻接面
        *  @para[out] nbIdxes，邻接点
        *  @para[in] idx, 待处理面片ID
        *  @para[in] ring，环数.
        *  @return[void]
        */
        inline const void f2fRingN(std::vector<int>& nbIdxes, const int idx, const int ring) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_faceSize  || ring < 1)
            {
                Sn_Printf("f2fRingN: idx-%d,ring-%d illegal\n", idx, ring);
                return;
            }

            std::set<int>   visitedFlags;   //访问标志
            std::vector<int>::const_iterator begin;
            std::vector<int>::const_iterator end;
            int sidx = 0;
            int eidx = 1;
            int dispartIdx = 0;
            int tmpRing = ring;

            visitedFlags.insert(idx);
            nbIdxes.push_back(idx);

            for (int k = 0; k < nbIdxes.size(); ++k)
            {
                f2fRing1(nbIdxes[k], begin, end);
                for (; begin!=end; ++begin)
                {
                    if (!visitedFlags.insert(*begin).second) continue;

                    nbIdxes.push_back(*begin);
                }

                dispartIdx++;
                if ( dispartIdx==(eidx-sidx) )
                {
                    //新的邻接环
                    sidx = eidx;
                    eidx = nbIdxes.size();
                    dispartIdx = 0;

                    tmpRing--;
                    if (tmpRing < 1)
                    {
                        break;
                    }
                }
            }
            nbIdxes.erase(nbIdxes.begin());
        }

		/**查询面的1环 共面 邻接面
		*  @para[in] idx, 待处理顶点
		*  @para[out] begin，邻接迭代器
		*  @para[out] end，邻接迭代器
		*  @return[int] 邻接面数量
		*/
		inline const int f2feRing1(const int idx, std::vector<int>::const_iterator& begin, std::vector<int>::const_iterator& end) const
		{
			assert(m_faceSize>idx && idx >= 0);
			if (idx < 0 || idx >= m_faceSize)
			{
				Sn_Printf("f2feRing1: idx-%d illegal\n", idx);
			}
			begin = m_f2fe.begin() + m_ffeStart[idx];
			end = m_f2fe.begin() + m_ffeStart[idx + 1];
			return m_ffeStart[idx + 1] - m_ffeStart[idx];
		}

        /*获取顶点是否为边界点。true:边界点；false:内部点。顶点到顶点的邻接对中存在奇数对
        *  @para[in] idx, 待处理顶点
        *  @return[bool]，是否为边界
        *  NOTE:
        */
        inline const bool getVertexBoundaries(const int idx) const
        {
            assert(m_vertSize>idx && idx >= 0);
            return m_vBoundary[idx];
        }

        /*获取面片是否为边界点。只要面片中的任意一个点为边界点，则该面片为边界面片
        *  @para[in] idx, 待处理面片
        *  @return[bool]，是否为边界
        *  NOTE:
        */
        inline const bool getFaceBoundaries(const int idx) const
        {
            assert(m_faceSize>idx && idx >= 0);
            const BaseTriFace& face = m_mesh->get_face(idx);
            return (m_vBoundary[ face.vId[0] ] || m_vBoundary[ face.vId[1] ] || m_vBoundary[ face.vId[2] ]);
        }

        /*重置全部（或者部分）顶点访问标志
        *  @para[in]， idx, 0 <= idx < omp_get_max_threads
        */
        inline const void resetVertexVisitedFlags() const
        {
            m_vVisitFlag.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));
        }
        inline const void resetVertexVisitedFlags(const int idx) const
        {
            if (0 <= idx && idx < m_thMaxNum)
            {
                m_vVisitFlag[idx].assign(m_vertSize, -1);
            }
        }

        /*重置全部（或者部分）面片访问标志
        *  @para[in]， idx, 0 <= idx < omp_get_max_threads
        */
        inline const void resetFaceVisitedFlags() const
        {
            m_fVisitFlag.assign(m_thMaxNum, std::vector<int>(m_faceSize, -1));
        }
        inline const void resetFaceVisitedFlags(const int idx) const
        {
            if (0 <= idx && idx < m_thMaxNum)
            {
                m_fVisitFlag[idx].assign(m_faceSize, -1);
            }
        }
    };
*/


    //////////////////////////////////////////////////////////////////////////
    //RangeData邻接关系查找
    //RangeData的邻接关系是以CELL连接。
    //(0,0)--------------------->V,width
    //  |                 o
    //  |     4邻接点， o X o
    //  |                 o
    //  |
    //  |               o o o
    //  |      8邻接点  o X o
    //  |               o o o
    // \|/
    // U,height
    //点N环邻接点：v2vRingN，N=1,2...
    //点半径内邻接点：v2vRadius，radius>0
    //面N环邻接面：c2cRingN，N=1,2...
    //边界获取：getBoundaries
    //////////////////////////////////////////////////////////////////////////
    class RangeDataSearch
    {
    public:
        virtual ~RangeDataSearch(){}
        //RangeData为浅拷贝
        RangeDataSearch(const RangeData* range)
            :m_range(range),
            m_thMaxNum(omp_get_max_threads())
        {
            m_vertSize = int( m_range->get_vn());
            m_range->create_vertices_index_map(m_map);
            m_enableCFlag = char(1);
            m_isEnableVFlag = m_range->is_enable_vFlag();
            m_vVisitFlags.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));
            m_cVisitFlags.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));

#pragma region init_nb
            int u[8]={1, 0, -1,  0,   +1, -1, -1, 1};
            int v[8]={0, 1, 0 , -1,   -1, -1, +1, 1};
            memcpy(&(m_cNBU[0]), &(u[0]), 8*sizeof(int));
            memcpy(&(m_cNBV[0]), &(v[0]), 8*sizeof(int));

            int uu[4]={0, -1, 0, -1};
            int vv[4]={0, -1, -1, 0};
            memcpy(&(m_vNBU[0]), &(uu[0]), 4*sizeof(int));
            memcpy(&(m_vNBV[0]), &(vv[0]), 4*sizeof(int));

            //第2,5,8,11为8邻域
            int uuu[12]={1, 0, 1,   1, 0, 0,    0, 1, 1,    0, 1, 0};
            int vvv[12]={0, 1, 1,   0, 1, 0,    0, 1, 0,    0, 1, 1};
            memcpy(&(m_vSubNBU[0]), &(uuu[0]), 12*sizeof(int));
            memcpy(&(m_vSubNBV[0]), &(vvv[0]), 12*sizeof(int));
#pragma endregion
        }

    public:
        /**  获取所有或者指定顶点的邻接顶点，不包含本身
        *  @para[out] nbIdxes, 邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，邻接环数
        *  @para[in] thId，线程Id， 0=< thId < omp_get_max_threads()
        *  @para[in] is8NB，是否为8邻域， 默认值false
        *  @para[in] radius，邻域半径阀值，默认值-1.0。 radius<0，则忽略半径限制
        *  @return[void]
        *  NOTE：点(i)的4、8邻接点:只需要检查CELL。4邻域    ;      8邻域    
        *       (u,v)是否有效    ->顶点map(u+1,v),map(u,v+1);     map(u+1,v+1)
        *       (u-1,v-1)是否有效->顶点map(u,v-1),map(u-1,v);     map(u-1,v-1)
        *       (u-1,v)是否有效  ->顶点map(u-1,v),map(u,v+1);     map(u-1,v+1)
        *       (u,v-1)是否有效  ->顶点map(u,v-1),map(u+1,v);     map(u+1,v-1)
        *       同一个顶点，不能连续调用此函数两次；或者在第二次调用前先调用resetVertexVisitedFlags
        */
        const void v2vRingN(std::vector<int>& nbIdxes, const int idx, const int ring,
            const int thId,
            const bool is8NB=false, const float radius=-1.0) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize || ring < 1 || thId < 0 || thId >= m_thMaxNum)
            {
                Sn_Printf("v2vRingN: idx-%d,ring-%d,thId-%d illegal\n", idx, ring, thId);
                return;
            }

            const Scalar radius2 = radius*radius;
            const int height = m_range->get_height();
            const int width  = m_range->get_width();

            if (m_isEnableVFlag && m_range->get_vDeleted(idx))  return;

            int uC   = m_range->get_vUV(idx).u; //查询点U
            int vC   = m_range->get_vUV(idx).v; //查询点U
            int u    = uC;
            int v    = vC;
            int uNB  = 0;     //U方向邻接点u值
            int vNB  = 0;     //V方向邻接点v值
            int idNB = 0;     //邻接顶点id

            m_vVisitFlags[thId][idx] =  idx;
            nbIdxes.push_back(idx);

            for (int i = 0; i < nbIdxes.size(); ++i)
            {
                u = m_range->get_vUV(nbIdxes[i]).u;
                v = m_range->get_vUV(nbIdxes[i]).v;

                if (   abs(u-uC) >= ring
                    || abs(v-vC) >= ring
                    || (!is8NB && abs(u-uC)+abs(v-vC) >= ring) )  continue;

                for (int nbIdx = 0; nbIdx < 4; ++nbIdx)
                {
                    uNB = u + m_vNBU[nbIdx];
                    vNB = v + m_vNBV[nbIdx];
                    if( uNB>=0 && uNB<height && vNB>=0 && vNB<width
                        && (idNB=m_map(uNB,vNB))>=0
                        && (m_range->get_cellFlag(idNB)==m_enableCFlag) )
                    {
                        //cell有效
                        for (int snbIdx = 0; snbIdx < (is8NB?3:2); ++snbIdx)
                        {
                            uNB = u + m_vNBU[nbIdx] + m_vSubNBU[snbIdx + 3*nbIdx];
                            vNB = v + m_vNBV[nbIdx] + m_vSubNBV[snbIdx + 3*nbIdx];
                            if( (uNB>=0 && uNB<height && vNB>=0 && vNB<width
                                && (idNB=m_map(uNB,vNB))>=0) && (!m_isEnableVFlag || !m_range->get_vDeleted(idNB))
                                && (m_vVisitFlags[thId][idNB]!=idx)
                                && (radius < FLT_EPSILON || radius2>(m_range->get_vCoord(idx)-m_range->get_vCoord(idNB)).squaredNorm()))
                            {
                                //cell中2(或者3)个点是否未被删除
                                nbIdxes.push_back(idNB);
                                m_vVisitFlags[thId][idNB] = idx;
                            }
                        }// forsnbIdx
                    }
                }//for nbIdx
            }//while

            nbIdxes.erase(nbIdxes.begin());//删除本身
        }

        /**  获取所有或者指定顶点的邻接顶点，不包含本身
        *  @para[out] nbIdxes, 邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，邻接环数
        *  @para[in] is8NB，是否为8邻域， 默认值false
        *  @para[in] radius，邻域半径阀值，默认值-1.0。 radius<0，则忽略半径限制
        *  @return[void]
        *  NOTE：点(i)的4、8邻接点:只需要检查CELL。4邻域    ;      8邻域    
        *       (u,v)是否有效    ->顶点map(u+1,v),map(u,v+1);     map(u+1,v+1)
        *       (u-1,v-1)是否有效->顶点map(u,v-1),map(u-1,v);     map(u-1,v-1)
        *       (u-1,v)是否有效  ->顶点map(u-1,v),map(u,v+1);     map(u-1,v+1)
        *       (u,v-1)是否有效  ->顶点map(u,v-1),map(u+1,v);     map(u+1,v-1)
        */
        const void v2vRingN(std::vector<int>& nbIdxes, const int idx, const int ring,
            const bool is8NB=false, const float radius=-1.0) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize || ring < 1)
            {
                Sn_Printf("v2vRingN: idx-%d,ring-%d illegal\n", idx, ring);
                return;
            }

            const Scalar radius2 = radius*radius;
            const int height = m_range->get_height();
            const int width  = m_range->get_width();

            if (m_isEnableVFlag && m_range->get_vDeleted(idx))  return;

            int uC   = m_range->get_vUV(idx).u; //查询点U
            int vC   = m_range->get_vUV(idx).v; //查询点U
            int u    = uC;
            int v    = vC;
            int uNB  = 0;     //U方向邻接点u值
            int vNB  = 0;     //V方向邻接点v值
            int idNB = 0;     //邻接顶点id

            std::set<int>     visitedFlags;
            visitedFlags.insert(idx);
            nbIdxes.push_back(idx);

            for (int i = 0; i < nbIdxes.size(); ++i)
            {
                u = m_range->get_vUV(nbIdxes[i]).u;
                v = m_range->get_vUV(nbIdxes[i]).v;

                if (   abs(u-uC) >= ring || abs(v-vC) >= ring
                    || (!is8NB && abs(u-uC)+abs(v-vC) >= ring) )  continue;

                for (int nbIdx = 0; nbIdx < 4; ++nbIdx)
                {
                    uNB = u + m_vNBU[nbIdx];
                    vNB = v + m_vNBV[nbIdx];
                    if( uNB>=0 && uNB<height && vNB>=0 && vNB<width
                        && (idNB=m_map(uNB,vNB))>=0
                        && (m_range->get_cellFlag(idNB)==m_enableCFlag) )
                    {
                        //cell有效
                        for (int snbIdx = 0; snbIdx < (is8NB?3:2); ++snbIdx)
                        {
                            uNB = u + m_vNBU[nbIdx] + m_vSubNBU[snbIdx + 3*nbIdx];
                            vNB = v + m_vNBV[nbIdx] + m_vSubNBV[snbIdx + 3*nbIdx];
                            if( (uNB>=0 && uNB<height && vNB>=0 && vNB<width
                                && (idNB=m_map(uNB,vNB))>=0) && (!m_isEnableVFlag || !m_range->get_vDeleted(idNB))
                                && (radius < FLT_EPSILON || radius2>(m_range->get_vCoord(idx)-m_range->get_vCoord(idNB)).squaredNorm()))
                            {
                                if (!visitedFlags.insert(idNB).second) continue;

                                //cell中2(或者3)个点是否未被删除
                                nbIdxes.push_back(idNB);
                            }
                        }// forsnbIdx
                    }
                }//for nbIdx
            }//while

            nbIdxes.erase(nbIdxes.begin());//删除本身
        }

        /**  获取所有或者指定顶点的半径内邻接顶点，不包含本身
        *  @para[out] nbIdxes, 邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] thId，线程Id， 0=< thId < omp_get_max_threads()
        *  @para[in] radius，邻域半径阀值。 radius<0，则返回空
        *  @para[in] is8NB，是否为8邻域， 默认值false
        *  @return[void]
        *  NOTE：点(i)的8邻接点:只需要检查CELL:
        *       (u,v)是否有效    ->顶点map(u+1,v),map(u,v+1),map(u+1,v+1)
        *       (u-1,v-1)是否有效->顶点map(u,v-1),map(u-1,v),map(u-1,v-1)
        *       (u-1,v)是否有效  ->顶点map(u-1,v),map(u,v+1),map(u-1,v+1)
        *       (u,v-1)是否有效  ->顶点map(u,v-1),map(u+1,v),map(u+1,v-1)
        *       同一个顶点，不能连续调用此函数两次；或者在第二次调用前先调用resetVertexVisitedFlags
        */
        const void v2vRadius(std::vector<int>& nbIdxes, const int idx,
            const int thId,
            const float radius, const bool is8NB=false) const
        {
            if (radius <FLT_EPSILON) return;
            v2vRingN(nbIdxes, idx, m_range->get_height()+m_range->get_width(), thId, is8NB,  radius);
        }

        /**  获取所有或者指定顶点的半径内邻接顶点，不包含本身
        *  @para[out] nbIdxes, 邻接点
        *  @para[in] idx, 待处理顶点
        *  @para[in] radius，邻域半径阀值。 radius<0，则返回空
        *  @para[in] is8NB，是否为8邻域， 默认值false
        *  @return[void]
        *  NOTE：点(i)的8邻接点:只需要检查CELL:
        *       (u,v)是否有效    ->顶点map(u+1,v),map(u,v+1),map(u+1,v+1)
        *       (u-1,v-1)是否有效->顶点map(u,v-1),map(u-1,v),map(u-1,v-1)
        *       (u-1,v)是否有效  ->顶点map(u-1,v),map(u,v+1),map(u-1,v+1)
        *       (u,v-1)是否有效  ->顶点map(u,v-1),map(u+1,v),map(u+1,v-1)
        */
        const void v2vRadius(std::vector<int>& nbIdxes, const int idx,
            const float radius, const bool is8NB=false) const
        {
            if (radius <FLT_EPSILON) return;
            v2vRingN(nbIdxes, idx, m_range->get_height()+m_range->get_width(), is8NB,  radius);
        }

        /**  获取所有或者指定顶点(cell)的邻接CELLs
        *  @para[out] nbIdxes, 邻接CELL对应点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，邻接环数
        *  @para[in] thId，线程Id， 0=< thId < omp_get_max_threads()
        *  @para[in] is8NB，是否为8邻域
        *  @return[void]
        *  NOTE:   4邻接Cells:检查CELL(u,v-1)，(u-1,v)，(u+1,v)，(u,v+1)是否有效
        *          8邻接Cells:检查CELL(u,v-1)(u-1,v)(u+1,v)(u,v+1)(u-1,v-1), (u-1,v+1), (u+1,v+1), (u+1,v-1)是否有效
        *          同一个面，不能连续调用此函数两次；或者在第二次调用前先调用resetCellVisitedFlags
        */
        const void c2cRingN(std::vector<int>& nbIdxes, const int idx, const int ring,
            const int thId,
            const bool is8NB=false) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize || ring < 1 || thId < 0 || thId >= m_thMaxNum)
            {
                Sn_Printf("c2cRingN: idx-%d,ring-%d,thId-%d illegal\n", idx, ring, thId);
                return;
            }

            const int height = m_range->get_height();
            const int width  = m_range->get_width();
            const int maxThread = omp_get_max_threads();

            if (m_isEnableVFlag && m_range->get_vDeleted(idx))  return;

            int uC   = m_range->get_vUV(idx).u; //查询点U
            int vC   = m_range->get_vUV(idx).v; //查询点U
            int u    = uC;
            int v    = vC;
            int uNB  = 0;     //U方向邻接点u值
            int vNB  = 0;     //V方向邻接点v值
            int idNB = 0;     //邻接顶点id

            m_cVisitFlags[thId][idx] = idx;
            nbIdxes.push_back(idx);
            for (int i = 0; i < nbIdxes.size(); ++i)
            {
                u = m_range->get_vUV(nbIdxes[i]).u;
                v = m_range->get_vUV(nbIdxes[i]).v;

                if (   abs(u-uC) >= ring
                    || abs(v-vC) >= ring
                    || (!is8NB && abs(u-uC)+abs(v-vC) >= ring) )  continue;

                for (int nbIdx = 0; nbIdx < (is8NB?8:4); ++nbIdx)
                {
                    uNB = u + m_cNBU[nbIdx];
                    vNB = v + m_cNBV[nbIdx];

                    if ((uNB>=0&&uNB<height && vNB>=0&&vNB<width)
                        && (idNB=m_map(uNB, vNB))>=0 && m_enableCFlag==m_range->get_cellFlag(idNB)
                        && (m_cVisitFlags[thId][idNB] != idx) )
                    {
                        m_cVisitFlags[thId][idNB] = idx;
                        nbIdxes.push_back(idNB);
                    }
                }//for nbIdx
            }//while

            nbIdxes.erase(nbIdxes.begin());//删除本身
        }

        /**  获取所有或者指定顶点(cell)的邻接CELLs
        *  @para[out] nbIdxes, 邻接CELL对应点
        *  @para[in] idx, 待处理顶点
        *  @para[in] ring，邻接环数
        *  @para[in] is8NB，是否为8邻域
        *  @return[void]
        *  NOTE:   4邻接Cells:检查CELL(u,v-1)，(u-1,v)，(u+1,v)，(u,v+1)是否有效
        *          8邻接Cells:检查CELL(u,v-1)(u-1,v)(u+1,v)(u,v+1)(u-1,v-1), (u-1,v+1), (u+1,v+1), (u+1,v-1)是否有效
        */
        const void c2cRingN(std::vector<int>& nbIdxes, const int idx, const int ring,
            const bool is8NB=false) const
        {
            nbIdxes.clear();
            if (idx < 0 || idx >= m_vertSize || ring < 1)
            {
                Sn_Printf("c2cRingN: idx-%d,ring-%d illegal\n", idx, ring);
                return;
            }

            if (m_isEnableVFlag && m_range->get_vDeleted(idx))  return;

            const int height = m_range->get_height();
            const int width  = m_range->get_width();
            const int maxThread = omp_get_max_threads();
            int uC   = m_range->get_vUV(idx).u; //查询点U
            int vC   = m_range->get_vUV(idx).v; //查询点U
            int u    = uC;
            int v    = vC;
            int uNB  = 0;     //U方向邻接点u值
            int vNB  = 0;     //V方向邻接点v值
            int idNB = 0;     //邻接顶点id

            std::set<int>   visitedFlags;
            visitedFlags.insert(idx);
            nbIdxes.push_back(idx);

            for (int i = 0; i < nbIdxes.size(); ++i)
            {
                u = m_range->get_vUV(nbIdxes[i]).u;
                v = m_range->get_vUV(nbIdxes[i]).v;

                if (   abs(u-uC) >= ring
                    || abs(v-vC) >= ring
                    || (!is8NB && abs(u-uC)+abs(v-vC) >= ring) )  continue;

                for (int nbIdx = 0; nbIdx < (is8NB?8:4); ++nbIdx)
                {
                    uNB = u + m_cNBU[nbIdx];
                    vNB = v + m_cNBV[nbIdx];

                    if ((uNB>=0&&uNB<height && vNB>=0&&vNB<width)
                        && (idNB=m_map(uNB, vNB))>=0 && m_enableCFlag==m_range->get_cellFlag(idNB) )
                    {
                        if (!visitedFlags.insert(idNB).second) continue;
                        nbIdxes.push_back(idNB);
                    }
                }//for nbIdx
            }//while

            nbIdxes.erase(nbIdxes.begin());//删除本身
        }

        /**  获取顶点是否是边界
        *  @para[out] boundaries, 是否为边界
        */
        const void getBoundaries(std::vector<bool>& boundaries) const
        {
            CQPMETHOD;

            boundaries.assign(m_vertSize, false);

            //计算顶点的度
            std::vector<int> valence(m_vertSize, 0);
            for(int pIdx = 0; pIdx < m_vertSize; ++pIdx)
            {
                if(m_range->get_cellFlag(pIdx) == 0) continue;

                int u = m_range->get_vUV(pIdx).u;
                int v = m_range->get_vUV(pIdx).v;
                ++valence[m_map(u, v)];
                ++valence[m_map(u+1, v)];
                ++valence[m_map(u, v+1)];
                ++valence[m_map(u+1, v+1)];
            }

#pragma omp parallel for
            for(int pIdx = 0; pIdx < m_vertSize; ++pIdx)
            {
                //valence[i]==4表示该点为内部点
                boundaries[pIdx] = (valence[pIdx]!=4);
            }
        }

        /**  获取N环边界点，其它为0
        *  @para[out] boundaries, 是否为边界
        *  @para[int] borderNum, 边界宽度
        */
        const void getBoundaries(std::vector<int>& boundaries, const int borderNum) const
        {
            CQPMETHOD;

            boundaries.assign(m_vertSize, 0); //0代表没用使用，n代表距离边界距离n

            //计算顶点的度
            std::vector<int> valence(m_vertSize, 0);
            for(int i = 0; i < m_range->get_vn(); ++i)
            {
                if(m_range->get_cellFlag(i) == 0) continue;
                int u = m_range->get_vUV(i).u;
                int v = m_range->get_vUV(i).v;
                ++valence[m_map(u, v)];
                ++valence[m_map(u+1, v)];
                ++valence[m_map(u, v+1)];
                ++valence[m_map(u+1, v+1)];
            }//for i

            //查找边界点
            std::vector<int> process;
            for(int i = 0; i < m_vertSize; ++i)
            {
                if((!m_isEnableVFlag || !m_range->get_vDeleted(i)) && valence[i] != 4) 
                {
                    process.push_back(i);
                    boundaries[i] = 1;
                }
            }//for i

            int heigth = m_range->get_height();
            int width = m_range->get_width();
            for(int i = 0; i < process.size(); ++i)
            {
                int vId = process[i];
                int u = m_range->get_vUV(vId).u;
                int v = m_range->get_vUV(vId).v;
                if(boundaries[vId] == borderNum) continue;

                for(int j = 0; j < 4; ++j)
                {
                    int uu = u + m_cNBU[j];
                    int vv = v + m_cNBV[j];
                    if(uu < 0 || vv < 0 || uu >= heigth || vv >= width) continue;
                    if(m_map(uu, vv) == -1) continue;
                    if(m_isEnableVFlag && m_range->get_vDeleted(m_map(uu, vv))) continue;
                    if(boundaries[m_map(uu, vv)]) continue;

                    boundaries[m_map(uu, vv)] = boundaries[vId] + 1;
                    process.push_back(m_map(uu, vv));
                }//for j
            }//for i
        }

        /*重置全部（或者部分）顶点访问标志
        *  @para[in]， idx, 0 <= idx < omp_get_max_threads
        */
        const void resetVertexVisitedFlags() const
        {
            m_vVisitFlags.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));
        }
        const void resetVertexVisitedFlags(const int idx) const
        {
            if (0 <= idx && idx < m_thMaxNum)
            {
                m_vVisitFlags[idx].assign(m_vertSize, -1);
            }
        }

        /*重置全部（或者部分）面片访问标志
        *  @para[in]， idx, 0 <= idx < omp_get_max_threads
        */
        const void resetCellVisitedFlags() const
        {
            m_cVisitFlags.assign(m_thMaxNum, std::vector<int>(m_vertSize, -1));
        }
        const void resetCellVisitedFlags(const int idx) const
        {
            if (0 <= idx && idx < m_thMaxNum)
            {
                m_cVisitFlags[idx].assign(m_vertSize, -1);
            }
        }

    private:
        const RangeData *m_range;       //模型浅拷贝
        int             m_vertSize;     //模型顶点数量
        Eigen::MatrixXi m_map;          //像素点到顶点的映射矩阵
        char            m_enableCFlag;  //rangeCELL标志是否有有效
        bool            m_isEnableVFlag;//range顶点删除标志是否有效

        //CELL8邻接偏移量 注意前4个为4领接点
        int  m_cNBU[8];     //{1, 0, -1,  0,   +1, -1, -1, 1};
        int  m_cNBV[8];     //{0, 1, 0 , -1,   -1, -1, +1, 1};

        //顶点邻接偏移量
        int  m_vNBU[4];     //{0, -1, 0, -1};
        int  m_vNBV[4];     //{0, -1, -1, 0};
        //第2,5,8,11为8邻域
        int  m_vSubNBU[12]; //{1, 0, 1,     1, 0, 0,    0, 1, 1,     0, 1, 0};
        int  m_vSubNBV[12]; //{0, 1, 1,     0, 1, 0,    0, 1, 0,     0, 1, 1};

        int m_thMaxNum;//最大线程数量
        mutable std::vector<std::vector<int> > m_vVisitFlags;//顶点访问标志，大小m_thMaxNum
        mutable std::vector<std::vector<int> > m_cVisitFlags;//面片访问标志，大小m_thMaxNum
    };

	class SN3D_COMMON_CLASS UVSearch
	{
	public:
		UVSearch() : _valid(false), _h(0), _w(0), _pad(0) {}
		UVSearch(const size_t h, const size_t w, size_t pad = 0);

        /*!
         * @fn	template<typename UV> UVSearch::UVSearch(const size_t h, const size_t w, size_t pad, const std::vector<UV>& uvs);
         * @brief	构造UV查找结构
         * @tparam	UV	UV坐标结构类型
         * @param	h  	图像高度
         * @param	w  	图像宽度
         * @param	pad	计算预留边界（用于实现算法取邻近点时不越界）.
         * @param	uvs	顶点uv值
         */
        template<typename UV>
        UVSearch(const size_t h, const size_t w, size_t pad, const std::vector<UV>& uvs);
		~UVSearch();

		void set_size(const size_t h, const size_t w, const size_t pad = 0);

		template<typename UV>
		void set_uv(const std::vector<UV>& uvs);

		/*!
		 * @fn	bool UVSearch::create_map();
		 * @brief	创建uv到顶点id的映射，并判断uv是否合法
		 * @return	是否成功，如失败，说明有非法uv值
		 */
		bool create_map();

		inline int get_id(size_t u, size_t v) const { return _uvMap(u + _pad, v + _pad); }

		/*!
		 * @fn	int UVSearch::build_4nb(Eigen::MatrixXi& neighbor);
		 * @brief	构造4邻域查找表.
		 * @param [out]	neighbor	输出结果，每点一列.
		 * @return	0表示正常结束.
		 */
		int build_4nb(Eigen::MatrixXi& neighbor);

		/*!
		 * @fn	int UVSearch::build_8nb(Eigen::MatrixXi& neighbor);
		 * @brief	构造4邻域查找表.
		 * @param [out]	neighbor	输出结果，每点一列.
		 * @return	0表示正常结束.
		 */
		int build_8nb(Eigen::MatrixXi& neighbor);

		/*!
		 * @fn	int UVSearch::build_cell(Eigen::MatrixXi& cellId);
		 * @brief	构造逻辑cell
		 * @param [out]	cellId	输出结果.
		 * @return	0表示正常结束.
		 */
		int build_cell(Eigen::MatrixXi& cellId);

		inline bool is_valid() const { return _valid; }
	protected:
		Eigen::MatrixXi _uvMap;
		bool _valid;
	private:
		size_t _h;
		size_t _w;
		size_t _pad;
		std::vector<unsigned short> _uvs;

	};

	template<typename UV>
	void UVSearch::set_uv(const std::vector<UV>& uvs)
	{
		size_t v_num2 = uvs.size() * 2;
		_uvs.resize(v_num2);
		for (size_t i = 0; i < v_num2; i += 2)
		{
			size_t vid = i / 2;
			_uvs[i] = uvs[vid].u + _pad;
			_uvs[i + 1] = uvs[vid].v + _pad;
		}
	}

    template<typename UV>
    UVSearch::UVSearch(const size_t h, const size_t w, size_t pad, const std::vector<UV>& uvs)
    {
        set_size(h, w, pad);
        set_uv(uvs);
        create_map();
    }

}//namespace

#endif //SN3D_ALGORITHM_COMMON_NEAREST_SEARCH_H
