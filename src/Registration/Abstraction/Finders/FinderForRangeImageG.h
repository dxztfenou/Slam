#ifndef ALGORITHM_FINDER_FOR_RANGE_IMAGEG_H
#define ALGORITHM_FINDER_FOR_RANGE_IMAGEG_H

#include "FinderForRangeImage.h"


	class IGrouper;
	class RangeImage;
	class IDeleteAble;

	// 对RangeImage找点的封装（不使用AVX版本）
	class FinderForRangeImageG : public FinderForRangeImage
	{
	public:
		struct Flag
		{
			void resize(int k);
			int n = 0;
			std::vector<int64_t> flag;
		};
		struct PointWithId
		{
			Eigen::Vector3f p;
			Eigen::Vector3f n;
			float aiW;
			int id;
		};

		//考虑到RangeImage含有带id标志点成员，useRefPoint默认开启
		FinderForRangeImageG(RegistrationObject* parent = nullptr, bool useRefPoint = true, bool useRefPointNoId = false, bool useCloud = true);

		void use_global_point(bool b = true);
		bool is_use_global_point();
		void use_radius_filter(bool b = true);
		void set_init_radius(double r);		
		void set_max_num(int n){ maxGlobalNum = n; }
		void set_used_frames(const std::vector<int>& key);
		void set_seed_frames(const std::vector<int>& seeds);

		void update_min_corr_num(int n);
		int update_delta_rt(int frameid, const RigidMatrix& deltaRt) override;
		int set_rt(int frameid, const RigidMatrix& rt) override;

		/*---------------------implement of IFinder-------------------------*/
		bool has_connection(int site1, int site2) override;
		int get_corr_points_d(int siteid1, int siteid2, CorrPointType t, IFinder::Output& datas, FinderBuffer& pbuffer) override;
		int init_corr_points() override;
		/*---------------------end implement of IFinder-------------------------*/
		std::vector<std::vector<PointWithId>>& farame_set(){ return _frameSet; }

		void use_balance_weight(bool v);

	private:
		//data for fast_get_corr_point
		std::vector<PointWithId> _globalSet;				//全局点
		std::vector<Eigen::Matrix<uint64_t, 3, 1>> _idxs;
		std::vector<std::vector<PointWithId>> _frameSet;	//每一帧
		int maxGlobalNum;
		std::vector<Flag> _fastCompareFlag;
		std::vector<std::vector<uint16_t>> _globalToLocal;
		std::vector<double> _globalCovers;
		std::vector<double> _balanceWeight;

	protected:
		bool m_useGlobal = false;
		bool m_radiusFilter = false;
		double m_initRadius = 6.0;
		bool m_needUpdate = true;
		std::vector<int> _key;
		std::vector<int> _seeds;
		std::shared_ptr<IDeleteAble> _cubinBuf;
		bool m_useBalanceWeight = false;
	};


#endif 

