#ifndef ALGORITHM_CUT_NEIGHBORS_H
#define ALGORITHM_CUT_NEIGHBORS_H

#include "../InterFaces/IGroupCut.h"
#include "../RegistrationObject.h"
#include "../InterFaces/IFinder.h"

	class IFinder;

	class CutNeighbors : public RegistrationObject, public IGroupCut
	{
	public:
		CutNeighbors(RegistrationObject* parent = nullptr);
		/*---------------------implement of IGroupCut-------------------------*/
		bool is_cutted(int groupId1, int groupId2) override;
		bool update(IGrouper* grouper, IRunningPairs* pairs) override;
		/*---------------------end implement of IGroupCut-------------------------*/

		const std::vector<std::vector<bool>>& gflags() const{ return m_gFlags; };
		int cut_size(){ return m_cutSize; }

		static void cut(
			std::vector<std::vector<bool>>& cutFlag, 
			int gSz, 
			const std::vector<std::vector<int>>& groupToGroup,
			const std::vector<std::vector<bool>>& gFlags,
			const std::vector<std::vector<bool>>& canBeCut);

		static bool need_cut(int g1,
			int g2,
			int g3,
			int& g4,
			const std::vector<int>& vec1,
			const std::vector<int>& vec2,
			const std::vector<int>& vec3,
			const std::vector<std::vector<bool>>& gFlag,
			const std::vector<std::vector<bool>>& cutFlag);
	protected:
		virtual void flush_flag(const std::vector<int>& sToG,
			int groupSz,
			IRunningPairs* pairs,
			std::vector<std::vector<int>>& groupToGroup,
			std::vector<std::vector<bool>>& flags);
		virtual bool can_be_cut(int g1, int g2) { return true; }

	private:
		std::vector<std::vector<bool>> m_flags;		//< is_cutted的数据源
		std::vector<std::vector<bool>> m_canBeCut;	//< is_cutted的数据源

		//buf
		std::vector<int> m_surfToGroup;
		std::vector<std::vector<bool>> m_gFlags;
		std::vector<std::vector<int>> m_groupToGroup;
		bool m_loged = false;
		int m_cutSize = 0;
	};

	class CutNeighborsForDental : public CutNeighbors
	{
	public:
		CutNeighborsForDental(IFinder* finder, RegistrationObject* parent = nullptr);
		
	protected:
		void flush_flag(const std::vector<int>& sToG,
			int groupSz,
			IRunningPairs* pairs,
			std::vector<std::vector<int>>& groupToGroup,
			std::vector<std::vector<bool>>& flags) override;

	private:
		IFinder* m_finder = nullptr;
	};

	class CutNeighborsForRegBaseSLAM : public CutNeighbors
	{
	public:
		CutNeighborsForRegBaseSLAM(std::function<bool(int,int,FinderBuffer&, std::vector<double>&,IFinder::Output&)> connectCheck, RegistrationObject* parent = nullptr);
	protected:
		void flush_flag(const std::vector<int>& sToG,
			int groupSz,
			IRunningPairs* pairs,
			std::vector<std::vector<int>>& groupToGroup,
			std::vector<std::vector<bool>>& flags) override;

	private:
		std::function<bool(int, int, FinderBuffer&, std::vector<double>&, IFinder::Output&)> connectCheck;
	};

	class CutNeighborsWithKey : public CutNeighbors
	{
	public:
		CutNeighborsWithKey(
			std::function<bool(int, int, FinderBuffer&, std::vector<double>&, IFinder::Output&)> connectCheck,
			const std::vector<int>& keys,
			RegistrationObject* parent = nullptr);
	protected:
		void flush_flag(const std::vector<int>& sToG,
			int groupSz,
			IRunningPairs* pairs,
			std::vector<std::vector<int>>& groupToGroup,
			std::vector<std::vector<bool>>& flags) override;
		bool can_be_cut(int g1, int g2) override;

	private:
		std::function<bool(int, int, FinderBuffer&, std::vector<double>&, IFinder::Output&)> connectCheck;
		std::vector<int> _keys;
		std::vector<bool> _isKeyG;
	};

#endif // ALGORITHM_CUT_NEIGHBORS_H
