#ifndef ALGORITHM_ELEMENT_BASED_GENERATOR_H
#define ALGORITHM_ELEMENT_BASED_GENERATOR_H

#include "../InterFaces/IRegistration.h"
#include "../RegistrationObject.h"
#include <Eigen/Sparse>
#include <map>
#include <unordered_map>
#include <set>
#include "../DebugHelper/DumpDataStructure.h"
#include <AlignedStruct.h>
#include "../InterFaces/IFinder.h"

	class IGroupCut;
	class IGrouper;

	/**	@brief			以帧之间关系为基础单位，并行计算每一对帧的矩阵(计算的对应点不保存)，之后再映射到总矩阵的矩阵生成器
	*	@note			内部使用稀疏矩阵，如果需要更高的精度不宜使用这个实现
	*	@note			规模较小时，使用这个矩阵生成器可能会影响效率，待测试
	*/
	class ElementBasedRegistration : public RegistrationObject, public IRegistration
	{
	public:
		class IRelationTip
		{
		public:
			virtual ~IRelationTip() {}
			virtual bool is_fine(int siteId) = 0;
			virtual bool need_use_p2p_dis(int s1, int s2, double err, double& coef) = 0;
		};
		class ICorrPointCallBack
		{
		public:
			virtual ~ICorrPointCallBack(){}
			virtual void deal_with_corr_point(
				int sId,
				int dId,
				int bufferId,
				int iterTime,
				const AlignedVecForAvx<Eigen::Vector4d>& sp,
				const AlignedVecForAvx<Eigen::Vector4d>& dp,
				const AlignedVecForAvx<Eigen::Vector4d>& dn) = 0;
			virtual void set_buffer_size(int size, bool reset) = 0;
			virtual void start_next() = 0;
		};

		struct Option
		{
			bool boost = true;				// 是否使用tbb
			bool balancedWeight = true;		// 是否平衡标志点和非标志点之间的权重
			bool useLenWeight = false;		// 是否使用距离作为权重
			double lenThre = 0.5;			// 上一个变量使用的阈值
			double refRate = 0.3;			// 如果balancedWeight，则标志点所占的权重(相对于点云)
			bool dump = false;				// 只在调试时使用
			bool dumpCorrPoint = true;		// 输出对应点
			bool dumpRefCorrPointOnly = false;// 只输出ref对应点
			bool foreOneRegion = false;
			std::string dumpPath;			// dump路径
			int startCounter = 0;
			bool enableRefCheck3 = true;
			double dampingCoef = 0;

			bool bDentalScanning = false;
			bool hasEditFrame = false;
			float editFrameThre = 0;
		};

		// 描述每一个帧对所得到的结果
		struct BufferData
		{
			Eigen::Matrix<double, 6, 6> AMats[3];
			Eigen::Matrix<double, 6, 1> BMats[2];
			double err;					// note 是总误差
			double weight;
			bool valid;
		};

		struct BufferCap
		{
			BufferCap()
			{
				_null.valid = false;
				_null.weight = 0;
				_null.err = 0;
			}
			BufferData& get_data(int id)
			{
				auto t = transfer[id];
				if (t < 0)
					return _null;
				return data[t];
			}
			BufferData _null;
			std::vector<BufferData> data;
			std::vector<int> transfer;
			std::vector<int> runningOrder;
			std::vector<int> runningClass;
			int maxSize = 0;
			void clear() { 
				maxSize = 0;
				data.clear(); 
				transfer.clear();
				runningOrder.clear();
				runningClass.clear();
			}
		};

		// unorderedmap需要
		struct localHash
		{
			size_t operator()(const std::pair<int, int>& _Keyval) const
			{
				return ihash(_Keyval.first + _Keyval.second);
			}
			std::hash<int> ihash;
		};
		
		// 矩阵缓存定义，Ex存在是因为这个生成器支持多通的场景
		struct MatBuf
		{
			Eigen::SparseMatrix<double> AMat0;
			Eigen::MatrixXd BMat0;
			std::vector<Eigen::SparseMatrix<double>> AMatEx;
			std::vector<Eigen::MatrixXd> BMatEx;
		};

		ElementBasedRegistration(Option opt, RegistrationObject* parent = 0);

		/**	@brief
		 *	@param[in]		grouper				可获取分组信息和中心点信息;会动态更新
		 *	@param[in]		runningPairs		找点对限制在ruunintPairs，注意值是帧号，而不是组好;会动态更新
		 *	@param[in]		groupCut			图简化
		 *	@param[in]		parser				点对获取
		 *	@param[in]		fixedGroupId		固定组
		 *	@return			int
		 */
		int set_data(
			IGrouper* grouper,
			IRunningPairs* runningPairs,
			IGroupCut* groupCut,
			IFinder* parser,
			int fixedGroupId);

		/*------------------------------ override --------------------------------*/
		/**	@brief			找点->计算矩阵和误差->建立稀疏矩阵->求解
		 *	@param[out]		err					误差
		 *	@param[out]		connections			组之间的联系。如果存在多通，则fixed取最小id随机的
		 *	@param[in]		solver				求解器，0表示默认
		 *	@tip			1.出于性能考虑，err是用上一次迭代的RTs计算的，请知悉。
							2.RTs对应的是site的数量。并且，RTs的初始值认为是有效的，这与其他的API有所不同
	  	 *	@return			int
		 */
		int solve_once(double& err, IMatSolver* solver, std::vector<std::vector<int>>& regions) override;

		/**	@brief			找点->计算误差。在需要计算最后一次误差时调用，可计算最终误差，但是可能会很耗时。(非最后一次请调用solve_once)
		 *	@param[out]		err					误差
		 *	@tip			1.出于性能考虑，err是用上一次迭代的RTs计算的，请知悉。
		 *	@return			int
		 */
		int calculate_error(double& err) override;

		/**	@brief			设置进度回掉
		*	@param[in]		pCallBack			回掉对象。注意：calculate_error、solve_once均会回掉0.0到1.0区间的进度
		*	@return			int					非0表示失败
		*/
		int set_process_callback(RegProcessCallBack* pCallBack) override;
		void dump_cloud() override;
		std::string reg_type_name() override { return "ElementBasedRegistration"; }
		/*------------------------------ end override --------------------------------*/

		/**	@brief			设置是否需要知道需要更新
		 */
		void set_update_quest_func(std::function<void(bool)> updateQuest);
		void set_corr_point_call_back(ICorrPointCallBack*);
		void set_chain_flag(std::function<bool(int, int)>);
		void set_interrupt_func(std::function<bool(void)> interrup);
		void set_AMat_call_back(std::function<void(Eigen::SparseMatrix<double>&)> cb) { m_AMatCB = cb; }

		void set_IRelationTip(IRelationTip* p) { m_pIRelationTip = p; }
	protected:
		// 生成帧到组的关系
		void gen_site_to_group(std::vector<int>&);
		/**	@brief			计算矩阵 AMat * X = BMat
		*	@param[out]		AMat				A矩阵，出于效率考虑，这是个上三角矩阵
		*	@param[out]		BMat				B矩阵
		*	@param[out]		errValue			误差
		*	@warning		一旦开始调用该api，不要再修改任何参数
		*	@return			int
		*/
		int get_A_and_B_Mat(MatBuf& buf, double& errValue, std::vector<std::vector<int>>& regions, std::vector<int>& fixed);

		/**	@brief			从矩阵求解结果回复RT
		*	@param[in]		XMat				求解结果
		*	@param[out]		rigids
		*	@return			void
		*/
		int get_rigid(const Eigen::MatrixXd& XMat, std::vector<RigidMatrix>& rigids, std::vector<int>& region, int fixedGroup);

		/// 清楚成员
		void clear();
		/// 生成m_coefbuffer
		int gen_mat();
		/// regions 是输出
		int check(std::vector<std::vector<int>>& regions);

	protected:
		std::function<void(Eigen::SparseMatrix<double>&)> m_AMatCB;
		std::function<bool(void)> m_interrupt;
		Option opt;
		bool m_bValid = false;									//< 是否已初始化
		IGrouper* m_grouper = nullptr;							//< 分组信息
		IGroupCut* m_groupCut = nullptr;						//< 图简化
		IFinder* m_finder = nullptr;							//< parser
		IRunningPairs* m_runnint_pairs = nullptr;				//< 限制
		RegProcessCallBack* m_pCallBack = nullptr;				//< 进度回掉
		int m_fixedGroup = 0;									//< 固定的组
		int m_innerCounter = 0;
		/*------------------------ buffer --------------------------*/
		BufferCap m_buffer;						//< buffer
		FinderBuffer m_finderBuf;

		MatBuf m_matBUf;
		Eigen::MatrixXd m_XMat;
		//buffer used in get_A_and_B_Mat
		std::unordered_map<std::pair<int, int>, int, localHash> m_mapIndex;
		std::vector<double> m_doubleBuf;
		std::vector<Eigen::Triplet<double>> m_trips;
		bool m_needRegen = true;
		std::set<std::pair<int, int>> m_runtimeFilteredGroupPairs;
		std::set<std::pair<int, int>> m_runtimeDownweightedGroupPairs;
		std::map<std::pair<int, int>, int> m_runtimeQualityEvidenceHits;
		bool m_runtimeQualityEvidenceInitialized = false;

		RegistrationTest::Scnene sc;//debug
		std::function<void(bool)> updateQuest;
		ICorrPointCallBack* m_pCorrPointCallBack = nullptr;
		std::function<bool(int, int)> m_chainFunc;
		IRelationTip* m_pIRelationTip = nullptr;
	};


#endif
