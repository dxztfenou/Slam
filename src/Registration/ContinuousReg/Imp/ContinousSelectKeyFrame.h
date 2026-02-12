#ifndef CONTINOUS_SELECT_KEYFRAME_H
#define CONTINOUS_SELECT_KEYFRAME_H

#include <Eigen/Core>
#include <RigidMatrix.h>
#include <map>
#include <vector>

	class RangeImage;

	/**
	 * @brief 负责在持续配准场景中抽取/维护关键帧的辅助类。
	 *
	 * 输入是一系列 RangeImage 以及它们的 seed 采样信息，
	 * 类内部通过种子点的空间覆盖度来判断是否需要新增关键帧，
	 * 并建立普通帧到关键帧的对应关系。
	 */
	class ContinousSelectKeyframe
	{
		struct Data
		{
			enum
			{
				NOT_INIT = 0,   ///< 尚未标记（等待被判断）
				KEY_FRAME,      ///< 已确定为关键帧
				NORMAL_FRAME    ///< 普通帧 / 已删除帧
			};

			explicit Data(std::shared_ptr<RangeImage> data)
				:data(data)
			{
			}

			void clear()
			{
				map = Eigen::MatrixXi();
				data = nullptr;
			}

			float meanDis = 0;                      ///< 邻近 seeds 的平均间距，用于 KD-tree 查询半径
			char flag = NOT_INIT;                   ///< 当前帧标签
			std::vector<Eigen::Vector3f> seeds;     ///< 采样得到的种子点（世界系）
			Eigen::MatrixXi map;                    ///< RangeImage 内部像素 -> 顶点索引映射
			std::shared_ptr<RangeImage> data;       ///< 原始数据（可能被清理）
			RigidMatrix deltaRt;                    ///< 当前帧到全局的增量 RT（用于映射 seeds）
			Eigen::Vector3f center;                 ///< 点云几何中心（世界系）
			float radius = 0;                       ///< 点云最大半径（bounding sphere）
			std::vector<int> correspondingIds;      ///< 对应的关键帧列表（按优先级排序）
		};
	public:
		/**
		 * @brief 添加/更新帧数据，内部会自动生成 seeds 与 bounding 信息。
		 */
		void set_frame(int id, std::shared_ptr<RangeImage> data);

		/**
		 * @brief 添加/更新帧数据，同时复用外部生成的 map/center/radius。
		 */
		void set_frame(int id, std::shared_ptr<RangeImage> data, Eigen::MatrixXi map, Eigen::Vector3d center, double radius);

		/**
		 * @brief 更新指定帧的增量 RT，使 seeds 能投影到最新位置。
		 */
		void update_delta_rt(int id, RigidMatrix);

		/**
		 * @brief 关键帧筛选主流程。isConnect 用于判断帧间可连通性（例如是否在同一片区）。
		 */
		void select(std::function<bool(int, int)> isConnect);

		/// @brief 返回当前所有关键帧的索引
		std::vector<int> keyframes();

		/// @brief 查询普通帧对应的关键帧（若是关键帧返回 -2）
		int corresponding_keyframe(int id);

		/**
		 * @brief 统计每个帧独立贡献的 seed 数量。
		 *        仅统计“当前帧新增”的种子，结果可用于可视化或调参。
		 */
		std::vector<int> cal_frame_contribute();
		
		/// @brief 当前缓存的帧数量
		int data_size();

		// Seed 可视化调试：开启后每次 select() 会保存 globalSeeds 与 frameToSeedIds
		void set_debug_dump_seeds(bool enable);
		const std::vector<Eigen::Vector3f>& get_debug_global_seeds() const;
		const std::map<int, std::vector<int>>& get_debug_frame_to_seed_ids() const;
		void set_min_seed_z_thre(double thre){ m_minSeedZThre = thre; }
	private:
		/// @brief 生成 frame->seedId 映射：每个 seed 对应唯一的全局 ID
		std::map<int, std::vector<int>> gen_frame_to_seed();

	private:
		std::vector<Data> m_datas; ///< 所有帧的缓存池（按 id 下标）

		bool m_debugDumpSeeds = false;
		std::vector<Eigen::Vector3f> m_debugGlobalSeeds;
		std::map<int, std::vector<int>> m_debugFrameToSeedIds;
		double m_minSeedZThre = 0.0;
	};

#endif
