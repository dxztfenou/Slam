#pragma once
#include "Octree.hpp"
#include "MCDataDefines.h"
#include <Eigen/Core>
#include <OpenMesh/Core/IO/MeshIO.hh>
#include <OpenMesh/Core/Mesh/TriMesh_ArrayKernelT.hh>
#include <tbb/concurrent_vector.h>
#include <tbb/concurrent_unordered_map.h>
#include <tbb/enumerable_thread_specific.h>
#include <tuple>
#include <vector>
#include <unordered_set>
#include <utility>
#include <fstream>
#include <cmath> // for std::round
#include "SlamInterface.h"
#include "Log.h"

struct MeshInfo
{
	std::vector<Eigen::Vector3f> m_Vertexs;//顶点
	std::vector<Eigen::Vector3f> m_VertexsColor;//顶点颜色
	std::vector<Eigen::Vector3f> m_VertexsNormals; //顶点法向量

	std::vector<Eigen::Vector3i> m_Indices;//面索引
};

struct VertFace
{
	std::vector<float> m_Vertexs;//顶点
	std::vector<float> m_VertexsColor;//顶点颜色
	std::vector<unsigned int> m_Indices;//面索引
};

struct GridCoord
{
	int _x = 0;
	int _y = 0;
	int _z = 0;

	GridCoord() = default;
	GridCoord(int x, int y, int z) : _x(x), _y(y), _z(z) {}

	bool operator==(const GridCoord& other) const noexcept {
		return _x == other._x && _y == other._y && _z == other._z;
	}

	bool operator<(const GridCoord& other) const noexcept {
		if (_x != other._x) return _x < other._x;
		if (_y != other._y) return _y < other._y;
		return _z < other._z;
	}

	friend std::ostream& operator<<(std::ostream& os, const GridCoord& c) {
		os << "(" << c._x << "," << c._y << "," << c._z << ")";
		return os;
	}

	inline int ToLinearIndex(int dimX, int dimY) const {
		return (_z * dimY + _y) * dimX + _x;
	}

	bool operator!=(const GridCoord& other) const noexcept {
		return !(*this == other);
	}
};

struct GridCoordHash
{
	size_t operator()(const GridCoord& gc) const noexcept
	{
		size_t h1 = std::hash<int>{}(gc._x);
		size_t h2 = std::hash<int>{}(gc._y);
		size_t h3 = std::hash<int>{}(gc._z);
		return h1 ^ (h2 << 1) ^ (h3 << 2);
	}
};

struct ChunkMesh
{
	VertFace  vf;
	GridCoord gc;

	MeshInfo mi;
};

struct ChunkAdtMesh
{
	mastercontrol::AdtMesh mesh;
	int     index = -1;
};

struct MeshBlock
{
	VertFace mergedVF;

	std::unordered_map<GridCoord, ChunkMesh, GridCoordHash> chunkMap;

	bool needRefresh = false;

	size_t coordCount = 0;

	void resetRefreshFlag() { needRefresh = false; }

	void clear() {
		mergedVF.m_Vertexs.clear();
		mergedVF.m_Indices.clear();
		chunkMap.clear();
		coordCount = 0;
		needRefresh = false;
	}
};

template<class LeafData>
class RealtimeMarchingCubes
{
public:
	class MeshForParall
	{
	public:
		MeshForParall(RealtimeMarchingCubes<LeafData>* parent) : m_Parent(parent) {}

        mastercontrol::ScanChunkMesh GetChunkColorMesh(bool mergeVertices = false,
            bool fullSnapshot = false, bool emitEmptyBlocks = false);
	private:
		RealtimeMarchingCubes<LeafData>* m_Parent;
	};

public:
	RealtimeMarchingCubes();
	~RealtimeMarchingCubes();

	void Reset();
	void Clean();

	//--- 增量更新MC重建 ---
	void GetShowDataChunkColorMesh(Octree<LeafData>& octreeObject,
		tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged,
        bool isDebug = 0, bool removeInvalidCells = false);

	void GetShowDataOctreeMeshData(Octree<LeafData>& octreeObject,
		std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);

	void GetShowDataforSave(Octree<LeafData>& octreeObject,
		std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);

	int GetCountOfSparseVoxelAtDepth(Octree<LeafData>& octreeObject, int target_depth, float weight_threshold);

private:
	// 向下取整整除（处理负坐标分块正确性），b > 0
	static inline int FloorDiv(int a, int b) noexcept
	{
		int q = a / b;
		int r = a % b;
		if (r != 0 && ((a < 0) != (b < 0))) --q;
		return q;
	}

	inline GridCoord GridToBlockCoord(const GridCoord& gc) const noexcept
	{
		return GridCoord(
			FloorDiv(gc._x, _blockSize),
			FloorDiv(gc._y, _blockSize),
			FloorDiv(gc._z, _blockSize)
		);
	}

public:
	// --- block id (空间划分) ---
	// 一个 block 覆盖 (_blockSize)^3 个 voxel；默认 22^3=10648，约等于 10000
	int getBlockId(const GridCoord& gc)
	{
		const GridCoord blockCoord = GridToBlockCoord(gc);

		auto iter = _gc_blockid_map.find(blockCoord);
		if (iter == _gc_blockid_map.end())
		{
			const int id = _blockid++;
			_gc_blockid_map.emplace(blockCoord, id);
			return id;
		}
		return iter->second;
	}

	int	GetMeshBlockCount() { return (int)_meshBlocks.size(); }

	mastercontrol::MeshData GetShowDataFullOctreeMesh(Octree<LeafData>& octreeObject, bool isDebug = 0);

private:
	VertFace			 m_MeshVF;
	int _meshBlockNum = 0;

	std::unique_ptr<std::mutex> m_Mutex;
	std::unique_ptr<std::mutex> m_BlockMutex;

	std::unordered_map<size_t, MeshBlock> _meshBlocks;

	// 旧的策略用到该常量；现在改为空间分块后不再依赖，但保留也无害
	static constexpr size_t MAX_COORDS_PER_BLOCK = 10000;

	// 新增：空间 block 尺寸（单位：voxel）
	// 22^3 = 10648，最接近 10000
	int _blockSize = 22;

	struct ThreadLocalMesh {
		std::vector<float> vertices;
		std::vector<unsigned int> indices;
	};

	std::unordered_map<GridCoord, ChunkMesh, GridCoordHash> _allChunks;

	int	   _blockid = 0;
	int    _block_grid_count = 0; // 旧逻辑计数；现在不再使用，但保留字段避免大范围改动

	// 注意：key 现在是 blockCoord（不是 voxelCoord）
	std::unordered_map<GridCoord, int, GridCoordHash> _gc_blockid_map;
};

//--- MeshForParall ---
template<class LeafData>
mastercontrol::ScanChunkMesh RealtimeMarchingCubes<LeafData>::MeshForParall::GetChunkColorMesh(
    bool mergeVertices, bool fullSnapshot, bool emitEmptyBlocks)
{
	mastercontrol::ScanChunkMesh scanChunkMesh;
	if (!m_Parent) return scanChunkMesh;
	std::lock_guard<std::mutex> lock(*m_Parent->m_BlockMutex);

	std::vector<std::pair<int, MeshBlock*>> blocks;
	blocks.reserve(m_Parent->_meshBlocks.size());
	for (auto& kv : m_Parent->_meshBlocks) {
		blocks.emplace_back((int)kv.first, &kv.second);
	}

	const float quantizeScale = 1e5f;

	struct VertexKey
	{
		int x, y, z;
		Eigen::Vector3f color;
		bool operator==(const VertexKey& other) const
		{
			return x == other.x && y == other.y && z == other.z &&
				(color - other.color).cwiseAbs().maxCoeff() < 1e-3f;
		}
	};

	struct VertexKeyHash
	{
		std::size_t operator()(const VertexKey& k) const noexcept
		{
			std::size_t h1 = std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 1);
			std::size_t h2 = std::hash<int>()(k.z) ^ (std::hash<int>()((int)(k.color[0] * 255)) << 1);
			return h1 ^ (h2 << 1);
		}
	};

	tbb::concurrent_unordered_map<
		int,
		std::tuple<std::vector<Eigen::Vector3f>,  // verts
		std::vector<Eigen::Vector3f>,  // colors
		std::vector<Eigen::Vector3f>,  // normals
		std::vector<Eigen::Vector3i>>  // tris
		> parallel_map;

	tbb::parallel_for(size_t(0), blocks.size(), [&](size_t i)
		{
			auto [blockId, meshBlock] = blocks[i];
            if (!meshBlock) return;
            if (meshBlock->chunkMap.empty())
            {
                if (emitEmptyBlocks && !fullSnapshot && meshBlock->needRefresh)
                    parallel_map.insert({ blockId, mastercontrol::MeshData{} });
                meshBlock->needRefresh = false;
                return;
            }

            if (meshBlock->needRefresh || fullSnapshot)
			{
				std::tuple<std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3i>> mesh;

				auto& verts = std::get<0>(mesh);
				auto& colors = std::get<1>(mesh);
				auto& normals = std::get<2>(mesh);
				auto& tris = std::get<3>(mesh);

				verts.reserve(4096);
				colors.reserve(4096);
				normals.reserve(4096);
				tris.reserve(4096);

				std::unordered_map<VertexKey, int, VertexKeyHash> vertMap;
				vertMap.reserve(8192);

				auto quantize = [&](const Eigen::Vector3f& v) -> Eigen::Vector3i {
					return Eigen::Vector3i(
						static_cast<int>(std::round(v.x() * quantizeScale)),
						static_cast<int>(std::round(v.y() * quantizeScale)),
						static_cast<int>(std::round(v.z() * quantizeScale))
					);
					};

				for (auto& [gc, chunk] : meshBlock->chunkMap)
				{
					for (size_t j = 0; j < chunk.mi.m_Indices.size(); j++)
					{
						const Eigen::Vector3i& triIdx = chunk.mi.m_Indices[j];
						Eigen::Vector3i newTri;

						for (int k = 0; k < 3; ++k)
						{
							const Eigen::Vector3f& pos = chunk.mi.m_Vertexs[triIdx[k]];
							const Eigen::Vector3f& col = chunk.mi.m_VertexsColor[triIdx[k]];
							const Eigen::Vector3f& nrm = chunk.mi.m_VertexsNormals[triIdx[k]];

							int idx;
							if (mergeVertices)
							{
								Eigen::Vector3i q = quantize(pos);
								VertexKey key{ q.x(), q.y(), q.z(), col };
								auto it = vertMap.find(key);
								if (it == vertMap.end())
								{
									idx = static_cast<int>(verts.size());
									vertMap.emplace(key, idx);
									verts.emplace_back(pos);
									colors.emplace_back(col);
									normals.emplace_back(nrm);
								}
								else
								{
									idx = it->second;
									normals[idx] += nrm;
								}
							}
							else
							{
								idx = static_cast<int>(verts.size());
								verts.emplace_back(pos);
								colors.emplace_back(col);
								normals.emplace_back(nrm);
							}

							newTri[k] = idx;
						}

						tris.emplace_back(newTri);
					}
				}

				// 法线归一化
				for (auto& n : normals)
					n.normalize();

				parallel_map.insert({ blockId, std::move(mesh) });
				meshBlock->needRefresh = false;
			}
		});

	for (auto& kv : parallel_map) {
		scanChunkMesh.emplace(kv.first, std::move(kv.second));
	}

	return scanChunkMesh;
}

//--- RealtimeMarchingCubes ---
template<class LeafData>
RealtimeMarchingCubes<LeafData>::RealtimeMarchingCubes() {
	m_Mutex = std::make_unique<std::mutex>();
	m_BlockMutex = std::make_unique<std::mutex>();
}

template<class LeafData>
RealtimeMarchingCubes<LeafData>::~RealtimeMarchingCubes() {
	Clean();
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::Reset() {
	std::lock_guard<std::mutex> lock(*m_Mutex);

	m_MeshVF.m_Vertexs.clear();
	m_MeshVF.m_Indices.clear();
	m_MeshVF.m_VertexsColor.clear();
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::Clean() {
	std::lock_guard<std::mutex> lock(*m_BlockMutex);
	_meshBlocks.clear();
	_allChunks.clear();
	_gc_blockid_map.clear();
	_meshBlockNum = 0;

	// 重置 block id 计数，避免 Clean 多次后 id 无限制增长
	_blockid = 0;
	_block_grid_count = 0;
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataOctreeMeshData(Octree<LeafData>& octreeObject, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata)
{
	const int SampleRate = 2;
	const float voxelSize = octreeObject.get_pointDis();
	const Eigen::Vector3f treeOrigin = octreeObject.get_treeShift();

	tbb::enumerable_thread_specific<std::vector<ChunkMesh>> localMeshes;

	static const Eigen::Vector3i vertexOffsets[8] =
	{
		{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
		{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
	};

	auto& leafPool = octreeObject.get_leaf().leaf;
	const int leafStartId = 0;
	const int leafEndId = (int)leafPool.size();

	tbb::parallel_for(tbb::blocked_range<int>(leafStartId, leafEndId),
		[&](const tbb::blocked_range<int>& range)
		{
			auto& myMeshes = localMeshes.local();

			for (int leafId = range.begin(); leafId < range.end(); ++leafId)
			{
				auto& leafNode = leafPool.get_LeafNode(leafId)/*leafPool[leafId]*/;

				if (leafNode.leafCoor(0) < 0 ||
					leafNode.leafCoor(1) < 0 ||
					leafNode.leafCoor(2) < 0)
					continue;

				const Eigen::Vector3i voxelCoord(
					leafNode.leafCoor(0),
					leafNode.leafCoor(1),
					leafNode.leafCoor(2)
				);

				if (leafNode.leafData.get_weight() < 50)
				{
					continue;
				}

				float tsdfValues[8];
				int is_break = 0;
				for (int i = 0; i < 8; ++i)
				{
					const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
					const LeafData* data = octreeObject.get_node_without_create(vertexCoord);
					tsdfValues[i] = -((data != nullptr) ? data->get_tsdf() : 1.0f);
					if (data == nullptr) is_break++;
				}

				if (is_break > 0) continue;

				const float isoValue = 0.0f;
				int cubeIndex = 0;
				for (int i = 0; i < 8; ++i)
				{
					if (tsdfValues[i] < isoValue)
						cubeIndex |= (1 << i);
				}

				if (cubeIndex == 0 || cubeIndex == 255)
				{
					continue;
				}

				Eigen::Vector3f intersections[12];
				int edgeTable = m_EdgeTable[cubeIndex];
				for (int i = 0; i < 12; ++i)
				{
					if (edgeTable & (1 << i))
					{
						int v1 = m_EdgeToVerts[i][0];
						int v2 = m_EdgeToVerts[i][1];

						float t = (isoValue - tsdfValues[v1]) /
							(tsdfValues[v2] - tsdfValues[v1]);

						Eigen::Vector3f p1 = treeOrigin +
							(voxelCoord + vertexOffsets[v1]).cast<float>() * voxelSize;
						Eigen::Vector3f p2 = treeOrigin +
							(voxelCoord + vertexOffsets[v2]).cast<float>() * voxelSize;

						intersections[i] = p1 + t * (p2 - p1);
					}
				}

				if (voxelCoord[0] % SampleRate == 0 && voxelCoord[1] % SampleRate == 0 && voxelCoord[2] % SampleRate == 0) {
					ChunkMesh cm;
					cm.gc = GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]);

					int triCount = 0;
					while (m_TriTable[cubeIndex][triCount] != -1)
					{
						Eigen::Vector3f v1 = intersections[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f v2 = intersections[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f v3 = intersections[m_TriTable[cubeIndex][triCount + 2]];
						triCount += 3;

						unsigned int baseIdx = static_cast<unsigned int>(cm.vf.m_Vertexs.size()) / 3;

						cm.vf.m_Vertexs.reserve(cm.vf.m_Vertexs.size() + 9);
						cm.vf.m_Indices.reserve(cm.vf.m_Indices.size() + 3);

						cm.vf.m_Vertexs.push_back(v1.x());
						cm.vf.m_Vertexs.push_back(v1.y());
						cm.vf.m_Vertexs.push_back(v1.z());

						cm.vf.m_Vertexs.push_back(v2.x());
						cm.vf.m_Vertexs.push_back(v2.y());
						cm.vf.m_Vertexs.push_back(v2.z());

						cm.vf.m_Vertexs.push_back(v3.x());
						cm.vf.m_Vertexs.push_back(v3.y());
						cm.vf.m_Vertexs.push_back(v3.z());

						cm.vf.m_Indices.push_back(baseIdx);
						cm.vf.m_Indices.push_back(baseIdx + 1);
						cm.vf.m_Indices.push_back(baseIdx + 2);
					}

					if (!cm.vf.m_Vertexs.empty())
						myMeshes.push_back(std::move(cm));
				}
			}
		}
	);

	size_t totalVertices = 0;
	size_t totalTriangles = 0;
	for (const auto& localVec : localMeshes) {
		for (const auto& cm : localVec) {
			totalVertices += cm.vf.m_Vertexs.size() / 3;
			totalTriangles += cm.vf.m_Indices.size() / 3;
		}
	}

	std::vector<Eigen::Vector3f> vertices;
	std::vector<Eigen::Vector3i> faces;
	vertices.reserve(totalVertices);
	faces.reserve(totalTriangles);

	unsigned int vertexOffset = 0;
	for (const auto& localVec : localMeshes) {
		for (const auto& cm : localVec) {
			const auto& srcV = cm.vf.m_Vertexs;
			const auto& srcI = cm.vf.m_Indices;

			const size_t nv = srcV.size() / 3;
			vertices.resize(vertices.size() + nv);
			size_t baseIdx = vertices.size() - nv;
			for (size_t i = 0, vi = 0; i < nv; ++i, vi += 3) {
				vertices[baseIdx + i].x() = srcV[vi + 0];
				vertices[baseIdx + i].y() = srcV[vi + 1];
				vertices[baseIdx + i].z() = srcV[vi + 2];
			}

			const size_t ni = srcI.size() / 3;
			faces.resize(faces.size() + ni);
			size_t baseFaceIdx = faces.size() - ni;
			for (size_t t = 0, ii = 0; t < ni; ++t, ii += 3) {
				faces[baseFaceIdx + t].x() = static_cast<int>(srcI[ii + 0] + vertexOffset);
				faces[baseFaceIdx + t].y() = static_cast<int>(srcI[ii + 1] + vertexOffset);
				faces[baseFaceIdx + t].z() = static_cast<int>(srcI[ii + 2] + vertexOffset);
			}

			vertexOffset += static_cast<unsigned int>(nv);
		}
	}

	std::get<0>(meshdata) = std::move(vertices);
	std::get<1>(meshdata) = std::move(faces);

	auto t2 = GetTickCount64();
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataChunkColorMesh(Octree<LeafData>& octreeObject,
    tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged,
    bool isDebug, bool removeInvalidCells)
{
	const float voxelSize = octreeObject.get_pointDis();
	const Eigen::Vector3f treeOrigin = octreeObject.get_treeShift();

	tbb::enumerable_thread_specific<std::vector<ChunkMesh>> localMeshes;
	tbb::concurrent_vector<GridCoord> invalidVoxelCoords;

	static const Eigen::Vector3i vertexOffsets[8] =
	{
		{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
		{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
	};

    auto& leafPool = octreeObject.get_leaf().leaf;
    const int leafNodeCount = 1 << (3 * octreeObject.get_leaf_depth());
    tbb::parallel_for(tbb::blocked_range<std::size_t>(0, leafParentChanged.size()),
        [&](const tbb::blocked_range<std::size_t>& blocks)
    {
        for (auto block = blocks.begin(); block != blocks.end(); ++block)
        {
            const auto* midNode = leafParentChanged[block];
            if (!midNode || midNode->index < 0) continue;
            const int leafStartId = midNode->index;
            const int leafEndId = std::min(leafStartId + leafNodeCount, (int)leafPool.size());
            const auto invalidate = [&](const Eigen::Vector3i& voxelCoord) {
                invalidVoxelCoords.push_back(GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]));
            };
            const auto visitLeaves =
			[&](const tbb::blocked_range<int>& range)
			{
				auto& myMeshes = localMeshes.local();
				for (int leafId = range.begin(); leafId < range.end(); ++leafId)
				{
					auto& leafNode = leafPool.get_LeafNode(leafId)/*leafPool[leafId]*/;

					if (leafNode.leafCoor(0) < 0 ||
						leafNode.leafCoor(1) < 0 ||
						leafNode.leafCoor(2) < 0)
						continue;

					const Eigen::Vector3i voxelCoord(
						leafNode.leafCoor(0),
						leafNode.leafCoor(1),
						leafNode.leafCoor(2)
					);

					if (leafNode.leafData.get_weight() < 50)
					{
                        if (removeInvalidCells) invalidate(voxelCoord);
						continue;
					}

					Eigen::Vector3f colors[8];
					float tsdfValues[8];
					int is_break = 0;
					for (int i = 0; i < 8; ++i)
					{
						const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
						const LeafData* data = octreeObject.get_node_without_create(vertexCoord);
						tsdfValues[i] = -((data != nullptr) ? data->get_tsdf() : 1.0f);

						if (data == nullptr)
						{
							is_break++;
							break;
						}

						if (data != nullptr)
						{
							Eigen::Matrix<unsigned char, 3, 1> c = data->get_color();
							colors[i] = Eigen::Vector3f(c[0], c[1], c[2]) / 255.0f;
						}
					}

                    if (is_break > 0)
                    {
                        if (removeInvalidCells) invalidate(voxelCoord);
                        continue;
                    }

					const float isoValue = 0.0f;
					int cubeIndex = 0;
					for (int i = 0; i < 8; ++i)
					{
						if (tsdfValues[i] < isoValue)
							cubeIndex |= (1 << i);
					}

					if (cubeIndex == 0 || cubeIndex == 255)
					{
                        invalidate(voxelCoord);
						continue;
					}

					Eigen::Vector3f intersections[12];
					Eigen::Vector3f interpolatedColors[12];

					int edgeTable = m_EdgeTable[cubeIndex];
					for (int i = 0; i < 12; ++i)
					{
						if (edgeTable & (1 << i))
						{
							int v1 = m_EdgeToVerts[i][0];
							int v2 = m_EdgeToVerts[i][1];

							float t = (isoValue - tsdfValues[v1]) /
								(tsdfValues[v2] - tsdfValues[v1]);

							t = std::clamp(t, 0.0f, 1.0f);

							Eigen::Vector3f p1 = treeOrigin +
								(voxelCoord + vertexOffsets[v1]).cast<float>() * voxelSize;
							Eigen::Vector3f p2 = treeOrigin +
								(voxelCoord + vertexOffsets[v2]).cast<float>() * voxelSize;

							intersections[i] = p1 + t * (p2 - p1);
							interpolatedColors[i] = colors[v1] + t * (colors[v2] - colors[v1]);
						}
					}

					ChunkMesh cm;
					cm.gc = GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]);

					int triCount = 0;
					while (m_TriTable[cubeIndex][triCount] != -1)
					{
						Eigen::Vector3f v1 = intersections[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f v2 = intersections[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f v3 = intersections[m_TriTable[cubeIndex][triCount + 2]];

						Eigen::Vector3f c1 = interpolatedColors[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f c2 = interpolatedColors[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f c3 = interpolatedColors[m_TriTable[cubeIndex][triCount + 2]];

						// 计算三角形法向量
						Eigen::Vector3f faceNormal = ((v2 - v1).cross(v3 - v1)).normalized();

						triCount += 3;

						int baseIdx = static_cast<int>(cm.mi.m_Vertexs.size());

						cm.mi.m_Vertexs.reserve(cm.mi.m_Vertexs.size() + 3);
						cm.mi.m_VertexsColor.reserve(cm.mi.m_VertexsColor.size() + 3);
						cm.mi.m_Indices.reserve(cm.mi.m_Indices.size() + 1);
						cm.mi.m_VertexsNormals.reserve(cm.mi.m_VertexsNormals.size() + 3);

						cm.mi.m_Vertexs.emplace_back(v1);
						cm.mi.m_Vertexs.emplace_back(v2);
						cm.mi.m_Vertexs.emplace_back(v3);

						cm.mi.m_VertexsNormals.emplace_back(faceNormal);
						cm.mi.m_VertexsNormals.emplace_back(faceNormal);
						cm.mi.m_VertexsNormals.emplace_back(faceNormal);

						cm.mi.m_VertexsColor.emplace_back(c1);
						cm.mi.m_VertexsColor.emplace_back(c2);
						cm.mi.m_VertexsColor.emplace_back(c3);

						cm.mi.m_Indices.emplace_back(baseIdx, baseIdx + 1, baseIdx + 2);
					}

					if (!cm.mi.m_Vertexs.empty())
						myMeshes.emplace_back(std::move(cm));
				}
            };
            visitLeaves(tbb::blocked_range<int>(leafStartId, leafEndId));
        }
    });

	std::unordered_set<GridCoord, GridCoordHash> invalidSet(
		invalidVoxelCoords.begin(), invalidVoxelCoords.end());

	for (const auto& gc : invalidSet)
	{
        const auto blockKey = _gc_blockid_map.find(GridToBlockCoord(gc));
        if (blockKey == _gc_blockid_map.end()) continue;
        const auto blockId = blockKey->second;
		auto itBlock = _meshBlocks.find(blockId);
		if (itBlock == _meshBlocks.end())
			continue;

		auto& block = itBlock->second;
		auto itChunk = block.chunkMap.find(gc);
		if (itChunk != block.chunkMap.end())
		{
			block.needRefresh = true;
            if (removeInvalidCells)
            {
                block.chunkMap.erase(itChunk);
                --block.coordCount;
                continue;
            }
			itChunk->second.mi.m_Vertexs.clear();
			itChunk->second.mi.m_Indices.clear();
			itChunk->second.mi.m_VertexsColor.clear();
			itChunk->second.mi.m_VertexsNormals.clear();
		}
	}

	localMeshes.combine_each([&](std::vector<ChunkMesh>& localVec)
		{
			std::lock_guard<std::mutex> lock(*m_BlockMutex);
			for (auto& chunk : localVec) {
				const GridCoord& gc = chunk.gc;
				size_t blockId = getBlockId(gc);
				auto& block = _meshBlocks[blockId];

				auto [it, inserted] = block.chunkMap.try_emplace(gc, std::move(chunk));
				if (inserted) {
					++block.coordCount;
				}
				else {
					it->second = std::move(chunk);
				}
				block.needRefresh = true;
			}
		});
}

template<class LeafData>
int RealtimeMarchingCubes<LeafData>::GetCountOfSparseVoxelAtDepth(Octree<LeafData>& octreeObject, int target_depth, float weight_threshold) {
	std::unordered_set<long long> occupied_coords;

	for (int i = 0; i < octreeObject.get_leaf().leaf.size(); ++i) {
		const auto& leaf_node = octreeObject.get_leaf().leaf[i];

		if ((int)leaf_node.leafCoor(0) < 0) continue;

		const LeafData* leaf_data = octreeObject.get_node_without_create(leaf_node.leafCoor.cast<int>());
		if (!leaf_data) continue;

		if (leaf_data->get_weight() > weight_threshold && leaf_data->get_isValid()) {

			Eigen::Vector3i coarse_coord = leaf_node.leafCoor.cast<int>();

			int shift_bits = octreeObject.get_tree_depth() - target_depth;
			for (int j = 0; j < 3; ++j) {
				coarse_coord[j] = coarse_coord[j] >> shift_bits;
			}

			long long coord_key = octreeObject.leafId_to_longlong(coarse_coord);
			occupied_coords.insert(coord_key);
		}
	}

	return (int)occupied_coords.size();
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataforSave(Octree<LeafData>& octreeObject, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata)
{
	const int SampleRate = 1;
	const float voxelSize = octreeObject.get_pointDis();
	const Eigen::Vector3f treeOrigin = octreeObject.get_treeShift();

	tbb::enumerable_thread_specific<std::vector<ChunkMesh>> localMeshes;

	static const Eigen::Vector3i vertexOffsets[8] =
	{
		{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
		{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
	};

	auto& leafPool = octreeObject.get_leaf().leaf;
	const int leafStartId = 0;
	const int leafEndId = (int)leafPool.size();

	tbb::parallel_for(tbb::blocked_range<int>(leafStartId, leafEndId),
		[&](const tbb::blocked_range<int>& range)
		{
			auto& myMeshes = localMeshes.local();

			for (int leafId = range.begin(); leafId < range.end(); ++leafId)
			{
				auto& leafNode = leafPool.get_LeafNode(leafId)/*leafPool[leafId]*/;

				if (leafNode.leafCoor(0) < 0 ||
					leafNode.leafCoor(1) < 0 ||
					leafNode.leafCoor(2) < 0)
					continue;

				const Eigen::Vector3i voxelCoord(
					leafNode.leafCoor(0),
					leafNode.leafCoor(1),
					leafNode.leafCoor(2)
				);

				if (leafNode.leafData.get_weight() < 50)
				{
					continue;
				}

				float tsdfValues[8];
				int is_break = 0;
				for (int i = 0; i < 8; ++i)
				{
					const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
					const LeafData* data = octreeObject.get_node_without_create(vertexCoord);
					tsdfValues[i] = -((data != nullptr) ? data->get_tsdf() : 1.0f);
					if (data == nullptr) is_break++;
				}

				if (is_break > 0) continue;

				const float isoValue = 0.0f;
				int cubeIndex = 0;
				for (int i = 0; i < 8; ++i)
				{
					if (tsdfValues[i] < isoValue)
						cubeIndex |= (1 << i);
				}

				if (cubeIndex == 0 || cubeIndex == 255)
				{
					continue;
				}

				Eigen::Vector3f intersections[12];
				int edgeTable = m_EdgeTable[cubeIndex];
				for (int i = 0; i < 12; ++i)
				{
					if (edgeTable & (1 << i))
					{
						int v1 = m_EdgeToVerts[i][0];
						int v2 = m_EdgeToVerts[i][1];

						float t = (isoValue - tsdfValues[v1]) /
							(tsdfValues[v2] - tsdfValues[v1]);

						Eigen::Vector3f p1 = treeOrigin +
							(voxelCoord + vertexOffsets[v1]).cast<float>() * voxelSize;
						Eigen::Vector3f p2 = treeOrigin +
							(voxelCoord + vertexOffsets[v2]).cast<float>() * voxelSize;

						intersections[i] = p1 + t * (p2 - p1);
					}
				}
				if (voxelCoord[0] % SampleRate == 0 && voxelCoord[1] % SampleRate == 0 && voxelCoord[2] % SampleRate == 0) {
					ChunkMesh cm;
					cm.gc = GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]);

					int triCount = 0;
					while (m_TriTable[cubeIndex][triCount] != -1)
					{
						Eigen::Vector3f v1 = intersections[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f v2 = intersections[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f v3 = intersections[m_TriTable[cubeIndex][triCount + 2]];
						triCount += 3;

						unsigned int baseIdx = static_cast<unsigned int>(cm.vf.m_Vertexs.size()) / 3;

						cm.vf.m_Vertexs.reserve(cm.vf.m_Vertexs.size() + 9);
						cm.vf.m_Indices.reserve(cm.vf.m_Indices.size() + 3);

						cm.vf.m_Vertexs.push_back(v1.x());
						cm.vf.m_Vertexs.push_back(v1.y());
						cm.vf.m_Vertexs.push_back(v1.z());

						cm.vf.m_Vertexs.push_back(v2.x());
						cm.vf.m_Vertexs.push_back(v2.y());
						cm.vf.m_Vertexs.push_back(v2.z());

						cm.vf.m_Vertexs.push_back(v3.x());
						cm.vf.m_Vertexs.push_back(v3.y());
						cm.vf.m_Vertexs.push_back(v3.z());

						cm.vf.m_Indices.push_back(baseIdx);
						cm.vf.m_Indices.push_back(baseIdx + 1);
						cm.vf.m_Indices.push_back(baseIdx + 2);
					}

					if (!cm.vf.m_Vertexs.empty())
						myMeshes.push_back(std::move(cm));
				}
			}
		}
	);

	size_t totalVertices = 0;
	size_t totalTriangles = 0;
	for (const auto& localVec : localMeshes) {
		for (const auto& cm : localVec) {
			totalVertices += cm.vf.m_Vertexs.size() / 3;
			totalTriangles += cm.vf.m_Indices.size() / 3;
		}
	}

	std::vector<Eigen::Vector3f> vertices;
	std::vector<Eigen::Vector3i> faces;
	vertices.reserve(totalVertices);
	faces.reserve(totalTriangles);

	unsigned int vertexOffset = 0;
	for (const auto& localVec : localMeshes) {
		for (const auto& cm : localVec) {
			const auto& srcV = cm.vf.m_Vertexs;
			const auto& srcI = cm.vf.m_Indices;

			const size_t nv = srcV.size() / 3;
			vertices.resize(vertices.size() + nv);
			size_t baseIdx = vertices.size() - nv;
			for (size_t i = 0, vi = 0; i < nv; ++i, vi += 3) {
				vertices[baseIdx + i].x() = srcV[vi + 0];
				vertices[baseIdx + i].y() = srcV[vi + 1];
				vertices[baseIdx + i].z() = srcV[vi + 2];
			}

			const size_t ni = srcI.size() / 3;
			faces.resize(faces.size() + ni);
			size_t baseFaceIdx = faces.size() - ni;
			for (size_t t = 0, ii = 0; t < ni; ++t, ii += 3) {
				faces[baseFaceIdx + t].x() = static_cast<int>(srcI[ii + 0] + vertexOffset);
				faces[baseFaceIdx + t].y() = static_cast<int>(srcI[ii + 1] + vertexOffset);
				faces[baseFaceIdx + t].z() = static_cast<int>(srcI[ii + 2] + vertexOffset);
			}

			vertexOffset += static_cast<unsigned int>(nv);
		}
	}

	std::get<0>(meshdata) = std::move(vertices);
	std::get<1>(meshdata) = std::move(faces);

	auto t2 = GetTickCount64();
}

template<class LeafData>
mastercontrol::MeshData
RealtimeMarchingCubes<LeafData>::GetShowDataFullOctreeMesh(
	Octree<LeafData>& octreeObject, bool /*isDebug*/)
{
	const float voxelSize = octreeObject.get_pointDis();
	const Eigen::Vector3f treeOrigin = octreeObject.get_treeShift();

	tbb::enumerable_thread_specific<std::vector<ChunkMesh>> localMeshes;
	tbb::concurrent_vector<GridCoord> invalidVoxelCoords;

	static const Eigen::Vector3i vertexOffsets[8] =
	{
		{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
		{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
	};

	auto& leafPool = octreeObject.get_leaf().leaf;
	const int leafStartId = 0;
	const int leafEndId = (int)leafPool.size();

	tbb::parallel_for(tbb::blocked_range<int>(leafStartId, leafEndId),
		[&](const tbb::blocked_range<int>& range)
		{
			auto& myMeshes = localMeshes.local();
			for (int leafId = range.begin(); leafId < range.end(); ++leafId)
			{
				auto& leafNode = leafPool.get_LeafNode(leafId)/*leafPool[leafId]*/;

				if (leafNode.leafCoor(0) < 0 ||
					leafNode.leafCoor(1) < 0 ||
					leafNode.leafCoor(2) < 0)
					continue;

				const Eigen::Vector3i voxelCoord(
					leafNode.leafCoor(0),
					leafNode.leafCoor(1),
					leafNode.leafCoor(2)
				);

				if (leafNode.leafData.get_weight() < 50)
				{
					continue;
				}

				Eigen::Vector3f colors[8];
				float tsdfValues[8];
				int is_break = 0;
				for (int i = 0; i < 8; ++i)
				{
					const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
					const LeafData* data = octreeObject.get_node_without_create(vertexCoord);
					tsdfValues[i] = -((data != nullptr) ? data->get_tsdf() : 1.0f);

					if (data == nullptr)
					{
						is_break++;
						break;
					}

					if (data != nullptr)
					{
						Eigen::Matrix<unsigned char, 3, 1> c = data->get_color();
						colors[i] = Eigen::Vector3f(c[0], c[1], c[2]) / 255.0f;
					}
				}

				if (is_break > 0) continue;

				const float isoValue = 0.0f;
				int cubeIndex = 0;
				for (int i = 0; i < 8; ++i)
				{
					if (tsdfValues[i] < isoValue)
						cubeIndex |= (1 << i);
				}

				if (cubeIndex == 0 || cubeIndex == 255)
				{
					invalidVoxelCoords.push_back(GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]));
					continue;
				}

				Eigen::Vector3f intersections[12];
				Eigen::Vector3f interpolatedColors[12];

				int edgeTable = m_EdgeTable[cubeIndex];
				for (int i = 0; i < 12; ++i)
				{
					if (edgeTable & (1 << i))
					{
						int v1 = m_EdgeToVerts[i][0];
						int v2 = m_EdgeToVerts[i][1];

						float t = (isoValue - tsdfValues[v1]) /
							(tsdfValues[v2] - tsdfValues[v1]);

						t = std::clamp(t, 0.0f, 1.0f);

						Eigen::Vector3f p1 = treeOrigin +
							(voxelCoord + vertexOffsets[v1]).cast<float>() * voxelSize;
						Eigen::Vector3f p2 = treeOrigin +
							(voxelCoord + vertexOffsets[v2]).cast<float>() * voxelSize;

						intersections[i] = p1 + t * (p2 - p1);
						interpolatedColors[i] = colors[v1] + t * (colors[v2] - colors[v1]);
					}
				}


				ChunkMesh cm;
				cm.gc = GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]);

				int triCount = 0;
				while (m_TriTable[cubeIndex][triCount] != -1)
				{
					Eigen::Vector3f v1 = intersections[m_TriTable[cubeIndex][triCount]];
					Eigen::Vector3f v2 = intersections[m_TriTable[cubeIndex][triCount + 1]];
					Eigen::Vector3f v3 = intersections[m_TriTable[cubeIndex][triCount + 2]];

					Eigen::Vector3f c1 = interpolatedColors[m_TriTable[cubeIndex][triCount]];
					Eigen::Vector3f c2 = interpolatedColors[m_TriTable[cubeIndex][triCount + 1]];
					Eigen::Vector3f c3 = interpolatedColors[m_TriTable[cubeIndex][triCount + 2]];

					// 计算三角形法向量
					Eigen::Vector3f faceNormal = ((v2 - v1).cross(v3 - v1)).normalized();

					triCount += 3;

					int baseIdx = static_cast<int>(cm.mi.m_Vertexs.size());

					cm.mi.m_Vertexs.reserve(cm.mi.m_Vertexs.size() + 3);
					cm.mi.m_VertexsColor.reserve(cm.mi.m_VertexsColor.size() + 3);
					cm.mi.m_Indices.reserve(cm.mi.m_Indices.size() + 1);
					cm.mi.m_VertexsNormals.reserve(cm.mi.m_VertexsNormals.size() + 3);

					cm.mi.m_Vertexs.emplace_back(v1);
					cm.mi.m_Vertexs.emplace_back(v2);
					cm.mi.m_Vertexs.emplace_back(v3);

					cm.mi.m_VertexsNormals.emplace_back(faceNormal);
					cm.mi.m_VertexsNormals.emplace_back(faceNormal);
					cm.mi.m_VertexsNormals.emplace_back(faceNormal);


					cm.mi.m_VertexsColor.emplace_back(c1);
					cm.mi.m_VertexsColor.emplace_back(c2);
					cm.mi.m_VertexsColor.emplace_back(c3);

					cm.mi.m_Indices.emplace_back(baseIdx, baseIdx + 1, baseIdx + 2);

				}

				if (!cm.mi.m_Vertexs.empty())
					myMeshes.emplace_back(std::move(cm));
			}
		}
	);
	
	std::unordered_map<size_t, MeshBlock> meshBlocksTemp;

	localMeshes.combine_each([&](std::vector<ChunkMesh>& localVec)
		{
			for (auto& chunk : localVec) {
				const GridCoord& gc = chunk.gc;
				size_t blockId = 100;
				auto& block = meshBlocksTemp[blockId];

				auto [it, inserted] = block.chunkMap.try_emplace(gc, std::move(chunk));
				if (inserted) {
					++block.coordCount;
				}
				else {
					it->second = std::move(chunk);
				}
				block.needRefresh = true;
			}
		});

	
	std::vector<std::pair<int, MeshBlock*>> blocks;
	blocks.reserve(meshBlocksTemp.size());
	for (auto& kv : meshBlocksTemp) {
		blocks.emplace_back((int)kv.first, &kv.second);
	}

	const float quantizeScale = 1e5f;

	struct VertexKey
	{
		int x, y, z;
		Eigen::Vector3f color;
		bool operator==(const VertexKey& other) const
		{
			return x == other.x && y == other.y && z == other.z &&
				(color - other.color).cwiseAbs().maxCoeff() < 1e-3f;
		}
	};

	struct VertexKeyHash
	{
		std::size_t operator()(const VertexKey& k) const noexcept
		{
			std::size_t h1 = std::hash<int>()(k.x) ^ (std::hash<int>()(k.y) << 1);
			std::size_t h2 = std::hash<int>()(k.z) ^ (std::hash<int>()((int)(k.color[0] * 255)) << 1);
			return h1 ^ (h2 << 1);
		}
	};

	tbb::concurrent_unordered_map<
		int,
		std::tuple<std::vector<Eigen::Vector3f>,  // verts
		std::vector<Eigen::Vector3f>,  // colors
		std::vector<Eigen::Vector3f>,  // normals
		std::vector<Eigen::Vector3i>>  // tris
		> parallel_map;

	tbb::parallel_for(size_t(0), blocks.size(), [&](size_t i)
		{
			auto [blockId, meshBlock] = blocks[i];
			if (!meshBlock || meshBlock->chunkMap.empty()) return;

			if (meshBlock->needRefresh)
			{
				std::tuple<std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3f>,
					std::vector<Eigen::Vector3i>> mesh;

				auto& verts = std::get<0>(mesh);
				auto& colors = std::get<1>(mesh);
				auto& normals = std::get<2>(mesh);
				auto& tris = std::get<3>(mesh);

				verts.reserve(4096);
				colors.reserve(4096);
				normals.reserve(4096);
				tris.reserve(4096);

				std::unordered_map<VertexKey, int, VertexKeyHash> vertMap;
				vertMap.reserve(8192);

				auto quantize = [&](const Eigen::Vector3f& v) -> Eigen::Vector3i {
					return Eigen::Vector3i(
						static_cast<int>(std::round(v.x() * quantizeScale)),
						static_cast<int>(std::round(v.y() * quantizeScale)),
						static_cast<int>(std::round(v.z() * quantizeScale))
					);
					};

				std::vector<std::pair<GridCoord, const ChunkMesh*>> orderedChunks;
				orderedChunks.reserve(meshBlock->chunkMap.size());
				for (const auto& [gc, chunk] : meshBlock->chunkMap)
				{
					orderedChunks.emplace_back(gc, &chunk);
				}
				std::sort(orderedChunks.begin(), orderedChunks.end(),
					[](const auto& lhs, const auto& rhs)
					{
						return lhs.first < rhs.first;
					});

				for (const auto& orderedChunk : orderedChunks)
				{
					const ChunkMesh& chunk = *orderedChunk.second;
					for (size_t j = 0; j < chunk.mi.m_Indices.size(); j++)
					{
						const Eigen::Vector3i& triIdx = chunk.mi.m_Indices[j];
						Eigen::Vector3i newTri;

						for (int k = 0; k < 3; ++k)
						{
							const Eigen::Vector3f& pos = chunk.mi.m_Vertexs[triIdx[k]];
							const Eigen::Vector3f& col = chunk.mi.m_VertexsColor[triIdx[k]];
							const Eigen::Vector3f& nrm = chunk.mi.m_VertexsNormals[triIdx[k]];

							int idx;
							if (true)
							{
								Eigen::Vector3i q = quantize(pos);
								VertexKey key{ q.x(), q.y(), q.z(), col };
								auto it = vertMap.find(key);
								if (it == vertMap.end())
								{
									idx = static_cast<int>(verts.size());
									vertMap.emplace(key, idx);
									verts.emplace_back(pos);
									colors.emplace_back(col);
									normals.emplace_back(nrm);
								}
								else
								{
									idx = it->second;
									normals[idx] += nrm;
								}
							}
							else
							{
								idx = static_cast<int>(verts.size());
								verts.emplace_back(pos);
								colors.emplace_back(col);
								normals.emplace_back(nrm);
							}

							newTri[k] = idx;
						}

						tris.emplace_back(newTri);
					}
				}

				// 法线归一化
				for (auto& n : normals)
					n.normalize();

				parallel_map.insert({ blockId, std::move(mesh) });
				meshBlock->needRefresh = false;
			}
		});

	mastercontrol::ScanChunkMesh scanChunkMesh;
	for (auto& kv : parallel_map) {
		scanChunkMesh.emplace(kv.first, std::move(kv.second));
	}

	if(scanChunkMesh.size()>0)
	 return scanChunkMesh.begin()->second;

	return mastercontrol::MeshData{};
}
