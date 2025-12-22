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
#include <fstream>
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
class  RealtimeMarchingCubes
{
public:
	class MeshForParall
	{
	public:
		MeshForParall(RealtimeMarchingCubes<LeafData>* parent) : m_Parent(parent) {}

		mastercontrol::AdtMesh GetMesh();
		std::map<int, mastercontrol::AdtMesh> GetChunkMesh(); //获取的增量更新，键值是meshblock id
		mastercontrol::AdtMesh GetOctreeChunkMesh();

		mastercontrol::ScanChunkMesh GetChunkColorMesh(bool mergeVertices = false);

	private:
		RealtimeMarchingCubes<LeafData>* m_Parent;
	};


public:
	RealtimeMarchingCubes();
	~RealtimeMarchingCubes();

	void Reset();
	void Clean();

	void ResetChunkBlock();

	void GetShowDataMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug = 0);
	void GetShowDataChunkMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug = 0);
	void GetShowDataOctreeChunkMesh(Octree<LeafData>& octreeObject, bool isDebug = 0);
	void GetShowDataChunkColorMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug = 0);


	mastercontrol::AdtMesh GetShowDataOctreeMesh(Octree<LeafData>& octreeObject, bool isDebug = 0);

	void GetShowDataOctreeMeshData(Octree<LeafData>& octreeObject, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);
	void GetShowDataforSave(Octree<LeafData>& octreeObject, std::tuple<std::vector<Eigen::Vector3f>, std::vector<Eigen::Vector3i>>& meshdata);

	int GetCountOfSparseVoxelAtDepth(Octree<LeafData>& octreeObject, int target_depth, float weight_threshold);

	VertFace GetMeshData() const
	{
		std::lock_guard<std::mutex> lock(*m_Mutex);
		return m_MeshVF;
	}

	int getBlockId(const GridCoord& gc)
	{
		//每隔10000个gridcoord，获取一个新的 blockid++
		int id = 0;
		auto iter = _gc_blockid_map.find(gc);
		if (iter == _gc_blockid_map.end())
		{
			_gc_blockid_map.insert({ gc,_blockid });
			_block_grid_count++;
			id = _blockid;

			if (_block_grid_count >= MAX_COORDS_PER_BLOCK)
			{
				_blockid++;
				_block_grid_count = 0;
			}
		}
		else
		{
			id = iter->second;
		}

		return id;
	}

	void mergeChunkToBlock(MeshBlock& block, const ChunkMesh& chunk)
	{
		if (chunk.vf.m_Vertexs.empty() || chunk.vf.m_Indices.empty()) return;

		size_t indexOffset = block.mergedVF.m_Vertexs.size() / 3;

		block.mergedVF.m_Vertexs.insert(
			block.mergedVF.m_Vertexs.end(),
			chunk.vf.m_Vertexs.begin(),
			chunk.vf.m_Vertexs.end()
		);

		for (unsigned int idx : chunk.vf.m_Indices) {
			block.mergedVF.m_Indices.emplace_back(static_cast<unsigned int>(idx + indexOffset));
		}
	}

	void RefreshBlock(MeshBlock& block)
	{
		block.mergedVF.m_Vertexs.clear();
		block.mergedVF.m_Indices.clear();
		block.mergedVF.m_VertexsColor.clear();

		for (const auto& [gridCoord, chunkMesh] : block.chunkMap)
		{
			if (chunkMesh.vf.m_Vertexs.empty() || chunkMesh.vf.m_Indices.empty())
			{
				continue;
			}

			size_t indexOffset = block.mergedVF.m_Vertexs.size() / 3;

			block.mergedVF.m_Vertexs.insert(
				block.mergedVF.m_Vertexs.end(),
				chunkMesh.vf.m_Vertexs.begin(),
				chunkMesh.vf.m_Vertexs.end()
			);

			for (unsigned int idx : chunkMesh.vf.m_Indices)
			{
				block.mergedVF.m_Indices.emplace_back(static_cast<unsigned int>(idx + indexOffset));
			}
		}
	}

	int	GetMeshBlockCount() { return _meshBlocks.size(); }


	mastercontrol::MeshData GetShowDataFullOctreeMesh(Octree<LeafData>& octreeObject, bool isDebug = 0);

private:
	VertFace			 m_MeshVF;
	int _meshBlockNum = 0;

	std::unique_ptr<std::mutex> m_Mutex;
	std::unique_ptr<std::mutex> m_BlockMutex;

	std::unordered_map<size_t, MeshBlock> _meshBlocks;
	static constexpr size_t MAX_COORDS_PER_BLOCK = 10000;

	struct ThreadLocalMesh {
		std::vector<float> vertices;
		std::vector<unsigned int> indices;
	};

	std::unordered_map<GridCoord, ChunkMesh, GridCoordHash> _allChunks;

	int	   _blockid = 0;
	int    _block_grid_count = 0;

	std::unordered_map < GridCoord, int, GridCoordHash> _gc_blockid_map;
};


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
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::ResetChunkBlock()
{
	std::lock_guard<std::mutex> lock(*m_BlockMutex);
	_meshBlocks.clear();
}

template<class LeafData>
mastercontrol::AdtMesh RealtimeMarchingCubes<LeafData>::MeshForParall::GetMesh()
{
	mastercontrol::AdtMesh mesh;
	if (!m_Parent) return mesh;

	VertFace vf = m_Parent->GetMeshData();

	const std::vector<float>& verts = vf.m_Vertexs;
	const std::vector<unsigned int>& indices = vf.m_Indices;

	std::vector<mastercontrol::AdtMesh::VertexHandle> handles;

	for (size_t i = 0; i + 2 < verts.size(); i += 3)
	{
		auto vh = mesh.add_vertex(mastercontrol::AdtMesh::Point(verts[i], verts[i + 1], verts[i + 2]));
		handles.emplace_back(vh);
	}

	for (size_t i = 0; i + 2 < indices.size(); i += 3)
	{
		const auto& a = indices[i];
		const auto& b = indices[i + 1];
		const auto& c = indices[i + 2];

		if (a < handles.size() && b < handles.size() && c < handles.size())
		{
			mesh.add_face(handles[a], handles[b], handles[c]);
		}
	}

	mesh.request_face_normals();
	mesh.request_vertex_normals();
	mesh.update_normals();

	return mesh;
}

template<class LeafData>
std::map<int, mastercontrol::AdtMesh> RealtimeMarchingCubes<LeafData>::MeshForParall::GetChunkMesh()
{
	std::map<int, mastercontrol::AdtMesh> mesh_map;
	if (!m_Parent) return mesh_map;

	std::lock_guard<std::mutex> lock(*m_Parent->m_BlockMutex);
#if  0
	for (auto it = m_Parent->_meshBlocks.begin(); it != m_Parent->_meshBlocks.end(); ++it)
	{
		auto& blockId = it->first;
		auto& meshBlock = it->second;

		if (meshBlock.chunkMap.empty())
			continue;

		if (meshBlock.needRefresh == true)
		{
			mastercontrol::AdtMesh mesh;

			for (auto& [gc, chunk] : meshBlock.chunkMap)
			{
				std::vector<mastercontrol::AdtMesh::VertexHandle> localHandles;
				localHandles.reserve(chunk.vf.m_Vertexs.size() / 3);

				for (size_t i = 0; i + 2 < chunk.vf.m_Vertexs.size(); i += 3)
				{
					auto vh = mesh.add_vertex(mastercontrol::AdtMesh::Point(
						chunk.vf.m_Vertexs[i],
						chunk.vf.m_Vertexs[i + 1],
						chunk.vf.m_Vertexs[i + 2]
					));
					localHandles.push_back(vh);
				}

				for (size_t i = 0; i + 2 < chunk.vf.m_Indices.size(); i += 3)
				{
					mesh.add_face(
						localHandles[chunk.vf.m_Indices[i]],
						localHandles[chunk.vf.m_Indices[i + 1]],
						localHandles[chunk.vf.m_Indices[i + 2]]
					);
				}
			}

			mesh.request_face_normals();
			mesh.request_vertex_normals();
			mesh.update_normals();

			mesh_map[blockId] = std::move(mesh);

			// 标记该block已刷新
			meshBlock.needRefresh = false;
		}
	}
#else
	std::vector<std::pair<int, MeshBlock*>> blocks;
	blocks.reserve(m_Parent->_meshBlocks.size());
	for (auto& kv : m_Parent->_meshBlocks) {
		blocks.emplace_back((int)kv.first, &kv.second);
	}

	tbb::concurrent_unordered_map<int, mastercontrol::AdtMesh> parallel_map;

	tbb::parallel_for(size_t(0), blocks.size(), [&](size_t i) {
		auto [blockId, meshBlock] = blocks[i];
		if (!meshBlock || meshBlock->chunkMap.empty()) return;

		if (meshBlock->needRefresh) {
			mastercontrol::AdtMesh mesh;

			for (auto& [gc, chunk] : meshBlock->chunkMap) {
				std::vector<mastercontrol::AdtMesh::VertexHandle> localHandles;
				localHandles.reserve(chunk.vf.m_Vertexs.size() / 3);

				for (size_t j = 0; j + 2 < chunk.vf.m_Vertexs.size(); j += 3) {
					auto vh = mesh.add_vertex(mastercontrol::AdtMesh::Point(
						chunk.vf.m_Vertexs[j],
						chunk.vf.m_Vertexs[j + 1],
						chunk.vf.m_Vertexs[j + 2]
					));
					localHandles.push_back(vh);
				}

				for (size_t j = 0; j + 2 < chunk.vf.m_Indices.size(); j += 3) {
					mesh.add_face(
						localHandles[chunk.vf.m_Indices[j]],
						localHandles[chunk.vf.m_Indices[j + 1]],
						localHandles[chunk.vf.m_Indices[j + 2]]
					);
				}
			}

			mesh.request_face_normals();
			mesh.request_vertex_normals();
			mesh.update_normals();

			parallel_map.insert({ blockId, std::move(mesh) });

			meshBlock->needRefresh = false;
		}
		});

	for (auto& kv : parallel_map) {
		mesh_map.emplace(kv.first, std::move(kv.second));
	}
#endif

	return mesh_map;
}

template<class LeafData>
mastercontrol::AdtMesh RealtimeMarchingCubes<LeafData>::MeshForParall::GetOctreeChunkMesh()
{
	std::lock_guard<std::mutex> lock(*m_Parent->m_BlockMutex);
	mastercontrol::AdtMesh mesh;

	for (auto& [gc, chunk] : m_Parent->_meshBlocks[0].chunkMap)
	{
		std::vector<mastercontrol::AdtMesh::VertexHandle> localHandles;
		localHandles.reserve(chunk.vf.m_Vertexs.size() / 3);

		for (size_t j = 0; j + 2 < chunk.vf.m_Vertexs.size(); j += 3) {
			auto vh = mesh.add_vertex(mastercontrol::AdtMesh::Point(
				chunk.vf.m_Vertexs[j],
				chunk.vf.m_Vertexs[j + 1],
				chunk.vf.m_Vertexs[j + 2]
			));
			localHandles.push_back(vh);
		}

		for (size_t j = 0; j + 2 < chunk.vf.m_Indices.size(); j += 3) {
			mesh.add_face(
				localHandles[chunk.vf.m_Indices[j]],
				localHandles[chunk.vf.m_Indices[j + 1]],
				localHandles[chunk.vf.m_Indices[j + 2]]
			);
		}
	}

	mesh.request_face_normals();
	mesh.request_vertex_normals();
	mesh.update_normals();

	m_Parent->_meshBlocks[0].needRefresh = false;

	return mesh;
}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug)
{
	const float voxelSize = octreeObject.get_pointDis();
	const Eigen::Vector3f treeOrigin = octreeObject.get_treeShift();

	tbb::enumerable_thread_specific<ThreadLocalMesh> threadLocalData;

	for (auto* midNode : leafParentChanged)
	{
		if (!midNode || midNode->index < 0) continue;

		auto& leafPool = octreeObject.get_leaf().leaf;
		const int leafStartId = midNode->index;  //这里是起始的索引吗？
		const int leafNodeCount = 1 << (3 * octreeObject.get_leaf_depth());
		const int leafEndId = std::min(leafStartId + leafNodeCount, (int)leafPool.size());

		tbb::parallel_for(tbb::blocked_range<int>(leafStartId, leafEndId),
			[&](const tbb::blocked_range<int>& range)
			{
				auto& localData = threadLocalData.local();
				auto& localVertices = localData.vertices;
				auto& localIndices = localData.indices;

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

					float tsdfValues[8];
					Eigen::Vector3i vertexOffsets[8] =
					{
						{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
						{0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
					};

					int  is_break = 0;
					for (int i = 0; i < 8; ++i)
					{
						const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
						const LeafData* data = octreeObject.get_node_without_create(vertexCoord);
						tsdfValues[i] = -((data != nullptr) ? data->get_tsdf() : 1.0f);
						if (data == nullptr)
							is_break++;
					}

					if (is_break > 0)
						continue;

					const float isoValue = 0.0f;
					int cubeIndex = 0;
					for (int i = 0; i < 8; ++i)
					{
						if (tsdfValues[i] < isoValue)
							cubeIndex |= (1 << i);
					}

					if (cubeIndex == 0 || cubeIndex == 255)
						continue;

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

					int triCount = 0;
					while (m_TriTable[cubeIndex][triCount] != -1)
					{
						Eigen::Vector3f v1 = intersections[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f v2 = intersections[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f v3 = intersections[m_TriTable[cubeIndex][triCount + 2]];
						triCount += 3;

						unsigned int baseIdx = static_cast<unsigned int>(localVertices.size()) / 3;

						localVertices.insert(localVertices.end(),
							{
								v1.x(), v1.y(), v1.z(),
								v2.x(), v2.y(), v2.z(),
								v3.x(), v3.y(), v3.z()
							});

						localIndices.insert(localIndices.end(),
							{
								baseIdx, baseIdx + 1, baseIdx + 2
							});

					}
				}
			}
		);
	}


	std::lock_guard<std::mutex> lock(*m_Mutex);
	unsigned int vertexOffset = static_cast<unsigned int>(m_MeshVF.m_Vertexs.size()) / 3;

	for (auto& data : threadLocalData)
	{
		m_MeshVF.m_Vertexs.insert(m_MeshVF.m_Vertexs.end(),
			data.vertices.begin(),
			data.vertices.end());

		for (auto index : data.indices) {
			m_MeshVF.m_Indices.emplace_back(index + vertexOffset);
		}

		vertexOffset += static_cast<unsigned int>(data.vertices.size()) / 3;

		data.vertices.clear();
		data.indices.clear();
	}

}


template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataChunkMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug)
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

	for (auto* midNode : leafParentChanged)
	{
		if (!midNode || midNode->index < 0) continue;

		auto& leafPool = octreeObject.get_leaf().leaf;
		const int leafStartId = midNode->index;
		const int leafNodeCount = 1 << (3 * octreeObject.get_leaf_depth());
		const int leafEndId = std::min(leafStartId + leafNodeCount, (int)leafPool.size());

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
						invalidVoxelCoords.push_back(GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]));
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
		);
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

	std::unordered_set<GridCoord, GridCoordHash> invalidSet(
		invalidVoxelCoords.begin(), invalidVoxelCoords.end());

	for (const auto& gc : invalidSet)
	{
		size_t blockId = getBlockId(gc);
		auto itBlock = _meshBlocks.find(blockId);
		if (itBlock == _meshBlocks.end())
			continue;

		auto& block = itBlock->second;
		auto itChunk = block.chunkMap.find(gc);
		if (itChunk != block.chunkMap.end())
		{
			block.needRefresh = true;
			itChunk->second.vf.m_Vertexs.clear();
			itChunk->second.vf.m_Indices.clear();
		}
	}

}

template<class LeafData>
void RealtimeMarchingCubes<LeafData>::GetShowDataOctreeChunkMesh(Octree<LeafData>& octreeObject, bool isDebug)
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
					invalidVoxelCoords.push_back(GridCoord(voxelCoord[0], voxelCoord[1], voxelCoord[2]));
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
	);

	std::unordered_set<GridCoord, GridCoordHash> invalidSet(
		invalidVoxelCoords.begin(), invalidVoxelCoords.end());


	localMeshes.combine_each([&](std::vector<ChunkMesh>& localVec)
		{
			std::lock_guard<std::mutex> lock(*m_BlockMutex);
			for (auto& chunk : localVec) {
				const GridCoord& gc = chunk.gc;

				auto& block = _meshBlocks[0];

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

	for (const auto& gc : invalidSet)
	{
		size_t blockId = getBlockId(gc);
		auto itBlock = _meshBlocks.find(blockId);
		if (itBlock == _meshBlocks.end())
			continue;

		auto& block = itBlock->second;
		auto itChunk = block.chunkMap.find(gc);
		if (itChunk != block.chunkMap.end())
		{
			block.needRefresh = true;
			itChunk->second.vf.m_Vertexs.clear();
			itChunk->second.vf.m_Indices.clear();
		}
	}
}

template<class LeafData>
mastercontrol::AdtMesh RealtimeMarchingCubes<LeafData>::GetShowDataOctreeMesh(Octree<LeafData>& octreeObject, bool isDebug)
{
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
	);

	mastercontrol::AdtMesh mesh;
	for (auto& threadMeshes : localMeshes)
	{
		for (auto& chunk : threadMeshes)
		{
			unsigned int vertexOffset = static_cast<unsigned int>(mesh.n_vertices());

			for (size_t i = 0; i < chunk.vf.m_Vertexs.size(); i += 3)
			{
				mesh.add_vertex(OpenMesh::Vec3f(
					chunk.vf.m_Vertexs[i],
					chunk.vf.m_Vertexs[i + 1],
					chunk.vf.m_Vertexs[i + 2]
				));
			}

			for (size_t i = 0; i < chunk.vf.m_Indices.size(); i += 3)
			{
				mesh.add_face(
					OpenMesh::VertexHandle(vertexOffset + chunk.vf.m_Indices[i]),
					OpenMesh::VertexHandle(vertexOffset + chunk.vf.m_Indices[i + 1]),
					OpenMesh::VertexHandle(vertexOffset + chunk.vf.m_Indices[i + 2])
				);
			}
		}
	}

	return mesh;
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
void RealtimeMarchingCubes<LeafData>::GetShowDataChunkColorMesh(Octree<LeafData>& octreeObject, tbb::concurrent_vector<MiddleTree::middleTreeNode*>& leafParentChanged, bool isDebug)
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

	for (auto* midNode : leafParentChanged)
	{
		if (!midNode || midNode->index < 0) continue;

		auto& leafPool = octreeObject.get_leaf().leaf;
		const int leafStartId = midNode->index;
		const int leafNodeCount = 1 << (3 * octreeObject.get_leaf_depth());
		const int leafEndId = std::min(leafStartId + leafNodeCount, (int)leafPool.size());

		tbb::parallel_for(tbb::blocked_range<int>(leafStartId, leafEndId),
			[&](const tbb::blocked_range<int>& range)
			{
				auto& myMeshes = localMeshes.local();
#if 1 //面片法向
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

#else //单独顶点法向
				for (int leafId = range.begin(); leafId < range.end(); ++leafId)
				{
					auto& leafNode = leafPool.get_LeafNode(leafId);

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
						continue;

					const float isoValue = 0.0f;

					Eigen::Vector3f colors[8];
					Eigen::Vector3f gradients[8];
					float tsdfValues[8];
					bool invalid = false;

					//auto sample_tsdf = [&](const Eigen::Vector3i& p) -> float {
					//	const LeafData* d = octreeObject.get_node_without_create(p);
					//	return (d != nullptr) ? -d->get_tsdf() : 1.0f; // 外部为正
					//	};

					// ---- 角点取值 + 梯度计算 ----
					for (int i = 0; i < 8; ++i)
					{
						const Eigen::Vector3i vertexCoord = voxelCoord + vertexOffsets[i];
						const LeafData* data = octreeObject.get_node_without_create(vertexCoord);

						if (!data) { invalid = true; break; }

						tsdfValues[i] = -data->get_tsdf();

						//// 计算 TSDF 梯度（中心差分）
						//float gx = (sample_tsdf(vertexCoord + Eigen::Vector3i(1, 0, 0)) -
						//	sample_tsdf(vertexCoord - Eigen::Vector3i(1, 0, 0))) * 0.5f;
						//float gy = (sample_tsdf(vertexCoord + Eigen::Vector3i(0, 1, 0)) -
						//	sample_tsdf(vertexCoord - Eigen::Vector3i(0, 1, 0))) * 0.5f;
						//float gz = (sample_tsdf(vertexCoord + Eigen::Vector3i(0, 0, 1)) -
						//	sample_tsdf(vertexCoord - Eigen::Vector3i(0, 0, 1))) * 0.5f;

						//gradients[i] = Eigen::Vector3f(gx, gy, gz).normalized();

						// 颜色
						Eigen::Matrix<unsigned char, 3, 1> c = data->get_color();
						colors[i] = Eigen::Vector3f(c[0], c[1], c[2]) / 255.0f;
					}

					if (invalid) continue;

					// ---- 判断 cubeIndex ----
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

					auto sample_tsdf = [&](const Eigen::Vector3i& p) -> float {
						const LeafData* d = octreeObject.get_node_without_create(p);
						return (d != nullptr) ? -d->get_tsdf() : 1.0f; // 外部为正
						};

					auto compute_intersection_normal = [&](const Eigen::Vector3f& p) -> Eigen::Vector3f {
						// 将世界坐标转换回体素坐标
						Eigen::Vector3f voxelPos = (p - treeOrigin) / voxelSize;
						Eigen::Vector3i baseCoord = voxelPos.cast<int>();

						// 在交点处直接计算梯度
						float gx = (sample_tsdf(baseCoord + Eigen::Vector3i(1, 0, 0)) -
							sample_tsdf(baseCoord - Eigen::Vector3i(1, 0, 0))) * 0.5f;
						float gy = (sample_tsdf(baseCoord + Eigen::Vector3i(0, 1, 0)) -
							sample_tsdf(baseCoord - Eigen::Vector3i(0, 1, 0))) * 0.5f;
						float gz = (sample_tsdf(baseCoord + Eigen::Vector3i(0, 0, 1)) -
							sample_tsdf(baseCoord - Eigen::Vector3i(0, 0, 1))) * 0.5f;

						Eigen::Vector3f normal(gx, gy, gz);
						return normal.norm() > 1e-6f ? normal.normalized() : Eigen::Vector3f(0, 0, 1);
						};

					// ---- 边插值 ----
					Eigen::Vector3f intersections[12];
					Eigen::Vector3f interpolatedColors[12];
					Eigen::Vector3f interpolatedNormals[12];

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
							//interpolatedNormals[i] = (gradients[v1] + t * (gradients[v2] - gradients[v1])).normalized();

							interpolatedNormals[i] = compute_intersection_normal(intersections[i]);
						}
					}

					// ---- 输出三角形 ----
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

						Eigen::Vector3f n1 = interpolatedNormals[m_TriTable[cubeIndex][triCount]];
						Eigen::Vector3f n2 = interpolatedNormals[m_TriTable[cubeIndex][triCount + 1]];
						Eigen::Vector3f n3 = interpolatedNormals[m_TriTable[cubeIndex][triCount + 2]];

						triCount += 3;

						int baseIdx = static_cast<int>(cm.mi.m_Vertexs.size());

						cm.mi.m_Vertexs.reserve(cm.mi.m_Vertexs.size() + 3);
						cm.mi.m_VertexsColor.reserve(cm.mi.m_VertexsColor.size() + 3);
						cm.mi.m_Indices.reserve(cm.mi.m_Indices.size() + 1);
						cm.mi.m_VertexsNormals.reserve(cm.mi.m_VertexsNormals.size() + 3);

						cm.mi.m_Vertexs.emplace_back(v1);
						cm.mi.m_Vertexs.emplace_back(v2);
						cm.mi.m_Vertexs.emplace_back(v3);

						cm.mi.m_VertexsNormals.emplace_back(n1);
						cm.mi.m_VertexsNormals.emplace_back(n2);
						cm.mi.m_VertexsNormals.emplace_back(n3);

						cm.mi.m_VertexsColor.emplace_back(c1);
						cm.mi.m_VertexsColor.emplace_back(c2);
						cm.mi.m_VertexsColor.emplace_back(c3);

						cm.mi.m_Indices.emplace_back(baseIdx, baseIdx + 1, baseIdx + 2);
					}

					if (!cm.mi.m_Vertexs.empty())
						myMeshes.emplace_back(std::move(cm));
				}
#endif
			}
		);
	}

	std::unordered_set<GridCoord, GridCoordHash> invalidSet(
		invalidVoxelCoords.begin(), invalidVoxelCoords.end());

	for (const auto& gc : invalidSet)
	{
		size_t blockId = getBlockId(gc);
		auto itBlock = _meshBlocks.find(blockId);
		if (itBlock == _meshBlocks.end())
			continue;

		auto& block = itBlock->second;
		auto itChunk = block.chunkMap.find(gc);
		if (itChunk != block.chunkMap.end())
		{
			block.needRefresh = true;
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
mastercontrol::ScanChunkMesh RealtimeMarchingCubes<LeafData>::MeshForParall::GetChunkColorMesh(bool mergeVertices)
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

	return occupied_coords.size();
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
