#pragma once

#include "muv/Mesh.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace muv {

/// 3D 表面拓扑边（按 3D 顶点对唯一，a < b），记录共享该边的面。
struct MeshEdge {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::vector<std::uint32_t> faces;

    bool boundary() const { return faces.size() < 2; }
};

/// 3D 网格拓扑（按 corners[].vertex 的三维顶点连通性）：边 / 面边表 / 顶点邻接 CSR。
/// 与 UvTopology（UV 索引连通性）互补：Seam 标记与展平 chart 划分都基于 3D 拓扑。
class MeshTopology {
public:
    void clear();
    void build(const Mesh& mesh);

    bool built() const { return built_; }
    std::size_t vertexCount() const { return vertexCount_; }
    std::size_t faceCount() const { return faceCount_; }
    std::size_t edgeCount() const { return edges_.size(); }

    const MeshEdge& edge(std::uint32_t e) const { return edges_[e]; }
    const std::vector<MeshEdge>& edges() const { return edges_; }
    /// 按 3D 顶点对查找边（顺序无关）；不存在返回 kInvalidIndex。
    std::uint32_t findEdge(std::uint32_t v0, std::uint32_t v1) const;

    /// 面 f 的角数。
    std::uint32_t faceDegree(std::uint32_t face) const;
    /// 面 f 的第 k 条边（角 k → 角 (k+1)%deg）；退化 / 非法返回 kInvalidIndex。
    std::uint32_t faceEdge(std::uint32_t face, std::uint32_t k) const;
    std::vector<std::uint32_t> faceEdges(std::uint32_t face) const;

    /// 与 3D 顶点 v 相邻的边 / 面（升序去重）。
    std::vector<std::uint32_t> vertexEdges(std::uint32_t v) const;
    std::vector<std::uint32_t> vertexFaces(std::uint32_t v) const;

private:
    bool built_ = false;
    std::uint32_t vertexCount_ = 0;
    std::uint32_t faceCount_ = 0;
    std::vector<MeshEdge> edges_;
    std::vector<std::pair<std::uint64_t, std::uint32_t>> lookup_; ///< key=(min,max) 升序
    std::vector<std::uint32_t> faceDeg_;
    std::vector<std::uint32_t> faceEdgeStart_; ///< 大小 faceCount_ + 1
    std::vector<std::uint32_t> faceEdgeData_;
    std::vector<std::uint32_t> vertexEdgeStart_;
    std::vector<std::uint32_t> vertexEdgeData_;
    std::vector<std::uint32_t> vertexFaceStart_;
    std::vector<std::uint32_t> vertexFaceData_;
};

/// 边级接缝（Seam）标记：3D 表面上需要切开的边，作为展平 chart 的边界。
/// 由 UV 断开处 / 二面角锐边自动识别，或由 Split（切割）操作标记；Weld / Stitch 缝合后自动清除。
class SeamSet {
public:
    void clear();
    void build(const Mesh& mesh);
    bool built() const { return surface_.built(); }
    const MeshTopology& surface() const { return surface_; }

    void clearSeams();
    std::size_t edgeCount() const { return surface_.edgeCount(); }
    std::size_t seamCount() const;
    bool isSeam(std::uint32_t e) const;
    void setSeam(std::uint32_t e, bool on);
    bool toggleSeam(std::uint32_t e);
    std::uint32_t findEdge(std::uint32_t v0, std::uint32_t v1) const;
    bool isSeamBetween(std::uint32_t v0, std::uint32_t v1) const;
    std::vector<std::uint32_t> seamEdges() const;

    /// 从当前 UV 的断开处识别接缝：≥2 个相邻面未共享同一对 UV 索引的 3D 边；返回新标 seam 数。
    std::size_t markFromUvBreaks(const Mesh& mesh);
    /// 按二面角阈值标记锐边（相邻两面法线夹角 > angleDeg）；返回新标 seam 数。
    std::size_t markSharpEdges(const Mesh& mesh, float angleDeg);
    /// 按给定 3D 边集合重新同步：UV 连续 → 非 seam；断开 → seam（边界边不标 seam）。
    /// 返回 seam 标记发生变化的 3D 边数。
    std::size_t syncFromUv(const Mesh& mesh, const std::vector<std::uint32_t>& edges);
    /// 对全部 3D 边按 UV 连续性重算；返回 seam 标记发生变化的 3D 边数。
    std::size_t syncAllFromUv(const Mesh& mesh);

private:
    MeshTopology surface_;
    std::vector<std::uint8_t> seam_;
};

/// 面在 3D 边 (vA, vB) 上两个端点的 UV 索引（uvA 对应 vA，uvB 对应 vB）；面不含该边返回 false。
bool faceEdgeUvPair(const Mesh& mesh, std::uint32_t face, std::uint32_t vA, std::uint32_t vB,
                    std::uint32_t& uvA, std::uint32_t& uvB);

} // namespace muv
