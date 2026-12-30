#pragma once

#include "muv/Mesh.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// UV 选择模式（工具栏 4 种模式；Island 以“面”为活动分量，但点击整座 UV 岛）。
enum class SelMode : std::uint8_t {
    Vertex = 0, ///< UV 顶点
    Edge = 1,   ///< UV 边（同一对 UV 索引）
    Face = 2,   ///< UV 面
    Island = 3  ///< UV 孤岛（连通分量，活动掩码为面）
};

/// UV 拓扑边：连接两个 UV 顶点索引 a < b（UV 空间连通；两个面只有在共享同一对 UV 索引时
/// 才视为连通，因此接缝处自然断开）。
struct UvEdge {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::vector<std::uint32_t> faces; ///< 共享该边的面索引

    bool boundary() const { return faces.size() < 2; }
};

/// UV 拓扑与邻接表：把角（corner）索引映射为 UV 顶点 / UV 边 / 面 / UV 孤岛。
/// 构建一次即可供拾取、选择转换、Loop/Ring、孤岛选择与 3D 子对象选择双向映射复用。
class UvTopology {
public:
    void clear();
    void build(const Mesh& mesh);

    bool built() const { return built_; }
    std::size_t vertexCount() const { return vertexCount_; }
    std::size_t faceCount() const { return faceCount_; }
    std::size_t edgeCount() const { return edgeList_.size(); }
    std::size_t islandCount() const { return islandCount_; }

    const UvEdge& edge(std::uint32_t e) const { return edgeList_[e]; }
    const std::vector<UvEdge>& edges() const { return edgeList_; }

    /// 按 UV 索引对查找边（顺序无关）；不存在返回 kInvalidIndex。
    std::uint32_t findEdge(std::uint32_t uvA, std::uint32_t uvB) const;

    /// 面 f 的角数（= 该面的 UV 边数）。
    std::uint32_t faceDegree(std::uint32_t face) const;
    /// 面 f 的第 k 条边（角 k → 角 (k+1)%deg）；非法 / 退化角返回 kInvalidIndex。
    std::uint32_t faceEdge(std::uint32_t face, std::uint32_t k) const;
    /// 面的孤岛编号；非法面返回 kInvalidIndex。
    std::uint32_t faceIsland(std::uint32_t face) const;
    /// UV 顶点所属孤岛（取其首个相邻面）；孤立顶点返回 kInvalidIndex。
    std::uint32_t vertexIsland(std::uint32_t uv) const;

    /// 与 UV 顶点相邻的边 / 面（升序，去重）。
    std::vector<std::uint32_t> vertexEdges(std::uint32_t uv) const;
    std::vector<std::uint32_t> vertexFaces(std::uint32_t uv) const;

    /// 与 seedFace 处于同一 UV 孤岛的全部面（升序；非法返回空）。
    std::vector<std::uint32_t> islandFaces(std::uint32_t seedFace) const;

private:
    bool built_ = false;
    std::uint32_t vertexCount_ = 0;
    std::uint32_t faceCount_ = 0;
    std::uint32_t islandCount_ = 0;

    std::vector<UvEdge> edgeList_;
    std::vector<std::uint32_t> faceDeg_;
    std::vector<std::uint32_t> faceEdgeStart_; ///< 大小 faceCount_ + 1
    std::vector<std::uint32_t> faceEdgeData_;  ///< 与角位置一一对应（退化 / 非法为 kInvalidIndex）
    std::vector<std::uint32_t> faceIsland_;
    std::vector<std::uint32_t> vertexIsland_;

    // 顶点邻接 CSR
    std::vector<std::uint32_t> vertexEdgeStart_;
    std::vector<std::uint32_t> vertexEdgeData_;
    std::vector<std::uint32_t> vertexFaceStart_;
    std::vector<std::uint32_t> vertexFaceData_;
};

/// 边循环（Loop，Max 语义）：连续边链。从种子边两端沿四边形网格“直行”双向延续：
/// - 内部边：经由 4 度且相邻 4 面均为四边形的规则内部 UV 顶点穿过对边继续；
/// - 边界边：经由 3 边 2 四边形的规则直线边界 UV 顶点沿同侧开放边界继续，遇角点（2 边 1 面）停靠；
/// - 遇 UV 开放边界/接缝断开、非四边形（三角形/N-gon）、极点（边数不符或非流形歧义）或已访问边（闭合环）自然停止。
/// 结果包含种子边且按遍历顺序去重。
std::vector<std::uint32_t> edgeLoop(const UvTopology& topo, std::uint32_t seedEdge);

/// 边环形（Ring，Max 语义）：平行边环。在偶数边数面中取对边并跨到另一侧面继续
/// （平面网格上水平边 → 该列堆叠的水平边；立方体竖边 → 4 条竖边）。两侧各一个方向。
std::vector<std::uint32_t> edgeRing(const UvTopology& topo, std::uint32_t seedEdge);

} // namespace muv
