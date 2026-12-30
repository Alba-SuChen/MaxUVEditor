#pragma once

#include "muv/Mesh.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// 拾取结果：index 含义由调用接口决定（UV 顶点 / 拓扑边 / 面）。
struct PickHit {
    bool hit = false;
    std::uint32_t index = kInvalidIndex;
    float distance = 0.0f; ///< 点到分量最近距离（世界单位；面为 0）
};

/// 2D 均匀网格拾取加速结构（UV 包围盒上的均匀网格，面按 AABB 插入、顶点按所在格插入）。
/// 纯 CPU / 不依赖 Qt；用于点选（顶点 / 边 / 面）与框选（矩形范围查询）。
class PickIndex {
public:
    void clear();
    void build(const Mesh& mesh, const UvTopology& topo);

    bool built() const { return built_; }
    /// 网格分辨率（每轴格数；空网格为 0）。
    std::uint32_t resolution() const { return res_; }
    /// 插入的“面-格”引用总数（诊断用）。
    std::size_t faceRefCount() const { return cellFaceData_.size(); }

    /// 最近 UV 顶点（距离 <= tolerance）。
    PickHit pickVertex(const Mesh& mesh, const Vec2& p, float tolerance) const;
    /// 最近 UV 边（线段距离 <= tolerance；返回拓扑边索引）。
    PickHit pickEdge(const Mesh& mesh, const UvTopology& topo, const Vec2& p, float tolerance) const;
    /// 包含该点的面（点在多边形内，含边界；按面索引升序首个命中）。
    PickHit pickFace(const Mesh& mesh, const Vec2& p) const;

    /// 框选（部分选中）：矩形内的 UV 顶点 / 与矩形有交集的边 / 与矩形有任意重叠的面（升序）。
    std::vector<std::uint32_t> verticesInRect(const Mesh& mesh, const Rect2& rect) const;
    std::vector<std::uint32_t> edgesInRect(const Mesh& mesh, const UvTopology& topo, const Rect2& rect) const;
    std::vector<std::uint32_t> facesInRect(const Mesh& mesh, const Rect2& rect) const;

private:
    std::uint32_t cellX(float u) const;
    std::uint32_t cellY(float v) const;
    void cellRange(const Rect2& r, std::uint32_t& x0, std::uint32_t& y0, std::uint32_t& x1, std::uint32_t& y1) const;

    bool built_ = false;
    std::uint32_t res_ = 0;
    Rect2 bounds_;
    float cellW_ = 1.0f;
    float cellH_ = 1.0f;

    std::vector<std::uint32_t> cellFaceStart_; ///< res_*res_ + 1
    std::vector<std::uint32_t> cellFaceData_;
    std::vector<std::uint32_t> cellVertStart_;
    std::vector<std::uint32_t> cellVertData_;
};

/// 点到线段最近距离（t 为线段参数 [0,1]，可选输出）。
float pointSegmentDistance(const Vec2& p, const Vec2& a, const Vec2& b, float* tOut = nullptr);

/// 点是否在多边形内（扇形三角化，边界视为在内）。
bool pointInPolygonFan(const Mesh& mesh, std::uint32_t faceIndex, const Vec2& p);

} // namespace muv
