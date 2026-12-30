#pragma once

#include "muv/Mesh.h"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace muv {

/// 几何体安全检查结果（只读统计，不修改网格）。
/// 用于非流形几何体（Non-manifold）异常保护、损坏数据边界测试与面板状态提示。
struct MeshSanity {
    std::size_t invalidFaces = 0;       ///< firstCorner/cornerCount 越出 corners 区间
    std::size_t degenerateFaces = 0;    ///< 少于 3 个角，或同一面内重复引用同一 3D 顶点
    std::size_t invalidCorners = 0;     ///< vertex / uv 索引越界
    std::size_t nonFiniteCorners = 0;   ///< 位置或 UV 含 NaN / Inf
    std::size_t nonManifoldEdges = 0;   ///< 被超过 2 个面共享的 3D 边
    std::size_t nonManifoldUvEdges = 0; ///< 被超过 2 个面共享的 UV 边

    bool hasInvalid() const
    {
        return invalidFaces > 0 || invalidCorners > 0 || nonFiniteCorners > 0;
    }

    bool hasNonManifold() const { return nonManifoldEdges > 0 || nonManifoldUvEdges > 0; }
};

/// 统计网格中的损坏 / 退化 / 非流形情况；所有访问均带边界检查，可安全用于损坏数据。
MeshSanity inspectMesh(const Mesh& mesh);

/// 安全获取面的角区间：要求 firstCorner..firstCorner+cornerCount 位于 corners 内。
/// 与 Picking / Selection 中的同名局部函数语义一致，供各模块共享。
inline bool faceCornerRange(const Mesh& mesh, std::uint32_t face, std::uint32_t& first,
                            std::uint32_t& deg)
{
    if (face >= mesh.faces.size()) {
        return false;
    }
    const Face& f = mesh.faces[face];
    if (f.cornerCount < 3 || f.firstCorner >= mesh.corners.size()) {
        return false;
    }
    if (static_cast<std::uint64_t>(f.firstCorner) + static_cast<std::uint64_t>(f.cornerCount) >
        static_cast<std::uint64_t>(mesh.corners.size())) {
        return false;
    }
    first = f.firstCorner;
    deg = f.cornerCount;
    return true;
}

inline bool finiteVec2(const Vec2& v)
{
    return std::isfinite(v.u) && std::isfinite(v.v);
}

inline bool finiteVec3(const Vec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

} // namespace muv
