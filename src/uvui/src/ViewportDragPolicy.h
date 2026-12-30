#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "muv/Mesh.h"
#include "muv/Picking.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

namespace muv {

/// 视口左键拖拽意图分类（纯 C++，无 Qt 依赖，便于离线单测）。
enum class ViewportDragIntent {
    Marquee,           ///< 框选（包括点/边模式下从 UV 面内部空白处起拖）
    DirectTransform,   ///< 命中变换手柄或当前层级已选可移动元素，直接进入变换
    ImplicitTransform, ///< 悬停直拖：未选中但直接命中当前层级可移动元素（或面/孤岛），先选中再变换
};

struct ImplicitTransformTarget {
    char kind = 0;                        ///< 'v' 顶点 / 'e' 边 / 'f' 面 / 'i' 孤岛
    std::uint32_t index = kInvalidIndex;
    std::vector<std::uint32_t> islandFaces;
};

inline bool isUvPinned(const std::vector<std::uint8_t>& pinned, std::uint32_t uv)
{
    return uv < pinned.size() && pinned[uv] != 0;
}

/// 判定给定世界坐标是否命中“当前选区内可直接进入变换的元素”。
/// - 顶点模式：仅命中已选顶点才返回 true（从面内空白处起拖绝不误触发变换）。
/// - 边模式：仅命中已选边才返回 true（从面内空白处起拖绝不误触发变换）。
/// - 面 / 孤岛模式：命中已选顶点或所有顶点均已选中的面内任意位置均可直接变换。
inline bool canDirectTransformAt(const Mesh& mesh,
                                 const UvTopology& topology,
                                 const PickIndex& pickIndex,
                                 const Selection& selection,
                                 const std::vector<std::uint8_t>& pinned,
                                 const Vec2& world,
                                 float tol)
{
    if (selection.empty() || mesh.uvs.empty() || selection.verts.size() != mesh.uvs.size()) {
        return false;
    }
    bool anyMovable = pinned.empty();
    if (!anyMovable) {
        for (std::size_t i = 0; i < selection.verts.size(); ++i) {
            if (selection.verts[i] && !isUvPinned(pinned, static_cast<std::uint32_t>(i))) {
                anyMovable = true;
                break;
            }
        }
    }
    if (!anyMovable) {
        return false;
    }

    switch (selection.mode) {
    case SelMode::Vertex: {
        const PickHit vh = pickIndex.pickVertex(mesh, world, tol);
        return vh.hit && vh.index < selection.verts.size() && selection.verts[vh.index] != 0;
    }
    case SelMode::Edge: {
        if (selection.edges.size() != topology.edgeCount()) {
            return false;
        }
        const PickHit eh = pickIndex.pickEdge(mesh, topology, world, tol);
        return eh.hit && eh.index < selection.edges.size() && selection.edges[eh.index] != 0;
    }
    case SelMode::Face:
    case SelMode::Island: {
        const PickHit vh = pickIndex.pickVertex(mesh, world, tol);
        if (vh.hit && vh.index < selection.verts.size() && selection.verts[vh.index] != 0) {
            return true;
        }
        const PickHit fh = pickIndex.pickFace(mesh, world);
        if (fh.hit && fh.index < mesh.faces.size()) {
            const Face& face = mesh.faces[fh.index];
            if (face.cornerCount >= 3 && face.firstCorner + face.cornerCount <= mesh.corners.size()) {
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                    if (uv >= selection.verts.size() || selection.verts[uv] == 0) {
                        return false;
                    }
                }
                return true;
            }
        }
        return false;
    }
    }
    return false;
}

/// 解析悬停直拖（未提前点选）的隐式目标。
/// - 顶点 / 边模式仅当直接命中点 / 边元素时才生效，落在面内空白处不回退到整块孤岛。
/// - 面 / 孤岛模式保持按面 / 孤岛命中。
inline bool findImplicitTransformTarget(const Mesh& mesh,
                                        const UvTopology& topology,
                                        const PickIndex& pickIndex,
                                        SelMode mode,
                                        const std::vector<std::uint8_t>& pinned,
                                        const Vec2& world,
                                        float tol,
                                        bool rotateOrScale,
                                        ImplicitTransformTarget* out = nullptr)
{
    if (mesh.uvs.empty()) {
        return false;
    }

    char kind = 0;
    std::uint32_t index = kInvalidIndex;
    if (mode == SelMode::Vertex) {
        const PickHit vh = pickIndex.pickVertex(mesh, world, tol);
        if (vh.hit && vh.index < mesh.uvs.size()) {
            kind = 'v';
            index = vh.index;
        }
    } else if (mode == SelMode::Edge) {
        const PickHit eh = pickIndex.pickEdge(mesh, topology, world, tol);
        if (eh.hit && eh.index < topology.edgeCount()) {
            kind = 'e';
            index = eh.index;
        }
    } else {
        const PickHit fh = pickIndex.pickFace(mesh, world);
        if (fh.hit && fh.index < mesh.faces.size()) {
            kind = (mode == SelMode::Face) ? 'f' : 'i';
            index = fh.index;
        }
    }
    if (kind == 0) {
        return false;
    }

    // 顶点模式旋转 / 缩放：单顶点绕自身无意义，悬停顶点时提升为所在 UV 孤岛（整壳）。
    if (kind == 'v' && rotateOrScale && topology.built()) {
        const std::vector<std::uint32_t> faces = topology.vertexFaces(index);
        if (!faces.empty()) {
            kind = 'i';
            index = faces.front();
        }
    }

    auto faceHasUnpinned = [&](std::uint32_t f) {
        if (f >= mesh.faces.size()) {
            return false;
        }
        const Face& face = mesh.faces[f];
        if (face.cornerCount < 3 || face.firstCorner + face.cornerCount > mesh.corners.size()) {
            return false;
        }
        if (pinned.empty()) {
            return true;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            if (!isUvPinned(pinned, mesh.corners[face.firstCorner + k].uv)) {
                return true;
            }
        }
        return false;
    };

    std::vector<std::uint32_t> islandFaces;
    if (kind == 'i') {
        if (topology.built()) {
            islandFaces = topology.islandFaces(index);
        }
        if (islandFaces.empty() && index < mesh.faces.size()) {
            islandFaces.push_back(index);
        }
        bool movable = false;
        if (pinned.empty()) {
            movable = !islandFaces.empty();
        } else {
            for (const std::uint32_t f : islandFaces) {
                if (faceHasUnpinned(f)) {
                    movable = true;
                    break;
                }
            }
        }
        if (!movable) {
            return false;
        }
    } else if (kind == 'v') {
        if (index >= mesh.uvs.size() || isUvPinned(pinned, index)) {
            return false;
        }
    } else if (kind == 'e') {
        const UvEdge& edge = topology.edge(index);
        const bool movable = pinned.empty()
                             || (edge.a < mesh.uvs.size() && !isUvPinned(pinned, edge.a))
                             || (edge.b < mesh.uvs.size() && !isUvPinned(pinned, edge.b));
        if (!movable) {
            return false;
        }
    } else if (kind == 'f') {
        if (!faceHasUnpinned(index)) {
            return false;
        }
    }

    if (out) {
        out->kind = kind;
        out->index = index;
        out->islandFaces = std::move(islandFaces);
    }
    return true;
}

/// 综合判定左键按下拖动时的最终交互意图（纯函数）。
inline ViewportDragIntent classifyViewportDrag(const Mesh& mesh,
                                               const UvTopology& topology,
                                               const PickIndex& pickIndex,
                                               const Selection& selection,
                                               const std::vector<std::uint8_t>& pinned,
                                               const Vec2& world,
                                               float tol,
                                               bool editable,
                                               bool busyComputing,
                                               bool transformIsSelect,
                                               bool rotateOrScale,
                                               bool gizmoHit)
{
    if (!editable || busyComputing || transformIsSelect) {
        return ViewportDragIntent::Marquee;
    }
    if (gizmoHit) {
        return ViewportDragIntent::DirectTransform;
    }
    if (canDirectTransformAt(mesh, topology, pickIndex, selection, pinned, world, tol)) {
        return ViewportDragIntent::DirectTransform;
    }
    if (findImplicitTransformTarget(mesh, topology, pickIndex, selection.mode, pinned, world, tol,
                                    rotateOrScale, nullptr)) {
        return ViewportDragIntent::ImplicitTransform;
    }
    return ViewportDragIntent::Marquee;
}

} // namespace muv
