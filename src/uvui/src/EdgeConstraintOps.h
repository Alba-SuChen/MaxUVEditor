#pragma once

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

#include "muv/Mesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"

namespace muvui {

inline std::uint64_t makeEdgeConstraintKey(std::uint32_t a, std::uint32_t b)
{
    const std::uint64_t lo = a < b ? a : b;
    const std::uint64_t hi = a < b ? b : a;
    return (lo << 32) | hi;
}

inline std::unordered_set<std::uint64_t> collectSelectedUvEdgeKeys(
    const muv::Mesh& mesh,
    const muv::UvTopology& topology,
    const muv::Selection& selection)
{
    std::unordered_set<std::uint64_t> keys;
    if (selection.mode == muv::SelMode::Edge) {
        const std::size_t ne = std::min(selection.edges.size(), topology.edgeCount());
        for (std::size_t e = 0; e < ne; ++e) {
            if (!selection.edges[e]) {
                continue;
            }
            const muv::UvEdge& edge = topology.edge(static_cast<std::uint32_t>(e));
            if (edge.a < mesh.uvs.size() && edge.b < mesh.uvs.size() && edge.a != edge.b) {
                keys.insert(makeEdgeConstraintKey(edge.a, edge.b));
            }
        }
    } else if (selection.mode == muv::SelMode::Vertex) {
        const std::size_t ne = topology.edgeCount();
        for (std::size_t e = 0; e < ne; ++e) {
            const muv::UvEdge& edge = topology.edge(static_cast<std::uint32_t>(e));
            if (edge.a < selection.verts.size() && edge.b < selection.verts.size()
                && edge.a < mesh.uvs.size() && edge.b < mesh.uvs.size()
                && selection.verts[edge.a] && selection.verts[edge.b] && edge.a != edge.b) {
                keys.insert(makeEdgeConstraintKey(edge.a, edge.b));
            }
        }
    }
    return keys;
}

/// 仅对当前选中的 UV 边施加 H/V 约束，不联动 3D 拓扑对侧 UV 壳对应边。
inline int applySelectedEdgeConstraint(
    const muv::Mesh& mesh,
    const muv::UvTopology& topology,
    const muv::Selection& selection,
    muv::EdgeConstraintAxis axis,
    std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis>& edgeConstraints)
{
    if (axis == muv::EdgeConstraintAxis::None) {
        return 0;
    }
    const std::unordered_set<std::uint64_t> selectedKeys =
        collectSelectedUvEdgeKeys(mesh, topology, selection);
    int changed = 0;
    for (const std::uint64_t key : selectedKeys) {
        auto it = edgeConstraints.find(key);
        if (it == edgeConstraints.end() || it->second != axis) {
            edgeConstraints[key] = axis;
            ++changed;
        }
    }
    return changed;
}

/// 仅清除当前选中 UV 边的约束（若未命中任何选中边，则清空全部约束并置 clearedAll=true）。
inline int clearSelectedEdgeConstraints(
    const muv::Mesh& mesh,
    const muv::UvTopology& topology,
    const muv::Selection& selection,
    std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis>& edgeConstraints,
    bool* clearedAll = nullptr)
{
    if (clearedAll) {
        *clearedAll = false;
    }
    if (edgeConstraints.empty()) {
        return 0;
    }
    const std::unordered_set<std::uint64_t> selectedKeys =
        collectSelectedUvEdgeKeys(mesh, topology, selection);
    int removed = 0;
    for (const std::uint64_t key : selectedKeys) {
        removed += static_cast<int>(edgeConstraints.erase(key));
    }
    if (removed == 0) {
        removed = static_cast<int>(edgeConstraints.size());
        edgeConstraints.clear();
        if (clearedAll) {
            *clearedAll = true;
        }
    }
    return removed;
}

} // namespace muvui
