#include "muv/RenderData.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

namespace muv {
namespace {

inline std::uint64_t packPair(std::uint32_t a, std::uint32_t b)
{
    if (a > b) {
        std::swap(a, b);
    }
    return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
}

struct EdgeEntry {
    std::uint32_t uvA = 0;
    std::uint32_t uvB = 0;
};

} // namespace

RenderBuffers buildRenderBuffers(const Mesh& mesh)
{
    RenderBuffers out;
    const std::size_t uvCount = mesh.uvs.size();
    if (uvCount == 0 || mesh.faces.empty() || mesh.corners.empty()) {
        return out;
    }

    out.vertexPositions.resize(uvCount * 2);
    for (std::size_t i = 0; i < uvCount; ++i) {
        out.vertexPositions[i * 2] = mesh.uvs[i].u;
        out.vertexPositions[i * 2 + 1] = mesh.uvs[i].v;
    }

    // ---- 遍历面：三角形扇形 + UV 边去重 + 精确索引接缝归组（与 Seams.cpp 一致）----
    std::vector<EdgeEntry> edges;
    edges.reserve(mesh.corners.size());
    std::unordered_map<std::uint64_t, std::uint32_t> uvEdgeIndex;    // UV 索引对 -> edges 下标
    std::unordered_map<std::uint64_t, std::uint64_t> geoFirstUvEdge;  // 3D 顶点索引对 -> 首个 UV 边 key
    std::unordered_set<std::uint64_t> seamKeys;

    const std::size_t cornerTotal = mesh.corners.size();
    const std::size_t posTotal = mesh.positions.size();

    for (std::uint32_t faceIdx = 0; faceIdx < mesh.faces.size(); ++faceIdx) {
        const Face& face = mesh.faces[faceIdx];
        if (face.cornerCount < 3) {
            continue;
        }
        if (static_cast<std::size_t>(face.firstCorner) + static_cast<std::size_t>(face.cornerCount) > cornerTotal) {
            continue; // 防御损坏数据
        }

        auto cornerUv = [&](std::uint32_t k, std::uint32_t& uvIdx) -> bool {
            const Corner& c = mesh.corners[static_cast<std::size_t>(face.firstCorner) + k];
            if (c.uv >= uvCount) {
                return false;
            }
            uvIdx = c.uv;
            return true;
        };

        // 扇形三角化（跳过 UV 退化三角形）
        bool baseOk = false;
        std::uint32_t baseUv = 0;
        baseOk = cornerUv(0, baseUv);
        if (baseOk) {
            for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
                std::uint32_t a = 0, b = 0;
                if (!cornerUv(k, a) || !cornerUv(k + 1, b)) {
                    continue;
                }
                if (baseUv == a || baseUv == b || a == b) {
                    continue;
                }
                out.fillIndices.push_back(baseUv);
                out.fillIndices.push_back(a);
                out.fillIndices.push_back(b);
                out.fillTriangleFaces.push_back(faceIdx);
            }
        }

        // 边收集
        const std::uint32_t first = face.firstCorner;
        const std::uint32_t deg = face.cornerCount;
        for (std::uint32_t k = 0; k < deg; ++k) {
            const Corner& ca = mesh.corners[static_cast<std::size_t>(first) + k];
            const Corner& cb = mesh.corners[static_cast<std::size_t>(first) + ((k + 1) % deg)];
            if (ca.uv >= uvCount || cb.uv >= uvCount || ca.uv == cb.uv) {
                continue;
            }
            const Vec2& ta = mesh.uvs[ca.uv];
            const Vec2& tb = mesh.uvs[cb.uv];
            if (ta.u == tb.u && ta.v == tb.v) {
                continue; // UV 端点重合，无可见边
            }
            const std::uint64_t uvKey = packPair(ca.uv, cb.uv);

            if (uvEdgeIndex.find(uvKey) == uvEdgeIndex.end()) {
                const std::uint32_t idx = static_cast<std::uint32_t>(edges.size());
                edges.push_back(EdgeEntry{ca.uv, cb.uv});
                uvEdgeIndex.emplace(uvKey, idx);
            }

            if (ca.vertex < posTotal && cb.vertex < posTotal && ca.vertex != cb.vertex) {
                const std::uint64_t geoKey = packPair(ca.vertex, cb.vertex);
                auto g = geoFirstUvEdge.find(geoKey);
                if (g == geoFirstUvEdge.end()) {
                    geoFirstUvEdge.emplace(geoKey, uvKey);
                } else if (g->second != uvKey) {
                    seamKeys.insert(g->second);
                    seamKeys.insert(uvKey);
                }
            }
        }
    }

    out.edgeIndices.reserve(edges.size() * 2);
    out.seamIndices.reserve(seamKeys.size() * 2);
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const std::uint64_t key = packPair(edges[i].uvA, edges[i].uvB);
        const bool seam = seamKeys.find(key) != seamKeys.end();
        std::vector<std::uint32_t>& dst = seam ? out.seamIndices : out.edgeIndices;
        dst.push_back(edges[i].uvA);
        dst.push_back(edges[i].uvB);
    }
    return out;
}

bool updateVertexPosition(RenderBuffers& out, std::uint32_t uvIndex, const Vec2& uv)
{
    const std::size_t n = out.uvVertexCount();
    if (uvIndex >= n) {
        return false;
    }
    const std::size_t i = static_cast<std::size_t>(uvIndex) * 2;
    out.vertexPositions[i] = uv.u;
    out.vertexPositions[i + 1] = uv.v;
    return true;
}

VertexUpdate syncVertexPositions(RenderBuffers& out,
                                 const std::vector<Vec2>& uvs,
                                 const std::vector<std::uint32_t>& uvIndices)
{
    VertexUpdate update;
    const std::size_t limit = std::min(uvs.size(), out.uvVertexCount());
    for (const std::uint32_t idx : uvIndices) {
        if (idx >= limit) {
            continue;
        }
        const std::size_t i = static_cast<std::size_t>(idx) * 2;
        const float u = uvs[idx].u;
        const float v = uvs[idx].v;
        if (out.vertexPositions[i] == u && out.vertexPositions[i + 1] == v) {
            continue;
        }
        out.vertexPositions[i] = u;
        out.vertexPositions[i + 1] = v;
        if (!update.changed) {
            update.changed = true;
            update.first = idx;
            update.last = idx;
        } else {
            update.first = std::min(update.first, idx);
            update.last = std::max(update.last, idx);
        }
        ++update.count;
    }
    return update;
}

VertexUpdate syncVertexPositionsRange(RenderBuffers& out,
                                      const std::vector<Vec2>& uvs,
                                      std::uint32_t first,
                                      std::uint32_t last)
{
    VertexUpdate update;
    const std::size_t limit = std::min(uvs.size(), out.uvVertexCount());
    if (limit == 0 || first >= limit || first > last) {
        return update;
    }
    if (last >= limit) {
        last = static_cast<std::uint32_t>(limit - 1);
    }
    for (std::uint32_t idx = first;; ++idx) {
        const std::size_t i = static_cast<std::size_t>(idx) * 2;
        const float u = uvs[idx].u;
        const float v = uvs[idx].v;
        if (out.vertexPositions[i] != u || out.vertexPositions[i + 1] != v) {
            out.vertexPositions[i] = u;
            out.vertexPositions[i + 1] = v;
            if (!update.changed) {
                update.changed = true;
                update.first = idx;
                update.last = idx;
            } else {
                update.last = idx;
            }
            ++update.count;
        }
        if (idx == last) {
            break;
        }
    }
    return update;
}

SelectionRenderBatches partitionRenderBuffersBySelection(const RenderBuffers& buffers,
                                                         const UvTopology& topology,
                                                         const Selection& selection)
{
    SelectionRenderBatches out;

    // 1) 面填充：仅 Face / Island 模式按每个面自身选中状态拆分；Edge / Vertex 模式全部归入未选中段。
    const bool faceMode = (selection.mode == SelMode::Face || selection.mode == SelMode::Island);
    if (!faceMode || selection.faces.empty() || buffers.fillTriangleFaces.empty()) {
        out.fillIndices = buffers.fillIndices;
        out.fillUnselectedCount = out.fillIndices.size();
        out.fillSelectedCount = 0;
    } else {
        std::vector<std::uint32_t> selectedFill;
        out.fillIndices.reserve(buffers.fillIndices.size());
        selectedFill.reserve(buffers.fillIndices.size() / 4);
        const std::size_t triCount = buffers.fillIndices.size() / 3;
        for (std::size_t t = 0; t < triCount; ++t) {
            const std::size_t base = t * 3;
            const bool sel = (t < buffers.fillTriangleFaces.size()
                              && buffers.fillTriangleFaces[t] < selection.faces.size()
                              && selection.faces[buffers.fillTriangleFaces[t]] != 0);
            std::vector<std::uint32_t>& dst = sel ? selectedFill : out.fillIndices;
            dst.push_back(buffers.fillIndices[base]);
            dst.push_back(buffers.fillIndices[base + 1]);
            dst.push_back(buffers.fillIndices[base + 2]);
        }
        out.fillUnselectedCount = out.fillIndices.size();
        out.fillSelectedCount = selectedFill.size();
        out.fillIndices.insert(out.fillIndices.end(), selectedFill.begin(), selectedFill.end());
    }

    // 2) 边 / 接缝边：按每条边自身（Edge 模式）或所属面（Face / Island 模式）拆分；Vertex 模式全部归入未选中段。
    auto isEdgeSelected = [&](std::uint32_t uvA, std::uint32_t uvB) -> bool {
        if (selection.mode == SelMode::Vertex || !topology.built()) {
            return false;
        }
        const std::uint32_t e = topology.findEdge(uvA, uvB);
        if (e == kInvalidIndex) {
            return false;
        }
        if (selection.mode == SelMode::Edge) {
            return e < selection.edges.size() && selection.edges[e] != 0;
        }
        // Face / Island 模式：边属于至少一个选中面才高亮，避免相邻未选中边半截串色。
        for (const std::uint32_t f : topology.edge(e).faces) {
            if (f < selection.faces.size() && selection.faces[f] != 0) {
                return true;
            }
        }
        return false;
    };

    auto partitionLines = [&](const std::vector<std::uint32_t>& src,
                              std::vector<std::uint32_t>& dst,
                              std::size_t& unselCount,
                              std::size_t& selCount) {
        if (selection.mode == SelMode::Vertex || !topology.built() || src.empty()) {
            dst = src;
            unselCount = dst.size();
            selCount = 0;
            return;
        }
        std::vector<std::uint32_t> selected;
        dst.reserve(src.size());
        selected.reserve(src.size() / 4);
        for (std::size_t i = 0; i + 1 < src.size(); i += 2) {
            const std::uint32_t a = src[i];
            const std::uint32_t b = src[i + 1];
            std::vector<std::uint32_t>& target = isEdgeSelected(a, b) ? selected : dst;
            target.push_back(a);
            target.push_back(b);
        }
        unselCount = dst.size();
        selCount = selected.size();
        dst.insert(dst.end(), selected.begin(), selected.end());
    };

    partitionLines(buffers.edgeIndices, out.edgeIndices, out.edgeUnselectedCount, out.edgeSelectedCount);
    partitionLines(buffers.seamIndices, out.seamIndices, out.seamUnselectedCount, out.seamSelectedCount);
    return out;
}

} // namespace muv
