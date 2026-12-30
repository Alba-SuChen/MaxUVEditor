#include "muv/Overlay3D.h"

#include "muv/MeshGuard.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace muv {

namespace {

using Segment = std::pair<Vec3, Vec3>;

std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b)
{
    if (a > b) {
        std::swap(a, b);
    }
    return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
}

Vec3 lerp(const Vec3& a, const Vec3& b, float t)
{
    return a + (b - a) * t;
}

bool faceRangeOk(const Mesh& mesh, const Face& face)
{
    if (face.cornerCount == 0 || face.firstCorner >= mesh.corners.size()) {
        return false;
    }
    return static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount <=
           static_cast<std::uint64_t>(mesh.corners.size());
}

bool validCorner(const Mesh& mesh, const Corner& c)
{
    return c.vertex < mesh.positions.size() && c.uv < mesh.uvs.size() &&
           finiteVec3(mesh.positions[c.vertex]) && finiteVec2(mesh.uvs[c.uv]);
}

} // namespace

void Overlay3DData::clear()
{
    markers.clear();
    segments.clear();
    fillSegments.clear();
    seamSegments.clear();
}

bool Overlay3DData::empty() const
{
    return markers.empty() && segments.empty() && fillSegments.empty() && seamSegments.empty();
}

Overlay3DData buildOverlay3D(const Mesh& mesh, const UvTopology& topo, SelMode mode,
                             const Selection& selection, const Overlay3DOptions& options,
                             std::size_t faceBegin, std::size_t faceEnd)
{
    Overlay3DData out;
    if (mesh.faces.empty() || !topo.built()) {
        return out;
    }

    const std::size_t faceCount = mesh.faces.size();
    const std::size_t posCount = mesh.positions.size();
    // 批次 32：面区间切片（多物体合并网格按对象分片生成覆盖层）；越界安全收窄。
    const std::size_t begin = std::min(faceBegin, faceCount);
    const std::size_t end = std::min(faceEnd, faceCount);
    if (end <= begin) {
        return out;
    }

    // ---- UV 切线：UV 空间只被一个面使用的边（含接缝与开放边界），按 3D 顶点对去重 ----
    if (options.showSeams) {
        std::unordered_set<std::uint64_t> seen;
        for (std::size_t f = begin; f < end; ++f) {
            const Face& face = mesh.faces[f];
            if (face.cornerCount < 2 || !faceRangeOk(mesh, face)) {
                continue;
            }
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const std::uint32_t e = topo.faceEdge(static_cast<std::uint32_t>(f), k);
                if (e == kInvalidIndex || !topo.edge(e).boundary()) {
                    continue;
                }
                const Corner& c0 = mesh.corners[face.firstCorner + k];
                const Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % face.cornerCount];
                if (!validCorner(mesh, c0) || !validCorner(mesh, c1)) {
                    continue;
                }
                if (seen.insert(edgeKey(c0.vertex, c1.vertex)).second) {
                    out.seamSegments.emplace_back(mesh.positions[c0.vertex], mesh.positions[c1.vertex]);
                    if (out.seamSegments.size() >= options.maxSeamSegments) {
                        break;
                    }
                }
            }
            if (out.seamSegments.size() >= options.maxSeamSegments) {
                break;
            }
        }
    }

    if (!options.showSelection) {
        return out;
    }

    const bool hasVertMask = selection.verts.size() >= mesh.uvs.size();
    const bool hasEdgeMask = selection.edges.size() >= topo.edgeCount();
    const bool hasFaceMask = selection.faces.size() >= faceCount;

    switch (mode) {
    case SelMode::Vertex: {
        if (!hasVertMask) {
            break;
        }
        std::vector<std::uint8_t> seen(posCount, 0);
        bool full = false;
        for (std::size_t f = begin; f < end && !full; ++f) {
            const Face& face = mesh.faces[f];
            if (!faceRangeOk(mesh, face)) {
                continue;
            }
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const Corner& c = mesh.corners[face.firstCorner + k];
                if (!validCorner(mesh, c) || !selection.verts[c.uv] || seen[c.vertex]) {
                    continue;
                }
                seen[c.vertex] = 1;
                out.markers.push_back(mesh.positions[c.vertex]);
                if (out.markers.size() >= options.maxMarkers) {
                    full = true;
                    break;
                }
            }
        }
        break;
    }
    case SelMode::Edge: {
        if (!hasEdgeMask) {
            break;
        }
        std::unordered_set<std::uint64_t> seen;
        bool full = false;
        for (std::size_t f = begin; f < end && !full; ++f) {
            const Face& face = mesh.faces[f];
            if (face.cornerCount < 2 || !faceRangeOk(mesh, face)) {
                continue;
            }
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const std::uint32_t e = topo.faceEdge(static_cast<std::uint32_t>(f), k);
                if (e == kInvalidIndex || !selection.edges[e]) {
                    continue;
                }
                const Corner& c0 = mesh.corners[face.firstCorner + k];
                const Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % face.cornerCount];
                if (!validCorner(mesh, c0) || !validCorner(mesh, c1)) {
                    continue;
                }
                if (seen.insert(edgeKey(c0.vertex, c1.vertex)).second) {
                    out.segments.emplace_back(mesh.positions[c0.vertex], mesh.positions[c1.vertex]);
                    if (out.segments.size() >= options.maxSegments) {
                        full = true;
                        break;
                    }
                }
            }
        }
        break;
    }
    case SelMode::Face:
    case SelMode::Island: {
        if (!hasFaceMask) {
            break;
        }
        std::size_t selectedFaces = 0;
        for (std::size_t f = begin; f < end; ++f) {
            if (selection.faces[f]) {
                ++selectedFaces;
            }
        }
        if (selectedFaces == 0) {
            break;
        }
        // 选中面越多，剖面线越稀（对齐参考实现的 3 / 2 / 1 档）。
        const std::uint32_t baseSteps = selectedFaces <= 30 ? 3u : (selectedFaces <= 100 ? 2u : 1u);
        // 强度 0..1 缩放剖面线档数：0 不填充，越低越稀疏（视觉上更淡，GraphicsWindow 线段无 alpha）。
        const float strength = std::min(1.0f, std::max(0.0f, options.faceFillStrength));
        std::uint32_t hatchSteps = 0;
        if (strength > 0.01f) {
            hatchSteps = static_cast<std::uint32_t>(std::max(1.0, std::floor(baseSteps * strength + 0.5)));
            hatchSteps = std::min(baseSteps, hatchSteps);
        }

        std::unordered_set<std::uint64_t> seen;
        for (std::size_t f = begin; f < end; ++f) {
            if (!selection.faces[f]) {
                continue;
            }
            const Face& face = mesh.faces[f];
            if (face.cornerCount < 3 || !faceRangeOk(mesh, face)) {
                continue;
            }
            bool valid = true;
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                if (!validCorner(mesh, mesh.corners[face.firstCorner + k])) {
                    valid = false;
                    break;
                }
            }
            if (!valid) {
                continue;
            }

            // 边界线段（跨接缝 / 共享 3D 边去重）
            for (std::uint32_t k = 0; k < face.cornerCount && out.segments.size() < options.maxSegments; ++k) {
                const Corner& c0 = mesh.corners[face.firstCorner + k];
                const Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % face.cornerCount];
                if (seen.insert(edgeKey(c0.vertex, c1.vertex)).second) {
                    out.segments.emplace_back(mesh.positions[c0.vertex], mesh.positions[c1.vertex]);
                }
            }

            // 剖面线填充
            if (!options.faceFill || hatchSteps == 0 || out.fillSegments.size() >= options.maxFillSegments) {
                continue;
            }
            const std::uint32_t n = face.cornerCount;
            if (n == 4) {
                const Vec3& p0 = mesh.positions[mesh.corners[face.firstCorner + 0].vertex];
                const Vec3& p1 = mesh.positions[mesh.corners[face.firstCorner + 1].vertex];
                const Vec3& p2 = mesh.positions[mesh.corners[face.firstCorner + 2].vertex];
                const Vec3& p3 = mesh.positions[mesh.corners[face.firstCorner + 3].vertex];
                for (std::uint32_t s = 1; s <= hatchSteps; ++s) {
                    const float t = static_cast<float>(s) / static_cast<float>(hatchSteps + 1);
                    if (out.fillSegments.size() >= options.maxFillSegments) {
                        break;
                    }
                    out.fillSegments.emplace_back(lerp(p0, p1, t), lerp(p3, p2, t));
                    if (hatchSteps >= 3 && out.fillSegments.size() < options.maxFillSegments) {
                        out.fillSegments.emplace_back(lerp(p0, p3, t), lerp(p1, p2, t));
                    }
                }
            } else {
                const Vec3& p0 = mesh.positions[mesh.corners[face.firstCorner + 0].vertex];
                for (std::uint32_t k = 1; k + 1 < n; ++k) {
                    const Vec3& p1 = mesh.positions[mesh.corners[face.firstCorner + k].vertex];
                    const Vec3& p2 = mesh.positions[mesh.corners[face.firstCorner + k + 1].vertex];
                    for (std::uint32_t s = 1; s <= hatchSteps; ++s) {
                        if (out.fillSegments.size() >= options.maxFillSegments) {
                            break;
                        }
                        const float t = static_cast<float>(s) / static_cast<float>(hatchSteps + 1);
                        out.fillSegments.emplace_back(lerp(p0, p1, t), lerp(p0, p2, t));
                    }
                }
            }
        }
        break;
    }
    default:
        break;
    }

    (void)posCount;
    return out;
}

namespace {

using QuantKey = std::array<long long, 3>;

struct QuantKeyHash {
    std::size_t operator()(const QuantKey& k) const
    {
        std::size_t h = 1469598103934665603ULL;
        for (long long v : k) {
            h ^= static_cast<std::size_t>(v);
            h *= 1099511628211ULL;
        }
        return h;
    }
};

QuantKey quantize(const Vec3& p)
{
    return QuantKey{{static_cast<long long>(std::llround(static_cast<double>(p.x) * 10000.0)),
                     static_cast<long long>(std::llround(static_cast<double>(p.y) * 10000.0)),
                     static_cast<long long>(std::llround(static_cast<double>(p.z) * 10000.0))}};
}

} // namespace

std::vector<std::vector<Vec3>> chainOverlaySegments(
    const std::vector<std::pair<Vec3, Vec3>>& segments,
    std::size_t maxChains, std::size_t maxKnots)
{
    std::vector<std::vector<Vec3>> chains;
    if (segments.empty() || maxChains == 0 || maxKnots < 2) {
        return chains;
    }

    struct Link {
        Vec3 a, b;
        QuantKey ka, kb;
        bool used = false;
    };
    std::vector<Link> links;
    links.reserve(segments.size());
    std::unordered_map<QuantKey, std::vector<std::size_t>, QuantKeyHash> adj;
    std::unordered_set<QuantKey, QuantKeyHash> seenEdges;

    for (const auto& seg : segments) {
        if (!finiteVec3(seg.first) || !finiteVec3(seg.second)) {
            continue; // 非有限坐标不参与折线链，避免量化溢出
        }
        const QuantKey ka = quantize(seg.first);
        const QuantKey kb = quantize(seg.second);
        if (ka == kb) {
            continue;
        }
        const QuantKey lo = ka < kb ? ka : kb;
        const QuantKey hi = ka < kb ? kb : ka;
        const QuantKey pairKey{{lo[0] * 1000000007LL + hi[0],
                                lo[1] * 1000000007LL + hi[1],
                                lo[2] * 1000000007LL + hi[2]}};
        if (!seenEdges.insert(pairKey).second) {
            continue;
        }
        const std::size_t idx = links.size();
        links.push_back(Link{seg.first, seg.second, ka, kb, false});
        adj[ka].push_back(idx);
        adj[kb].push_back(idx);
    }

    std::size_t totalKnots = 0;
    auto trace = [&](const QuantKey& startKey, bool loopOnly) {
        if (chains.size() >= maxChains || totalKnots + 2 > maxKnots) {
            return;
        }
        QuantKey cur = startKey;
        std::vector<Vec3> chain;
        const auto& inc = adj.find(cur);
        if (inc == adj.end() || inc->second.empty()) {
            return;
        }
        const Link& first = links[inc->second[0]];
        chain.push_back(cur == first.ka ? first.a : first.b);

        for (;;) {
            const auto it = adj.find(cur);
            if (it == adj.end()) {
                break;
            }
            std::size_t nextEdge = links.size();
            QuantKey nextKey = cur;
            for (std::size_t ei : it->second) {
                if (links[ei].used) {
                    continue;
                }
                nextEdge = ei;
                nextKey = (links[ei].ka == cur) ? links[ei].kb : links[ei].ka;
                break;
            }
            if (nextEdge == links.size()) {
                break;
            }
            if (totalKnots + chain.size() + 1 > maxKnots) {
                break;
            }
            Link& lnk = links[nextEdge];
            lnk.used = true;
            chain.push_back(nextKey == lnk.ka ? lnk.a : lnk.b);
            cur = nextKey;
            if (!loopOnly && adj[cur].size() != 2) {
                break;
            }
        }
        if (chain.size() >= 2) {
            totalKnots += chain.size();
            chains.push_back(std::move(chain));
        }
    };

    // 先从端点 / 分叉点出发（度 != 2），得到最长连续折线。
    for (const auto& kv : adj) {
        if (kv.second.size() != 2) {
            trace(kv.first, false);
        }
    }
    // 再追踪剩余的闭合环（所有顶点度均为 2）。
    for (std::size_t i = 0; i < links.size(); ++i) {
        if (!links[i].used) {
            trace(links[i].ka, true);
        }
    }
    return chains;
}

} // namespace muv
