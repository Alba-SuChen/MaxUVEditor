// 一键智能切缝阶段 2：拓扑开缝（封闭壳极点隐蔽缝 / 筒状壳最短纵向缝）。
// 语义移植自参考插件 core/uv_ops_smart_seam.py（auto_smart_seams 阶段 2）。
#include "muv/UvTools.h"

#include "muv/Seams.h"
#include "muv/UvOps.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace muv {
namespace {

constexpr double kPi = 3.14159265358979323846;

std::uint64_t makeGeoKey(std::uint32_t a, std::uint32_t b)
{
    if (a > b) {
        std::swap(a, b);
    }
    return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
}

Vec3 newellNormal(const Mesh& mesh, std::uint32_t f)
{
    Vec3 n{0.0f, 0.0f, 0.0f};
    if (f >= mesh.faces.size()) {
        return n;
    }
    const Face& face = mesh.faces[f];
    if (face.cornerCount < 3 || face.firstCorner + face.cornerCount > mesh.corners.size()) {
        return n;
    }
    for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
        const Corner& c0 = mesh.corners[face.firstCorner + k];
        const Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % face.cornerCount];
        if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()) {
            continue;
        }
        const Vec3& p0 = mesh.positions[c0.vertex];
        const Vec3& p1 = mesh.positions[c1.vertex];
        n.x += (p0.y - p1.y) * (p0.z + p1.z);
        n.y += (p0.z - p1.z) * (p0.x + p1.x);
        n.z += (p0.x - p1.x) * (p0.y + p1.y);
    }
    return n;
}

/// 相邻两面法线夹角（度，0..180）；参考实现取共享该 3D 边的前两个面。
double dihedralAngleDeg(const Mesh& mesh, const MeshTopology& surface, std::uint32_t g0, std::uint32_t g1)
{
    const std::uint32_t e = surface.findEdge(g0, g1);
    if (e == kInvalidIndex) {
        return 0.0;
    }
    const MeshEdge& edge = surface.edge(e);
    if (edge.faces.size() < 2 || edge.faces[0] >= mesh.faces.size() || edge.faces[1] >= mesh.faces.size()) {
        return 0.0;
    }
    const Vec3 n0 = newellNormal(mesh, edge.faces[0]);
    const Vec3 n1 = newellNormal(mesh, edge.faces[1]);
    const double l0 = std::sqrt(static_cast<double>(n0.x) * n0.x + static_cast<double>(n0.y) * n0.y
                                + static_cast<double>(n0.z) * n0.z);
    const double l1 = std::sqrt(static_cast<double>(n1.x) * n1.x + static_cast<double>(n1.y) * n1.y
                                + static_cast<double>(n1.z) * n1.z);
    if (l0 <= 1e-12 || l1 <= 1e-12) {
        return 0.0;
    }
    double dot = (static_cast<double>(n0.x) * n1.x + static_cast<double>(n0.y) * n1.y
                  + static_cast<double>(n0.z) * n1.z) / (l0 * l1);
    dot = std::max(-1.0, std::min(1.0, dot));
    return std::acos(dot) * 180.0 / kPi;
}

struct WeightedEdge {
    std::uint32_t to = 0;
    double weight = 0.0;
    std::uint64_t key = 0;
};

using GeoGraph = std::unordered_map<std::uint32_t, std::vector<WeightedEdge>>;

/// 多源 Dijkstra：从 startSet 出发到 targetSet 中任一非起点节点的最小代价路径，返回途经的 3D 边 key。
std::vector<std::uint64_t> dijkstraGeoPath(const GeoGraph& graph,
                                           const std::unordered_set<std::uint32_t>& startSet,
                                           const std::unordered_set<std::uint32_t>& targetSet)
{
    std::vector<std::uint64_t> path;
    if (graph.empty() || startSet.empty() || targetSet.empty()) {
        return path;
    }
    using HeapItem = std::pair<double, std::uint32_t>;
    std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> heap;
    std::unordered_map<std::uint32_t, double> dist;
    struct PrevLink {
        std::uint32_t from = kInvalidIndex;
        std::uint64_t key = 0;
    };
    std::unordered_map<std::uint32_t, PrevLink> prev;
    dist.reserve(graph.size() * 2);
    prev.reserve(graph.size());

    for (const std::uint32_t s : startSet) {
        if (graph.find(s) == graph.end()) {
            continue;
        }
        if (dist.emplace(s, 0.0).second) {
            heap.push({0.0, s});
        }
    }

    std::uint32_t endNode = kInvalidIndex;
    while (!heap.empty()) {
        const HeapItem top = heap.top();
        heap.pop();
        const double d = top.first;
        const std::uint32_t u = top.second;
        auto dit = dist.find(u);
        if (dit == dist.end() || d > dit->second) {
            continue;
        }
        if (targetSet.find(u) != targetSet.end() && startSet.find(u) == startSet.end()) {
            endNode = u;
            break;
        }
        auto git = graph.find(u);
        if (git == graph.end()) {
            continue;
        }
        for (const WeightedEdge& edge : git->second) {
            const double nd = d + edge.weight;
            auto nit = dist.find(edge.to);
            if (nit == dist.end() || nd < nit->second) {
                dist[edge.to] = nd;
                prev[edge.to] = PrevLink{u, edge.key};
                heap.push({nd, edge.to});
            }
        }
    }
    if (endNode == kInvalidIndex) {
        return path;
    }
    std::uint32_t cur = endNode;
    while (true) {
        auto pit = prev.find(cur);
        if (pit == prev.end()) {
            break;
        }
        path.push_back(pit->second.key);
        cur = pit->second.from;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

/// 壳的 UV 边界环：仅用属于该壳且只被 1 个 UV 面使用的 UV 边做 UV 顶点连通分量，再映射为 3D 顶点集合。
std::vector<std::vector<std::uint32_t>> findShellBoundaryLoops(const UvTopology& topo,
                                                               const std::vector<std::uint32_t>& uvToVert,
                                                               const std::vector<std::uint32_t>& shellFaces)
{
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> adj;
    for (const std::uint32_t f : shellFaces) {
        const std::uint32_t deg = topo.faceDegree(f);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t ue = topo.faceEdge(f, k);
            if (ue == kInvalidIndex || ue >= topo.edgeCount()) {
                continue;
            }
            const UvEdge& edge = topo.edge(ue);
            if (edge.faces.size() != 1) {
                continue;
            }
            adj[edge.a].push_back(edge.b);
            adj[edge.b].push_back(edge.a);
        }
    }
    std::vector<std::uint32_t> starts;
    starts.reserve(adj.size());
    for (const auto& kv : adj) {
        starts.push_back(kv.first);
    }
    std::sort(starts.begin(), starts.end());

    std::unordered_set<std::uint32_t> visited;
    visited.reserve(starts.size() * 2);
    std::vector<std::vector<std::uint32_t>> loops;
    for (const std::uint32_t start : starts) {
        if (visited.find(start) != visited.end()) {
            continue;
        }
        std::vector<std::uint32_t> queue;
        queue.push_back(start);
        visited.insert(start);
        std::unordered_set<std::uint32_t> compVerts;
        std::size_t head = 0;
        while (head < queue.size()) {
            const std::uint32_t cur = queue[head++];
            if (cur < uvToVert.size()) {
                const std::uint32_t gv = uvToVert[cur];
                if (gv != kInvalidIndex) {
                    compVerts.insert(gv);
                }
            }
            auto ait = adj.find(cur);
            if (ait == adj.end()) {
                continue;
            }
            for (const std::uint32_t nb : ait->second) {
                if (visited.insert(nb).second) {
                    queue.push_back(nb);
                }
            }
        }
        if (!compVerts.empty()) {
            std::vector<std::uint32_t> loop(compVerts.begin(), compVerts.end());
            std::sort(loop.begin(), loop.end());
            loops.push_back(std::move(loop));
        }
    }
    return loops;
}

/// 为 UV 壳构建内部 3D 边加权图（仅未切开的内部 UV 边；边权含锐边与隐蔽偏好）。
GeoGraph buildShellGeoGraph(const Mesh& mesh,
                            const MeshTopology& surface,
                            const UvTopology& topo,
                            const std::vector<std::uint32_t>& shellFaces,
                            const std::vector<std::uint32_t>& uvToVert,
                            const std::unordered_set<std::uint32_t>& shellVerts)
{
    GeoGraph graph;
    double cy = 0.0;
    double cz = 0.0;
    std::size_t vc = 0;
    for (const std::uint32_t g : shellVerts) {
        if (g >= mesh.positions.size()) {
            continue;
        }
        cy += static_cast<double>(mesh.positions[g].y);
        cz += static_cast<double>(mesh.positions[g].z);
        ++vc;
    }
    if (vc > 0) {
        cy /= static_cast<double>(vc);
        cz /= static_cast<double>(vc);
    }

    std::unordered_set<std::uint64_t> seenKeys;
    for (const std::uint32_t f : shellFaces) {
        const std::uint32_t deg = topo.faceDegree(f);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t ue = topo.faceEdge(f, k);
            if (ue == kInvalidIndex || ue >= topo.edgeCount()) {
                continue;
            }
            const UvEdge& edge = topo.edge(ue);
            if (edge.faces.size() < 2) {
                continue; // 已是 UV 边界，不再作为壳内开缝候选
            }
            const std::uint32_t g0 = edge.a < uvToVert.size() ? uvToVert[edge.a] : kInvalidIndex;
            const std::uint32_t g1 = edge.b < uvToVert.size() ? uvToVert[edge.b] : kInvalidIndex;
            if (g0 == kInvalidIndex || g1 == kInvalidIndex || g0 == g1
                || g0 >= mesh.positions.size() || g1 >= mesh.positions.size()) {
                continue;
            }
            const std::uint64_t key = makeGeoKey(g0, g1);
            if (!seenKeys.insert(key).second) {
                continue;
            }
            const Vec3& p0 = mesh.positions[g0];
            const Vec3& p1 = mesh.positions[g1];
            const double dx = static_cast<double>(p1.x) - p0.x;
            const double dy = static_cast<double>(p1.y) - p0.y;
            const double dz = static_cast<double>(p1.z) - p0.z;
            const double length = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));

            // 折角锐度偏好：折角越大，代价越低（下限 0.18）。
            const double angle = dihedralAngleDeg(mesh, surface, g0, g1);
            const double sharpFactor = std::max(0.18, 1.0 - angle / 115.0);

            // 隐蔽面偏好：偏向质心上方 (+Y) 与质心下方 (-Z)；与参考实现一致。
            const double midY = 0.5 * (static_cast<double>(p0.y) + p1.y);
            const double midZ = 0.5 * (static_cast<double>(p0.z) + p1.z);
            double hideFactor = 1.0;
            if (midY > cy) {
                hideFactor *= 0.88;
            }
            if (midZ < cz) {
                hideFactor *= 0.92;
            }
            const double weight = length * sharpFactor * hideFactor;
            graph[g0].push_back(WeightedEdge{g1, weight, key});
            graph[g1].push_back(WeightedEdge{g0, weight, key});
        }
    }
    return graph;
}

/// 封闭壳（0 边界环）：沿壳 3D 最长跨度轴取两极，求极点间最短加权路径。
std::vector<std::uint64_t> findClosedShellSeam(const Mesh& mesh, const GeoGraph& graph,
                                               const std::unordered_set<std::uint32_t>& shellVerts)
{
    std::vector<std::uint32_t> pts;
    pts.reserve(shellVerts.size());
    for (const std::uint32_t g : shellVerts) {
        if (g < mesh.positions.size() && graph.find(g) != graph.end()) {
            pts.push_back(g);
        }
    }
    if (pts.size() < 2) {
        return {};
    }
    auto axisValue = [&mesh](std::uint32_t g, int axis) -> double {
        const Vec3& p = mesh.positions[g];
        if (axis == 0) {
            return p.x;
        }
        if (axis == 1) {
            return p.y;
        }
        return p.z;
    };
    double bestSpan = -1.0;
    int mainAxis = 0;
    for (int axis = 0; axis < 3; ++axis) {
        double lo = std::numeric_limits<double>::infinity();
        double hi = -std::numeric_limits<double>::infinity();
        for (const std::uint32_t g : pts) {
            const double v = axisValue(g, axis);
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
        const double span = hi - lo;
        // 与参考实现的 spans.sort(reverse=True) 对齐：跨度相同时取较大的轴号。
        if (span > bestSpan || (span == bestSpan && axis > mainAxis)) {
            bestSpan = span;
            mainAxis = axis;
        }
    }
    std::sort(pts.begin(), pts.end(), [&](std::uint32_t a, std::uint32_t b) {
        const double ca = axisValue(a, mainAxis);
        const double cb = axisValue(b, mainAxis);
        if (ca != cb) {
            return ca < cb;
        }
        return a < b;
    });
    const std::uint32_t poleA = pts.front();
    const std::uint32_t poleB = pts.back();
    if (poleA == poleB) {
        return {};
    }
    const std::unordered_set<std::uint32_t> start{poleA};
    const std::unordered_set<std::uint32_t> target{poleB};
    return dijkstraGeoPath(graph, start, target);
}

/// 筒状 / 环状壳（>=2 边界环）：首环到其余环的最短加权路径。
std::vector<std::uint64_t> findTubularShellSeam(const GeoGraph& graph,
                                                const std::vector<std::vector<std::uint32_t>>& loops)
{
    if (loops.size() < 2 || graph.empty()) {
        return {};
    }
    const std::unordered_set<std::uint32_t> start(loops[0].begin(), loops[0].end());
    std::unordered_set<std::uint32_t> target;
    for (std::size_t i = 1; i < loops.size(); ++i) {
        target.insert(loops[i].begin(), loops[i].end());
    }
    return dijkstraGeoPath(graph, start, target);
}

} // namespace

SmartSeamOpenStats openClosedTubularShellSeams(Mesh& mesh, UvTopology& topo, SeamSet& seams, int maxPasses)
{
    SmartSeamOpenStats stats;
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.uvs.empty()) {
        stats.error = "empty mesh";
        return stats;
    }
    if (!seams.built()) {
        seams.build(mesh);
    }
    if (seams.surface().faceCount() != mesh.faces.size()) {
        stats.error = "seam topology out of sync";
        return stats;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    const int seamBefore = static_cast<int>(seams.seamCount());
    const int caps = maxPasses > 0 ? maxPasses : 4;
    const MeshTopology& surface = seams.surface();
    for (int pass = 0; pass < caps; ++pass) {
        // UV 顶点 → 3D 顶点（同一 UV 索引在其引用角上对应同一 3D 顶点）。
        std::vector<std::uint32_t> uvToVert(mesh.uvs.size(), kInvalidIndex);
        for (const Corner& c : mesh.corners) {
            if (c.uv < uvToVert.size() && c.vertex < mesh.positions.size()) {
                uvToVert[c.uv] = c.vertex;
            }
        }
        const std::size_t islandCount = topo.islandCount();
        if (islandCount == 0) {
            break;
        }
        std::vector<std::vector<std::uint32_t>> shellFaces(islandCount);
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const std::uint32_t isl = topo.faceIsland(f);
            if (isl < islandCount) {
                shellFaces[isl].push_back(f);
            }
        }

        std::unordered_set<std::uint64_t> passKeys;
        int closedFound = 0;
        int tubularFound = 0;
        for (std::size_t isl = 0; isl < islandCount; ++isl) {
            const std::vector<std::uint32_t>& faces = shellFaces[isl];
            if (faces.empty()) {
                continue;
            }
            std::unordered_set<std::uint32_t> shellVerts;
            for (const std::uint32_t f : faces) {
                if (f >= mesh.faces.size()) {
                    continue;
                }
                const Face& face = mesh.faces[f];
                if (face.cornerCount < 3 || face.firstCorner + face.cornerCount > mesh.corners.size()) {
                    continue;
                }
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const std::uint32_t v = mesh.corners[face.firstCorner + k].vertex;
                    if (v < mesh.positions.size()) {
                        shellVerts.insert(v);
                    }
                }
            }
            if (shellVerts.empty()) {
                continue;
            }
            const GeoGraph graph = buildShellGeoGraph(mesh, surface, topo, faces, uvToVert, shellVerts);
            if (graph.empty()) {
                continue;
            }
            const std::vector<std::vector<std::uint32_t>> loops = findShellBoundaryLoops(topo, uvToVert, faces);
            std::vector<std::uint64_t> path;
            if (loops.empty()) {
                path = findClosedShellSeam(mesh, graph, shellVerts);
                if (!path.empty()) {
                    ++closedFound;
                }
            } else if (loops.size() >= 2) {
                path = findTubularShellSeam(graph, loops);
                if (!path.empty()) {
                    ++tubularFound;
                }
            }
            for (const std::uint64_t key : path) {
                passKeys.insert(key);
            }
        }
        if (passKeys.empty()) {
            break;
        }
        // 把路径 3D 边映射回当前 UV 拓扑中的内部 UV 边（与参考 cut_geo_edges 一致）。
        std::vector<std::uint32_t> uvEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() < 2) {
                continue;
            }
            if (ue.a >= uvToVert.size() || ue.b >= uvToVert.size()) {
                continue;
            }
            const std::uint32_t g0 = uvToVert[ue.a];
            const std::uint32_t g1 = uvToVert[ue.b];
            if (g0 == kInvalidIndex || g1 == kInvalidIndex || g0 == g1) {
                continue;
            }
            if (passKeys.find(makeGeoKey(g0, g1)) != passKeys.end()) {
                uvEdges.push_back(e);
            }
        }
        if (uvEdges.empty()) {
            break;
        }
        const SplitResult sr = splitAlongUvEdges(mesh, topo, uvEdges, &seams);
        if (!sr.ok || sr.splitEdges == 0 || sr.newUvVertices == 0) {
            break;
        }
        stats.splitEdges += static_cast<int>(sr.splitEdges);
        stats.newUvVertices += static_cast<int>(sr.newUvVertices);
        stats.closedShells += closedFound;
        stats.tubularShells += tubularFound;
        ++stats.passes;
    }

    stats.seamEdgesAdded = static_cast<int>(seams.seamCount()) - seamBefore;
    if (stats.seamEdgesAdded < 0) {
        stats.seamEdgesAdded = 0;
    }
    stats.ok = stats.passes > 0;
    if (!stats.ok && stats.error.empty()) {
        stats.error = "no closed or tubular shell seam needed";
    }
    return stats;
}

} // namespace muv
