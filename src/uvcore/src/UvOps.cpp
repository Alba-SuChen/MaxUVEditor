#include "muv/UvOps.h"

#include "muv/MeshGuard.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>
#include <utility>

namespace muv {

namespace {

class DisjointSet {
public:
    explicit DisjointSet(std::size_t n = 0) { reset(n); }

    void reset(std::size_t n)
    {
        parent_.resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            parent_[i] = static_cast<std::uint32_t>(i);
        }
    }

    std::uint32_t find(std::uint32_t x)
    {
        std::uint32_t root = x;
        while (parent_[root] != root) {
            root = parent_[root];
        }
        while (parent_[x] != root) {
            const std::uint32_t next = parent_[x];
            parent_[x] = root;
            x = next;
        }
        return root;
    }

    void unite(std::uint32_t a, std::uint32_t b)
    {
        const std::uint32_t ra = find(a);
        const std::uint32_t rb = find(b);
        if (ra != rb) {
            // 小根作代表，保证确定性。
            if (ra < rb) {
                parent_[rb] = ra;
            } else {
                parent_[ra] = rb;
            }
        }
    }

private:
    std::vector<std::uint32_t> parent_;
};

bool finiteVec(const Vec2& p)
{
    return std::isfinite(p.u) && std::isfinite(p.v);
}

/// 在面 f 中查找与 UV 边 (uvA, uvB) 对应的两个角索引（cornerA 的 uv == uvA）。
bool findFaceCornersForUvEdge(const Mesh& mesh, std::uint32_t face, std::uint32_t uvA, std::uint32_t uvB,
                              std::uint32_t& cornerA, std::uint32_t& cornerB)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return false;
    }
    for (std::uint32_t k = 0; k < deg; ++k) {
        const std::uint32_t c0 = first + k;
        const std::uint32_t c1 = first + (k + 1) % deg;
        const std::uint32_t u0 = mesh.corners[c0].uv;
        const std::uint32_t u1 = mesh.corners[c1].uv;
        if (u0 == uvA && u1 == uvB) {
            cornerA = c0;
            cornerB = c1;
            return true;
        }
        if (u0 == uvB && u1 == uvA) {
            cornerA = c1;
            cornerB = c0;
            return true;
        }
    }
    return false;
}

/// 压缩删除未被任何角引用的 UV 顶点；返回删除数量。非法角引用置 0（仅在存在合法 UV 时）。
std::size_t compactUvs(Mesh& mesh)
{
    const std::size_t oldCount = mesh.uvs.size();
    if (oldCount == 0) {
        return 0;
    }
    std::vector<std::uint8_t> used(oldCount, 0);
    for (const Corner& c : mesh.corners) {
        if (c.uv < oldCount) {
            used[c.uv] = 1;
        }
    }
    std::vector<std::uint32_t> remap(oldCount, kInvalidIndex);
    std::vector<Vec2> newUvs;
    newUvs.reserve(oldCount);
    for (std::size_t i = 0; i < oldCount; ++i) {
        if (used[i]) {
            remap[i] = static_cast<std::uint32_t>(newUvs.size());
            newUvs.push_back(mesh.uvs[i]);
        }
    }
    for (Corner& c : mesh.corners) {
        if (c.uv < oldCount && remap[c.uv] != kInvalidIndex) {
            c.uv = remap[c.uv];
        } else {
            c.uv = 0; // 非法 / 无引用角落回 0（防御性）
        }
    }
    const std::size_t removed = oldCount - newUvs.size();
    mesh.uvs.swap(newUvs);
    return removed;
}

/// 收集若干面涉及的全部 3D 边（按面边表），去重后供 seams.syncFromUv 使用。
std::vector<std::uint32_t> collect3dEdges(const SeamSet& seams, const std::vector<std::uint32_t>& faces)
{
    std::vector<std::uint32_t> edges;
    if (!seams.built()) {
        return edges;
    }
    const MeshTopology& st = seams.surface();
    for (const std::uint32_t f : faces) {
        const std::vector<std::uint32_t> fe = st.faceEdges(f);
        edges.insert(edges.end(), fe.begin(), fe.end());
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    return edges;
}

double wrapAngle(double a)
{
    while (a > 3.14159265358979323846) {
        a -= 2.0 * 3.14159265358979323846;
    }
    while (a < -3.14159265358979323846) {
        a += 2.0 * 3.14159265358979323846;
    }
    return a;
}

} // namespace

// ---------------------------------------------------------------------------
// Split
// ---------------------------------------------------------------------------

SplitResult splitAlongUvEdges(Mesh& mesh, UvTopology& topo, const std::vector<std::uint32_t>& uvEdges,
                              SeamSet* seams)
{
    SplitResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    // 有效切割边：内部 UV 边（≥2 面共享）且去重。
    std::vector<std::uint8_t> isCut(topo.edgeCount(), 0);
    std::vector<std::uint32_t> cutEdges;
    for (const std::uint32_t e : uvEdges) {
        if (e < topo.edgeCount() && !isCut[e] && topo.edge(e).faces.size() >= 2) {
            isCut[e] = 1;
            cutEdges.push_back(e);
        }
    }
    if (cutEdges.empty()) {
        return res;
    }

    // 切割前的 3D 端点对（用于给对应 3D 边打 seam）。
    std::vector<std::pair<std::uint32_t, std::uint32_t>> seamVertexPairs;
    const bool markSeams = seams != nullptr && seams->built();
    if (markSeams) {
        for (const std::uint32_t e : cutEdges) {
            const UvEdge& ue = topo.edge(e);
            for (const std::uint32_t f : ue.faces) {
                std::uint32_t cornerA = 0;
                std::uint32_t cornerB = 0;
                if (findFaceCornersForUvEdge(mesh, f, ue.a, ue.b, cornerA, cornerB)) {
                    seamVertexPairs.emplace_back(mesh.corners[cornerA].vertex, mesh.corners[cornerB].vertex);
                    break;
                }
            }
        }
    }

    // 1) 以“角”为元素建并查集：通过非切割 UV 边相邻的面在端点处共享同一 UV 顶点（合并角）。
    DisjointSet dsu(mesh.corners.size());
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        if (isCut[e]) {
            continue;
        }
        const UvEdge& ue = topo.edge(e);
        if (ue.faces.size() < 2) {
            continue;
        }
        std::uint32_t refA = kInvalidIndex;
        std::uint32_t refB = kInvalidIndex;
        for (const std::uint32_t f : ue.faces) {
            std::uint32_t cornerA = 0;
            std::uint32_t cornerB = 0;
            if (!findFaceCornersForUvEdge(mesh, f, ue.a, ue.b, cornerA, cornerB)) {
                continue;
            }
            if (refA == kInvalidIndex) {
                refA = cornerA;
                refB = cornerB;
            } else {
                dsu.unite(refA, cornerA);
                dsu.unite(refB, cornerB);
            }
        }
    }

    // 2) 按 (UV 索引, 并查集根) 把角分组；一个 UV 顶点若分成多组 → 保留一组原索引，其余组复制新索引。
    struct Group {
        std::uint32_t uv = 0;
        std::uint32_t newIndex = 0;
    };
    std::unordered_map<std::uint64_t, std::uint32_t> groupMap;
    groupMap.reserve(mesh.corners.size());
    std::vector<Group> groups;
    std::vector<std::vector<std::uint32_t>> groupsByUv(mesh.uvs.size());
    std::vector<std::uint32_t> cornerGroup(mesh.corners.size(), kInvalidIndex);

    for (std::uint32_t c = 0; c < mesh.corners.size(); ++c) {
        const std::uint32_t uv = mesh.corners[c].uv;
        if (uv >= mesh.uvs.size()) {
            continue;
        }
        const std::uint32_t root = dsu.find(c);
        const std::uint64_t key = (static_cast<std::uint64_t>(uv) << 32) | static_cast<std::uint64_t>(root);
        auto it = groupMap.find(key);
        std::uint32_t g = kInvalidIndex;
        if (it == groupMap.end()) {
            g = static_cast<std::uint32_t>(groups.size());
            Group group;
            group.uv = uv;
            group.newIndex = uv;
            groups.push_back(group);
            groupMap.emplace(key, g);
            groupsByUv[uv].push_back(g);
        } else {
            g = it->second;
        }
        cornerGroup[c] = g;
    }

    std::size_t newUvVertices = 0;
    const std::size_t oldUvCount = mesh.uvs.size();
    for (std::size_t uv = 0; uv < oldUvCount; ++uv) {
        const std::vector<std::uint32_t>& list = groupsByUv[uv];
        if (list.size() <= 1) {
            continue;
        }
        // 第一组保留原 UV 索引，其余组各追加一个新的 UV 顶点（坐标与原顶点相同）。
        for (std::size_t i = 1; i < list.size(); ++i) {
            Group& group = groups[list[i]];
            group.newIndex = static_cast<std::uint32_t>(mesh.uvs.size());
            mesh.uvs.push_back(mesh.uvs[uv]);
            ++newUvVertices;
        }
    }

    // 3) 写回角引用，统计受影响面。
    struct ChangedCorner {
        bool changed = false;
    };
    std::vector<std::uint8_t> cornerChanged(mesh.corners.size(), 0);
    for (std::uint32_t c = 0; c < mesh.corners.size(); ++c) {
        if (cornerGroup[c] == kInvalidIndex) {
            continue;
        }
        const std::uint32_t newIndex = groups[cornerGroup[c]].newIndex;
        if (mesh.corners[c].uv != newIndex) {
            mesh.corners[c].uv = newIndex;
            cornerChanged[c] = 1;
        }
    }
    std::vector<std::uint8_t> faceChanged(mesh.faces.size(), 0);
    std::size_t affectedFaces = 0;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            if (cornerChanged[first + k]) {
                faceChanged[f] = 1;
                ++affectedFaces;
                break;
            }
        }
    }

    if (newUvVertices == 0) {
        // 未产生分裂（如单条内部边，端点仍经其他面连通）：不做任何改动，也不标 seam。
        res.splitEdges = 0;
        res.newUvVertices = 0;
        res.affectedFaces = 0;
        return res;
    }

    // 4) 标记 seam：只对确实产生 UV 断开的 3D 边置 seam（syncFromUv 按当前角引用判定）。
    if (markSeams) {
        std::vector<std::uint32_t> cut3dEdges;
        for (const auto& vp : seamVertexPairs) {
            const std::uint32_t e3 = seams->findEdge(vp.first, vp.second);
            if (e3 != kInvalidIndex) {
                cut3dEdges.push_back(e3);
            }
        }
        if (!cut3dEdges.empty()) {
            seams->syncFromUv(mesh, cut3dEdges);
        }
    }

    // 5) 重建 UV 拓扑。
    topo.build(mesh);

    res.ok = newUvVertices > 0;
    res.splitEdges = cutEdges.size();
    res.newUvVertices = newUvVertices;
    res.affectedFaces = affectedFaces;
    return res;
}

std::vector<std::uint32_t> collectFaceSelectionBoundaryUvEdges(const Mesh& mesh,
                                                               const UvTopology& topo,
                                                               const std::vector<std::uint8_t>& selectedFaces)
{
    std::vector<std::uint32_t> out;
    if (!topo.built() || mesh.faces.empty() || selectedFaces.size() != mesh.faces.size()) {
        return out;
    }
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        const UvEdge& ue = topo.edge(e);
        if (ue.faces.size() < 2) {
            continue;
        }
        bool hasIn = false;
        bool hasOut = false;
        for (const std::uint32_t f : ue.faces) {
            if (f >= selectedFaces.size()) {
                continue;
            }
            if (selectedFaces[f]) {
                hasIn = true;
            } else {
                hasOut = true;
            }
        }
        if (hasIn && hasOut) {
            out.push_back(e);
        }
    }
    return out;
}

SplitResult splitAlongSelectedFaceBoundary(Mesh& mesh,
                                           UvTopology& topo,
                                           const std::vector<std::uint8_t>& selectedFaces,
                                           SeamSet* seams)
{
    SplitResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }
    const std::vector<std::uint32_t> cuts = collectFaceSelectionBoundaryUvEdges(mesh, topo, selectedFaces);
    if (cuts.empty()) {
        return res;
    }
    return splitAlongUvEdges(mesh, topo, cuts, seams);
}

// ---------------------------------------------------------------------------
// Weld
// ---------------------------------------------------------------------------

WeldResult weldUvVertices(Mesh& mesh, UvTopology& topo, const std::vector<std::uint32_t>& uvIndices,
                          float tolerance, SeamSet* seams)
{
    WeldResult res;
    if (mesh.uvs.empty() || mesh.corners.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    // 候选去重（剔除非法 / 非有限坐标）。
    std::vector<std::uint8_t> isCand(mesh.uvs.size(), 0);
    std::vector<std::uint32_t> list;
    for (const std::uint32_t uv : uvIndices) {
        if (uv < mesh.uvs.size() && !isCand[uv] && finiteVec(mesh.uvs[uv])) {
            isCand[uv] = 1;
            list.push_back(uv);
        }
    }
    if (list.size() < 2) {
        return res;
    }

    const std::size_t n = list.size();
    DisjointSet dsu(n);
    const double tol = tolerance > 0.0f ? static_cast<double>(tolerance) : 0.0;
    if (tol <= 0.0) {
        // 精确坐标合并：按 float 位模式哈希。
        std::unordered_map<std::uint64_t, std::uint32_t> seen;
        seen.reserve(n * 2);
        for (std::uint32_t i = 0; i < n; ++i) {
            const Vec2& p = mesh.uvs[list[i]];
            std::uint32_t bu = 0;
            std::uint32_t bv = 0;
            std::memcpy(&bu, &p.u, sizeof(float));
            std::memcpy(&bv, &p.v, sizeof(float));
            const std::uint64_t key = (static_cast<std::uint64_t>(bu) << 32) | static_cast<std::uint64_t>(bv);
            auto it = seen.find(key);
            if (it == seen.end()) {
                seen.emplace(key, i);
            } else {
                dsu.unite(it->second, i);
            }
        }
    } else {
        // 空间哈希：格边长 = tolerance，仅检查 3×3 邻格。
        const auto cellKey = [](long long cx, long long cy) -> std::uint64_t {
            return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(static_cast<std::int32_t>(cx))) << 32) |
                   static_cast<std::uint64_t>(static_cast<std::uint32_t>(static_cast<std::int32_t>(cy)));
        };
        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> grid;
        grid.reserve(n * 2);
        const double tol2 = tol * tol;
        for (std::uint32_t i = 0; i < n; ++i) {
            const Vec2& p = mesh.uvs[list[i]];
            const long long cx = static_cast<long long>(std::floor(static_cast<double>(p.u) / tol));
            const long long cy = static_cast<long long>(std::floor(static_cast<double>(p.v) / tol));
            for (long long dx = -1; dx <= 1; ++dx) {
                for (long long dy = -1; dy <= 1; ++dy) {
                    auto it = grid.find(cellKey(cx + dx, cy + dy));
                    if (it == grid.end()) {
                        continue;
                    }
                    for (const std::uint32_t j : it->second) {
                        const Vec2& q = mesh.uvs[list[j]];
                        const double du = static_cast<double>(p.u) - static_cast<double>(q.u);
                        const double dv = static_cast<double>(p.v) - static_cast<double>(q.v);
                        if (du * du + dv * dv <= tol2) {
                            dsu.unite(i, j);
                        }
                    }
                }
            }
            grid[cellKey(cx, cy)].push_back(i);
        }
    }

    // 每组代表 = 组内最小 UV 索引（保持代表原坐标）。
    std::vector<std::uint32_t> rootRep(n, kInvalidIndex);
    for (std::uint32_t i = 0; i < n; ++i) {
        const std::uint32_t r = dsu.find(i);
        const std::uint32_t uv = list[i];
        if (rootRep[r] == kInvalidIndex || uv < rootRep[r]) {
            rootRep[r] = uv;
        }
    }
    std::vector<std::uint32_t> remap(mesh.uvs.size());
    for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
        remap[i] = i;
    }
    std::size_t welded = 0;
    for (std::uint32_t i = 0; i < n; ++i) {
        const std::uint32_t rep = rootRep[dsu.find(i)];
        if (list[i] != rep) {
            remap[list[i]] = rep;
            ++welded;
        }
    }
    if (welded == 0) {
        return res;
    }

    // 应用合并并统计受影响面。
    std::vector<std::uint8_t> cornerChanged(mesh.corners.size(), 0);
    for (std::uint32_t c = 0; c < mesh.corners.size(); ++c) {
        const std::uint32_t uv = mesh.corners[c].uv;
        if (uv < remap.size() && remap[uv] != uv) {
            mesh.corners[c].uv = remap[uv];
            cornerChanged[c] = 1;
        }
    }
    std::vector<std::uint8_t> faceChanged(mesh.faces.size(), 0);
    std::vector<std::uint32_t> changedFaces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            if (cornerChanged[first + k]) {
                faceChanged[f] = 1;
                changedFaces.push_back(f);
                break;
            }
        }
    }

    // 先收集 3D 边（拓扑与 UV 改动无关），压缩后再同步 seam。
    std::vector<std::uint32_t> affected3dEdges;
    if (seams != nullptr && seams->built()) {
        affected3dEdges = collect3dEdges(*seams, changedFaces);
    }

    const std::size_t removed = compactUvs(mesh);
    topo.build(mesh);
    if (seams != nullptr && seams->built() && !affected3dEdges.empty()) {
        seams->syncFromUv(mesh, affected3dEdges);
    }

    res.ok = true;
    res.weldedVertices = welded;
    res.removedVertices = removed;
    res.affectedFaces = changedFaces.size();
    return res;
}

// ---------------------------------------------------------------------------
// Topological Sew (3D-vertex pairing with tolerance weld fallback)
// ---------------------------------------------------------------------------

SewResult sewUv(Mesh& mesh, UvTopology& topo, const std::vector<std::uint32_t>& selectedEdges,
                const std::vector<std::uint32_t>& selectedVertices, float fallbackTolerance, SeamSet* seams)
{
    SewResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty()) {
        return res;
    }
    if (selectedEdges.empty() && selectedVertices.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    const std::size_t nUvs = mesh.uvs.size();
    DisjointSet dsu(nUvs);
    bool anyUnited = false;
    const auto tryUnite = [&](std::uint32_t u0, std::uint32_t u1) {
        if (u0 >= nUvs || u1 >= nUvs || u0 == u1) {
            return;
        }
        if (!finiteVec(mesh.uvs[u0]) || !finiteVec(mesh.uvs[u1])) {
            return;
        }
        if (dsu.find(u0) != dsu.find(u1)) {
            dsu.unite(u0, u1);
            anyUnited = true;
        }
    };

    if (!selectedEdges.empty()) {
        MeshTopology surface;
        surface.build(mesh);
        if (surface.built() && surface.edgeCount() > 0) {
            std::vector<std::uint8_t> seenUvEdge(topo.edgeCount(), 0);
            for (const std::uint32_t e : selectedEdges) {
                if (e >= topo.edgeCount() || seenUvEdge[e]) {
                    continue;
                }
                seenUvEdge[e] = 1;
                const UvEdge& ue = topo.edge(e);
                if (ue.faces.size() != 1) {
                    continue; // 已焊接的内部 UV 边或非流形 UV 边
                }
                const std::uint32_t faceF = ue.faces[0];
                std::uint32_t corner0 = 0;
                std::uint32_t corner1 = 0;
                if (!findFaceCornersForUvEdge(mesh, faceF, ue.a, ue.b, corner0, corner1)) {
                    continue;
                }
                const std::uint32_t v0 = mesh.corners[corner0].vertex;
                const std::uint32_t v1 = mesh.corners[corner1].vertex;
                if (v0 >= mesh.positions.size() || v1 >= mesh.positions.size() || v0 == v1) {
                    continue;
                }
                const std::uint32_t e3 = surface.findEdge(v0, v1);
                if (e3 == kInvalidIndex) {
                    continue;
                }
                const MeshEdge& me = surface.edge(e3);
                for (const std::uint32_t faceG : me.faces) {
                    if (faceG == faceF) {
                        continue;
                    }
                    std::uint32_t uvG0 = kInvalidIndex;
                    std::uint32_t uvG1 = kInvalidIndex;
                    if (!faceEdgeUvPair(mesh, faceG, v0, v1, uvG0, uvG1)) {
                        continue;
                    }
                    tryUnite(ue.a, uvG0);
                    tryUnite(ue.b, uvG1);
                }
            }
        }
    } else if (!selectedVertices.empty() && !mesh.positions.empty()) {
        std::vector<std::uint8_t> isSel(nUvs, 0);
        for (const std::uint32_t uv : selectedVertices) {
            if (uv < nUvs && finiteVec(mesh.uvs[uv])) {
                isSel[uv] = 1;
            }
        }
        // 建立「3D 顶点索引 -> 引用该 3D 顶点的所有合法 UV 顶点索引（去重）」映射。
        std::vector<std::vector<std::uint32_t>> posToUvs(mesh.positions.size());
        for (const Corner& c : mesh.corners) {
            if (c.vertex >= mesh.positions.size() || c.uv >= nUvs || !finiteVec(mesh.uvs[c.uv])) {
                continue;
            }
            auto& vec = posToUvs[c.vertex];
            if (std::find(vec.begin(), vec.end(), c.uv) == vec.end()) {
                vec.push_back(c.uv);
            }
        }
        // 第一轮：优先合并两端均被选中的 3D 共享 UV 顶点对（避免选区整壳误焊外边界）。
        for (const auto& uvs : posToUvs) {
            if (uvs.size() < 2) {
                continue;
            }
            std::uint32_t firstSel = kInvalidIndex;
            for (const std::uint32_t u : uvs) {
                if (!isSel[u]) {
                    continue;
                }
                if (firstSel == kInvalidIndex) {
                    firstSel = u;
                } else {
                    tryUnite(firstSel, u);
                }
            }
        }
        // 第二轮：若仅选中单侧 UV 顶点（如点模式单点选在接缝一侧），自动匹配共享同一 3D 顶点的对侧 UV 顶点。
        if (!anyUnited) {
            for (const auto& uvs : posToUvs) {
                if (uvs.size() < 2) {
                    continue;
                }
                bool hasSel = false;
                for (const std::uint32_t u : uvs) {
                    if (isSel[u]) {
                        hasSel = true;
                        break;
                    }
                }
                if (!hasSel) {
                    continue;
                }
                const std::uint32_t anchor = uvs[0];
                for (std::size_t k = 1; k < uvs.size(); ++k) {
                    tryUnite(anchor, uvs[k]);
                }
            }
        }
    }

    if (anyUnited) {
        // 按组计算中点并合并到组内最小 UV 索引。
        struct GroupAccum {
            std::uint32_t rep = kInvalidIndex;
            double sumU = 0.0;
            double sumV = 0.0;
            std::size_t count = 0;
        };
        std::vector<GroupAccum> groups(nUvs);
        for (std::uint32_t u = 0; u < nUvs; ++u) {
            const std::uint32_t r = dsu.find(u);
            auto& g = groups[r];
            if (g.rep == kInvalidIndex || u < g.rep) {
                g.rep = u;
            }
            g.sumU += static_cast<double>(mesh.uvs[u].u);
            g.sumV += static_cast<double>(mesh.uvs[u].v);
            ++g.count;
        }

        std::vector<std::uint32_t> remap(nUvs);
        for (std::uint32_t u = 0; u < nUvs; ++u) {
            remap[u] = u;
        }
        std::size_t welded = 0;
        for (std::uint32_t u = 0; u < nUvs; ++u) {
            const std::uint32_t r = dsu.find(u);
            const GroupAccum& g = groups[r];
            if (g.count < 2) {
                continue;
            }
            if (u == g.rep) {
                mesh.uvs[g.rep] = Vec2{static_cast<float>(g.sumU / static_cast<double>(g.count)),
                                       static_cast<float>(g.sumV / static_cast<double>(g.count))};
            } else {
                remap[u] = g.rep;
                ++welded;
            }
        }

        if (welded > 0) {
            std::vector<std::uint8_t> cornerChanged(mesh.corners.size(), 0);
            for (std::uint32_t c = 0; c < mesh.corners.size(); ++c) {
                const std::uint32_t uv = mesh.corners[c].uv;
                if (uv < remap.size() && remap[uv] != uv) {
                    mesh.corners[c].uv = remap[uv];
                    cornerChanged[c] = 1;
                }
            }
            std::vector<std::uint32_t> changedFaces;
            for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCornerRange(mesh, f, first, deg)) {
                    continue;
                }
                for (std::uint32_t k = 0; k < deg; ++k) {
                    if (cornerChanged[first + k]) {
                        changedFaces.push_back(f);
                        break;
                    }
                }
            }

            std::vector<std::uint32_t> affected3dEdges;
            std::size_t seamsBefore = 0;
            if (seams != nullptr && seams->built()) {
                affected3dEdges = collect3dEdges(*seams, changedFaces);
                for (const std::uint32_t e3 : affected3dEdges) {
                    if (seams->isSeam(e3)) {
                        ++seamsBefore;
                    }
                }
            }

            const std::size_t removed = compactUvs(mesh);
            topo.build(mesh);
            std::size_t clearedSeams = 0;
            if (seams != nullptr && seams->built() && !affected3dEdges.empty()) {
                seams->syncFromUv(mesh, affected3dEdges);
                std::size_t seamsAfter = 0;
                for (const std::uint32_t e3 : affected3dEdges) {
                    if (seams->isSeam(e3)) {
                        ++seamsAfter;
                    }
                }
                if (seamsBefore > seamsAfter) {
                    clearedSeams = seamsBefore - seamsAfter;
                }
            }

            res.ok = true;
            res.usedFallbackWeld = false;
            res.weldedVertices = welded;
            res.removedVertices = removed;
            res.affectedFaces = changedFaces.size();
            res.clearedSeams = clearedSeams;
            return res;
        }
    }

    // 无 3D 共享顶点配对可缝合：回退使用容差焊接。
    if (fallbackTolerance > 0.0f) {
        std::vector<std::uint32_t> fallbackVerts = selectedVertices;
        if (fallbackVerts.empty()) {
            for (const std::uint32_t e : selectedEdges) {
                if (e < topo.edgeCount()) {
                    fallbackVerts.push_back(topo.edge(e).a);
                    fallbackVerts.push_back(topo.edge(e).b);
                }
            }
        }
        if (fallbackVerts.size() >= 2) {
            const std::size_t seamsBefore = (seams != nullptr && seams->built()) ? seams->seamCount() : 0;
            const WeldResult wr = weldUvVertices(mesh, topo, fallbackVerts, fallbackTolerance, seams);
            if (wr.ok) {
                res.ok = true;
                res.usedFallbackWeld = true;
                res.weldedVertices = wr.weldedVertices;
                res.removedVertices = wr.removedVertices;
                res.affectedFaces = wr.affectedFaces;
                if (seams != nullptr && seams->built()) {
                    const std::size_t seamsAfter = seams->seamCount();
                    if (seamsBefore > seamsAfter) {
                        res.clearedSeams = seamsBefore - seamsAfter;
                    }
                }
                return res;
            }
        }
    }

    return res;
}

// ---------------------------------------------------------------------------
// Move & Stitch
// ---------------------------------------------------------------------------

StitchResult moveAndStitchUv(Mesh& mesh, UvTopology& topo, std::uint32_t sourceEdge, std::uint32_t targetEdge,
                             SeamSet* seams)
{
    StitchResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }
    if (sourceEdge >= topo.edgeCount() || targetEdge >= topo.edgeCount() || sourceEdge == targetEdge) {
        return res;
    }
    const UvEdge& se = topo.edge(sourceEdge);
    const UvEdge& te = topo.edge(targetEdge);
    // 必须都是 UV 边界边（仅一侧有面）。
    if (se.faces.size() != 1 || te.faces.size() != 1) {
        return res;
    }
    const std::uint32_t srcFace = se.faces[0];
    const std::uint32_t tgtFace = te.faces[0];
    const std::uint32_t srcIsland = topo.faceIsland(srcFace);
    const std::uint32_t tgtIsland = topo.faceIsland(tgtFace);
    if (srcIsland == kInvalidIndex || tgtIsland == kInvalidIndex) {
        return res;
    }
    res.sourceIsland = srcIsland;
    res.targetIsland = tgtIsland;

    const std::uint32_t s0 = se.a;
    const std::uint32_t s1 = se.b;
    const std::uint32_t t0 = te.a;
    const std::uint32_t t1 = te.b;
    if ((s0 == t0 && s1 == t1) || (s0 == t1 && s1 == t0)) {
        return res; // 已经缝合在同一 UV 边上
    }

    const Vec2 p0 = mesh.uvs[s0];
    const Vec2 p1 = mesh.uvs[s1];
    const Vec2 q0 = mesh.uvs[t0];
    const Vec2 q1 = mesh.uvs[t1];
    if (!finiteVec(p0) || !finiteVec(p1) || !finiteVec(q0) || !finiteVec(q1)) {
        return res;
    }
    const double dsU = static_cast<double>(p1.u) - p0.u;
    const double dsV = static_cast<double>(p1.v) - p0.v;
    const double lenS = std::sqrt(dsU * dsU + dsV * dsV);
    const double dtU = static_cast<double>(q1.u) - q0.u;
    const double dtV = static_cast<double>(q1.v) - q0.v;
    const double lenT = std::sqrt(dtU * dtU + dtV * dtV);
    if (lenS <= 1e-9 || lenT <= 1e-9) {
        return res;
    }

    // 若源边与目标边共享同一条 3D 边，严格按 3D 顶点 ID 一一对应焊接，避免两壳反向摆放时交叉错焊成「假缝」；
    // 仅在显式双边模式（非同源 3D 边）下回退到最小旋转角 / 已相等端点配对。
    bool has3dEdgeMatch = false;
    bool matchUseA = true;
    {
        std::uint32_t sc0 = 0;
        std::uint32_t sc1 = 0;
        std::uint32_t tc0 = 0;
        std::uint32_t tc1 = 0;
        if (findFaceCornersForUvEdge(mesh, srcFace, s0, s1, sc0, sc1) &&
            findFaceCornersForUvEdge(mesh, tgtFace, t0, t1, tc0, tc1)) {
            const std::uint32_t sv0 = mesh.corners[sc0].vertex;
            const std::uint32_t sv1 = mesh.corners[sc1].vertex;
            const std::uint32_t tv0 = mesh.corners[tc0].vertex;
            const std::uint32_t tv1 = mesh.corners[tc1].vertex;
            if (sv0 != sv1 && tv0 != tv1) {
                if (sv0 == tv0 && sv1 == tv1) {
                    has3dEdgeMatch = true;
                    matchUseA = true;
                } else if (sv0 == tv1 && sv1 == tv0) {
                    has3dEdgeMatch = true;
                    matchUseA = false;
                }
            }
        }
    }

    const bool sameIsland = srcIsland == tgtIsland;
    std::uint32_t mapS0 = kInvalidIndex;
    std::uint32_t mapS1 = kInvalidIndex;
    std::vector<std::uint32_t> touchedFaces;
    touchedFaces.push_back(srcFace);
    touchedFaces.push_back(tgtFace);

    if (!sameIsland) {
        // 两种端点对应：A(s0→t0, s1→t1)、B(s0→t1, s1→t0)。
        // 同源 3D 边优先严格按 3D 顶点 ID 配对；非同源显式双边模式回退到旋转角绝对值较小者。
        const double angS = std::atan2(dsV, dsU);
        const double thA = wrapAngle(std::atan2(dtV, dtU) - angS);
        const double thB = wrapAngle(std::atan2(-dtV, -dtU) - angS);
        const bool useA = has3dEdgeMatch ? matchUseA : (std::fabs(thA) <= std::fabs(thB));
        const double th = useA ? thA : thB;
        const Vec2 qa = useA ? q0 : q1;
        const Vec2 qb = useA ? q1 : q0;
        mapS0 = useA ? t0 : t1;
        mapS1 = useA ? t1 : t0;

        // 按目标边长比例等比缩放源孤岛，使缝合后两个岛的像素密度（Texel Density）一致。
        const double scale = std::max(0.01, std::min(100.0, lenT / lenS));
        const double c = std::cos(th);
        const double s = std::sin(th);
        const double rx = scale * (c * static_cast<double>(p0.u) - s * static_cast<double>(p0.v));
        const double ry = scale * (s * static_cast<double>(p0.u) + c * static_cast<double>(p0.v));
        const double tx = static_cast<double>(qa.u) - rx;
        const double ty = static_cast<double>(qa.v) - ry;

        // 源孤岛全部 UV 顶点做 2D 相似变换（旋转 + 正等比缩放 + 平移，不引入镜像翻转）。
        const std::vector<std::uint32_t> faces = topo.islandFaces(srcFace);
        std::vector<std::uint8_t> inIsland(mesh.uvs.size(), 0);
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < inIsland.size() && !inIsland[uv]) {
                    inIsland[uv] = 1;
                    const Vec2 old = mesh.uvs[uv];
                    mesh.uvs[uv].u = static_cast<float>(scale * (c * old.u - s * old.v) + tx);
                    mesh.uvs[uv].v = static_cast<float>(scale * (s * old.u + c * old.v) + ty);
                }
            }
        }
        // 端点精确对齐到目标边（消去浮点误差）。
        mesh.uvs[s0] = qa;
        mesh.uvs[s1] = qb;

        res.rigidMoved = true;
        res.angleRadians = static_cast<float>(th);
        res.scaleFactor = static_cast<float>(scale);
        res.offset = Vec2{static_cast<float>(tx), static_cast<float>(ty)};
    } else {
        // 同一 UV 孤岛（先前焊缝已连通）：不移动，只焊合本边端点；
        // 同源 3D 边优先按 3D 顶点 ID 配对，否则选择“已相等端点较多”的对应方向。
        const int scoreA = (s0 == t0 ? 1 : 0) + (s1 == t1 ? 1 : 0);
        const int scoreB = (s0 == t1 ? 1 : 0) + (s1 == t0 ? 1 : 0);
        const bool useA = has3dEdgeMatch ? matchUseA : (scoreA >= scoreB);
        mapS0 = useA ? t0 : t1;
        mapS1 = useA ? t1 : t0;
        // 同孤岛只允许焊合“已经对齐”的端点（先前焊缝使两端坐标重合）；不拉坏未对齐的孤岛。
        const auto aligned = [&](std::uint32_t src, std::uint32_t dst) -> bool {
            if (src == dst) {
                return true;
            }
            const Vec2 a = mesh.uvs[src];
            const Vec2 b = mesh.uvs[dst];
            const double dx = static_cast<double>(a.u) - b.u;
            const double dy = static_cast<double>(a.v) - b.v;
            return dx * dx + dy * dy <= 1e-6; // 1e-3 距离容差
        };
        if (!aligned(s0, mapS0) || !aligned(s1, mapS1)) {
            return res;
        }
    }

    // 焊接两端点：角引用 s0 / s1 → 目标端点索引。
    std::vector<std::uint8_t> cornerChanged(mesh.corners.size(), 0);
    std::size_t weldedCorners = 0;
    for (std::uint32_t c = 0; c < mesh.corners.size(); ++c) {
        const std::uint32_t uv = mesh.corners[c].uv;
        std::uint32_t target = uv;
        if (uv == s0) {
            target = mapS0;
        } else if (uv == s1) {
            target = mapS1;
        }
        if (target != uv && target != kInvalidIndex) {
            mesh.corners[c].uv = target;
            cornerChanged[c] = 1;
            ++weldedCorners;
        }
    }
    const std::size_t weldedSources = ((mapS0 != kInvalidIndex && mapS0 != s0) ? 1 : 0) +
                                      ((mapS1 != kInvalidIndex && mapS1 != s1) ? 1 : 0);
    if (weldedCorners == 0 && !res.rigidMoved) {
        return res;
    }
    // 所有发生角引用变化的面（含源/目标面）都纳入 seam 同步。
    std::vector<std::uint8_t> faceMark(mesh.faces.size(), 0);
    for (const std::uint32_t f : touchedFaces) {
        if (f < faceMark.size()) {
            faceMark[f] = 1;
        }
    }
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (faceMark[f]) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            if (cornerChanged[first + k]) {
                faceMark[f] = 1;
                break;
            }
        }
    }
    std::vector<std::uint32_t> changedFaces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (faceMark[f]) {
            changedFaces.push_back(f);
        }
    }
    std::vector<std::uint32_t> affected3dEdges;
    if (seams != nullptr && seams->built()) {
        affected3dEdges = collect3dEdges(*seams, changedFaces);
    }

    // 统计源孤岛被移动的 UV 顶点数（不同孤岛时）。
    if (res.rigidMoved) {
        std::vector<std::uint8_t> seen(mesh.uvs.size(), 0);
        std::size_t moved = 0;
        for (const std::uint32_t f : topo.islandFaces(srcFace)) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < seen.size() && !seen[uv]) {
                    seen[uv] = 1;
                    ++moved;
                }
            }
        }
        res.movedUvs = moved;
    }

    compactUvs(mesh);
    topo.build(mesh);
    if (seams != nullptr && seams->built() && !affected3dEdges.empty()) {
        seams->syncFromUv(mesh, affected3dEdges);
    }

    res.ok = true;
    res.weldedVertices = weldedSources;
    res.stitchedEdges = 1;
    return res;
}

// ---------------------------------------------------------------------------
// Multi-Stitch（批量移动并缝合）
// ---------------------------------------------------------------------------

namespace {

/// 一条有效缝合边对：3D 边 (v0, v1) 恰有 2 个相邻面，两侧 UV 边处于断开处。
struct MultiStitchPair {
    std::uint32_t v0 = kInvalidIndex;   ///< 3D 顶点 0
    std::uint32_t v1 = kInvalidIndex;   ///< 3D 顶点 1
    std::uint32_t uvF0 = kInvalidIndex; ///< 面 F 侧对应 v0 的 UV 顶点
    std::uint32_t uvF1 = kInvalidIndex; ///< 面 F 侧对应 v1 的 UV 顶点
    std::uint32_t uvG0 = kInvalidIndex; ///< 面 G 侧对应 v0 的 UV 顶点
    std::uint32_t uvG1 = kInvalidIndex; ///< 面 G 侧对应 v1 的 UV 顶点
    std::uint32_t faceF = kInvalidIndex;
    std::uint32_t faceG = kInvalidIndex;
    std::uint32_t compF = kInvalidIndex; ///< F 侧所在「共享 UV 顶点连通分量」
    std::uint32_t compG = kInvalidIndex; ///< G 侧所在「共享 UV 顶点连通分量」
    bool self = false;  ///< 两侧同属一个孤岛（自缝合边）
    bool used = false;  ///< 是否已用于某次刚体变换
    bool keepG = false; ///< 焊接时保留 G 侧 UV 顶点（否则保留 F 侧）
    bool selF = false;  ///< F 侧 UV 边是否显式在 selectedEdges 中
    bool selG = false;  ///< G 侧 UV 边是否显式在 selectedEdges 中
};

/// 端点是否已对齐到可焊接容差内（绝对容差与相对边长容差取较大者）。
bool multiEndsAligned(const Vec2& a, const Vec2& b, double refLen, const MultiStitchOptions& options)
{
    const double dx = static_cast<double>(a.u) - static_cast<double>(b.u);
    const double dy = static_cast<double>(a.v) - static_cast<double>(b.v);
    const double tol = std::max(options.weldTolerance, options.weldRelative * refLen);
    return dx * dx + dy * dy <= tol * tol;
}

/// 面 UV 面积（扇形三角化，绝对值）。
double multiFaceUvArea(const Mesh& mesh, std::uint32_t face)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return 0.0;
    }
    const std::uint32_t u0 = mesh.corners[first].uv;
    if (u0 >= mesh.uvs.size()) {
        return 0.0;
    }
    const Vec2 p0 = mesh.uvs[u0];
    double area = 0.0;
    for (std::uint32_t i = 1; i + 1 < deg; ++i) {
        const std::uint32_t u1 = mesh.corners[first + i].uv;
        const std::uint32_t u2 = mesh.corners[first + i + 1].uv;
        if (u1 >= mesh.uvs.size() || u2 >= mesh.uvs.size()) {
            continue;
        }
        const Vec2 p1 = mesh.uvs[u1];
        const Vec2 p2 = mesh.uvs[u2];
        const double x0 = static_cast<double>(p1.u) - p0.u;
        const double y0 = static_cast<double>(p1.v) - p0.v;
        const double x1 = static_cast<double>(p2.u) - p0.u;
        const double y1 = static_cast<double>(p2.v) - p0.v;
        area += std::fabs(x0 * y1 - x1 * y0) * 0.5;
    }
    return area;
}

/// 按「共享 UV 顶点索引」划分的连通分量（严禁按面边连通，避免 bowtie 共享顶点被撕裂）。
struct MultiUvComponents {
    std::size_t count = 0;
    std::vector<std::uint32_t> uvComp;
    std::vector<std::vector<std::uint32_t>> compUvs;
    std::vector<double> compArea;
};

MultiUvComponents buildMultiUvComponents(const Mesh& mesh)
{
    MultiUvComponents cd;
    const std::size_t nUvs = mesh.uvs.size();
    if (nUvs == 0 || mesh.faces.empty()) {
        return cd;
    }
    std::vector<std::uint32_t> parent(nUvs);
    for (std::size_t i = 0; i < nUvs; ++i) {
        parent[i] = static_cast<std::uint32_t>(i);
    }
    const auto findRoot = [&parent](std::uint32_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    const auto unite = [&parent, &findRoot](std::uint32_t a, std::uint32_t b) {
        const std::uint32_t ra = findRoot(a);
        const std::uint32_t rb = findRoot(b);
        if (ra != rb) {
            parent[rb] = ra;
        }
    };

    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        std::uint32_t ref = kInvalidIndex;
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[first + k].uv;
            if (uv >= nUvs) {
                continue;
            }
            if (ref == kInvalidIndex) {
                ref = uv;
            } else {
                unite(ref, uv);
            }
        }
    }

    std::vector<std::uint32_t> rootId(nUvs, kInvalidIndex);
    cd.uvComp.assign(nUvs, kInvalidIndex);
    std::uint32_t nextId = 0;
    for (std::size_t u = 0; u < nUvs; ++u) {
        const std::uint32_t r = findRoot(static_cast<std::uint32_t>(u));
        if (rootId[r] == kInvalidIndex) {
            rootId[r] = nextId++;
            cd.compUvs.emplace_back();
        }
        cd.uvComp[u] = rootId[r];
        cd.compUvs[rootId[r]].push_back(static_cast<std::uint32_t>(u));
    }
    cd.count = nextId;
    cd.compArea.assign(cd.count, 0.0);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        const std::uint32_t uv = mesh.corners[first].uv;
        if (uv >= nUvs || cd.uvComp[uv] == kInvalidIndex) {
            continue;
        }
        cd.compArea[cd.uvComp[uv]] += multiFaceUvArea(mesh, f);
    }
    return cd;
}

/// 保留 dst 作代表的并查集（用于 UV 顶点索引合并）。
class KeepUnionFind {
public:
    explicit KeepUnionFind(std::size_t n) : parent_(n)
    {
        for (std::size_t i = 0; i < n; ++i) {
            parent_[i] = static_cast<std::uint32_t>(i);
        }
    }

    std::uint32_t find(std::uint32_t x)
    {
        std::uint32_t root = x;
        while (parent_[root] != root) {
            root = parent_[root];
        }
        while (parent_[x] != root) {
            const std::uint32_t next = parent_[x];
            parent_[x] = root;
            x = next;
        }
        return root;
    }

    /// 把 src 合并到 dst（保留 dst 作代表）；已在同一组时返回 false。
    bool uniteKeep(std::uint32_t src, std::uint32_t dst)
    {
        const std::uint32_t rs = find(src);
        const std::uint32_t rd = find(dst);
        if (rs == rd) {
            return false;
        }
        parent_[rs] = rd;
        return true;
    }

private:
    std::vector<std::uint32_t> parent_;
};

} // namespace

MultiStitchResult multiStitchUv(Mesh& mesh, UvTopology& topo,
                                const std::vector<std::uint32_t>& selectedEdges, SeamSet* seams,
                                const MultiStitchOptions& options)
{
    MultiStitchResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty() || selectedEdges.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    // 3D 表面拓扑：用于判定「恰有 2 个相邻面」的共享边。
    MeshTopology surface;
    surface.build(mesh);
    if (!surface.built() || surface.edgeCount() == 0) {
        return res;
    }

    // ---- 1) 收集有效缝合边对 ----
    std::vector<std::uint8_t> selectedUvEdge(topo.edgeCount(), 0);
    for (const std::uint32_t e : selectedEdges) {
        if (e < topo.edgeCount()) {
            selectedUvEdge[e] = 1;
        }
    }
    std::vector<MultiStitchPair> pairs;
    std::vector<std::uint8_t> seenUvEdge(topo.edgeCount(), 0);
    std::vector<std::uint8_t> seen3dEdge(surface.edgeCount(), 0);
    for (const std::uint32_t e : selectedEdges) {
        if (e >= topo.edgeCount()) {
            ++res.skippedEdges;
            continue;
        }
        if (seenUvEdge[e]) {
            continue; // 重复选中不重复计数
        }
        seenUvEdge[e] = 1;
        const UvEdge& ue = topo.edge(e);
        if (ue.faces.size() != 1) {
            // 内部 UV 边（已焊接）或非流形 UV 边：安全跳过。
            ++res.skippedEdges;
            continue;
        }
        const std::uint32_t faceF = ue.faces[0];
        std::uint32_t corner0 = 0;
        std::uint32_t corner1 = 0;
        if (!findFaceCornersForUvEdge(mesh, faceF, ue.a, ue.b, corner0, corner1)) {
            ++res.skippedEdges;
            continue;
        }
        const std::uint32_t v0 = mesh.corners[corner0].vertex;
        const std::uint32_t v1 = mesh.corners[corner1].vertex;
        if (v0 >= mesh.positions.size() || v1 >= mesh.positions.size() || v0 == v1) {
            ++res.skippedEdges;
            continue;
        }
        const std::uint32_t e3 = surface.findEdge(v0, v1);
        if (e3 == kInvalidIndex) {
            ++res.skippedEdges;
            continue;
        }
        const MeshEdge& me = surface.edge(e3);
        if (me.faces.size() != 2) {
            // 3D 边界边（1 面）或非流形边（>2 面）：安全跳过。
            ++res.skippedEdges;
            continue;
        }
        std::uint32_t faceG = kInvalidIndex;
        for (const std::uint32_t f : me.faces) {
            if (f != faceF) {
                faceG = f;
                break;
            }
        }
        if (faceG == kInvalidIndex || faceG == faceF) {
            ++res.skippedEdges;
            continue;
        }
        std::uint32_t uvG0 = kInvalidIndex;
        std::uint32_t uvG1 = kInvalidIndex;
        if (!faceEdgeUvPair(mesh, faceG, v0, v1, uvG0, uvG1)) {
            ++res.skippedEdges;
            continue;
        }
        if (uvG0 >= mesh.uvs.size() || uvG1 >= mesh.uvs.size() || uvG0 == uvG1) {
            ++res.skippedEdges;
            continue;
        }
        // 对侧也必须是 UV 断开边（仅一侧有面），否则焊接会产生非流形 UV 边。
        const std::uint32_t pe = topo.findEdge(uvG0, uvG1);
        if (pe == kInvalidIndex || topo.edge(pe).faces.size() != 1) {
            ++res.skippedEdges;
            continue;
        }
        if ((uvG0 == ue.a && uvG1 == ue.b) || (uvG0 == ue.b && uvG1 == ue.a)) {
            // 两侧共享同一对 UV 索引：已经焊接。
            ++res.skippedEdges;
            continue;
        }
        if (seen3dEdge[e3]) {
            continue; // 同一 3D 边只处理一次
        }
        if (!finiteVec(mesh.uvs[ue.a]) || !finiteVec(mesh.uvs[ue.b]) || !finiteVec(mesh.uvs[uvG0]) ||
            !finiteVec(mesh.uvs[uvG1])) {
            ++res.skippedEdges;
            continue;
        }
        const double lenF = std::hypot(static_cast<double>(mesh.uvs[ue.b].u) - mesh.uvs[ue.a].u,
                                       static_cast<double>(mesh.uvs[ue.b].v) - mesh.uvs[ue.a].v);
        const double lenG = std::hypot(static_cast<double>(mesh.uvs[uvG1].u) - mesh.uvs[uvG0].u,
                                       static_cast<double>(mesh.uvs[uvG1].v) - mesh.uvs[uvG0].v);
        if (lenF <= 1e-9 || lenG <= 1e-9) {
            ++res.skippedEdges;
            continue;
        }
        seen3dEdge[e3] = 1;

        MultiStitchPair p;
        p.v0 = v0;
        p.v1 = v1;
        p.uvF0 = ue.a;
        p.uvF1 = ue.b;
        p.uvG0 = uvG0;
        p.uvG1 = uvG1;
        p.faceF = faceF;
        p.faceG = faceG;
        p.selF = true;
        p.selG = (pe < selectedUvEdge.size() && selectedUvEdge[pe] != 0);
        pairs.push_back(p);
    }
    res.candidatePairs = pairs.size();
    if (pairs.empty()) {
        return res; // 无有效缝合边：不改任何坐标
    }

    // ---- 2) 按共享 UV 顶点连通分量划分孤岛 ----
    const MultiUvComponents comps = buildMultiUvComponents(mesh);
    if (comps.count == 0) {
        return res;
    }
    for (MultiStitchPair& p : pairs) {
        p.compF = p.uvF0 < comps.uvComp.size() ? comps.uvComp[p.uvF0] : kInvalidIndex;
        p.compG = p.uvG0 < comps.uvComp.size() ? comps.uvComp[p.uvG0] : kInvalidIndex;
        if (p.compF == kInvalidIndex || p.compG == kInvalidIndex) {
            p.self = false;
            p.compF = kInvalidIndex; // 标记为无效，后续统一跳过
            continue;
        }
        p.self = (p.compF == p.compG);
    }

    // ---- 3) 跨孤岛边对按连接分量分组，BFS 依次刚体贴合 ----
    std::vector<Vec2> work = mesh.uvs; // 工作副本：全部成功才提交，保证失败时坐标逐位不变
    std::vector<std::uint8_t> movedComp(comps.count, 0);
    std::vector<std::uint8_t> weldedComp(comps.count, 0);

    std::vector<std::vector<std::uint32_t>> adj(comps.count);
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        const MultiStitchPair& p = pairs[i];
        if (p.compF == kInvalidIndex || p.self) {
            continue;
        }
        adj[p.compF].push_back(static_cast<std::uint32_t>(i));
        adj[p.compG].push_back(static_cast<std::uint32_t>(i));
    }

    std::vector<std::uint8_t> compVisited(comps.count, 0);
    for (std::size_t seed = 0; seed < comps.count; ++seed) {
        if (compVisited[seed] || adj[seed].empty()) {
            continue;
        }
        // 收集本组全部孤岛。
        std::vector<std::uint32_t> group;
        std::vector<std::uint32_t> stack;
        stack.push_back(static_cast<std::uint32_t>(seed));
        compVisited[seed] = 1;
        while (!stack.empty()) {
            const std::uint32_t cur = stack.back();
            stack.pop_back();
            group.push_back(cur);
            for (const std::uint32_t pi : adj[cur]) {
                const MultiStitchPair& p = pairs[pi];
                const std::uint32_t other = (p.compF == cur) ? p.compG : p.compF;
                if (other < comps.count && !compVisited[other]) {
                    compVisited[other] = 1;
                    stack.push_back(other);
                }
            }
        }
        if (group.size() < 2) {
            continue;
        }
        ++res.groups;

        // 锚点规则：
        // 1) 当某侧边显式在选中集合中、而拓扑配对的对侧边不在选中集合中时，
        //    优先固定当前选中边所在的 UV 壳不动，把对侧 UV 壳移动并等比缩放缝合过来；
        // 2) 若接缝两侧均在选中集合内（如框选两侧），回退到 UV 面积最大的孤岛不动（面积相同取编号较小者）。
        std::vector<std::uint32_t> oneSideAnchorCount(comps.count, 0);
        std::vector<std::uint32_t> oneSideMovedCount(comps.count, 0);
        for (const std::uint32_t c : group) {
            for (const std::uint32_t pi : adj[c]) {
                const MultiStitchPair& p = pairs[pi];
                if (p.compF == kInvalidIndex || p.self || p.compF != c) {
                    continue;
                }
                if (p.selF && !p.selG) {
                    ++oneSideAnchorCount[p.compF];
                    ++oneSideMovedCount[p.compG];
                } else if (p.selG && !p.selF) {
                    ++oneSideAnchorCount[p.compG];
                    ++oneSideMovedCount[p.compF];
                }
            }
        }
        auto pickLargestArea = [&](const std::vector<std::uint32_t>& candidates) -> std::uint32_t {
            std::uint32_t best = candidates[0];
            for (const std::uint32_t c : candidates) {
                const double a = comps.compArea[c];
                const double b = comps.compArea[best];
                if (a > b + 1e-12 || (std::fabs(a - b) <= 1e-12 && c < best)) {
                    best = c;
                }
            }
            return best;
        };
        std::vector<std::uint32_t> pureSelectedAnchors;
        std::vector<std::uint32_t> anySelectedAnchors;
        for (const std::uint32_t c : group) {
            if (oneSideAnchorCount[c] > 0) {
                anySelectedAnchors.push_back(c);
                if (oneSideMovedCount[c] == 0) {
                    pureSelectedAnchors.push_back(c);
                }
            }
        }
        std::uint32_t anchor = group[0];
        if (!pureSelectedAnchors.empty()) {
            anchor = pickLargestArea(pureSelectedAnchors);
        } else if (!anySelectedAnchors.empty()) {
            anchor = pickLargestArea(anySelectedAnchors);
        } else {
            anchor = pickLargestArea(group);
        }

        // BFS 顺序（生成树顺序）：保证每个孤岛至多刚体移动一次。
        std::vector<std::uint32_t> order;
        std::vector<std::uint32_t> orderIndex(comps.count, kInvalidIndex);
        std::vector<std::uint32_t> queue;
        queue.push_back(anchor);
        orderIndex[anchor] = 0;
        for (std::size_t qi = 0; qi < queue.size(); ++qi) {
            const std::uint32_t cur = queue[qi];
            order.push_back(cur);
            for (const std::uint32_t pi : adj[cur]) {
                const MultiStitchPair& p = pairs[pi];
                const std::uint32_t other = (p.compF == cur) ? p.compG : p.compF;
                if (other < comps.count && orderIndex[other] == kInvalidIndex) {
                    orderIndex[other] = static_cast<std::uint32_t>(queue.size());
                    queue.push_back(other);
                }
            }
        }

        for (std::size_t oi = 1; oi < order.size(); ++oi) {
            const std::uint32_t target = order[oi];
            if (movedComp[target]) {
                continue; // 防御：每个孤岛只允许刚体移动一次
            }
            // 收集该孤岛与「已定稿孤岛」之间的全部边对（同一孤岛对多条边 → 最小二乘对齐）。
            std::vector<Vec2> src;
            std::vector<Vec2> dst;
            std::vector<std::uint32_t> usedPairs;
            for (const std::uint32_t pi : adj[target]) {
                MultiStitchPair& p = pairs[pi];
                if (p.compF == kInvalidIndex || p.self || p.used) {
                    continue;
                }
                const bool targetIsF = (p.compF == target);
                const std::uint32_t other = targetIsF ? p.compG : p.compF;
                if (other >= comps.count || other == target) {
                    continue;
                }
                // 只允许把「BFS 序号更小（已定稿）」的一侧作为对齐目标，避免环状 / 多路冲突边把孤岛拉飞。
                if (orderIndex[other] == kInvalidIndex ||
                    orderIndex[other] >= static_cast<std::uint32_t>(oi)) {
                    continue;
                }
                const std::uint32_t s0 = targetIsF ? p.uvF0 : p.uvG0;
                const std::uint32_t s1 = targetIsF ? p.uvF1 : p.uvG1;
                const std::uint32_t d0 = targetIsF ? p.uvG0 : p.uvF0;
                const std::uint32_t d1 = targetIsF ? p.uvG1 : p.uvF1;
                src.push_back(work[s0]);
                src.push_back(work[s1]);
                dst.push_back(work[d0]);
                dst.push_back(work[d1]);
                p.keepG = targetIsF; // 保留已定稿一侧的 UV 顶点（target 为 F 侧时定稿侧是 G）
                usedPairs.push_back(pi);
            }
            if (src.empty() || src.size() != dst.size()) {
                continue;
            }

            // 最小二乘刚体对齐（纯旋转 + 平移，可选正等比缩放；不含镜像 → 不产生翻面）。
            double csx = 0.0;
            double csy = 0.0;
            double cdx = 0.0;
            double cdy = 0.0;
            for (std::size_t i = 0; i < src.size(); ++i) {
                csx += src[i].u;
                csy += src[i].v;
                cdx += dst[i].u;
                cdy += dst[i].v;
            }
            const double inv = 1.0 / static_cast<double>(src.size());
            csx *= inv;
            csy *= inv;
            cdx *= inv;
            cdy *= inv;

            double cross = 0.0;
            double dot = 0.0;
            double normP = 0.0;
            double normQ = 0.0;
            for (std::size_t i = 0; i < src.size(); ++i) {
                const double px = static_cast<double>(src[i].u) - csx;
                const double py = static_cast<double>(src[i].v) - csy;
                const double qx = static_cast<double>(dst[i].u) - cdx;
                const double qy = static_cast<double>(dst[i].v) - cdy;
                cross += px * qy - py * qx;
                dot += px * qx + py * qy;
                normP += px * px + py * py;
                normQ += qx * qx + qy * qy;
            }
            double theta = 0.0;
            if (options.rotate && normP > 1e-18) {
                theta = std::atan2(cross, dot);
            }
            double scale = 1.0;
            if (options.scaleToMatch && normP > 1e-18) {
                scale = std::sqrt(normQ / normP);
                scale = std::max(options.minScale, std::min(options.maxScale, scale));
            }
            if (!std::isfinite(theta) || !std::isfinite(scale) || scale <= 0.0) {
                continue;
            }
            const double c = std::cos(theta);
            const double s = std::sin(theta);

            bool finiteOk = true;
            for (const std::uint32_t uv : comps.compUvs[target]) {
                const double px = static_cast<double>(work[uv].u) - csx;
                const double py = static_cast<double>(work[uv].v) - csy;
                const double nx = scale * (c * px - s * py) + cdx;
                const double ny = scale * (s * px + c * py) + cdy;
                if (!std::isfinite(nx) || !std::isfinite(ny)) {
                    finiteOk = false;
                    break;
                }
            }
            if (!finiteOk) {
                continue;
            }
            const std::vector<std::uint32_t>& members = comps.compUvs[target];
            std::vector<Vec2> backup;
            backup.reserve(members.size());
            for (const std::uint32_t uv : members) {
                backup.push_back(work[uv]);
            }
            for (const std::uint32_t uv : members) {
                const double px = static_cast<double>(work[uv].u) - csx;
                const double py = static_cast<double>(work[uv].v) - csy;
                work[uv].u = static_cast<float>(scale * (c * px - s * py) + cdx);
                work[uv].v = static_cast<float>(scale * (s * px + c * py) + cdy);
            }
            // 环状 / 多路冲突约束下最小二乘解可能把孤岛旋转 180° 并压到别的岛上。
            // 只要没有任何一条约束边真正对齐，就整岛撤销移动，保持原位。
            bool anyAligned = false;
            for (const std::uint32_t pi : usedPairs) {
                const MultiStitchPair& q = pairs[pi];
                const bool targetIsF = (q.compF == target);
                const std::uint32_t s0 = targetIsF ? q.uvF0 : q.uvG0;
                const std::uint32_t s1 = targetIsF ? q.uvF1 : q.uvG1;
                const std::uint32_t d0 = targetIsF ? q.uvG0 : q.uvF0;
                const std::uint32_t d1 = targetIsF ? q.uvG1 : q.uvF1;
                const double refLen = std::max(std::hypot(static_cast<double>(work[s1].u) - work[s0].u,
                                                          static_cast<double>(work[s1].v) - work[s0].v),
                                               std::hypot(static_cast<double>(work[d1].u) - work[d0].u,
                                                          static_cast<double>(work[d1].v) - work[d0].v));
                if (multiEndsAligned(work[s0], work[d0], refLen, options) &&
                    multiEndsAligned(work[s1], work[d1], refLen, options)) {
                    anyAligned = true;
                    break;
                }
            }
            if (!anyAligned) {
                for (std::size_t k = 0; k < members.size(); ++k) {
                    work[members[k]] = backup[k];
                }
                continue;
            }
            movedComp[target] = 1;
            res.movedUvs += members.size();
            if (options.scaleToMatch && std::fabs(scale - 1.0) > 1e-4) {
                ++res.scaledIslands;
            }
            for (const std::uint32_t pi : usedPairs) {
                pairs[pi].used = true;
            }
        }
    }

    // ---- 4) 焊接：仅合并已对齐的端点，冲突 / 环状边安全跳过 ----
    KeepUnionFind weld(mesh.uvs.size());
    std::size_t weldedPairs = 0;
    std::size_t selfWelded = 0;
    std::size_t skippedPairs = 0;

    const auto aligned = [&](std::uint32_t a, std::uint32_t b, double refLen) -> bool {
        return multiEndsAligned(work[a], work[b], refLen, options);
    };

    for (MultiStitchPair& p : pairs) {
        if (p.compF == kInvalidIndex) {
            ++skippedPairs;
            continue;
        }
        const double lenF = std::hypot(static_cast<double>(work[p.uvF1].u) - work[p.uvF0].u,
                                       static_cast<double>(work[p.uvF1].v) - work[p.uvF0].v);
        const double lenG = std::hypot(static_cast<double>(work[p.uvG1].u) - work[p.uvG0].u,
                                       static_cast<double>(work[p.uvG1].v) - work[p.uvG0].v);
        const double refLen = std::max(lenF, lenG);
        if (!aligned(p.uvF0, p.uvG0, refLen) || !aligned(p.uvF1, p.uvG1, refLen)) {
            // 未对齐（冲突 / 环状 / 多路边）：不拉飞顶点，安全跳过。
            ++skippedPairs;
            continue;
        }
        const std::uint32_t keep0 = p.keepG ? p.uvG0 : p.uvF0;
        const std::uint32_t keep1 = p.keepG ? p.uvG1 : p.uvF1;
        const std::uint32_t drop0 = p.keepG ? p.uvF0 : p.uvG0;
        const std::uint32_t drop1 = p.keepG ? p.uvF1 : p.uvG1;
        if (p.self) {
            // 同岛自缝合：原地平均位置合并，不破坏整岛刚体位置。
            const std::uint32_t r0 = weld.find(keep0);
            const std::uint32_t r1 = weld.find(keep1);
            // drop 侧也可能已被更早的边对合并过，必须先归一到代表元再取坐标。
            const std::uint32_t d0 = weld.find(drop0);
            const std::uint32_t d1 = weld.find(drop1);
            const Vec2 avg0{static_cast<float>((static_cast<double>(work[r0].u) + work[d0].u) * 0.5),
                            static_cast<float>((static_cast<double>(work[r0].v) + work[d0].v) * 0.5)};
            const Vec2 avg1{static_cast<float>((static_cast<double>(work[r1].u) + work[d1].u) * 0.5),
                            static_cast<float>((static_cast<double>(work[r1].v) + work[d1].v) * 0.5)};
            work[r0] = avg0;
            work[r1] = avg1;
        }
        weld.uniteKeep(drop0, keep0);
        weld.uniteKeep(drop1, keep1);
        ++weldedPairs;
        if (p.self) {
            ++selfWelded;
        } else {
            weldedComp[p.compF] = 1;
            weldedComp[p.compG] = 1;
        }
    }

    res.skippedEdges += skippedPairs;
    res.stitchedEdges = weldedPairs;
    res.selfStitched = selfWelded;
    if (weldedPairs == 0) {
        // 没有任何边对成功缝合：完全不改网格（坐标 / 拓扑 / 接缝均保持原样）。
        return res;
    }

    for (std::size_t c = 0; c < comps.count; ++c) {
        if (movedComp[c] && weldedComp[c]) {
            ++res.mergedIslands;
        }
    }

    // ---- 5) 提交：写回坐标 + 合并 UV 顶点索引 + 重建拓扑 + 同步接缝 ----
    std::vector<std::uint8_t> cornerChanged(mesh.corners.size(), 0);
    for (std::size_t ci = 0; ci < mesh.corners.size(); ++ci) {
        const std::uint32_t uv = mesh.corners[ci].uv;
        if (uv >= mesh.uvs.size()) {
            continue;
        }
        const std::uint32_t rep = weld.find(uv);
        if (rep != uv) {
            mesh.corners[ci].uv = rep;
            cornerChanged[ci] = 1;
        }
    }
    std::vector<std::uint8_t> faceMark(mesh.faces.size(), 0);
    std::vector<std::uint32_t> changedFaces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            if (cornerChanged[first + k]) {
                faceMark[f] = 1;
                break;
            }
        }
    }
    for (const MultiStitchPair& p : pairs) {
        if (p.faceF < faceMark.size()) {
            faceMark[p.faceF] = 1;
        }
        if (p.faceG < faceMark.size()) {
            faceMark[p.faceG] = 1;
        }
    }
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (faceMark[f]) {
            changedFaces.push_back(f);
        }
    }

    std::vector<std::uint32_t> affected3dEdges;
    if (seams != nullptr && seams->built() && options.clearSeams) {
        affected3dEdges = collect3dEdges(*seams, changedFaces);
        for (const MultiStitchPair& p : pairs) {
            const std::uint32_t e3 = seams->findEdge(p.v0, p.v1);
            if (e3 != kInvalidIndex) {
                affected3dEdges.push_back(e3);
            }
        }
        std::sort(affected3dEdges.begin(), affected3dEdges.end());
        affected3dEdges.erase(std::unique(affected3dEdges.begin(), affected3dEdges.end()), affected3dEdges.end());
    }

    std::size_t weldedVertices = 0;
    for (std::size_t u = 0; u < mesh.uvs.size(); ++u) {
        if (weld.find(static_cast<std::uint32_t>(u)) != static_cast<std::uint32_t>(u)) {
            ++weldedVertices;
        }
    }

    mesh.uvs = work;
    compactUvs(mesh);
    topo.build(mesh);
    if (seams != nullptr && seams->built() && options.clearSeams && !affected3dEdges.empty()) {
        seams->syncFromUv(mesh, affected3dEdges);
    }

    res.weldedVertices = weldedVertices;
    res.ok = true;
    return res;
}

StitchResult moveAndStitchSelectedEdges(Mesh& mesh, UvTopology& topo,
                                        const std::vector<std::uint32_t>& selectedEdges, SeamSet* seams)
{
    StitchResult res;
    if (mesh.uvs.empty() || mesh.corners.empty() || mesh.faces.empty()) {
        res.error = u8"当前网格为空";
        return res;
    }
    if (selectedEdges.empty()) {
        res.error = u8"请先在边模式选中 1 条或多条 UV 边界边";
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    MeshTopology surface;
    surface.build(mesh);

    struct TopoPair {
        std::uint32_t edgeA = kInvalidIndex;
        std::uint32_t edgeB = kInvalidIndex;
    };
    std::vector<TopoPair> topoPairs;
    std::vector<std::uint32_t> boundarySelected;
    std::vector<std::uint8_t> seenUvEdge(topo.edgeCount(), 0);
    std::vector<std::uint8_t> seen3dEdge(surface.edgeCount(), 0);

    std::size_t alreadyStitched = 0;
    std::size_t openBoundary3d = 0;
    std::size_t nonManifold3d = 0;
    std::size_t oppositeNotBoundary = 0;

    for (const std::uint32_t e : selectedEdges) {
        if (e >= topo.edgeCount() || seenUvEdge[e]) {
            continue;
        }
        seenUvEdge[e] = 1;
        const UvEdge& ue = topo.edge(e);
        if (ue.faces.size() != 1) {
            ++alreadyStitched;
            continue;
        }
        boundarySelected.push_back(e);

        const std::uint32_t faceF = ue.faces[0];
        std::uint32_t c0 = 0;
        std::uint32_t c1 = 0;
        if (!findFaceCornersForUvEdge(mesh, faceF, ue.a, ue.b, c0, c1)) {
            continue;
        }
        const std::uint32_t v0 = mesh.corners[c0].vertex;
        const std::uint32_t v1 = mesh.corners[c1].vertex;
        const std::uint32_t e3 = surface.findEdge(v0, v1);
        if (e3 == kInvalidIndex) {
            ++openBoundary3d;
            continue;
        }
        const MeshEdge& me = surface.edge(e3);
        if (me.faces.size() < 2) {
            ++openBoundary3d;
            continue;
        }
        if (me.faces.size() > 2) {
            ++nonManifold3d;
            continue;
        }
        std::uint32_t faceG = kInvalidIndex;
        for (const std::uint32_t f : me.faces) {
            if (f != faceF) {
                faceG = f;
                break;
            }
        }
        if (faceG == kInvalidIndex || faceG == faceF) {
            ++openBoundary3d;
            continue;
        }
        std::uint32_t uvG0 = kInvalidIndex;
        std::uint32_t uvG1 = kInvalidIndex;
        if (!faceEdgeUvPair(mesh, faceG, v0, v1, uvG0, uvG1)) {
            continue;
        }
        if ((uvG0 == ue.a && uvG1 == ue.b) || (uvG0 == ue.b && uvG1 == ue.a)) {
            ++alreadyStitched;
            continue;
        }
        const std::uint32_t pe = topo.findEdge(uvG0, uvG1);
        if (pe == kInvalidIndex || topo.edge(pe).faces.size() != 1) {
            ++oppositeNotBoundary;
            continue;
        }
        if (!seen3dEdge[e3]) {
            seen3dEdge[e3] = 1;
            topoPairs.push_back(TopoPair{e, pe});
        }
    }

    // 1) 单对 3D 拓扑配对：
    //    - 仅选中 1 条边界边时，固定当前选中边所在的 UV 壳不动（tgtEdge = eA），把对侧 UV 壳（srcEdge = eB）移动缝合过来；
    //    - 同时选中配对双边时，仍将较小 UV 面积孤岛移向较大孤岛。
    if (topoPairs.size() == 1) {
        const std::uint32_t eA = topoPairs[0].edgeA;
        const std::uint32_t eB = topoPairs[0].edgeB;
        const std::uint32_t faceA = topo.edge(eA).faces[0];
        const std::uint32_t faceB = topo.edge(eB).faces[0];
        const std::uint32_t islA = topo.faceIsland(faceA);
        const std::uint32_t islB = topo.faceIsland(faceB);
        std::uint32_t srcEdge = eB;
        std::uint32_t tgtEdge = eA;
        if (boundarySelected.size() >= 2 && islA != islB && islA != kInvalidIndex && islB != kInvalidIndex) {
            double areaA = 0.0;
            for (const std::uint32_t f : topo.islandFaces(faceA)) {
                areaA += multiFaceUvArea(mesh, f);
            }
            double areaB = 0.0;
            for (const std::uint32_t f : topo.islandFaces(faceB)) {
                areaB += multiFaceUvArea(mesh, f);
            }
            if (areaB > areaA + 1e-12) {
                srcEdge = eA;
                tgtEdge = eB;
            }
        }
        res = moveAndStitchUv(mesh, topo, srcEdge, tgtEdge, seams);
        if (res.ok) {
            return res;
        }
        // 同孤岛未对齐时给出明确提示
        if (islA == islB) {
            res.error = u8"同 UV 壳内对侧边端点未对齐，请改用「缝合 (Sew)」原地合并";
        } else {
            res.error = u8"移动并缝合失败：选中边退化或坐标无效";
        }
        return res;
    }

    // 2) 多对 3D 拓扑配对：调用 multiStitchUv 并开启等比缩放匹配（使移动过来的 UV 岛匹配目标岛像素密度）。
    if (topoPairs.size() >= 2) {
        MultiStitchOptions opt;
        opt.scaleToMatch = true;
        opt.minScale = 0.1;
        opt.maxScale = 10.0;
        MultiStitchResult mr = multiStitchUv(mesh, topo, selectedEdges, seams, opt);
        res.ok = mr.ok;
        res.rigidMoved = mr.mergedIslands > 0;
        res.movedUvs = mr.movedUvs;
        res.weldedVertices = mr.weldedVertices;
        res.stitchedEdges = mr.stitchedEdges;
        if (!res.ok) {
            res.error = u8"多边移动并缝合失败：选中边存在环状冲突或无法对齐";
        }
        return res;
    }

    // 3) 仅当选中刚好 2 条 UV 边界边且未通过 3D 拓扑配对时，按显式双边模式执行。
    if (boundarySelected.size() == 2) {
        res = moveAndStitchUv(mesh, topo, boundarySelected[0], boundarySelected[1], seams);
        if (res.ok) {
            return res;
        }
        res.error = u8"显式双边移动并缝合失败：两条边可能同属一个未对齐 UV 壳或边长为 0";
        return res;
    }

    // 4) 未找到可配对边：给出明确原因。
    if (openBoundary3d > 0) {
        res.error = u8"选中的边为 3D 边界边，无对侧共享面可缝合";
    } else if (alreadyStitched > 0) {
        res.error = u8"选中的边已是内部连续 UV 边（无需缝合）";
    } else if (nonManifold3d > 0) {
        res.error = u8"选中的边为非流形 3D 边（超过 2 个共享面），无法自动配对";
    } else if (oppositeNotBoundary > 0) {
        res.error = u8"对侧 UV 边非边界边，无法缝合";
    } else {
        res.error = u8"未找到可配对的对侧 UV 边界边";
    }
    return res;
}

SplitResult createUvShellFromSelection(Mesh& mesh,
                                       UvTopology& topo,
                                       const Selection& sel,
                                       SeamSet* seams)
{
    SplitResult res;
    if (mesh.faces.empty() || mesh.uvs.empty() || sel.empty()) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    if (sel.mode == SelMode::Edge) {
        std::vector<std::uint32_t> cuts;
        const std::size_t n = std::min<std::size_t>(sel.edges.size(), topo.edgeCount());
        for (std::uint32_t e = 0; e < n; ++e) {
            if (sel.edges[e]) {
                cuts.push_back(e);
            }
        }
        return splitAlongUvEdges(mesh, topo, cuts, seams);
    }

    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        if (sel.faces.size() != mesh.faces.size()) {
            return res;
        }
        return splitAlongSelectedFaceBoundary(mesh, topo, sel.faces, seams);
    }

    // Vertex 模式：优先取全部角点均被选中的面，否则取至少含一个选中顶点的关联面。
    const std::size_t nv = mesh.uvs.size();
    std::vector<std::uint8_t> vmask(nv, 0);
    const std::size_t vn = std::min(sel.verts.size(), nv);
    bool anyVert = false;
    for (std::size_t i = 0; i < vn; ++i) {
        if (sel.verts[i]) {
            vmask[i] = 1;
            anyVert = true;
        }
    }
    if (!anyVert) {
        return res;
    }

    std::vector<std::uint8_t> containedFaces(mesh.faces.size(), 0);
    std::vector<std::uint8_t> incidentFaces(mesh.faces.size(), 0);
    std::size_t containedCount = 0;
    std::size_t incidentCount = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        bool allIn = true;
        bool anyIn = false;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < nv && vmask[uv]) {
                anyIn = true;
            } else {
                allIn = false;
            }
        }
        if (allIn) {
            containedFaces[f] = 1;
            ++containedCount;
        }
        if (anyIn) {
            incidentFaces[f] = 1;
            ++incidentCount;
        }
    }

    if (containedCount > 0) {
        const std::vector<std::uint32_t> cuts =
            collectFaceSelectionBoundaryUvEdges(mesh, topo, containedFaces);
        if (!cuts.empty()) {
            return splitAlongUvEdges(mesh, topo, cuts, seams);
        }
    }
    if (incidentCount > 0) {
        const std::vector<std::uint32_t> cuts =
            collectFaceSelectionBoundaryUvEdges(mesh, topo, incidentFaces);
        if (!cuts.empty()) {
            return splitAlongUvEdges(mesh, topo, cuts, seams);
        }
    }
    return res;
}

} // namespace muv
