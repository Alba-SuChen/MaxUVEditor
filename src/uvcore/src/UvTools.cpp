#include "muv/UvTools.h"
#include "muv/Seams.h"
#include "muv/UvOps.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <numeric>
#include <queue>
#include <unordered_map>

namespace muv {

namespace {

constexpr float kEps = 1e-7f;
constexpr float kPi = 3.14159265358979323846f;

struct UvBox {
    float minU = 0.0f;
    float maxU = 0.0f;
    float minV = 0.0f;
    float maxV = 0.0f;
    bool valid = false;

    void expand(const Vec2& p)
    {
        if (!valid) {
            minU = maxU = p.u;
            minV = maxV = p.v;
            valid = true;
            return;
        }
        minU = std::min(minU, p.u);
        maxU = std::max(maxU, p.u);
        minV = std::min(minV, p.v);
        maxV = std::max(maxV, p.v);
    }
    float spanU() const { return maxU - minU; }
    float spanV() const { return maxV - minV; }
    float centerU() const { return 0.5f * (minU + maxU); }
    float centerV() const { return 0.5f * (minV + maxV); }
};

UvBox boxOf(const Mesh& mesh, const std::vector<std::uint32_t>& uvs)
{
    UvBox b;
    for (const std::uint32_t i : uvs) {
        if (i < mesh.uvs.size()) {
            b.expand(mesh.uvs[i]);
        }
    }
    return b;
}

std::vector<std::uint32_t> scopeUvs(const Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    std::vector<std::uint32_t> out = selectedUvVertices(mesh, topo, sel);
    if (out.empty()) {
        out.resize(mesh.uvs.size());
        std::iota(out.begin(), out.end(), 0u);
    }
    return out;
}

std::vector<std::uint32_t> scopeIslands(const Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    std::vector<std::uint32_t> out;
    if (!topo.built()) {
        return out;
    }
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    for (const std::uint32_t uv : uvs) {
        if (uv >= mesh.uvs.size()) {
            continue;
        }
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl != kInvalidIndex) {
            out.push_back(isl);
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

std::vector<std::vector<std::uint32_t>> islandUvLists(const Mesh& mesh, const UvTopology& topo)
{
    std::vector<std::vector<std::uint32_t>> lists(topo.islandCount());
    for (std::uint32_t uv = 0; uv < mesh.uvs.size(); ++uv) {
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl < lists.size()) {
            lists[isl].push_back(uv);
        }
    }
    return lists;
}

float axisOf(const Vec3& p, int i)
{
    return i == 0 ? p.x : (i == 1 ? p.y : p.z);
}

float wrapHalfPi(float a)
{
    while (a > 0.5f * kPi) {
        a -= kPi;
    }
    while (a <= -0.5f * kPi) {
        a += kPi;
    }
    return a;
}

float wrapPi(float a)
{
    while (a > kPi) {
        a -= 2.0f * kPi;
    }
    while (a <= -kPi) {
        a += 2.0f * kPi;
    }
    return a;
}

} // namespace

ToolResult flipUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel, bool horizontal)
{
    ToolResult res;
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.empty()) {
        res.error = "没有可翻转的 UV";
        return res;
    }
    const UvBox b = boxOf(mesh, uvs);
    int moved = 0;
    for (const std::uint32_t idx : uvs) {
        if (idx >= mesh.uvs.size()) {
            continue;
        }
        const Vec2 p = mesh.uvs[idx];
        Vec2 q = p;
        if (horizontal) {
            q.u = b.minU + b.maxU - p.u;
        } else {
            q.v = b.minV + b.maxV - p.v;
        }
        if (q != p) {
            mesh.uvs[idx] = q;
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    return res;
}

ToolResult alignIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, AlignEdge edge)
{
    ToolResult res;
    // 点 / 边 / 面模式（且有显式选区）：仅对齐当前选中的子元素（选中顶点 / 选中边端点 / 选中面顶点），
    // 确保未选中 UV 坐标逐位不变；孤岛模式（或空选区）仍维持整壳刚体对齐语义。
    if (!sel.empty() && sel.mode != SelMode::Island) {
        std::vector<std::uint8_t> mark(mesh.uvs.size(), 0);
        if (sel.mode == SelMode::Vertex) {
            const std::size_t n = std::min(sel.verts.size(), mesh.uvs.size());
            for (std::size_t i = 0; i < n; ++i) {
                if (sel.verts[i]) {
                    mark[i] = 1;
                }
            }
        } else if (sel.mode == SelMode::Edge && topo.built()) {
            const std::size_t n = std::min<std::size_t>(sel.edges.size(), topo.edgeCount());
            for (std::size_t e = 0; e < n; ++e) {
                if (!sel.edges[e]) {
                    continue;
                }
                const UvEdge& ue = topo.edge(static_cast<std::uint32_t>(e));
                if (ue.a < mark.size()) mark[ue.a] = 1;
                if (ue.b < mark.size()) mark[ue.b] = 1;
            }
        } else if (sel.mode == SelMode::Face) {
            const std::size_t n = std::min(sel.faces.size(), mesh.faces.size());
            for (std::size_t f = 0; f < n; ++f) {
                if (!sel.faces[f]) {
                    continue;
                }
                const Face& face = mesh.faces[f];
                if (face.cornerCount == 0
                    || static_cast<std::size_t>(face.firstCorner) + face.cornerCount > mesh.corners.size()) {
                    continue;
                }
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                    if (uv < mark.size()) {
                        mark[uv] = 1;
                    }
                }
            }
        }
        std::vector<std::uint32_t> targetUvs;
        for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(mark.size()); ++i) {
            if (mark[i]) {
                targetUvs.push_back(i);
            }
        }
        if (targetUvs.size() < 2) {
            res.error = "align needs at least 2 selected UVs";
            return res;
        }
        const UvBox b = boxOf(mesh, targetUvs);
        if (!b.valid) {
            res.error = "align needs valid UV bounds";
            return res;
        }
        int movedUvs = 0;
        for (const std::uint32_t uv : targetUvs) {
            Vec2& p = mesh.uvs[uv];
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                continue;
            }
            float nu = p.u;
            float nv = p.v;
            switch (edge) {
            case AlignEdge::MinU: nu = b.minU; break;
            case AlignEdge::MaxU: nu = b.maxU; break;
            case AlignEdge::CenterU: nu = b.centerU(); break;
            case AlignEdge::MinV: nv = b.minV; break;
            case AlignEdge::MaxV: nv = b.maxV; break;
            case AlignEdge::CenterV: nv = b.centerV(); break;
            default: break;
            }
            if (std::fabs(nu - p.u) > kEps || std::fabs(nv - p.v) > kEps) {
                p.u = nu;
                p.v = nv;
                ++movedUvs;
            }
        }
        res.ok = true;
        res.changed = movedUvs;
        res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
        return res;
    }

    const std::vector<std::uint32_t> isls = scopeIslands(mesh, topo, sel);
    if (isls.size() < 2) {
        res.error = "align needs at least 2 islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    UvBox all;
    std::vector<std::pair<std::uint32_t, UvBox>> active;
    for (const std::uint32_t id : isls) {
        if (id >= lists.size() || lists[id].empty()) {
            continue;
        }
        const UvBox b = boxOf(mesh, lists[id]);
        active.emplace_back(id, b);
        all.expand(Vec2{b.minU, b.minV});
        all.expand(Vec2{b.maxU, b.maxV});
    }
    if (active.size() < 2) {
        res.error = "align needs at least 2 islands";
        return res;
    }
    int movedIslands = 0;
    int movedUvs = 0;
    for (const auto& item : active) {
        const UvBox& b = item.second;
        float dx = 0.0f;
        float dy = 0.0f;
        switch (edge) {
        case AlignEdge::MinU: dx = all.minU - b.minU; break;
        case AlignEdge::MaxU: dx = all.maxU - b.maxU; break;
        case AlignEdge::MinV: dy = all.minV - b.minV; break;
        case AlignEdge::MaxV: dy = all.maxV - b.maxV; break;
        case AlignEdge::CenterU: dx = all.centerU() - b.centerU(); break;
        case AlignEdge::CenterV: dy = all.centerV() - b.centerV(); break;
        default: break;
        }
        if (std::fabs(dx) <= kEps && std::fabs(dy) <= kEps) {
            continue;
        }
        for (const std::uint32_t uv : lists[item.first]) {
            mesh.uvs[uv].u += dx;
            mesh.uvs[uv].v += dy;
            ++movedUvs;
        }
        ++movedIslands;
    }
    res.ok = true;
    res.changed = movedIslands;
    res.islands = static_cast<int>(active.size());
    (void)movedUvs;
    return res;
}


ToolResult distributeIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, bool horizontal)
{
    ToolResult res;
    const std::vector<std::uint32_t> isls = scopeIslands(mesh, topo, sel);
    if (isls.size() < 2) {
        res.error = "distribute needs at least 2 islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    struct Item {
        std::uint32_t id = 0;
        UvBox box;
    };
    std::vector<Item> items;
    items.reserve(isls.size());
    for (const std::uint32_t id : isls) {
        if (id < lists.size() && !lists[id].empty()) {
            const UvBox b = boxOf(mesh, lists[id]);
            if (b.valid) {
                items.push_back(Item{id, b});
            }
        }
    }
    if (items.size() < 2) {
        res.error = "distribute needs at least 2 islands";
        return res;
    }
    auto lo = [horizontal](const UvBox& b) { return horizontal ? b.minU : b.minV; };
    auto hi = [horizontal](const UvBox& b) { return horizontal ? b.maxU : b.maxV; };
    auto mid = [horizontal](const UvBox& b) { return horizontal ? b.centerU() : b.centerV(); };
    auto span = [horizontal](const UvBox& b) { return horizontal ? b.spanU() : b.spanV(); };
    std::sort(items.begin(), items.end(), [&](const Item& a, const Item& b) {
        const float ma = mid(a.box);
        const float mb = mid(b.box);
        if (std::fabs(ma - mb) > 1e-6f) {
            return ma < mb;
        }
        const float la = lo(a.box);
        const float lb = lo(b.box);
        if (std::fabs(la - lb) > 1e-6f) {
            return la < lb;
        }
        return a.id < b.id;
    });
    float sumSpan = 0.0f;
    for (const Item& it : items) {
        sumSpan += span(it.box);
    }
    const float total = hi(items.back().box) - lo(items.front().box);
    float gap = (total - sumSpan) / static_cast<float>(items.size() - 1);
    constexpr float kFallbackGap = 0.02f;
    if (gap < -1e-4f || (items.size() == 2 && gap < 1e-4f)) {
        // 首尾空间不足以放下全部孤岛（或孤岛沿目标轴重叠/紧贴）：改为按安全正间距依次排开，不再报错无反应。
        gap = kFallbackGap;
    } else if (gap < 0.0f) {
        gap = 0.0f;
    }
    float cursor = lo(items.front().box);
    int moved = 0;
    for (const Item& it : items) {
        const float shift = cursor - lo(it.box);
        if (std::fabs(shift) > kEps) {
            for (const std::uint32_t uv : lists[it.id]) {
                if (horizontal) {
                    mesh.uvs[uv].u += shift;
                } else {
                    mesh.uvs[uv].v += shift;
                }
            }
            ++moved;
        }
        cursor += span(it.box) + gap;
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(items.size());
    return res;
}

namespace {

struct StraightenEdge {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
};

struct StraightenUf {
    std::vector<std::uint32_t> parent;
    explicit StraightenUf(std::size_t n) : parent(n)
    {
        for (std::size_t i = 0; i < n; ++i) {
            parent[i] = static_cast<std::uint32_t>(i);
        }
    }
    std::uint32_t find(std::uint32_t x)
    {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }
    void unite(std::uint32_t a, std::uint32_t b)
    {
        a = find(a);
        b = find(b);
        if (a != b) {
            parent[b] = a;
        }
    }
};

/// 分类选中的边：1 = 水平（对齐 V），2 = 垂直（对齐 U），0 = 跳过（退化）。
/// 无分支的连续边链按整条链的主方向 45° 就近归类（零角度盲区）；
/// 带交叉分支的边网逐边按 |du| >= |dv| 归类。
std::vector<std::uint8_t> classifyStraightenEdges(const Mesh& mesh, const std::vector<StraightenEdge>& edges)
{
    const std::size_t n = edges.size();
    std::vector<std::uint8_t> kind(n, 0);
    if (n == 0) {
        return kind;
    }
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> adj;
    adj.reserve(n * 2);
    for (std::size_t i = 0; i < n; ++i) {
        adj[edges[i].a].push_back(static_cast<std::uint32_t>(i));
        adj[edges[i].b].push_back(static_cast<std::uint32_t>(i));
    }
    std::vector<std::uint8_t> visited(n, 0);
    for (std::size_t start = 0; start < n; ++start) {
        if (visited[start]) {
            continue;
        }
        std::vector<std::uint32_t> comp;
        std::queue<std::uint32_t> q;
        q.push(static_cast<std::uint32_t>(start));
        visited[start] = 1;
        while (!q.empty()) {
            const std::uint32_t ei = q.front();
            q.pop();
            comp.push_back(ei);
            const std::uint32_t ends[2] = {edges[ei].a, edges[ei].b};
            for (const std::uint32_t v : ends) {
                const auto it = adj.find(v);
                if (it == adj.end()) {
                    continue;
                }
                for (const std::uint32_t nb : it->second) {
                    if (!visited[nb]) {
                        visited[nb] = 1;
                        q.push(nb);
                    }
                }
            }
        }
        std::unordered_map<std::uint32_t, int> deg;
        for (const std::uint32_t ei : comp) {
            ++deg[edges[ei].a];
            ++deg[edges[ei].b];
        }
        int maxDeg = 0;
        for (const auto& kv : deg) {
            maxDeg = std::max(maxDeg, kv.second);
        }
        if (maxDeg <= 2) {
            std::vector<std::uint32_t> endpoints;
            for (const auto& kv : deg) {
                if (kv.second == 1) {
                    endpoints.push_back(kv.first);
                }
            }
            bool horiz = true;
            if (endpoints.size() == 2) {
                const Vec2 p0 = mesh.uvs[endpoints[0]];
                const Vec2 p1 = mesh.uvs[endpoints[1]];
                horiz = std::fabs(p1.u - p0.u) >= std::fabs(p1.v - p0.v);
            } else if (!deg.empty()) {
                // 闭合环：用顶点分布的 PCA 主轴（方差大者）定方向
                double cu = 0.0;
                double cv = 0.0;
                for (const auto& kv : deg) {
                    cu += static_cast<double>(mesh.uvs[kv.first].u);
                    cv += static_cast<double>(mesh.uvs[kv.first].v);
                }
                const double inv = 1.0 / static_cast<double>(deg.size());
                cu *= inv;
                cv *= inv;
                double sxx = 0.0;
                double syy = 0.0;
                for (const auto& kv : deg) {
                    const double du = static_cast<double>(mesh.uvs[kv.first].u) - cu;
                    const double dv = static_cast<double>(mesh.uvs[kv.first].v) - cv;
                    sxx += du * du;
                    syy += dv * dv;
                }
                horiz = sxx >= syy;
            }
            for (const std::uint32_t ei : comp) {
                kind[ei] = horiz ? 1 : 2;
            }
        } else {
            for (const std::uint32_t ei : comp) {
                const Vec2 pa = mesh.uvs[edges[ei].a];
                const Vec2 pb = mesh.uvs[edges[ei].b];
                const float du = std::fabs(pb.u - pa.u);
                const float dv = std::fabs(pb.v - pa.v);
                if (std::sqrt(du * du + dv * dv) < 1e-8f) {
                    continue;
                }
                kind[ei] = du >= dv ? 1 : 2;
            }
        }
    }
    return kind;
}

/// 面在 UV 空间的有符号面积（鞋带公式；逆时针为正）。
double faceSignedUvArea(const Mesh& mesh, std::uint32_t faceIndex)
{
    if (faceIndex >= mesh.faces.size()) {
        return 0.0;
    }
    const Face& f = mesh.faces[faceIndex];
    if (f.cornerCount < 3 || f.firstCorner + f.cornerCount > mesh.corners.size()) {
        return 0.0;
    }
    double a2 = 0.0;
    for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
        const std::uint32_t uvA = mesh.corners[f.firstCorner + k].uv;
        const std::uint32_t uvB = mesh.corners[f.firstCorner + (k + 1) % f.cornerCount].uv;
        if (uvA >= mesh.uvs.size() || uvB >= mesh.uvs.size()) {
            return 0.0;
        }
        a2 += static_cast<double>(mesh.uvs[uvA].u) * static_cast<double>(mesh.uvs[uvB].v)
              - static_cast<double>(mesh.uvs[uvB].u) * static_cast<double>(mesh.uvs[uvA].v);
    }
    return 0.5 * a2;
}

} // namespace

ToolResult straightenEdges(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           const std::vector<std::uint8_t>* pinned)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV topology not ready";
        return res;
    }
    if (mesh.uvs.empty()) {
        res.error = "empty mesh";
        return res;
    }
    // 1) 收集目标边：边模式取选中的 UV 边；其他模式取两端均在选区内的 UV 边。
    std::vector<StraightenEdge> edges;
    if (sel.edges.size() == topo.edgeCount()) {
        for (std::uint32_t e = 0; e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) {
                continue;
            }
            const UvEdge& ed = topo.edge(e);
            if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size() || ed.a == ed.b) {
                continue;
            }
            edges.push_back({ed.a, ed.b});
        }
    }
    if (edges.empty()) {
        std::vector<std::uint8_t> activeVerts;
        if (sel.verts.size() == mesh.uvs.size()) {
            activeVerts = sel.verts;
        } else if (!sel.empty()) {
            activeVerts.assign(mesh.uvs.size(), 0);
            const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
            for (const std::uint32_t uv : uvs) {
                if (uv < activeVerts.size()) {
                    activeVerts[uv] = 1;
                }
            }
        }
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ed = topo.edge(e);
            if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size() || ed.a == ed.b) {
                continue;
            }
            if (ed.a >= activeVerts.size() || ed.b >= activeVerts.size()) {
                continue;
            }
            if (activeVerts[ed.a] && activeVerts[ed.b]) {
                edges.push_back({ed.a, ed.b});
            }
        }
    }
    if (edges.empty()) {
        res.error = "select UV edges in edge mode first";
        return res;
    }

    const bool hasPins = pinned != nullptr && pinned->size() == mesh.uvs.size();
    auto isPinned = [hasPins, pinned](std::uint32_t uv) { return hasPins && (*pinned)[uv] != 0; };

    // 2) 受影响面与原始有符号面积（翻转 / 塌缩保护用），目标顶点记录拉直前坐标。
    std::vector<std::uint8_t> affectedMask(mesh.faces.size(), 0);
    std::vector<std::uint32_t> affectedFaces;
    std::vector<std::uint8_t> touched(mesh.uvs.size(), 0);
    std::vector<std::uint32_t> targetVerts;
    for (const StraightenEdge& ed : edges) {
        if (!touched[ed.a]) {
            touched[ed.a] = 1;
            targetVerts.push_back(ed.a);
        }
        if (!touched[ed.b]) {
            touched[ed.b] = 1;
            targetVerts.push_back(ed.b);
        }
        const std::uint32_t e = topo.findEdge(ed.a, ed.b);
        if (e == kInvalidIndex) {
            continue;
        }
        for (const std::uint32_t f : topo.edge(e).faces) {
            if (f >= mesh.faces.size() || affectedMask[f]) {
                continue;
            }
            affectedMask[f] = 1;
            affectedFaces.push_back(f);
        }
    }
    std::vector<Vec2> oldCoords(mesh.uvs.size());
    for (const std::uint32_t uv : targetVerts) {
        oldCoords[uv] = mesh.uvs[uv];
    }
    std::vector<double> origAreas(mesh.faces.size(), 0.0);
    for (const std::uint32_t f : affectedFaces) {
        origAreas[f] = faceSignedUvArea(mesh, f);
    }

    // 3) 水平边链对齐到同一 V，垂直边链对齐到同一 U（链上有 pin 时取 pin 坐标均值作基准）。
    const std::vector<std::uint8_t> kind = classifyStraightenEdges(mesh, edges);
    const std::uint32_t nv = static_cast<std::uint32_t>(mesh.uvs.size());
    for (int pass = 0; pass < 2; ++pass) {
        const std::uint8_t wanted = pass == 0 ? 1 : 2;
        StraightenUf uf(nv);
        std::vector<std::uint8_t> inChain(nv, 0);
        bool any = false;
        for (std::size_t i = 0; i < edges.size(); ++i) {
            if (kind[i] != wanted) {
                continue;
            }
            uf.unite(edges[i].a, edges[i].b);
            inChain[edges[i].a] = 1;
            inChain[edges[i].b] = 1;
            any = true;
        }
        if (!any) {
            continue;
        }
        std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> groups;
        for (std::uint32_t uv = 0; uv < nv; ++uv) {
            if (inChain[uv]) {
                groups[uf.find(uv)].push_back(uv);
            }
        }
        for (const auto& kv : groups) {
            const std::vector<std::uint32_t>& members = kv.second;
            double sum = 0.0;
            int count = 0;
            for (const std::uint32_t uv : members) {
                if (isPinned(uv)) {
                    sum += wanted == 1 ? mesh.uvs[uv].v : mesh.uvs[uv].u;
                    ++count;
                }
            }
            if (count == 0) {
                for (const std::uint32_t uv : members) {
                    sum += wanted == 1 ? mesh.uvs[uv].v : mesh.uvs[uv].u;
                    ++count;
                }
            }
            if (count == 0) {
                continue;
            }
            const float target = static_cast<float>(sum / static_cast<double>(count));
            for (const std::uint32_t uv : members) {
                if (isPinned(uv)) {
                    continue;
                }
                if (wanted == 1) {
                    mesh.uvs[uv].v = target;
                } else {
                    mesh.uvs[uv].u = target;
                }
            }
        }
    }

    // 4) 翻转 / 面积塌缩保护：受影响面新面积不足原面积 5% 时，把其移动顶点逐步二分回退。
    if (!affectedFaces.empty()) {
        for (int step = 0; step < 5; ++step) {
            std::vector<std::uint32_t> bad;
            std::vector<std::uint8_t> badMask(mesh.uvs.size(), 0);
            for (const std::uint32_t f : affectedFaces) {
                const double orig = origAreas[f];
                if (orig <= 1e-9) {
                    continue;
                }
                if (faceSignedUvArea(mesh, f) <= orig * 0.05) {
                    const Face& face = mesh.faces[f];
                    for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                        const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                        if (uv < badMask.size() && touched[uv] && !isPinned(uv) && !badMask[uv]) {
                            badMask[uv] = 1;
                            bad.push_back(uv);
                        }
                    }
                }
            }
            if (bad.empty()) {
                break;
            }
            for (const std::uint32_t uv : bad) {
                if (step == 4) {
                    mesh.uvs[uv] = oldCoords[uv];
                } else {
                    mesh.uvs[uv].u = 0.5f * (mesh.uvs[uv].u + oldCoords[uv].u);
                    mesh.uvs[uv].v = 0.5f * (mesh.uvs[uv].v + oldCoords[uv].v);
                }
            }
        }
    }

    // 5) 统计修改顶点与涉及孤岛。
    int movedVerts = 0;
    std::vector<std::uint8_t> islandSeen(topo.islandCount(), 0);
    int islands = 0;
    for (const std::uint32_t uv : targetVerts) {
        if (mesh.uvs[uv].u != oldCoords[uv].u || mesh.uvs[uv].v != oldCoords[uv].v) {
            ++movedVerts;
            const std::uint32_t isl = topo.vertexIsland(uv);
            if (isl != kInvalidIndex && isl < islandSeen.size() && !islandSeen[isl]) {
                islandSeen[isl] = 1;
                ++islands;
            }
        }
    }
    res.ok = true;
    res.changed = movedVerts;
    res.islands = islands;
    return res;
}

static Vec2 islandCentroid(const Mesh& mesh, const std::vector<std::uint32_t>& uvp)
{
    Vec2 centroid{0.0f, 0.0f};
    if (uvp.empty()) {
        return centroid;
    }
    for (const std::uint32_t uv : uvp) {
        centroid.u += mesh.uvs[uv].u;
        centroid.v += mesh.uvs[uv].v;
    }
    centroid.u /= static_cast<float>(uvp.size());
    centroid.v /= static_cast<float>(uvp.size());
    return centroid;
}

static void rotateIslandAroundCentroid(Mesh& mesh, const std::vector<std::uint32_t>& uvp, float delta)
{
    const Vec2 centroid = islandCentroid(mesh, uvp);
    const float cs = std::cos(delta);
    const float sn = std::sin(delta);
    for (const std::uint32_t uv : uvp) {
        const float x = mesh.uvs[uv].u - centroid.u;
        const float y = mesh.uvs[uv].v - centroid.v;
        mesh.uvs[uv].u = centroid.u + cs * x - sn * y;
        mesh.uvs[uv].v = centroid.v + sn * x + cs * y;
    }
}

ToolResult orientIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, OrientAxis axis)
{
    ToolResult res;
    const std::vector<std::uint32_t> isls = scopeIslands(mesh, topo, sel);
    if (isls.empty()) {
        res.error = "no UV island to orient";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);

    struct BoundaryLine {
        float dx = 0.0f;
        float dy = 0.0f;
        float len = 0.0f;
        float midU = 0.0f;
        float midV = 0.0f;
        bool hasRightAngle = false;
    };

    // 共线合并阈值 5°（cos(5°)），直角判定容差 6°（sin(6°)，即夹角 84°..96°）。
    constexpr float kCollinearCos = 0.9961947f;
    constexpr float kRightAngleSin = 0.1045285f;

    auto ensureLineAtBottom = [&](const std::vector<std::uint32_t>& uvp, const Vec2& centroid,
                                  const BoundaryLine& ref, float delta) -> float {
        const float cs = std::cos(delta);
        const float sn = std::sin(delta);
        float rotMinV = std::numeric_limits<float>::infinity();
        float rotMaxV = -std::numeric_limits<float>::infinity();
        for (const std::uint32_t uv : uvp) {
            if (uv >= mesh.uvs.size()) {
                continue;
            }
            const float x = mesh.uvs[uv].u - centroid.u;
            const float y = mesh.uvs[uv].v - centroid.v;
            const float rv = centroid.v + sn * x + cs * y;
            if (rv < rotMinV) rotMinV = rv;
            if (rv > rotMaxV) rotMaxV = rv;
        }
        const float rx = ref.midU - centroid.u;
        const float ry = ref.midV - centroid.v;
        const float rotRefV = centroid.v + sn * rx + cs * ry;
        if (std::isfinite(rotMinV) && std::isfinite(rotMaxV)
            && rotRefV > 0.5f * (rotMinV + rotMaxV) + 1e-5f) {
            return wrapPi(delta + kPi);
        }
        return delta;
    };

    int rotated = 0;
    for (const std::uint32_t id : isls) {
        if (id >= lists.size() || lists[id].empty()) {
            continue;
        }
        const std::vector<std::uint32_t>& uvp = lists[id];

        // 收集该孤岛的有效边界边（若无边界边则退化为全部边）。
        struct RawEdge {
            std::uint32_t a = kInvalidIndex;
            std::uint32_t b = kInvalidIndex;
        };
        std::vector<RawEdge> edges;
        for (const UvEdge& ed : topo.edges()) {
            if (!ed.boundary() || topo.vertexIsland(ed.a) != id) {
                continue;
            }
            if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size()) {
                continue;
            }
            const float dx = mesh.uvs[ed.b].u - mesh.uvs[ed.a].u;
            const float dy = mesh.uvs[ed.b].v - mesh.uvs[ed.a].v;
            if (dx * dx + dy * dy <= kEps * kEps) {
                continue;
            }
            edges.push_back(RawEdge{ed.a, ed.b});
        }
        if (edges.empty()) {
            for (const UvEdge& ed : topo.edges()) {
                if (topo.vertexIsland(ed.a) != id) {
                    continue;
                }
                if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size()) {
                    continue;
                }
                const float dx = mesh.uvs[ed.b].u - mesh.uvs[ed.a].u;
                const float dy = mesh.uvs[ed.b].v - mesh.uvs[ed.a].v;
                if (dx * dx + dy * dy <= kEps * kEps) {
                    continue;
                }
                edges.push_back(RawEdge{ed.a, ed.b});
            }
        }
        if (edges.empty()) {
            continue;
        }

        // 建立顶点 → 边界边邻接，合并共线边界段为完整直线段并检测端点直角。
        std::unordered_map<std::uint32_t, std::vector<std::size_t>> vAdj;
        vAdj.reserve(edges.size() * 2);
        for (std::size_t i = 0; i < edges.size(); ++i) {
            vAdj[edges[i].a].push_back(i);
            vAdj[edges[i].b].push_back(i);
        }

        auto edgeDirFrom = [&](std::size_t ei, std::uint32_t fromV, float& ox, float& oy) -> bool {
            const std::uint32_t toV = (edges[ei].a == fromV) ? edges[ei].b : edges[ei].a;
            const float dx = mesh.uvs[toV].u - mesh.uvs[fromV].u;
            const float dy = mesh.uvs[toV].v - mesh.uvs[fromV].v;
            const float l = std::sqrt(dx * dx + dy * dy);
            if (l <= kEps) {
                return false;
            }
            ox = dx / l;
            oy = dy / l;
            return true;
        };

        std::vector<std::uint8_t> visited(edges.size(), 0);
        std::vector<BoundaryLine> lines;
        lines.reserve(edges.size());

        for (std::size_t i = 0; i < edges.size(); ++i) {
            if (visited[i]) {
                continue;
            }
            visited[i] = 1;
            float baseDx = 0.0f;
            float baseDy = 0.0f;
            if (!edgeDirFrom(i, edges[i].a, baseDx, baseDy)) {
                continue;
            }

            std::uint32_t endV = edges[i].b;
            std::size_t endEdge = i;
            float curDx = baseDx;
            float curDy = baseDy;
            while (true) {
                const auto it = vAdj.find(endV);
                if (it == vAdj.end() || it->second.size() != 2) {
                    break;
                }
                const std::size_t nextE = (it->second[0] == endEdge) ? it->second[1] : it->second[0];
                if (visited[nextE]) {
                    break;
                }
                float ndx = 0.0f;
                float ndy = 0.0f;
                if (!edgeDirFrom(nextE, endV, ndx, ndy)) {
                    break;
                }
                if ((curDx * ndx + curDy * ndy) < kCollinearCos
                    || (baseDx * ndx + baseDy * ndy) < kCollinearCos) {
                    break;
                }
                visited[nextE] = 1;
                endV = (edges[nextE].a == endV) ? edges[nextE].b : edges[nextE].a;
                endEdge = nextE;
                curDx = ndx;
                curDy = ndy;
            }

            std::uint32_t startV = edges[i].a;
            std::size_t startEdge = i;
            curDx = -baseDx;
            curDy = -baseDy;
            while (true) {
                const auto it = vAdj.find(startV);
                if (it == vAdj.end() || it->second.size() != 2) {
                    break;
                }
                const std::size_t prevE = (it->second[0] == startEdge) ? it->second[1] : it->second[0];
                if (visited[prevE]) {
                    break;
                }
                float pdx = 0.0f;
                float pdy = 0.0f;
                if (!edgeDirFrom(prevE, startV, pdx, pdy)) {
                    break;
                }
                if ((curDx * pdx + curDy * pdy) < kCollinearCos
                    || ((-baseDx) * pdx + (-baseDy) * pdy) < kCollinearCos) {
                    break;
                }
                visited[prevE] = 1;
                startV = (edges[prevE].a == startV) ? edges[prevE].b : edges[prevE].a;
                startEdge = prevE;
                curDx = pdx;
                curDy = pdy;
            }

            const Vec2& p0 = mesh.uvs[startV];
            const Vec2& p1 = mesh.uvs[endV];
            const float dx = p1.u - p0.u;
            const float dy = p1.v - p0.v;
            const float len = std::sqrt(dx * dx + dy * dy);
            if (len <= kEps) {
                continue;
            }
            const float ux = dx / len;
            const float uy = dy / len;

            auto checkRightAngleAt = [&](std::uint32_t v, std::size_t ownEdge) -> bool {
                const auto it = vAdj.find(v);
                if (it == vAdj.end()) {
                    return false;
                }
                for (const std::size_t adjE : it->second) {
                    if (adjE == ownEdge) {
                        continue;
                    }
                    float ax = 0.0f;
                    float ay = 0.0f;
                    if (!edgeDirFrom(adjE, v, ax, ay)) {
                        continue;
                    }
                    if (std::fabs(ux * ax + uy * ay) <= kRightAngleSin) {
                        return true;
                    }
                }
                return false;
            };

            BoundaryLine line;
            line.dx = dx;
            line.dy = dy;
            line.len = len;
            line.midU = 0.5f * (p0.u + p1.u);
            line.midV = 0.5f * (p0.v + p1.v);
            line.hasRightAngle = checkRightAngleAt(startV, startEdge) || checkRightAngleAt(endV, endEdge);
            lines.push_back(line);
        }
        if (lines.empty()) {
            continue;
        }

        const Vec2 centroid = islandCentroid(mesh, uvp);
        const UvBox box = boxOf(mesh, uvp);
        const BoundaryLine* chosen = nullptr;
        float delta = 0.0f;

        if (axis == OrientAxis::Auto) {
            // 一键摆正：优先将最底部线条沿水平方向摆正。
            // 先优先考虑偏水平（|dy| <= |dx|，即倾角 <= 45°）的边界线，避免倾斜矩形的短侧边因中点偏低而误夺底边；
            // 若不存在偏水平线，则退化到全部边界线；在候选中取 V 均值最小者（近乎并列时取更长边）。
            bool anyNearHoriz = false;
            for (const BoundaryLine& ln : lines) {
                if (std::fabs(ln.dy) <= std::fabs(ln.dx) + 1e-4f) {
                    anyNearHoriz = true;
                    break;
                }
            }
            const float vTol = std::max(1e-5f, box.spanV() * 1e-3f);
            for (const BoundaryLine& ln : lines) {
                if (anyNearHoriz && std::fabs(ln.dy) > std::fabs(ln.dx) + 1e-4f) {
                    continue;
                }
                if (chosen == nullptr
                    || ln.midV < chosen->midV - vTol
                    || (std::fabs(ln.midV - chosen->midV) <= vTol && ln.len > chosen->len)) {
                    chosen = &ln;
                }
            }
            const float ang = std::atan2(chosen->dy, chosen->dx);
            delta = ensureLineAtBottom(uvp, centroid, *chosen, wrapHalfPi(-ang));
        } else {
            // 水平摆正 / 垂直摆正：优先选取最长的直角线（若无则选最长边）。
            bool anyRightAngle = false;
            for (const BoundaryLine& ln : lines) {
                if (ln.hasRightAngle) {
                    anyRightAngle = true;
                    break;
                }
            }
            for (const BoundaryLine& ln : lines) {
                if (anyRightAngle && !ln.hasRightAngle) {
                    continue;
                }
                if (chosen == nullptr) {
                    chosen = &ln;
                    continue;
                }
                const float lenTol = std::max(1e-5f, std::max(chosen->len, ln.len) * 1e-4f);
                if (ln.len > chosen->len + lenTol
                    || (std::fabs(ln.len - chosen->len) <= lenTol && ln.midV < chosen->midV)) {
                    chosen = &ln;
                }
            }
            const float ang = std::atan2(chosen->dy, chosen->dx);
            if (axis == OrientAxis::U) {
                // 水平摆正后保证该最长参考边位于下方。
                delta = ensureLineAtBottom(uvp, centroid, *chosen, wrapHalfPi(-ang));
            } else {
                delta = wrapHalfPi(0.5f * kPi - ang);
            }
        }

        if (std::fabs(delta) <= 1e-4f) {
            continue;
        }
        rotateIslandAroundCentroid(mesh, uvp, delta);
        ++rotated;
    }
    res.ok = true;
    res.changed = rotated;
    res.islands = static_cast<int>(isls.size());
    return res;
}

ToolResult alignIslandsToSelectedEdge(Mesh& mesh, const UvTopology& topo, const Selection& sel, OrientAxis axis)
{
    ToolResult res;
    if (!topo.built() || topo.edges().empty()) {
        res.error = u8"当前网格没有可用的 UV 边拓扑";
        return res;
    }
    if (sel.mode != SelMode::Edge || sel.edges.size() != topo.edges().size()) {
        res.error = u8"请在「边」选择模式下选中至少一条有效边";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    std::vector<std::uint8_t> hasRefEdge(lists.size(), 0);
    std::vector<float> refAngles(lists.size(), 0.0f);
    std::vector<std::uint32_t> targetIslands;

    int selectedEdges = 0;
    int degenerateSkipped = 0;
    int extraSameIsland = 0;
    const auto& edges = topo.edges();
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (!sel.edges[e]) {
            continue;
        }
        ++selectedEdges;
        const UvEdge& ed = edges[e];
        if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size()) {
            ++degenerateSkipped;
            continue;
        }
        const std::uint32_t isl = topo.vertexIsland(ed.a);
        if (isl == kInvalidIndex || isl >= lists.size() || lists[isl].empty()) {
            ++degenerateSkipped;
            continue;
        }
        const float dx = mesh.uvs[ed.b].u - mesh.uvs[ed.a].u;
        const float dy = mesh.uvs[ed.b].v - mesh.uvs[ed.a].v;
        const float len = std::sqrt(dx * dx + dy * dy);
        if (len <= kEps) {
            ++degenerateSkipped;
            continue;
        }
        if (hasRefEdge[isl]) {
            ++extraSameIsland;
            continue;
        }
        hasRefEdge[isl] = 1;
        refAngles[isl] = std::atan2(dy, dx);
        targetIslands.push_back(isl);
    }

    if (selectedEdges == 0) {
        res.error = u8"未选中任何边，请在「边」模式下先选择参考边";
        return res;
    }
    if (targetIslands.empty()) {
        res.error = u8"所选参考边长度为 0（退化边），无法对齐";
        return res;
    }

    int rotated = 0;
    for (const std::uint32_t id : targetIslands) {
        const float ang = refAngles[id];
        float delta = 0.0f;
        if (axis == OrientAxis::U) {
            delta = wrapHalfPi(-ang);
        } else if (axis == OrientAxis::V) {
            delta = wrapHalfPi(0.5f * kPi - ang);
        } else {
            const float deltaU = wrapHalfPi(-ang);
            const float deltaV = wrapHalfPi(0.5f * kPi - ang);
            delta = (std::fabs(deltaU) <= std::fabs(deltaV)) ? deltaU : deltaV;
        }
        if (std::fabs(delta) <= 1e-6f) {
            continue;
        }
        rotateIslandAroundCentroid(mesh, lists[id], delta);
        ++rotated;
    }

    res.ok = true;
    res.changed = rotated;
    res.islands = static_cast<int>(targetIslands.size());
    if (extraSameIsland > 0) {
        res.note = std::string(u8"同一孤岛多选了 ") + std::to_string(extraSameIsland + 1)
                 + u8" 条有效边，已取首条有效参考边";
    }
    if (degenerateSkipped > 0) {
        if (!res.note.empty()) {
            res.note += u8"；";
        }
        res.note += std::string(u8"已跳过 ") + std::to_string(degenerateSkipped) + u8" 条退化边";
    }
    return res;
}

ToolResult unitizeFaces(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    (void)topo;
    if (mesh.faces.empty()) {
        res.error = "empty mesh";
        return res;
    }
    const bool useMask = !sel.empty() && sel.faces.size() == mesh.faces.size();
    const std::vector<Vec2> orig = mesh.uvs;
    int processed = 0;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (useMask && !sel.faces[f]) {
            continue;
        }
        const Face& fc = mesh.faces[f];
        UvBox b;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t idx = mesh.corners[fc.firstCorner + k].uv;
            if (idx < orig.size()) {
                b.expand(orig[idx]);
            }
        }
        if (!b.valid || b.spanU() <= 1e-9f || b.spanV() <= 1e-9f) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t idx = mesh.corners[fc.firstCorner + k].uv;
            if (idx >= orig.size()) {
                continue;
            }
            const Vec2 p = orig[idx];
            mesh.uvs[idx].u = (p.u - b.minU) / b.spanU();
            mesh.uvs[idx].v = (p.v - b.minV) / b.spanV();
        }
        ++processed;
    }
    res.ok = true;
    res.changed = processed;
    return res;
}

ToolResult normalizeUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.empty()) {
        res.error = "no UV to normalize";
        return res;
    }
    const UvBox b = boxOf(mesh, uvs);
    const float span = std::max(b.spanU(), b.spanV());
    if (span <= 1e-9f) {
        res.error = "UV size is zero";
        return res;
    }
    const float scale = 1.0f / span;
    const float offU = 0.5f * (1.0f - b.spanU() * scale);
    const float offV = 0.5f * (1.0f - b.spanV() * scale);
    int moved = 0;
    for (const std::uint32_t idx : uvs) {
        if (idx >= mesh.uvs.size()) {
            continue;
        }
        const Vec2 p = mesh.uvs[idx];
        const Vec2 q{(p.u - b.minU) * scale + offU, (p.v - b.minV) * scale + offV};
        if (q != p) {
            mesh.uvs[idx] = q;
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    return res;
}

ToolResult stackIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> isls = scopeIslands(mesh, topo, sel);
    if (isls.empty()) {
        res.error = "no UV island to stack";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    int processed = 0;
    for (const std::uint32_t id : isls) {
        if (id >= lists.size() || lists[id].empty()) {
            continue;
        }
        const UvBox b = boxOf(mesh, lists[id]);
        if (b.spanU() <= 1e-9f || b.spanV() <= 1e-9f) {
            continue;
        }
        for (const std::uint32_t uv : lists[id]) {
            mesh.uvs[uv].u = (mesh.uvs[uv].u - b.minU) / b.spanU();
            mesh.uvs[uv].v = (mesh.uvs[uv].v - b.minV) / b.spanV();
        }
        ++processed;
    }
    res.ok = true;
    res.changed = processed;
    res.islands = static_cast<int>(isls.size());
    return res;
}

ToolResult snapUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel, float step)
{
    ToolResult res;
    if (!(step > 0.0f)) {
        res.error = "snap step must be positive";
        return res;
    }
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.empty()) {
        res.error = "no UV to snap";
        return res;
    }
    int moved = 0;
    for (const std::uint32_t idx : uvs) {
        if (idx >= mesh.uvs.size()) {
            continue;
        }
        const Vec2 p = mesh.uvs[idx];
        if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
            continue;
        }
        const float qu = std::round(p.u / step) * step;
        const float qv = std::round(p.v / step) * step;
        if (std::isfinite(qu) && std::isfinite(qv)
            && (std::fabs(qu - p.u) > kEps || std::fabs(qv - p.v) > kEps)) {
            mesh.uvs[idx] = Vec2{qu, qv};
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    return res;
}

ToolResult snapUvsToGrid(Mesh& mesh, const UvTopology& topo, const Selection& sel, int subdivisions)
{
    ToolResult res;
    if (subdivisions <= 0) {
        res.error = "grid subdivisions must be positive";
        return res;
    }
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.empty()) {
        res.error = "no UV to snap";
        return res;
    }
    const double n = static_cast<double>(subdivisions);
    int moved = 0;
    for (const std::uint32_t idx : uvs) {
        if (idx >= mesh.uvs.size()) {
            continue;
        }
        const Vec2 p = mesh.uvs[idx];
        if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
            continue;
        }
        const float qu = static_cast<float>(std::round(static_cast<double>(p.u) * n) / n);
        const float qv = static_cast<float>(std::round(static_cast<double>(p.v) * n) / n);
        if (std::isfinite(qu) && std::isfinite(qv)
            && (std::fabs(qu - p.u) > kEps || std::fabs(qv - p.v) > kEps)) {
            mesh.uvs[idx] = Vec2{qu, qv};
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    return res;
}
ToolResult moveUdim(Mesh& mesh, const UvTopology& topo, const Selection& sel, int du, int dv)
{
    ToolResult res;
    const std::vector<std::uint32_t> isls = scopeIslands(mesh, topo, sel);
    if (isls.empty()) {
        res.error = "no UV island to move";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    const float fu = static_cast<float>(du);
    const float fv = static_cast<float>(dv);
    int moved = 0;
    for (const std::uint32_t id : isls) {
        if (id >= lists.size() || lists[id].empty() || (du == 0 && dv == 0)) {
            continue;
        }
        for (const std::uint32_t uv : lists[id]) {
            mesh.uvs[uv].u += fu;
            mesh.uvs[uv].v += fv;
        }
        ++moved;
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(isls.size());
    return res;
}
ToolResult distributeUdim(Mesh& mesh, const UvTopology& topo, int startUdim)
{
    ToolResult res;
    if (!topo.built() || topo.islandCount() == 0) {
        res.error = "no UV island to distribute";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    struct Item {
        std::uint32_t id = 0;
        UvBox box;
    };
    std::vector<Item> items;
    for (std::uint32_t id = 0; id < lists.size(); ++id) {
        if (lists[id].empty()) {
            continue;
        }
        items.push_back(Item{id, boxOf(mesh, lists[id])});
    }
    const int start = startUdim > 0 ? startUdim : 1001;
    std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) {
        if (std::fabs(a.box.centerV() - b.box.centerV()) > 1e-4f) {
            return a.box.centerV() < b.box.centerV();
        }
        return a.box.centerU() < b.box.centerU();
    });
    int moved = 0;
    for (std::size_t i = 0; i < items.size(); ++i) {
        const int t = static_cast<int>(i);
        const float targetU = static_cast<float>(t % 10);
        const float targetV = static_cast<float>(t / 10);
        const float du = targetU - items[i].box.minU;
        const float dv = targetV - items[i].box.minV;
        if (std::fabs(du) <= kEps && std::fabs(dv) <= kEps) {
            continue;
        }
        for (const std::uint32_t uv : lists[items[i].id]) {
            mesh.uvs[uv].u += du;
            mesh.uvs[uv].v += dv;
        }
        ++moved;
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(items.size());
    (void)start;
    return res;
}
ToolResult projectUvs(Mesh& mesh, const UvTopology& topo, ProjectionKind kind, int axis,
                      const Selection* sel)
{
    ToolResult res;
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.positions.empty()) {
        res.error = "empty mesh or missing positions";
        return res;
    }

    const std::size_t faceCount = mesh.faces.size();
    std::vector<std::uint8_t> targetMask(faceCount, 1);
    std::size_t targetFaceCount = faceCount;
    if (sel != nullptr && !sel->empty()) {
        targetMask.assign(faceCount, 0);
        targetFaceCount = 0;
        if (sel->mode == SelMode::Face || sel->mode == SelMode::Island) {
            const std::size_t n = std::min(faceCount, sel->faces.size());
            for (std::size_t f = 0; f < n; ++f) {
                if (sel->faces[f]) {
                    targetMask[f] = 1;
                    ++targetFaceCount;
                }
            }
        } else {
            const std::vector<std::uint32_t> selUvs = selectedUvVertices(mesh, topo, *sel);
            std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
            for (const std::uint32_t uv : selUvs) {
                if (uv < vmask.size()) {
                    vmask[uv] = 1;
                }
            }
            for (std::size_t f = 0; f < faceCount; ++f) {
                const Face& fc = mesh.faces[f];
                if (fc.cornerCount < 3
                    || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
                    continue;
                }
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                    if (uv < vmask.size() && vmask[uv]) {
                        targetMask[f] = 1;
                        ++targetFaceCount;
                        break;
                    }
                }
            }
        }
        if (targetFaceCount == 0) {
            res.error = "未找到可投影的面";
            return res;
        }
    }
    const bool partial = (targetFaceCount < faceCount);

    // 仅统计目标面的 3D 包围盒
    bool hasBounds = false;
    Vec3 mn{0.0f, 0.0f, 0.0f};
    Vec3 mx{0.0f, 0.0f, 0.0f};
    for (std::size_t f = 0; f < faceCount; ++f) {
        if (!targetMask[f]) {
            continue;
        }
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t vi = mesh.corners[fc.firstCorner + k].vertex;
            if (vi >= mesh.positions.size()) {
                continue;
            }
            const Vec3& p = mesh.positions[vi];
            if (!hasBounds) {
                mn = mx = p;
                hasBounds = true;
            } else {
                mn.x = std::min(mn.x, p.x);
                mn.y = std::min(mn.y, p.y);
                mn.z = std::min(mn.z, p.z);
                mx.x = std::max(mx.x, p.x);
                mx.y = std::max(mx.y, p.y);
                mx.z = std::max(mx.z, p.z);
            }
        }
    }
    if (!hasBounds) {
        res.error = "empty mesh or missing positions";
        return res;
    }

    const Vec3 span{mx.x - mn.x, mx.y - mn.y, mx.z - mn.z};
    const int longestAxis = (span.x >= span.y && span.x >= span.z) ? 0 : ((span.y >= span.z) ? 1 : 2);
    if (axis < 0) {
        // 自动选轴：平面按目标面面积加权法线主轴，柱面按目标面包围盒最长跨度轴（法线退化时用最长跨度轴）。
        if (kind == ProjectionKind::Cylindrical) {
            axis = longestAxis;
        } else {
            double nx = 0.0;
            double ny = 0.0;
            double nz = 0.0;
            for (std::size_t f = 0; f < faceCount; ++f) {
                if (!targetMask[f]) {
                    continue;
                }
                const Face& fc = mesh.faces[f];
                if (fc.cornerCount < 3 || fc.firstCorner + fc.cornerCount > mesh.corners.size()) {
                    continue;
                }
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    const Corner& c0 = mesh.corners[fc.firstCorner + k];
                    const Corner& c1 = mesh.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
                    if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()) {
                        continue;
                    }
                    const Vec3& a = mesh.positions[c0.vertex];
                    const Vec3& b = mesh.positions[c1.vertex];
                    nx += (static_cast<double>(a.y) - b.y) * (static_cast<double>(a.z) + b.z);
                    ny += (static_cast<double>(a.z) - b.z) * (static_cast<double>(a.x) + b.x);
                    nz += (static_cast<double>(a.x) - b.x) * (static_cast<double>(a.y) + b.y);
                }
            }
            const double ax = std::fabs(nx);
            const double ay = std::fabs(ny);
            const double az = std::fabs(nz);
            if (ax + ay + az <= 1e-12) {
                axis = longestAxis;
            } else if (ay > ax && ay >= az) {
                axis = 1;
            } else if (az > ax && az > ay) {
                axis = 2;
            } else {
                axis = 0;
            }
        }
    }
    axis = ((axis % 3) + 3) % 3;
    const Vec3 ctr{0.5f * (mn.x + mx.x), 0.5f * (mn.y + mx.y), 0.5f * (mn.z + mx.z)};
    std::vector<int> faceSide(faceCount, 0);
    if (kind == ProjectionKind::Box) {
        for (std::size_t f = 0; f < faceCount; ++f) {
            if (!targetMask[f]) {
                continue;
            }
            const Face& fc = mesh.faces[f];
            Vec3 n{0.0f, 0.0f, 0.0f};
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const Vec3& a = mesh.positions[mesh.corners[fc.firstCorner + k].vertex];
                const Vec3& b = mesh.positions[mesh.corners[fc.firstCorner + (k + 1) % fc.cornerCount].vertex];
                n.x += (a.y - b.y) * (a.z + b.z);
                n.y += (a.z - b.z) * (a.x + b.x);
                n.z += (a.x - b.x) * (a.y + b.y);
            }
            const float ax = std::fabs(n.x);
            const float ay = std::fabs(n.y);
            const float az = std::fabs(n.z);
            int k = 0;
            if (ay > ax && ay >= az) {
                k = 1;
            } else if (az > ax && az > ay) {
                k = 2;
            }
            const float s = k == 0 ? n.x : (k == 1 ? n.y : n.z);
            faceSide[f] = k * 2 + (s < 0.0f ? 1 : 0);
        }
    }
    float smin[6][2] = {};
    float smax[6][2] = {};
    bool shas[6] = {};
    int slotOf[6] = {-1, -1, -1, -1, -1, -1};
    int presentCount = 0;
    if (kind == ProjectionKind::Box) {
        for (std::size_t f = 0; f < faceCount; ++f) {
            if (!targetMask[f]) {
                continue;
            }
            const int side = faceSide[f];
            const int k = side / 2;
            const int b = (k + 1) % 3;
            const int c2 = (k + 2) % 3;
            const Face& fc = mesh.faces[f];
            for (std::uint32_t i = 0; i < fc.cornerCount; ++i) {
                const Vec3& p = mesh.positions[mesh.corners[fc.firstCorner + i].vertex];
                const float t1 = axisOf(p, b);
                const float t2 = axisOf(p, c2);
                if (!shas[side]) {
                    smin[side][0] = smax[side][0] = t1;
                    smin[side][1] = smax[side][1] = t2;
                    shas[side] = true;
                } else {
                    smin[side][0] = std::min(smin[side][0], t1);
                    smax[side][0] = std::max(smax[side][0], t1);
                    smin[side][1] = std::min(smin[side][1], t2);
                    smax[side][1] = std::max(smax[side][1], t2);
                }
            }
        }
        for (int s = 0; s < 6; ++s) {
            if (shas[s]) {
                slotOf[s] = presentCount++;
            }
        }
    }
    const int cols = presentCount <= 1 ? 1 : (presentCount <= 4 ? 2 : 3);
    const int rows = presentCount <= 0 ? 1 : (presentCount + cols - 1) / cols;
    std::unordered_map<std::uint64_t, std::uint32_t> table;
    std::vector<Vec2> newUvs = partial ? mesh.uvs : std::vector<Vec2>{};
    std::vector<Corner> newCorners = mesh.corners;
    int cornersChanged = 0;
    for (std::size_t f = 0; f < faceCount; ++f) {
        if (!targetMask[f]) {
            continue;
        }
        const Face& fc = mesh.faces[f];
        const int side = faceSide[f];
        std::vector<float> lon(fc.cornerCount, 0.0f);
        if (kind == ProjectionKind::Cylindrical || kind == ProjectionKind::Spherical) {
            const int b = kind == ProjectionKind::Cylindrical ? (axis + 1) % 3 : 0;
            const int c2 = kind == ProjectionKind::Cylindrical ? (axis + 2) % 3 : 1;
            float lo = 1e9f;
            float hi = -1e9f;
            for (std::uint32_t i = 0; i < fc.cornerCount; ++i) {
                const Vec3& p = mesh.positions[mesh.corners[fc.firstCorner + i].vertex];
                const float dx = axisOf(p, b) - axisOf(ctr, b);
                const float dy = axisOf(p, c2) - axisOf(ctr, c2);
                const float a = std::atan2(dy, dx);
                lon[i] = a;
                lo = std::min(lo, a);
                hi = std::max(hi, a);
            }
            if (hi - lo > kPi) {
                for (std::uint32_t i = 0; i < fc.cornerCount; ++i) {
                    if (lon[i] < 0.0f) {
                        lon[i] += 2.0f * kPi;
                    }
                }
            }
        }
        for (std::uint32_t i = 0; i < fc.cornerCount; ++i) {
            const std::uint32_t ci = fc.firstCorner + i;
            const Corner cn = mesh.corners[ci];
            const Vec3& p = mesh.positions[cn.vertex];
            Vec2 uv{0.5f, 0.5f};
            std::uint32_t sub = 0;
            if (kind == ProjectionKind::Planar) {
                const int b = (axis + 1) % 3;
                const int c2 = (axis + 2) % 3;
                const float s1 = axisOf(mx, b) - axisOf(mn, b);
                const float s2 = axisOf(mx, c2) - axisOf(mn, c2);
                uv.u = s1 > 1e-9f ? (axisOf(p, b) - axisOf(mn, b)) / s1 : 0.5f;
                uv.v = s2 > 1e-9f ? (axisOf(p, c2) - axisOf(mn, c2)) / s2 : 0.5f;
            } else if (kind == ProjectionKind::Box) {
                const int k = side / 2;
                const int b = (k + 1) % 3;
                const int c2 = (k + 2) % 3;
                const float s1 = smax[side][0] - smin[side][0];
                const float s2 = smax[side][1] - smin[side][1];
                const float lv1 = s1 > 1e-9f ? (axisOf(p, b) - smin[side][0]) / s1 : 0.5f;
                const float lv2 = s2 > 1e-9f ? (axisOf(p, c2) - smin[side][1]) / s2 : 0.5f;
                const int slot = slotOf[side] >= 0 ? slotOf[side] : 0;
                const float cu = static_cast<float>(slot % cols);
                const float cv = static_cast<float>(slot / cols);
                uv.u = (cu + lv1) / static_cast<float>(cols);
                uv.v = (cv + lv2) / static_cast<float>(rows);
                sub = static_cast<std::uint32_t>(side);
            } else {
                if (kind == ProjectionKind::Cylindrical) {
                    const float sL = axisOf(mx, axis) - axisOf(mn, axis);
                    uv.u = lon[i] / (2.0f * kPi) + 0.5f;
                    uv.v = sL > 1e-9f ? (axisOf(p, axis) - axisOf(mn, axis)) / sL : 0.5f;
                } else {
                    const float dx = p.x - ctr.x;
                    const float dy = p.y - ctr.y;
                    const float dz = p.z - ctr.z;
                    const float r = std::sqrt(dx * dx + dy * dy + dz * dz);
                    float lat = 0.0f;
                    if (r > 1e-9f) {
                        lat = std::asin(std::max(-1.0f, std::min(1.0f, dz / r)));
                    }
                    uv.u = lon[i] / (2.0f * kPi) + 0.5f;
                    uv.v = 0.5f + lat / kPi;
                }
                sub = static_cast<std::uint32_t>(f);
            }
            const std::uint64_t key = (static_cast<std::uint64_t>(cn.vertex) << 32) | sub;
            auto it = table.find(key);
            std::uint32_t newIdx = 0;
            if (it == table.end()) {
                newIdx = static_cast<std::uint32_t>(newUvs.size());
                newUvs.push_back(uv);
                table.emplace(key, newIdx);
            } else {
                newIdx = it->second;
            }
            newCorners[ci].uv = newIdx;
            ++cornersChanged;
        }
    }
    if (partial) {
        // 清理仅由旧选中面引用、投影后已不再被任何面引用的废弃 UV 顶点（未选中面 UV 坐标逐位不变）
        std::vector<std::uint8_t> used(newUvs.size(), 0);
        for (const Corner& c : newCorners) {
            if (c.uv < used.size()) {
                used[c.uv] = 1;
            }
        }
        std::vector<std::uint32_t> remap(newUvs.size(), kInvalidIndex);
        std::vector<Vec2> compacted;
        compacted.reserve(newUvs.size());
        for (std::size_t i = 0; i < newUvs.size(); ++i) {
            if (used[i]) {
                remap[i] = static_cast<std::uint32_t>(compacted.size());
                compacted.push_back(newUvs[i]);
            }
        }
        for (Corner& c : newCorners) {
            if (c.uv < remap.size() && remap[c.uv] != kInvalidIndex) {
                c.uv = remap[c.uv];
            }
        }
        mesh.uvs = std::move(compacted);
    } else {
        mesh.uvs = std::move(newUvs);
    }
    mesh.corners = std::move(newCorners);
    res.ok = true;
    res.changed = cornersChanged;
    return res;
}

namespace {

std::vector<std::uint8_t> activeMaskOf(const Selection& sel)
{
    switch (sel.mode) {
    case SelMode::Vertex: return sel.verts;
    case SelMode::Edge: return sel.edges;
    case SelMode::Face:
    case SelMode::Island:
    default: return sel.faces;
    }
}

void applyActiveMask(const Mesh& mesh, const UvTopology& topo, Selection& sel, SelMode mode,
                     const std::vector<std::uint8_t>& mask)
{
    sel.mode = mode;
    const std::size_t nv = mesh.uvs.size();
    const std::size_t ne = topo.edgeCount();
    const std::size_t nf = mesh.faces.size();
    sel.verts.assign(nv, 0);
    sel.edges.assign(ne, 0);
    sel.faces.assign(nf, 0);
    std::size_t n = 0;
    if (mode == SelMode::Vertex) n = nv;
    else if (mode == SelMode::Edge) n = ne;
    else n = nf;
    for (std::size_t i = 0; i < n && i < mask.size(); ++i) {
        const std::uint8_t v = mask[i] ? 1 : 0;
        if (mode == SelMode::Vertex) sel.verts[i] = v;
        else if (mode == SelMode::Edge) sel.edges[i] = v;
        else sel.faces[i] = v;
    }
    syncSelectionMasks(mesh, topo, sel);
}

bool selectionSizesOk(const Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    return sel.verts.size() == mesh.uvs.size() && sel.edges.size() == topo.edgeCount()
           && sel.faces.size() == mesh.faces.size();
}

float uvFaceSignedArea(const Mesh& mesh, std::uint32_t f)
{
    const Face& fc = mesh.faces[f];
    double sum = 0.0;
    for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
        const Corner& c0 = mesh.corners[fc.firstCorner + k];
        const Corner& c1 = mesh.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
        if (c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size()) {
            continue;
        }
        const Vec2& a = mesh.uvs[c0.uv];
        const Vec2& b = mesh.uvs[c1.uv];
        sum += static_cast<double>(a.u) * b.v - static_cast<double>(b.u) * a.v;
    }
    return static_cast<float>(0.5 * sum);
}

Vec3 faceNewellNormal(const Mesh& mesh, std::uint32_t f)
{
    const Face& fc = mesh.faces[f];
    Vec3 n{0.0f, 0.0f, 0.0f};
    for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
        const Vec3& a = mesh.positions[mesh.corners[fc.firstCorner + k].vertex];
        const Vec3& b = mesh.positions[mesh.corners[fc.firstCorner + (k + 1) % fc.cornerCount].vertex];
        n.x += (a.y - b.y) * (a.z + b.z);
        n.y += (a.z - b.z) * (a.x + b.x);
        n.z += (a.x - b.x) * (a.y + b.y);
    }
    return n;
}

struct FaceShape {
    bool valid = false;
    std::uint32_t n = 0;
    float area = 0.0f;
    float perim = 0.0f;
    std::vector<float> lens;
    std::vector<float> angles;
};

FaceShape faceShapeOf(const Mesh& mesh, std::uint32_t f, const std::vector<Vec2>& pts)
{
    FaceShape s;
    const std::uint32_t n = static_cast<std::uint32_t>(pts.size());
    if (n < 3) {
        return s;
    }
    s.n = n;
    s.lens.resize(n);
    s.angles.resize(n);
    for (std::uint32_t i = 0; i < n; ++i) {
        const Vec2& a = pts[i];
        const Vec2& b = pts[(i + 1) % n];
        const float dx = b.u - a.u;
        const float dy = b.v - a.v;
        s.lens[i] = std::sqrt(dx * dx + dy * dy);
        s.perim += s.lens[i];
    }
    for (std::uint32_t i = 0; i < n; ++i) {
        const Vec2& cur = pts[i];
        const Vec2& prev = pts[(i + n - 1) % n];
        const Vec2& next = pts[(i + 1) % n];
        const float ax = prev.u - cur.u;
        const float ay = prev.v - cur.v;
        const float bx = next.u - cur.u;
        const float by = next.v - cur.v;
        const float la = std::sqrt(ax * ax + ay * ay);
        const float lb = std::sqrt(bx * bx + by * by);
        if (la <= 1e-12f || lb <= 1e-12f) {
            s.angles[i] = 0.0f;
        } else {
            const float c = std::max(-1.0f, std::min(1.0f, (ax * bx + ay * by) / (la * lb)));
            s.angles[i] = std::acos(c);
        }
    }
    s.area = std::fabs(uvFaceSignedArea(mesh, f));
    s.valid = true;
    return s;
}

bool similarShape(const FaceShape& r, const FaceShape& c, float edgeTol, float areaTol, float angleTol)
{
    if (!r.valid || !c.valid || r.n != c.n) {
        return false;
    }
    if (r.perim <= 1e-10f && c.perim <= 1e-10f) {
        return true;
    }
    if (r.perim <= 1e-10f || c.perim <= 1e-10f) {
        return false;
    }
    const float maxArea = std::max(r.area, c.area);
    if (maxArea > 1e-12f && std::fabs(c.area - r.area) / maxArea > areaTol) {
        return false;
    }
    const float maxPerim = std::max(r.perim, c.perim);
    if (maxPerim > 1e-12f && std::fabs(c.perim - r.perim) / maxPerim > edgeTol) {
        return false;
    }
    const std::uint32_t n = r.n;
    auto edgeOk = [&](std::uint32_t ri, std::uint32_t ci) {
        const float rl = r.lens[ri];
        const float cl = c.lens[ci];
        const float ml = std::max(rl, cl);
        if (ml > 1e-12f && std::fabs(cl - rl) / ml > edgeTol) {
            return false;
        }
        return std::fabs(c.angles[ci] - r.angles[ri]) <= angleTol;
    };
    for (std::uint32_t shift = 0; shift < n; ++shift) {
        bool ok = true;
        for (std::uint32_t i = 0; i < n && ok; ++i) {
            const std::uint32_t j = (i + shift) % n;
            ok = edgeOk(i, j);
        }
        if (ok) {
            return true;
        }
    }
    for (std::uint32_t shift = 0; shift < n; ++shift) {
        bool ok = true;
        for (std::uint32_t i = 0; i < n && ok; ++i) {
            // 镜像：反向角序号匹配（顶点角 j = shift - i，进入边 j）
            const std::uint32_t vj = (shift + n - i) % n;
            const std::uint32_t ej = (vj + n - 1) % n;
            const float rl = r.lens[i];
            const float cl = c.lens[ej];
            const float ml = std::max(rl, cl);
            if (ml > 1e-12f && std::fabs(cl - rl) / ml > edgeTol) {
                ok = false;
            } else if (std::fabs(c.angles[vj] - r.angles[i]) > angleTol) {
                ok = false;
            }
        }
        if (ok) {
            return true;
        }
    }
    return false;
}

bool uvEdgeTo3dEndpoints(const Mesh& mesh, const UvTopology& topo, std::uint32_t uvEdge,
                         std::uint32_t& v0, std::uint32_t& v1)
{
    const UvEdge& e = topo.edge(uvEdge);
    for (const std::uint32_t f : e.faces) {
        const Face& fc = mesh.faces[f];
        bool hasA = false;
        bool hasB = false;
        std::uint32_t va = 0;
        std::uint32_t vb = 0;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const Corner& cn = mesh.corners[fc.firstCorner + k];
            if (cn.uv == e.a) {
                hasA = true;
                va = cn.vertex;
            }
            if (cn.uv == e.b) {
                hasB = true;
                vb = cn.vertex;
            }
        }
        if (hasA && hasB && va != vb) {
            v0 = va;
            v1 = vb;
            return true;
        }
    }
    return false;
}

} // namespace

ToolResult growSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!selectionSizesOk(mesh, topo, sel)) {
        resetSelection(mesh, topo, sel);
    }
    const SelMode mode = sel.mode;
    std::vector<std::uint8_t> mask = activeMaskOf(sel);
    const std::vector<std::uint8_t> orig = mask;
    int added = 0;
    if (mode == SelMode::Vertex) {
        for (std::uint32_t v = 0; v < orig.size(); ++v) {
            if (!orig[v]) continue;
            for (const std::uint32_t e : topo.vertexEdges(v)) {
                const UvEdge& ed = topo.edge(e);
                for (const std::uint32_t x : {ed.a, ed.b}) {
                    if (x < mask.size() && !mask[x]) { mask[x] = 1; ++added; }
                }
            }
        }
    } else if (mode == SelMode::Edge) {
        for (std::uint32_t e = 0; e < orig.size(); ++e) {
            if (!orig[e]) continue;
            const UvEdge& ed = topo.edge(e);
            for (const std::uint32_t x : {ed.a, ed.b}) {
                for (const std::uint32_t ne : topo.vertexEdges(x)) {
                    if (ne < mask.size() && !mask[ne]) { mask[ne] = 1; ++added; }
                }
            }
        }
    } else {
        std::vector<std::uint8_t> verts(mesh.uvs.size(), 0);
        for (std::uint32_t f = 0; f < orig.size(); ++f) {
            if (!orig[f]) continue;
            const Face& fc = mesh.faces[f];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                if (uv < verts.size()) verts[uv] = 1;
            }
        }
        for (std::uint32_t v = 0; v < verts.size(); ++v) {
            if (!verts[v]) continue;
            for (const std::uint32_t nf : topo.vertexFaces(v)) {
                if (nf < mask.size() && !mask[nf]) { mask[nf] = 1; ++added; }
            }
        }
    }
    if (added > 0) {
        applyActiveMask(mesh, topo, sel, mode, mask);
    }
    res.ok = true;
    res.changed = added;
    return res;
}

ToolResult shrinkSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!selectionSizesOk(mesh, topo, sel)) {
        resetSelection(mesh, topo, sel);
    }
    const SelMode mode = sel.mode;
    const std::vector<std::uint8_t> orig = activeMaskOf(sel);
    std::vector<std::uint8_t> mask = orig;
    int removed = 0;
    if (mode == SelMode::Vertex) {
        for (std::uint32_t v = 0; v < orig.size(); ++v) {
            if (!orig[v]) continue;
            bool boundary = false;
            for (const std::uint32_t e : topo.vertexEdges(v)) {
                const UvEdge& ed = topo.edge(e);
                const std::uint32_t nb = ed.a == v ? ed.b : ed.a;
                if (nb >= orig.size() || !orig[nb]) { boundary = true; break; }
            }
            if (boundary) { mask[v] = 0; ++removed; }
        }
    } else if (mode == SelMode::Edge) {
        for (std::uint32_t e = 0; e < orig.size(); ++e) {
            if (!orig[e]) continue;
            const UvEdge& ed = topo.edge(e);
            bool boundary = false;
            for (const std::uint32_t x : {ed.a, ed.b}) {
                for (const std::uint32_t ne : topo.vertexEdges(x)) {
                    if (ne >= orig.size() || !orig[ne]) { boundary = true; break; }
                }
                if (boundary) break;
            }
            if (boundary) { mask[e] = 0; ++removed; }
        }
    } else {
        for (std::uint32_t f = 0; f < orig.size(); ++f) {
            if (!orig[f]) continue;
            const Face& fc = mesh.faces[f];
            bool boundary = false;
            for (std::uint32_t k = 0; k < fc.cornerCount && !boundary; ++k) {
                const std::uint32_t e = topo.faceEdge(f, k);
                if (e == kInvalidIndex) continue;
                const UvEdge& ed = topo.edge(e);
                if (ed.faces.size() < 2) continue; // UV 边界边不参与缩小
                for (const std::uint32_t nf : ed.faces) {
                    if (nf >= orig.size() || !orig[nf]) { boundary = true; break; }
                }
            }
            if (boundary) { mask[f] = 0; ++removed; }
        }
    }
    if (removed > 0) {
        applyActiveMask(mesh, topo, sel, mode, mask);
    }
    res.ok = true;
    res.changed = removed;
    return res;
}

ToolResult selectBoundaryEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        if (topo.edge(e).boundary()) mask[e] = 1;
    }
    int count = 0;
    for (const std::uint8_t m : mask) count += m ? 1 : 0;
    if (count == 0) {
        res.error = "no UV boundary edge";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    res.islands = static_cast<int>(topo.islandCount());
    return res;
}

ToolResult selectFlippedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    int count = 0;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (uvFaceSignedArea(mesh, f) < -1e-9f) { mask[f] = 1; ++count; }
    }
    if (count == 0) {
        res.ok = true;
        res.changed = 0;
        applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    res.islands = static_cast<int>(topo.islandCount());
    return res;
}

namespace {

struct OverlapVec2d {
    double u = 0.0;
    double v = 0.0;
};

struct OverlapTri2D {
    std::uint32_t face = 0;
    OverlapVec2d a;
    OverlapVec2d b;
    OverlapVec2d c;
    double area = 0.0;
    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    double min0 = 0.0;
    double max0 = 0.0;
    double min1 = 0.0;
    double max1 = 0.0;
};

inline double overlapCross2d(const OverlapVec2d& o, const OverlapVec2d& a, const OverlapVec2d& b)
{
    return (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u);
}

inline double overlapDist2(const OverlapVec2d& a, const OverlapVec2d& b)
{
    const double du = b.u - a.u;
    const double dv = b.v - a.v;
    return du * du + dv * dv;
}

bool overlapPointInEarTri(const OverlapVec2d& p,
                          const OverlapVec2d& a,
                          const OverlapVec2d& b,
                          const OverlapVec2d& c)
{
    constexpr double kCoincidentSq = 1e-18;
    if (overlapDist2(p, a) <= kCoincidentSq || overlapDist2(p, b) <= kCoincidentSq
        || overlapDist2(p, c) <= kCoincidentSq) {
        return false;
    }
    const double c0 = overlapCross2d(a, b, p);
    const double c1 = overlapCross2d(b, c, p);
    const double c2 = overlapCross2d(c, a, p);
    constexpr double kEps = -1e-12;
    return c0 >= kEps && c1 >= kEps && c2 >= kEps;
}

bool triangulateFaceForOverlap(const Mesh& mesh, std::uint32_t faceIdx, std::vector<OverlapTri2D>& out)
{
    if (faceIdx >= mesh.faces.size()) {
        return false;
    }
    const Face& fc = mesh.faces[faceIdx];
    if (fc.cornerCount < 3 || fc.firstCorner >= mesh.corners.size()
        || static_cast<std::uint64_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
        return false;
    }

    std::vector<OverlapVec2d> poly;
    poly.reserve(fc.cornerCount);
    for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
        const std::uint32_t uvIdx = mesh.corners[fc.firstCorner + k].uv;
        if (uvIdx >= mesh.uvs.size()) {
            return false;
        }
        const Vec2& uv = mesh.uvs[uvIdx];
        if (!std::isfinite(uv.u) || !std::isfinite(uv.v)) {
            return false;
        }
        poly.push_back(OverlapVec2d{static_cast<double>(uv.u), static_cast<double>(uv.v)});
    }

    bool emitted = false;
    auto emitTri = [&](OverlapVec2d p0, OverlapVec2d p1, OverlapVec2d p2) {
        double area2 = overlapCross2d(p0, p1, p2);
        const double maxEdge2 = std::max({overlapDist2(p0, p1), overlapDist2(p1, p2), overlapDist2(p2, p0)});
        // 跳过零面积 / 共线 / 退化三角形，避免除零与误报
        if (maxEdge2 <= 1e-18 || std::fabs(area2) <= 1e-12 * std::max(1.0, maxEdge2)) {
            return;
        }
        // 统一归一化为 CCW，便于凸裁剪并自然兼容翻转面与正常面重叠
        if (area2 < 0.0) {
            std::swap(p1, p2);
            area2 = -area2;
        }
        OverlapTri2D tri;
        tri.face = faceIdx;
        tri.a = p0;
        tri.b = p1;
        tri.c = p2;
        tri.area = 0.5 * area2;
        tri.minU = std::min({p0.u, p1.u, p2.u});
        tri.maxU = std::max({p0.u, p1.u, p2.u});
        tri.minV = std::min({p0.v, p1.v, p2.v});
        tri.maxV = std::max({p0.v, p1.v, p2.v});
        out.push_back(tri);
        emitted = true;
    };

    if (poly.size() == 3) {
        emitTri(poly[0], poly[1], poly[2]);
        return emitted;
    }

    // 计算多边形有向面积（相对 poly[0] 平移消除大坐标精度损失）
    double polyArea2 = 0.0;
    for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
        polyArea2 += overlapCross2d(poly[0], poly[k], poly[k + 1]);
    }
    if (std::fabs(polyArea2) <= 1e-12) {
        // 退化或零净面积多边形（如自交蝴蝶结四边形）回退扇形三角化，子三角形各自受退化过滤保护
        for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
            emitTri(poly[0], poly[k], poly[k + 1]);
        }
        return emitted;
    }

    std::vector<std::size_t> idx(poly.size());
    for (std::size_t k = 0; k < poly.size(); ++k) {
        idx[k] = k;
    }
    if (polyArea2 < 0.0) {
        std::reverse(idx.begin(), idx.end());
    }

    // 耳切三角化（避免凹多边形扇形三角化产生错误外溢三角形）
    while (idx.size() > 3) {
        bool clipped = false;
        const std::size_t m = idx.size();
        for (std::size_t i = 0; i < m; ++i) {
            const OverlapVec2d& prev = poly[idx[(i + m - 1) % m]];
            const OverlapVec2d& curr = poly[idx[i]];
            const OverlapVec2d& next = poly[idx[(i + 1) % m]];
            if (overlapCross2d(prev, curr, next) <= 1e-12) {
                continue;
            }
            bool containsOther = false;
            for (std::size_t j = 0; j < m; ++j) {
                if (j == i || j == (i + m - 1) % m || j == (i + 1) % m) {
                    continue;
                }
                if (overlapPointInEarTri(poly[idx[j]], prev, curr, next)) {
                    containsOther = true;
                    break;
                }
            }
            if (!containsOther) {
                emitTri(prev, curr, next);
                idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));
                clipped = true;
                break;
            }
        }
        if (!clipped) {
            // 自交或极度退化多边形安全回退扇形
            for (std::size_t k = 1; k + 1 < idx.size(); ++k) {
                emitTri(poly[idx[0]], poly[idx[k]], poly[idx[k + 1]]);
            }
            return emitted;
        }
    }
    if (idx.size() == 3) {
        emitTri(poly[idx[0]], poly[idx[1]], poly[idx[2]]);
    }
    return emitted;
}

/// 严格 2D 三角形内部重叠判定：
/// 使用 Sutherland–Hodgman 精确求两个 CCW 三角形的凸交集多边形面积；
/// 仅当交集面积严格大于相对/绝对容差时判定重叠，彻底排除共边、共点、T 形边界接触误报。
bool trianglesStrictlyOverlap(const OverlapTri2D& t1, const OverlapTri2D& t2)
{
    const OverlapVec2d origin = t1.a;
    auto shift = [&](const OverlapVec2d& p) -> OverlapVec2d {
        return OverlapVec2d{p.u - origin.u, p.v - origin.v};
    };

    OverlapVec2d poly[8] = {OverlapVec2d{0.0, 0.0}, shift(t1.b), shift(t1.c)};
    int polyN = 3;

    const OverlapVec2d clipVerts[3] = {shift(t2.a), shift(t2.b), shift(t2.c)};
    for (int edge = 0; edge < 3; ++edge) {
        const OverlapVec2d& e0 = clipVerts[edge];
        const OverlapVec2d& e1 = clipVerts[(edge + 1) % 3];
        OverlapVec2d next[8];
        int nextN = 0;

        auto intersect = [&](const OverlapVec2d& s, const OverlapVec2d& e, double ds, double de) -> OverlapVec2d {
            const double denom = ds - de;
            double t = 0.0;
            if (std::fabs(denom) > 1e-30) {
                t = std::max(0.0, std::min(1.0, ds / denom));
            }
            return OverlapVec2d{s.u + t * (e.u - s.u), s.v + t * (e.v - s.v)};
        };

        for (int k = 0; k < polyN; ++k) {
            const OverlapVec2d& s = poly[k];
            const OverlapVec2d& e = poly[(k + 1) % polyN];
            const double ds = overlapCross2d(e0, e1, s);
            const double de = overlapCross2d(e0, e1, e);
            const bool inS = (ds >= 0.0);
            const bool inE = (de >= 0.0);
            if (inS && inE) {
                if (nextN < 8) next[nextN++] = e;
            } else if (inS && !inE) {
                if (nextN < 8) next[nextN++] = intersect(s, e, ds, de);
            } else if (!inS && inE) {
                if (nextN < 8) next[nextN++] = intersect(s, e, ds, de);
                if (nextN < 8) next[nextN++] = e;
            }
        }
        polyN = nextN;
        if (polyN < 3) {
            return false;
        }
        for (int k = 0; k < polyN; ++k) {
            poly[k] = next[k];
        }
    }

    double interArea2 = 0.0;
    for (int k = 1; k + 1 < polyN; ++k) {
        interArea2 += overlapCross2d(poly[0], poly[k], poly[k + 1]);
    }
    const double interArea = 0.5 * std::fabs(interArea2);
    const double minArea = std::min(t1.area, t2.area);
    const double areaTol = std::max(1e-11, minArea * 1e-5);
    return interArea > areaTol;
}

} // namespace

ToolResult selectOverlappingFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || topo.faceCount() != mesh.faces.size()) {
        res.error = "UV topology not ready";
        return res;
    }

    std::vector<OverlapTri2D> tris;
    tris.reserve(mesh.faces.size() * 2);
    std::size_t validFaceCount = 0;
    double gMinU = std::numeric_limits<double>::max();
    double gMaxU = std::numeric_limits<double>::lowest();
    double gMinV = std::numeric_limits<double>::max();
    double gMaxV = std::numeric_limits<double>::lowest();

    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::size_t before = tris.size();
        if (triangulateFaceForOverlap(mesh, f, tris)) {
            ++validFaceCount;
            for (std::size_t k = before; k < tris.size(); ++k) {
                gMinU = std::min(gMinU, tris[k].minU);
                gMaxU = std::max(gMaxU, tris[k].maxU);
                gMinV = std::min(gMinV, tris[k].minV);
                gMaxV = std::max(gMaxV, tris[k].maxV);
            }
        }
    }

    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    std::size_t markedFaces = 0;

    if (tris.size() >= 2) {
        const bool sweepV = (gMaxV - gMinV) > (gMaxU - gMinU);
        for (OverlapTri2D& t : tris) {
            if (sweepV) {
                t.min0 = t.minV;
                t.max0 = t.maxV;
                t.min1 = t.minU;
                t.max1 = t.maxU;
            } else {
                t.min0 = t.minU;
                t.max0 = t.maxU;
                t.min1 = t.minV;
                t.max1 = t.maxV;
            }
        }
        std::sort(tris.begin(), tris.end(), [](const OverlapTri2D& a, const OverlapTri2D& b) {
            return a.min0 < b.min0;
        });

        for (std::size_t i = 0; i < tris.size() && markedFaces < validFaceCount; ++i) {
            const OverlapTri2D& ti = tris[i];
            for (std::size_t j = i + 1; j < tris.size(); ++j) {
                const OverlapTri2D& tj = tris[j];
                // 扫描轴严格不相交（含仅边界相切），后续三角形 min0 更大，可直接终止内层循环
                if (tj.min0 >= ti.max0) {
                    break;
                }
                if (tj.max1 <= ti.min1 || ti.max1 <= tj.min1) {
                    continue;
                }
                if (ti.face == tj.face) {
                    continue;
                }
                if (mask[ti.face] && mask[tj.face]) {
                    continue;
                }
                if (trianglesStrictlyOverlap(ti, tj)) {
                    if (!mask[ti.face]) {
                        mask[ti.face] = 1;
                        ++markedFaces;
                    }
                    if (!mask[tj.face]) {
                        mask[tj.face] = 1;
                        ++markedFaces;
                    }
                    if (markedFaces >= validFaceCount) {
                        break;
                    }
                }
            }
        }
    }

    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = static_cast<int>(markedFaces);
    res.islands = static_cast<int>(topo.islandCount());
    return res;
}

ToolResult selectHardEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel, float angleDeg)
{
    ToolResult res;
    if (!topo.built() || topo.faceCount() != mesh.faces.size()) {
        res.error = "UV topology not ready";
        return res;
    }
    MeshTopology surface;
    surface.build(mesh);
    const float clamped = std::max(0.0f, std::min(179.0f, angleDeg));
    const double threshold = std::cos(static_cast<double>(clamped) * 3.14159265358979323846 / 180.0);
    std::vector<std::uint8_t> sharp(surface.edgeCount(), 0);
    for (std::uint32_t e = 0; e < surface.edgeCount(); ++e) {
        const MeshEdge& edge = surface.edge(e);
        if (edge.faces.size() != 2) continue;
        const Vec3 n0 = faceNewellNormal(mesh, edge.faces[0]);
        const Vec3 n1 = faceNewellNormal(mesh, edge.faces[1]);
        const double l0 = std::sqrt(static_cast<double>(n0.x) * n0.x + static_cast<double>(n0.y) * n0.y + static_cast<double>(n0.z) * n0.z);
        const double l1 = std::sqrt(static_cast<double>(n1.x) * n1.x + static_cast<double>(n1.y) * n1.y + static_cast<double>(n1.z) * n1.z);
        if (l0 <= 1e-12 || l1 <= 1e-12) continue;
        const double dot = (static_cast<double>(n0.x) * n1.x + static_cast<double>(n0.y) * n1.y + static_cast<double>(n0.z) * n1.z) / (l0 * l1);
        if (dot < threshold) sharp[e] = 1;
    }
    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    int count = 0;
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        if (topo.edge(e).a >= mesh.uvs.size() || topo.edge(e).b >= mesh.uvs.size()) continue;
        std::uint32_t v0 = 0;
        std::uint32_t v1 = 0;
        if (!uvEdgeTo3dEndpoints(mesh, topo, e, v0, v1)) continue;
        const std::uint32_t se = surface.findEdge(v0, v1);
        if (se != kInvalidIndex && se < sharp.size() && sharp[se]) {
            mask[e] = 1;
            ++count;
        }
    }
    if (count == 0) {
        res.error = "no hard edge above angle";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    res.islands = static_cast<int>(topo.islandCount());
    return res;
}


ToolResult selectSimilarFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel, float tolerance)
{
    ToolResult res;
    if (!selectionSizesOk(mesh, topo, sel)) {
        resetSelection(mesh, topo, sel);
    }
    std::vector<std::uint32_t> seeds;
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        for (std::uint32_t f = 0; f < sel.faces.size(); ++f) {
            if (sel.faces[f]) seeds.push_back(f);
        }
    } else {
        std::vector<std::uint8_t> seedFaces(mesh.faces.size(), 0);
        if (sel.mode == SelMode::Vertex) {
            for (std::uint32_t v = 0; v < sel.verts.size(); ++v) {
                if (!sel.verts[v]) continue;
                for (const std::uint32_t f : topo.vertexFaces(v)) {
                    if (f < seedFaces.size()) seedFaces[f] = 1;
                }
            }
        } else {
            for (std::uint32_t e = 0; e < sel.edges.size(); ++e) {
                if (!sel.edges[e]) continue;
                for (const std::uint32_t f : topo.edge(e).faces) {
                    if (f < seedFaces.size()) seedFaces[f] = 1;
                }
            }
        }
        for (std::uint32_t f = 0; f < seedFaces.size(); ++f) {
            if (seedFaces[f]) seeds.push_back(f);
        }
    }
    if (seeds.empty()) {
        res.error = "select a seed face first";
        return res;
    }
    const float tol = std::max(0.005f, std::min(0.80f, tolerance));
    const float edgeTol = tol;
    const float areaTol = (1.0f + tol) * (1.0f + tol) - 1.0f + 1e-6f;
    const float angleTol = std::max(3.0f * kPi / 180.0f, tol * kPi * 0.5f);
    std::vector<FaceShape> shapes(mesh.faces.size());
    std::vector<std::uint8_t> have(mesh.faces.size(), 0);
    auto ensureShape = [&](std::uint32_t f) -> const FaceShape& {
        if (!have[f]) {
            const Face& fc = mesh.faces[f];
            std::vector<Vec2> pts;
            bool okPts = true;
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                if (uv >= mesh.uvs.size()) {
                    okPts = false;
                    break;
                }
                pts.push_back(mesh.uvs[uv]);
            }
            if (okPts) shapes[f] = faceShapeOf(mesh, f, pts);
            have[f] = 1;
        }
        return shapes[f];
    };
    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    int count = 0;
    for (const std::uint32_t s : seeds) {
        if (s < mask.size() && !mask[s]) {
            mask[s] = 1;
            ++count;
        }
    }
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (mask[f]) continue;
        const FaceShape& cand = ensureShape(f);
        if (!cand.valid) continue;
        for (const std::uint32_t s : seeds) {
            const FaceShape& ref = ensureShape(s);
            if (ref.valid && ref.n == cand.n
                && similarShape(ref, cand, edgeTol, areaTol, angleTol)) {
                mask[f] = 1;
                ++count;
                break;
            }
        }
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    res.islands = static_cast<int>(topo.islandCount());
    return res;
}

// ---------------------------------------------------------------------------
// Batch 3: loop / shortest path / group seams / small shells / alignment
// ---------------------------------------------------------------------------

ToolResult selectEdgeLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "topology not ready";
        return res;
    }
    std::vector<std::uint32_t> seeds;
    if (sel.mode == SelMode::Edge) {
        for (std::uint32_t e = 0; e < sel.edges.size() && e < topo.edgeCount(); ++e) {
            if (sel.edges[e]) {
                seeds.push_back(e);
            }
        }
    }
    if (seeds.empty()) {
        const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
        for (const std::uint32_t uv : uvs) {
            const std::vector<std::uint32_t> es = topo.vertexEdges(uv);
            if (!es.empty()) {
                seeds.push_back(es.front());
            }
        }
    }
    if (seeds.empty()) {
        res.error = "select at least one UV edge or vertex";
        return res;
    }
    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    for (const std::uint32_t seed : seeds) {
        if (seed >= topo.edgeCount()) {
            continue;
        }
        for (const std::uint32_t e : edgeLoop(topo, seed)) {
            if (e < mask.size()) {
                mask[e] = 1;
            }
        }
    }
    int count = 0;
    for (const std::uint8_t v : mask) {
        count += v ? 1 : 0;
    }
    if (count == 0) {
        res.error = "no loop edges found";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectShortestPath(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "topology not ready";
        return res;
    }
    std::vector<std::uint32_t> nodes = selectedUvVertices(mesh, topo, sel);
    if (sel.mode == SelMode::Edge) {
        nodes.clear();
        for (std::uint32_t e = 0; e < sel.edges.size() && e < topo.edgeCount(); ++e) {
            if (!sel.edges[e]) {
                continue;
            }
            nodes.push_back(topo.edge(e).a);
            nodes.push_back(topo.edge(e).b);
        }
    }
    std::sort(nodes.begin(), nodes.end());
    nodes.erase(std::unique(nodes.begin(), nodes.end()), nodes.end());
    if (nodes.size() < 2) {
        res.error = "select at least two UV vertices or edges";
        return res;
    }
    // Farthest pair (in UV space) as path endpoints.
    std::uint32_t src = nodes.front();
    std::uint32_t dst = nodes.front();
    float best = -1.0f;
    for (const std::uint32_t a : nodes) {
        for (const std::uint32_t b : nodes) {
            if (a >= mesh.uvs.size() || b >= mesh.uvs.size()) {
                continue;
            }
            const float du = mesh.uvs[a].u - mesh.uvs[b].u;
            const float dv = mesh.uvs[a].v - mesh.uvs[b].v;
            const float d = du * du + dv * dv;
            if (d > best) {
                best = d;
                src = a;
                dst = b;
            }
        }
    }
    if (src == dst) {
        res.error = "path endpoints coincide";
        return res;
    }
    const std::size_t n = mesh.uvs.size();
    std::vector<float> dist(n, std::numeric_limits<float>::infinity());
    std::vector<std::uint32_t> prevEdge(n, kInvalidIndex);
    std::vector<std::uint32_t> prevVertex(n, kInvalidIndex);
    using Node = std::pair<float, std::uint32_t>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> queue;
    dist[src] = 0.0f;
    queue.push({0.0f, src});
    while (!queue.empty()) {
        const Node cur = queue.top();
        queue.pop();
        if (cur.first > dist[cur.second] + 1e-9f) {
            continue;
        }
        if (cur.second == dst) {
            break;
        }
        for (const std::uint32_t e : topo.vertexEdges(cur.second)) {
            if (e >= topo.edgeCount()) {
                continue;
            }
            const UvEdge& ue = topo.edge(e);
            const std::uint32_t next = (ue.a == cur.second) ? ue.b : ue.a;
            if (next != cur.second && (ue.a == cur.second || ue.b == cur.second)) {
                const float du = mesh.uvs[ue.a].u - mesh.uvs[ue.b].u;
                const float dv = mesh.uvs[ue.a].v - mesh.uvs[ue.b].v;
                const float w = std::max(std::sqrt(du * du + dv * dv), 1e-9f);
                if (dist[cur.second] + w < dist[next]) {
                    dist[next] = dist[cur.second] + w;
                    prevEdge[next] = e;
                    prevVertex[next] = cur.second;
                    queue.push({dist[next], next});
                }
            }
        }
    }
    if (prevEdge[dst] == kInvalidIndex) {
        res.error = "no UV path between endpoints";
        return res;
    }
    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    int count = 0;
    for (std::uint32_t v = dst; v != src && v != kInvalidIndex; v = prevVertex[v]) {
        const std::uint32_t e = prevEdge[v];
        if (e < mask.size() && !mask[e]) {
            mask[e] = 1;
            ++count;
        }
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult cutByGroups(Mesh& mesh, const UvTopology& topo, bool byMaterial, float angleDeg)
{
    (void)topo; // The split builds its own local UV topology on the working mesh.
    ToolResult res;
    if (mesh.faces.empty() || mesh.corners.empty()) {
        res.error = "empty mesh";
        return res;
    }
    MeshTopology surface;
    surface.build(mesh);
    UvTopology local;
    local.build(mesh);
    const float cosLimit = std::cos(angleDeg * kPi / 180.0f);
    // 是否携带真实平滑组数据（Max 桥接层读取的 smGroup 位掩码，任一面非 0）。
    bool hasSmoothingData = false;
    if (!byMaterial) {
        for (const Face& f : mesh.faces) {
            if (f.smoothing != 0) {
                hasSmoothingData = true;
                break;
            }
        }
        if (!hasSmoothingData) {
            res.note = "未包含有效平滑组数据，已回退按角度近似";
        }
    }
    std::vector<std::uint8_t> seen(local.edgeCount(), 0);
    std::vector<std::uint32_t> cutEdges;
    for (std::uint32_t e = 0; e < surface.edgeCount(); ++e) {
        const MeshEdge& me = surface.edge(e);
        if (me.faces.size() < 2) {
            continue;
        }
        const std::uint32_t f0 = me.faces[0];
        const std::uint32_t f1 = me.faces[1];
        bool cut = false;
        if (byMaterial) {
            cut = mesh.faces[f0].material != mesh.faces[f1].material;
        } else if (hasSmoothingData) {
            // 真实平滑组：无公共平滑组位（含任一侧为 0）即视为组边界。
            const std::uint32_t s0 = mesh.faces[f0].smoothing;
            const std::uint32_t s1 = mesh.faces[f1].smoothing;
            cut = (s0 == 0 || s1 == 0 || (s0 & s1) == 0);
        } else {
            const Vec3 n0 = faceNewellNormal(mesh, f0);
            const Vec3 n1 = faceNewellNormal(mesh, f1);
            const float l0 = std::sqrt(n0.x * n0.x + n0.y * n0.y + n0.z * n0.z);
            const float l1 = std::sqrt(n1.x * n1.x + n1.y * n1.y + n1.z * n1.z);
            if (l0 > 1e-9f && l1 > 1e-9f) {
                const float c = (n0.x * n1.x + n0.y * n1.y + n0.z * n1.z) / (l0 * l1);
                cut = c < cosLimit;
            }
        }
        if (!cut) {
            continue;
        }
        std::uint32_t a0 = 0, b0 = 0, a1 = 0, b1 = 0;
        if (!faceEdgeUvPair(mesh, f0, me.a, me.b, a0, b0)
            || !faceEdgeUvPair(mesh, f1, me.a, me.b, a1, b1)) {
            continue;
        }
        const std::uint32_t ue = local.findEdge(std::min(a0, b0), std::max(a0, b0));
        if (ue != kInvalidIndex && !seen[ue] && local.edge(ue).faces.size() >= 2) {
            seen[ue] = 1;
            cutEdges.push_back(ue);
        }
    }
    if (cutEdges.empty()) {
        res.error = byMaterial ? "no material boundary to cut"
                               : (hasSmoothingData ? "no smoothing group boundary to cut" : "no smoothing boundary to cut");
        return res;
    }
    const SplitResult sr = splitAlongUvEdges(mesh, local, cutEdges, nullptr);
    if (!sr.ok || sr.splitEdges == 0) {
        res.error = "split failed";
        return res;
    }
    res.ok = true;
    res.changed = static_cast<int>(sr.splitEdges);
    res.islands = static_cast<int>(sr.newUvVertices);
    return res;
}

namespace {

float islandUvArea(const Mesh& mesh, const UvTopology& topo, std::uint32_t island)
{
    float area = 0.0f;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (topo.faceIsland(f) == island) {
            area += std::fabs(uvFaceSignedArea(mesh, f));
        }
    }
    return area;
}

void translateUvs(Mesh& mesh, const std::vector<std::uint32_t>& uvs, float du, float dv)
{
    for (const std::uint32_t uv : uvs) {
        if (uv < mesh.uvs.size()) {
            mesh.uvs[uv].u += du;
            mesh.uvs[uv].v += dv;
        }
    }
}

} // namespace

ToolResult mergeSmallShells(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                            float areaRatio, int maxFaceCount)
{
    ToolResult res;
    if (!topo.built() || topo.islandCount() < 2) {
        res.error = "need at least two UV islands";
        return res;
    }

    // 记录初始作用范围内的面（用于多轮拓扑合并后追踪哪些壳在选区范围内）。
    const std::vector<std::uint32_t> initScope = scopeIslands(mesh, topo, sel);
    std::vector<std::uint8_t> initScopeMask(topo.islandCount(), 0);
    for (const std::uint32_t i : initScope) {
        if (i < initScopeMask.size()) {
            initScopeMask[i] = 1;
        }
    }
    std::vector<std::uint8_t> faceInScope(mesh.faces.size(), 0);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < initScopeMask.size() && initScopeMask[isl]) {
            faceInScope[f] = 1;
        }
    }

    MeshTopology surface;
    surface.build(mesh);

    UvTopology localTopo;
    localTopo.build(mesh);

    auto signedFaceArea = [](const std::vector<Vec2>& uvs, const Mesh& m, std::uint32_t f) -> double {
        if (f >= m.faces.size()) return 0.0;
        const Face& face = m.faces[f];
        if (face.cornerCount < 3 || static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount > m.corners.size()) {
            return 0.0;
        }
        const std::uint32_t u0 = m.corners[face.firstCorner].uv;
        if (u0 >= uvs.size()) return 0.0;
        const Vec2& p0 = uvs[u0];
        double area2 = 0.0;
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const std::uint32_t ua = m.corners[face.firstCorner + k].uv;
            const std::uint32_t ub = m.corners[face.firstCorner + k + 1].uv;
            if (ua >= uvs.size() || ub >= uvs.size()) continue;
            const Vec2& pa = uvs[ua];
            const Vec2& pb = uvs[ub];
            area2 += static_cast<double>(pa.u - p0.u) * static_cast<double>(pb.v - p0.v)
                   - static_cast<double>(pa.v - p0.v) * static_cast<double>(pb.u - p0.u);
        }
        return 0.5 * area2;
    };

    auto faceEdgeUvs = [](const Mesh& m, std::uint32_t f, std::uint32_t v0, std::uint32_t v1,
                          std::uint32_t& outUv0, std::uint32_t& outUv1) -> bool {
        if (f >= m.faces.size()) return false;
        const Face& face = m.faces[f];
        if (face.cornerCount < 3 || static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount > m.corners.size()) {
            return false;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& ca = m.corners[face.firstCorner + k];
            const Corner& cb = m.corners[face.firstCorner + (k + 1) % face.cornerCount];
            if (ca.vertex == v0 && cb.vertex == v1) {
                outUv0 = ca.uv;
                outUv1 = cb.uv;
                return true;
            }
            if (ca.vertex == v1 && cb.vertex == v0) {
                outUv0 = cb.uv;
                outUv1 = ca.uv;
                return true;
            }
        }
        return false;
    };

    int stitchedShells = 0;
    bool anyCornerWelded = false;
    std::size_t smallCandidatesFound = 0;

    // 阶段 1：按 3D 共享边关系迭代拼合碎壳（不要求配对边等长，采用无翻转相似变换 + 共享边界焊接）。
    const std::size_t maxPasses = localTopo.islandCount();
    for (std::size_t pass = 0; pass < maxPasses && localTopo.islandCount() >= 2; ++pass) {
        const std::size_t nIsl = localTopo.islandCount();
        std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, localTopo);
        std::vector<std::vector<std::uint32_t>> islFaces(nIsl);
        std::vector<float> areas(nIsl, 0.0f);
        std::vector<std::uint8_t> inScope(nIsl, 0);
        float maxArea = 0.0f;
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const std::uint32_t isl = localTopo.faceIsland(f);
            if (isl < nIsl) {
                islFaces[isl].push_back(f);
                if (faceInScope[f]) {
                    inScope[isl] = 1;
                }
            }
        }
        for (std::uint32_t i = 0; i < nIsl; ++i) {
            areas[i] = islandUvArea(mesh, localTopo, i);
            if (areas[i] > maxArea) {
                maxArea = areas[i];
            }
        }
        // 以最大壳面积为基准判定碎壳，避免大量碎壳拉低平均值导致全部漏判。
        const float limit = maxArea * std::max(0.01f, areaRatio);

        auto isSmall = [&](std::uint32_t i) -> bool {
            if (!inScope[i] || lists[i].empty() || islFaces[i].empty()) {
                return false;
            }
            if (areas[i] < limit) {
                return true;
            }
            if (maxFaceCount > 0 && static_cast<int>(islFaces[i].size()) <= maxFaceCount) {
                return true;
            }
            return false;
        };

        // 按面积从小到大尝试合并一个碎壳，每次成功即重建拓扑进入下一轮。
        std::vector<std::uint32_t> smallOrder;
        for (std::uint32_t i = 0; i < nIsl; ++i) {
            if (isSmall(i)) {
                smallOrder.push_back(i);
            }
        }
        if (pass == 0) {
            smallCandidatesFound = smallOrder.size();
        }
        std::sort(smallOrder.begin(), smallOrder.end(), [&](std::uint32_t a, std::uint32_t b) {
            return areas[a] < areas[b];
        });

        bool mergedOne = false;
        for (const std::uint32_t srcIsl : smallOrder) {
            struct SharedPair {
                std::uint32_t srcUv0 = kInvalidIndex;
                std::uint32_t srcUv1 = kInvalidIndex;
                std::uint32_t dstUv0 = kInvalidIndex;
                std::uint32_t dstUv1 = kInvalidIndex;
                double dstLen = 0.0;
            };
            std::unordered_map<std::uint32_t, std::vector<SharedPair>> byTarget;
            for (std::uint32_t e3 = 0; e3 < surface.edgeCount(); ++e3) {
                const MeshEdge& me = surface.edge(e3);
                if (me.faces.size() != 2) {
                    continue;
                }
                const std::uint32_t f0 = me.faces[0];
                const std::uint32_t f1 = me.faces[1];
                const std::uint32_t isl0 = localTopo.faceIsland(f0);
                const std::uint32_t isl1 = localTopo.faceIsland(f1);
                if (isl0 == isl1 || (isl0 != srcIsl && isl1 != srcIsl)) {
                    continue;
                }
                const std::uint32_t srcFace = (isl0 == srcIsl) ? f0 : f1;
                const std::uint32_t dstFace = (isl0 == srcIsl) ? f1 : f0;
                const std::uint32_t dstIsl = (isl0 == srcIsl) ? isl1 : isl0;
                if (dstIsl >= nIsl) {
                    continue;
                }
                // 目标壳应不小于当前碎壳（优先向大壳合并）。
                if (areas[dstIsl] + 1e-9f < areas[srcIsl] && islFaces[dstIsl].size() < islFaces[srcIsl].size()) {
                    continue;
                }
                std::uint32_t s0 = kInvalidIndex, s1 = kInvalidIndex;
                std::uint32_t d0 = kInvalidIndex, d1 = kInvalidIndex;
                if (!faceEdgeUvs(mesh, srcFace, me.a, me.b, s0, s1)
                    || !faceEdgeUvs(mesh, dstFace, me.a, me.b, d0, d1)) {
                    continue;
                }
                if (s0 >= mesh.uvs.size() || s1 >= mesh.uvs.size() || d0 >= mesh.uvs.size() || d1 >= mesh.uvs.size()) {
                    continue;
                }
                const Vec2& ps0 = mesh.uvs[s0];
                const Vec2& ps1 = mesh.uvs[s1];
                const Vec2& pd0 = mesh.uvs[d0];
                const Vec2& pd1 = mesh.uvs[d1];
                if (!std::isfinite(ps0.u) || !std::isfinite(ps0.v) || !std::isfinite(ps1.u) || !std::isfinite(ps1.v)
                    || !std::isfinite(pd0.u) || !std::isfinite(pd0.v) || !std::isfinite(pd1.u) || !std::isfinite(pd1.v)) {
                    continue;
                }
                const double sLen = std::hypot(static_cast<double>(ps1.u) - ps0.u, static_cast<double>(ps1.v) - ps0.v);
                const double dLen = std::hypot(static_cast<double>(pd1.u) - pd0.u, static_cast<double>(pd1.v) - pd0.v);
                if (sLen <= 1e-9 || dLen <= 1e-9) {
                    continue;
                }
                byTarget[dstIsl].push_back(SharedPair{s0, s1, d0, d1, dLen});
            }
            if (byTarget.empty()) {
                continue;
            }

            // 选最佳目标壳：优先非碎壳，其次共享目标边总长最长、其次目标壳面积更大。
            std::uint32_t bestTarget = kInvalidIndex;
            bool bestIsBig = false;
            double bestLenSum = -1.0;
            for (const auto& kv : byTarget) {
                const std::uint32_t tgt = kv.first;
                const bool tgtBig = !isSmall(tgt);
                double lenSum = 0.0;
                for (const SharedPair& sp : kv.second) {
                    lenSum += sp.dstLen;
                }
                if (bestTarget == kInvalidIndex
                    || (tgtBig && !bestIsBig)
                    || (tgtBig == bestIsBig && (lenSum > bestLenSum + 1e-9
                                                || (std::fabs(lenSum - bestLenSum) <= 1e-9 && areas[tgt] > areas[bestTarget])))) {
                    bestTarget = tgt;
                    bestIsBig = tgtBig;
                    bestLenSum = lenSum;
                }
            }
            if (bestTarget == kInvalidIndex) {
                continue;
            }
            const std::vector<SharedPair>& shared = byTarget[bestTarget];

            // 收集按目标边长加权的端点对应（同一 srcUv 取首次映射，避免 1 对多冲突）。
            std::unordered_map<std::uint32_t, std::pair<std::uint32_t, double>> corr;
            for (const SharedPair& sp : shared) {
                auto addCorr = [&](std::uint32_t sUv, std::uint32_t dUv, double w) {
                    auto it = corr.find(sUv);
                    if (it == corr.end()) {
                        corr.emplace(sUv, std::make_pair(dUv, w));
                    } else if (it->second.first == dUv) {
                        it->second.second += w;
                    }
                };
                addCorr(sp.srcUv0, sp.dstUv0, sp.dstLen);
                addCorr(sp.srcUv1, sp.dstUv1, sp.dstLen);
            }
            if (corr.size() < 2) {
                continue;
            }

            // 加权 2D 相似变换（旋转 + 正等比缩放 + 平移，不含镜像反射 → 绝不翻面）。
            double wSum = 0.0, csx = 0.0, csy = 0.0, cdx = 0.0, cdy = 0.0;
            for (const auto& kv : corr) {
                const Vec2& ps = mesh.uvs[kv.first];
                const Vec2& pd = mesh.uvs[kv.second.first];
                const double w = std::max(kv.second.second, 1e-6);
                wSum += w;
                csx += w * ps.u;
                csy += w * ps.v;
                cdx += w * pd.u;
                cdy += w * pd.v;
            }
            if (wSum <= 1e-12) {
                continue;
            }
            csx /= wSum;
            csy /= wSum;
            cdx /= wSum;
            cdy /= wSum;

            double cross = 0.0, dot = 0.0, normP = 0.0, normQ = 0.0;
            for (const auto& kv : corr) {
                const Vec2& ps = mesh.uvs[kv.first];
                const Vec2& pd = mesh.uvs[kv.second.first];
                const double w = std::max(kv.second.second, 1e-6);
                const double px = static_cast<double>(ps.u) - csx;
                const double py = static_cast<double>(ps.v) - csy;
                const double qx = static_cast<double>(pd.u) - cdx;
                const double qy = static_cast<double>(pd.v) - cdy;
                cross += w * (px * qy - py * qx);
                dot += w * (px * qx + py * qy);
                normP += w * (px * px + py * py);
                normQ += w * (qx * qx + qy * qy);
            }
            if (normP <= 1e-18 || normQ <= 1e-18) {
                continue;
            }
            const double theta = std::atan2(cross, dot);
            double scale = std::sqrt(normQ / normP);
            scale = std::max(0.05, std::min(20.0, scale));
            if (!std::isfinite(theta) || !std::isfinite(scale) || scale <= 0.0) {
                continue;
            }
            const double c = std::cos(theta);
            const double s = std::sin(theta);

            // 预记录 srcIsl 每个面的原始有向面积符号，用于翻面保护。
            std::vector<double> origAreas;
            origAreas.reserve(islFaces[srcIsl].size());
            for (const std::uint32_t f : islFaces[srcIsl]) {
                origAreas.push_back(signedFaceArea(mesh.uvs, mesh, f));
            }

            std::vector<Vec2> work = mesh.uvs;
            bool finiteOk = true;
            for (const std::uint32_t uv : lists[srcIsl]) {
                const double px = static_cast<double>(mesh.uvs[uv].u) - csx;
                const double py = static_cast<double>(mesh.uvs[uv].v) - csy;
                const double nx = scale * (c * px - s * py) + cdx;
                const double ny = scale * (s * px + c * py) + cdy;
                if (!std::isfinite(nx) || !std::isfinite(ny)) {
                    finiteOk = false;
                    break;
                }
                work[uv] = Vec2{static_cast<float>(nx), static_cast<float>(ny)};
            }
            if (!finiteOk) {
                continue;
            }

            // 尝试将全部共享边界端点吸附到目标壳对应顶点并校验无翻转；若多边不等比引起翻转则退化为仅焊接最长共享边。
            auto checkNoFlip = [&](const std::vector<Vec2>& cand) -> bool {
                for (std::size_t fi = 0; fi < islFaces[srcIsl].size(); ++fi) {
                    const double a0 = origAreas[fi];
                    if (std::fabs(a0) <= 1e-10) {
                        continue;
                    }
                    const double a1 = signedFaceArea(cand, mesh, islFaces[srcIsl][fi]);
                    if (!std::isfinite(a1) || a0 * a1 <= 0.0) {
                        return false;
                    }
                }
                return true;
            };

            std::vector<std::pair<std::uint32_t, std::uint32_t>> weldMap;
            std::vector<Vec2> snappedAll = work;
            for (const auto& kv : corr) {
                snappedAll[kv.first] = snappedAll[kv.second.first];
            }
            if (checkNoFlip(snappedAll)) {
                work = std::move(snappedAll);
                for (const auto& kv : corr) {
                    weldMap.emplace_back(kv.first, kv.second.first);
                }
            } else {
                // 退化：以最长共享单边重新计算精确相似变换并焊接该边两端点（保证零翻转、零 NaN）。
                const SharedPair* bestEdge = &shared[0];
                for (const SharedPair& sp : shared) {
                    if (sp.dstLen > bestEdge->dstLen) {
                        bestEdge = &sp;
                    }
                }
                const Vec2& ps0 = mesh.uvs[bestEdge->srcUv0];
                const Vec2& ps1 = mesh.uvs[bestEdge->srcUv1];
                const Vec2& pd0 = mesh.uvs[bestEdge->dstUv0];
                const Vec2& pd1 = mesh.uvs[bestEdge->dstUv1];
                const double sdx = static_cast<double>(ps1.u) - ps0.u;
                const double sdy = static_cast<double>(ps1.v) - ps0.v;
                const double ddx = static_cast<double>(pd1.u) - pd0.u;
                const double ddy = static_cast<double>(pd1.v) - pd0.v;
                const double sLen = std::hypot(sdx, sdy);
                const double dLen = std::hypot(ddx, ddy);
                if (sLen <= 1e-9 || dLen <= 1e-9) {
                    continue;
                }
                const double eScale = std::max(0.05, std::min(20.0, dLen / sLen));
                const double eTheta = std::atan2(ddy, ddx) - std::atan2(sdy, sdx);
                const double ec = std::cos(eTheta);
                const double es = std::sin(eTheta);
                work = mesh.uvs;
                for (const std::uint32_t uv : lists[srcIsl]) {
                    const double px = static_cast<double>(mesh.uvs[uv].u) - ps0.u;
                    const double py = static_cast<double>(mesh.uvs[uv].v) - ps0.v;
                    work[uv] = Vec2{static_cast<float>(eScale * (ec * px - es * py) + pd0.u),
                                    static_cast<float>(eScale * (es * px + ec * py) + pd0.v)};
                }
                work[bestEdge->srcUv0] = pd0;
                work[bestEdge->srcUv1] = pd1;
                if (!checkNoFlip(work)) {
                    continue;
                }
                weldMap.emplace_back(bestEdge->srcUv0, bestEdge->dstUv0);
                weldMap.emplace_back(bestEdge->srcUv1, bestEdge->dstUv1);
            }

            // 提交本次碎壳合并：写回坐标、焊接角索引、重建局部拓扑。
            mesh.uvs = std::move(work);
            std::unordered_map<std::uint32_t, std::uint32_t> remap;
            for (const auto& wm : weldMap) {
                if (wm.first != wm.second) {
                    remap[wm.first] = wm.second;
                }
            }
            for (Corner& corner : mesh.corners) {
                auto it = remap.find(corner.uv);
                if (it != remap.end()) {
                    corner.uv = it->second;
                    anyCornerWelded = true;
                }
            }
            localTopo.build(mesh);
            ++stitchedShells;
            mergedOne = true;
            break;
        }
        if (!mergedOne) {
            break;
        }
    }

    // 若发生了角焊接，压缩未引用 UV 顶点并重建局部拓扑。
    if (anyCornerWelded) {
        std::vector<std::uint32_t> newIdx(mesh.uvs.size(), kInvalidIndex);
        std::vector<Vec2> compacted;
        compacted.reserve(mesh.uvs.size());
        for (Corner& corner : mesh.corners) {
            if (corner.uv >= mesh.uvs.size()) {
                continue;
            }
            if (newIdx[corner.uv] == kInvalidIndex) {
                newIdx[corner.uv] = static_cast<std::uint32_t>(compacted.size());
                compacted.push_back(mesh.uvs[corner.uv]);
            }
            corner.uv = newIdx[corner.uv];
        }
        mesh.uvs = std::move(compacted);
        localTopo.build(mesh);
    }

    // 阶段 2（兜底）：对没有 3D 共享边邻居的纯断开碎壳，保留平移贴合到最近大壳边界的行为。
    int movedFallback = 0;
    if (localTopo.islandCount() >= 2) {
        const std::size_t nIsl = localTopo.islandCount();
        const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, localTopo);
        std::vector<UvBox> boxes(nIsl);
        std::vector<float> areas(nIsl, 0.0f);
        std::vector<std::uint8_t> inScope(nIsl, 0);
        std::vector<int> faceCounts(nIsl, 0);
        float maxArea = 0.0f;
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const std::uint32_t isl = localTopo.faceIsland(f);
            if (isl < nIsl) {
                ++faceCounts[isl];
                if (faceInScope[f]) {
                    inScope[isl] = 1;
                }
            }
        }
        for (std::uint32_t i = 0; i < nIsl; ++i) {
            boxes[i] = boxOf(mesh, lists[i]);
            areas[i] = islandUvArea(mesh, localTopo, i);
            if (areas[i] > maxArea) {
                maxArea = areas[i];
            }
        }
        const float limit = maxArea * std::max(0.01f, areaRatio);
        for (std::uint32_t i = 0; i < nIsl; ++i) {
            const bool smallByArea = areas[i] < limit;
            const bool smallByFace = (maxFaceCount > 0 && faceCounts[i] <= maxFaceCount);
            if (!inScope[i] || (!smallByArea && !smallByFace) || !boxes[i].valid || lists[i].empty()) {
                continue;
            }
            if (smallCandidatesFound == 0) {
                ++smallCandidatesFound;
            }
            float bestD = std::numeric_limits<float>::infinity();
            std::uint32_t best = kInvalidIndex;
            for (std::uint32_t j = 0; j < nIsl; ++j) {
                if (j == i || areas[j] < limit || !boxes[j].valid) {
                    continue;
                }
                const float du = boxes[i].centerU() - boxes[j].centerU();
                const float dv = boxes[i].centerV() - boxes[j].centerV();
                const float d = du * du + dv * dv;
                if (d < bestD) {
                    bestD = d;
                    best = j;
                }
            }
            // 若因 maxFaceCount 触发或阈值 >= 1 导致无 >= limit 的壳，则回退到更大的壳中距离最近者。
            if (best == kInvalidIndex) {
                for (std::uint32_t j = 0; j < nIsl; ++j) {
                    if (j == i || !boxes[j].valid || areas[j] <= areas[i] + 1e-9f) {
                        continue;
                    }
                    const float du = boxes[i].centerU() - boxes[j].centerU();
                    const float dv = boxes[i].centerV() - boxes[j].centerV();
                    const float d = du * du + dv * dv;
                    if (d < bestD) {
                        bestD = d;
                        best = j;
                    }
                }
            }
            if (best == kInvalidIndex) {
                continue;
            }
            const float targetU = boxes[best].maxU + boxes[i].spanU() * 0.5f + 1e-4f;
            const float du = targetU - boxes[i].centerU();
            const float dv = boxes[best].centerV() - boxes[i].centerV();
            translateUvs(mesh, lists[i], du, dv);
            ++movedFallback;
        }
    }

    const int totalChanged = stitchedShells + movedFallback;
    if (totalChanged == 0) {
        const std::size_t nIsl = localTopo.islandCount();
        std::vector<std::uint8_t> inScope(nIsl, 0);
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const std::uint32_t isl = localTopo.faceIsland(f);
            if (isl < nIsl && faceInScope[f]) {
                inScope[isl] = 1;
            }
        }
        std::size_t scopedCount = 0;
        float maxGlobalArea = 0.0f;
        float minScopedArea = std::numeric_limits<float>::infinity();
        for (std::uint32_t i = 0; i < nIsl; ++i) {
            const float a = islandUvArea(mesh, localTopo, i);
            if (a > maxGlobalArea) {
                maxGlobalArea = a;
            }
            if (inScope[i]) {
                ++scopedCount;
                if (a < minScopedArea) {
                    minScopedArea = a;
                }
            }
        }
        char buf[256] = {};
        if (smallCandidatesFound > 0) {
            std::snprintf(buf, sizeof(buf),
                          u8"找到 %zu 个碎壳但未能合并（可能因退化 UV、无有效目标大壳或防翻转保护；共 %zu 壳）",
                          smallCandidatesFound, nIsl);
        } else {
            const float minPct = (maxGlobalArea > 1e-12f && std::isfinite(minScopedArea))
                                     ? (minScopedArea / maxGlobalArea * 100.0f)
                                     : 100.0f;
            const float thrPct = std::max(0.01f, areaRatio) * 100.0f;
            if (scopedCount < nIsl) {
                std::snprintf(buf, sizeof(buf),
                              u8"无满足条件的碎壳（选区 %zu/%zu 壳，最小壳占最大壳 %.1f%%，当前阈值 %.0f%%）",
                              scopedCount, nIsl, static_cast<double>(minPct), static_cast<double>(thrPct));
            } else {
                std::snprintf(buf, sizeof(buf),
                              u8"无满足条件的碎壳（共 %zu 壳，最小壳占最大壳 %.1f%%，当前阈值 %.0f%%）",
                              nIsl, static_cast<double>(minPct), static_cast<double>(thrPct));
            }
        }
        res.error = buf;
        return res;
    }
    res.ok = true;
    res.changed = totalChanged;
    res.islands = static_cast<int>(localTopo.islandCount());
    return res;
}

ToolResult linearAlign(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    (void)topo;
    ToolResult res;
    const std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.size() < 3) {
        res.error = "need at least three UV vertices";
        return res;
    }
    Vec2 c{0.0f, 0.0f};
    for (const std::uint32_t uv : uvs) {
        c.u += mesh.uvs[uv].u;
        c.v += mesh.uvs[uv].v;
    }
    c.u /= static_cast<float>(uvs.size());
    c.v /= static_cast<float>(uvs.size());
    float xx = 0.0f, xy = 0.0f, yy = 0.0f;
    for (const std::uint32_t uv : uvs) {
        const float dx = mesh.uvs[uv].u - c.u;
        const float dy = mesh.uvs[uv].v - c.v;
        xx += dx * dx;
        xy += dx * dy;
        yy += dy * dy;
    }
    // Principal eigenvector of [[xx,xy],[xy,yy]].
    float ax = 1.0f, ay = 0.0f;
    if (std::fabs(xy) > 1e-12f) {
        const float theta = 0.5f * std::atan2(2.0f * xy, xx - yy);
        ax = std::cos(theta);
        ay = std::sin(theta);
    } else if (yy > xx) {
        ax = 0.0f;
        ay = 1.0f;
    }
    for (const std::uint32_t uv : uvs) {
        const float dx = mesh.uvs[uv].u - c.u;
        const float dy = mesh.uvs[uv].v - c.v;
        const float t = dx * ax + dy * ay;
        mesh.uvs[uv] = Vec2{c.u + t * ax, c.v + t * ay};
    }
    res.ok = true;
    res.changed = static_cast<int>(uvs.size());
    return res;
}

ToolResult alignShellsToShell(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.size() < 2) {
        res.error = "select at least two UV islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    const std::vector<std::uint32_t>& refUvs = lists[islands.front()];
    const UvBox ref = boxOf(mesh, refUvs);
    if (!ref.valid) {
        res.error = "invalid reference island";
        return res;
    }
    const float refSU = std::max(ref.spanU(), 1e-6f);
    const float refSV = std::max(ref.spanV(), 1e-6f);
    int aligned = 0;
    for (std::size_t k = 1; k < islands.size(); ++k) {
        const std::uint32_t isl = islands[k];
        const std::vector<std::uint32_t>& uvs = lists[isl];
        if (uvs.empty()) {
            continue;
        }
        const UvBox box = boxOf(mesh, uvs);
        const float cx = box.centerU();
        const float cy = box.centerV();
        float bestScore = std::numeric_limits<float>::infinity();
        int bestQuarter = 0;
        for (int q = 0; q < 4; ++q) {
            const float su = (q % 2 == 0) ? box.spanU() : box.spanV();
            const float sv = (q % 2 == 0) ? box.spanV() : box.spanU();
            const float score = std::fabs(su - refSU) / refSU + std::fabs(sv - refSV) / refSV;
            if (score < bestScore) {
                bestScore = score;
                bestQuarter = q;
            }
        }
        const float ang = bestQuarter * 0.5f * kPi;
        const float ca = std::cos(ang);
        const float sa = std::sin(ang);
        const float du = ref.centerU() - cx;
        const float dv = ref.centerV() - cy;
        for (std::size_t i = 0; i < uvs.size(); ++i) {
            const std::uint32_t uv = uvs[i];
            const float x = mesh.uvs[uv].u - cx;
            const float y = mesh.uvs[uv].v - cy;
            mesh.uvs[uv] = Vec2{ref.centerU() + x * ca - y * sa, ref.centerV() + x * sa + y * ca};
        }
        // The rotation above already centers the island on the reference box.
        (void)du;
        (void)dv;
        ++aligned;
    }
    if (aligned == 0) {
        res.error = "no islands aligned";
        return res;
    }
    res.ok = true;
    res.changed = aligned;
    res.islands = static_cast<int>(islands.size());
    return res;
}

ToolResult copyUdim(Mesh& mesh, const UvTopology& topo, const Selection& sel, int du, int dv)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "topology not ready";
        return res;
    }
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.empty()) {
        res.error = "no UV islands to copy";
        return res;
    }
    std::vector<std::uint8_t> picked(topo.islandCount(), 0);
    for (const std::uint32_t isl : islands) {
        if (isl < picked.size()) {
            picked[isl] = 1;
        }
    }
    std::vector<std::uint32_t> faces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < picked.size() && picked[isl]) {
            faces.push_back(f);
        }
    }
    if (faces.empty()) {
        res.error = "no faces to copy";
        return res;
    }
    const std::size_t originalFaces = mesh.faces.size();
    for (const std::uint32_t f : faces) {
        const Face& fc = mesh.faces[f];
        const std::uint32_t first = static_cast<std::uint32_t>(mesh.corners.size());
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const Corner& c = mesh.corners[fc.firstCorner + k];
            if (c.uv >= mesh.uvs.size()) {
                continue;
            }
            Vec2 uv = mesh.uvs[c.uv];
            uv.u += static_cast<float>(du);
            uv.v += static_cast<float>(dv);
            const std::uint32_t newUv = mesh.addUv(uv);
            mesh.corners.push_back(Corner{c.vertex, newUv});
        }
        Face nf;
        nf.firstCorner = first;
        nf.cornerCount = fc.cornerCount;
        nf.material = fc.material;
        nf.smoothing = fc.smoothing;
        mesh.faces.push_back(nf);
        res.appendedFaceSources.push_back(f); // 记录源面，供 3ds Max 侧克隆几何面
    }
    res.ok = true;
    res.changed = static_cast<int>(mesh.faces.size() - originalFaces);
    res.islands = static_cast<int>(islands.size());
    return res;
}

ToolResult snapShellsAdjacent(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.size() < 2) {
        res.error = "select at least two UV islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    std::vector<std::pair<float, std::uint32_t>> order;
    for (const std::uint32_t isl : islands) {
        const UvBox box = boxOf(mesh, lists[isl]);
        if (box.valid) {
            order.emplace_back(box.minU, isl);
        }
    }
    std::sort(order.begin(), order.end());
    float cursor = order.front().first;
    int moved = 0;
    for (const auto& item : order) {
        const UvBox box = boxOf(mesh, lists[item.second]);
        const float du = cursor - box.minU;
        if (std::fabs(du) > 1e-7f) {
            translateUvs(mesh, lists[item.second], du, 0.0f);
            ++moved;
        }
        cursor += box.spanU();
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(islands.size());
    return res;
}

ToolResult invertPinnedUvs(const Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           std::vector<std::uint8_t>& pinned)
{
    ToolResult res;
    pinned.resize(mesh.uvs.size(), 0);
    std::vector<std::uint32_t> uvs = scopeUvs(mesh, topo, sel);
    if (uvs.empty()) {
        res.error = "no UV vertex to invert pin";
        return res;
    }
    std::sort(uvs.begin(), uvs.end());
    uvs.erase(std::unique(uvs.begin(), uvs.end()), uvs.end());
    int toggled = 0;
    for (const std::uint32_t uv : uvs) {
        if (uv < pinned.size()) {
            pinned[uv] = pinned[uv] ? 0 : 1;
            ++toggled;
        }
    }
    res.ok = true;
    res.changed = toggled;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    return res;
}

ToolResult gatherShells(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.size() < 2) {
        res.error = "gather shells needs at least 2 islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    struct Item {
        std::uint32_t id = 0;
        UvBox box;
        float destMinU = 0.0f;
        float destMinV = 0.0f;
    };
    std::vector<Item> items;
    items.reserve(islands.size());
    UvBox all;
    float totalArea = 0.0f;
    float maxW = 0.0f;
    float spanSum = 0.0f;
    for (const std::uint32_t id : islands) {
        if (id >= lists.size() || lists[id].empty()) {
            continue;
        }
        const UvBox b = boxOf(mesh, lists[id]);
        if (!b.valid) {
            continue;
        }
        items.push_back(Item{id, b, 0.0f, 0.0f});
        all.expand(Vec2{b.minU, b.minV});
        all.expand(Vec2{b.maxU, b.maxV});
        const float w = std::max(0.0f, b.spanU());
        const float h = std::max(0.0f, b.spanV());
        totalArea += w * h;
        maxW = std::max(maxW, w);
        spanSum += std::max(w, h);
    }
    if (items.size() < 2) {
        res.error = "gather shells needs at least 2 islands";
        return res;
    }

    const float avgSpan = spanSum / static_cast<float>(items.size());
    const float gap = std::max(0.002f, std::min(0.02f, 0.04f * avgSpan));
    const float targetRowW = std::max(maxW, std::sqrt(std::max(totalArea, 1e-6f)) * 1.15f);

    std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) {
        const float ha = a.box.spanV();
        const float hb = b.box.spanV();
        if (std::fabs(ha - hb) > 1e-6f) {
            return ha > hb;
        }
        return a.id < b.id;
    });

    float curU = 0.0f;
    float curV = 0.0f;
    float rowH = 0.0f;
    float clusterMaxU = 0.0f;
    float clusterMaxV = 0.0f;
    for (Item& it : items) {
        const float w = std::max(0.0f, it.box.spanU());
        const float h = std::max(0.0f, it.box.spanV());
        if (curU > 0.0f && curU + w > targetRowW) {
            curU = 0.0f;
            curV += rowH + gap;
            rowH = 0.0f;
        }
        it.destMinU = curU;
        it.destMinV = curV;
        curU += w + gap;
        rowH = std::max(rowH, h);
        clusterMaxU = std::max(clusterMaxU, it.destMinU + w);
        clusterMaxV = std::max(clusterMaxV, it.destMinV + h);
    }

    const float shiftU = all.centerU() - 0.5f * clusterMaxU;
    const float shiftV = all.centerV() - 0.5f * clusterMaxV;
    int moved = 0;
    for (const Item& it : items) {
        const float du = (it.destMinU + shiftU) - it.box.minU;
        const float dv = (it.destMinV + shiftV) - it.box.minV;
        if (std::isfinite(du) && std::isfinite(dv) && (std::fabs(du) > kEps || std::fabs(dv) > kEps)) {
            translateUvs(mesh, lists[it.id], du, dv);
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(items.size());
    return res;
}

ToolResult stackAndOrientShells(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.empty()) {
        res.error = "no UV island to stack and orient";
        return res;
    }
    const ToolResult rOrient = orientIslands(mesh, topo, sel, OrientAxis::Auto);
    if (!rOrient.ok) {
        return rOrient;
    }
    const ToolResult rStack = stackIslands(mesh, topo, sel);
    if (!rStack.ok) {
        return rStack;
    }
    res.ok = true;
    res.changed = std::max(rOrient.changed, rStack.changed);
    res.islands = rStack.islands;
    return res;
}

ToolResult unstackShells(Mesh& mesh, const UvTopology& topo, const Selection& sel, float gap)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.size() < 2) {
        res.error = "unstack shells needs at least 2 islands";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    struct Item {
        std::uint32_t id = 0;
        UvBox box;
    };
    std::vector<Item> items;
    items.reserve(islands.size());
    for (const std::uint32_t id : islands) {
        if (id < lists.size() && !lists[id].empty()) {
            const UvBox b = boxOf(mesh, lists[id]);
            if (b.valid) {
                items.push_back(Item{id, b});
            }
        }
    }
    if (items.size() < 2) {
        res.error = "unstack shells needs at least 2 islands";
        return res;
    }

    const std::size_t n = items.size();
    std::vector<std::size_t> parent(n);
    std::iota(parent.begin(), parent.end(), 0);
    auto findRoot = [&](std::size_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&](std::size_t a, std::size_t b) {
        const std::size_t ra = findRoot(a);
        const std::size_t rb = findRoot(b);
        if (ra != rb) {
            parent[rb] = ra;
        }
    };

    for (std::size_t i = 0; i < n; ++i) {
        const UvBox& a = items[i].box;
        const float wa = std::max(0.0f, a.spanU());
        const float ha = std::max(0.0f, a.spanV());
        const float areaA = wa * ha;
        for (std::size_t j = i + 1; j < n; ++j) {
            const UvBox& b = items[j].box;
            const float wb = std::max(0.0f, b.spanU());
            const float hb = std::max(0.0f, b.spanV());
            const float areaB = wb * hb;
            const float ovU = std::min(a.maxU, b.maxU) - std::max(a.minU, b.minU);
            const float ovV = std::min(a.maxV, b.maxV) - std::max(a.minV, b.minV);
            const bool boxesTouch = (ovU > -1e-5f && ovV > -1e-5f);
            bool stacked = false;
            if (boxesTouch) {
                const float interArea = std::max(0.0f, ovU) * std::max(0.0f, ovV);
                const float minArea = std::min(areaA, areaB);
                if (minArea > 1e-9f && (interArea / minArea) >= 0.45f) {
                    stacked = true;
                } else {
                    const float tolU = 0.25f * std::max(wa, wb) + 1e-4f;
                    const float tolV = 0.25f * std::max(ha, hb) + 1e-4f;
                    if (std::fabs(a.centerU() - b.centerU()) <= tolU
                        && std::fabs(a.centerV() - b.centerV()) <= tolV) {
                        stacked = true;
                    }
                }
            }
            if (stacked) {
                unite(i, j);
            }
        }
    }

    std::unordered_map<std::size_t, std::vector<std::size_t>> clusters;
    for (std::size_t i = 0; i < n; ++i) {
        clusters[findRoot(i)].push_back(i);
    }

    int moved = 0;
    for (auto& kv : clusters) {
        std::vector<std::size_t>& grp = kv.second;
        if (grp.size() < 2) {
            continue;
        }
        std::sort(grp.begin(), grp.end(), [&](std::size_t a, std::size_t b) {
            return items[a].id < items[b].id;
        });
        float spanSum = 0.0f;
        for (const std::size_t idx : grp) {
            spanSum += std::max(items[idx].box.spanU(), items[idx].box.spanV());
        }
        const float avgSpan = spanSum / static_cast<float>(grp.size());
        const float pad = (gap > 0.0f) ? std::max(gap, 0.02f * avgSpan) : std::max(0.01f, 0.04f * avgSpan);
        const float baseU = items[grp[0]].box.minU;
        const float baseV = items[grp[0]].box.minV;

        if (grp.size() <= 4) {
            float curU = baseU;
            for (std::size_t k = 0; k < grp.size(); ++k) {
                const Item& it = items[grp[k]];
                const float du = curU - it.box.minU;
                const float dv = baseV - it.box.minV;
                if (std::isfinite(du) && std::isfinite(dv) && (std::fabs(du) > kEps || std::fabs(dv) > kEps)) {
                    translateUvs(mesh, lists[it.id], du, dv);
                    ++moved;
                }
                curU += std::max(0.0f, it.box.spanU()) + pad;
            }
        } else {
            const std::size_t cols = static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(grp.size()))));
            float curU = baseU;
            float curV = baseV;
            float rowH = 0.0f;
            for (std::size_t k = 0; k < grp.size(); ++k) {
                if (k > 0 && (k % cols) == 0) {
                    curU = baseU;
                    curV += rowH + pad;
                    rowH = 0.0f;
                }
                const Item& it = items[grp[k]];
                const float du = curU - it.box.minU;
                const float dv = curV - it.box.minV;
                if (std::isfinite(du) && std::isfinite(dv) && (std::fabs(du) > kEps || std::fabs(dv) > kEps)) {
                    translateUvs(mesh, lists[it.id], du, dv);
                    ++moved;
                }
                curU += std::max(0.0f, it.box.spanU()) + pad;
                rowH = std::max(rowH, std::max(0.0f, it.box.spanV()));
            }
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(items.size());
    if (moved == 0) {
        res.note = u8"未检测到重叠或堆叠的 UV 壳";
    }
    return res;
}

ToolResult randomizeShells(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           float maxOffset, float maxRotDeg, std::uint32_t seed)
{
    ToolResult res;
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.empty()) {
        res.error = "no UV island to randomize";
        return res;
    }
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);
    struct Item {
        std::uint32_t id = 0;
        UvBox box;
    };
    std::vector<Item> items;
    items.reserve(islands.size());
    UvBox all;
    for (const std::uint32_t id : islands) {
        if (id < lists.size() && !lists[id].empty()) {
            const UvBox b = boxOf(mesh, lists[id]);
            if (b.valid) {
                items.push_back(Item{id, b});
                all.expand(Vec2{b.minU, b.minV});
                all.expand(Vec2{b.maxU, b.maxV});
            }
        }
    }
    if (items.empty()) {
        res.error = "no UV island to randomize";
        return res;
    }

    const float refSpan = std::max(0.25f, std::min(2.0f, std::max(all.spanU(), all.spanV())));
    const float effOffset = std::min(0.25f, std::max(0.0f, maxOffset)) * refSpan;
    const float effRotRad = std::min(45.0f, std::max(0.0f, maxRotDeg)) * (kPi / 180.0f);

    std::uint64_t rngState = 0x9E3779B97F4A7C15ull;
    if (seed != 0u) {
        rngState ^= static_cast<std::uint64_t>(seed) * 0xBF58476D1CE4E5B9ull;
    } else {
        rngState ^= static_cast<std::uint64_t>(items.size()) * 0x94D049BB133111EBull;
        rngState ^= static_cast<std::uint64_t>(mesh.uvs.size()) << 17;
        for (const Item& it : items) {
            const auto qU = static_cast<std::uint64_t>(std::llround(static_cast<double>(it.box.centerU()) * 10000.0));
            const auto qV = static_cast<std::uint64_t>(std::llround(static_cast<double>(it.box.centerV()) * 10000.0));
            rngState ^= (qU * 0xBF58476D1CE4E5B9ull) ^ (qV * 0x94D049BB133111EBull);
            rngState = (rngState << 13) | (rngState >> 51);
        }
    }
    auto nextUnit = [&rngState]() -> float {
        rngState += 0x9E3779B97F4A7C15ull;
        std::uint64_t z = rngState;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        z = z ^ (z >> 31);
        // 映射到 [-1, 1]
        const double u01 = static_cast<double>(z >> 11) * (1.0 / 9007199254740992.0);
        return static_cast<float>(u01 * 2.0 - 1.0);
    };

    int moved = 0;
    for (const Item& it : items) {
        float ru = nextUnit();
        const float rv = nextUnit();
        const float ra = nextUnit();
        if (effOffset > 1e-6f && std::fabs(ru) < 0.15f && std::fabs(rv) < 0.15f) {
            ru = (ru >= 0.0f) ? 0.35f : -0.35f;
        }
        const float du = ru * effOffset;
        const float dv = rv * effOffset;
        const float ang = ra * effRotRad;
        const float cs = std::cos(ang);
        const float sn = std::sin(ang);
        const float cu = it.box.centerU();
        const float cv = it.box.centerV();
        bool changed = false;
        for (const std::uint32_t uv : lists[it.id]) {
            if (uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec2 p = mesh.uvs[uv];
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                continue;
            }
            const float lu = p.u - cu;
            const float lv = p.v - cv;
            const float nu = cu + lu * cs - lv * sn + du;
            const float nv = cv + lu * sn + lv * cs + dv;
            if (std::isfinite(nu) && std::isfinite(nv)
                && (std::fabs(nu - p.u) > kEps || std::fabs(nv - p.v) > kEps)) {
                mesh.uvs[uv] = Vec2{nu, nv};
                changed = true;
            }
        }
        if (changed) {
            ++moved;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(items.size());
    return res;
}

ToolResult straightenBorder(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                            const std::vector<std::uint8_t>* pinned)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV topology not ready";
        return res;
    }
    if (mesh.uvs.empty() || mesh.faces.empty()) {
        res.error = "empty mesh";
        return res;
    }
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.empty()) {
        res.error = "no UV island to straighten border";
        return res;
    }

    const bool hasPins = pinned != nullptr && pinned->size() == mesh.uvs.size();
    auto isPinned = [hasPins, pinned](std::uint32_t uv) { return hasPins && (*pinned)[uv] != 0; };

    const std::uint32_t nv = static_cast<std::uint32_t>(mesh.uvs.size());
    const std::vector<Vec2> origUvs = mesh.uvs;

    // 按孤岛收集面列表
    std::vector<std::vector<std::uint32_t>> islandFaces(topo.islandCount());
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < islandFaces.size()) {
            islandFaces[isl].push_back(f);
        }
    }

    auto faceFlippedOrCollapsed = [&](std::uint32_t f, double origArea) -> bool {
        if (std::fabs(origArea) <= 1e-12) {
            return false;
        }
        const double curArea = faceSignedUvArea(mesh, f);
        if (!std::isfinite(curArea)) {
            return true;
        }
        if (origArea > 0.0) {
            return curArea <= origArea * 0.05;
        }
        return curArea >= origArea * 0.05;
    };

    int processedIslands = 0;
    for (const std::uint32_t isl : islands) {
        if (isl >= islandFaces.size() || islandFaces[isl].empty()) {
            continue;
        }
        const std::vector<std::uint32_t>& faces = islandFaces[isl];
        std::vector<std::uint8_t> inIslandFace(mesh.faces.size(), 0);
        for (const std::uint32_t f : faces) {
            inIslandFace[f] = 1;
        }

        // 1) 收集该孤岛的全部边界边
        std::vector<StraightenEdge> allBoundaryEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ed = topo.edge(e);
            if (!ed.boundary() || ed.faces.empty()) {
                continue;
            }
            if (ed.a >= nv || ed.b >= nv || ed.a == ed.b) {
                continue;
            }
            if (ed.faces[0] < inIslandFace.size() && inIslandFace[ed.faces[0]]) {
                allBoundaryEdges.push_back({ed.a, ed.b});
            }
        }
        if (allBoundaryEdges.empty()) {
            continue;
        }

        // 2) 将边界边按连通分量划分边界环，选取包围盒面积/周长最大的外边界环
        StraightenUf loopUf(nv);
        for (const StraightenEdge& ed : allBoundaryEdges) {
            loopUf.unite(ed.a, ed.b);
        }
        std::unordered_map<std::uint32_t, std::vector<StraightenEdge>> loopGroups;
        for (const StraightenEdge& ed : allBoundaryEdges) {
            loopGroups[loopUf.find(ed.a)].push_back(ed);
        }
        const std::vector<StraightenEdge>* outerEdgesPtr = nullptr;
        double bestScore = -1.0;
        for (const auto& kv : loopGroups) {
            UvBox b;
            double perim = 0.0;
            for (const StraightenEdge& ed : kv.second) {
                b.expand(mesh.uvs[ed.a]);
                b.expand(mesh.uvs[ed.b]);
                perim += std::hypot(static_cast<double>(mesh.uvs[ed.b].u - mesh.uvs[ed.a].u),
                                    static_cast<double>(mesh.uvs[ed.b].v - mesh.uvs[ed.a].v));
            }
            const double area = static_cast<double>(std::max(0.0f, b.spanU()))
                                * static_cast<double>(std::max(0.0f, b.spanV()));
            const double score = area + perim * 1e-4;
            if (score > bestScore) {
                bestScore = score;
                outerEdgesPtr = &kv.second;
            }
        }
        if (!outerEdgesPtr || outerEdgesPtr->empty()) {
            continue;
        }
        const std::vector<StraightenEdge>& outerEdges = *outerEdgesPtr;
        ++processedIslands;

        // 记录本孤岛原始面面积和原始坐标
        std::vector<double> origAreas(faces.size(), 0.0);
        for (std::size_t i = 0; i < faces.size(); ++i) {
            origAreas[i] = faceSignedUvArea(mesh, faces[i]);
        }

        std::vector<std::uint8_t> isOuterVert(nv, 0);
        std::vector<std::uint32_t> outerVerts;
        for (const StraightenEdge& ed : outerEdges) {
            if (!isOuterVert[ed.a]) {
                isOuterVert[ed.a] = 1;
                outerVerts.push_back(ed.a);
            }
            if (!isOuterVert[ed.b]) {
                isOuterVert[ed.b] = 1;
                outerVerts.push_back(ed.b);
            }
        }

        // 3) 逐条外边界边按主方向分类（|du| >= |dv| 为水平链 1，否则为垂直链 2）
        std::vector<std::uint8_t> kind(outerEdges.size(), 1);
        for (std::size_t i = 0; i < outerEdges.size(); ++i) {
            const Vec2& pa = mesh.uvs[outerEdges[i].a];
            const Vec2& pb = mesh.uvs[outerEdges[i].b];
            const double du = std::fabs(static_cast<double>(pb.u - pa.u));
            const double dv = std::fabs(static_cast<double>(pb.v - pa.v));
            kind[i] = (du >= dv) ? 1 : 2;
        }

        // 水平链对齐到同一 V，垂直链对齐到同一 U（角点同时处于水平链与垂直链时落到精确交点）
        for (int pass = 0; pass < 2; ++pass) {
            const std::uint8_t wanted = pass == 0 ? 1 : 2;
            StraightenUf uf(nv);
            std::vector<std::uint8_t> inChain(nv, 0);
            bool any = false;
            for (std::size_t i = 0; i < outerEdges.size(); ++i) {
                if (kind[i] != wanted) {
                    continue;
                }
                uf.unite(outerEdges[i].a, outerEdges[i].b);
                inChain[outerEdges[i].a] = 1;
                inChain[outerEdges[i].b] = 1;
                any = true;
            }
            if (!any) {
                continue;
            }
            std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> groups;
            for (const std::uint32_t uv : outerVerts) {
                if (inChain[uv]) {
                    groups[uf.find(uv)].push_back(uv);
                }
            }
            for (const auto& kv : groups) {
                const std::vector<std::uint32_t>& members = kv.second;
                double sum = 0.0;
                int count = 0;
                for (const std::uint32_t uv : members) {
                    if (isPinned(uv) && std::isfinite(mesh.uvs[uv].u) && std::isfinite(mesh.uvs[uv].v)) {
                        sum += wanted == 1 ? mesh.uvs[uv].v : mesh.uvs[uv].u;
                        ++count;
                    }
                }
                if (count == 0) {
                    for (const std::uint32_t uv : members) {
                        if (std::isfinite(mesh.uvs[uv].u) && std::isfinite(mesh.uvs[uv].v)) {
                            sum += wanted == 1 ? mesh.uvs[uv].v : mesh.uvs[uv].u;
                            ++count;
                        }
                    }
                }
                if (count == 0) {
                    continue;
                }
                const float target = static_cast<float>(sum / static_cast<double>(count));
                if (!std::isfinite(target)) {
                    continue;
                }
                for (const std::uint32_t uv : members) {
                    if (isPinned(uv)) {
                        continue;
                    }
                    if (wanted == 1) {
                        mesh.uvs[uv].v = target;
                    } else {
                        mesh.uvs[uv].u = target;
                    }
                }
            }
        }

        // 4) 翻转 / 面积塌缩二分回退保护（确保不翻转、不产生 NaN）
        for (int step = 0; step < 6; ++step) {
            std::vector<std::uint32_t> badVerts;
            std::vector<std::uint8_t> badMask(nv, 0);
            for (std::size_t i = 0; i < faces.size(); ++i) {
                const std::uint32_t f = faces[i];
                if (!faceFlippedOrCollapsed(f, origAreas[i])) {
                    continue;
                }
                const Face& face = mesh.faces[f];
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                    if (uv < nv && isOuterVert[uv] && !badMask[uv]) {
                        badMask[uv] = 1;
                        badVerts.push_back(uv);
                    }
                }
            }
            if (badVerts.empty()) {
                break;
            }
            const float alpha = (step == 5) ? 0.0f : 0.5f;
            for (const std::uint32_t uv : badVerts) {
                mesh.uvs[uv].u = origUvs[uv].u + alpha * (mesh.uvs[uv].u - origUvs[uv].u);
                mesh.uvs[uv].v = origUvs[uv].v + alpha * (mesh.uvs[uv].v - origUvs[uv].v);
            }
        }

        // 5) 内部点轻微阻尼拉普拉斯松弛过渡（固定外边界点与钉住点，逐点校验不翻转不塌缩）
        std::vector<std::uint8_t> inIslandVert(nv, 0);
        std::vector<std::uint32_t> interiorVerts;
        for (const std::uint32_t f : faces) {
            const Face& face = mesh.faces[f];
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                if (uv < nv && !inIslandVert[uv]) {
                    inIslandVert[uv] = 1;
                    if (!isOuterVert[uv] && !isPinned(uv)) {
                        interiorVerts.push_back(uv);
                    }
                }
            }
        }
        bool boundaryMoved = false;
        for (const std::uint32_t uv : outerVerts) {
            if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
                || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
                boundaryMoved = true;
                break;
            }
        }
        if (boundaryMoved && !interiorVerts.empty()) {
            std::unordered_map<std::uint32_t, double> faceOrigAreaMap;
            faceOrigAreaMap.reserve(faces.size() * 2);
            for (std::size_t i = 0; i < faces.size(); ++i) {
                faceOrigAreaMap[faces[i]] = origAreas[i];
            }
            for (int iter = 0; iter < 6; ++iter) {
                for (const std::uint32_t uv : interiorVerts) {
                    const std::vector<std::uint32_t> vEdges = topo.vertexEdges(uv);
                    if (vEdges.empty()) {
                        continue;
                    }
                    double sumU = 0.0;
                    double sumV = 0.0;
                    int deg = 0;
                    for (const std::uint32_t e : vEdges) {
                        const UvEdge& ed = topo.edge(e);
                        const std::uint32_t nb = (ed.a == uv) ? ed.b : ed.a;
                        if (nb < nv && std::isfinite(mesh.uvs[nb].u) && std::isfinite(mesh.uvs[nb].v)) {
                            sumU += mesh.uvs[nb].u;
                            sumV += mesh.uvs[nb].v;
                            ++deg;
                        }
                    }
                    if (deg == 0) {
                        continue;
                    }
                    const Vec2 prev = mesh.uvs[uv];
                    const float nu = static_cast<float>(prev.u + 0.5 * ((sumU / deg) - prev.u));
                    const float nvCoord = static_cast<float>(prev.v + 0.5 * ((sumV / deg) - prev.v));
                    if (!std::isfinite(nu) || !std::isfinite(nvCoord)) {
                        continue;
                    }
                    mesh.uvs[uv] = Vec2{nu, nvCoord};
                    bool ok = true;
                    const std::vector<std::uint32_t> vFaces = topo.vertexFaces(uv);
                    for (const std::uint32_t f : vFaces) {
                        const auto it = faceOrigAreaMap.find(f);
                        if (it != faceOrigAreaMap.end() && faceFlippedOrCollapsed(f, it->second)) {
                            ok = false;
                            break;
                        }
                    }
                    if (!ok) {
                        mesh.uvs[uv] = prev;
                    }
                }
            }
        }
    }

    int moved = 0;
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (!std::isfinite(mesh.uvs[uv].u) || !std::isfinite(mesh.uvs[uv].v)) {
            mesh.uvs[uv] = origUvs[uv];
            continue;
        }
        if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
            || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
            ++moved;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = processedIslands;
    return res;
}

ToolResult stackSimilarShells(Mesh& mesh, const UvTopology& topo, const Selection& sel, float tolerance)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV topology not ready";
        return res;
    }
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.size() < 2) {
        res.error = "stack similar shells needs at least 2 islands";
        return res;
    }
    const float tol = std::max(0.001f, std::min(0.50f, tolerance));
    const std::vector<std::vector<std::uint32_t>> lists = islandUvLists(mesh, topo);

    std::vector<std::vector<std::uint32_t>> islandFaces(topo.islandCount());
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < islandFaces.size()) {
            islandFaces[isl].push_back(f);
        }
    }

    struct ShellSig {
        std::uint32_t id = 0;
        std::size_t faceCount = 0;
        std::size_t edgeCount = 0;
        std::size_t uvVertCount = 0;
        std::size_t geomVertCount = 0;
        double area3D = 0.0;
        double areaUv = 0.0;
        double aspect = 1.0;
        float principalAngle = 0.0f;
        UvBox box;
    };

    auto computeFace3DArea = [&](std::uint32_t f) -> double {
        const Face& face = mesh.faces[f];
        if (face.cornerCount < 3 || face.firstCorner + face.cornerCount > mesh.corners.size()) {
            return 0.0;
        }
        const std::uint32_t v0 = mesh.corners[face.firstCorner].vertex;
        if (v0 >= mesh.positions.size()) {
            return 0.0;
        }
        const Vec3& p0 = mesh.positions[v0];
        double total = 0.0;
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const std::uint32_t va = mesh.corners[face.firstCorner + k].vertex;
            const std::uint32_t vb = mesh.corners[face.firstCorner + k + 1].vertex;
            if (va >= mesh.positions.size() || vb >= mesh.positions.size()) {
                continue;
            }
            const Vec3& pa = mesh.positions[va];
            const Vec3& pb = mesh.positions[vb];
            const double ax = pa.x - p0.x, ay = pa.y - p0.y, az = pa.z - p0.z;
            const double bx = pb.x - p0.x, by = pb.y - p0.y, bz = pb.z - p0.z;
            const double cx = ay * bz - az * by;
            const double cy = az * bx - ax * bz;
            const double cz = ax * by - ay * bx;
            total += 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
        }
        return total;
    };

    std::vector<ShellSig> sigs;
    sigs.reserve(islands.size());
    for (const std::uint32_t id : islands) {
        if (id >= lists.size() || lists[id].empty() || id >= islandFaces.size() || islandFaces[id].empty()) {
            continue;
        }
        const UvBox b = boxOf(mesh, lists[id]);
        if (!b.valid) {
            continue;
        }
        ShellSig s;
        s.id = id;
        s.faceCount = islandFaces[id].size();
        s.uvVertCount = lists[id].size();
        s.box = b;

        std::vector<std::uint32_t> geomVerts;
        std::vector<std::uint32_t> uvEdges;
        for (const std::uint32_t f : islandFaces[id]) {
            s.area3D += computeFace3DArea(f);
            s.areaUv += std::fabs(faceSignedUvArea(mesh, f));
            const Face& face = mesh.faces[f];
            const std::uint32_t deg = topo.faceDegree(f);
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                geomVerts.push_back(mesh.corners[face.firstCorner + k].vertex);
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t e = topo.faceEdge(f, k);
                if (e != kInvalidIndex) {
                    uvEdges.push_back(e);
                }
            }
        }
        std::sort(geomVerts.begin(), geomVerts.end());
        geomVerts.erase(std::unique(geomVerts.begin(), geomVerts.end()), geomVerts.end());
        s.geomVertCount = geomVerts.size();

        std::sort(uvEdges.begin(), uvEdges.end());
        uvEdges.erase(std::unique(uvEdges.begin(), uvEdges.end()), uvEdges.end());
        s.edgeCount = uvEdges.size();

        // 计算旋转不变主方向（取最长边界边，无边界边时取最长边）
        double bestLenSq = -1.0;
        bool foundBoundary = false;
        for (const std::uint32_t e : uvEdges) {
            const UvEdge& ed = topo.edge(e);
            if (ed.a >= mesh.uvs.size() || ed.b >= mesh.uvs.size()) {
                continue;
            }
            const bool isBnd = ed.boundary();
            if (foundBoundary && !isBnd) {
                continue;
            }
            const double du = static_cast<double>(mesh.uvs[ed.b].u - mesh.uvs[ed.a].u);
            const double dv = static_cast<double>(mesh.uvs[ed.b].v - mesh.uvs[ed.a].v);
            const double lenSq = du * du + dv * dv;
            if ((isBnd && !foundBoundary) || lenSq > bestLenSq) {
                foundBoundary = isBnd;
                bestLenSq = lenSq;
                s.principalAngle = static_cast<float>(std::atan2(dv, du));
            }
        }

        // 在主方向局部坐标系下计算旋转不变包围盒长宽比
        const double cs = std::cos(-static_cast<double>(s.principalAngle));
        const double sn = std::sin(-static_cast<double>(s.principalAngle));
        double minLu = std::numeric_limits<double>::max();
        double maxLu = -std::numeric_limits<double>::max();
        double minLv = std::numeric_limits<double>::max();
        double maxLv = -std::numeric_limits<double>::max();
        for (const std::uint32_t uv : lists[id]) {
            const double u = mesh.uvs[uv].u;
            const double v = mesh.uvs[uv].v;
            const double lu = u * cs - v * sn;
            const double lv = u * sn + v * cs;
            minLu = std::min(minLu, lu);
            maxLu = std::max(maxLu, lu);
            minLv = std::min(minLv, lv);
            maxLv = std::max(maxLv, lv);
        }
        const double spanA = std::max(0.0, maxLu - minLu);
        const double spanB = std::max(0.0, maxLv - minLv);
        const double longSpan = std::max(spanA, spanB);
        const double shortSpan = std::min(spanA, spanB);
        s.aspect = (longSpan > 1e-6) ? (shortSpan / longSpan) : 1.0;

        sigs.push_back(s);
    }

    if (sigs.size() < 2) {
        res.error = "stack similar shells needs at least 2 islands";
        return res;
    }

    auto isSimilar = [tol](const ShellSig& a, const ShellSig& b) -> bool {
        if (a.faceCount != b.faceCount || a.edgeCount != b.edgeCount
            || a.uvVertCount != b.uvVertCount || a.geomVertCount != b.geomVertCount) {
            return false;
        }
        const double maxA3 = std::max(a.area3D, b.area3D);
        if (maxA3 > 1e-8 && std::fabs(a.area3D - b.area3D) > static_cast<double>(tol) * maxA3) {
            return false;
        }
        const double maxAsp = std::max(1e-6, std::max(a.aspect, b.aspect));
        if (std::fabs(a.aspect - b.aspect) > static_cast<double>(tol) * maxAsp) {
            return false;
        }
        return true;
    };

    // 按相似度分组（贪心归类到首个匹配组）
    std::vector<std::vector<std::size_t>> groups;
    for (std::size_t i = 0; i < sigs.size(); ++i) {
        bool placed = false;
        for (auto& g : groups) {
            if (isSimilar(sigs[g[0]], sigs[i])) {
                g.push_back(i);
                placed = true;
                break;
            }
        }
        if (!placed) {
            groups.push_back({i});
        }
    }

    int movedShells = 0;
    int groupedShells = 0;
    for (const auto& g : groups) {
        if (g.size() < 2) {
            continue;
        }
        groupedShells += static_cast<int>(g.size());

        // 选取组内面积最大（并列取首个）壳作为基准锚点
        std::size_t anchorIdx = g[0];
        for (const std::size_t idx : g) {
            if (sigs[idx].areaUv > sigs[anchorIdx].areaUv + 1e-6) {
                anchorIdx = idx;
            }
        }
        const ShellSig& anchor = sigs[anchorIdx];
        const std::vector<std::uint32_t>& anchorUvs = lists[anchor.id];
        const float anchorCu = anchor.box.centerU();
        const float anchorCv = anchor.box.centerV();
        const float anchorW = anchor.box.spanU();
        const float anchorH = anchor.box.spanV();

        for (const std::size_t idx : g) {
            if (idx == anchorIdx) {
                continue;
            }
            const ShellSig& fol = sigs[idx];
            const std::vector<std::uint32_t>& folUvs = lists[fol.id];
            const float folCu = fol.box.centerU();
            const float folCv = fol.box.centerV();

            // 尝试 4 个正交候选角度，挑选与锚点顶点最贴合的刚体旋转+平移（不缩放不翻转）
            float bestTheta = 0.0f;
            float bestShiftU = 0.0f;
            float bestShiftV = 0.0f;
            double bestCost = std::numeric_limits<double>::max();

            for (int k = 0; k < 4; ++k) {
                const float theta = (anchor.principalAngle - fol.principalAngle) + static_cast<float>(k) * (0.5f * kPi);
                const float cs = std::cos(theta);
                const float sn = std::sin(theta);

                UvBox rotBox;
                std::vector<Vec2> cand;
                cand.reserve(folUvs.size());
                for (const std::uint32_t uv : folUvs) {
                    const float lu = mesh.uvs[uv].u - folCu;
                    const float lv = mesh.uvs[uv].v - folCv;
                    const Vec2 p{folCu + lu * cs - lv * sn, folCv + lu * sn + lv * cs};
                    cand.push_back(p);
                    rotBox.expand(p);
                }
                const float du = anchorCu - rotBox.centerU();
                const float dv = anchorCv - rotBox.centerV();
                double cost = 10.0 * (std::fabs(static_cast<double>(rotBox.spanU() - anchorW))
                                      + std::fabs(static_cast<double>(rotBox.spanV() - anchorH)));
                // 采样最多 64 个顶点计算到锚点的最近邻距离和，区分 0° 与 180° 朝向
                const std::size_t step = std::max<std::size_t>(1, cand.size() / 64);
                const std::size_t aStep = std::max<std::size_t>(1, anchorUvs.size() / 64);
                for (std::size_t ci = 0; ci < cand.size(); ci += step) {
                    const double px = cand[ci].u + du;
                    const double py = cand[ci].v + dv;
                    double minD2 = std::numeric_limits<double>::max();
                    for (std::size_t ai = 0; ai < anchorUvs.size(); ai += aStep) {
                        const Vec2& aq = mesh.uvs[anchorUvs[ai]];
                        const double dx = px - aq.u;
                        const double dy = py - aq.v;
                        const double d2 = dx * dx + dy * dy;
                        if (d2 < minD2) {
                            minD2 = d2;
                        }
                    }
                    cost += minD2;
                }
                if (cost < bestCost) {
                    bestCost = cost;
                    bestTheta = theta;
                    bestShiftU = du;
                    bestShiftV = dv;
                }
            }

            const float cs = std::cos(bestTheta);
            const float sn = std::sin(bestTheta);
            bool changed = false;
            for (const std::uint32_t uv : folUvs) {
                const Vec2 oldP = mesh.uvs[uv];
                const float lu = oldP.u - folCu;
                const float lv = oldP.v - folCv;
                const float nu = folCu + lu * cs - lv * sn + bestShiftU;
                const float nvCoord = folCv + lu * sn + lv * cs + bestShiftV;
                if (std::isfinite(nu) && std::isfinite(nvCoord)) {
                    if (std::fabs(nu - oldP.u) > kEps || std::fabs(nvCoord - oldP.v) > kEps) {
                        changed = true;
                    }
                    mesh.uvs[uv] = Vec2{nu, nvCoord};
                }
            }
            if (changed) {
                ++movedShells;
            }
        }
    }

    res.ok = true;
    res.changed = movedShells;
    res.islands = groupedShells;
    if (groupedShells == 0) {
        res.note = "未检测到拓扑相似的 UV 壳，保持原位";
    }
    return res;
}

ToolResult cycleUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV topology not ready";
        return res;
    }
    if (sel.mode != SelMode::Face) {
        res.error = "请在面模式下选中至少一个 UV 面";
        return res;
    }
    if (sel.faces.size() != mesh.faces.size()) {
        res.error = "请先选中至少一个 UV 面";
        return res;
    }
    std::vector<std::uint32_t> targetFaces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (sel.faces[f]) {
            targetFaces.push_back(f);
        }
    }
    if (targetFaces.empty()) {
        res.error = "请先选中至少一个 UV 面";
        return res;
    }

    int cycled = 0;
    std::vector<std::uint32_t> touchedIslands;
    for (const std::uint32_t f : targetFaces) {
        const Face& face = mesh.faces[f];
        if (face.cornerCount < 2 || face.firstCorner + face.cornerCount > mesh.corners.size()) {
            continue;
        }
        const std::uint32_t firstUv = mesh.corners[face.firstCorner].uv;
        for (std::uint32_t k = 0; k + 1 < face.cornerCount; ++k) {
            mesh.corners[face.firstCorner + k].uv = mesh.corners[face.firstCorner + k + 1].uv;
        }
        mesh.corners[face.firstCorner + face.cornerCount - 1].uv = firstUv;
        ++cycled;
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl != kInvalidIndex) {
            touchedIslands.push_back(isl);
        }
    }
    if (cycled == 0) {
        res.error = "没有可循环轮转的有效多边形面";
        return res;
    }
    std::sort(touchedIslands.begin(), touchedIslands.end());
    touchedIslands.erase(std::unique(touchedIslands.begin(), touchedIslands.end()), touchedIslands.end());

    res.ok = true;
    res.changed = cycled;
    res.islands = static_cast<int>(touchedIslands.size());
    return res;
}

PixelDistanceResult measurePixelDistance(const Mesh& mesh, const UvTopology& topo,
                                         const Selection& sel,
                                         int textureWidth,
                                         int textureHeight)
{
    PixelDistanceResult res;
    const int texW = textureWidth > 0 ? textureWidth : 2048;
    const int texH = textureHeight > 0 ? textureHeight : texW;
    res.textureWidth = texW;
    res.textureHeight = texH;

    if (!topo.built() || mesh.uvs.empty()) {
        res.error = "当前没有可测量的 UV 网格";
        return res;
    }

    std::uint32_t uvA = kInvalidIndex;
    std::uint32_t uvB = kInvalidIndex;

    if (sel.mode == SelMode::Vertex) {
        std::vector<std::uint32_t> picked;
        if (sel.verts.size() == mesh.uvs.size()) {
            for (std::uint32_t i = 0; i < sel.verts.size(); ++i) {
                if (sel.verts[i]) {
                    picked.push_back(i);
                }
            }
        }
        if (picked.size() != 2) {
            res.error = "请在点模式下恰好选中 2 个 UV 顶点（或在边模式下选中 1 条边）";
            return res;
        }
        uvA = picked[0];
        uvB = picked[1];
    } else if (sel.mode == SelMode::Edge) {
        std::vector<std::uint32_t> pickedEdges;
        if (sel.edges.size() == topo.edgeCount()) {
            for (std::uint32_t e = 0; e < sel.edges.size(); ++e) {
                if (sel.edges[e]) {
                    pickedEdges.push_back(e);
                }
            }
        }
        if (pickedEdges.size() != 1) {
            res.error = "请在边模式下恰好选中 1 条 UV 边（或在点模式下选中 2 个顶点）";
            return res;
        }
        const UvEdge& ed = topo.edge(pickedEdges[0]);
        uvA = ed.a;
        uvB = ed.b;
    } else {
        res.error = "请切换到点模式选中 2 个 UV 顶点，或边模式选中 1 条 UV 边";
        return res;
    }

    if (uvA >= mesh.uvs.size() || uvB >= mesh.uvs.size()) {
        res.error = "选中的 UV 顶点索引越界";
        return res;
    }
    const Vec2& pa = mesh.uvs[uvA];
    const Vec2& pb = mesh.uvs[uvB];
    if (!std::isfinite(pa.u) || !std::isfinite(pa.v) || !std::isfinite(pb.u) || !std::isfinite(pb.v)) {
        res.error = "选中的 UV 坐标包含非有限值";
        return res;
    }

    res.uvA = uvA;
    res.uvB = uvB;
    res.du = std::fabs(static_cast<double>(pb.u) - static_cast<double>(pa.u));
    res.dv = std::fabs(static_cast<double>(pb.v) - static_cast<double>(pa.v));
    res.uvDist = std::hypot(res.du, res.dv);
    res.deltaUPx = res.du * static_cast<double>(texW);
    res.deltaVPx = res.dv * static_cast<double>(texH);
    res.totalPx = std::hypot(res.deltaUPx, res.deltaVPx);
    res.ok = true;
    return res;
}

ToolResult matchUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                    float tolerance, const std::vector<std::uint8_t>* pinned)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV 拓扑未就绪";
        return res;
    }
    if (mesh.uvs.empty() || mesh.faces.empty()) {
        res.error = "当前网格为空";
        return res;
    }

    const std::uint32_t nv = static_cast<std::uint32_t>(mesh.uvs.size());
    std::vector<std::uint32_t> rawSel = selectedUvVertices(mesh, topo, sel);
    std::vector<std::uint32_t> selUvs;
    selUvs.reserve(rawSel.size());
    std::vector<std::uint8_t> inSel(nv, 0);
    for (const std::uint32_t uv : rawSel) {
        if (uv < nv && !inSel[uv] && std::isfinite(mesh.uvs[uv].u) && std::isfinite(mesh.uvs[uv].v)) {
            inSel[uv] = 1;
            selUvs.push_back(uv);
        }
    }
    std::sort(selUvs.begin(), selUvs.end());

    if (selUvs.size() < 2) {
        res.error = "请先选中至少 2 个 UV 顶点（或包含它们的面/壳）";
        return res;
    }

    const bool hasPins = pinned != nullptr && pinned->size() == mesh.uvs.size();
    auto isPinned = [hasPins, pinned](std::uint32_t uv) { return hasPins && (*pinned)[uv] != 0; };

    // 计算内部边平均长度（仅统计两端都在选区且所属面全部顶点都在选区的边，避免误塌缩正常面）
    double edgeLenSum = 0.0;
    std::size_t edgeLenCount = 0;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const Face& face = mesh.faces[f];
        if (face.cornerCount < 2) {
            continue;
        }
        bool allInSel = true;
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
            if (uv >= nv || !inSel[uv]) {
                allInSel = false;
                break;
            }
        }
        if (!allInSel) {
            continue;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t ua = mesh.corners[face.firstCorner + k].uv;
            const std::uint32_t ub = mesh.corners[face.firstCorner + ((k + 1) % face.cornerCount)].uv;
            const double d = std::hypot(static_cast<double>(mesh.uvs[ub].u - mesh.uvs[ua].u),
                                        static_cast<double>(mesh.uvs[ub].v - mesh.uvs[ua].v));
            if (d > 1e-6) {
                edgeLenSum += d;
                ++edgeLenCount;
            }
        }
    }
    const double avgInternalEdge = edgeLenCount > 0 ? (edgeLenSum / static_cast<double>(edgeLenCount)) : 0.0;

    double tol = 0.0;
    if (tolerance > 0.0f) {
        tol = static_cast<double>(tolerance);
    } else {
        tol = 0.05;
        if (avgInternalEdge > 1e-5) {
            tol = std::max(0.005, std::min(tol, 0.35 * avgInternalEdge));
        }
    }

    auto shareFace = [&](std::uint32_t u, std::uint32_t v) -> bool {
        const std::vector<std::uint32_t> fa = topo.vertexFaces(u);
        if (fa.empty()) {
            return false;
        }
        const std::vector<std::uint32_t> fb = topo.vertexFaces(v);
        for (const std::uint32_t f : fa) {
            if (std::find(fb.begin(), fb.end(), f) != fb.end()) {
                return true;
            }
        }
        return false;
    };

    // 空间哈希网格加速容差内候选点对收集
    const double cellSize = std::max(tol, 1e-5);
    auto cellKey = [](std::int64_t cx, std::int64_t cy) -> std::uint64_t {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(cx)) << 32)
               | static_cast<std::uint64_t>(static_cast<std::uint32_t>(cy));
    };
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> grid;
    grid.reserve(selUvs.size() * 2);
    for (const std::uint32_t uv : selUvs) {
        const std::int64_t cx = static_cast<std::int64_t>(std::floor(static_cast<double>(mesh.uvs[uv].u) / cellSize));
        const std::int64_t cy = static_cast<std::int64_t>(std::floor(static_cast<double>(mesh.uvs[uv].v) / cellSize));
        grid[cellKey(cx, cy)].push_back(uv);
    }

    struct MatchCandidate {
        double dist;
        std::uint32_t a;
        std::uint32_t b;
    };
    std::vector<MatchCandidate> candidates;
    for (const std::uint32_t u : selUvs) {
        const std::int64_t cx = static_cast<std::int64_t>(std::floor(static_cast<double>(mesh.uvs[u].u) / cellSize));
        const std::int64_t cy = static_cast<std::int64_t>(std::floor(static_cast<double>(mesh.uvs[u].v) / cellSize));
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                const auto it = grid.find(cellKey(cx + dx, cy + dy));
                if (it == grid.end()) {
                    continue;
                }
                for (const std::uint32_t v : it->second) {
                    if (v <= u) {
                        continue;
                    }
                    const double d = std::hypot(static_cast<double>(mesh.uvs[v].u - mesh.uvs[u].u),
                                                static_cast<double>(mesh.uvs[v].v - mesh.uvs[u].v));
                    if (d > tol + 1e-12) {
                        continue;
                    }
                    // 多点选区时避免把同一有效面的相邻角点塌缩到一起
                    if (selUvs.size() > 2 && avgInternalEdge > 1e-5 && d > 0.20 * avgInternalEdge && shareFace(u, v)) {
                        continue;
                    }
                    candidates.push_back({d, u, v});
                }
            }
        }
    }

    if (candidates.empty()) {
        res.error = "选区内未找到距离在容差内的可匹配 UV 点对";
        return res;
    }

    std::sort(candidates.begin(), candidates.end(), [](const MatchCandidate& lhs, const MatchCandidate& rhs) {
        if (std::fabs(lhs.dist - rhs.dist) > 1e-12) {
            return lhs.dist < rhs.dist;
        }
        if (lhs.a != rhs.a) {
            return lhs.a < rhs.a;
        }
        return lhs.b < rhs.b;
    });

    const std::vector<Vec2> origUvs = mesh.uvs;
    std::vector<std::uint8_t> matched(nv, 0);
    int matchedPairs = 0;
    for (const MatchCandidate& c : candidates) {
        if (matched[c.a] || matched[c.b]) {
            continue;
        }
        matched[c.a] = 1;
        matched[c.b] = 1;
        ++matchedPairs;

        const bool pinA = isPinned(c.a);
        const bool pinB = isPinned(c.b);
        if (pinA && pinB) {
            continue;
        }
        if (pinA) {
            mesh.uvs[c.b] = origUvs[c.a];
        } else if (pinB) {
            mesh.uvs[c.a] = origUvs[c.b];
        } else {
            const Vec2 mid{
                static_cast<float>(0.5 * (static_cast<double>(origUvs[c.a].u) + static_cast<double>(origUvs[c.b].u))),
                static_cast<float>(0.5 * (static_cast<double>(origUvs[c.a].v) + static_cast<double>(origUvs[c.b].v)))
            };
            if (std::isfinite(mid.u) && std::isfinite(mid.v)) {
                mesh.uvs[c.a] = mid;
                mesh.uvs[c.b] = mid;
            }
        }
    }

    if (matchedPairs == 0) {
        mesh.uvs = origUvs;
        res.error = "选区内未找到可匹配的 UV 点对";
        return res;
    }

    int moved = 0;
    for (const std::uint32_t uv : selUvs) {
        if (!std::isfinite(mesh.uvs[uv].u) || !std::isfinite(mesh.uvs[uv].v)) {
            mesh.uvs[uv] = origUvs[uv];
            continue;
        }
        if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
            || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
            ++moved;
        }
    }

    std::vector<std::uint32_t> touchedIslands;
    for (const std::uint32_t uv : selUvs) {
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl != kInvalidIndex) {
            touchedIslands.push_back(isl);
        }
    }
    std::sort(touchedIslands.begin(), touchedIslands.end());
    touchedIslands.erase(std::unique(touchedIslands.begin(), touchedIslands.end()), touchedIslands.end());

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(touchedIslands.size());
    if (moved == 0) {
        res.note = "选中的匹配点已对齐，无需改动";
    }
    return res;
}

ToolResult symmetrizeUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                         const std::vector<std::uint8_t>* pinned)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV 拓扑未就绪";
        return res;
    }
    if (mesh.uvs.empty() || mesh.faces.empty()) {
        res.error = "当前网格为空";
        return res;
    }

    const std::uint32_t nv = static_cast<std::uint32_t>(mesh.uvs.size());
    std::vector<std::uint32_t> rawSel = selectedUvVertices(mesh, topo, sel);
    std::vector<std::uint32_t> selUvs;
    selUvs.reserve(rawSel.size());
    std::vector<std::uint8_t> inSel(nv, 0);
    for (const std::uint32_t uv : rawSel) {
        if (uv < nv && !inSel[uv] && std::isfinite(mesh.uvs[uv].u) && std::isfinite(mesh.uvs[uv].v)) {
            inSel[uv] = 1;
            selUvs.push_back(uv);
        }
    }
    std::sort(selUvs.begin(), selUvs.end());

    if (selUvs.empty()) {
        res.error = "请先选中需要对称化的 UV 点、面或壳";
        return res;
    }

    const bool hasPins = pinned != nullptr && pinned->size() == mesh.uvs.size();
    auto isPinned = [hasPins, pinned](std::uint32_t uv) { return hasPins && (*pinned)[uv] != 0; };

    // 收集每个 UV 顶点对应的平均 3D 坐标（用于优先识别 3D X 对称对）
    std::vector<Vec3> uvPos3d(nv, Vec3{0.0f, 0.0f, 0.0f});
    std::vector<std::uint32_t> uvPosCount(nv, 0);
    for (const Face& face : mesh.faces) {
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& c = mesh.corners[face.firstCorner + k];
            if (c.uv < nv && c.vertex < mesh.positions.size()) {
                const Vec3& p = mesh.positions[c.vertex];
                if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
                    uvPos3d[c.uv].x += p.x;
                    uvPos3d[c.uv].y += p.y;
                    uvPos3d[c.uv].z += p.z;
                    ++uvPosCount[c.uv];
                }
            }
        }
    }
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (uvPosCount[uv] > 0) {
            const float inv = 1.0f / static_cast<float>(uvPosCount[uv]);
            uvPos3d[uv].x *= inv;
            uvPos3d[uv].y *= inv;
            uvPos3d[uv].z *= inv;
        }
    }

    // 收集受影响的孤岛及孤岛全部 UV 顶点
    std::vector<std::uint32_t> touchedIslands;
    for (const std::uint32_t uv : selUvs) {
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl != kInvalidIndex) {
            touchedIslands.push_back(isl);
        }
    }
    std::sort(touchedIslands.begin(), touchedIslands.end());
    touchedIslands.erase(std::unique(touchedIslands.begin(), touchedIslands.end()), touchedIslands.end());

    std::vector<std::uint8_t> inTouchedIsland(topo.islandCount(), 0);
    for (const std::uint32_t isl : touchedIslands) {
        if (isl < inTouchedIsland.size()) {
            inTouchedIsland[isl] = 1;
        }
    }

    std::vector<std::uint32_t> islandUvs;
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl < inTouchedIsland.size() && inTouchedIsland[isl]
            && std::isfinite(mesh.uvs[uv].u) && std::isfinite(mesh.uvs[uv].v)) {
            islandUvs.push_back(uv);
        }
    }

    const UvBox selBox = boxOf(mesh, selUvs);
    const UvBox islBox = boxOf(mesh, islandUvs);

    bool oneSided = false;
    if (selUvs.size() < islandUvs.size() && islBox.spanU() > 1e-6f) {
        const double islCenterU = 0.5 * (static_cast<double>(islBox.minU) + static_cast<double>(islBox.maxU));
        const double margin = 0.05 * static_cast<double>(islBox.spanU());
        if (static_cast<double>(selBox.maxU) <= islCenterU + margin
            || static_cast<double>(selBox.minU) >= islCenterU - margin) {
            oneSided = true;
        }
    }

    const UvBox& refBox = oneSided ? islBox : selBox;
    const double uAxis = 0.5 * (static_cast<double>(refBox.minU) + static_cast<double>(refBox.maxU));
    const double spanU = static_cast<double>(refBox.spanU());
    const double spanV = static_cast<double>(refBox.spanV());
    if (spanU <= 1e-6) {
        res.error = "选中 UV 在 U 方向跨度为零，无法对称化";
        return res;
    }

    // 计算参考集 3D X 中心与 3D 包围盒对角线
    const std::vector<std::uint32_t>& refUvs = oneSided ? islandUvs : selUvs;
    double minX = 1e30, maxX = -1e30, minY = 1e30, maxY = -1e30, minZ = 1e30, maxZ = -1e30;
    int pos3dValidCount = 0;
    for (const std::uint32_t uv : refUvs) {
        if (uvPosCount[uv] > 0) {
            const Vec3& p = uvPos3d[uv];
            minX = std::min(minX, static_cast<double>(p.x));
            maxX = std::max(maxX, static_cast<double>(p.x));
            minY = std::min(minY, static_cast<double>(p.y));
            maxY = std::max(maxY, static_cast<double>(p.y));
            minZ = std::min(minZ, static_cast<double>(p.z));
            maxZ = std::max(maxZ, static_cast<double>(p.z));
            ++pos3dValidCount;
        }
    }
    const double xAxis = pos3dValidCount > 0 ? 0.5 * (minX + maxX) : 0.0;
    const double diag3d = pos3dValidCount > 0
                              ? std::sqrt((maxX - minX) * (maxX - minX)
                                          + (maxY - minY) * (maxY - minY)
                                          + (maxZ - minZ) * (maxZ - minZ))
                              : 0.0;
    const double tol3d = (diag3d > 1e-6) ? (0.08 * diag3d) : -1.0;
    const double tolUv = std::max(0.02, std::min(0.35, 0.28 * std::max(spanU, spanV)));
    const double centerEps = std::max(1e-4, 0.015 * spanU);

    struct SymCandidate {
        double score;
        std::uint32_t a;
        std::uint32_t b;
    };
    std::vector<SymCandidate> candidates;

    auto evalPair = [&](std::uint32_t a, std::uint32_t b, bool requireOppositeSide) {
        const Vec2& pa = mesh.uvs[a];
        const Vec2& pb = mesh.uvs[b];
        const double uvErr = std::hypot((static_cast<double>(pa.u) + static_cast<double>(pb.u)) - 2.0 * uAxis,
                                        static_cast<double>(pa.v) - static_cast<double>(pb.v));
        bool match3d = false;
        double err3d = 1e30;
        if (tol3d > 0.0 && uvPosCount[a] > 0 && uvPosCount[b] > 0) {
            const Vec3& p3a = uvPos3d[a];
            const Vec3& p3b = uvPos3d[b];
            const double dx = (static_cast<double>(p3a.x) + static_cast<double>(p3b.x)) - 2.0 * xAxis;
            const double dy = static_cast<double>(p3a.y) - static_cast<double>(p3b.y);
            const double dz = static_cast<double>(p3a.z) - static_cast<double>(p3b.z);
            err3d = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (err3d <= tol3d) {
                match3d = true;
            }
        }
        if (requireOppositeSide && !match3d) {
            const double da = static_cast<double>(pa.u) - uAxis;
            const double db = static_cast<double>(pb.u) - uAxis;
            if (da * db > 1e-6) {
                return;
            }
            if (std::fabs(da) <= centerEps && std::fabs(db) <= centerEps) {
                return;
            }
        }
        if (!match3d && uvErr > tolUv) {
            return;
        }
        if (match3d && uvErr > std::max(tolUv * 2.5, 0.5)) {
            return;
        }
        const double score = match3d ? ((err3d / std::max(diag3d, 1e-6)) * 0.5 + uvErr) : (10.0 + uvErr);
        candidates.push_back({score, a, b});
    };

    if (oneSided) {
        std::vector<std::uint32_t> targetUvs;
        for (const std::uint32_t uv : islandUvs) {
            if (!inSel[uv]) {
                targetUvs.push_back(uv);
            }
        }
        for (const std::uint32_t a : selUvs) {
            for (const std::uint32_t b : targetUvs) {
                evalPair(a, b, false);
            }
        }
    } else {
        for (std::size_t i = 0; i < selUvs.size(); ++i) {
            for (std::size_t j = i + 1; j < selUvs.size(); ++j) {
                evalPair(selUvs[i], selUvs[j], true);
            }
        }
    }

    if (candidates.empty()) {
        res.error = "未找到可对称配对的 UV 顶点";
        return res;
    }

    std::sort(candidates.begin(), candidates.end(), [](const SymCandidate& lhs, const SymCandidate& rhs) {
        if (std::fabs(lhs.score - rhs.score) > 1e-12) {
            return lhs.score < rhs.score;
        }
        if (lhs.a != rhs.a) {
            return lhs.a < rhs.a;
        }
        return lhs.b < rhs.b;
    });

    std::vector<std::uint8_t> used(nv, 0);
    std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
    std::vector<std::uint32_t> partner(nv, kInvalidIndex);
    for (const SymCandidate& c : candidates) {
        if (used[c.a] || used[c.b]) {
            continue;
        }
        used[c.a] = 1;
        used[c.b] = 1;
        pairs.push_back({c.a, c.b});
        partner[c.a] = c.b;
        partner[c.b] = c.a;
    }

    if (pairs.empty()) {
        res.error = "未找到可对称配对的 UV 顶点";
        return res;
    }

    // 收集受影响孤岛的全部面，用于防翻转/塌缩校验
    std::vector<std::uint32_t> touchedFaces;
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < inTouchedIsland.size() && inTouchedIsland[isl]) {
            touchedFaces.push_back(f);
        }
    }
    std::vector<double> origAreas(touchedFaces.size(), 0.0);
    for (std::size_t i = 0; i < touchedFaces.size(); ++i) {
        origAreas[i] = faceSignedUvArea(mesh, touchedFaces[i]);
    }

    const std::vector<Vec2> origUvs = mesh.uvs;

    if (oneSided) {
        for (const auto& pr : pairs) {
            const std::uint32_t src = pr.first;
            const std::uint32_t dst = pr.second;
            if (isPinned(dst)) {
                continue;
            }
            const float nu = static_cast<float>(2.0 * uAxis - static_cast<double>(origUvs[src].u));
            const float nvCoord = origUvs[src].v;
            if (std::isfinite(nu) && std::isfinite(nvCoord)) {
                mesh.uvs[dst] = Vec2{nu, nvCoord};
            }
        }
    } else {
        for (const auto& pr : pairs) {
            std::uint32_t a = pr.first;
            std::uint32_t b = pr.second;
            if (origUvs[a].u > origUvs[b].u) {
                std::swap(a, b);
            }
            const bool pinA = isPinned(a);
            const bool pinB = isPinned(b);
            if (pinA && pinB) {
                continue;
            }
            if (pinA) {
                const float nu = static_cast<float>(2.0 * uAxis - static_cast<double>(origUvs[a].u));
                if (std::isfinite(nu) && std::isfinite(origUvs[a].v)) {
                    mesh.uvs[b] = Vec2{nu, origUvs[a].v};
                }
            } else if (pinB) {
                const float nu = static_cast<float>(2.0 * uAxis - static_cast<double>(origUvs[b].u));
                if (std::isfinite(nu) && std::isfinite(origUvs[b].v)) {
                    mesh.uvs[a] = Vec2{nu, origUvs[b].v};
                }
            } else {
                const double halfDu = 0.5 * (static_cast<double>(origUvs[b].u) - static_cast<double>(origUvs[a].u));
                const double avgV = 0.5 * (static_cast<double>(origUvs[a].v) + static_cast<double>(origUvs[b].v));
                const float uA = static_cast<float>(uAxis - halfDu);
                const float uB = static_cast<float>(uAxis + halfDu);
                const float vAvg = static_cast<float>(avgV);
                if (std::isfinite(uA) && std::isfinite(uB) && std::isfinite(vAvg)) {
                    mesh.uvs[a] = Vec2{uA, vAvg};
                    mesh.uvs[b] = Vec2{uB, vAvg};
                }
            }
        }
        // 中轴未配对顶点对齐到精确 uAxis
        for (const std::uint32_t uv : selUvs) {
            if (!used[uv] && !isPinned(uv) && std::fabs(static_cast<double>(origUvs[uv].u) - uAxis) <= centerEps) {
                const float nu = static_cast<float>(uAxis);
                if (std::isfinite(nu)) {
                    mesh.uvs[uv].u = nu;
                }
            }
        }
    }

    // 翻转 / 面积塌缩二分回退保护（成对同步回退，保持对称且绝不翻转）
    auto faceFlippedOrCollapsed = [&](std::uint32_t f, double origArea) -> bool {
        if (std::fabs(origArea) <= 1e-12) {
            return false;
        }
        const double curArea = faceSignedUvArea(mesh, f);
        if (!std::isfinite(curArea)) {
            return true;
        }
        if (origArea > 0.0) {
            return curArea <= origArea * 0.05;
        }
        return curArea >= origArea * 0.05;
    };

    for (int step = 0; step < 6; ++step) {
        std::vector<std::uint32_t> badVerts;
        std::vector<std::uint8_t> badMask(nv, 0);
        for (std::size_t i = 0; i < touchedFaces.size(); ++i) {
            const std::uint32_t f = touchedFaces[i];
            if (!faceFlippedOrCollapsed(f, origAreas[i])) {
                continue;
            }
            const Face& face = mesh.faces[f];
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
                if (uv < nv && !badMask[uv]) {
                    badMask[uv] = 1;
                    badVerts.push_back(uv);
                    const std::uint32_t p = partner[uv];
                    if (p < nv && !badMask[p]) {
                        badMask[p] = 1;
                        badVerts.push_back(p);
                    }
                }
            }
        }
        if (badVerts.empty()) {
            break;
        }
        const float alpha = (step == 5) ? 0.0f : 0.5f;
        for (const std::uint32_t uv : badVerts) {
            mesh.uvs[uv].u = origUvs[uv].u + alpha * (mesh.uvs[uv].u - origUvs[uv].u);
            mesh.uvs[uv].v = origUvs[uv].v + alpha * (mesh.uvs[uv].v - origUvs[uv].v);
        }
    }

    int moved = 0;
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (!std::isfinite(mesh.uvs[uv].u) || !std::isfinite(mesh.uvs[uv].v)) {
            mesh.uvs[uv] = origUvs[uv];
            continue;
        }
        if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
            || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
            ++moved;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(touchedIslands.size());
    if (moved == 0) {
        res.note = "选中 UV 已处于对称状态，无需改动";
    }
    return res;
}

ToolResult mapBorder(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                     const std::vector<std::uint8_t>* pinned)
{
    ToolResult res;
    if (!topo.built()) {
        res.error = "UV 拓扑未就绪";
        return res;
    }
    if (mesh.uvs.empty() || mesh.faces.empty()) {
        res.error = "当前网格为空";
        return res;
    }
    const std::vector<std::uint32_t> islands = scopeIslands(mesh, topo, sel);
    if (islands.empty()) {
        res.error = "没有可映射边界的有效 UV 壳";
        return res;
    }

    const bool hasPins = pinned != nullptr && pinned->size() == mesh.uvs.size();
    auto isPinned = [hasPins, pinned](std::uint32_t uv) { return hasPins && (*pinned)[uv] != 0; };

    const std::uint32_t nv = static_cast<std::uint32_t>(mesh.uvs.size());
    const std::vector<Vec2> origUvs = mesh.uvs;

    std::vector<std::vector<std::uint32_t>> islandFaces(topo.islandCount());
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < islandFaces.size()) {
            islandFaces[isl].push_back(f);
        }
    }

    auto faceFlippedOrCollapsed = [&](std::uint32_t f, double origArea) -> bool {
        if (std::fabs(origArea) <= 1e-12) {
            return false;
        }
        const double curArea = faceSignedUvArea(mesh, f);
        if (!std::isfinite(curArea)) {
            return true;
        }
        if (origArea > 0.0) {
            return curArea <= 1e-10;
        }
        return curArea >= -1e-10;
    };

    int processedIslands = 0;
    for (const std::uint32_t isl : islands) {
        if (isl >= islandFaces.size() || islandFaces[isl].empty()) {
            continue;
        }
        const std::vector<std::uint32_t>& faces = islandFaces[isl];
        std::vector<std::uint8_t> inIslandFace(mesh.faces.size(), 0);
        for (const std::uint32_t f : faces) {
            inIslandFace[f] = 1;
        }

        // 1) 收集该孤岛的全部边界边
        std::vector<StraightenEdge> allBoundaryEdges;
        std::unordered_map<std::uint64_t, std::uint32_t> boundaryEdgeFace;
        auto edgeKey = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t {
            if (a > b) {
                std::swap(a, b);
            }
            return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
        };
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ed = topo.edge(e);
            if (!ed.boundary() || ed.faces.empty()) {
                continue;
            }
            if (ed.a >= nv || ed.b >= nv || ed.a == ed.b) {
                continue;
            }
            if (ed.faces[0] < inIslandFace.size() && inIslandFace[ed.faces[0]]) {
                allBoundaryEdges.push_back({ed.a, ed.b});
                boundaryEdgeFace[edgeKey(ed.a, ed.b)] = ed.faces[0];
            }
        }
        if (allBoundaryEdges.empty()) {
            continue;
        }

        // 2) 选取包围盒面积/周长最大的外边界环连通分量
        StraightenUf loopUf(nv);
        for (const StraightenEdge& ed : allBoundaryEdges) {
            loopUf.unite(ed.a, ed.b);
        }
        std::unordered_map<std::uint32_t, std::vector<StraightenEdge>> loopGroups;
        for (const StraightenEdge& ed : allBoundaryEdges) {
            loopGroups[loopUf.find(ed.a)].push_back(ed);
        }
        const std::vector<StraightenEdge>* outerEdgesPtr = nullptr;
        double bestScore = -1.0;
        for (const auto& kv : loopGroups) {
            UvBox b;
            double perim = 0.0;
            for (const StraightenEdge& ed : kv.second) {
                b.expand(mesh.uvs[ed.a]);
                b.expand(mesh.uvs[ed.b]);
                perim += std::hypot(static_cast<double>(mesh.uvs[ed.b].u - mesh.uvs[ed.a].u),
                                    static_cast<double>(mesh.uvs[ed.b].v - mesh.uvs[ed.a].v));
            }
            const double area = static_cast<double>(std::max(0.0f, b.spanU()))
                                * static_cast<double>(std::max(0.0f, b.spanV()));
            const double score = area + perim * 1e-4;
            if (score > bestScore) {
                bestScore = score;
                outerEdgesPtr = &kv.second;
            }
        }
        if (!outerEdgesPtr || outerEdgesPtr->size() < 3) {
            continue;
        }
        const std::vector<StraightenEdge>& outerEdges = *outerEdgesPtr;

        // 3) 按面角方向追踪有序闭合外边界环
        std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> dirNext;
        std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> undirAdj;
        for (const StraightenEdge& ed : outerEdges) {
            undirAdj[ed.a].push_back(ed.b);
            undirAdj[ed.b].push_back(ed.a);
            const auto fit = boundaryEdgeFace.find(edgeKey(ed.a, ed.b));
            if (fit != boundaryEdgeFace.end()) {
                const Face& face = mesh.faces[fit->second];
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const std::uint32_t u0 = mesh.corners[face.firstCorner + k].uv;
                    const std::uint32_t u1 = mesh.corners[face.firstCorner + ((k + 1) % face.cornerCount)].uv;
                    if ((u0 == ed.a && u1 == ed.b) || (u0 == ed.b && u1 == ed.a)) {
                        dirNext[u0].push_back(u1);
                        break;
                    }
                }
            }
        }

        std::vector<std::uint32_t> loop;
        loop.reserve(outerEdges.size());
        std::vector<std::uint8_t> visited(nv, 0);
        const std::uint32_t startV = outerEdges[0].a;
        std::uint32_t cur = startV;
        for (std::size_t step = 0; step < outerEdges.size() + 2; ++step) {
            if (visited[cur]) {
                break;
            }
            visited[cur] = 1;
            loop.push_back(cur);
            std::uint32_t nxt = kInvalidIndex;
            const auto dit = dirNext.find(cur);
            if (dit != dirNext.end()) {
                for (const std::uint32_t cand : dit->second) {
                    if (!visited[cand]) {
                        nxt = cand;
                        break;
                    }
                }
            }
            if (nxt == kInvalidIndex) {
                const auto uit = undirAdj.find(cur);
                if (uit != undirAdj.end()) {
                    for (const std::uint32_t cand : uit->second) {
                        if (!visited[cand]) {
                            nxt = cand;
                            break;
                        }
                    }
                }
            }
            if (nxt == kInvalidIndex) {
                break;
            }
            cur = nxt;
        }
        if (loop.size() < 3) {
            continue;
        }

        // 记录原始面面积与总朝向
        std::vector<double> origAreas(faces.size(), 0.0);
        double totalFaceSignedArea = 0.0;
        for (std::size_t i = 0; i < faces.size(); ++i) {
            origAreas[i] = faceSignedUvArea(mesh, faces[i]);
            totalFaceSignedArea += origAreas[i];
        }

        // 4) 计算外边界环有符号面积以保持原手性（防止翻转）
        double loopSignedArea = 0.0;
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const Vec2& p0 = mesh.uvs[loop[i]];
            const Vec2& p1 = mesh.uvs[loop[(i + 1) % loop.size()]];
            loopSignedArea += static_cast<double>(p0.u) * static_cast<double>(p1.v)
                              - static_cast<double>(p1.u) * static_cast<double>(p0.v);
        }
        loopSignedArea *= 0.5;
        const bool ccw = (std::fabs(loopSignedArea) > 1e-12) ? (loopSignedArea > 0.0) : (totalFaceSignedArea >= 0.0);

        // 5) 若外边界已经完整落在 [0,1]x[0,1] 方形边界上，直接跳过以保证严格幂等
        UvBox loopBox;
        bool allOnUnitSquare = true;
        for (const std::uint32_t uv : loop) {
            const Vec2& p = mesh.uvs[uv];
            loopBox.expand(p);
            const bool inRange = (p.u >= -1e-4f && p.u <= 1.0f + 1e-4f && p.v >= -1e-4f && p.v <= 1.0f + 1e-4f);
            const bool onEdge = (std::fabs(p.u) <= 1e-4f || std::fabs(p.u - 1.0f) <= 1e-4f
                                 || std::fabs(p.v) <= 1e-4f || std::fabs(p.v - 1.0f) <= 1e-4f);
            if (!inRange || !onEdge) {
                allOnUnitSquare = false;
            }
        }
        if (allOnUnitSquare && loopBox.spanU() > 1.0f - 1e-3f && loopBox.spanV() > 1.0f - 1e-3f) {
            ++processedIslands;
            continue;
        }

        // 选取左下角顶点作为 (0,0) 起点（保留角点顺序并保证幂等）
        std::size_t bestStartIdx = 0;
        double bestStartScore = 1e30;
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const Vec2& p = mesh.uvs[loop[i]];
            const double du = static_cast<double>(p.u) - static_cast<double>(loopBox.minU);
            const double dv = static_cast<double>(p.v) - static_cast<double>(loopBox.minV);
            const double score = du + dv;
            if (score < bestStartScore - 1e-9
                || (std::fabs(score - bestStartScore) <= 1e-9
                    && (p.u < mesh.uvs[loop[bestStartIdx]].u - 1e-6f
                        || (std::fabs(p.u - mesh.uvs[loop[bestStartIdx]].u) <= 1e-6f
                            && loop[i] < loop[bestStartIdx])))) {
                bestStartScore = score;
                bestStartIdx = i;
            }
        }
        std::rotate(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(bestStartIdx), loop.end());

        // 6) 按弧长比例映射到 [0, 1]×[0, 1] 方形边界
        const std::size_t k = loop.size();
        std::vector<double> cumLen(k + 1, 0.0);
        for (std::size_t i = 0; i < k; ++i) {
            const Vec2& p0 = mesh.uvs[loop[i]];
            const Vec2& p1 = mesh.uvs[loop[(i + 1) % k]];
            const double seg = std::hypot(static_cast<double>(p1.u - p0.u), static_cast<double>(p1.v - p0.v));
            cumLen[i + 1] = cumLen[i] + seg;
        }
        const double totalLen = cumLen[k];

        std::vector<std::uint8_t> isOuterVert(nv, 0);
        for (std::size_t i = 0; i < k; ++i) {
            const std::uint32_t uv = loop[i];
            isOuterVert[uv] = 1;
            if (isPinned(uv)) {
                continue;
            }
            const double frac = (totalLen > 1e-8) ? (cumLen[i] / totalLen)
                                                  : (static_cast<double>(i) / static_cast<double>(k));
            const double t = std::max(0.0, std::min(4.0, frac * 4.0));
            double su = 0.0;
            double sv = 0.0;
            if (ccw) {
                if (t < 1.0) {
                    su = t;
                    sv = 0.0;
                } else if (t < 2.0) {
                    su = 1.0;
                    sv = t - 1.0;
                } else if (t < 3.0) {
                    su = 3.0 - t;
                    sv = 1.0;
                } else {
                    su = 0.0;
                    sv = std::max(0.0, 4.0 - t);
                }
            } else {
                if (t < 1.0) {
                    su = 0.0;
                    sv = t;
                } else if (t < 2.0) {
                    su = t - 1.0;
                    sv = 1.0;
                } else if (t < 3.0) {
                    su = 1.0;
                    sv = 3.0 - t;
                } else {
                    su = std::max(0.0, 4.0 - t);
                    sv = 0.0;
                }
            }
            if (std::isfinite(su) && std::isfinite(sv)) {
                mesh.uvs[uv] = Vec2{static_cast<float>(su), static_cast<float>(sv)};
            }
        }

        ++processedIslands;

        bool boundaryMoved = false;
        for (const std::uint32_t uv : loop) {
            if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
                || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
                boundaryMoved = true;
                break;
            }
        }

        // 7) 固定边界点，对壳内部点做初始化映射 + 拉普拉斯/调和松弛过渡
        std::vector<std::uint8_t> inIslandVert(nv, 0);
        std::vector<std::uint32_t> interiorVerts;
        UvBox islOrigBox;
        for (const std::uint32_t f : faces) {
            const Face& face = mesh.faces[f];
            for (std::uint32_t c = 0; c < face.cornerCount; ++c) {
                const std::uint32_t uv = mesh.corners[face.firstCorner + c].uv;
                if (uv < nv && !inIslandVert[uv]) {
                    inIslandVert[uv] = 1;
                    islOrigBox.expand(origUvs[uv]);
                    if (!isOuterVert[uv] && !isPinned(uv)) {
                        interiorVerts.push_back(uv);
                    }
                }
            }
        }

        if (boundaryMoved && !interiorVerts.empty()) {
            const double spanU = std::max(1e-6, static_cast<double>(islOrigBox.spanU()));
            const double spanV = std::max(1e-6, static_cast<double>(islOrigBox.spanV()));
            for (const std::uint32_t uv : interiorVerts) {
                const double nu = std::max(0.02, std::min(0.98, (static_cast<double>(origUvs[uv].u) - islOrigBox.minU) / spanU));
                const double nvCoord = std::max(0.02, std::min(0.98, (static_cast<double>(origUvs[uv].v) - islOrigBox.minV) / spanV));
                mesh.uvs[uv] = Vec2{static_cast<float>(nu), static_cast<float>(nvCoord)};
            }

            auto relaxPass = [&](int maxIter, double damping) {
                for (int iter = 0; iter < maxIter; ++iter) {
                    double maxDelta = 0.0;
                    for (const std::uint32_t uv : interiorVerts) {
                        const std::vector<std::uint32_t> vEdges = topo.vertexEdges(uv);
                        if (vEdges.empty()) {
                            continue;
                        }
                        double sumU = 0.0;
                        double sumV = 0.0;
                        int deg = 0;
                        for (const std::uint32_t e : vEdges) {
                            const UvEdge& ed = topo.edge(e);
                            const std::uint32_t nb = (ed.a == uv) ? ed.b : ed.a;
                            if (nb < nv && inIslandVert[nb]
                                && std::isfinite(mesh.uvs[nb].u) && std::isfinite(mesh.uvs[nb].v)) {
                                sumU += mesh.uvs[nb].u;
                                sumV += mesh.uvs[nb].v;
                                ++deg;
                            }
                        }
                        if (deg == 0) {
                            continue;
                        }
                        const Vec2 prev = mesh.uvs[uv];
                        const double targetU = sumU / static_cast<double>(deg);
                        const double targetV = sumV / static_cast<double>(deg);
                        const double nu = prev.u + damping * (targetU - prev.u);
                        const double nvCoord = prev.v + damping * (targetV - prev.v);
                        if (std::isfinite(nu) && std::isfinite(nvCoord)) {
                            const double delta = std::hypot(nu - prev.u, nvCoord - prev.v);
                            if (delta > maxDelta) {
                                maxDelta = delta;
                            }
                            mesh.uvs[uv] = Vec2{static_cast<float>(nu), static_cast<float>(nvCoord)};
                        }
                    }
                    if (maxDelta < 1e-6) {
                        break;
                    }
                }
            };

            relaxPass(64, 0.7);

            // 若仍存在局部翻转面，继续调和迭代收束至凸边界无翻面嵌入
            bool anyFlip = false;
            for (std::size_t i = 0; i < faces.size(); ++i) {
                if (faceFlippedOrCollapsed(faces[i], origAreas[i])) {
                    anyFlip = true;
                    break;
                }
            }
            if (anyFlip) {
                relaxPass(96, 1.0);
            }
        }
    }

    if (processedIslands == 0) {
        mesh.uvs = origUvs;
        res.error = "所选 UV 壳无外边界（如封闭网格），无法映射边界";
        return res;
    }

    int moved = 0;
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (!std::isfinite(mesh.uvs[uv].u) || !std::isfinite(mesh.uvs[uv].v)) {
            mesh.uvs[uv] = origUvs[uv];
            continue;
        }
        if (std::fabs(mesh.uvs[uv].u - origUvs[uv].u) > kEps
            || std::fabs(mesh.uvs[uv].v - origUvs[uv].v) > kEps) {
            ++moved;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = processedIslands;
    if (moved == 0) {
        res.note = "外边界已映射到 [0, 1] 方形边界，无需改动";
    }
    return res;
}

// ---------------------------------------------------------------------------
// 批次 99：Maya 热盒零散实用项补齐（捕捉和堆叠 / 捕捉到一起 / 删除 UV / 朝向目标 /
//          单轴排布 / 单轴展开 / 基于法线的映射 / 12 项选择转换与扩缩细分）
// ---------------------------------------------------------------------------

namespace {

struct SharedUvShell {
    std::vector<std::uint32_t> uvs;
    std::vector<std::uint32_t> faces;
    double uvArea = 0.0;
    UvBox box;
};

/// 按「共享 UV 顶点连通分量」收集 UV 壳（防 bowtie 撕裂）。
/// requireExplicitSelection=true 时空选区直接返回空；false 时空选区取全部壳。
std::vector<SharedUvShell> collectSharedUvShells(const Mesh& mesh, const UvTopology& topo,
                                                 const Selection& sel, bool requireExplicitSelection)
{
    std::vector<SharedUvShell> out;
    if (mesh.uvs.empty() || mesh.faces.empty()) {
        return out;
    }
    if (requireExplicitSelection && sel.empty()) {
        return out;
    }
    const std::size_t nv = mesh.uvs.size();
    std::vector<std::uint32_t> parent(nv);
    std::iota(parent.begin(), parent.end(), 0u);
    auto findRoot = [&](std::uint32_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&](std::uint32_t a, std::uint32_t b) {
        a = findRoot(a);
        b = findRoot(b);
        if (a != b) {
            if (a < b) parent[b] = a;
            else parent[a] = b;
        }
    };

    std::vector<std::uint8_t> uvUsed(nv, 0);
    for (const Face& fc : mesh.faces) {
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        std::uint32_t firstUv = kInvalidIndex;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv >= nv) continue;
            uvUsed[uv] = 1;
            if (firstUv == kInvalidIndex) firstUv = uv;
            else unite(firstUv, uv);
        }
    }

    std::vector<std::uint8_t> scopeMask(nv, 0);
    if (sel.empty()) {
        scopeMask = uvUsed;
    } else {
        const std::vector<std::uint32_t> selUvs = selectedUvVertices(mesh, topo, sel);
        for (const std::uint32_t uv : selUvs) {
            if (uv < nv && uvUsed[uv]) {
                scopeMask[uv] = 1;
            }
        }
    }

    std::unordered_map<std::uint32_t, std::size_t> rootToShell;
    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (!scopeMask[uv]) continue;
        const std::uint32_t r = findRoot(uv);
        if (rootToShell.find(r) == rootToShell.end()) {
            const std::size_t idx = out.size();
            rootToShell[r] = idx;
            out.emplace_back();
        }
    }
    if (out.empty()) {
        return out;
    }

    for (std::uint32_t uv = 0; uv < nv; ++uv) {
        if (!uvUsed[uv]) continue;
        auto it = rootToShell.find(findRoot(uv));
        if (it != rootToShell.end()) {
            out[it->second].uvs.push_back(uv);
            out[it->second].box.expand(mesh.uvs[uv]);
        }
    }
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        const std::uint32_t uv0 = mesh.corners[fc.firstCorner].uv;
        if (uv0 >= nv) continue;
        auto it = rootToShell.find(findRoot(uv0));
        if (it != rootToShell.end()) {
            out[it->second].faces.push_back(f);
            out[it->second].uvArea += std::fabs(static_cast<double>(uvFaceSignedArea(mesh, f)));
        }
    }
    return out;
}

/// 压缩未被引用的 UV 顶点并同步重映射 mesh.corners[*].uv（不修改 3D 顶点与面结构）。
std::size_t compactUnusedUvs(Mesh& mesh)
{
    const std::size_t oldN = mesh.uvs.size();
    std::vector<std::uint8_t> used(oldN, 0);
    for (const Face& fc : mesh.faces) {
        if (fc.cornerCount == 0
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < oldN) {
                used[uv] = 1;
            }
        }
    }
    std::vector<std::uint32_t> remap(oldN, kInvalidIndex);
    std::vector<Vec2> newUvs;
    newUvs.reserve(oldN);
    for (std::size_t i = 0; i < oldN; ++i) {
        if (used[i]) {
            remap[i] = static_cast<std::uint32_t>(newUvs.size());
            newUvs.push_back(mesh.uvs[i]);
        }
    }
    const std::size_t removed = oldN - newUvs.size();
    if (removed == 0) {
        return 0;
    }
    for (Corner& c : mesh.corners) {
        if (c.uv < oldN && remap[c.uv] != kInvalidIndex) {
            c.uv = remap[c.uv];
        }
    }
    mesh.uvs = std::move(newUvs);
    return removed;
}

/// 计算壳的主方向角（优先取最长边界边方向，无边界边时取最长边方向，归一到 [-pi/2, pi/2)）。
bool computeShellPrincipalAngle(const Mesh& mesh, const UvTopology& topo,
                                const SharedUvShell& shell, float& outAngle)
{
    std::vector<std::uint8_t> inShell(mesh.uvs.size(), 0);
    for (const std::uint32_t uv : shell.uvs) {
        if (uv < inShell.size()) {
            inShell[uv] = 1;
        }
    }
    auto findBestEdge = [&](bool boundaryOnly) -> bool {
        double bestLenSq = 1e-12;
        float bestAng = 0.0f;
        bool found = false;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (boundaryOnly && !ue.boundary()) continue;
            if (ue.a >= inShell.size() || ue.b >= inShell.size()) continue;
            if (!inShell[ue.a] || !inShell[ue.b]) continue;
            const Vec2& pa = mesh.uvs[ue.a];
            const Vec2& pb = mesh.uvs[ue.b];
            const double du = static_cast<double>(pb.u) - pa.u;
            const double dv = static_cast<double>(pb.v) - pa.v;
            const double lenSq = du * du + dv * dv;
            if (lenSq > 1e-12) {
                const float ang = wrapHalfPi(static_cast<float>(std::atan2(dv, du)));
                const bool longer = !found || (lenSq > bestLenSq * (1.0 + 1e-4));
                const bool tiedMoreHoriz = found
                    && (std::fabs(lenSq - bestLenSq) <= bestLenSq * 1e-4)
                    && (std::fabs(ang) + 1e-5f < std::fabs(bestAng));
                if (longer || tiedMoreHoriz) {
                    bestLenSq = std::max(bestLenSq, lenSq);
                    bestAng = ang;
                    found = true;
                }
            }
        }
        if (found) {
            outAngle = bestAng;
        }
        return found;
    };
    if (findBestEdge(true)) return true;
    return findBestEdge(false);
}

/// 收集选区涉及的面掩码：面/孤岛模式取 sel.faces；点/边模式优先全含面，无全含面则取关联面。
std::vector<std::uint8_t> deriveSelectionFaceMask(const Mesh& mesh, const UvTopology& topo,
                                                  const Selection& sel, bool preferContained)
{
    const std::size_t nf = mesh.faces.size();
    std::vector<std::uint8_t> mask(nf, 0);
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        const std::size_t n = std::min(nf, sel.faces.size());
        for (std::size_t f = 0; f < n; ++f) {
            mask[f] = sel.faces[f] ? 1 : 0;
        }
        return mask;
    }
    const std::vector<std::uint32_t> selUvs = selectedUvVertices(mesh, topo, sel);
    std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
    for (const std::uint32_t uv : selUvs) {
        if (uv < vmask.size()) vmask[uv] = 1;
    }
    std::vector<std::uint8_t> contained(nf, 0);
    std::vector<std::uint8_t> incident(nf, 0);
    std::size_t containedCount = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(nf); ++f) {
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        bool allIn = true;
        bool anyIn = false;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < vmask.size() && vmask[uv]) anyIn = true;
            else allIn = false;
        }
        if (allIn) {
            contained[f] = 1;
            ++containedCount;
        }
        if (anyIn) {
            incident[f] = 1;
        }
    }
    if (preferContained && containedCount > 0) {
        return contained;
    }
    return incident;
}

} // namespace

ToolResult snapAndStackShells(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可操作的 UV 网格";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先选择至少两个 UV 壳";
        return res;
    }
    const std::vector<SharedUvShell> shells = collectSharedUvShells(mesh, topo, sel, true);
    if (shells.size() < 2) {
        res.error = "至少需要两个 UV 壳才能执行捕捉和堆叠";
        return res;
    }

    std::size_t refIdx = 0;
    for (std::size_t i = 1; i < shells.size(); ++i) {
        if (shells[i].uvArea > shells[refIdx].uvArea + 1e-12) {
            refIdx = i;
        }
    }
    const UvBox& refBox = shells[refIdx].box;
    if (!refBox.valid) {
        res.error = "参考 UV 壳包围盒无效";
        return res;
    }
    const float refCu = refBox.centerU();
    const float refCv = refBox.centerV();
    int moved = 0;
    for (std::size_t i = 0; i < shells.size(); ++i) {
        if (i == refIdx || !shells[i].box.valid) {
            continue;
        }
        const float du = refCu - shells[i].box.centerU();
        const float dv = refCv - shells[i].box.centerV();
        if (!std::isfinite(du) || !std::isfinite(dv)) {
            continue;
        }
        if (std::fabs(du) > 1e-6f || std::fabs(dv) > 1e-6f) {
            translateUvs(mesh, shells[i].uvs, du, dv);
            ++moved;
        }
    }
    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(shells.size());
    if (moved == 0) {
        res.note = "选中 UV 壳已叠合对齐，无需移动";
    }
    return res;
}

ToolResult snapShellsTogether(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可操作的 UV 网格";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先选择至少两个 UV 壳";
        return res;
    }
    std::vector<SharedUvShell> shells = collectSharedUvShells(mesh, topo, sel, true);
    if (shells.size() < 2) {
        res.error = "至少需要两个 UV 壳才能捕捉到一起";
        return res;
    }

    // 预标记边界 UV 顶点，优先用边界点计算壳间最近捕捉点对。
    std::vector<std::uint8_t> isBoundaryUv(mesh.uvs.size(), 0);
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        const UvEdge& ue = topo.edge(e);
        if (ue.boundary()) {
            if (ue.a < isBoundaryUv.size()) isBoundaryUv[ue.a] = 1;
            if (ue.b < isBoundaryUv.size()) isBoundaryUv[ue.b] = 1;
        }
    }
    auto sampleShellVerts = [&](const SharedUvShell& s, std::size_t cap) {
        std::vector<std::uint32_t> pts;
        pts.reserve(s.uvs.size());
        for (const std::uint32_t uv : s.uvs) {
            if (uv < isBoundaryUv.size() && isBoundaryUv[uv]) {
                pts.push_back(uv);
            }
        }
        if (pts.empty()) {
            pts = s.uvs;
        }
        if (pts.size() > cap) {
            std::vector<std::uint32_t> sub;
            sub.reserve(cap);
            const double stride = static_cast<double>(pts.size()) / static_cast<double>(cap);
            for (std::size_t k = 0; k < cap; ++k) {
                sub.push_back(pts[static_cast<std::size_t>(k * stride)]);
            }
            pts = std::move(sub);
        }
        return pts;
    };

    std::size_t refIdx = 0;
    for (std::size_t i = 1; i < shells.size(); ++i) {
        if (shells[i].uvArea > shells[refIdx].uvArea + 1e-12) {
            refIdx = i;
        }
    }
    const float refCu = shells[refIdx].box.centerU();
    const float refCv = shells[refIdx].box.centerV();

    std::vector<std::size_t> order;
    order.reserve(shells.size() - 1);
    for (std::size_t i = 0; i < shells.size(); ++i) {
        if (i != refIdx) {
            order.push_back(i);
        }
    }
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const double da = std::hypot(shells[a].box.centerU() - refCu, shells[a].box.centerV() - refCv);
        const double db = std::hypot(shells[b].box.centerU() - refCu, shells[b].box.centerV() - refCv);
        return da < db;
    });

    std::vector<Vec2> anchoredPts;
    for (const std::uint32_t uv : sampleShellVerts(shells[refIdx], 256)) {
        anchoredPts.push_back(mesh.uvs[uv]);
    }

    int moved = 0;
    for (const std::size_t idx : order) {
        const std::vector<std::uint32_t> movPts = sampleShellVerts(shells[idx], 256);
        if (movPts.empty() || anchoredPts.empty()) {
            continue;
        }
        double bestDistSq = std::numeric_limits<double>::infinity();
        float bestDu = 0.0f;
        float bestDv = 0.0f;
        for (const std::uint32_t uv : movPts) {
            const Vec2& p = mesh.uvs[uv];
            for (const Vec2& q : anchoredPts) {
                const double du = static_cast<double>(q.u) - p.u;
                const double dv = static_cast<double>(q.v) - p.v;
                const double dSq = du * du + dv * dv;
                if (dSq < bestDistSq) {
                    bestDistSq = dSq;
                    bestDu = static_cast<float>(du);
                    bestDv = static_cast<float>(dv);
                }
            }
        }
        if (std::isfinite(bestDu) && std::isfinite(bestDv)
            && (std::fabs(bestDu) > 1e-6f || std::fabs(bestDv) > 1e-6f)) {
            translateUvs(mesh, shells[idx].uvs, bestDu, bestDv);
            ++moved;
        }
        if (anchoredPts.size() < 512) {
            for (const std::uint32_t uv : movPts) {
                anchoredPts.push_back(mesh.uvs[uv]);
                if (anchoredPts.size() >= 512) break;
            }
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(shells.size());
    if (moved == 0) {
        res.note = "选中 UV 壳已捕捉贴合，无需移动";
    }
    return res;
}

ToolResult deleteUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可操作的 UV 网格";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先在 UV 点或面模式下选择要删除的 UV";
        return res;
    }
    if (sel.mode == SelMode::Edge) {
        res.error = "删除 UV 仅支持 UV 点或面模式（边模式请使用切割或合并）";
        return res;
    }

    const std::size_t nv = mesh.uvs.size();
    if (sel.mode == SelMode::Vertex) {
        std::vector<std::vector<std::uint32_t>> uvFaces(nv);
        for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
            const Face& fc = mesh.faces[f];
            if (fc.cornerCount < 3
                || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
                continue;
            }
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                if (uv < nv) {
                    uvFaces[uv].push_back(f);
                }
            }
        }
        for (auto& fl : uvFaces) {
            std::sort(fl.begin(), fl.end());
            fl.erase(std::unique(fl.begin(), fl.end()), fl.end());
        }

        int splitVerts = 0;
        int isolatedSelected = 0;
        const std::size_t vn = std::min(sel.verts.size(), nv);
        for (std::uint32_t uv = 0; uv < static_cast<std::uint32_t>(vn); ++uv) {
            if (!sel.verts[uv]) continue;
            if (uvFaces[uv].empty()) {
                ++isolatedSelected;
                continue;
            }
            if (uvFaces[uv].size() <= 1) {
                continue;
            }
            const Vec2 coord = mesh.uvs[uv];
            for (std::size_t fi = 1; fi < uvFaces[uv].size(); ++fi) {
                const std::uint32_t f = uvFaces[uv][fi];
                const std::uint32_t newUv = mesh.addUv(coord);
                const Face& fc = mesh.faces[f];
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    Corner& c = mesh.corners[fc.firstCorner + k];
                    if (c.uv == uv) {
                        c.uv = newUv;
                    }
                }
            }
            ++splitVerts;
        }

        const std::size_t removedUnused = compactUnusedUvs(mesh);
        if (splitVerts == 0 && removedUnused == 0) {
            res.error = "选中的 UV 点已被单面独占，无法继续删除（如需清空请在面模式下删除或清空通道）";
            return res;
        }
        res.ok = true;
        res.changed = splitVerts + static_cast<int>(removedUnused);
        res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
        if (splitVerts > 0 && removedUnused > 0) {
            res.note = "已分离共享 UV 点并清理孤立 UV";
        } else if (splitVerts > 0) {
            res.note = "已分离选中共享 UV 顶点（3D 几何完整保留）";
        } else if (isolatedSelected > 0) {
            res.note = "已清理未被引用的孤立 UV 顶点";
        }
        return res;
    }

    // 面 / 孤岛模式：将选中面与未选中面断开共享 UV，并将选中面 UV 清理重置到独立 (0, 0) 后压缩悬空点。
    const std::size_t nf = mesh.faces.size();
    std::vector<std::uint8_t> faceSel(nf, 0);
    std::size_t selFaceCount = 0;
    const std::size_t fn = std::min(nf, sel.faces.size());
    for (std::size_t f = 0; f < fn; ++f) {
        if (sel.faces[f]) {
            faceSel[f] = 1;
            ++selFaceCount;
        }
    }
    if (selFaceCount == 0) {
        res.error = "请先选择要删除 UV 的面";
        return res;
    }

    std::vector<std::uint8_t> usedByUnselected(nv, 0);
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(nf); ++f) {
        if (faceSel[f]) continue;
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < nv) {
                usedByUnselected[uv] = 1;
            }
        }
    }

    int clearedFaces = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(nf); ++f) {
        if (!faceSel[f]) continue;
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        bool faceModified = false;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            Corner& c = mesh.corners[fc.firstCorner + k];
            const bool sharedOut = (c.uv < nv && usedByUnselected[c.uv] != 0);
            const bool nonZero = (c.uv >= mesh.uvs.size())
                || std::fabs(mesh.uvs[c.uv].u) > 1e-7f
                || std::fabs(mesh.uvs[c.uv].v) > 1e-7f;
            if (sharedOut || nonZero) {
                const std::uint32_t zeroUv = mesh.addUv(Vec2{0.0f, 0.0f});
                c.uv = zeroUv;
                faceModified = true;
            }
        }
        if (faceModified) {
            ++clearedFaces;
        }
    }

    compactUnusedUvs(mesh);
    res.ok = true;
    res.changed = clearedFaces;
    res.islands = static_cast<int>(scopeIslands(mesh, topo, sel).size());
    res.note = clearedFaces > 0
        ? "已分离并清理选中面的 UV（3D 几何完整保留）"
        : "选中面的 UV 已处于清理状态";
    return res;
}

ToolResult orientShellsToTarget(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可操作的 UV 网格";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先选择至少一个 UV 壳或参考边";
        return res;
    }
    if (sel.mode == SelMode::Edge) {
        return alignIslandsToSelectedEdge(mesh, topo, sel, OrientAxis::Auto);
    }

    const std::vector<SharedUvShell> shells = collectSharedUvShells(mesh, topo, sel, true);
    if (shells.empty()) {
        res.error = "未找到可定向的 UV 壳";
        return res;
    }
    if (shells.size() == 1) {
        return orientIslands(mesh, topo, sel, OrientAxis::Auto);
    }

    std::size_t refIdx = 0;
    for (std::size_t i = 1; i < shells.size(); ++i) {
        if (shells[i].uvArea > shells[refIdx].uvArea + 1e-12) {
            refIdx = i;
        }
    }
    float refAngle = 0.0f;
    if (!computeShellPrincipalAngle(mesh, topo, shells[refIdx], refAngle)) {
        res.error = "参考 UV 壳退化，无法确定目标方向";
        return res;
    }

    int rotated = 0;
    for (std::size_t i = 0; i < shells.size(); ++i) {
        if (i == refIdx || !shells[i].box.valid) {
            continue;
        }
        float curAngle = 0.0f;
        if (!computeShellPrincipalAngle(mesh, topo, shells[i], curAngle)) {
            continue;
        }
        const float delta = wrapHalfPi(refAngle - curAngle);
        if (std::fabs(delta) <= 1e-4f) {
            continue;
        }
        const double ca = std::cos(static_cast<double>(delta));
        const double sa = std::sin(static_cast<double>(delta));
        const double cu = static_cast<double>(shells[i].box.centerU());
        const double cv = static_cast<double>(shells[i].box.centerV());
        for (const std::uint32_t uv : shells[i].uvs) {
            const double x = static_cast<double>(mesh.uvs[uv].u) - cu;
            const double y = static_cast<double>(mesh.uvs[uv].v) - cv;
            const double nu = cu + x * ca - y * sa;
            const double nvCoord = cv + x * sa + y * ca;
            if (std::isfinite(nu) && std::isfinite(nvCoord)) {
                mesh.uvs[uv] = Vec2{static_cast<float>(nu), static_cast<float>(nvCoord)};
            }
        }
        ++rotated;
    }

    res.ok = true;
    res.changed = rotated;
    res.islands = static_cast<int>(shells.size());
    if (rotated == 0) {
        res.note = "选中 UV 壳方向已与目标壳一致";
    }
    return res;
}

ToolResult layoutShellsAlongAxis(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                                 bool alongU, float paddingUv)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可排布的 UV 网格";
        return res;
    }
    const std::vector<SharedUvShell> shells = collectSharedUvShells(mesh, topo, sel, false);
    if (shells.size() < 2) {
        res.error = "至少需要两个 UV 壳才能沿单轴排布";
        return res;
    }
    const float pad = std::max(0.0f, std::isfinite(paddingUv) ? paddingUv : 0.0f);

    std::vector<std::size_t> order(shells.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const float pa = alongU ? shells[a].box.minU : shells[a].box.minV;
        const float pb = alongU ? shells[b].box.minU : shells[b].box.minV;
        if (std::fabs(pa - pb) > 1e-6f) return pa < pb;
        const float sa = alongU ? shells[a].box.minV : shells[a].box.minU;
        const float sb = alongU ? shells[b].box.minV : shells[b].box.minU;
        if (std::fabs(sa - sb) > 1e-6f) return sa < sb;
        return a < b;
    });

    float cursor = alongU ? shells[order.front()].box.minU : shells[order.front()].box.minV;
    int moved = 0;
    for (std::size_t idx = 0; idx < order.size(); ++idx) {
        const SharedUvShell& s = shells[order[idx]];
        if (!s.box.valid) continue;
        if (alongU) {
            const float du = cursor - s.box.minU;
            if (std::fabs(du) > 1e-6f) {
                for (const std::uint32_t uv : s.uvs) {
                    mesh.uvs[uv].u += du;
                }
                ++moved;
            }
            cursor += s.box.spanU() + pad;
        } else {
            const float dv = cursor - s.box.minV;
            if (std::fabs(dv) > 1e-6f) {
                for (const std::uint32_t uv : s.uvs) {
                    mesh.uvs[uv].v += dv;
                }
                ++moved;
            }
            cursor += s.box.spanV() + pad;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(shells.size());
    return res;
}

ToolResult unfoldAlongAxis(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           bool alongU,
                           const std::vector<std::uint8_t>* pinned,
                           const std::vector<EdgeConstraint>* edgeConstraints)
{
    ToolResult res;
    if (!topo.built() || mesh.faces.empty() || mesh.uvs.empty()) {
        res.error = "当前没有可展开的 UV 网格";
        return res;
    }
    const std::size_t nv = mesh.uvs.size();
    const std::vector<Vec2> origUvs = mesh.uvs;

    std::vector<std::uint32_t> selFaces;
    std::vector<std::uint32_t> targetUvs;
    if (!sel.empty()) {
        targetUvs = selectedUvVertices(mesh, topo, sel);
        const std::vector<std::uint8_t> fmask = deriveSelectionFaceMask(mesh, topo, sel, false);
        for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(fmask.size()); ++f) {
            if (fmask[f]) selFaces.push_back(f);
        }
    }

    Mesh relaxed = mesh;
    const UnwrapResult ur = optimizeRelaxUv(
        relaxed,
        topo,
        selFaces,
        60,
        0.80f,
        pinned,
        sel.empty() ? nullptr : &targetUvs,
        edgeConstraints);
    if (!ur.ok) {
        res.error = ur.error.empty() ? "单轴展开求解失败" : ur.error;
        return res;
    }

    std::vector<std::uint8_t> movable(nv, 0);
    if (sel.empty()) {
        std::fill(movable.begin(), movable.end(), static_cast<std::uint8_t>(1));
    } else {
        for (const std::uint32_t uv : targetUvs) {
            if (uv < nv) movable[uv] = 1;
        }
    }
    if (pinned) {
        const std::size_t pn = std::min(pinned->size(), nv);
        for (std::size_t i = 0; i < pn; ++i) {
            if ((*pinned)[i]) movable[i] = 0;
        }
    }

    const std::vector<SharedUvShell> shells = collectSharedUvShells(mesh, topo, sel, false);
    for (const SharedUvShell& s : shells) {
        std::vector<float> origAreas;
        origAreas.reserve(s.faces.size());
        for (const std::uint32_t f : s.faces) {
            origAreas.push_back(uvFaceSignedArea(mesh, f));
        }

        double alpha = 1.0;
        for (int attempt = 0; attempt < 8; ++attempt) {
            for (const std::uint32_t uv : s.uvs) {
                if (!movable[uv]) continue;
                const float target = alongU ? relaxed.uvs[uv].u : relaxed.uvs[uv].v;
                const float orig = alongU ? origUvs[uv].u : origUvs[uv].v;
                if (!std::isfinite(target)) continue;
                const float val = static_cast<float>(orig + alpha * (static_cast<double>(target) - orig));
                if (alongU) {
                    mesh.uvs[uv].u = val;
                    mesh.uvs[uv].v = origUvs[uv].v;
                } else {
                    mesh.uvs[uv].u = origUvs[uv].u;
                    mesh.uvs[uv].v = val;
                }
            }
            bool flipped = false;
            for (std::size_t i = 0; i < s.faces.size(); ++i) {
                const float oa = origAreas[i];
                if (std::fabs(oa) <= 1e-10f) continue;
                const float na = uvFaceSignedArea(mesh, s.faces[i]);
                if ((oa > 0.0f && na <= 1e-10f) || (oa < 0.0f && na >= -1e-10f)) {
                    flipped = true;
                    break;
                }
            }
            if (!flipped) {
                break;
            }
            alpha *= 0.5;
            if (attempt == 7) {
                for (const std::uint32_t uv : s.uvs) {
                    mesh.uvs[uv] = origUvs[uv];
                }
            }
        }
    }

    // 保留边约束保护（沿 U 展开保护 Vertical 约束的 U 对齐；沿 V 展开保护 Horizontal 约束的 V 对齐）。
    if (edgeConstraints && !edgeConstraints->empty()) {
        for (const EdgeConstraint& ec : *edgeConstraints) {
            if (ec.a >= nv || ec.b >= nv) continue;
            const bool matchAxis = alongU ? (ec.axis == EdgeConstraintAxis::Vertical)
                                          : (ec.axis == EdgeConstraintAxis::Horizontal);
            if (!matchAxis) continue;
            const bool pinA = (pinned && ec.a < pinned->size() && (*pinned)[ec.a] != 0) || !movable[ec.a];
            const bool pinB = (pinned && ec.b < pinned->size() && (*pinned)[ec.b] != 0) || !movable[ec.b];
            if (pinA && pinB) continue;
            if (alongU) {
                const float targetU = pinA ? mesh.uvs[ec.a].u
                    : (pinB ? mesh.uvs[ec.b].u : 0.5f * (mesh.uvs[ec.a].u + mesh.uvs[ec.b].u));
                if (!pinA) mesh.uvs[ec.a].u = targetU;
                if (!pinB) mesh.uvs[ec.b].u = targetU;
            } else {
                const float targetV = pinA ? mesh.uvs[ec.a].v
                    : (pinB ? mesh.uvs[ec.b].v : 0.5f * (mesh.uvs[ec.a].v + mesh.uvs[ec.b].v));
                if (!pinA) mesh.uvs[ec.a].v = targetV;
                if (!pinB) mesh.uvs[ec.b].v = targetV;
            }
        }
    }

    // 最终强制保障另一轴与 pinned 顶点逐位不变、无 NaN。
    int moved = 0;
    for (std::uint32_t i = 0; i < nv; ++i) {
        if (!std::isfinite(mesh.uvs[i].u) || !std::isfinite(mesh.uvs[i].v)) {
            mesh.uvs[i] = origUvs[i];
            continue;
        }
        if (alongU) mesh.uvs[i].v = origUvs[i].v;
        else mesh.uvs[i].u = origUvs[i].u;
        if (!movable[i]) {
            mesh.uvs[i] = origUvs[i];
            continue;
        }
        if (std::fabs(mesh.uvs[i].u - origUvs[i].u) > kEps
            || std::fabs(mesh.uvs[i].v - origUvs[i].v) > kEps) {
            ++moved;
        }
    }

    res.ok = true;
    res.changed = moved;
    res.islands = static_cast<int>(shells.size());
    return res;
}

ToolResult projectNormalBased(Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    ToolResult res;
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.positions.empty()) {
        res.error = "空网格或缺少 3D 顶点位置";
        return res;
    }

    std::vector<std::uint32_t> targetFaces;
    if (sel.empty()) {
        targetFaces.resize(mesh.faces.size());
        std::iota(targetFaces.begin(), targetFaces.end(), 0u);
    } else {
        const std::vector<std::uint8_t> fmask = deriveSelectionFaceMask(mesh, topo, sel, false);
        for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(fmask.size()); ++f) {
            if (fmask[f]) targetFaces.push_back(f);
        }
    }
    if (targetFaces.empty()) {
        res.error = "未找到可投影的面";
        return res;
    }

    auto faceNewellNormal = [&](std::uint32_t f, double& nx, double& ny, double& nz) {
        nx = ny = nz = 0.0;
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            return;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t v0 = mesh.corners[fc.firstCorner + k].vertex;
            const std::uint32_t v1 = mesh.corners[fc.firstCorner + (k + 1) % fc.cornerCount].vertex;
            if (v0 >= mesh.positions.size() || v1 >= mesh.positions.size()) continue;
            const Vec3& a = mesh.positions[v0];
            const Vec3& b = mesh.positions[v1];
            nx += (static_cast<double>(a.y) - b.y) * (static_cast<double>(a.z) + b.z);
            ny += (static_cast<double>(a.z) - b.z) * (static_cast<double>(a.x) + b.x);
            nz += (static_cast<double>(a.x) - b.x) * (static_cast<double>(a.y) + b.y);
        }
    };

    double avgNx = 0.0, avgNy = 0.0, avgNz = 0.0;
    double fallbackNx = 0.0, fallbackNy = 0.0, fallbackNz = 0.0;
    bool hasFallback = false;
    for (const std::uint32_t f : targetFaces) {
        double fx = 0.0, fy = 0.0, fz = 0.0;
        faceNewellNormal(f, fx, fy, fz);
        avgNx += fx;
        avgNy += fy;
        avgNz += fz;
        if (!hasFallback && (fx * fx + fy * fy + fz * fz) > 1e-18) {
            fallbackNx = fx;
            fallbackNy = fy;
            fallbackNz = fz;
            hasFallback = true;
        }
    }

    double len = std::sqrt(avgNx * avgNx + avgNy * avgNy + avgNz * avgNz);
    if (len <= 1e-10) {
        if (hasFallback) {
            avgNx = fallbackNx;
            avgNy = fallbackNy;
            avgNz = fallbackNz;
            len = std::sqrt(avgNx * avgNx + avgNy * avgNy + avgNz * avgNz);
            res.note = "平均法线抵消，已回退采用首个有效面法线";
        } else {
            avgNx = 0.0;
            avgNy = 0.0;
            avgNz = 1.0;
            len = 1.0;
            res.note = "面法线退化，已回退采用 +Z 投影基底";
        }
    }
    const double nx = avgNx / len;
    const double ny = avgNy / len;
    const double nz = avgNz / len;

    // 构造右手正交基底 (T, B, N)
    const double upX = 0.0;
    const double upY = (std::fabs(nz) < 0.9) ? 0.0 : 1.0;
    const double upZ = (std::fabs(nz) < 0.9) ? 1.0 : 0.0;
    double tx = upY * nz - upZ * ny;
    double ty = upZ * nx - upX * nz;
    double tz = upX * ny - upY * nx;
    const double tLen = std::sqrt(tx * tx + ty * ty + tz * tz);
    if (tLen > 1e-12) {
        tx /= tLen;
        ty /= tLen;
        tz /= tLen;
    } else {
        tx = 1.0; ty = 0.0; tz = 0.0;
    }
    const double bx = ny * tz - nz * ty;
    const double by = nz * tx - nx * tz;
    const double bz = nx * ty - ny * tx;

    std::unordered_map<std::uint32_t, std::uint32_t> vertToNewUv;
    std::vector<std::uint32_t> createdUvs;
    double minU = std::numeric_limits<double>::infinity();
    double maxU = -std::numeric_limits<double>::infinity();
    double minV = std::numeric_limits<double>::infinity();
    double maxV = -std::numeric_limits<double>::infinity();

    int cornersChanged = 0;
    for (const std::uint32_t f : targetFaces) {
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            Corner& c = mesh.corners[fc.firstCorner + k];
            if (c.vertex >= mesh.positions.size()) continue;
            auto it = vertToNewUv.find(c.vertex);
            if (it == vertToNewUv.end()) {
                const Vec3& p = mesh.positions[c.vertex];
                const double u = p.x * tx + p.y * ty + p.z * tz;
                const double v = p.x * bx + p.y * by + p.z * bz;
                const std::uint32_t newUv = mesh.addUv(Vec2{static_cast<float>(u), static_cast<float>(v)});
                vertToNewUv[c.vertex] = newUv;
                createdUvs.push_back(newUv);
                minU = std::min(minU, u);
                maxU = std::max(maxU, u);
                minV = std::min(minV, v);
                maxV = std::max(maxV, v);
                c.uv = newUv;
            } else {
                c.uv = it->second;
            }
            ++cornersChanged;
        }
    }

    const double spanU = maxU - minU;
    const double spanV = maxV - minV;
    const double maxSpan = std::max(spanU, spanV);
    const double scale = (maxSpan > 1e-10) ? (0.90 / maxSpan) : 0.0;
    const double padU = 0.5 - 0.5 * spanU * scale;
    const double padV = 0.5 - 0.5 * spanV * scale;
    for (const std::uint32_t uv : createdUvs) {
        if (uv >= mesh.uvs.size()) continue;
        const double u = scale > 0.0 ? (padU + (static_cast<double>(mesh.uvs[uv].u) - minU) * scale) : 0.5;
        const double v = scale > 0.0 ? (padV + (static_cast<double>(mesh.uvs[uv].v) - minV) * scale) : 0.5;
        mesh.uvs[uv] = Vec2{static_cast<float>(u), static_cast<float>(v)};
    }

    compactUnusedUvs(mesh);
    res.ok = true;
    res.changed = cornersChanged;
    res.islands = 1;
    return res;
}

// ---- 选择转换与扩缩细分（12 项） ----

ToolResult selectContainedEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }

    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    int count = 0;
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        // 面/孤岛模式：优先仅选两侧面都在选区内的内部边；若无内部边则回退全含边。
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() < 2) continue;
            bool allFacesIn = true;
            for (const std::uint32_t f : ue.faces) {
                if (f >= sel.faces.size() || !sel.faces[f]) {
                    allFacesIn = false;
                    break;
                }
            }
            if (allFacesIn) {
                mask[e] = 1;
                ++count;
            }
        }
    }
    if (count == 0) {
        const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
        std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
        for (const std::uint32_t uv : uvs) {
            if (uv < vmask.size()) vmask[uv] = 1;
        }
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.a < vmask.size() && ue.b < vmask.size() && vmask[ue.a] && vmask[ue.b]) {
                mask[e] = 1;
                ++count;
            }
        }
    }
    if (count == 0) {
        res.error = "当前选区不包含完整 UV 边";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectEdgeRing(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先选择至少一条 UV 边或关联元素";
        return res;
    }
    std::vector<std::uint32_t> seeds;
    if (sel.mode == SelMode::Edge) {
        for (std::uint32_t e = 0; e < sel.edges.size() && e < topo.edgeCount(); ++e) {
            if (sel.edges[e]) seeds.push_back(e);
        }
    } else {
        const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
        std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
        for (const std::uint32_t uv : uvs) {
            if (uv < vmask.size()) vmask[uv] = 1;
        }
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.a < vmask.size() && ue.b < vmask.size() && vmask[ue.a] && vmask[ue.b]) {
                seeds.push_back(e);
            }
        }
        if (seeds.empty()) {
            for (const std::uint32_t uv : uvs) {
                const auto es = topo.vertexEdges(uv);
                if (!es.empty()) seeds.push_back(es.front());
            }
        }
    }
    if (seeds.empty()) {
        res.error = "未找到可扩展环形边的种子边";
        return res;
    }

    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    for (const std::uint32_t s : seeds) {
        for (const std::uint32_t e : edgeRing(topo, s)) {
            if (e < mask.size()) mask[e] = 1;
        }
    }
    int count = 0;
    for (const std::uint8_t v : mask) count += v ? 1 : 0;
    if (count == 0) {
        res.error = "未找到环形边";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectEdgePerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }

    std::vector<std::uint8_t> mask(topo.edgeCount(), 0);
    int count = 0;
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            int inFaces = 0;
            for (const std::uint32_t f : ue.faces) {
                if (f < sel.faces.size() && sel.faces[f]) ++inFaces;
            }
            if (inFaces > 0 && (inFaces < static_cast<int>(ue.faces.size()) || ue.boundary())) {
                mask[e] = 1;
                ++count;
            }
        }
    } else {
        // 点 / 边模式：先尝试由完全包含的面集求外周长；若无全含面则取选中边中位于边界或端点带未选邻边的边。
        const std::vector<std::uint8_t> fmask = deriveSelectionFaceMask(mesh, topo, sel, true);
        std::size_t fCount = 0;
        for (const std::uint8_t v : fmask) fCount += v ? 1 : 0;
        if (fCount > 0 && (sel.mode == SelMode::Vertex || sel.faces.size() == mesh.faces.size())) {
            bool hasFullFace = false;
            const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
            std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
            for (const std::uint32_t uv : uvs) if (uv < vmask.size()) vmask[uv] = 1;
            for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
                const Face& fc = mesh.faces[f];
                if (fc.cornerCount < 3 || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) continue;
                bool allIn = true;
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                    if (uv >= vmask.size() || !vmask[uv]) { allIn = false; break; }
                }
                if (allIn) { hasFullFace = true; break; }
            }
            if (hasFullFace) {
                for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                    const UvEdge& ue = topo.edge(e);
                    int inFaces = 0;
                    for (const std::uint32_t f : ue.faces) {
                        if (f < fmask.size() && fmask[f]) ++inFaces;
                    }
                    if (inFaces > 0 && (inFaces < static_cast<int>(ue.faces.size()) || ue.boundary())) {
                        mask[e] = 1;
                        ++count;
                    }
                }
            }
        }
        if (count == 0) {
            if (sel.mode == SelMode::Edge) {
                for (std::uint32_t e = 0; e < topo.edgeCount() && e < sel.edges.size(); ++e) {
                    if (sel.edges[e]) {
                        mask[e] = 1;
                        ++count;
                    }
                }
            } else {
                const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
                std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
                for (const std::uint32_t uv : uvs) if (uv < vmask.size()) vmask[uv] = 1;
                for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                    const UvEdge& ue = topo.edge(e);
                    if (ue.a < vmask.size() && ue.b < vmask.size() && (vmask[ue.a] != vmask[ue.b] || (vmask[ue.a] && ue.boundary()))) {
                        mask[e] = 1;
                        ++count;
                    }
                }
            }
        }
    }
    if (count == 0) {
        res.error = "未找到选区边周长";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Edge, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult growSelectionAlongLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }

    if (sel.mode == SelMode::Edge) {
        std::vector<std::uint8_t> next = sel.edges;
        int added = 0;
        for (std::uint32_t e = 0; e < topo.edgeCount() && e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) continue;
            const UvEdge& cur = topo.edge(e);
            const std::vector<std::uint32_t> loop = edgeLoop(topo, e);
            for (const std::uint32_t ne : loop) {
                if (ne == e || ne >= next.size() || next[ne]) continue;
                const UvEdge& cand = topo.edge(ne);
                if (cand.a == cur.a || cand.a == cur.b || cand.b == cur.a || cand.b == cur.b) {
                    next[ne] = 1;
                    ++added;
                }
            }
        }
        applyActiveMask(mesh, topo, sel, SelMode::Edge, next);
        res.ok = true;
        res.changed = added;
        return res;
    }

    if (sel.mode == SelMode::Vertex) {
        std::vector<std::uint8_t> next = sel.verts;
        int added = 0;
        bool anyInternalEdge = false;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.a >= sel.verts.size() || ue.b >= sel.verts.size()) continue;
            if (!sel.verts[ue.a] || !sel.verts[ue.b]) continue;
            anyInternalEdge = true;
            const std::vector<std::uint32_t> loop = edgeLoop(topo, e);
            for (const std::uint32_t ne : loop) {
                if (ne == e) continue;
                const UvEdge& cand = topo.edge(ne);
                if (cand.a == ue.a || cand.a == ue.b || cand.b == ue.a || cand.b == ue.b) {
                    if (cand.a < next.size() && !next[cand.a]) { next[cand.a] = 1; ++added; }
                    if (cand.b < next.size() && !next[cand.b]) { next[cand.b] = 1; ++added; }
                }
            }
        }
        if (!anyInternalEdge) {
            // 仅选中孤立点时退化为常规单步扩展
            return growSelection(mesh, topo, sel);
        }
        applyActiveMask(mesh, topo, sel, SelMode::Vertex, next);
        res.ok = true;
        res.changed = added;
        return res;
    }

    // 面 / 孤岛模式：沿共享边对边方向（面循环带）向前延伸一步；无共享内边时退化为常规扩大。
    std::vector<std::uint8_t> next = sel.faces;
    int added = 0;
    bool foundPaired = false;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        if (f >= sel.faces.size() || !sel.faces[f]) continue;
        const std::uint32_t deg = topo.faceDegree(f);
        if (deg != 4) continue;
        for (std::uint32_t k = 0; k < 4; ++k) {
            const std::uint32_t e = topo.faceEdge(f, k);
            if (e == kInvalidIndex) continue;
            const UvEdge& ue = topo.edge(e);
            bool neighborSelected = false;
            for (const std::uint32_t nf : ue.faces) {
                if (nf != f && nf < sel.faces.size() && sel.faces[nf]) {
                    neighborSelected = true;
                    break;
                }
            }
            if (!neighborSelected) continue;
            foundPaired = true;
            const std::uint32_t oppE = topo.faceEdge(f, (k + 2) % 4);
            if (oppE == kInvalidIndex) continue;
            for (const std::uint32_t nf : topo.edge(oppE).faces) {
                if (nf != f && nf < next.size() && !next[nf]) {
                    next[nf] = 1;
                    ++added;
                }
            }
        }
    }
    if (!foundPaired) {
        return growSelection(mesh, topo, sel);
    }
    applyActiveMask(mesh, topo, sel, sel.mode, next);
    res.ok = true;
    res.changed = added;
    return res;
}

ToolResult shrinkSelectionAlongLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }

    if (sel.mode == SelMode::Edge) {
        std::vector<int> vDeg(mesh.uvs.size(), 0);
        for (std::uint32_t e = 0; e < topo.edgeCount() && e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) continue;
            const UvEdge& ue = topo.edge(e);
            if (ue.a < vDeg.size()) ++vDeg[ue.a];
            if (ue.b < vDeg.size()) ++vDeg[ue.b];
        }
        std::vector<std::uint8_t> next = sel.edges;
        int removed = 0;
        for (std::uint32_t e = 0; e < topo.edgeCount() && e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) continue;
            const UvEdge& ue = topo.edge(e);
            if ((ue.a < vDeg.size() && vDeg[ue.a] <= 1) || (ue.b < vDeg.size() && vDeg[ue.b] <= 1)) {
                next[e] = 0;
                ++removed;
            }
        }
        applyActiveMask(mesh, topo, sel, SelMode::Edge, next);
        res.ok = true;
        res.changed = removed;
        return res;
    }

    if (sel.mode == SelMode::Vertex) {
        std::vector<int> vDeg(mesh.uvs.size(), 0);
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.a < sel.verts.size() && ue.b < sel.verts.size() && sel.verts[ue.a] && sel.verts[ue.b]) {
                ++vDeg[ue.a];
                ++vDeg[ue.b];
            }
        }
        std::vector<std::uint8_t> next = sel.verts;
        int removed = 0;
        for (std::uint32_t v = 0; v < sel.verts.size(); ++v) {
            if (sel.verts[v] && vDeg[v] <= 1) {
                next[v] = 0;
                ++removed;
            }
        }
        applyActiveMask(mesh, topo, sel, SelMode::Vertex, next);
        res.ok = true;
        res.changed = removed;
        return res;
    }

    // 面 / 孤岛模式：移除选区面邻接子图中度 <= 1 的端面（链条两端）。
    std::vector<std::uint8_t> next = sel.faces;
    int removed = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        if (f >= sel.faces.size() || !sel.faces[f]) continue;
        int selNeighbors = 0;
        const std::uint32_t deg = topo.faceDegree(f);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t e = topo.faceEdge(f, k);
            if (e == kInvalidIndex) continue;
            for (const std::uint32_t nf : topo.edge(e).faces) {
                if (nf != f && nf < sel.faces.size() && sel.faces[nf]) {
                    ++selNeighbors;
                }
            }
        }
        if (selNeighbors <= 1) {
            next[f] = 0;
            ++removed;
        }
    }
    if (removed == 0) {
        return shrinkSelection(mesh, topo, sel);
    }
    applyActiveMask(mesh, topo, sel, sel.mode, next);
    res.ok = true;
    res.changed = removed;
    return res;
}

ToolResult selectUvPerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }

    std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
    int count = 0;
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            int inFaces = 0;
            for (const std::uint32_t f : ue.faces) {
                if (f < sel.faces.size() && sel.faces[f]) ++inFaces;
            }
            if (inFaces > 0 && (inFaces < static_cast<int>(ue.faces.size()) || ue.boundary())) {
                if (ue.a < vmask.size() && !vmask[ue.a]) { vmask[ue.a] = 1; ++count; }
                if (ue.b < vmask.size() && !vmask[ue.b]) { vmask[ue.b] = 1; ++count; }
            }
        }
    } else if (sel.mode == SelMode::Edge) {
        std::vector<int> degInSel(mesh.uvs.size(), 0);
        for (std::uint32_t e = 0; e < topo.edgeCount() && e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) continue;
            const UvEdge& ue = topo.edge(e);
            if (ue.a < degInSel.size()) ++degInSel[ue.a];
            if (ue.b < degInSel.size()) ++degInSel[ue.b];
        }
        for (std::uint32_t v = 0; v < mesh.uvs.size(); ++v) {
            if (degInSel[v] == 0) continue;
            const auto allEdges = topo.vertexEdges(v);
            bool isBoundary = (degInSel[v] < static_cast<int>(allEdges.size()));
            if (!isBoundary) {
                for (const std::uint32_t e : allEdges) {
                    if (topo.edge(e).boundary()) { isBoundary = true; break; }
                }
            }
            if (isBoundary) {
                vmask[v] = 1;
                ++count;
            }
        }
    } else {
        for (std::uint32_t v = 0; v < sel.verts.size() && v < mesh.uvs.size(); ++v) {
            if (!sel.verts[v]) continue;
            bool isPerim = false;
            const auto es = topo.vertexEdges(v);
            for (const std::uint32_t e : es) {
                const UvEdge& ue = topo.edge(e);
                const std::uint32_t other = (ue.a == v) ? ue.b : ue.a;
                if (ue.boundary() || other >= sel.verts.size() || !sel.verts[other]) {
                    isPerim = true;
                    break;
                }
            }
            if (isPerim || es.empty()) {
                vmask[v] = 1;
                ++count;
            }
        }
    }

    if (count == 0) {
        res.error = "未找到外周长 UV 顶点";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Vertex, vmask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectUvEdgeLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    Selection tmp = sel;
    const ToolResult lr = selectEdgeLoop(mesh, topo, tmp);
    if (!lr.ok) {
        return lr;
    }
    std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
    int count = 0;
    for (std::uint32_t e = 0; e < topo.edgeCount() && e < tmp.edges.size(); ++e) {
        if (!tmp.edges[e]) continue;
        const UvEdge& ue = topo.edge(e);
        if (ue.a < vmask.size() && !vmask[ue.a]) { vmask[ue.a] = 1; ++count; }
        if (ue.b < vmask.size() && !vmask[ue.b]) { vmask[ue.b] = 1; ++count; }
    }
    ToolResult res;
    if (count == 0) {
        res.error = "未找到循环边上的 UV 顶点";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Vertex, vmask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectFacePath(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "请先选择至少两个面或关联元素以求面路径";
        return res;
    }

    const std::vector<std::uint8_t> seedMask = deriveSelectionFaceMask(mesh, topo, sel, false);
    std::vector<std::uint32_t> seeds;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(seedMask.size()); ++f) {
        if (seedMask[f]) seeds.push_back(f);
    }
    if (seeds.size() < 2) {
        res.error = "面路径至少需要两个选中面";
        return res;
    }

    // 计算面中心，取 UV 空间相距最远的两面作为起止点。
    auto faceCenter = [&](std::uint32_t f) -> Vec2 {
        const Face& fc = mesh.faces[f];
        double su = 0.0, sv = 0.0;
        int n = 0;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < mesh.uvs.size()) {
                su += mesh.uvs[uv].u;
                sv += mesh.uvs[uv].v;
                ++n;
            }
        }
        return n > 0 ? Vec2{static_cast<float>(su / n), static_cast<float>(sv / n)} : Vec2{};
    };

    std::uint32_t src = seeds.front();
    std::uint32_t dst = seeds.back();
    double maxDistSq = -1.0;
    for (std::size_t i = 0; i < seeds.size(); ++i) {
        const Vec2 ci = faceCenter(seeds[i]);
        for (std::size_t j = i + 1; j < seeds.size(); ++j) {
            const Vec2 cj = faceCenter(seeds[j]);
            const double d = static_cast<double>(ci.u - cj.u) * (ci.u - cj.u)
                           + static_cast<double>(ci.v - cj.v) * (ci.v - cj.v);
            if (d > maxDistSq) {
                maxDistSq = d;
                src = seeds[i];
                dst = seeds[j];
            }
        }
    }

    // 沿共享 UV 边做 BFS 最短路径
    const std::size_t nf = mesh.faces.size();
    std::vector<std::uint32_t> prev(nf, kInvalidIndex);
    std::vector<std::uint8_t> visited(nf, 0);
    std::queue<std::uint32_t> q;
    visited[src] = 1;
    q.push(src);
    bool found = false;
    while (!q.empty()) {
        const std::uint32_t cur = q.front();
        q.pop();
        if (cur == dst) {
            found = true;
            break;
        }
        const std::uint32_t deg = topo.faceDegree(cur);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t e = topo.faceEdge(cur, k);
            if (e == kInvalidIndex) continue;
            for (const std::uint32_t nb : topo.edge(e).faces) {
                if (nb < nf && !visited[nb]) {
                    visited[nb] = 1;
                    prev[nb] = cur;
                    q.push(nb);
                }
            }
        }
    }
    if (!found) {
        res.error = "选中面不连通，无法生成 UV 面路径";
        return res;
    }

    std::vector<std::uint8_t> mask(nf, 0);
    int count = 0;
    for (std::uint32_t cur = dst; cur != kInvalidIndex; cur = prev[cur]) {
        if (!mask[cur]) {
            mask[cur] = 1;
            ++count;
        }
        if (cur == src) break;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectContainedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }
    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    int count = 0;
    if (sel.mode == SelMode::Face || sel.mode == SelMode::Island) {
        for (std::size_t f = 0; f < mesh.faces.size() && f < sel.faces.size(); ++f) {
            if (sel.faces[f]) { mask[f] = 1; ++count; }
        }
    } else if (sel.mode == SelMode::Edge) {
        for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
            const std::uint32_t deg = topo.faceDegree(f);
            if (deg < 3) continue;
            bool allEdges = true;
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t e = topo.faceEdge(f, k);
                if (e == kInvalidIndex || e >= sel.edges.size() || !sel.edges[e]) {
                    allEdges = false;
                    break;
                }
            }
            if (allEdges) { mask[f] = 1; ++count; }
        }
    } else {
        for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
            const Face& fc = mesh.faces[f];
            if (fc.cornerCount < 3
                || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
                continue;
            }
            bool allVerts = true;
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
                if (uv >= sel.verts.size() || !sel.verts[uv]) {
                    allVerts = false;
                    break;
                }
            }
            if (allVerts) { mask[f] = 1; ++count; }
        }
    }
    if (count == 0) {
        res.error = "当前选区未完全包含任何面";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectConnectedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }
    const std::vector<std::uint32_t> selUvs = selectedUvVertices(mesh, topo, sel);
    std::vector<std::uint8_t> vmask(mesh.uvs.size(), 0);
    for (const std::uint32_t uv : selUvs) {
        if (uv < vmask.size()) vmask[uv] = 1;
    }
    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    int count = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        const Face& fc = mesh.faces[f];
        if (fc.cornerCount < 3
            || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[fc.firstCorner + k].uv;
            if (uv < vmask.size() && vmask[uv]) {
                mask[f] = 1;
                ++count;
                break;
            }
        }
    }
    if (count == 0) {
        res.error = "未找到连接面";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectFacePerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    ToolResult res;
    if (!topo.built() || !selectionSizesOk(mesh, topo, sel)) {
        res.error = "拓扑尚未就绪";
        return res;
    }
    if (sel.empty()) {
        res.error = "当前选区为空";
        return res;
    }
    const std::vector<std::uint8_t> fmask = deriveSelectionFaceMask(mesh, topo, sel, true);
    std::vector<std::uint8_t> mask(mesh.faces.size(), 0);
    int count = 0;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        if (!fmask[f]) continue;
        bool isPerim = false;
        const std::uint32_t deg = topo.faceDegree(f);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t e = topo.faceEdge(f, k);
            if (e == kInvalidIndex) continue;
            const UvEdge& ue = topo.edge(e);
            if (ue.boundary()) {
                isPerim = true;
                break;
            }
            for (const std::uint32_t nb : ue.faces) {
                if (nb != f && (nb >= fmask.size() || !fmask[nb])) {
                    isPerim = true;
                    break;
                }
            }
            if (isPerim) break;
        }
        if (isPerim) {
            mask[f] = 1;
            ++count;
        }
    }
    if (count == 0) {
        res.error = "未找到面周长";
        return res;
    }
    applyActiveMask(mesh, topo, sel, SelMode::Face, mask);
    res.ok = true;
    res.changed = count;
    return res;
}

ToolResult selectVertexPerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    return selectUvPerimeter(mesh, topo, sel);
}

std::vector<UdimTileCoord> collectOccupiedUdimTiles(const Mesh& mesh)
{
    if (mesh.uvs.empty()) {
        return {};
    }
    std::vector<UdimTileCoord> tiles;
    constexpr double kTileEps = 1e-5;
    if (!mesh.faces.empty()) {
        for (const Face& fc : mesh.faces) {
            if (fc.cornerCount == 0 || fc.firstCorner + fc.cornerCount > mesh.corners.size()) {
                continue;
            }
            double minU = std::numeric_limits<double>::infinity();
            double maxU = -std::numeric_limits<double>::infinity();
            double minV = std::numeric_limits<double>::infinity();
            double maxV = -std::numeric_limits<double>::infinity();
            bool anyValid = false;
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uvIdx = mesh.corners[fc.firstCorner + k].uv;
                if (uvIdx >= mesh.uvs.size()) {
                    continue;
                }
                const Vec2& p = mesh.uvs[uvIdx];
                if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                    continue;
                }
                anyValid = true;
                minU = std::min(minU, static_cast<double>(p.u));
                maxU = std::max(maxU, static_cast<double>(p.u));
                minV = std::min(minV, static_cast<double>(p.v));
                maxV = std::max(maxV, static_cast<double>(p.v));
            }
            if (!anyValid) {
                continue;
            }
            const int iu0 = (maxU - minU > 2.0 * kTileEps)
                                ? static_cast<int>(std::floor(minU + kTileEps))
                                : static_cast<int>(std::floor(0.5 * (minU + maxU)));
            const int iu1 = (maxU - minU > 2.0 * kTileEps)
                                ? static_cast<int>(std::floor(maxU - kTileEps))
                                : iu0;
            const int iv0 = (maxV - minV > 2.0 * kTileEps)
                                ? static_cast<int>(std::floor(minV + kTileEps))
                                : static_cast<int>(std::floor(0.5 * (minV + maxV)));
            const int iv1 = (maxV - minV > 2.0 * kTileEps)
                                ? static_cast<int>(std::floor(maxV - kTileEps))
                                : iv0;
            if (iu1 - iu0 <= 64 && iv1 - iv0 <= 64) {
                for (int iv = iv0; iv <= iv1; ++iv) {
                    for (int iu = iu0; iu <= iu1; ++iu) {
                        tiles.push_back(UdimTileCoord{iu, iv});
                    }
                }
            } else {
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    const std::uint32_t uvIdx = mesh.corners[fc.firstCorner + k].uv;
                    if (uvIdx >= mesh.uvs.size()) {
                        continue;
                    }
                    const Vec2& p = mesh.uvs[uvIdx];
                    if (std::isfinite(p.u) && std::isfinite(p.v)) {
                        tiles.push_back(UdimTileCoord{static_cast<int>(std::floor(p.u)),
                                                      static_cast<int>(std::floor(p.v))});
                    }
                }
            }
        }
    } else {
        for (const Vec2& p : mesh.uvs) {
            if (std::isfinite(p.u) && std::isfinite(p.v)) {
                tiles.push_back(UdimTileCoord{static_cast<int>(std::floor(p.u)),
                                              static_cast<int>(std::floor(p.v))});
            }
        }
    }
    std::sort(tiles.begin(), tiles.end());
    tiles.erase(std::unique(tiles.begin(), tiles.end()), tiles.end());
    return tiles;
}

} // namespace muv
