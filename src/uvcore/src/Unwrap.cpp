#include "muv/Unwrap.h"

#include "muv/MeshGuard.h"
#include "muv/UvTools.h"

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <igl/arap.h>
#include <igl/boundary_loop.h>
#include <igl/lscm.h>
#include <igl/slim.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace muv {

namespace {

class FaceDisjointSet {
public:
    explicit FaceDisjointSet(std::size_t n) : parent_(n)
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

    void unite(std::uint32_t a, std::uint32_t b)
    {
        const std::uint32_t ra = find(a);
        const std::uint32_t rb = find(b);
        if (ra != rb) {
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

struct Tri {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::uint32_t c = 0;
};

struct ChartMesh {
    std::vector<std::uint32_t> vertices3d; ///< 局部顶点 → 3D 顶点索引
    std::vector<Eigen::Vector3d> pos;      ///< 局部顶点 3D 坐标
    std::vector<Tri> tris;
    std::vector<std::uint32_t> globalCorners; ///< chart 内全部有效角的全局 corners 索引（按扫描顺序）
    std::vector<std::uint32_t> cornerLocal;   ///< 与 globalCorners 平行：每个角对应的局部顶点索引
};

struct ChartEval {
    std::size_t flipped = 0;
    double uvArea = 0.0;
    double surfArea = 0.0;
    double maxStretch = 1.0;
};

/// 压缩删除未被任何角引用的 UV 顶点。
void compactUvTable(Mesh& mesh)
{
    const std::size_t oldCount = mesh.uvs.size();
    if (oldCount == 0) {
        return;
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
            c.uv = 0;
        }
    }
    mesh.uvs.swap(newUvs);
}

double triArea3d(const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, const Eigen::Vector3d& p2)
{
    return 0.5 * (p1 - p0).cross(p2 - p0).norm();
}

bool matrixFinite(const Eigen::MatrixXd& m)
{
    for (Eigen::Index r = 0; r < m.rows(); ++r) {
        for (Eigen::Index c = 0; c < m.cols(); ++c) {
            if (!std::isfinite(m(r, c))) {
                return false;
            }
        }
    }
    return true;
}

/// 从 chart 面集构建局部三角网格（跳过退化三角形）。
/// 顶点沿 chart 内未切开的 3D 共享边合并；seam 边（或 chart 边界 / 非流形边）两侧的角拆成不同局部顶点，
/// 从而让“极点隐蔽缝 / 纵向缝”这类单条 slit 也能在三角网格中形成真实边界供 LSCM 选 pin。
void buildChartMesh(const Mesh& mesh, const std::vector<std::uint32_t>& faces,
                    const SeamSet* seamCuts, ChartMesh& out)
{
    out.vertices3d.clear();
    out.pos.clear();
    out.tris.clear();
    out.globalCorners.clear();
    out.cornerLocal.clear();
    const std::uint32_t invalid = kInvalidIndex;

    struct FaceRange {
        std::uint32_t firstSlot = 0;
        std::uint32_t deg = 0;
    };
    std::vector<FaceRange> ranges;
    ranges.reserve(faces.size());
    for (const std::uint32_t f : faces) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        FaceRange fr;
        fr.firstSlot = static_cast<std::uint32_t>(out.globalCorners.size());
        fr.deg = deg;
        ranges.push_back(fr);
        for (std::uint32_t k = 0; k < deg; ++k) {
            out.globalCorners.push_back(first + k);
            out.cornerLocal.push_back(invalid);
        }
    }
    const std::uint32_t nSlots = static_cast<std::uint32_t>(out.globalCorners.size());
    if (nSlots == 0) {
        return;
    }

    // 局部角并查集：通过 chart 内“非 seam 且恰好两面共享”的 3D 边连接两侧端点角。
    std::vector<std::uint32_t> parent(nSlots);
    for (std::uint32_t i = 0; i < nSlots; ++i) {
        parent[i] = i;
    }
    auto findRoot = [&parent](std::uint32_t x) {
        std::uint32_t root = x;
        while (parent[root] != root) {
            root = parent[root];
        }
        while (parent[x] != root) {
            const std::uint32_t next = parent[x];
            parent[x] = root;
            x = next;
        }
        return root;
    };
    auto uniteSlots = [&parent, &findRoot](std::uint32_t a, std::uint32_t b) {
        const std::uint32_t ra = findRoot(a);
        const std::uint32_t rb = findRoot(b);
        if (ra != rb) {
            if (ra < rb) {
                parent[rb] = ra;
            } else {
                parent[ra] = rb;
            }
        }
    };

    auto makeGeoKey = [](std::uint32_t a, std::uint32_t b) {
        if (a > b) {
            std::swap(a, b);
        }
        return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
    };
    struct EdgeOcc {
        std::uint32_t slotLow = 0;
        std::uint32_t slotHigh = 0;
        std::uint32_t face = 0;
    };
    struct EdgeBucket {
        std::uint32_t low = 0;
        std::uint32_t high = 0;
        std::vector<EdgeOcc> occ;
    };
    std::unordered_map<std::uint64_t, EdgeBucket> edgeMap;
    edgeMap.reserve(nSlots);
    std::size_t rangeIdx = 0;
    for (const std::uint32_t f : faces) {
        if (rangeIdx >= ranges.size()) {
            break;
        }
        const FaceRange& fr = ranges[rangeIdx];
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        ++rangeIdx;
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t s0 = fr.firstSlot + k;
            const std::uint32_t s1 = fr.firstSlot + (k + 1) % deg;
            const std::uint32_t gc0 = out.globalCorners[s0];
            const std::uint32_t gc1 = out.globalCorners[s1];
            if (gc0 >= mesh.corners.size() || gc1 >= mesh.corners.size()) {
                continue;
            }
            const std::uint32_t v0 = mesh.corners[gc0].vertex;
            const std::uint32_t v1 = mesh.corners[gc1].vertex;
            if (v0 == v1 || v0 >= mesh.positions.size() || v1 >= mesh.positions.size()) {
                continue;
            }
            const std::uint64_t key = makeGeoKey(v0, v1);
            auto it = edgeMap.find(key);
            if (it == edgeMap.end()) {
                EdgeBucket bucket;
                bucket.low = std::min(v0, v1);
                bucket.high = std::max(v0, v1);
                bucket.occ.reserve(3);
                it = edgeMap.emplace(key, std::move(bucket)).first;
            }
            if (it->second.occ.size() < 3) {
                EdgeOcc occ;
                occ.slotLow = v0 < v1 ? s0 : s1;
                occ.slotHigh = v0 < v1 ? s1 : s0;
                occ.face = f;
                it->second.occ.push_back(occ);
            }
        }
    }
    for (const auto& kv : edgeMap) {
        const EdgeBucket& bucket = kv.second;
        if (bucket.occ.size() != 2 || bucket.occ[0].face == bucket.occ[1].face) {
            continue;
        }
        if (seamCuts != nullptr && seamCuts->built()) {
            if (seamCuts->isSeamBetween(bucket.low, bucket.high)) {
                continue;
            }
            const std::uint32_t se = seamCuts->surface().findEdge(bucket.low, bucket.high);
            if (se == kInvalidIndex || seamCuts->surface().edge(se).faces.size() != 2) {
                continue; // 仅严格两面共享的 3D 边才把两侧角合并为同一局部顶点
            }
        }
        uniteSlots(bucket.occ[0].slotLow, bucket.occ[1].slotLow);
        uniteSlots(bucket.occ[0].slotHigh, bucket.occ[1].slotHigh);
    }

    // 给每个并查集根分配局部顶点（按角槽位出现顺序，保持确定性）。
    std::vector<std::uint32_t> rootLocal(nSlots, invalid);
    for (std::uint32_t s = 0; s < nSlots; ++s) {
        const std::uint32_t root = findRoot(s);
        std::uint32_t& loc = rootLocal[root];
        if (loc == invalid) {
            loc = static_cast<std::uint32_t>(out.vertices3d.size());
            const std::uint32_t gc = out.globalCorners[s];
            const std::uint32_t v = gc < mesh.corners.size() ? mesh.corners[gc].vertex : invalid;
            out.vertices3d.push_back(v);
            if (v < mesh.positions.size()) {
                const Vec3& p = mesh.positions[v];
                out.pos.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
            } else {
                out.pos.emplace_back(0.0, 0.0, 0.0);
            }
        }
        out.cornerLocal[s] = loc;
    }

    // 扇形三角化，跳过退化 / 非有限坐标三角形。
    for (const FaceRange& fr : ranges) {
        if (fr.deg < 3) {
            continue;
        }
        const std::uint32_t l0 = out.cornerLocal[fr.firstSlot];
        for (std::uint32_t i = 1; i + 1 < fr.deg; ++i) {
            const std::uint32_t l1 = out.cornerLocal[fr.firstSlot + i];
            const std::uint32_t l2 = out.cornerLocal[fr.firstSlot + i + 1];
            if (l0 == invalid || l1 == invalid || l2 == invalid) {
                continue;
            }
            if (l0 == l1 || l1 == l2 || l0 == l2) {
                continue;
            }
            const Eigen::Vector3d& p0 = out.pos[l0];
            const Eigen::Vector3d& p1 = out.pos[l1];
            const Eigen::Vector3d& p2 = out.pos[l2];
            if (!p0.allFinite() || !p1.allFinite() || !p2.allFinite()) {
                continue;
            }
            if (triArea3d(p0, p1, p2) > 1e-13) {
                out.tris.push_back(Tri{l0, l1, l2});
            }
        }
    }

    // 压缩：只保留被有效三角形引用的局部顶点（损坏 / 退化角不参与求解与写回），
    // 避免孤立顶点进入 LSCM/ARAP 求解。
    const std::size_t rawCount = out.vertices3d.size();
    std::vector<std::uint32_t> remap(rawCount, invalid);
    for (const Tri& t : out.tris) {
        if (t.a < rawCount) {
            remap[t.a] = 0;
        }
        if (t.b < rawCount) {
            remap[t.b] = 0;
        }
        if (t.c < rawCount) {
            remap[t.c] = 0;
        }
    }
    std::vector<std::uint32_t> newVerts;
    std::vector<Eigen::Vector3d> newPos;
    newVerts.reserve(rawCount);
    newPos.reserve(rawCount);
    for (std::uint32_t v = 0; v < rawCount; ++v) {
        if (remap[v] == 0) {
            remap[v] = static_cast<std::uint32_t>(newVerts.size());
            newVerts.push_back(out.vertices3d[v]);
            newPos.push_back(out.pos[v]);
        } else {
            remap[v] = invalid;
        }
    }
    for (Tri& t : out.tris) {
        t.a = t.a < rawCount ? remap[t.a] : invalid;
        t.b = t.b < rawCount ? remap[t.b] : invalid;
        t.c = t.c < rawCount ? remap[t.c] : invalid;
    }
    for (std::uint32_t& loc : out.cornerLocal) {
        loc = loc < rawCount ? remap[loc] : invalid;
    }
    out.vertices3d.swap(newVerts);
    out.pos.swap(newPos);
}

double signedUvArea(const Tri& t, const Eigen::MatrixXd& U)
{
    const double x0 = U(t.a, 0);
    const double y0 = U(t.a, 1);
    const double x1 = U(t.b, 0) - x0;
    const double y1 = U(t.b, 1) - y0;
    const double x2 = U(t.c, 0) - x0;
    const double y2 = U(t.c, 1) - y0;
    return 0.5 * (x1 * y2 - x2 * y1);
}

/// 统计 UV 定向（有向面积 < 0 计为翻面）、UV/3D 总面积与最大相对拉伸（不修改 U）。
ChartEval measureChart(const std::vector<Eigen::Vector3d>& pos, const std::vector<Tri>& tris,
                       const Eigen::MatrixXd& U)
{
    ChartEval ev;
    const std::size_t nt = tris.size();
    if (nt == 0) {
        return ev;
    }
    std::vector<double> ratio(nt, 1.0);
    double uvAbs = 0.0;
    double surf = 0.0;
    for (std::size_t t = 0; t < nt; ++t) {
        const Tri& tri = tris[t];
        const double a3 = triArea3d(pos[tri.a], pos[tri.b], pos[tri.c]);
        double a2 = signedUvArea(tri, U);
        if (a2 < 0.0) {
            ++ev.flipped;
            a2 = -a2;
        }
        uvAbs += a2;
        surf += a3;
        if (a3 > 1e-13) {
            ratio[t] = a2 / a3;
        }
    }
    ev.uvArea = uvAbs;
    ev.surfArea = surf;
    const double globalDensity = surf > 0.0 ? uvAbs / surf : 1.0;
    double maxStretch = 1.0;
    if (globalDensity > 0.0) {
        for (std::size_t t = 0; t < nt; ++t) {
            if (ratio[t] / globalDensity > maxStretch) {
                maxStretch = ratio[t] / globalDensity;
            }
        }
    }
    ev.maxStretch = maxStretch;
    return ev;
}

/// 定向校正（多数三角形翻面视为整体镜像 → 翻转 V 轴）、统一密度缩放，再统计。
ChartEval evaluateAndNormalize(const std::vector<Eigen::Vector3d>& pos, const std::vector<Tri>& tris,
                               Eigen::MatrixXd& U, bool normalizeDensity)
{
    const std::size_t nt = tris.size();
    if (nt > 0) {
        std::size_t flipped = 0;
        for (const Tri& tri : tris) {
            if (signedUvArea(tri, U) < 0.0) {
                ++flipped;
            }
        }
        if (flipped > nt / 2) {
            U.col(1) = -U.col(1);
        }
        if (normalizeDensity) {
            double uvAbs = 0.0;
            double surf = 0.0;
            for (const Tri& tri : tris) {
                double a2 = signedUvArea(tri, U);
                if (a2 < 0.0) {
                    a2 = -a2;
                }
                uvAbs += a2;
                surf += triArea3d(pos[tri.a], pos[tri.b], pos[tri.c]);
            }
            if (uvAbs > 0.0 && surf > 0.0) {
                const double scale = std::sqrt(surf / uvAbs);
                if (scale > 0.0 && std::isfinite(scale)) {
                    U *= scale;
                }
            }
        }
    }
    return measureChart(pos, tris, U);
}

/// 统计少数派翻面三角形数（考虑整体镜像可一键翻转）。
std::size_t countMinorityFlipped(const std::vector<Tri>& tris, const Eigen::MatrixXd& U)
{
    std::size_t neg = 0;
    for (const Tri& tri : tris) {
        if (signedUvArea(tri, U) < 0.0) {
            ++neg;
        }
    }
    return std::min(neg, tris.size() - neg);
}

/// 按最长边界边将 chart UV 自动摆正到最近的水平 / 垂直方向（保向旋转，无拉伸）。
void autoOrientChartUv(const ChartMesh& cm, Eigen::MatrixXd& U)
{
    const int nv = static_cast<int>(U.rows());
    if (nv < 2 || cm.tris.empty()) {
        return;
    }
    std::unordered_map<std::uint64_t, std::pair<std::uint32_t, int>> edgeCounts;
    edgeCounts.reserve(cm.tris.size() * 2);
    auto addEdge = [&](std::uint32_t a, std::uint32_t b) {
        const std::uint32_t lo = std::min(a, b);
        const std::uint32_t hi = std::max(a, b);
        const std::uint64_t key = (static_cast<std::uint64_t>(lo) << 32) | hi;
        auto& entry = edgeCounts[key];
        entry.first = a;
        entry.second += 1;
    };
    for (const Tri& t : cm.tris) {
        addEdge(t.a, t.b);
        addEdge(t.b, t.c);
        addEdge(t.c, t.a);
    }
    double bestLen2 = 0.0;
    double bestDu = 1.0;
    double bestDv = 0.0;
    for (const auto& kv : edgeCounts) {
        if (kv.second.second != 1) {
            continue;
        }
        const std::uint32_t lo = static_cast<std::uint32_t>(kv.first >> 32);
        const std::uint32_t hi = static_cast<std::uint32_t>(kv.first & 0xFFFFFFFFu);
        if (lo >= static_cast<std::uint32_t>(nv) || hi >= static_cast<std::uint32_t>(nv)) {
            continue;
        }
        const double du = U(static_cast<int>(hi), 0) - U(static_cast<int>(lo), 0);
        const double dv = U(static_cast<int>(hi), 1) - U(static_cast<int>(lo), 1);
        const double len2 = du * du + dv * dv;
        if (len2 > bestLen2) {
            bestLen2 = len2;
            bestDu = du;
            bestDv = dv;
        }
    }
    if (!(bestLen2 > 1e-16)) {
        return;
    }
    constexpr double kHalfPi = 1.57079632679489661923;
    const double theta = std::atan2(bestDv, bestDu);
    const double target = std::round(theta / kHalfPi) * kHalfPi;
    const double delta = target - theta;
    if (std::fabs(delta) < 1e-5) {
        return;
    }
    const double c = std::cos(delta);
    const double s = std::sin(delta);
    const double cx = 0.5 * (U.col(0).minCoeff() + U.col(0).maxCoeff());
    const double cy = 0.5 * (U.col(1).minCoeff() + U.col(1).maxCoeff());
    for (int i = 0; i < nv; ++i) {
        const double x = U(i, 0) - cx;
        const double y = U(i, 1) - cy;
        U(i, 0) = cx + x * c - y * s;
        U(i, 1) = cy + x * s + y * c;
    }
}

/// 计算指定面集当前的 UV 总面积、3D 总面积及 UV 包围盒中心。
struct FaceSetUvStats {
    double uvArea = 0.0;
    double surfArea = 0.0;
    double centerU = 0.5;
    double centerV = 0.5;
    bool hasUvBounds = false;
};

FaceSetUvStats measureFaceSetUvStats(const Mesh& mesh, const std::vector<std::uint32_t>& faces)
{
    FaceSetUvStats st;
    double minU = 1e300, maxU = -1e300, minV = 1e300, maxV = -1e300;
    for (const std::uint32_t fi : faces) {
        if (fi >= mesh.faces.size()) {
            continue;
        }
        const Face& f = mesh.faces[fi];
        if (f.cornerCount < 3 || f.firstCorner + f.cornerCount > mesh.corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
            const std::uint32_t uIdx = mesh.corners[f.firstCorner + k].uv;
            if (uIdx < mesh.uvs.size()) {
                const Vec2& p = mesh.uvs[uIdx];
                if (std::isfinite(p.u) && std::isfinite(p.v)) {
                    minU = std::min(minU, static_cast<double>(p.u));
                    maxU = std::max(maxU, static_cast<double>(p.u));
                    minV = std::min(minV, static_cast<double>(p.v));
                    maxV = std::max(maxV, static_cast<double>(p.v));
                    st.hasUvBounds = true;
                }
            }
        }
        const Corner& c0 = mesh.corners[f.firstCorner];
        if (c0.vertex >= mesh.positions.size() || c0.uv >= mesh.uvs.size()) {
            continue;
        }
        const Vec3& p0 = mesh.positions[c0.vertex];
        const Vec2& t0 = mesh.uvs[c0.uv];
        for (std::uint32_t k = 1; k + 1 < f.cornerCount; ++k) {
            const Corner& c1 = mesh.corners[f.firstCorner + k];
            const Corner& c2 = mesh.corners[f.firstCorner + k + 1];
            if (c1.vertex >= mesh.positions.size() || c2.vertex >= mesh.positions.size()
                || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec3& p1 = mesh.positions[c1.vertex];
            const Vec3& p2 = mesh.positions[c2.vertex];
            const Eigen::Vector3d e1(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z);
            const Eigen::Vector3d e2(p2.x - p0.x, p2.y - p0.y, p2.z - p0.z);
            st.surfArea += 0.5 * e1.cross(e2).norm();
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            if (std::isfinite(t0.u) && std::isfinite(t0.v) && std::isfinite(t1.u) && std::isfinite(t1.v)
                && std::isfinite(t2.u) && std::isfinite(t2.v)) {
                const double a2 = (static_cast<double>(t1.u) - t0.u) * (static_cast<double>(t2.v) - t0.v)
                                  - (static_cast<double>(t1.v) - t0.v) * (static_cast<double>(t2.u) - t0.u);
                st.uvArea += 0.5 * std::fabs(a2);
            }
        }
    }
    if (st.hasUvBounds) {
        st.centerU = 0.5 * (minU + maxU);
        st.centerV = 0.5 * (minV + maxV);
    }
    return st;
}

/// 对 chart 求解参数化：LSCM 初始 + 可选 ARAP / SLIM 迭代。U 输出 #V x 2（局部坐标）。
bool parameterizeChart(const ChartMesh& cm, UnwrapMethod method, int iterations, Eigen::MatrixXd& U,
                       std::string& error, bool* outClosed = nullptr)
{
    if (outClosed) {
        *outClosed = false;
    }
    const int nv = static_cast<int>(cm.vertices3d.size());
    const int nt = static_cast<int>(cm.tris.size());
    if (nv < 3 || nt < 1) {
        error = "退化 chart（无有效三角形）";
        return false;
    }
    Eigen::MatrixXd V(nv, 3);
    for (int i = 0; i < nv; ++i) {
        V.row(i) = cm.pos[static_cast<std::size_t>(i)].transpose();
    }
    Eigen::MatrixXi F(nt, 3);
    for (int t = 0; t < nt; ++t) {
        const Tri& tri = cm.tris[static_cast<std::size_t>(t)];
        F(t, 0) = static_cast<int>(tri.a);
        F(t, 1) = static_cast<int>(tri.b);
        F(t, 2) = static_cast<int>(tri.c);
    }

    Eigen::VectorXi bnd;
    igl::boundary_loop(F, bnd);
    if (bnd.size() < 2) {
        if (outClosed) {
            *outClosed = true;
        }
        error = "闭合 chart（缺少接缝 seam）：无法无边界展开，请先标记接缝";
        return false;
    }

    // 两轮最远点：在边界上选一对相距最远的 pin。
    const auto distSq = [&](int i, int j) -> double {
        return (V.row(i) - V.row(j)).squaredNorm();
    };
    int farA = bnd(0);
    double best = -1.0;
    for (int i = 0; i < bnd.size(); ++i) {
        const double d = distSq(bnd(0), bnd(i));
        if (d > best) {
            best = d;
            farA = bnd(i);
        }
    }
    int farB = farA;
    best = -1.0;
    for (int i = 0; i < bnd.size(); ++i) {
        const double d = distSq(farA, bnd(i));
        if (d > best) {
            best = d;
            farB = bnd(i);
        }
    }
    if (farA == farB) {
        error = "退化边界（无法选取 pin 顶点）";
        return false;
    }
    const double pinDist = std::sqrt(std::max(0.0, distSq(farA, farB)));

    Eigen::VectorXi b(2);
    b << farA, farB;
    Eigen::MatrixXd bc(2, 2);
    bc << 0.0, 0.0, pinDist, 0.0;

    Eigen::MatrixXd U0;
    if (!igl::lscm(V, F, b, bc, U0) || U0.rows() != nv || U0.cols() != 2 || !matrixFinite(U0)) {
        error = "LSCM 求解失败";
        return false;
    }
    U = U0;
    const std::size_t baseFlipped = countMinorityFlipped(cm.tris, U0);
    const int iters = iterations > 0 ? iterations : 1;
    if (method == UnwrapMethod::ARAP) {
        igl::ARAPData adata;
        adata.max_iter = iters;
        if (igl::arap_precomputation(V, F, 2, b, adata)) {
            Eigen::MatrixXd Ua = U0;
            if (igl::arap_solve(bc, adata, Ua) && Ua.rows() == nv && Ua.cols() == 2 && matrixFinite(Ua)
                && countMinorityFlipped(cm.tris, Ua) <= baseFlipped) {
                U = Ua;
            }
        }
    } else if (method == UnwrapMethod::SLIM) {
        igl::SLIMData sdata;
        igl::slim_precompute(V, F, U0, sdata, igl::SYMMETRIC_DIRICHLET, b, bc, 1e-3);
        const Eigen::MatrixXd Us = igl::slim_solve(sdata, iters);
        if (Us.rows() == nv && Us.cols() == 2 && matrixFinite(Us)
            && countMinorityFlipped(cm.tris, Us) <= baseFlipped) {
            U = Us;
        } else {
            // SLIM 出现数值退化或额外翻面时自动回退到 ARAP，再兜底 LSCM。
            igl::ARAPData adata;
            adata.max_iter = iters;
            if (igl::arap_precomputation(V, F, 2, b, adata)) {
                Eigen::MatrixXd Ua = U0;
                if (igl::arap_solve(bc, adata, Ua) && Ua.rows() == nv && Ua.cols() == 2 && matrixFinite(Ua)
                    && countMinorityFlipped(cm.tris, Ua) <= baseFlipped) {
                    U = Ua;
                }
            }
        }
    }
    return true;
}

std::uint64_t constraintPairKey(std::uint32_t a, std::uint32_t b)
{
    const std::uint64_t lo = a < b ? a : b;
    const std::uint64_t hi = a < b ? b : a;
    return (lo << 32) | hi;
}

/// 将 H/V 边约束应用到已展平的 chart UV 上：
///  1) 先做全局刚体旋转，使受约束边整体最贴近目标方向（H=0° / V=90°）；
///  2) 再以 3D 局部等距三角形做约束 Local-Global ARAP 迭代，每步强制投影 H/V 连通分量，
///     既保持低拉伸又保证所有 H 边 dv=0、V 边 du=0。
/// 返回 true 表示该 chart 命中了至少一条边约束并已应用。
bool applyChartEdgeConstraints(const ChartMesh& cm,
                               const std::vector<EdgeConstraint>& constraints3d,
                               Eigen::MatrixXd& U,
                               int iterations)
{
    if (constraints3d.empty() || cm.vertices3d.empty() || cm.tris.empty()
        || U.rows() != static_cast<int>(cm.vertices3d.size()) || U.cols() != 2) {
        return false;
    }

    std::unordered_map<std::uint64_t, EdgeConstraintAxis> cMap;
    cMap.reserve(constraints3d.size() * 2);
    for (const EdgeConstraint& c : constraints3d) {
        if (c.a == c.b || c.axis == EdgeConstraintAxis::None) {
            continue;
        }
        cMap[constraintPairKey(c.a, c.b)] = c.axis;
    }
    if (cMap.empty()) {
        return false;
    }

    struct LocalConstraint {
        int a = 0;
        int b = 0;
        EdgeConstraintAxis axis = EdgeConstraintAxis::Horizontal;
    };
    std::vector<LocalConstraint> localCons;
    std::unordered_set<std::uint64_t> seenLocal;
    const auto checkEdge = [&](std::uint32_t la, std::uint32_t lb) {
        if (la == lb || la >= cm.vertices3d.size() || lb >= cm.vertices3d.size()) {
            return;
        }
        const auto it = cMap.find(constraintPairKey(cm.vertices3d[la], cm.vertices3d[lb]));
        if (it == cMap.end()) {
            return;
        }
        if (seenLocal.insert(constraintPairKey(la, lb)).second) {
            localCons.push_back(LocalConstraint{static_cast<int>(la), static_cast<int>(lb), it->second});
        }
    };
    for (const Tri& t : cm.tris) {
        checkEdge(t.a, t.b);
        checkEdge(t.b, t.c);
        checkEdge(t.c, t.a);
    }
    if (localCons.empty()) {
        return false;
    }

    const int nv = static_cast<int>(cm.vertices3d.size());
    // 1) 全局刚体旋转：让受约束边先对齐到最近的 H/V 方向（避免大角度扭曲或翻面）。
    double sumCos = 0.0;
    double sumSin = 0.0;
    constexpr double kHalfPi = 1.57079632679489661923;
    for (const LocalConstraint& lc : localCons) {
        const double du = U(lc.b, 0) - U(lc.a, 0);
        const double dv = U(lc.b, 1) - U(lc.a, 1);
        const double len = std::hypot(du, dv);
        if (len < 1e-12) {
            continue;
        }
        const double theta = std::atan2(dv, du);
        const double target = (lc.axis == EdgeConstraintAxis::Vertical) ? kHalfPi : 0.0;
        const double err = theta - target;
        sumCos += len * std::cos(2.0 * err);
        sumSin += len * std::sin(2.0 * err);
    }
    if (std::hypot(sumCos, sumSin) > 1e-12) {
        const double rot = -0.5 * std::atan2(sumSin, sumCos);
        const double ca = std::cos(rot);
        const double sa = std::sin(rot);
        const double cu = 0.5 * (U.col(0).minCoeff() + U.col(0).maxCoeff());
        const double cv = 0.5 * (U.col(1).minCoeff() + U.col(1).maxCoeff());
        for (int i = 0; i < nv; ++i) {
            const double du = U(i, 0) - cu;
            const double dv = U(i, 1) - cv;
            U(i, 0) = cu + du * ca - dv * sa;
            U(i, 1) = cv + du * sa + dv * ca;
        }
    }

    // 2) 构建 H/V 连通分量（Dsu）以便每步迭代强制投影。
    FaceDisjointSet hDsu(static_cast<std::size_t>(nv));
    FaceDisjointSet vDsu(static_cast<std::size_t>(nv));
    for (const LocalConstraint& lc : localCons) {
        if (lc.axis == EdgeConstraintAxis::Horizontal) {
            hDsu.unite(static_cast<std::uint32_t>(lc.a), static_cast<std::uint32_t>(lc.b));
        } else if (lc.axis == EdgeConstraintAxis::Vertical) {
            vDsu.unite(static_cast<std::uint32_t>(lc.a), static_cast<std::uint32_t>(lc.b));
        }
    }
    auto buildGroups = [nv](FaceDisjointSet& dsu) {
        std::unordered_map<std::uint32_t, std::vector<int>> buckets;
        for (int i = 0; i < nv; ++i) {
            buckets[dsu.find(static_cast<std::uint32_t>(i))].push_back(i);
        }
        std::vector<std::vector<int>> groups;
        for (auto& kv : buckets) {
            if (kv.second.size() >= 2) {
                groups.push_back(std::move(kv.second));
            }
        }
        return groups;
    };
    const std::vector<std::vector<int>> hGroups = buildGroups(hDsu);
    const std::vector<std::vector<int>> vGroups = buildGroups(vDsu);

    // 3) 约束 Local-Global ARAP 微调，使周围三角形平滑适应被拉平/拉直的约束边。
    struct RestTri {
        int l[3] = {0, 0, 0};
        double rx[3] = {0.0, 0.0, 0.0};
        double ry[3] = {0.0, 0.0, 0.0};
    };
    double geoArea = 0.0;
    double uvArea = 0.0;
    for (const Tri& t : cm.tris) {
        geoArea += triArea3d(cm.pos[t.a], cm.pos[t.b], cm.pos[t.c]);
        uvArea += std::fabs(signedUvArea(t, U));
    }
    const double scaleFactor = (geoArea > 1e-12 && uvArea > 1e-12) ? std::sqrt(uvArea / geoArea) : 1.0;

    std::vector<RestTri> rtris;
    rtris.reserve(cm.tris.size());
    std::vector<int> degCnt(static_cast<std::size_t>(nv), 0);
    for (const Tri& t : cm.tris) {
        const Eigen::Vector3d& p0 = cm.pos[t.a];
        const Eigen::Vector3d& p1 = cm.pos[t.b];
        const Eigen::Vector3d& p2 = cm.pos[t.c];
        const Eigen::Vector3d e1 = p1 - p0;
        const Eigen::Vector3d e2 = p2 - p0;
        const double l1 = e1.norm();
        if (l1 < 1e-9) {
            continue;
        }
        const Eigen::Vector3d ux = e1 / l1;
        const double x2 = e2.dot(ux);
        const double y2 = (e2 - x2 * ux).norm();
        if (y2 < 1e-9) {
            continue;
        }
        const double sa = signedUvArea(t, U);
        const double ySign = sa < 0.0 ? -1.0 : 1.0;
        const double sx[3] = {0.0, l1 * scaleFactor, x2 * scaleFactor};
        const double sy[3] = {0.0, 0.0, y2 * scaleFactor * ySign};
        const double cx = (sx[0] + sx[1] + sx[2]) / 3.0;
        const double cy = (sy[0] + sy[1] + sy[2]) / 3.0;
        RestTri rt;
        rt.l[0] = static_cast<int>(t.a);
        rt.l[1] = static_cast<int>(t.b);
        rt.l[2] = static_cast<int>(t.c);
        for (int k = 0; k < 3; ++k) {
            rt.rx[k] = sx[k] - cx;
            rt.ry[k] = sy[k] - cy;
            degCnt[static_cast<std::size_t>(rt.l[k])] += 1;
        }
        rtris.push_back(rt);
    }

    auto projectConstraints = [&](Eigen::MatrixXd& mat) {
        for (const std::vector<int>& g : hGroups) {
            double avgV = 0.0;
            for (const int idx : g) {
                avgV += mat(idx, 1);
            }
            avgV /= static_cast<double>(g.size());
            for (const int idx : g) {
                mat(idx, 1) = avgV;
            }
        }
        for (const std::vector<int>& g : vGroups) {
            double avgU = 0.0;
            for (const int idx : g) {
                avgU += mat(idx, 0);
            }
            avgU /= static_cast<double>(g.size());
            for (const int idx : g) {
                mat(idx, 0) = avgU;
            }
        }
    };

    Eigen::MatrixXd Uwork = U;
    projectConstraints(Uwork);
    if (!rtris.empty()) {
        std::vector<double> accU(static_cast<std::size_t>(nv), 0.0);
        std::vector<double> accV(static_cast<std::size_t>(nv), 0.0);
        const int effIters = std::max(15, std::min(40, iterations > 0 ? iterations : 25));
        const double blend = 0.55;
        const double oneThird = 1.0 / 3.0;
        for (int it = 0; it < effIters; ++it) {
            std::fill(accU.begin(), accU.end(), 0.0);
            std::fill(accV.begin(), accV.end(), 0.0);
            for (const RestTri& rt : rtris) {
                const int i0 = rt.l[0];
                const int i1 = rt.l[1];
                const int i2 = rt.l[2];
                const double cxd = (Uwork(i0, 0) + Uwork(i1, 0) + Uwork(i2, 0)) * oneThird;
                const double cyd = (Uwork(i0, 1) + Uwork(i1, 1) + Uwork(i2, 1)) * oneThird;
                const double tx[3] = {Uwork(i0, 0) - cxd, Uwork(i1, 0) - cxd, Uwork(i2, 0) - cxd};
                const double ty[3] = {Uwork(i0, 1) - cyd, Uwork(i1, 1) - cyd, Uwork(i2, 1) - cyd};
                const double a = rt.rx[0] * tx[0] + rt.ry[0] * ty[0] + rt.rx[1] * tx[1] + rt.ry[1] * ty[1]
                                 + rt.rx[2] * tx[2] + rt.ry[2] * ty[2];
                const double b = rt.rx[0] * ty[0] - rt.ry[0] * tx[0] + rt.rx[1] * ty[1] - rt.ry[1] * tx[1]
                                 + rt.rx[2] * ty[2] - rt.ry[2] * tx[2];
                const double n2 = a * a + b * b;
                double ca = 1.0;
                double sa = 0.0;
                if (n2 > 1e-20) {
                    const double invN = 1.0 / std::sqrt(n2);
                    ca = a * invN;
                    sa = b * invN;
                }
                for (int k = 0; k < 3; ++k) {
                    const std::size_t idx = static_cast<std::size_t>(rt.l[k]);
                    accU[idx] += cxd + rt.rx[k] * ca - rt.ry[k] * sa;
                    accV[idx] += cyd + rt.rx[k] * sa + rt.ry[k] * ca;
                }
            }
            for (int i = 0; i < nv; ++i) {
                const int d = degCnt[static_cast<std::size_t>(i)];
                if (d > 0) {
                    const double tu = accU[static_cast<std::size_t>(i)] / static_cast<double>(d);
                    const double tv = accV[static_cast<std::size_t>(i)] / static_cast<double>(d);
                    Uwork(i, 0) += (tu - Uwork(i, 0)) * blend;
                    Uwork(i, 1) += (tv - Uwork(i, 1)) * blend;
                }
            }
            projectConstraints(Uwork);
        }
    }
    if (matrixFinite(Uwork)) {
        U = std::move(Uwork);
    }
    return true;
}

} // namespace

UnwrapResult unwrapUv(Mesh& mesh, UvTopology& topo, const SeamSet* seams,
                      const std::vector<std::uint32_t>& selectedFaces, const UnwrapOptions& options)
{
    UnwrapResult res;
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.positions.empty()) {
        res.error = "空网格";
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }

    const std::size_t faceCount = mesh.faces.size();
    std::vector<std::uint8_t> faceSelected(faceCount, 0);
    const bool hasSelectionFilter = !selectedFaces.empty();
    if (hasSelectionFilter) {
        for (const std::uint32_t f : selectedFaces) {
            if (f < faceCount) {
                faceSelected[f] = 1;
            }
        }
    }

    // ---- 1) chart 划分（支持闭合壳自动补切缝重试一次） ----
    SeamSet fallbackSeams;
    const SeamSet* activeSeams = seams;
    bool triedAutoCut = false;

    auto buildCharts = [&](const SeamSet* sPtr, std::vector<std::vector<std::uint32_t>>& outCharts,
                           bool& outUseSeams) {
        outCharts.clear();
        outUseSeams = sPtr != nullptr && sPtr->built() &&
                      sPtr->surface().faceCount() == faceCount && sPtr->seamCount() > 0;
        if (outUseSeams) {
            const MeshTopology& st = sPtr->surface();
            FaceDisjointSet dsu(faceCount);
            for (std::uint32_t e = 0; e < st.edgeCount(); ++e) {
                if (sPtr->isSeam(e)) {
                    continue;
                }
                const MeshEdge& edge = st.edge(e);
                // 非流形保护：仅严格两面共享的 3D 边才跨面合并 chart；
                // 边界边（1 面）与 >2 面共享的非流形边保持为 chart 边界，避免把互相穿插的面绑进同一 LSCM 求解。
                if (edge.faces.size() != 2) {
                    continue;
                }
                dsu.unite(edge.faces[0], edge.faces[1]);
            }
            std::vector<std::uint32_t> rootChart(faceCount, kInvalidIndex);
            for (std::uint32_t f = 0; f < faceCount; ++f) {
                const std::uint32_t root = dsu.find(f);
                if (rootChart[root] == kInvalidIndex) {
                    rootChart[root] = static_cast<std::uint32_t>(outCharts.size());
                    outCharts.emplace_back();
                }
                outCharts[rootChart[root]].push_back(f);
            }
        } else {
            // 无 seam：按现有 UV 孤岛作为 chart（沿已有接缝重新展开）。
            const std::size_t islandCount = topo.islandCount();
            std::vector<std::uint32_t> islandChart(islandCount, kInvalidIndex);
            for (std::uint32_t f = 0; f < faceCount; ++f) {
                const std::uint32_t isl = topo.faceIsland(f);
                if (isl == kInvalidIndex || isl >= islandCount) {
                    continue;
                }
                if (islandChart[isl] == kInvalidIndex) {
                    islandChart[isl] = static_cast<std::uint32_t>(outCharts.size());
                    outCharts.emplace_back();
                }
                outCharts[islandChart[isl]].push_back(f);
            }
        }
    };

    // 局部原地展平（preservePlacement && !packCharts）前先采样参考纹素密度（优先取未选中的周围孤岛）。
    double refUvPer3d = 0.0;
    if (options.preservePlacement && !options.packCharts && hasSelectionFilter) {
        std::vector<std::uint32_t> unselected;
        unselected.reserve(faceCount);
        for (std::uint32_t f = 0; f < faceCount; ++f) {
            if (!faceSelected[f]) {
                unselected.push_back(f);
            }
        }
        const FaceSetUvStats uns = measureFaceSetUvStats(mesh, unselected);
        if (uns.uvArea > 1e-12 && uns.surfArea > 1e-12) {
            refUvPer3d = std::sqrt(uns.uvArea / uns.surfArea);
        }
    }

    std::vector<std::vector<std::uint32_t>> charts;
    bool useSeams = false;
    buildCharts(activeSeams, charts, useSeams);

    // 闭合壳兜底检测：若目标 chart 中存在无边界闭合壳且启用了 autoCutClosedShells，自动补切缝后再展平。
    if (options.autoCutClosedShells) {
        bool anyClosedTarget = false;
        ChartMesh probe;
        for (const std::vector<std::uint32_t>& chartFaces : charts) {
            bool touches = !hasSelectionFilter;
            if (!touches) {
                for (const std::uint32_t f : chartFaces) {
                    if (faceSelected[f]) {
                        touches = true;
                        break;
                    }
                }
            }
            if (!touches) {
                continue;
            }
            buildChartMesh(mesh, chartFaces, useSeams ? activeSeams : nullptr, probe);
            if (probe.tris.empty()) {
                continue;
            }
            Eigen::MatrixXi F(static_cast<int>(probe.tris.size()), 3);
            for (std::size_t t = 0; t < probe.tris.size(); ++t) {
                F(static_cast<int>(t), 0) = static_cast<int>(probe.tris[t].a);
                F(static_cast<int>(t), 1) = static_cast<int>(probe.tris[t].b);
                F(static_cast<int>(t), 2) = static_cast<int>(probe.tris[t].c);
            }
            Eigen::VectorXi bnd;
            igl::boundary_loop(F, bnd);
            if (bnd.size() < 2) {
                anyClosedTarget = true;
                break;
            }
        }
        if (anyClosedTarget && !triedAutoCut) {
            triedAutoCut = true;
            if (activeSeams && activeSeams->built() && activeSeams->surface().faceCount() == faceCount) {
                fallbackSeams = *activeSeams;
            } else {
                fallbackSeams.build(mesh);
                fallbackSeams.markFromUvBreaks(mesh);
            }
            const SmartSeamOpenStats openStats = openClosedTubularShellSeams(mesh, topo, fallbackSeams, 4);
            if (openStats.seamEdgesAdded == 0) {
                // 封闭硬边壳（如全焊接立方体）：按 45° 锐边补切缝兜底。
                fallbackSeams.markSharpEdges(mesh, 45.0f);
            }
            if (fallbackSeams.seamCount() > 0) {
                activeSeams = &fallbackSeams;
                buildCharts(activeSeams, charts, useSeams);
            }
        }
    }

    // ---- 2) 逐 chart 展平 ----
    ChartMesh cm;
    std::string lastError;
    std::size_t totalFlipped = 0;
    double totalUv = 0.0;
    double totalSurf = 0.0;
    double maxStretch = 1.0;

    for (const std::vector<std::uint32_t>& chartFaces : charts) {
        bool touches = !hasSelectionFilter;
        if (!touches) {
            for (const std::uint32_t f : chartFaces) {
                if (faceSelected[f]) {
                    touches = true;
                    break;
                }
            }
        }
        if (!touches) {
            continue;
        }

        const FaceSetUvStats origStats =
            (options.preservePlacement && !options.packCharts) ? measureFaceSetUvStats(mesh, chartFaces) : FaceSetUvStats{};

        buildChartMesh(mesh, chartFaces, useSeams ? activeSeams : nullptr, cm);
        if (cm.tris.empty()) {
            ++res.skippedCharts;
            lastError = "退化 chart（无有效 3D 三角形）";
            continue;
        }

        Eigen::MatrixXd U;
        std::string err;
        if (!parameterizeChart(cm, options.method, options.iterations, U, err)) {
            ++res.skippedCharts;
            lastError = err;
            continue;
        }

        const ChartEval ev = evaluateAndNormalize(cm.pos, cm.tris, U, options.normalizeDensity);
        const bool constrained = applyChartEdgeConstraints(cm, options.edgeConstraints, U, options.iterations);
        if (options.autoOrientCharts && !constrained) {
            autoOrientChartUv(cm, U);
        }
        if (options.preservePlacement && !options.packCharts && U.rows() > 0) {
            double targetScale = refUvPer3d;
            if (!(targetScale > 1e-6) && origStats.uvArea > 1e-12 && origStats.surfArea > 1e-12) {
                targetScale = std::sqrt(origStats.uvArea / origStats.surfArea);
            }
            if (targetScale > 1e-6 && std::isfinite(targetScale)) {
                U *= targetScale;
            }
            if (origStats.hasUvBounds) {
                const double curCx = 0.5 * (U.col(0).minCoeff() + U.col(0).maxCoeff());
                const double curCy = 0.5 * (U.col(1).minCoeff() + U.col(1).maxCoeff());
                U.col(0).array() += (origStats.centerU - curCx);
                U.col(1).array() += (origStats.centerV - curCy);
            }
        }
        totalFlipped += ev.flipped;
        totalUv += ev.uvArea;
        totalSurf += ev.surfArea;
        maxStretch = std::max(maxStretch, ev.maxStretch);

        // 写回：为 chart 的每个局部顶点追加一个 UV 顶点，重写该 chart 全部面的角引用。
        const std::uint32_t base = static_cast<std::uint32_t>(mesh.uvs.size());
        const int nv = static_cast<int>(cm.vertices3d.size());
        for (int i = 0; i < nv; ++i) {
            mesh.uvs.push_back(Vec2{static_cast<float>(U(i, 0)), static_cast<float>(U(i, 1))});
        }
        for (std::size_t ci = 0; ci < cm.globalCorners.size(); ++ci) {
            const std::uint32_t gc = cm.globalCorners[ci];
            const std::uint32_t loc = cm.cornerLocal[ci];
            if (gc < mesh.corners.size() && loc < static_cast<std::uint32_t>(nv)) {
                mesh.corners[gc].uv = base + loc;
            }
        }
        res.processedFaces += chartFaces.size();
        ++res.charts;
    }

    res.flippedTriangles = totalFlipped;
    res.meanStretch = totalSurf > 0.0 ? totalUv / totalSurf : 0.0;
    res.maxStretch = maxStretch;

    if (res.charts == 0) {
        res.error = lastError.empty() ? std::string("没有可展平的 chart") : lastError;
        return res;
    }

    // ---- 3) 清理并重建 UV 拓扑 ----
    compactUvTable(mesh);
    topo.build(mesh);

    // ---- 4) 可选：自动打包（重排全部 UV 孤岛到 [0,1]²） ----
    if (options.packCharts) {
        const PackResult pr = packUvIslands(mesh, topo, options.pack);
        if (!pr.ok && !pr.error.empty()) {
            res.error = pr.error;
        }
    }
    res.ok = true;
    return res;
}

// ---------------------------------------------------------------------------
// relaxUv
// ---------------------------------------------------------------------------

UnwrapResult relaxUv(Mesh& mesh, UvTopology& topo, const std::vector<std::uint32_t>& selectedFaces,
                     UnwrapMethod method, int iterations)
{
    UnwrapResult res;
    if (method != UnwrapMethod::ARAP && method != UnwrapMethod::SLIM) {
        res.error = "Relax 仅支持 ARAP / SLIM 方法";
        return res;
    }
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.uvs.empty()) {
        res.error = "空网格";
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.vertexCount() != mesh.uvs.size()) {
        topo.build(mesh);
    }
    const std::size_t islandCount = topo.islandCount();
    if (islandCount == 0) {
        res.error = "没有 UV 孤岛";
        return res;
    }

    std::vector<std::uint8_t> islandSelected(islandCount, selectedFaces.empty() ? 1 : 0);
    if (!selectedFaces.empty()) {
        for (const std::uint32_t f : selectedFaces) {
            if (f < mesh.faces.size()) {
                const std::uint32_t isl = topo.faceIsland(f);
                if (isl < islandCount) {
                    islandSelected[isl] = 1;
                }
            }
        }
    }
    std::vector<std::vector<std::uint32_t>> islands(islandCount);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < islandCount) {
            islands[isl].push_back(f);
        }
    }

    std::vector<std::uint32_t> localOf(mesh.uvs.size(), kInvalidIndex);
    std::string lastError;
    std::size_t totalFlipped = 0;
    double totalUv = 0.0;
    double totalSurf = 0.0;
    double maxStretch = 1.0;
    const int iters = iterations > 0 ? iterations : 1;

    for (std::uint32_t isl = 0; isl < islandCount; ++isl) {
        if (!islandSelected[isl] || islands[isl].empty()) {
            continue;
        }
        std::vector<std::uint32_t> uvIndices; ///< local → UV 索引
        std::vector<Eigen::Vector3d> pos;
        std::vector<Tri> tris;
        std::vector<std::uint32_t> touched;
        std::vector<Eigen::Vector2d> uv0; ///< local → 当前 UV（收集后一次性构建 U，避免逐顶点 conservativeResize 的 O(n²) 卡顿）

        auto getLocal = [&](std::uint32_t cornerIndex) -> std::uint32_t {
            const Corner& c = mesh.corners[cornerIndex];
            if (c.uv >= mesh.uvs.size() || c.vertex >= mesh.positions.size()) {
                return kInvalidIndex;
            }
            if (!finiteVec2(mesh.uvs[c.uv]) || !finiteVec3(mesh.positions[c.vertex])) {
                return kInvalidIndex; // 非有限输入不参与 Eigen 松弛
            }
            std::uint32_t& l = localOf[c.uv];
            if (l == kInvalidIndex) {
                l = static_cast<std::uint32_t>(uvIndices.size());
                uvIndices.push_back(c.uv);
                const Vec3& p = mesh.positions[c.vertex];
                pos.emplace_back(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
                const Vec2& t = mesh.uvs[c.uv];
                uv0.emplace_back(static_cast<double>(t.u), static_cast<double>(t.v));
                touched.push_back(c.uv);
            }
            return l;
        };

        for (const std::uint32_t f : islands[isl]) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            const std::uint32_t l0 = getLocal(first);
            std::uint32_t prev = getLocal(first + 1);
            for (std::uint32_t i = 1; i + 1 < deg; ++i) {
                const std::uint32_t cur = getLocal(first + i + 1);
                if (l0 != kInvalidIndex && prev != kInvalidIndex && cur != kInvalidIndex && l0 != prev &&
                    prev != cur && l0 != cur) {
                    if (pos[l0].allFinite() && pos[prev].allFinite() && pos[cur].allFinite() &&
                        triArea3d(pos[l0], pos[prev], pos[cur]) > 1e-13) {
                        tris.push_back(Tri{l0, prev, cur});
                    }
                }
                prev = cur;
            }
        }

        auto resetLocal = [&]() {
            for (const std::uint32_t uv : touched) {
                localOf[uv] = kInvalidIndex;
            }
        };

        if (tris.size() < 2 || uvIndices.size() < 4) {
            ++res.skippedCharts;
            resetLocal();
            continue;
        }

        const int nv = static_cast<int>(uvIndices.size());
        const int nt = static_cast<int>(tris.size());
        Eigen::MatrixXd U(nv, 2);
        for (int i = 0; i < nv; ++i) {
            U.row(i) = uv0[static_cast<std::size_t>(i)].transpose();
        }
        Eigen::MatrixXd V(nv, 3);
        for (int i = 0; i < nv; ++i) {
            V.row(i) = pos[static_cast<std::size_t>(i)].transpose();
        }
        Eigen::MatrixXi F(nt, 3);
        for (int t = 0; t < nt; ++t) {
            const Tri& tri = tris[static_cast<std::size_t>(t)];
            F(t, 0) = static_cast<int>(tri.a);
            F(t, 1) = static_cast<int>(tri.b);
            F(t, 2) = static_cast<int>(tri.c);
        }

        Eigen::VectorXi bnd;
        igl::boundary_loop(F, bnd);
        if (bnd.size() < 2) {
            ++res.skippedCharts;
            lastError = "孤立岛无边界（无法固定边界松弛）";
            resetLocal();
            continue;
        }
        Eigen::MatrixXd bc(bnd.size(), 2);
        for (int i = 0; i < bnd.size(); ++i) {
            bc.row(i) = U.row(bnd(i));
        }
        Eigen::MatrixXd Unew = U;
        if (bnd.size() < nv) {
            // 有内部顶点才需要求解。
            if (method == UnwrapMethod::ARAP) {
                igl::ARAPData adata;
                adata.max_iter = iters;
                if (igl::arap_precomputation(V, F, 2, bnd, adata)) {
                    Eigen::MatrixXd Ua = U;
                    if (igl::arap_solve(bc, adata, Ua) && Ua.rows() == nv && Ua.cols() == 2 && matrixFinite(Ua)) {
                        Unew = Ua;
                    }
                }
            } else {
                igl::SLIMData sdata;
                igl::slim_precompute(V, F, U, sdata, igl::SYMMETRIC_DIRICHLET, bnd, bc, 100.0);
                const Eigen::MatrixXd Us = igl::slim_solve(sdata, iters);
                if (Us.rows() == nv && Us.cols() == 2 && matrixFinite(Us)) {
                    Unew = Us;
                }
            }
        }

        const ChartEval ev = measureChart(pos, tris, Unew);
        totalFlipped += ev.flipped;
        totalUv += ev.uvArea;
        totalSurf += ev.surfArea;
        maxStretch = std::max(maxStretch, ev.maxStretch);

        for (int i = 0; i < nv; ++i) {
            mesh.uvs[uvIndices[static_cast<std::size_t>(i)]] =
                Vec2{static_cast<float>(Unew(i, 0)), static_cast<float>(Unew(i, 1))};
        }
        res.processedFaces += islands[isl].size();
        ++res.charts;
        resetLocal();
    }

    res.flippedTriangles = totalFlipped;
    res.meanStretch = totalSurf > 0.0 ? totalUv / totalSurf : 0.0;
    res.maxStretch = maxStretch;
    res.ok = res.charts > 0;
    if (!res.ok && res.error.empty()) {
        res.error = lastError.empty() ? std::string("没有可松弛的 UV 孤岛") : lastError;
    }
    return res;
}

UnwrapResult optimizeRelaxUv(Mesh& mesh, const UvTopology& topoIn, const std::vector<std::uint32_t>& selectedFaces,
                             int iterations, float strength, const std::vector<std::uint8_t>* pinned,
                             const std::vector<std::uint32_t>* targetUvs,
                             const std::vector<EdgeConstraint>* edgeConstraints)
{
    UnwrapResult res;
    if (mesh.faces.empty() || mesh.corners.empty() || mesh.uvs.empty()) {
        res.error = "空网格";
        return res;
    }
    UvTopology localTopo;
    const UvTopology* topoPtr = &topoIn;
    if (!topoIn.built() || topoIn.faceCount() != mesh.faces.size() || topoIn.vertexCount() != mesh.uvs.size()) {
        localTopo.build(mesh);
        topoPtr = &localTopo;
    }
    const UvTopology& topo = *topoPtr;
    const std::size_t islandCount = topo.islandCount();
    if (islandCount == 0) {
        res.error = "没有 UV 孤岛";
        return res;
    }

    const bool useUvTargets = (targetUvs != nullptr && !targetUvs->empty());
    const bool hasSel = useUvTargets || !selectedFaces.empty();
    std::vector<std::uint8_t> faceSel(mesh.faces.size(), 0);
    if (hasSel && !useUvTargets) {
        for (const std::uint32_t f : selectedFaces) {
            if (f < mesh.faces.size()) {
                faceSel[f] = 1;
            }
        }
    }
    std::vector<std::uint8_t> islandSel(islandCount, hasSel ? 0 : 1);
    std::vector<std::uint8_t> uvTarget(mesh.uvs.size(), hasSel ? 0 : 1);
    if (useUvTargets) {
        for (const std::uint32_t uv : *targetUvs) {
            if (uv >= mesh.uvs.size()) {
                continue;
            }
            uvTarget[uv] = 1;
            if (topo.vertexCount() == mesh.uvs.size()) {
                const std::uint32_t isl = topo.vertexIsland(uv);
                if (isl < islandCount) {
                    islandSel[isl] = 1;
                }
            }
        }
        // 目标 UV 列表全部非法时回退为全模型，避免误判为“空选区”。
        bool anyTarget = false;
        for (const std::uint8_t v : uvTarget) {
            if (v) {
                anyTarget = true;
                break;
            }
        }
        if (!anyTarget) {
            std::fill(islandSel.begin(), islandSel.end(), static_cast<std::uint8_t>(1));
            std::fill(uvTarget.begin(), uvTarget.end(), static_cast<std::uint8_t>(1));
        }
    }
    if (hasSel && !useUvTargets) {
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            if (!faceSel[f]) {
                continue;
            }
            const std::uint32_t isl = topo.faceIsland(f);
            if (isl < islandCount) {
                islandSel[isl] = 1;
            }
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < uvTarget.size()) {
                    uvTarget[uv] = 1;
                }
            }
        }
    }
    std::vector<std::vector<std::uint32_t>> islands(islandCount);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl < islandCount) {
            islands[isl].push_back(f);
        }
    }

    const auto isPinned = [pinned](std::uint32_t uv) {
        return pinned && uv < pinned->size() && (*pinned)[uv] != 0;
    };
    const auto triLocal = [](const Vec3& p0, const Vec3& p1, const Vec3& p2, double out[3][2]) -> bool {
        if (!finiteVec3(p0) || !finiteVec3(p1) || !finiteVec3(p2)) {
            return false;
        }
        const double e1x = static_cast<double>(p1.x) - p0.x;
        const double e1y = static_cast<double>(p1.y) - p0.y;
        const double e1z = static_cast<double>(p1.z) - p0.z;
        const double e2x = static_cast<double>(p2.x) - p0.x;
        const double e2y = static_cast<double>(p2.y) - p0.y;
        const double e2z = static_cast<double>(p2.z) - p0.z;
        const double l1 = std::sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
        if (l1 < 1e-8) {
            return false;
        }
        const double ux = e1x / l1;
        const double uy = e1y / l1;
        const double uz = e1z / l1;
        const double x2 = e2x * ux + e2y * uy + e2z * uz;
        const double px = e2x - x2 * ux;
        const double py = e2y - x2 * uy;
        const double pz = e2z - x2 * uz;
        const double y2 = std::sqrt(px * px + py * py + pz * pz);
        if (y2 < 1e-8) {
            return false;
        }
        out[0][0] = 0.0;
        out[0][1] = 0.0;
        out[1][0] = l1;
        out[1][1] = 0.0;
        out[2][0] = x2;
        out[2][1] = y2;
        return true;
    };

    struct OptTri {
        int l[3] = {0, 0, 0};
        double rx[3] = {0.0, 0.0, 0.0}; ///< 相对模板重心的 x 偏移
        double ry[3] = {0.0, 0.0, 0.0};
        double ySign = 1.0;             ///< 初始 UV 绕向符号（用于防翻转检测）
    };

    std::vector<std::uint32_t> localOf(mesh.uvs.size(), kInvalidIndex);
    const int iters = std::max(1, iterations);
    const double blend = std::min(1.0, std::max(0.1, static_cast<double>(strength)));
    std::string lastError;

    for (std::uint32_t isl = 0; isl < islandCount; ++isl) {
        if (!islandSel[isl] || islands[isl].empty()) {
            continue;
        }
        const std::vector<std::uint32_t>& faces = islands[isl];
        std::vector<std::uint32_t> uvIds;
        uvIds.reserve(faces.size() * 4);
        double geoArea = 0.0;
        double uvArea = 0.0;
        double uMin = 1e30;
        double vMin = 1e30;
        double uMax = -1e30;
        double vMax = -1e30;
        bool valid = true;
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg) || deg < 3) {
                continue;
            }
            const Corner& c0 = mesh.corners[first];
            if (c0.vertex >= mesh.positions.size() || c0.uv >= mesh.uvs.size()) {
                valid = false;
                break;
            }
            const Vec3& p0 = mesh.positions[c0.vertex];
            for (std::uint32_t k = 0; k < deg; ++k) {
                const Corner& c = mesh.corners[first + k];
                if (c.uv >= mesh.uvs.size() || c.vertex >= mesh.positions.size()
                    || !finiteVec2(mesh.uvs[c.uv]) || !finiteVec3(mesh.positions[c.vertex])) {
                    valid = false;
                    break;
                }
                uvIds.push_back(c.uv);
                uMin = std::min(uMin, static_cast<double>(mesh.uvs[c.uv].u));
                uMax = std::max(uMax, static_cast<double>(mesh.uvs[c.uv].u));
                vMin = std::min(vMin, static_cast<double>(mesh.uvs[c.uv].v));
                vMax = std::max(vMax, static_cast<double>(mesh.uvs[c.uv].v));
            }
            if (!valid) {
                break;
            }
            // 3D 面积（扇形三角化）
            for (std::uint32_t k = 1; k + 1 < deg; ++k) {
                const Vec3& pa = mesh.positions[mesh.corners[first + k].vertex];
                const Vec3& pb = mesh.positions[mesh.corners[first + k + 1].vertex];
                const double ax = static_cast<double>(pa.x) - p0.x;
                const double ay = static_cast<double>(pa.y) - p0.y;
                const double az = static_cast<double>(pa.z) - p0.z;
                const double bx = static_cast<double>(pb.x) - p0.x;
                const double by = static_cast<double>(pb.y) - p0.y;
                const double bz = static_cast<double>(pb.z) - p0.z;
                const double cx = ay * bz - az * by;
                const double cy = az * bx - ax * bz;
                const double cz = ax * by - ay * bx;
                const double a3 = 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
                if (std::isfinite(a3)) {
                    geoArea += a3;
                }
            }
            // UV 面积（多边形鞋带）
            double sa = 0.0;
            for (std::uint32_t k = 0; k < deg; ++k) {
                const Vec2& p = mesh.uvs[mesh.corners[first + k].uv];
                const Vec2& q = mesh.uvs[mesh.corners[first + (k + 1) % deg].uv];
                sa += static_cast<double>(p.u) * q.v - static_cast<double>(q.u) * p.v;
            }
            uvArea += 0.5 * std::fabs(sa);
        }
        if (!valid || uvIds.empty()) {
            continue;
        }
        std::sort(uvIds.begin(), uvIds.end());
        uvIds.erase(std::unique(uvIds.begin(), uvIds.end()), uvIds.end());
        const double origArea = uvArea;
        const double origCu = 0.5 * (uMin + uMax);
        const double origCv = 0.5 * (vMin + vMax);
        const double scaleFactor = (geoArea > 1e-8 && uvArea > 1e-10) ? std::sqrt(uvArea / geoArea) : 0.01;

        // 建立局部顶点索引 / 初始 UV / 度
        std::vector<double> lu;
        std::vector<double> lv;
        std::vector<int> degCnt;
        lu.reserve(uvIds.size());
        lv.reserve(uvIds.size());
        degCnt.reserve(uvIds.size());
        for (const std::uint32_t uv : uvIds) {
            localOf[uv] = static_cast<std::uint32_t>(lu.size());
            lu.push_back(static_cast<double>(mesh.uvs[uv].u));
            lv.push_back(static_cast<double>(mesh.uvs[uv].v));
            degCnt.push_back(0);
        }
        const auto resetLocal = [&]() {
            for (const std::uint32_t uv : uvIds) {
                localOf[uv] = kInvalidIndex;
            }
        };

        std::vector<OptTri> tris;
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg) || deg < 3) {
                continue;
            }
            const std::uint32_t uv0 = mesh.corners[first].uv;
            for (std::uint32_t k = 1; k + 1 < deg; ++k) {
                const std::uint32_t uv1 = mesh.corners[first + k].uv;
                const std::uint32_t uv2 = mesh.corners[first + k + 1].uv;
                if (uv0 >= localOf.size() || localOf[uv0] == kInvalidIndex || localOf[uv1] == kInvalidIndex
                    || localOf[uv2] == kInvalidIndex) {
                    continue;
                }
                double loc[3][2];
                if (!triLocal(mesh.positions[mesh.corners[first].vertex],
                              mesh.positions[mesh.corners[first + k].vertex],
                              mesh.positions[mesh.corners[first + k + 1].vertex], loc)) {
                    continue;
                }
                const Vec2& t0 = mesh.uvs[uv0];
                const Vec2& t1 = mesh.uvs[uv1];
                const Vec2& t2 = mesh.uvs[uv2];
                const double cross = (static_cast<double>(t1.u) - t0.u) * (static_cast<double>(t2.v) - t0.v)
                                     - (static_cast<double>(t2.u) - t0.u) * (static_cast<double>(t1.v) - t0.v);
                if (std::fabs(cross) < 1e-14) {
                    continue;
                }
                const double ySign = cross < 0.0 ? -1.0 : 1.0;
                double sx[3];
                double sy[3];
                for (int i = 0; i < 3; ++i) {
                    sx[i] = loc[i][0] * scaleFactor;
                    sy[i] = loc[i][1] * scaleFactor * ySign;
                }
                const double cxs = (sx[0] + sx[1] + sx[2]) / 3.0;
                const double cys = (sy[0] + sy[1] + sy[2]) / 3.0;
                OptTri t;
                t.l[0] = static_cast<int>(localOf[uv0]);
                t.l[1] = static_cast<int>(localOf[uv1]);
                t.l[2] = static_cast<int>(localOf[uv2]);
                t.ySign = ySign;
                for (int i = 0; i < 3; ++i) {
                    t.rx[i] = sx[i] - cxs;
                    t.ry[i] = sy[i] - cys;
                }
                tris.push_back(t);
                degCnt[static_cast<std::size_t>(t.l[0])] += 1;
                degCnt[static_cast<std::size_t>(t.l[1])] += 1;
                degCnt[static_cast<std::size_t>(t.l[2])] += 1;
            }
        }
        if (tris.empty()) {
            resetLocal();
            continue;
        }

        // 可动顶点：本岛选中且（整岛全选或属于选中面的 UV）且非钉住
        bool fullIsland = true;
        for (const std::uint32_t uv : uvIds) {
            if (uv >= uvTarget.size() || !uvTarget[uv]) {
                fullIsland = false;
                break;
            }
        }
        bool anyPinned = false;
        for (const std::uint32_t uv : uvIds) {
            if (isPinned(uv)) {
                anyPinned = true;
                break;
            }
        }
        const int kCnt = static_cast<int>(lu.size());
        std::vector<double> invW(static_cast<std::size_t>(kCnt), 0.0);
        std::vector<std::uint8_t> isMovable(static_cast<std::size_t>(kCnt), 0);
        std::vector<int> movable;
        movable.reserve(static_cast<std::size_t>(kCnt));
        for (int i = 0; i < kCnt; ++i) {
            if (degCnt[static_cast<std::size_t>(i)] > 0) {
                invW[static_cast<std::size_t>(i)] = 1.0 / static_cast<double>(degCnt[static_cast<std::size_t>(i)]);
            }
            const std::uint32_t uv = uvIds[static_cast<std::size_t>(i)];
            if (degCnt[static_cast<std::size_t>(i)] > 0 && uv < uvTarget.size() && uvTarget[uv] && !isPinned(uv)) {
                movable.push_back(i);
                isMovable[static_cast<std::size_t>(i)] = 1;
            }
        }
        if (movable.empty()) {
            resetLocal();
            continue;
        }

        // 收集当前孤岛内的 H/V 边约束连通分量。
        std::vector<std::vector<int>> hGroups;
        std::vector<std::vector<int>> vGroups;
        if (edgeConstraints && !edgeConstraints->empty()) {
            FaceDisjointSet hDsu(static_cast<std::size_t>(kCnt));
            FaceDisjointSet vDsu(static_cast<std::size_t>(kCnt));
            bool anyH = false;
            bool anyV = false;
            for (const EdgeConstraint& ec : *edgeConstraints) {
                if (ec.a == ec.b || ec.axis == EdgeConstraintAxis::None
                    || ec.a >= localOf.size() || ec.b >= localOf.size()) {
                    continue;
                }
                const std::uint32_t la = localOf[ec.a];
                const std::uint32_t lb = localOf[ec.b];
                if (la == kInvalidIndex || lb == kInvalidIndex || la == lb) {
                    continue;
                }
                if (ec.axis == EdgeConstraintAxis::Horizontal) {
                    hDsu.unite(la, lb);
                    anyH = true;
                } else if (ec.axis == EdgeConstraintAxis::Vertical) {
                    vDsu.unite(la, lb);
                    anyV = true;
                }
            }
            auto collectGroups = [kCnt](FaceDisjointSet& dsu, std::vector<std::vector<int>>& out) {
                std::unordered_map<std::uint32_t, std::vector<int>> buckets;
                for (int i = 0; i < kCnt; ++i) {
                    buckets[dsu.find(static_cast<std::uint32_t>(i))].push_back(i);
                }
                for (auto& kv : buckets) {
                    if (kv.second.size() >= 2) {
                        out.push_back(std::move(kv.second));
                    }
                }
            };
            if (anyH) {
                collectGroups(hDsu, hGroups);
            }
            if (anyV) {
                collectGroups(vDsu, vGroups);
            }
        }
        auto projectEdgeConstraintsOn = [&](std::vector<double>& uVec, std::vector<double>& vVec) {
            for (const std::vector<int>& g : hGroups) {
                double fixedSum = 0.0;
                int fixedCnt = 0;
                double allSum = 0.0;
                for (const int idx : g) {
                    const double v = vVec[static_cast<std::size_t>(idx)];
                    allSum += v;
                    if (!isMovable[static_cast<std::size_t>(idx)]) {
                        fixedSum += v;
                        ++fixedCnt;
                    }
                }
                const double targetV = fixedCnt > 0 ? (fixedSum / static_cast<double>(fixedCnt))
                                                    : (allSum / static_cast<double>(g.size()));
                for (const int idx : g) {
                    if (isMovable[static_cast<std::size_t>(idx)]) {
                        vVec[static_cast<std::size_t>(idx)] = targetV;
                    }
                }
            }
            for (const std::vector<int>& g : vGroups) {
                double fixedSum = 0.0;
                int fixedCnt = 0;
                double allSum = 0.0;
                for (const int idx : g) {
                    const double u = uVec[static_cast<std::size_t>(idx)];
                    allSum += u;
                    if (!isMovable[static_cast<std::size_t>(idx)]) {
                        fixedSum += u;
                        ++fixedCnt;
                    }
                }
                const double targetU = fixedCnt > 0 ? (fixedSum / static_cast<double>(fixedCnt))
                                                    : (allSum / static_cast<double>(g.size()));
                for (const int idx : g) {
                    if (isMovable[static_cast<std::size_t>(idx)]) {
                        uVec[static_cast<std::size_t>(idx)] = targetU;
                    }
                }
            }
        };
        const bool hasEdgeCons = !hGroups.empty() || !vGroups.empty();

        // 控制大图面数下的迭代上限（兼顾收敛深度与耗时）。
        int effIters = iters;
        const std::size_t nTris = tris.size();
        if (nTris > 20000) {
            effIters = std::min(effIters, std::max(12, static_cast<int>(1500000 / nTris)));
        }

        const double oneThird = 1.0 / 3.0;
        auto evalAndAccumulate = [&](const std::vector<double>& curU, const std::vector<double>& curV,
                                     std::vector<double>& outAccU, std::vector<double>& outAccV,
                                     int& outFlips) -> double {
            std::fill(outAccU.begin(), outAccU.end(), 0.0);
            std::fill(outAccV.begin(), outAccV.end(), 0.0);
            outFlips = 0;
            double energy = 0.0;
            for (const OptTri& t : tris) {
                const std::size_t i0 = static_cast<std::size_t>(t.l[0]);
                const std::size_t i1 = static_cast<std::size_t>(t.l[1]);
                const std::size_t i2 = static_cast<std::size_t>(t.l[2]);
                const double x0 = curU[i0];
                const double y0 = curV[i0];
                const double x1 = curU[i1];
                const double y1 = curV[i1];
                const double x2 = curU[i2];
                const double y2 = curV[i2];
                const double cross = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
                if (!std::isfinite(cross) || cross * t.ySign <= 1e-14) {
                    ++outFlips;
                }
                const double cxd = (x0 + x1 + x2) * oneThird;
                const double cyd = (y0 + y1 + y2) * oneThird;
                const double tx[3] = {x0 - cxd, x1 - cxd, x2 - cxd};
                const double ty[3] = {y0 - cyd, y1 - cyd, y2 - cyd};
                const double a = t.rx[0] * tx[0] + t.ry[0] * ty[0] + t.rx[1] * tx[1] + t.ry[1] * ty[1]
                                 + t.rx[2] * tx[2] + t.ry[2] * ty[2];
                const double b = t.rx[0] * ty[0] - t.ry[0] * tx[0] + t.rx[1] * ty[1] - t.ry[1] * tx[1]
                                 + t.rx[2] * ty[2] - t.ry[2] * tx[2];
                const double n2 = a * a + b * b;
                double ca = 1.0;
                double sa = 0.0;
                if (n2 > 1e-20) {
                    const double invN = 1.0 / std::sqrt(n2);
                    ca = a * invN;
                    sa = b * invN;
                }
                const std::size_t idx[3] = {i0, i1, i2};
                for (int k = 0; k < 3; ++k) {
                    const double rxr = t.rx[k] * ca - t.ry[k] * sa;
                    const double ryr = t.rx[k] * sa + t.ry[k] * ca;
                    outAccU[idx[k]] += cxd + rxr;
                    outAccV[idx[k]] += cyd + ryr;
                    const double ex = tx[k] - rxr;
                    const double ey = ty[k] - ryr;
                    energy += ex * ex + ey * ey;
                }
            }
            return energy;
        };

        // 因三角形重心 cxd 包含自身 1/3 权重，精确局部-全局步长相对 (tu - lu) 为 1.5x；
        // 结合 Nesterov 动量加速（能量上升或新增翻转时自动重启并回退阻尼步），显著提升单次收敛率。
        const double baseStep = std::min(1.0, 1.5 * blend);
        const double charScale = std::max(std::sqrt(std::max(origArea, 1e-10)), 1e-4);

        std::vector<double> accU(static_cast<std::size_t>(kCnt), 0.0);
        std::vector<double> accV(static_cast<std::size_t>(kCnt), 0.0);
        std::vector<double> nextAccU(static_cast<std::size_t>(kCnt), 0.0);
        std::vector<double> nextAccV(static_cast<std::size_t>(kCnt), 0.0);
        std::vector<double> prevU = lu;
        std::vector<double> prevV = lv;
        std::vector<double> yU = lu;
        std::vector<double> yV = lv;
        std::vector<double> candU = lu;
        std::vector<double> candV = lv;

        int curFlips = 0;
        double curEnergy = evalAndAccumulate(lu, lv, accU, accV, curFlips);
        int momK = 0;
        int stableSteps = 0;

        for (int it = 0; it < effIters; ++it) {
            bool accepted = false;
            int candFlips = curFlips;
            double candEnergy = curEnergy;

            // 1) 尝试 Nesterov 动量外推步（仅在第 2 步起启用；严格要求有限、不新增翻转且能量不升高）。
            const double beta = (momK > 0)
                                    ? std::min(0.80, static_cast<double>(momK - 1) / static_cast<double>(momK + 2))
                                    : 0.0;
            if (beta > 1e-6) {
                yU = lu;
                yV = lv;
                for (const int li : movable) {
                    const std::size_t i = static_cast<std::size_t>(li);
                    yU[i] = lu[i] + beta * (lu[i] - prevU[i]);
                    yV[i] = lv[i] + beta * (lv[i] - prevV[i]);
                }
                if (hasEdgeCons) {
                    projectEdgeConstraintsOn(yU, yV);
                }
                int yFlips = 0;
                evalAndAccumulate(yU, yV, nextAccU, nextAccV, yFlips);
                candU = yU;
                candV = yV;
                bool finiteOk = true;
                for (const int li : movable) {
                    const std::size_t i = static_cast<std::size_t>(li);
                    const double nu = yU[i] + (nextAccU[i] * invW[i] - yU[i]) * baseStep;
                    const double nv = yV[i] + (nextAccV[i] * invW[i] - yV[i]) * baseStep;
                    if (!std::isfinite(nu) || !std::isfinite(nv)) {
                        finiteOk = false;
                        break;
                    }
                    candU[i] = nu;
                    candV[i] = nv;
                }
                if (finiteOk) {
                    if (hasEdgeCons) {
                        projectEdgeConstraintsOn(candU, candV);
                    }
                    candEnergy = evalAndAccumulate(candU, candV, nextAccU, nextAccV, candFlips);
                    if (std::isfinite(candEnergy) && candFlips <= curFlips &&
                        candEnergy <= curEnergy * (1.0 + 1e-6)) {
                        accepted = true;
                    }
                }
                if (!accepted) {
                    // 动量过冲或出现翻转风险：清空动量并回退到安全阻尼步。
                    momK = 0;
                }
            }

            // 2) 安全 Local-Global 步（若新增翻转则折半步长回退，最多 3 次）。
            if (!accepted) {
                double step = baseStep;
                for (int bt = 0; bt < 4; ++bt) {
                    candU = lu;
                    candV = lv;
                    bool finiteOk = true;
                    for (const int li : movable) {
                        const std::size_t i = static_cast<std::size_t>(li);
                        const double nu = lu[i] + (accU[i] * invW[i] - lu[i]) * step;
                        const double nv = lv[i] + (accV[i] * invW[i] - lv[i]) * step;
                        if (!std::isfinite(nu) || !std::isfinite(nv)) {
                            finiteOk = false;
                            break;
                        }
                        candU[i] = nu;
                        candV[i] = nv;
                    }
                    if (finiteOk) {
                        if (hasEdgeCons) {
                            projectEdgeConstraintsOn(candU, candV);
                        }
                        candEnergy = evalAndAccumulate(candU, candV, nextAccU, nextAccV, candFlips);
                        if (std::isfinite(candEnergy) && candFlips <= curFlips) {
                            accepted = true;
                            break;
                        }
                    }
                    step *= 0.5;
                }
                if (!accepted) {
                    break;
                }
            }

            double maxD2 = 0.0;
            for (const int li : movable) {
                const std::size_t i = static_cast<std::size_t>(li);
                const double du = candU[i] - lu[i];
                const double dv = candV[i] - lv[i];
                const double d2 = du * du + dv * dv;
                if (d2 > maxD2) {
                    maxD2 = d2;
                }
            }

            prevU.swap(lu);
            prevV.swap(lv);
            lu.swap(candU);
            lv.swap(candV);
            accU.swap(nextAccU);
            accV.swap(nextAccV);

            const double relDisp = std::sqrt(maxD2) / charScale;
            const double relEnergyDrop = (curEnergy > 1e-12) ? std::fabs(curEnergy - candEnergy) / curEnergy : 0.0;
            curEnergy = candEnergy;
            curFlips = candFlips;
            ++momK;

            // 自适应早停：最大顶点位移足够小，或位移与能量变化率连续两步极小即提前结束。
            if (maxD2 < 1e-12 || relDisp < 5e-5) {
                break;
            }
            if (relDisp < 2e-4 && relEnergyDrop < 2e-4) {
                ++stableSteps;
                if (stableSteps >= 2) {
                    break;
                }
            } else {
                stableSteps = 0;
            }
        }
        if (hasEdgeCons) {
            projectEdgeConstraintsOn(lu, lv);
        }

        // 防塌缩保护：整岛全选且原面积有效时，先验算新面积，若塌缩则保留原坐标。
        if (fullIsland && origArea > 1e-10) {
            double checkArea = 0.0;
            for (const std::uint32_t f : faces) {
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCornerRange(mesh, f, first, deg) || deg < 3) {
                    continue;
                }
                double sa = 0.0;
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t la = localOf[mesh.corners[first + k].uv];
                    const std::uint32_t lb = localOf[mesh.corners[first + (k + 1) % deg].uv];
                    sa += lu[la] * lv[lb] - lu[lb] * lv[la];
                }
                checkArea += 0.5 * std::fabs(sa);
            }
            if (!std::isfinite(checkArea) || checkArea <= 1e-10) {
                resetLocal();
                continue;
            }
        }

        for (const int li : movable) {
            const std::size_t i = static_cast<std::size_t>(li);
            const std::uint32_t uv = uvIds[i];
            mesh.uvs[uv] = Vec2{static_cast<float>(lu[i]), static_cast<float>(lv[i])};
        }

        // 整岛全选且无钉住时守恒原始 UV 面积与包围盒中心。
        if (fullIsland && origArea > 1e-10 && !anyPinned) {
            double newArea = 0.0;
            for (const std::uint32_t f : faces) {
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCornerRange(mesh, f, first, deg) || deg < 3) {
                    continue;
                }
                double sa = 0.0;
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const Vec2& p = mesh.uvs[mesh.corners[first + k].uv];
                    const Vec2& q = mesh.uvs[mesh.corners[first + (k + 1) % deg].uv];
                    sa += static_cast<double>(p.u) * q.v - static_cast<double>(q.u) * p.v;
                }
                newArea += 0.5 * std::fabs(sa);
            }
            if (newArea > 1e-10) {
                const double sFix = std::sqrt(origArea / newArea);
                double curMinU = 1e30;
                double curMaxU = -1e30;
                double curMinV = 1e30;
                double curMaxV = -1e30;
                for (const std::uint32_t uv : uvIds) {
                    curMinU = std::min(curMinU, static_cast<double>(mesh.uvs[uv].u));
                    curMaxU = std::max(curMaxU, static_cast<double>(mesh.uvs[uv].u));
                    curMinV = std::min(curMinV, static_cast<double>(mesh.uvs[uv].v));
                    curMaxV = std::max(curMaxV, static_cast<double>(mesh.uvs[uv].v));
                }
                const double curCu = 0.5 * (curMinU + curMaxU);
                const double curCv = 0.5 * (curMinV + curMaxV);
                for (const std::uint32_t uv : uvIds) {
                    mesh.uvs[uv].u = static_cast<float>(origCu + (static_cast<double>(mesh.uvs[uv].u) - curCu) * sFix);
                    mesh.uvs[uv].v = static_cast<float>(origCv + (static_cast<double>(mesh.uvs[uv].v) - curCv) * sFix);
                }
            }
        }
        ++res.charts;
        res.processedFaces += faces.size();
        resetLocal();
    }

    res.ok = res.charts > 0;
    if (!res.ok && res.error.empty()) {
        res.error = lastError.empty() ? std::string("没有可优化的 UV 孤岛") : lastError;
    }
    return res;
}

} // namespace muv
