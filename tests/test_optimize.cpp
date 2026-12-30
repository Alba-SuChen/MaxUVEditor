// Optimize / relax tests: Local-Global ARAP optimizer (all-vertex / partial / pinned / closed / mirrored).
#include "muv/ProceduralMesh.h"
#include "muv/Seams.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"
#include "muv/UvOps.h"
#include "EdgeConstraintOps.h"
#include "WindowSizePolicy.h"

#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

using namespace muv;

std::uint32_t findUvNear(const Mesh& m, float u, float v, float eps = 1e-4f)
{
    for (std::uint32_t i = 0; i < m.uvs.size(); ++i) {
        if (std::fabs(m.uvs[i].u - u) < eps && std::fabs(m.uvs[i].v - v) < eps) {
            return i;
        }
    }
    return kInvalidIndex;
}

double meshUvArea(const Mesh& m)
{
    double total = 0.0;
    for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
        const Face& face = m.faces[f];
        double sa = 0.0;
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Vec2& a = m.uvs[m.corners[face.firstCorner + k].uv];
            const Vec2& b = m.uvs[m.corners[face.firstCorner + (k + 1) % face.cornerCount].uv];
            sa += static_cast<double>(a.u) * b.v - static_cast<double>(b.u) * a.v;
        }
        total += 0.5 * std::fabs(sa);
    }
    return total;
}

struct Bounds {
    float minU = 1e30f;
    float maxU = -1e30f;
    float minV = 1e30f;
    float maxV = -1e30f;
};

Bounds uvBounds(const Mesh& m)
{
    Bounds b;
    for (const Vec2& p : m.uvs) {
        b.minU = std::min(b.minU, p.u);
        b.maxU = std::max(b.maxU, p.u);
        b.minV = std::min(b.minV, p.v);
        b.maxV = std::max(b.maxV, p.v);
    }
    return b;
}

void testOptimizeGrid()
{
    muftest::beginSection("Optimize.Relax: distorted grid restores 3D proportions");

    Mesh base = procedural::makeGrid(4, 4);
    UvTopology baseTopo;
    baseTopo.build(base);
    const double origArea = meshUvArea(base);
    const std::uint32_t movedUv = findUvNear(base, 0.25f, 0.25f);
    TEST_CHECK(movedUv != kInvalidIndex);

    Mesh m = base;
    m.uvs[movedUv].u += 0.10f;
    m.uvs[movedUv].v += 0.08f;
    const double beforeErr = [&]() {
        double e = 0.0;
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            e += std::fabs(m.uvs[i].u - base.uvs[i].u) + std::fabs(m.uvs[i].v - base.uvs[i].v);
        }
        return e;
    }();
    UvTopology topo;
    topo.build(m);
    const UnwrapResult r = optimizeRelaxUv(m, topo, {}, 25, 0.45f, nullptr);
    TEST_CHECK(r.ok);
    TEST_CHECK(r.charts == 1);
    double afterErr = 0.0;
    for (std::size_t i = 0; i < m.uvs.size(); ++i) {
        afterErr += std::fabs(m.uvs[i].u - base.uvs[i].u) + std::fabs(m.uvs[i].v - base.uvs[i].v);
    }
    TEST_CHECK(afterErr < beforeErr * 0.9);
    // The displaced vertex itself returns close to its 3D-proportional grid position.
    TEST_CHECK(std::fabs(m.uvs[movedUv].u - base.uvs[movedUv].u) < 0.02f);
    TEST_CHECK(std::fabs(m.uvs[movedUv].v - base.uvs[movedUv].v) < 0.02f);
    const double area = meshUvArea(m);
    TEST_CHECK(std::fabs(area - origArea) < origArea * 0.02);
    const Bounds b = uvBounds(m);
    TEST_CHECK(std::fabs(0.5f * (b.minU + b.maxU) - 0.5f) < 0.02f);
    TEST_CHECK(std::fabs(0.5f * (b.minV + b.maxV) - 0.5f) < 0.02f);
    bool finite = true;
    for (const Vec2& p : m.uvs) {
        if (!std::isfinite(p.u) || !std::isfinite(p.v)) finite = false;
    }
    TEST_CHECK(finite);
}

void testOptimizePartialAndPins()
{
    muftest::beginSection("Optimize.Relax: partial selection anchors, pins stay fixed");

    Mesh base = procedural::makeGrid(4, 4);
    UvTopology baseTopo;
    baseTopo.build(base);
    const std::uint32_t movedUv = findUvNear(base, 0.25f, 0.25f);
    TEST_CHECK(movedUv != kInvalidIndex);

    // Face containing the displaced vertex (used as partial selection).
    std::uint32_t targetFace = kInvalidIndex;
    for (std::uint32_t f = 0; f < base.faces.size(); ++f) {
        const Face& face = base.faces[f];
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            if (base.corners[face.firstCorner + k].uv == movedUv) {
                targetFace = f;
            }
        }
        if (targetFace != kInvalidIndex) {
            break;
        }
    }
    TEST_CHECK(targetFace != kInvalidIndex);

    Mesh m = base;
    m.uvs[movedUv].u += 0.12f;
    m.uvs[movedUv].v += 0.06f;
    UvTopology topo;
    topo.build(m);
    const std::vector<Vec2> before = m.uvs;
    const UnwrapResult r = optimizeRelaxUv(m, topo, {targetFace}, 20, 0.45f, nullptr);
    TEST_CHECK(r.ok);
    // Reference only relaxes UVs referenced by the selected face.
    const Face& face = m.faces[targetFace];
    std::vector<std::uint32_t> faceUvs;
    for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
        faceUvs.push_back(m.corners[face.firstCorner + k].uv);
    }
    bool anchoredOk = true;
    for (std::uint32_t i = 0; i < m.uvs.size(); ++i) {
        if (std::find(faceUvs.begin(), faceUvs.end(), i) == faceUvs.end()) {
            if (m.uvs[i].u != before[i].u || m.uvs[i].v != before[i].v) {
                anchoredOk = false;
            }
        }
    }
    TEST_CHECK(anchoredOk);
    TEST_CHECK(m.uvs[movedUv].u != before[movedUv].u || m.uvs[movedUv].v != before[movedUv].v);

    // Pinned vertex stays fixed during a full-island optimize.
    Mesh pinnedMesh = base;
    pinnedMesh.uvs[movedUv].u += 0.10f;
    UvTopology pinnedTopo;
    pinnedTopo.build(pinnedMesh);
    std::vector<std::uint8_t> pins(pinnedMesh.uvs.size(), 0);
    pins[movedUv] = 1;
    const Vec2 pinnedBefore = pinnedMesh.uvs[movedUv];
    const UnwrapResult rp = optimizeRelaxUv(pinnedMesh, pinnedTopo, {}, 20, 0.45f, &pins);
    TEST_CHECK(rp.ok);
    TEST_CHECK(pinnedMesh.uvs[movedUv].u == pinnedBefore.u && pinnedMesh.uvs[movedUv].v == pinnedBefore.v);

    // Explicit target UV set (vertex / edge mode selection): only the listed UV moves.
    Mesh uvMesh = base;
    uvMesh.uvs[movedUv].u += 0.10f;
    uvMesh.uvs[movedUv].v += 0.08f;
    UvTopology uvTopo;
    uvTopo.build(uvMesh);
    const std::vector<Vec2> uvBefore = uvMesh.uvs;
    const std::vector<std::uint32_t> targets = {movedUv};
    const UnwrapResult ru = optimizeRelaxUv(uvMesh, uvTopo, {}, 20, 0.45f, nullptr, &targets);
    TEST_CHECK(ru.ok);
    bool onlyTargetMoved = true;
    for (std::uint32_t i = 0; i < uvMesh.uvs.size(); ++i) {
        if (i == movedUv) {
            continue;
        }
        if (uvMesh.uvs[i].u != uvBefore[i].u || uvMesh.uvs[i].v != uvBefore[i].v) {
            onlyTargetMoved = false;
        }
    }
    TEST_CHECK(onlyTargetMoved);
    TEST_CHECK(std::fabs(uvMesh.uvs[movedUv].u - base.uvs[movedUv].u) < 0.03f);
    TEST_CHECK(std::fabs(uvMesh.uvs[movedUv].v - base.uvs[movedUv].v) < 0.03f);
}

void testOptimizeSingleQuadAndClosed()
{
    muftest::beginSection("Optimize.Relax: single quad, closed island, mirrored UV");

    // Single quad: 3D unit square mapped to a 2:1 UV rectangle. Optimize should relax it to a
    // 3D-proportional square (preserving the original UV area = 2 and bbox center).
    {
        Mesh q;
        q.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                     {Vec2{0, 0}, Vec2{2, 0}, Vec2{2, 1}, Vec2{0, 1}});
        UvTopology t;
        t.build(q);
        const double areaBefore = meshUvArea(q);
        const UnwrapResult r = optimizeRelaxUv(q, t, {}, 40, 0.5f, nullptr);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);
        const Bounds b = uvBounds(q);
        const float w = b.maxU - b.minU;
        const float h = b.maxV - b.minV;
        TEST_CHECK(w > 0.0f && h > 0.0f);
        TEST_CHECK(std::fabs(w - h) < 0.03f * std::max(w, h));
        TEST_CHECK(std::fabs(meshUvArea(q) - areaBefore) < areaBefore * 0.02);
        TEST_CHECK(std::fabs(0.5f * (b.minU + b.maxU) - 1.0f) < 0.03f);
        TEST_CHECK(std::fabs(0.5f * (b.minV + b.maxV) - 0.5f) < 0.03f);
    }

    // Closed UV island (continuous cube projection): no boundary loop, older relaxUv failed here.
    {
        Mesh c = procedural::makeClosedCube();
        UvTopology t;
        t.build(c);
        const UnwrapResult r = optimizeRelaxUv(c, t, {}, 10, 0.45f, nullptr);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts >= 1);
        bool finite = true;
        for (const Vec2& p : c.uvs) {
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) finite = false;
        }
        TEST_CHECK(finite);
    }

    // Mirrored UV grid: optimizer uses UV-winding-aware templates and still removes distortion.
    {
        Mesh base = procedural::makeGrid(4, 4);
        for (Vec2& p : base.uvs) {
            p.u = 1.0f - p.u;
        }
        const std::uint32_t idx = findUvNear(base, 0.75f, 0.25f);
        TEST_CHECK(idx != kInvalidIndex);
        Mesh m = base;
        m.uvs[idx].u -= 0.10f;
        m.uvs[idx].v += 0.08f;
        const double before = std::fabs(m.uvs[idx].u - base.uvs[idx].u) + std::fabs(m.uvs[idx].v - base.uvs[idx].v);
        UvTopology t;
        t.build(m);
        const UnwrapResult r = optimizeRelaxUv(m, t, {}, 25, 0.45f, nullptr);
        TEST_CHECK(r.ok);
        const double after = std::fabs(m.uvs[idx].u - base.uvs[idx].u) + std::fabs(m.uvs[idx].v - base.uvs[idx].v);
        TEST_CHECK(after < before * 0.4);
        const Bounds b = uvBounds(m);
        TEST_CHECK(std::fabs(0.5f * (b.minU + b.maxU) - 0.5f) < 0.03f);
        TEST_CHECK(std::fabs(0.5f * (b.minV + b.maxV) - 0.5f) < 0.03f);
    }

    // Robustness: empty / invalid input fails gracefully.
    {
        Mesh empty;
        UvTopology t;
        const UnwrapResult r = optimizeRelaxUv(empty, t, {}, 10, 0.45f, nullptr);
        TEST_CHECK(!r.ok);
        TEST_CHECK(!r.error.empty());
    }
}

static void testEdgeConstraintsInUnfoldAndOptimize()
{
    muftest::beginSection("edge constraints (RizomUV H/V) in unfold & optimize");

    // 1) Optimize 尊重水平 (H) 与垂直 (V) 边约束
    {
        Mesh m = procedural::makeGrid(2, 2);
        // 故意旋转并畸变网格 UV 约 35°
        const double ang = 0.61;
        const double ca = std::cos(ang);
        const double sa = std::sin(ang);
        for (Vec2& uv : m.uvs) {
            const double du = static_cast<double>(uv.u) - 0.5;
            const double dv = static_cast<double>(uv.v) - 0.5;
            uv.u = static_cast<float>(0.5 + du * ca - dv * sa);
            uv.v = static_cast<float>(0.5 + du * sa + dv * ca);
        }
        // 在 2x2 网格（3x3=9 顶点）上：底边 0-1-2 水平约束 (H)，左边 0-3-6 垂直约束 (V)
        std::vector<EdgeConstraint> cons = {
            EdgeConstraint{0, 1, EdgeConstraintAxis::Horizontal},
            EdgeConstraint{1, 2, EdgeConstraintAxis::Horizontal},
            EdgeConstraint{0, 3, EdgeConstraintAxis::Vertical},
            EdgeConstraint{3, 6, EdgeConstraintAxis::Vertical},
        };
        UvTopology topo;
        topo.build(m);
        const UnwrapResult r = optimizeRelaxUv(m, topo, {}, 25, 0.5f, nullptr, nullptr, &cons);
        TEST_CHECK(r.ok);
        TEST_CHECK(std::fabs(m.uvs[0].v - m.uvs[1].v) < 1e-4f);
        TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[2].v) < 1e-4f);
        TEST_CHECK(std::fabs(m.uvs[0].u - m.uvs[3].u) < 1e-4f);
        TEST_CHECK(std::fabs(m.uvs[3].u - m.uvs[6].u) < 1e-4f);
    }

    // 2) Unfold (LSCM / ARAP) 尊重水平 (H) 与垂直 (V) 边约束，避免展开后重新歪斜
    {
        Mesh m = procedural::makeGrid(2, 2);
        // 把 3D 网格在 XY 平面整体旋转 30°，确保未约束时展开角度倾斜
        const double ang3d = 0.52;
        const double ca = std::cos(ang3d);
        const double sa = std::sin(ang3d);
        for (Vec3& p : m.positions) {
            const double x = p.x;
            const double y = p.y;
            p.x = static_cast<float>(x * ca - y * sa);
            p.y = static_cast<float>(x * sa + y * ca);
        }
        UvTopology topo;
        topo.build(m);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::ARAP;
        opt.iterations = 25;
        opt.packCharts = false;
        opt.autoOrientCharts = true;
        opt.edgeConstraints = {
            EdgeConstraint{0, 1, EdgeConstraintAxis::Horizontal},
            EdgeConstraint{1, 2, EdgeConstraintAxis::Horizontal},
            EdgeConstraint{0, 3, EdgeConstraintAxis::Vertical},
            EdgeConstraint{3, 6, EdgeConstraintAxis::Vertical},
        };
        const UnwrapResult r = unwrapUv(m, topo, nullptr, {}, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);

        // 通过 3D 顶点索引回查展开后的 UV 坐标，验证 H 边 dv≈0、V 边 du≈0
        auto uvOf3d = [&](std::uint32_t v3d) -> Vec2 {
            for (const Corner& c : m.corners) {
                if (c.vertex == v3d && c.uv < m.uvs.size()) {
                    return m.uvs[c.uv];
                }
            }
            return Vec2{0.0f, 0.0f};
        };
        const Vec2 uv0 = uvOf3d(0);
        const Vec2 uv1 = uvOf3d(1);
        const Vec2 uv2 = uvOf3d(2);
        const Vec2 uv3 = uvOf3d(3);
        const Vec2 uv6 = uvOf3d(6);
        TEST_CHECK(std::fabs(uv0.v - uv1.v) < 1e-4f);
        TEST_CHECK(std::fabs(uv1.v - uv2.v) < 1e-4f);
        TEST_CHECK(std::fabs(uv0.u - uv3.u) < 1e-4f);
        TEST_CHECK(std::fabs(uv3.u - uv6.u) < 1e-4f);
        // 确认非退化（边长 > 0）
        TEST_CHECK(std::fabs(uv2.u - uv0.u) > 0.1f);
        TEST_CHECK(std::fabs(uv6.v - uv0.v) > 0.1f);
    }
}

static void testEdgeConstraintsLocalSelectionOnly()
{
    muftest::beginSection("edge constraints apply & clear only on selected UV edge (no 3D seam propagation)");

    // 构造共享 3D 接缝边 (v1, v2) 的两个四边形 UV 壳：
    // 壳 A: 3D 顶点 (0, 1, 2, 3) -> UV (0, 1, 2, 3)
    // 壳 B: 3D 顶点 (1, 4, 5, 2) -> UV (4, 5, 6, 7)，其中 3D 接缝边 (v1, v2) 在壳 B 对应 UV 边 (4, 7)
    Mesh m;
    m.positions = {
        {0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
        {2.0f, 0.0f, 0.0f}, {2.0f, 1.0f, 0.0f},
    };
    m.uvs = {
        {0.0f, 0.0f}, {0.4f, 0.0f}, {0.4f, 0.4f}, {0.0f, 0.4f},
        {0.6f, 0.0f}, {1.0f, 0.0f}, {1.0f, 0.4f}, {0.6f, 0.4f},
    };
    m.corners = {
        {0, 0}, {1, 1}, {2, 2}, {3, 3},
        {1, 4}, {4, 5}, {5, 6}, {2, 7},
    };
    m.faces = {
        Face{0, 4, 0},
        Face{4, 4, 0},
    };

    UvTopology topo;
    topo.build(m);

    auto findUvEdge = [&](std::uint32_t a, std::uint32_t b) -> std::uint32_t {
        const std::uint32_t lo = a < b ? a : b;
        const std::uint32_t hi = a < b ? b : a;
        for (std::size_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& edge = topo.edge(static_cast<std::uint32_t>(e));
            if (edge.a == lo && edge.b == hi) {
                return static_cast<std::uint32_t>(e);
            }
        }
        return UINT32_MAX;
    };

    const std::uint32_t edgeA = findUvEdge(1, 2);
    const std::uint32_t edgeB = findUvEdge(4, 7);
    TEST_CHECK(edgeA != UINT32_MAX);
    TEST_CHECK(edgeB != UINT32_MAX);
    TEST_CHECK(edgeA != edgeB);

    const std::uint64_t keyA = muvui::makeEdgeConstraintKey(1, 2);
    const std::uint64_t keyB = muvui::makeEdgeConstraintKey(4, 7);

    std::unordered_map<std::uint64_t, EdgeConstraintAxis> constraints;
    Selection sel;
    resetSelection(m, topo, sel);
    sel.mode = SelMode::Edge;
    sel.edges[edgeA] = 1;

    // 1) 仅选中壳 A 的接缝边施加水平约束 -> 仅 keyA 受约束，3D 对侧边 keyB 保持未约束
    const int addedA = muvui::applySelectedEdgeConstraint(
        m, topo, sel, EdgeConstraintAxis::Horizontal, constraints);
    TEST_CHECK(addedA == 1);
    TEST_CHECK(constraints.size() == 1);
    TEST_CHECK(constraints[keyA] == EdgeConstraintAxis::Horizontal);
    TEST_CHECK(constraints.find(keyB) == constraints.end());

    // 2) 对侧边 keyB 单独施加垂直约束后，仅选中 keyA 清除约束 -> 仅清除 keyA，keyB 保持不变
    std::fill(sel.edges.begin(), sel.edges.end(), 0);
    sel.edges[edgeB] = 1;
    const int addedB = muvui::applySelectedEdgeConstraint(
        m, topo, sel, EdgeConstraintAxis::Vertical, constraints);
    TEST_CHECK(addedB == 1);
    TEST_CHECK(constraints.size() == 2);

    std::fill(sel.edges.begin(), sel.edges.end(), 0);
    sel.edges[edgeA] = 1;
    bool clearedAll = false;
    const int removedA = muvui::clearSelectedEdgeConstraints(
        m, topo, sel, constraints, &clearedAll);
    TEST_CHECK(removedA == 1);
    TEST_CHECK(!clearedAll);
    TEST_CHECK(constraints.find(keyA) == constraints.end());
    TEST_CHECK(constraints.size() == 1);
    TEST_CHECK(constraints[keyB] == EdgeConstraintAxis::Vertical);

    // 3) Vertex 模式下仅选中 (1, 2) 端点施加垂直约束 -> 仅约束 keyA，keyB 保持原约束
    sel.mode = SelMode::Vertex;
    std::fill(sel.verts.begin(), sel.verts.end(), 0);
    sel.verts[1] = 1;
    sel.verts[2] = 1;
    const int addedVertA = muvui::applySelectedEdgeConstraint(
        m, topo, sel, EdgeConstraintAxis::Vertical, constraints);
    TEST_CHECK(addedVertA == 1);
    TEST_CHECK(constraints[keyA] == EdgeConstraintAxis::Vertical);
    TEST_CHECK(constraints[keyB] == EdgeConstraintAxis::Vertical);
}

void testWindowSizePolicy()
{
    constexpr double kExpectedAspect = 1104.0 / 780.0;

    // 1) 旧版 prefs（version=0 / version=1）即使存在旧尺寸，也必须重置为默认 1.415:1（1104x780）
    const auto r0 = muvui::resolveWindowSize(0, 960, 760, 1920, 1040, 40);
    TEST_CHECK(!r0.usedSavedSize);
    TEST_CHECK(!r0.clampedToScreen);
    TEST_CHECK(r0.width == 1104);
    TEST_CHECK(r0.height == 780);

    const auto r1 = muvui::resolveWindowSize(1, 1387, 780, 1920, 1040, 40);
    TEST_CHECK(!r1.usedSavedSize);
    TEST_CHECK(!r1.clampedToScreen);
    TEST_CHECK(r1.width == 1104);
    TEST_CHECK(r1.height == 780);

    // 2) 小屏幕（1366x728）等比钳制并严格维持 1104:780
    const auto r2 = muvui::resolveWindowSize(0, 0, 0, 1366, 728, 40);
    TEST_CHECK(!r2.usedSavedSize);
    TEST_CHECK(r2.clampedToScreen);
    TEST_CHECK(r2.width <= 1326 && r2.height <= 688);
    TEST_CHECK(std::fabs(static_cast<double>(r2.width) / r2.height - kExpectedAspect) < 0.01);

    // 3) 窄高屏（1024x984）按宽度上限等比钳制
    const auto r3 = muvui::resolveWindowSize(0, 0, 0, 1024, 984, 40);
    TEST_CHECK(!r3.usedSavedSize);
    TEST_CHECK(r3.clampedToScreen);
    TEST_CHECK(r3.width <= 984 && r3.height <= 944);
    TEST_CHECK(std::fabs(static_cast<double>(r3.width) / r3.height - kExpectedAspect) < 0.01);

    // 4) 升级后版本（version=2）用户手动缩放尺寸应被正常记忆并在换小屏时钳制
    const auto r4 = muvui::resolveWindowSize(muvui::kWindowSizeVersion, 1500, 850, 1920, 1040, 40);
    TEST_CHECK(r4.usedSavedSize);
    TEST_CHECK(!r4.clampedToScreen);
    TEST_CHECK(r4.width == 1500 && r4.height == 850);

    const auto r5 = muvui::resolveWindowSize(muvui::kWindowSizeVersion, 1500, 850, 1366, 728, 40);
    TEST_CHECK(r5.usedSavedSize);
    TEST_CHECK(r5.clampedToScreen);
    TEST_CHECK(r5.width == 1326 && r5.height == 688);
}

void testMoveSewThenUnfoldNoFalseSeam()
{
    muftest::beginSection("MoveSew -> Unfold: reversed shells & multi-edge stay welded (no false seam)");

    // 辅助：查找指定面上对应 3D 边 (v0, v1) 的两个角 UV 索引
    auto findFaceUvFor3dEdge = [](const Mesh& m, std::uint32_t face, std::uint32_t v0, std::uint32_t v1,
                                  std::uint32_t& outUv0, std::uint32_t& outUv1) -> bool {
        outUv0 = kInvalidIndex;
        outUv1 = kInvalidIndex;
        const Face& f = m.faces[face];
        for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
            const Corner& c = m.corners[f.firstCorner + k];
            if (c.vertex == v0) outUv0 = c.uv;
            if (c.vertex == v1) outUv1 = c.uv;
        }
        return outUv0 != kInvalidIndex && outUv1 != kInvalidIndex;
    };

    // 1) 单条共享 3D 边：两壳 180° 反向摆放，经 moveAndStitchSelectedEdges (move_sew) 后执行 unfold 不裂开
    {
        Mesh m = procedural::makeGrid(2, 1); // 2 个四边形共享中缝 3D 边
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);

        // 找到中缝 3D 边（恰被 2 个面共享）
        std::uint32_t shared3d = kInvalidIndex;
        for (std::uint32_t e = 0; e < seams.surface().edgeCount(); ++e) {
            if (seams.surface().edge(e).faces.size() == 2) {
                shared3d = e;
                break;
            }
        }
        TEST_CHECK(shared3d != kInvalidIndex);
        const std::uint32_t v0 = seams.surface().edge(shared3d).a;
        const std::uint32_t v1 = seams.surface().edge(shared3d).b;
        const std::uint32_t faceA = seams.surface().edge(shared3d).faces[0];
        const std::uint32_t faceB = seams.surface().edge(shared3d).faces[1];

        std::uint32_t initUv0 = kInvalidIndex, initUv1 = kInvalidIndex;
        TEST_CHECK(findFaceUvFor3dEdge(m, faceA, v0, v1, initUv0, initUv1));
        const std::uint32_t initUvEdge = topo.findEdge(initUv0, initUv1);
        TEST_CHECK(initUvEdge != kInvalidIndex);
        const SplitResult sr = splitAlongUvEdges(m, topo, {initUvEdge}, &seams);
        TEST_CHECK(sr.ok);
        TEST_CHECK(topo.islandCount() == 2);
        TEST_CHECK(seams.seamCount() == 1);
        TEST_CHECK(seams.isSeam(shared3d));

        // 将 faceB 所在孤岛绕自身中心旋转 180° 并平移到右侧，制造反向摆放（旧逻辑会按最小旋转角 0° 交叉错焊）
        const std::vector<std::uint32_t> bFaces = topo.islandFaces(faceB);
        std::vector<std::uint8_t> inB(m.uvs.size(), 0);
        double cx = 0.0, cy = 0.0;
        int cnt = 0;
        for (const std::uint32_t f : bFaces) {
            const Face& fc = m.faces[f];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = m.corners[fc.firstCorner + k].uv;
                if (!inB[uv]) {
                    inB[uv] = 1;
                    cx += m.uvs[uv].u;
                    cy += m.uvs[uv].v;
                    ++cnt;
                }
            }
        }
        cx /= std::max(1, cnt);
        cy /= std::max(1, cnt);
        for (std::size_t u = 0; u < m.uvs.size(); ++u) {
            if (inB[u]) {
                // 旋转 180° 并平移 (+2.5, 0)
                m.uvs[u].u = static_cast<float>(cx - (m.uvs[u].u - cx) + 2.5);
                m.uvs[u].v = static_cast<float>(cy - (m.uvs[u].v - cy));
            }
        }

        std::uint32_t aUv0 = kInvalidIndex, aUv1 = kInvalidIndex;
        TEST_CHECK(findFaceUvFor3dEdge(m, faceA, v0, v1, aUv0, aUv1));
        const std::uint32_t edgeA = topo.findEdge(aUv0, aUv1);
        TEST_CHECK(edgeA != kInvalidIndex);

        const StitchResult st = moveAndStitchSelectedEdges(m, topo, {edgeA}, &seams);
        TEST_CHECK(st.ok);
        TEST_CHECK(topo.islandCount() == 1);
        TEST_CHECK(seams.seamCount() == 0);
        TEST_CHECK(!seams.isSeam(shared3d));

        // 校验共享 3D 边两侧 corner.uv 严格按 3D 顶点一致焊合
        std::uint32_t fAUv0 = kInvalidIndex, fAUv1 = kInvalidIndex;
        std::uint32_t fBUv0 = kInvalidIndex, fBUv1 = kInvalidIndex;
        TEST_CHECK(findFaceUvFor3dEdge(m, faceA, v0, v1, fAUv0, fAUv1));
        TEST_CHECK(findFaceUvFor3dEdge(m, faceB, v0, v1, fBUv0, fBUv1));
        TEST_CHECK(fAUv0 == fBUv0);
        TEST_CHECK(fAUv1 == fBUv1);

        // 紧接着执行自动展开（SLIM），不得重新裂开
        UnwrapOptions opt;
        opt.method = UnwrapMethod::SLIM;
        opt.iterations = 20;
        opt.packCharts = false;
        const UnwrapResult ur = unwrapUv(m, topo, &seams, {}, opt);
        TEST_CHECK(ur.ok);
        TEST_CHECK(ur.charts == 1);
        TEST_CHECK(topo.islandCount() == 1);
        seams.syncAllFromUv(m);
        TEST_CHECK(seams.seamCount() == 0);
        TEST_CHECK(!seams.isSeam(shared3d));
    }

    // 2) 多边 move_sew：4x2 网格沿中线切开为两壳（2 条共享 3D 边），右壳 180° 反向摆放，选中双边 move_sew → unfold
    {
        Mesh m = procedural::makeGrid(4, 2);
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);

        std::vector<std::uint32_t> mid3dEdges;
        std::vector<std::uint32_t> cutUvEdges;
        double xMin = 1e30, xMax = -1e30;
        for (const Vec3& p : m.positions) {
            xMin = std::min(xMin, static_cast<double>(p.x));
            xMax = std::max(xMax, static_cast<double>(p.x));
        }
        const double xMid = 0.5 * (xMin + xMax);
        for (std::uint32_t e = 0; e < seams.surface().edgeCount(); ++e) {
            const MeshEdge& me = seams.surface().edge(e);
            if (me.faces.size() != 2) {
                continue;
            }
            const Vec3& pa = m.positions[me.a];
            const Vec3& pb = m.positions[me.b];
            if (std::fabs(pa.x - xMid) < 1e-4 && std::fabs(pb.x - xMid) < 1e-4) {
                mid3dEdges.push_back(e);
                std::uint32_t u0 = kInvalidIndex, u1 = kInvalidIndex;
                if (findFaceUvFor3dEdge(m, me.faces[0], me.a, me.b, u0, u1)) {
                    const std::uint32_t ue = topo.findEdge(u0, u1);
                    if (ue != kInvalidIndex) {
                        cutUvEdges.push_back(ue);
                    }
                }
            }
        }
        TEST_CHECK(mid3dEdges.size() == 2);
        TEST_CHECK(cutUvEdges.size() == 2);
        const SplitResult sr = splitAlongUvEdges(m, topo, cutUvEdges, &seams);
        TEST_CHECK(sr.ok);
        TEST_CHECK(topo.islandCount() == 2);
        TEST_CHECK(seams.seamCount() == 2);

        // 将孤岛 1 旋转 180° 并平移到远处
        std::vector<std::uint8_t> inIsl1(m.uvs.size(), 0);
        double cx = 0.0, cy = 0.0;
        int cnt = 0;
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            if (topo.faceIsland(f) != 1) {
                continue;
            }
            const Face& fc = m.faces[f];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t uv = m.corners[fc.firstCorner + k].uv;
                if (!inIsl1[uv]) {
                    inIsl1[uv] = 1;
                    cx += m.uvs[uv].u;
                    cy += m.uvs[uv].v;
                    ++cnt;
                }
            }
        }
        cx /= std::max(1, cnt);
        cy /= std::max(1, cnt);
        for (std::size_t u = 0; u < m.uvs.size(); ++u) {
            if (inIsl1[u]) {
                m.uvs[u].u = static_cast<float>(cx - (m.uvs[u].u - cx) + 3.0);
                m.uvs[u].v = static_cast<float>(cy - (m.uvs[u].v - cy) + 0.5);
            }
        }

        // 选中孤岛 0 侧的 2 条接缝 UV 边执行 moveAndStitchSelectedEdges
        std::vector<std::uint32_t> selEdges;
        for (const std::uint32_t e3 : mid3dEdges) {
            const MeshEdge& me = seams.surface().edge(e3);
            for (const std::uint32_t f : me.faces) {
                if (topo.faceIsland(f) == 0) {
                    std::uint32_t u0 = kInvalidIndex, u1 = kInvalidIndex;
                    if (findFaceUvFor3dEdge(m, f, me.a, me.b, u0, u1)) {
                        const std::uint32_t ue = topo.findEdge(u0, u1);
                        if (ue != kInvalidIndex) {
                            selEdges.push_back(ue);
                        }
                    }
                    break;
                }
            }
        }
        TEST_CHECK(selEdges.size() == 2);

        const StitchResult st = moveAndStitchSelectedEdges(m, topo, selEdges, &seams);
        TEST_CHECK(st.ok);
        TEST_CHECK(st.stitchedEdges == 2);
        TEST_CHECK(topo.islandCount() == 1);
        TEST_CHECK(seams.seamCount() == 0);
        for (const std::uint32_t e3 : mid3dEdges) {
            TEST_CHECK(!seams.isSeam(e3));
        }

        // 紧接着 unfold 不得重新裂开
        UnwrapOptions opt;
        opt.method = UnwrapMethod::SLIM;
        opt.iterations = 20;
        opt.packCharts = false;
        const UnwrapResult ur = unwrapUv(m, topo, &seams, {}, opt);
        TEST_CHECK(ur.ok);
        TEST_CHECK(ur.charts == 1);
        TEST_CHECK(topo.islandCount() == 1);
        seams.syncAllFromUv(m);
        TEST_CHECK(seams.seamCount() == 0);
    }
}

void testOptimizeSinglePassConvergence()
{
    muftest::beginSection("Optimize.Relax: single-pass convergence, minimal 2nd-pass delta, no NaN/flips");

    Mesh base = procedural::makeGrid(10, 10);
    Mesh distorted = base;
    // 对 10x10 网格施加明显非均匀畸变（拉伸 + 正弦波扰动，保持正向无翻转）
    for (Vec2& uv : distorted.uvs) {
        const double u = uv.u;
        const double v = uv.v;
        uv.u = static_cast<float>(u * 1.85 + 0.08 * std::sin(3.1415926535 * v) * std::sin(3.1415926535 * u));
        uv.v = static_cast<float>(v * 0.60 + 0.06 * std::sin(3.1415926535 * u) * std::sin(3.1415926535 * v));
    }

    auto countFlippedQuads = [](const Mesh& m) -> int {
        int flips = 0;
        for (const Face& f : m.faces) {
            const Vec2& p0 = m.uvs[m.corners[f.firstCorner].uv];
            for (std::uint32_t k = 1; k + 1 < f.cornerCount; ++k) {
                const Vec2& p1 = m.uvs[m.corners[f.firstCorner + k].uv];
                const Vec2& p2 = m.uvs[m.corners[f.firstCorner + k + 1].uv];
                const double cross = (static_cast<double>(p1.u) - p0.u) * (static_cast<double>(p2.v) - p0.v)
                                     - (static_cast<double>(p2.u) - p0.u) * (static_cast<double>(p1.v) - p0.v);
                if (!std::isfinite(cross) || cross <= 0.0) {
                    ++flips;
                }
            }
        }
        return flips;
    };

    // 用各面边长比与正方形理想形状的偏差衡量畸变（缩放/平移不变）
    auto shapeDistortion = [](const Mesh& m) -> double {
        double err = 0.0;
        int cnt = 0;
        for (const Face& f : m.faces) {
            if (f.cornerCount != 4) continue;
            const Vec2& p0 = m.uvs[m.corners[f.firstCorner].uv];
            const Vec2& p1 = m.uvs[m.corners[f.firstCorner + 1].uv];
            const Vec2& p2 = m.uvs[m.corners[f.firstCorner + 2].uv];
            const Vec2& p3 = m.uvs[m.corners[f.firstCorner + 3].uv];
            const double w = 0.5 * (std::hypot(p1.u - p0.u, p1.v - p0.v) + std::hypot(p2.u - p3.u, p2.v - p3.v));
            const double h = 0.5 * (std::hypot(p3.u - p0.u, p3.v - p0.v) + std::hypot(p2.u - p1.u, p2.v - p1.v));
            if (h > 1e-9 && w > 1e-9) {
                const double ratio = std::max(w / h, h / w);
                err += (ratio - 1.0);
                ++cnt;
            }
        }
        return cnt > 0 ? err / static_cast<double>(cnt) : 0.0;
    };

    const int initFlips = countFlippedQuads(distorted);
    TEST_CHECK(initFlips == 0);
    const double initDist = shapeDistortion(distorted);
    TEST_CHECK(initDist > 1.5);

    // 对比：浅迭代（5 次、0.45 强度）vs 默认单次优化松弛
    Mesh shallow = distorted;
    UvTopology topoShallow;
    topoShallow.build(shallow);
    const UnwrapResult rShallow = optimizeRelaxUv(shallow, topoShallow, {}, 5, 0.45f, nullptr);
    TEST_CHECK(rShallow.ok);
    const double shallowDist = shapeDistortion(shallow);

    Mesh once = distorted;
    UvTopology topoOnce;
    topoOnce.build(once);
    const UnwrapResult rOnce = optimizeRelaxUv(once, topoOnce, {});
    TEST_CHECK(rOnce.ok);
    const double onceDist = shapeDistortion(once);

    // 单次默认松弛应显著优于浅迭代，且将 1.85/0.60 ≈ 3.08:1 畸变大幅收敛至接近 1:1
    TEST_CHECK(onceDist < initDist * 0.05);
    TEST_CHECK(onceDist < shallowDist * 0.2);

    // 无 NaN / 无新增翻转
    bool allFinite = true;
    for (const Vec2& p : once.uvs) {
        if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
            allFinite = false;
        }
    }
    TEST_CHECK(allFinite);
    TEST_CHECK(countFlippedQuads(once) == 0);

    // 连续执行第 2 次：位移变化极小，说明第 1 次已接近最佳收敛状态
    Mesh twice = once;
    UvTopology topoTwice;
    topoTwice.build(twice);
    const UnwrapResult rTwice = optimizeRelaxUv(twice, topoTwice, {});
    TEST_CHECK(rTwice.ok);
    double maxDelta2 = 0.0;
    for (std::size_t i = 0; i < once.uvs.size(); ++i) {
        const double d = std::hypot(static_cast<double>(twice.uvs[i].u) - once.uvs[i].u,
                                    static_cast<double>(twice.uvs[i].v) - once.uvs[i].v);
        if (d > maxDelta2) {
            maxDelta2 = d;
        }
    }
    TEST_CHECK(maxDelta2 < 0.005);
    TEST_CHECK(countFlippedQuads(twice) == 0);
}

void testOptimizeRelaxStrengthLevels()
{
    muftest::beginSection("Optimize relax strength levels (Light / Medium / Strong)");

    const RelaxStrengthParams pLight = relaxParamsForStrength(RelaxStrength::Light);
    const RelaxStrengthParams pMed = relaxParamsForStrength(RelaxStrength::Medium);
    const RelaxStrengthParams pStrong = relaxParamsForStrength(RelaxStrength::Strong);
    TEST_CHECK(pLight.iterations < pMed.iterations && pMed.iterations < pStrong.iterations);
    TEST_CHECK(pLight.strength < pMed.strength && pMed.strength < pStrong.strength);
    TEST_CHECK(relaxStrengthFromInt(-1) == RelaxStrength::Light);
    TEST_CHECK(relaxStrengthFromInt(0) == RelaxStrength::Light);
    TEST_CHECK(relaxStrengthFromInt(1) == RelaxStrength::Medium);
    TEST_CHECK(relaxStrengthFromInt(2) == RelaxStrength::Strong);
    TEST_CHECK(relaxStrengthFromInt(99) == RelaxStrength::Strong);

    Mesh base = procedural::makeGrid(6, 6);
    for (std::size_t i = 0; i < base.uvs.size(); ++i) {
        const double u = base.uvs[i].u;
        const double v = base.uvs[i].v;
        base.uvs[i].u = static_cast<float>(u * 1.9 + 0.14 * std::sin(v * 3.14159265));
        base.uvs[i].v = static_cast<float>(v * 0.55 + 0.09 * std::sin(u * 3.14159265));
    }

    auto countFlipped = [](const Mesh& m) -> int {
        int flips = 0;
        for (const Face& f : m.faces) {
            const Vec2& p0 = m.uvs[m.corners[f.firstCorner].uv];
            for (std::uint32_t k = 1; k + 1 < f.cornerCount; ++k) {
                const Vec2& p1 = m.uvs[m.corners[f.firstCorner + k].uv];
                const Vec2& p2 = m.uvs[m.corners[f.firstCorner + k + 1].uv];
                const double cross = (static_cast<double>(p1.u) - p0.u) * (static_cast<double>(p2.v) - p0.v)
                                     - (static_cast<double>(p2.u) - p0.u) * (static_cast<double>(p1.v) - p0.v);
                if (!std::isfinite(cross) || cross <= 0.0) {
                    ++flips;
                }
            }
        }
        return flips;
    };

    auto measureAspectError = [](const Mesh& m) {
        double sumErr = 0.0;
        int n = 0;
        for (const Face& f : m.faces) {
            if (f.cornerCount < 4) {
                continue;
            }
            const Vec2& a = m.uvs[m.corners[f.firstCorner + 0].uv];
            const Vec2& b = m.uvs[m.corners[f.firstCorner + 1].uv];
            const Vec2& d = m.uvs[m.corners[f.firstCorner + 3].uv];
            const double du = std::hypot(static_cast<double>(b.u) - a.u, static_cast<double>(b.v) - a.v);
            const double dv = std::hypot(static_cast<double>(d.u) - a.u, static_cast<double>(d.v) - a.v);
            if (dv > 1e-9) {
                sumErr += std::fabs(du / dv - 1.0);
                ++n;
            }
        }
        return n > 0 ? sumErr / n : 1e9;
    };

    const double initErr = measureAspectError(base);
    TEST_CHECK(initErr > 1.5);

    Mesh mLight = base;
    Mesh mMed = base;
    Mesh mStrong = base;
    UvTopology tLight, tMed, tStrong;
    tLight.build(mLight);
    tMed.build(mMed);
    tStrong.build(mStrong);

    const UnwrapResult rLight = optimizeRelaxUv(mLight, tLight, {}, pLight.iterations, pLight.strength);
    const UnwrapResult rMed = optimizeRelaxUv(mMed, tMed, {}, pMed.iterations, pMed.strength);
    const UnwrapResult rStrong = optimizeRelaxUv(mStrong, tStrong, {}, pStrong.iterations, pStrong.strength);
    TEST_CHECK(rLight.ok && rMed.ok && rStrong.ok);

    const double errLight = measureAspectError(mLight);
    const double errMed = measureAspectError(mMed);
    const double errStrong = measureAspectError(mStrong);
    TEST_CHECK(errLight < initErr);
    TEST_CHECK(errMed < errLight);
    TEST_CHECK(errStrong <= errMed + 1e-4);
    TEST_CHECK(countFlipped(mLight) == 0);
    TEST_CHECK(countFlipped(mMed) == 0);
    TEST_CHECK(countFlipped(mStrong) == 0);
}

} // namespace

void runOptimizeTests()
{
    testOptimizeGrid();
    testOptimizePartialAndPins();
    testOptimizeSingleQuadAndClosed();
    testEdgeConstraintsInUnfoldAndOptimize();
    testEdgeConstraintsLocalSelectionOnly();
    testWindowSizePolicy();
    testMoveSewThenUnfoldNoFalseSeam();
    testOptimizeSinglePassConvergence();
    testOptimizeRelaxStrengthLevels();
}
