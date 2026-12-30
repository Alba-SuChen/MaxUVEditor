// UvTools batch 3 regression tests: loop / shortest path / group seams /
// small shells / linear align / island align / adjacent snap.
#include "muv/Picking.h"
#include "muv/ProceduralMesh.h"
#include "muv/RenderData.h"
#include "muv/Seams.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"
#include "muv/UvOps.h"
#include "muv/UvPersist.h"
#include "muv/UvTools.h"

#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace {

using namespace muv;

Mesh twoIslands()
{
    Mesh m;
    const Vec3 a[4] = {{0,0,0}, {0.5f,0,0}, {0.5f,0.5f,0}, {0,0.5f,0}};
    const Vec2 ta[4] = {{0,0}, {0.5f,0}, {0.5f,0.5f}, {0,0.5f}};
    const Vec3 b[4] = {{1,1,0}, {1.01f,1,0}, {1.01f,1.01f,0}, {1,1.01f,0}};
    const Vec2 tb[4] = {{0.8f,0.8f}, {0.81f,0.8f}, {0.81f,0.81f}, {0.8f,0.81f}};
    m.addPolygon(std::vector<Vec3>(a, a + 4), std::vector<Vec2>(ta, ta + 4));
    m.addPolygon(std::vector<Vec3>(b, b + 4), std::vector<Vec2>(tb, tb + 4));
    return m;
}

void testSelectionTools()
{
    Mesh m = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(m);
    Selection sel;
    syncSelectionMasks(m, topo, sel);
    sel.mode = SelMode::Edge;
    std::uint32_t seed = kInvalidIndex;
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        if (std::fabs(m.uvs[topo.edge(e).a].v - m.uvs[topo.edge(e).b].v) < 1e-6f) {
            seed = e;
            break;
        }
    }
    TEST_CHECK(seed != kInvalidIndex);
    if (seed != kInvalidIndex) {
        sel.edges[seed] = 1;
        const ToolResult r = selectEdgeLoop(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed >= 3);
        TEST_CHECK(sel.mode == SelMode::Edge);
    }
    Selection sel2;
    syncSelectionMasks(m, topo, sel2);
    sel2.mode = SelMode::Vertex;
    sel2.verts[0] = 1;
    sel2.verts[topo.vertexCount() - 1] = 1;
    const ToolResult r2 = selectShortestPath(m, topo, sel2);
    TEST_CHECK(r2.ok);
    TEST_CHECK(r2.changed >= 2);
    TEST_CHECK(sel2.mode == SelMode::Edge);
}

void testGroupCuts()
{
    Mesh m = procedural::makeClosedCube();
    UvTopology topo;
    topo.build(m);
    const std::size_t before = m.uvs.size();
    const ToolResult r = cutByGroups(m, topo, true);
    TEST_CHECK(r.ok);
    TEST_CHECK(r.changed == 12);
    TEST_CHECK(m.uvs.size() == before + 16);
    UvTopology after;
    after.build(m);
    TEST_CHECK(after.islandCount() == 6);

    // Smoothing-group approximation uses the continuously-welded closed cube;
    // the cross-layout welded cube already has per-face UV breaks (nothing to cut).
    Mesh w = procedural::makeClosedCube();
    UvTopology wt;
    wt.build(w);
    const ToolResult r2 = cutByGroups(w, wt, false, 45.0f);
    TEST_CHECK(r2.ok);
    TEST_CHECK(r2.changed == 12);
    TEST_CHECK(w.uvs.size() == 24);
    TEST_CHECK(r2.note.empty()); // 演示立方体带真实平滑组数据，不再走角度近似

    // 真实平滑组语义：两片共享 UV 边的 90° 折面，公共平滑组位决定是否切开。
    auto makeFold = [](std::uint32_t sgA, std::uint32_t sgB) {
        Mesh m;
        m.addPosition(Vec3{0, 0, 0});
        m.addPosition(Vec3{1, 0, 0});
        m.addPosition(Vec3{1, 1, 0});
        m.addPosition(Vec3{0, 1, 0});
        m.addPosition(Vec3{1, 0, 1});
        m.addPosition(Vec3{0, 0, 1});
        for (int i = 0; i < 6; ++i) {
            m.addUv(Vec2{0.0f, 0.0f});
        }
        m.addUv(Vec2{1.0f, 1.0f});
        m.addUv(Vec2{0.0f, 1.0f});
        const std::uint32_t va[4] = {0, 1, 2, 3};
        const std::uint32_t ua[4] = {0, 1, 2, 3};
        m.addFace(va, ua, 4, 0, sgA);
        const std::uint32_t vb[4] = {0, 1, 4, 5};
        const std::uint32_t ub[4] = {0, 1, 6, 7};
        m.addFace(vb, ub, 4, 0, sgB);
        return m;
    };
    { // 大面积折角 90° 但同一平滑组 → 不切，且不使用角度近似
        Mesh m = makeFold(1, 1);
        UvTopology tp;
        tp.build(m);
        const std::size_t before = m.uvs.size();
        const ToolResult r = cutByGroups(m, tp, false, 45.0f);
        TEST_CHECK(!r.ok);
        TEST_CHECK(m.uvs.size() == before);
    }
    { // 公共平滑组位（bit1）→ 不切
        Mesh m = makeFold(1 | 2, 2);
        UvTopology tp;
        tp.build(m);
        const std::size_t before = m.uvs.size();
        const ToolResult r = cutByGroups(m, tp, false, 45.0f);
        TEST_CHECK(!r.ok);
        TEST_CHECK(m.uvs.size() == before);
    }
    { // 无公共平滑组位 → 沿共享边切开
        Mesh m = makeFold(1, 2);
        UvTopology tp;
        tp.build(m);
        const std::size_t before = m.uvs.size();
        const ToolResult r = cutByGroups(m, tp, false, 45.0f);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 1);
        TEST_CHECK(m.uvs.size() == before + 2);
        TEST_CHECK(r.note.empty());
    }
    { // 无任何平滑组数据 → 回退按二面角近似，并在 note 标注
        Mesh m = makeFold(0, 0);
        UvTopology tp;
        tp.build(m);
        const std::size_t before = m.uvs.size();
        const ToolResult r = cutByGroups(m, tp, false, 45.0f);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 1);
        TEST_CHECK(m.uvs.size() == before + 2);
        TEST_CHECK(!r.note.empty());
    }
}

void testIslandTools()
{
    Mesh m = twoIslands();
    UvTopology topo;
    topo.build(m);
    TEST_CHECK(topo.islandCount() == 2);
    Selection sel;
    syncSelectionMasks(m, topo, sel);

    const float smallU = m.uvs[4].u;
    const ToolResult r = mergeSmallShells(m, topo, sel, 0.35f);
    TEST_CHECK(r.ok);
    TEST_CHECK(r.changed == 1);
    TEST_CHECK(std::fabs(m.uvs[4].u - smallU) > 0.1f);
    TEST_CHECK(m.uvs[4].u < 0.7f); // moved next to the big island

    Mesh a = twoIslands();
    UvTopology at;
    at.build(a);
    Selection as;
    syncSelectionMasks(a, at, as);
    const ToolResult r2 = alignShellsToShell(a, at, as);
    TEST_CHECK(r2.ok);
    TEST_CHECK(r2.changed == 1);
    const float dx = std::fabs(a.uvs[4].u - a.uvs[0].u);
    TEST_CHECK(dx < 0.4f); // second island centered onto the reference

    Mesh s = twoIslands();
    UvTopology st;
    st.build(s);
    Selection ss;
    syncSelectionMasks(s, st, ss);
    const ToolResult r3 = snapShellsAdjacent(s, st, ss);
    TEST_CHECK(r3.ok);
    TEST_CHECK(r3.changed >= 1);
    TEST_CHECK(s.uvs[4].u < 0.8f);
}

void testCopyUdim()
{
    Mesh m = twoIslands();
    UvTopology topo;
    topo.build(m);
    Selection sel;
    syncSelectionMasks(m, topo, sel);
    const std::size_t faces = m.faces.size();
    const std::size_t uvs = m.uvs.size();
    const ToolResult r = copyUdim(m, topo, sel, 1, 0);
    TEST_CHECK(r.ok);
    TEST_CHECK(r.changed == 2);
    TEST_CHECK(m.faces.size() == faces * 2);
    TEST_CHECK(m.uvs.size() == uvs * 2);
    UvTopology after;
    after.build(m);
    TEST_CHECK(after.islandCount() == 4);
    bool shifted = false;
    for (const Vec2& uv : m.uvs) {
        if (uv.u > 1.5f) {
            shifted = true;
            break;
        }
    }
    TEST_CHECK(shifted);
}

void testLinearAlign()
{
    Mesh m;
    const std::vector<Vec3> p = {{0,0,0}, {0.5f,0,0}, {1,0,0}};
    const std::vector<Vec2> t = {{0,0}, {0.5f,0.08f}, {1,0}};
    m.addPolygon(p, t);
    UvTopology topo;
    topo.build(m);
    Selection sel;
    syncSelectionMasks(m, topo, sel);
    const ToolResult r = linearAlign(m, topo, sel);
    TEST_CHECK(r.ok);
    TEST_CHECK(r.changed == 3);
    TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 0.05f);
    TEST_CHECK(std::fabs(m.uvs[2].v - m.uvs[0].v) < 0.05f);
}


double polySignedArea(const Mesh& m, const std::vector<std::uint32_t>& uvs)
{
    double a2 = 0.0;
    for (std::size_t i = 0; i < uvs.size(); ++i) {
        const Vec2& p = m.uvs[uvs[i]];
        const Vec2& q = m.uvs[uvs[(i + 1) % uvs.size()]];
        a2 += static_cast<double>(p.u) * static_cast<double>(q.v) - static_cast<double>(q.u) * static_cast<double>(p.v);
    }
    return 0.5 * a2;
}

void testStraightenEdges()
{
    // A) 约 35° 的斜边也能按 45° 就近归类拉成水平（旧实现 ≤20° 阈值会直接跳过）。
    {
        Mesh m = procedural::makeGrid(1, 1);
        m.uvs[0] = {0.0f, 0.0f};
        m.uvs[1] = {1.0f, 0.7f};
        m.uvs[2] = {1.0f, 1.7f};
        m.uvs[3] = {0.2f, 1.0f};
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Edge;
        const std::uint32_t e = topo.findEdge(0, 1);
        TEST_CHECK(e != kInvalidIndex);
        sel.edges[e] = 1;
        const ToolResult r = straightenEdges(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 2);
        TEST_CHECK_NEAR(m.uvs[0].v, 0.35, 1e-5);
        TEST_CHECK_NEAR(m.uvs[1].v, 0.35, 1e-5);
        TEST_CHECK_NEAR(m.uvs[0].u, 0.0, 1e-6);
        TEST_CHECK_NEAR(m.uvs[1].u, 1.0, 1e-6);
    }
    // B) 连续边链（0-1-2-3）按整条链统一拉平到同一 V（均值），避免逐边中点产生锯齿。
    {
        Mesh m = procedural::makeGrid(3, 1);
        m.uvs[0] = {0.0f, 0.0f};
        m.uvs[1] = {0.33f, 0.10f};
        m.uvs[2] = {0.66f, 0.00f};
        m.uvs[3] = {1.0f, 0.12f};
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Edge;
        for (std::uint32_t v = 0; v < 3; ++v) {
            const std::uint32_t e = topo.findEdge(v, v + 1);
            TEST_CHECK(e != kInvalidIndex);
            if (e != kInvalidIndex) {
                sel.edges[e] = 1;
            }
        }
        const ToolResult r = straightenEdges(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 4);
        const float expectV = 0.055f;
        for (std::uint32_t v = 0; v < 4; ++v) {
            TEST_CHECK_NEAR(m.uvs[v].v, expectV, 1e-5);
        }
    }
    // C) pin 顶点不动，并作为所在边链的对齐基准。
    {
        Mesh m = procedural::makeGrid(3, 1);
        m.uvs[0] = {0.0f, 0.0f};
        m.uvs[1] = {0.33f, 0.10f};
        m.uvs[2] = {0.66f, 0.00f};
        m.uvs[3] = {1.0f, 0.12f};
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Edge;
        for (std::uint32_t v = 0; v < 3; ++v) {
            const std::uint32_t e = topo.findEdge(v, v + 1);
            TEST_CHECK(e != kInvalidIndex);
            if (e != kInvalidIndex) {
                sel.edges[e] = 1;
            }
        }
        std::vector<std::uint8_t> pins(m.uvs.size(), 0);
        pins[0] = 1;
        pins[3] = 1;
        const ToolResult r = straightenEdges(m, topo, sel, &pins);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(m.uvs[0].v, 0.0, 1e-6);
        TEST_CHECK_NEAR(m.uvs[3].v, 0.12, 1e-6);
        // 基准取两端 pin 的 V 均值 0.06，非 pin 顶点对齐过去。
        TEST_CHECK_NEAR(m.uvs[1].v, 0.06, 1e-5);
        TEST_CHECK_NEAR(m.uvs[2].v, 0.06, 1e-5);
    }
    // D) 塌缩保护：拉平会穿过第三个顶点压成零面积时，二分回退保住面。
    {
        Mesh m;
        const std::vector<Vec3> pos = {{0, 0, 0}, {1, 0, 0}, {0.2f, 0.5f, 0}};
        const std::vector<Vec2> uv = {{0.2f, 0.5f}, {1.0f, 0.4f}, {0.1f, 0.6f}};
        m.addPolygon(pos, uv);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Edge;
        const std::uint32_t e = topo.findEdge(1, 2);
        TEST_CHECK(e != kInvalidIndex);
        if (e != kInvalidIndex) {
            sel.edges[e] = 1;
        }
        const double orig = polySignedArea(m, {0, 1, 2});
        TEST_CHECK(orig > 1e-4);
        const ToolResult r = straightenEdges(m, topo, sel);
        TEST_CHECK(r.ok);
        const double now = polySignedArea(m, {0, 1, 2});
        TEST_CHECK(now > 0.0);
        TEST_CHECK(now > orig * 0.05);
        TEST_CHECK(m.uvs[0].u == 0.2f && m.uvs[0].v == 0.5f); // 未选中顶点不动
    }
    // E) 非边模式：取两端均在所选顶点集合内的边。
    {
        Mesh m = procedural::makeGrid(1, 1);
        m.uvs[0] = {0.0f, 0.0f};
        m.uvs[1] = {1.0f, 0.85f};
        m.uvs[2] = {1.0f, 1.85f};
        m.uvs[3] = {0.2f, 1.0f};
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Vertex;
        sel.verts[0] = 1;
        sel.verts[1] = 1;
        const ToolResult r = straightenEdges(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(m.uvs[0].v, m.uvs[1].v, 1e-5);
        TEST_CHECK_NEAR(m.uvs[0].v, 0.425, 1e-5);
    }
    // F) 空选区报错，不崩溃。
    {
        Mesh m = procedural::makeGrid(1, 1);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = straightenEdges(m, topo, sel);
        TEST_CHECK(!r.ok);
    }
}

Mesh makeClosedSharedCube()
{
    Mesh m;
    const float P[8][3] = {{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0}, {0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}};
    for (int i = 0; i < 8; ++i) {
        m.addPosition(Vec3{P[i][0], P[i][1], P[i][2]});
        m.addUv(Vec2{P[i][0] + 0.1f * P[i][2], P[i][1] + 0.1f * P[i][2]});
    }
    const std::uint32_t F[6][4] = {{0, 3, 2, 1}, {4, 5, 6, 7}, {0, 1, 5, 4},
                                   {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
    for (int i = 0; i < 6; ++i) {
        m.addFace(F[i], F[i], 4, 0);
    }
    return m;
}

Mesh makeOpenTube(int segs)
{
    Mesh m;
    const float r = 1.0f;
    const float pi = 3.14159265358979323846f;
    for (int i = 0; i < segs; ++i) {
        const float a = 2.0f * pi * static_cast<float>(i) / static_cast<float>(segs);
        m.addPosition(Vec3{r * std::cos(a), r * std::sin(a), 0.0f});
        m.addUv(Vec2{static_cast<float>(i) / static_cast<float>(segs), 0.0f});
    }
    for (int i = 0; i < segs; ++i) {
        const float a = 2.0f * pi * static_cast<float>(i) / static_cast<float>(segs);
        m.addPosition(Vec3{r * std::cos(a), r * std::sin(a), 2.0f});
        m.addUv(Vec2{static_cast<float>(i) / static_cast<float>(segs), 1.0f});
    }
    for (int i = 0; i < segs; ++i) {
        const std::uint32_t j = static_cast<std::uint32_t>((i + 1) % segs);
        const std::uint32_t v[4] = {static_cast<std::uint32_t>(i), j,
                                    static_cast<std::uint32_t>(segs) + j,
                                    static_cast<std::uint32_t>(segs) + i};
        m.addFace(v, v, 4, 0);
    }
    return m;
}

void testSmartSeamTopologyOpen()
{
    // A) 封闭壳（共享 UV 的立方体拓扑，0 边界环）：自动切出极点隐蔽缝，再次调用不再切。
    {
        Mesh m = makeClosedSharedCube();
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        TEST_CHECK(seams.seamCount() == 0);
        const std::size_t uvBefore = m.uvs.size();
        const SmartSeamOpenStats st = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(st.ok);
        TEST_CHECK(st.closedShells >= 1);
        TEST_CHECK(st.tubularShells == 0);
        TEST_CHECK(st.seamEdgesAdded >= 1);
        TEST_CHECK(st.splitEdges >= 1);
        TEST_CHECK(st.newUvVertices >= 1);
        TEST_CHECK(m.uvs.size() > uvBefore);
        const SmartSeamOpenStats again = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(!again.ok);
        TEST_CHECK(again.splitEdges == 0);
        TEST_CHECK(again.newUvVertices == 0);
    }
    // B) 筒状壳（开口圆管，顶/底两个边界环）：沿最短纵向缝切开，再次调用不再切。
    {
        Mesh m = makeOpenTube(8);
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        const std::size_t uvBefore = m.uvs.size();
        const SmartSeamOpenStats st = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(st.ok);
        TEST_CHECK(st.tubularShells >= 1);
        TEST_CHECK(st.closedShells == 0);
        TEST_CHECK(st.seamEdgesAdded >= 1);
        TEST_CHECK(st.splitEdges >= 1);
        TEST_CHECK(m.uvs.size() > uvBefore);
        const SmartSeamOpenStats again = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(!again.ok);
        TEST_CHECK(again.splitEdges == 0);
    }
    // D) 封闭光滑球：开极点缝后应能正常展平（chart 沿 seam 拆出边界）。
    {
        Mesh m = procedural::makeSmartClosedSphere(16, 8);
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        const SmartSeamOpenStats st = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(st.ok);
        TEST_CHECK(st.closedShells >= 1);
        UnwrapOptions uo;
        uo.method = UnwrapMethod::LSCM;
        uo.iterations = 1;
        uo.packCharts = false;
        const UnwrapResult ur = unwrapUv(m, topo, &seams, {}, uo);
        TEST_CHECK(ur.ok);
        TEST_CHECK(ur.charts >= 1);
    }
    // E) 开口圆管：开最长纵向缝后可正常展平。
    {
        Mesh m = procedural::makeSmartOpenTube(16, 2.0f);
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        const SmartSeamOpenStats st = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(st.ok);
        TEST_CHECK(st.tubularShells >= 1);
        UnwrapOptions uo;
        uo.method = UnwrapMethod::LSCM;
        uo.iterations = 1;
        uo.packCharts = false;
        const UnwrapResult ur = unwrapUv(m, topo, &seams, {}, uo);
        TEST_CHECK(ur.ok);
        TEST_CHECK(ur.charts >= 1);
    }
    // C) 平面圆盘（1 个边界环）：不算封闭 / 筒状，不开缝也不改网格。
    {
        Mesh m = procedural::makeGrid(2, 2);
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        const std::size_t uvBefore = m.uvs.size();
        const SmartSeamOpenStats st = openClosedTubularShellSeams(m, topo, seams, 4);
        TEST_CHECK(!st.ok);
        TEST_CHECK(st.splitEdges == 0);
        TEST_CHECK(st.newUvVertices == 0);
        TEST_CHECK(m.uvs.size() == uvBefore);
    }
}

double faceUvAreaOrZero(const Mesh& m, std::uint32_t f)
{
    if (f >= m.faces.size()) {
        return 0.0;
    }
    const Face& fc = m.faces[f];
    double a2 = 0.0;
    for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
        const std::uint32_t ua = m.corners[fc.firstCorner + k].uv;
        const std::uint32_t ub = m.corners[fc.firstCorner + (k + 1) % fc.cornerCount].uv;
        const Vec2& p = m.uvs[ua];
        const Vec2& q = m.uvs[ub];
        a2 += static_cast<double>(p.u) * q.v - static_cast<double>(q.u) * p.v;
    }
    return 0.5 * a2;
}

void testProjectionAuto()
{
    // A) 平面在 XZ 平面（法线 ±Y）：自动平面投影应选中 Y 轴，得到非退化 UV；固定 Z 会压成一条线。
    {
        Mesh m;
        m.addPolygon({{0, 0, 0}, {2, 0, 0}, {2, 0, 1}, {0, 0, 1}}, {{0, 0}, {0, 0}, {0, 0}, {0, 0}});
        UvTopology topo;
        topo.build(m);
        const ToolResult autoRes = projectUvs(m, topo, ProjectionKind::Planar, -1);
        TEST_CHECK(autoRes.ok);
        TEST_CHECK(std::fabs(faceUvAreaOrZero(m, 0)) > 0.1);
        const ToolResult fixedZ = projectUvs(m, topo, ProjectionKind::Planar, 2);
        TEST_CHECK(fixedZ.ok);
        TEST_CHECK(std::fabs(faceUvAreaOrZero(m, 0)) < 1e-6);
    }
    // B) 沿 X 轴的柱面（包围盒最长跨度 X）：自动柱面投影应取 X 柱轴，v 只有两档（两端圈），u 绕圆周分布。
    {
        Mesh c;
        for (int side = 0; side < 2; ++side) {
            for (int i = 0; i < 8; ++i) {
                const float a = 2.0f * 3.14159265358979323846f * static_cast<float>(i) / 8.0f;
                c.addPosition(Vec3{1.5f * static_cast<float>(side), 0.5f * std::cos(a), 0.5f * std::sin(a)});
            }
        }
        for (int i = 0; i < 16; ++i) {
            c.addUv(Vec2{0.0f, 0.0f});
        }
        for (int i = 0; i < 8; ++i) {
            const std::uint32_t j = static_cast<std::uint32_t>((i + 1) % 8);
            const std::uint32_t v[4] = {static_cast<std::uint32_t>(i), j,
                                        static_cast<std::uint32_t>(8) + j, static_cast<std::uint32_t>(8) + i};
            c.addFace(v, v, 4, 0);
        }
        UvTopology topo;
        topo.build(c);
        const ToolResult r = projectUvs(c, topo, ProjectionKind::Cylindrical, -1);
        TEST_CHECK(r.ok);
        float umin = 1e9f, umax = -1e9f, vmin = 1e9f, vmax = -1e9f;
        for (const Vec2& uv : c.uvs) {
            umin = std::min(umin, uv.u);
            umax = std::max(umax, uv.u);
            vmin = std::min(vmin, uv.v);
            vmax = std::max(vmax, uv.v);
        }
        TEST_CHECK(umax - umin > 0.5f);
        TEST_CHECK(vmax - vmin > 0.9f);
        int vBins = 0;
        for (int b = 0; b <= 100; ++b) {
            bool hit = false;
            for (const Vec2& uv : c.uvs) {
                if (std::fabs(uv.v * 100.0f - static_cast<float>(b)) < 0.6f) {
                    hit = true;
                    break;
                }
            }
            if (hit) {
                ++vBins;
            }
        }
        TEST_CHECK(vBins <= 3); // 只在 0 / 1 两档（环形两端）
    }
    // C) 吸附步长：snapUvs 按传入步长（1/texSize）生效。
    {
        Mesh m = procedural::makeGrid(1, 1);
        m.uvs[0] = {0.2513f, 0.7521f};
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = snapUvs(m, topo, sel, 1.0f / 2048.0f);
        TEST_CHECK(r.ok);
        const float k2048 = 1.0f / 2048.0f;
        TEST_CHECK_NEAR(m.uvs[0].u, std::round(0.2513f / k2048) * k2048, 1e-5);
    }
}

void testUvMarkerPersist()
{
    // 编码 / 解码往返与规范化（排序去重）
    {
        PersistedUvMarkers mk;
        mk.seamEdges = {{3, 1}, {1, 3}, {0, 5}};
        mk.pinnedUvs = {4, 0, 4};
        const std::string text = encodeUvMarkers(mk);
        TEST_CHECK(text == "muvmark1|S0-5,1-3|P0,4");
        PersistedUvMarkers back;
        TEST_CHECK(decodeUvMarkers(text, back));
        TEST_CHECK(back.seamEdges.size() == 2);
        TEST_CHECK(back.pinnedUvs == std::vector<std::uint32_t>({0, 4}));

        PersistedUvMarkers empty;
        TEST_CHECK(decodeUvMarkers("", empty));
        TEST_CHECK(empty.empty());
        TEST_CHECK(encodeUvMarkers(PersistedUvMarkers{}) == "muvmark1|S|P");
        TEST_CHECK(decodeUvMarkers("muvmark1|S|P", back));
        TEST_CHECK(back.empty());

        PersistedUvMarkers keep = back;
        TEST_CHECK(!decodeUvMarkers("bad", back));
        TEST_CHECK(!decodeUvMarkers("muvmark1|S1-|P", back));
        TEST_CHECK(!decodeUvMarkers("muvmark1|S1-2|Q3", back));
        TEST_CHECK(!decodeUvMarkers("muvmark1|S1-2,|P", back));
        TEST_CHECK(back == keep); // 解析失败不改动 out
    }
    // 收集 / 应用：真实 seam 顶点对 + 钉住索引跨网格恢复，越界项忽略
    {
        Mesh m = procedural::makeClosedCube();
        UvTopology topo;
        topo.build(m);
        SeamSet seams;
        seams.build(m);
        const std::uint32_t e = seams.findEdge(0, 1);
        TEST_CHECK(e != kInvalidIndex);
        if (e != kInvalidIndex) {
            seams.setSeam(e, true);
        }
        std::vector<std::uint8_t> pins(m.uvs.size(), 0);
        pins[0] = 1;
        pins[3] = 1;
        const PersistedUvMarkers collected = collectUvMarkers(m, seams, &pins);
        TEST_CHECK(collected.seamEdges.size() == seams.seamCount());
        TEST_CHECK(collected.pinnedUvs == std::vector<std::uint32_t>({0, 3}));
        const std::string payload = encodeUvMarkers(collected);

        Mesh m2 = procedural::makeClosedCube();
        UvTopology t2;
        t2.build(m2);
        SeamSet s2;
        s2.build(m2);
        TEST_CHECK(s2.seamCount() == 0);
        std::vector<std::uint8_t> pins2;
        PersistedUvMarkers decoded;
        TEST_CHECK(decodeUvMarkers(payload, decoded));
        decoded.seamEdges.emplace_back(0, 9999); // 不存在的 3D 边 → 忽略
        decoded.pinnedUvs.push_back(9999);       // 越界 UV → 忽略
        const std::size_t applied = applyUvMarkers(m2, s2, decoded, &pins2);
        TEST_CHECK(s2.seamCount() == collected.seamEdges.size());
        TEST_CHECK(pins2.size() == m2.uvs.size());
        TEST_CHECK(pins2[0] == 1 && pins2[3] == 1);
        TEST_CHECK(applied == collected.seamEdges.size() + 2);
    }
}

void testAlignIslandsToSelectedEdge()
{
    constexpr float kPiLocal = 3.14159265358979323846f;
    auto makeTwoRotatedQuads = [kPiLocal](float deg0, float deg1) {
        Mesh m;
        // 3D positions (2 disjoint quads)
        m.positions = {
            {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
            {3, 0, 0}, {4, 0, 0}, {4, 1, 0}, {3, 1, 0},
        };
        auto addQuadUv = [&](float cx, float cy, float w, float h, float deg) {
            const float r = deg * kPiLocal / 180.0f;
            const float cs = std::cos(r);
            const float sn = std::sin(r);
            const Vec2 local[4] = {
                {-0.5f * w, -0.5f * h},
                { 0.5f * w, -0.5f * h},
                { 0.5f * w,  0.5f * h},
                {-0.5f * w,  0.5f * h},
            };
            for (int i = 0; i < 4; ++i) {
                m.uvs.push_back({cx + cs * local[i].u - sn * local[i].v,
                                 cy + sn * local[i].u + cs * local[i].v});
            }
        };
        addQuadUv(0.3f, 0.4f, 0.4f, 0.25f, deg0); // island 0: uv 0..3
        addQuadUv(1.5f, 0.6f, 0.5f, 0.30f, deg1); // island 1: uv 4..7
        m.corners = {
            {0, 0}, {1, 1}, {2, 2}, {3, 3},
            {4, 4}, {5, 5}, {6, 6}, {7, 7},
        };
        m.faces = {
            {0, 4, 0, 1},
            {4, 4, 0, 1},
        };
        return m;
    };
    auto findEdge = [](const UvTopology& topo, std::uint32_t a, std::uint32_t b) -> std::uint32_t {
        const std::uint32_t lo = std::min(a, b);
        const std::uint32_t hi = std::max(a, b);
        const auto& edges = topo.edges();
        for (std::uint32_t e = 0; e < edges.size(); ++e) {
            if (edges[e].a == lo && edges[e].b == hi) {
                return e;
            }
        }
        return kInvalidIndex;
    };
    auto quadArea = [](const Mesh& m, std::uint32_t base) {
        double sum = 0.0;
        for (std::uint32_t i = 0; i < 4; ++i) {
            const Vec2& p = m.uvs[base + i];
            const Vec2& q = m.uvs[base + ((i + 1) % 4)];
            sum += static_cast<double>(p.u) * q.v - static_cast<double>(q.u) * p.v;
        }
        return 0.5 * std::fabs(sum);
    };
    auto edgeLen = [](const Mesh& m, std::uint32_t a, std::uint32_t b) {
        const float dx = m.uvs[b].u - m.uvs[a].u;
        const float dy = m.uvs[b].v - m.uvs[a].v;
        return std::sqrt(dx * dx + dy * dy);
    };

    // 1) 斜向 30° 孤岛按底边旋转后严格水平；面积与边长不变；另一未选中孤岛逐位不变
    {
        Mesh m = makeTwoRotatedQuads(30.0f, 17.0f);
        const Mesh orig = m;
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge;
        const std::uint32_t e0 = findEdge(topo, 0, 1);
        TEST_CHECK(e0 != kInvalidIndex);
        sel.edges[e0] = 1;
        syncSelectionMasks(m, topo, sel);

        const double area0Before = quadArea(m, 0);
        const float len01Before = edgeLen(m, 0, 1);
        const float len12Before = edgeLen(m, 1, 2);

        const ToolResult r = alignIslandsToSelectedEdge(m, topo, sel, OrientAxis::Auto);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 1);
        TEST_CHECK(r.islands == 1);
        // 底边严格水平
        TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 1e-5f);
        // 面积与边长不变（刚体旋转）
        TEST_CHECK(std::fabs(quadArea(m, 0) - area0Before) < 1e-6);
        TEST_CHECK(std::fabs(edgeLen(m, 0, 1) - len01Before) < 1e-5f);
        TEST_CHECK(std::fabs(edgeLen(m, 1, 2) - len12Before) < 1e-5f);
        // 另一未选中孤岛逐位不变
        for (std::uint32_t i = 4; i < 8; ++i) {
            TEST_CHECK(m.uvs[i].u == orig.uvs[i].u);
            TEST_CHECK(m.uvs[i].v == orig.uvs[i].v);
        }
    }

    // 2) 斜向 60° 孤岛自动对齐到最近垂直轴；显式指定 OrientAxis::V 对齐 30° 边到垂直
    {
        Mesh m = makeTwoRotatedQuads(60.0f, 30.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge;
        sel.edges[findEdge(topo, 0, 1)] = 1;
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = alignIslandsToSelectedEdge(m, topo, sel, OrientAxis::Auto);
        TEST_CHECK(r.ok && r.changed == 1);
        TEST_CHECK(std::fabs(m.uvs[1].u - m.uvs[0].u) < 1e-5f);

        Selection sel2;
        resetSelection(m, topo, sel2);
        sel2.mode = SelMode::Edge;
        sel2.edges[findEdge(topo, 4, 5)] = 1;
        syncSelectionMasks(m, topo, sel2);
        const ToolResult r2 = alignIslandsToSelectedEdge(m, topo, sel2, OrientAxis::V);
        TEST_CHECK(r2.ok && r2.changed == 1);
        TEST_CHECK(std::fabs(m.uvs[5].u - m.uvs[4].u) < 1e-5f);
    }

    // 3) 未选中边 / 非边模式：安全返回且不改动 UV
    {
        Mesh m = makeTwoRotatedQuads(30.0f, 60.0f);
        const Mesh orig = m;
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge; // 空边选区
        const ToolResult r1 = alignIslandsToSelectedEdge(m, topo, sel);
        TEST_CHECK(!r1.ok);
        sel.mode = SelMode::Face; // 非边模式
        sel.faces[0] = 1;
        const ToolResult r2 = alignIslandsToSelectedEdge(m, topo, sel);
        TEST_CHECK(!r2.ok);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].u == orig.uvs[i].u && m.uvs[i].v == orig.uvs[i].v);
        }
    }

    // 4) 退化边（长度 0）安全跳过且不改动 UV
    {
        Mesh m = makeTwoRotatedQuads(30.0f, 60.0f);
        m.uvs[1] = m.uvs[0]; // 边 (0,1) 长度为 0
        const Mesh orig = m;
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge;
        sel.edges[findEdge(topo, 0, 1)] = 1;
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = alignIslandsToSelectedEdge(m, topo, sel);
        TEST_CHECK(!r.ok);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].u == orig.uvs[i].u && m.uvs[i].v == orig.uvs[i].v);
        }
    }

    // 5) 多孤岛各选一边分别对齐；同孤岛多选两条边给出提示
    {
        Mesh m = makeTwoRotatedQuads(30.0f, 60.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge;
        sel.edges[findEdge(topo, 0, 1)] = 1; // 孤岛 0：30° -> 水平
        sel.edges[findEdge(topo, 4, 5)] = 1; // 孤岛 1：60° -> 垂直
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = alignIslandsToSelectedEdge(m, topo, sel, OrientAxis::Auto);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 2);
        TEST_CHECK(r.islands == 2);
        TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 1e-5f);
        TEST_CHECK(std::fabs(m.uvs[5].u - m.uvs[4].u) < 1e-5f);

        // 同一孤岛多选两条边
        Mesh m2 = makeTwoRotatedQuads(30.0f, 15.0f);
        UvTopology topo2;
        topo2.build(m2);
        Selection sel2;
        resetSelection(m2, topo2, sel2);
        sel2.mode = SelMode::Edge;
        sel2.edges[findEdge(topo2, 0, 1)] = 1;
        sel2.edges[findEdge(topo2, 1, 2)] = 1;
        syncSelectionMasks(m2, topo2, sel2);
        const ToolResult r2 = alignIslandsToSelectedEdge(m2, topo2, sel2, OrientAxis::Auto);
        TEST_CHECK(r2.ok);
        TEST_CHECK(r2.changed == 1);
        TEST_CHECK(!r2.note.empty());
    }
}

void testSelectOverlappingFaces()
{
    muftest::beginSection("UvTools: selectOverlappingFaces");

    auto addQuad = [](Mesh& m, const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) {
        m.addPolygon({Vec3{a.u, a.v, 0}, Vec3{b.u, b.v, 0}, Vec3{c.u, c.v, 0}, Vec3{d.u, d.v, 0}},
                     {a, b, c, d});
    };

    // 1) 正常平铺网格返回 0 重叠，并切换到面模式且清空旧选区
    {
        Mesh m = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Vertex;
        sel.verts[0] = 1;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 0);
        TEST_CHECK(sel.mode == SelMode::Face);
        int selected = 0;
        for (const std::uint8_t f : sel.faces) selected += f ? 1 : 0;
        TEST_CHECK(selected == 0);
    }

    // 2) 两块分离孤岛完全叠合 -> 全部检出
    {
        Mesh m;
        addQuad(m, Vec2{0.0f, 0.0f}, Vec2{0.5f, 0.0f}, Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.5f});
        addQuad(m, Vec2{0.0f, 0.0f}, Vec2{0.5f, 0.0f}, Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.5f});
        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 2);
        Selection sel;
        resetSelection(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 2);
        TEST_CHECK(sel.mode == SelMode::Face);
        TEST_CHECK(sel.faces[0] == 1 && sel.faces[1] == 1);
    }

    // 3) 部分交叉 -> 仅检出真正相交的面，未相交面不误选
    {
        Mesh m;
        // 孤岛 A：F0=[0,0.5]x[0,0.5], F1=[0.5,1.0]x[0,0.5]
        addQuad(m, Vec2{0.0f, 0.0f}, Vec2{0.5f, 0.0f}, Vec2{0.5f, 0.5f}, Vec2{0.0f, 0.5f});
        addQuad(m, Vec2{0.5f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{1.0f, 0.5f}, Vec2{0.5f, 0.5f});
        // 孤岛 B：F2=[0.75,1.25]x[0.25,0.75] (仅与 F1 交叉), F3=[1.25,1.75]x[0.25,0.75] (不相交)
        addQuad(m, Vec2{0.75f, 0.25f}, Vec2{1.25f, 0.25f}, Vec2{1.25f, 0.75f}, Vec2{0.75f, 0.75f});
        addQuad(m, Vec2{1.25f, 0.25f}, Vec2{1.75f, 0.25f}, Vec2{1.75f, 0.75f}, Vec2{1.25f, 0.75f});
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 2);
        TEST_CHECK(sel.faces[0] == 0);
        TEST_CHECK(sel.faces[1] == 1);
        TEST_CHECK(sel.faces[2] == 1);
        TEST_CHECK(sel.faces[3] == 0);
    }

    // 4) 同孤岛内自翻折重叠 -> 检出折叠的两个相邻面
    {
        Mesh m;
        const std::uint32_t p0 = m.addPosition(Vec3{0, 0, 0});
        const std::uint32_t p1 = m.addPosition(Vec3{1, 0, 0});
        const std::uint32_t p2 = m.addPosition(Vec3{1, 1, 0});
        const std::uint32_t p3 = m.addPosition(Vec3{0, 1, 0});
        const std::uint32_t p4 = m.addPosition(Vec3{2, 0, 0});
        const std::uint32_t p5 = m.addPosition(Vec3{2, 1, 0});
        const std::uint32_t u0 = m.addUv(Vec2{0.0f, 0.0f});
        const std::uint32_t u1 = m.addUv(Vec2{0.5f, 0.0f});
        const std::uint32_t u2 = m.addUv(Vec2{0.5f, 0.5f});
        const std::uint32_t u3 = m.addUv(Vec2{0.0f, 0.5f});
        // F1 沿共享边 (u1, u2) 翻折回 F0 内部
        const std::uint32_t u4 = m.addUv(Vec2{0.1f, 0.05f});
        const std::uint32_t u5 = m.addUv(Vec2{0.1f, 0.45f});
        const std::uint32_t fv0[4] = {p0, p1, p2, p3};
        const std::uint32_t fu0[4] = {u0, u1, u2, u3};
        const std::uint32_t fv1[4] = {p1, p4, p5, p2};
        const std::uint32_t fu1[4] = {u1, u4, u5, u2};
        m.addFace(fv0, fu0, 4);
        m.addFace(fv1, fu1, 4);

        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        Selection sel;
        resetSelection(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 2);
        TEST_CHECK(sel.faces[0] == 1 && sel.faces[1] == 1);
    }

    // 5) 退化零面积三角形（共点 / 共线 / NaN）不崩溃、不除零、不误报
    {
        Mesh m;
        m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}},
                     {Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{0.0f, 1.0f}});
        // 塌缩成单点（落在 F0 内部）
        m.addPolygon({Vec3{0, 0, 1}, Vec3{1, 0, 1}, Vec3{0, 1, 1}},
                     {Vec2{0.2f, 0.2f}, Vec2{0.2f, 0.2f}, Vec2{0.2f, 0.2f}});
        // 共线零面积（横穿 F0 内部）
        m.addPolygon({Vec3{0, 0, 2}, Vec3{1, 0, 2}, Vec3{0, 1, 2}},
                     {Vec2{0.1f, 0.1f}, Vec2{0.3f, 0.1f}, Vec2{0.5f, 0.1f}});
        // 非有限 NaN 坐标
        const float nanVal = std::numeric_limits<float>::quiet_NaN();
        m.addPolygon({Vec3{0, 0, 3}, Vec3{1, 0, 3}, Vec3{0, 1, 3}},
                     {Vec2{nanVal, 0.0f}, Vec2{0.5f, 0.5f}, Vec2{0.2f, 0.8f}});
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 0);
        for (const std::uint8_t f : sel.faces) {
            TEST_CHECK(f == 0);
        }
    }

    // 6) 共边、共点与 T 形边界接触不误报
    {
        Mesh m;
        addQuad(m, Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{1.0f, 1.0f}, Vec2{0.0f, 1.0f}); // F0
        addQuad(m, Vec2{1.0f, 0.0f}, Vec2{2.0f, 0.0f}, Vec2{2.0f, 1.0f}, Vec2{1.0f, 1.0f}); // F1 与 F0 共边 u=1
        addQuad(m, Vec2{1.0f, 1.0f}, Vec2{2.0f, 1.0f}, Vec2{2.0f, 2.0f}, Vec2{1.0f, 2.0f}); // F2 与 F0 共点 (1,1)、与 F1 共边 v=1
        addQuad(m, Vec2{0.25f, 1.0f}, Vec2{0.75f, 1.0f}, Vec2{0.75f, 1.5f}, Vec2{0.25f, 1.5f}); // F3 与 F0 T 形边界接触
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);

        const ToolResult r = selectOverlappingFaces(m, topo, sel);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 0);
        for (const std::uint8_t f : sel.faces) {
            TEST_CHECK(f == 0);
        }
    }
}

void testBatch73CoreFixes()
{
    // 1) 单边/多边自动配对 move_sew + 明确失败原因 + 显式双边回退
    {
        Mesh g = procedural::makeGrid(2, 1); // 2 个相邻面，共享 1 条内部 3D 边
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        TEST_CHECK(topo.islandCount() == 1);

        // 找到内部 UV 边并切开，把右半壳平移拉开
        std::uint32_t innerEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                innerEdge = e;
                break;
            }
        }
        TEST_CHECK(innerEdge != kInvalidIndex);
        TEST_CHECK(splitAlongUvEdges(g, topo, {innerEdge}, &seams).ok);
        TEST_CHECK(topo.islandCount() == 2);

        const std::uint32_t rightFace = 1;
        for (std::uint32_t k = 0; k < g.faces[rightFace].cornerCount; ++k) {
            g.uvs[g.corners[g.faces[rightFace].firstCorner + k].uv].u += 0.5f;
        }

        // 找到切开后的单侧边界边（对应 3D 共享边，有对侧共享面）
        MeshTopology surf;
        surf.build(g);
        std::uint32_t seamUvEdge = kInvalidIndex;
        std::uint32_t outerUvEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1) continue;
            const std::uint32_t f = ue.faces[0];
            const Face& face = g.faces[f];
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const Corner& ca = g.corners[face.firstCorner + k];
                const Corner& cb = g.corners[face.firstCorner + (k + 1) % face.cornerCount];
                if ((ca.uv == ue.a && cb.uv == ue.b) || (ca.uv == ue.b && cb.uv == ue.a)) {
                    const std::uint32_t e3 = surf.findEdge(ca.vertex, cb.vertex);
                    if (e3 != kInvalidIndex) {
                        if (surf.edge(e3).faces.size() == 2 && seamUvEdge == kInvalidIndex) {
                            seamUvEdge = e;
                        } else if (surf.edge(e3).faces.size() == 1 && outerUvEdge == kInvalidIndex) {
                            outerUvEdge = e;
                        }
                    }
                }
            }
        }
        TEST_CHECK(seamUvEdge != kInvalidIndex);
        TEST_CHECK(outerUvEdge != kInvalidIndex);

        // 选中 3D 外边界边：应失败并给出明确原因
        {
            const StitchResult failRes = moveAndStitchSelectedEdges(g, topo, {outerUvEdge}, &seams);
            TEST_CHECK(!failRes.ok);
            TEST_CHECK(!failRes.error.empty());
        }

        // 仅选中单条接缝边：自动通过 3D 共享边配对并缝合回 1 个孤岛
        {
            const StitchResult okRes = moveAndStitchSelectedEdges(g, topo, {seamUvEdge}, &seams);
            TEST_CHECK(okRes.ok);
            TEST_CHECK(okRes.stitchedEdges == 1);
            TEST_CHECK(topo.islandCount() == 1);
        }
    }

    // 2) 面选择模式切开（提取面集合外边界并分离为独立 UV 壳）
    {
        Mesh g = procedural::makeGrid(3, 3); // 9 面 1 壳
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        TEST_CHECK(topo.islandCount() == 1);

        std::vector<std::uint8_t> selFaces(g.faces.size(), 0);
        selFaces[4] = 1; // 中心面
        const std::vector<std::uint32_t> bEdges = collectFaceSelectionBoundaryUvEdges(g, topo, selFaces);
        TEST_CHECK(bEdges.size() == 4);

        const SplitResult sr = splitAlongSelectedFaceBoundary(g, topo, selFaces, &seams);
        TEST_CHECK(sr.ok);
        TEST_CHECK(sr.splitEdges == 4);
        TEST_CHECK(topo.islandCount() == 2);

        // 再次对已独立的中心面切开：无内部边界边，应返回 ok=false
        const SplitResult sr2 = splitAlongSelectedFaceBoundary(g, topo, selFaces, &seams);
        TEST_CHECK(!sr2.ok);
    }

    // 3) 不等边碎壳合并（3D 共享边、边长 4:1 不等长也能无翻转、无 NaN 拼合）
    {
        Mesh g = procedural::makeGrid(2, 1); // 2 个共享 3D 边的四边形
        UvTopology topo;
        topo.build(g);
        std::uint32_t innerEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                innerEdge = e;
                break;
            }
        }
        TEST_CHECK(splitAlongUvEdges(g, topo, {innerEdge}, nullptr).ok);
        TEST_CHECK(topo.islandCount() == 2);

        // 将右面（face 1）缩小为 1/4 边长（面积 1/16）并平移拉开，制造 4:1 严重不等边碎壳
        for (std::uint32_t k = 0; k < g.faces[1].cornerCount; ++k) {
            Vec2& uv = g.uvs[g.corners[g.faces[1].firstCorner + k].uv];
            uv.u = 1.5f + (uv.u - 0.5f) * 0.25f;
            uv.v = 0.2f + uv.v * 0.25f;
        }
        topo.build(g);
        TEST_CHECK(topo.islandCount() == 2);

        Selection sel;
        syncSelectionMasks(g, topo, sel);
        const ToolResult mr = mergeSmallShells(g, topo, sel, 0.35f);
        TEST_CHECK(mr.ok);
        TEST_CHECK(mr.changed == 1);
        TEST_CHECK(mr.islands == 1);

        UvTopology after;
        after.build(g);
        TEST_CHECK(after.islandCount() == 1);
        for (const Vec2& uv : g.uvs) {
            TEST_CHECK(std::isfinite(uv.u) && std::isfinite(uv.v));
        }
    }

    // 4) 吸附功能：Grid / Pixel / Vertex / Edge / Face（含防自吸附与面模式选区）
    {
        Mesh m;
        // 两个分离面：F0 在 [0, 0.2]^2，F1 在 [0.5, 0.7]^2
        m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                     {Vec2{0.01f, 0.02f}, Vec2{0.21f, 0.02f}, Vec2{0.21f, 0.22f}, Vec2{0.01f, 0.22f}});
        m.addPolygon({Vec3{2, 0, 0}, Vec3{3, 0, 0}, Vec3{3, 1, 0}, Vec3{2, 1, 0}},
                     {Vec2{0.50f, 0.50f}, Vec2{0.70f, 0.50f}, Vec2{0.70f, 0.70f}, Vec2{0.50f, 0.70f}});
        UvTopology topo;
        topo.build(m);

        // 4a) Vertex 吸附：移动 F0 的 UV 0..3，目标点接近 F1 的顶点 (0.5, 0.5)，应吸附到 (0.5, 0.5) 且不自吸附
        {
            SnapOptions opt;
            opt.targets = SnapVertex;
            opt.maxDistance = 0.05f;
            const SnapResult sr = computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.01f, 0.02f}, Vec2{0.47f, 0.46f}, opt);
            TEST_CHECK(sr.snapped);
            TEST_CHECK(sr.hitTarget == SnapVertex);
            TEST_CHECK(std::fabs(sr.snappedPoint.u - 0.50f) < 1e-5f);
            TEST_CHECK(std::fabs(sr.snappedPoint.v - 0.50f) < 1e-5f);

            // 自吸附防护：拖动自身顶点到自己附近（远离 F1），不应吸附到自身
            const SnapResult selfRes = computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.01f, 0.02f}, Vec2{0.005f, 0.005f}, opt);
            TEST_CHECK(!selfRes.snapped);
        }

        // 4b) Edge 吸附：靠近 F1 底边 (0.5..0.7, 0.5) 中点附近，应吸附到边上 (0.6, 0.5)
        {
            SnapOptions opt;
            opt.targets = SnapEdge;
            opt.maxDistance = 0.05f;
            const SnapResult sr = computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.10f, 0.10f}, Vec2{0.50f, 0.38f}, opt);
            TEST_CHECK(sr.snapped);
            TEST_CHECK(sr.hitTarget == SnapEdge);
            TEST_CHECK(std::fabs(sr.snappedPoint.u - 0.60f) < 1e-5f);
            TEST_CHECK(std::fabs(sr.snappedPoint.v - 0.50f) < 1e-5f);
        }

        // 4c) Face 吸附：靠近 F1 中心 (0.6, 0.6) 附近，应吸附到面中心 (0.6, 0.6)
        {
            SnapOptions opt;
            opt.targets = SnapFace;
            opt.maxDistance = 0.05f;
            const SnapResult sr = computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.10f, 0.10f}, Vec2{0.48f, 0.49f}, opt);
            TEST_CHECK(sr.snapped);
            TEST_CHECK(sr.hitTarget == SnapFace);
            TEST_CHECK(std::fabs(sr.snappedPoint.u - 0.60f) < 1e-5f);
            TEST_CHECK(std::fabs(sr.snappedPoint.v - 0.60f) < 1e-5f);
        }

        // 4d) Grid / Pixel 吸附（含面模式选区下直接生效）
        {
            Mesh gm = m;
            Selection sel;
            resetSelection(gm, topo, sel);
            sel.mode = SelMode::Face;
            sel.faces[0] = 1; // 仅选中 F0（故意不先调 syncSelectionMasks 验证兜底）
            const float gridStep = 1.0f / 64.0f;
            const ToolResult rg = snapUvs(gm, topo, sel, gridStep);
            TEST_CHECK(rg.ok && rg.changed > 0);
            for (std::uint32_t i = 0; i < 4; ++i) {
                TEST_CHECK(std::fabs(gm.uvs[i].u / gridStep - std::round(gm.uvs[i].u / gridStep)) < 1e-4f);
                TEST_CHECK(std::fabs(gm.uvs[i].v / gridStep - std::round(gm.uvs[i].v / gridStep)) < 1e-4f);
            }
            // F1 未选中，坐标保持原值
            TEST_CHECK(std::fabs(gm.uvs[4].u - 0.50f) < 1e-6f);

            const float pixStep = 1.0f / 512.0f;
            const ToolResult rp = snapUvs(gm, topo, sel, pixStep);
            TEST_CHECK(rp.ok);
            for (std::uint32_t i = 0; i < 4; ++i) {
                TEST_CHECK(std::fabs(gm.uvs[i].u / pixStep - std::round(gm.uvs[i].u / pixStep)) < 1e-4f);
            }
        }
    }

    // 5) 水平分布 / 垂直分布（≥2 壳、重叠壳、面/点选区模式均能正常位移）
    {
        // 5a) 2 个沿 U 重叠的壳（上下叠放）执行水平分布 → 应自动排开
        Mesh m2;
        m2.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                      {Vec2{0.0f, 0.0f}, Vec2{0.2f, 0.0f}, Vec2{0.2f, 0.2f}, Vec2{0.0f, 0.2f}});
        m2.addPolygon({Vec3{2, 0, 0}, Vec3{3, 0, 0}, Vec3{3, 1, 0}, Vec3{2, 1, 0}},
                      {Vec2{0.0f, 0.5f}, Vec2{0.2f, 0.5f}, Vec2{0.2f, 0.7f}, Vec2{0.0f, 0.7f}});
        UvTopology t2;
        t2.build(m2);
        Selection s2;
        resetSelection(m2, t2, s2);
        s2.mode = SelMode::Face;
        s2.faces[0] = 1;
        s2.faces[1] = 1;
        syncSelectionMasks(m2, t2, s2);
        const ToolResult du2 = distributeIslands(m2, t2, s2, true);
        TEST_CHECK(du2.ok);
        TEST_CHECK(du2.changed == 1);
        TEST_CHECK(m2.uvs[4].u > 0.21f); // 第二个壳已向右排开（无重叠）

        // 5b) 3 个沿 V 叠放的壳执行垂直分布 → 不再报错，单调递增排开
        Mesh m3;
        for (int i = 0; i < 3; ++i) {
            const float x0 = static_cast<float>(i) * 2.0f;
            m3.addPolygon({Vec3{x0, 0, 0}, Vec3{x0 + 1, 0, 0}, Vec3{x0 + 1, 1, 0}, Vec3{x0, 1, 0}},
                          {Vec2{0.1f * i, 0.0f}, Vec2{0.1f * i + 0.2f, 0.0f},
                           Vec2{0.1f * i + 0.2f, 0.2f}, Vec2{0.1f * i, 0.2f}});
        }
        UvTopology t3;
        t3.build(m3);
        Selection s3;
        syncSelectionMasks(m3, t3, s3);
        const ToolResult dv3 = distributeIslands(m3, t3, s3, false);
        TEST_CHECK(dv3.ok);
        TEST_CHECK(dv3.changed >= 2);
        TEST_CHECK(m3.uvs[4].v > m3.uvs[2].v + 0.01f);
        TEST_CHECK(m3.uvs[8].v > m3.uvs[6].v + 0.01f);
    }
}

void testBatch77UvCoreUpgrades()
{
    auto faceUvArea = [](const Mesh& m, std::uint32_t f) -> double {
        const Face& fc = m.faces[f];
        const Vec2& p0 = m.uvs[m.corners[fc.firstCorner].uv];
        double a2 = 0.0;
        for (std::uint32_t k = 1; k + 1 < fc.cornerCount; ++k) {
            const Vec2& pa = m.uvs[m.corners[fc.firstCorner + k].uv];
            const Vec2& pb = m.uvs[m.corners[fc.firstCorner + k + 1].uv];
            a2 += static_cast<double>(pa.u - p0.u) * static_cast<double>(pb.v - p0.v)
                - static_cast<double>(pa.v - p0.v) * static_cast<double>(pb.u - p0.u);
        }
        return 0.5 * std::fabs(a2);
    };

    // 1) 批量缝合不等长边（scaleToMatch=true, minScale=0.1, maxScale=10.0）
    {
        Mesh g = procedural::makeGrid(3, 1); // 3 个横向相邻四边形
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        std::vector<std::uint32_t> innerEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                innerEdges.push_back(e);
            }
        }
        TEST_CHECK(innerEdges.size() == 2);
        TEST_CHECK(splitAlongUvEdges(g, topo, innerEdges, &seams).ok);
        TEST_CHECK(topo.islandCount() == 3);

        // 制造 5:1 不等长接缝边：face 0 边长 1.0，face 1 边长 2.0，face 2 边长 0.4
        auto scaleAndShiftFace = [&](std::uint32_t f, float s, float ox, float oy) {
            const Face& fc = g.faces[f];
            const Vec2 p0 = g.uvs[g.corners[fc.firstCorner].uv];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                Vec2& uv = g.uvs[g.corners[fc.firstCorner + k].uv];
                uv.u = ox + (uv.u - p0.u) * s;
                uv.v = oy + (uv.v - p0.v) * s;
            }
        };
        scaleAndShiftFace(0, 1.0f, 0.0f, 0.0f);
        scaleAndShiftFace(1, 2.0f, 3.0f, 0.5f);
        scaleAndShiftFace(2, 0.4f, 6.0f, -0.5f);
        topo.build(g);

        // 收集全部 3D 共享边对应的 UV 边界边
        MeshTopology surf;
        surf.build(g);
        std::vector<std::uint32_t> seamEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1) continue;
            const Face& fc = g.faces[ue.faces[0]];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const Corner& ca = g.corners[fc.firstCorner + k];
                const Corner& cb = g.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
                if ((ca.uv == ue.a && cb.uv == ue.b) || (ca.uv == ue.b && cb.uv == ue.a)) {
                    const std::uint32_t e3 = surf.findEdge(ca.vertex, cb.vertex);
                    if (e3 != kInvalidIndex && surf.edge(e3).faces.size() == 2) {
                        seamEdges.push_back(e);
                    }
                }
            }
        }
        TEST_CHECK(seamEdges.size() == 4);

        MultiStitchOptions opt;
        opt.scaleToMatch = true;
        opt.minScale = 0.1;
        opt.maxScale = 10.0;
        const MultiStitchResult mr = multiStitchUv(g, topo, seamEdges, &seams, opt);
        TEST_CHECK(mr.ok);
        TEST_CHECK(mr.stitchedEdges == 2);
        TEST_CHECK(mr.mergedIslands == 2);
        TEST_CHECK(mr.scaledIslands >= 1);
        TEST_CHECK(topo.islandCount() == 1);
        // 缝合后 3 个面的 UV 面积应一致（均匹配最大锚点 face 1 的密度）
        const double a0 = faceUvArea(g, 0);
        const double a1 = faceUvArea(g, 1);
        const double a2 = faceUvArea(g, 2);
        TEST_CHECK(std::fabs(a0 - a1) < 1e-3);
        TEST_CHECK(std::fabs(a2 - a1) < 1e-3);
    }

    // 2 & 3) 单边移动并缝合：固定当前选中边所在壳（哪怕它是小壳），把对侧大壳移动并按像素密度缩放缝合过来
    {
        Mesh g = procedural::makeGrid(2, 1); // 2 个等大 3D 四边形共享中间边
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        std::uint32_t midEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                midEdge = e;
                break;
            }
        }
        TEST_CHECK(splitAlongUvEdges(g, topo, {midEdge}, &seams).ok);
        TEST_CHECK(topo.islandCount() == 2);

        // face 0 为小壳（0.5x 缩放，固定在 [0,0.25]x[0,0.5]），face 1 为大壳（2.0x 缩放，平移到远端）
        std::vector<Vec2> face0Before;
        for (std::uint32_t k = 0; k < g.faces[0].cornerCount; ++k) {
            Vec2& uv = g.uvs[g.corners[g.faces[0].firstCorner + k].uv];
            uv.u *= 0.5f;
            uv.v *= 0.5f;
            face0Before.push_back(uv);
        }
        for (std::uint32_t k = 0; k < g.faces[1].cornerCount; ++k) {
            Vec2& uv = g.uvs[g.corners[g.faces[1].firstCorner + k].uv];
            uv.u = 3.0f + (uv.u - 0.5f) * 2.0f;
            uv.v = 1.0f + uv.v * 2.0f;
        }
        topo.build(g);

        // 找到属于小壳 face 0 的那条共享 3D 边的 UV 边界边
        MeshTopology surf;
        surf.build(g);
        std::uint32_t smallShellSeamEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1 || ue.faces[0] != 0) continue;
            const Face& fc = g.faces[0];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const Corner& ca = g.corners[fc.firstCorner + k];
                const Corner& cb = g.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
                if ((ca.uv == ue.a && cb.uv == ue.b) || (ca.uv == ue.b && cb.uv == ue.a)) {
                    const std::uint32_t e3 = surf.findEdge(ca.vertex, cb.vertex);
                    if (e3 != kInvalidIndex && surf.edge(e3).faces.size() == 2) {
                        smallShellSeamEdge = e;
                    }
                }
            }
        }
        TEST_CHECK(smallShellSeamEdge != kInvalidIndex);

        const StitchResult sr = moveAndStitchSelectedEdges(g, topo, {smallShellSeamEdge}, &seams);
        TEST_CHECK(sr.ok);
        TEST_CHECK(sr.stitchedEdges == 1);
        TEST_CHECK(topo.islandCount() == 1);
        TEST_CHECK(std::fabs(sr.scaleFactor - 0.25f) < 1e-3f);
        // face 0（当前选中边所在的小壳）必须原地不动
        for (std::uint32_t k = 0; k < g.faces[0].cornerCount; ++k) {
            const Vec2 uv = g.uvs[g.corners[g.faces[0].firstCorner + k].uv];
            TEST_CHECK(std::fabs(uv.u - face0Before[k].u) < 1e-4f);
            TEST_CHECK(std::fabs(uv.v - face0Before[k].v) < 1e-4f);
        }
        // face 1 已被等比缩放过来，两个 3D 等大面缝合后 UV 面积（像素密度）完全一致
        const double area0 = faceUvArea(g, 0);
        const double area1 = faceUvArea(g, 1);
        TEST_CHECK(std::fabs(area0 - area1) < 1e-4);
    }

    // 4) 合并碎壳：1 大壳 + 10 碎壳场景不再误报 no small shells；无碎壳时报错包含壳数与阈值信息
    {
        Mesh m;
        // 1 个大壳（面积 1.0）
        m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                     {Vec2{0, 0}, Vec2{1, 0}, Vec2{1, 1}, Vec2{0, 1}});
        // 10 个独立碎壳（每个面积 0.09 < 0.35 * 1.0，但 > 0.35 * avgArea=0.060）
        for (int i = 0; i < 10; ++i) {
            const float x0 = 2.0f + static_cast<float>(i) * 0.5f;
            m.addPolygon({Vec3{x0, 0, 0}, Vec3{x0 + 0.3f, 0, 0}, Vec3{x0 + 0.3f, 0.3f, 0}, Vec3{x0, 0.3f, 0}},
                         {Vec2{x0, 0}, Vec2{x0 + 0.3f, 0}, Vec2{x0 + 0.3f, 0.3f}, Vec2{x0, 0.3f}});
        }
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        const ToolResult r = mergeSmallShells(m, topo, sel, 0.35f);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 10);

        // 两个等大壳：无碎壳，应返回包含壳数与阈值信息的清晰错误提示
        Mesh eq;
        eq.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                      {Vec2{0, 0}, Vec2{1, 0}, Vec2{1, 1}, Vec2{0, 1}});
        eq.addPolygon({Vec3{2, 0, 0}, Vec3{3, 0, 0}, Vec3{3, 1, 0}, Vec3{2, 1, 0}},
                      {Vec2{2, 0}, Vec2{3, 0}, Vec2{3, 1}, Vec2{2, 1}});
        UvTopology eqTopo;
        eqTopo.build(eq);
        Selection eqSel;
        syncSelectionMasks(eq, eqTopo, eqSel);
        const ToolResult rEq = mergeSmallShells(eq, eqTopo, eqSel, 0.35f);
        TEST_CHECK(!rEq.ok);
        TEST_CHECK(rEq.error.find("35%") != std::string::npos);
        TEST_CHECK(rEq.error.find("100.0%") != std::string::npos);
    }

    // 5) 网格数吸附（snapUvsToGrid）：对齐 16/32/64/128/256/512/1024 细分数
    {
        for (const int subdiv : {16, 32, 64, 128, 256, 512, 1024}) {
            Mesh m;
            m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                         {Vec2{0.1234f, 0.2345f}, Vec2{0.6789f, 0.3456f},
                          Vec2{0.7891f, 0.8765f}, Vec2{0.0123f, 0.9111f}});
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = snapUvsToGrid(m, topo, sel, subdiv);
            TEST_CHECK(r.ok);
            for (const Vec2& p : m.uvs) {
                const double su = static_cast<double>(p.u) * subdiv;
                const double sv = static_cast<double>(p.v) * subdiv;
                TEST_CHECK(std::fabs(su - std::round(su)) < 1e-4);
                TEST_CHECK(std::fabs(sv - std::round(sv)) < 1e-4);
            }
        }
    }

    // 6) 一键摆正 / 水平摆正 / 垂直摆正规则升级
    {
        auto rotVec = [](Vec2 p, float deg) -> Vec2 {
            const float rad = deg * 3.14159265358979323846f / 180.0f;
            const float c = std::cos(rad);
            const float s = std::sin(rad);
            return Vec2{c * p.u - s * p.v, s * p.u + c * p.v};
        };

        // 6a) 一键摆正（OrientAxis::Auto）：倾斜矩形最底部边沿水平方向摆正且保持在下方
        {
            Mesh m;
            // 宽 4 高 1 矩形，整体逆时针倾斜 25°
            const std::vector<Vec2> uvs = {
                rotVec({0.0f, 0.0f}, 25.0f), rotVec({4.0f, 0.0f}, 25.0f),
                rotVec({4.0f, 1.0f}, 25.0f), rotVec({0.0f, 1.0f}, 25.0f)
            };
            m.addPolygon({Vec3{0, 0, 0}, Vec3{4, 0, 0}, Vec3{4, 1, 0}, Vec3{0, 1, 0}}, uvs);
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = orientIslands(m, topo, sel, OrientAxis::Auto);
            TEST_CHECK(r.ok && r.changed == 1);
            // 底边 (0-1) 变为水平且位于顶边 (2-3) 下方
            TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 1e-3f);
            TEST_CHECK(m.uvs[0].v < m.uvs[2].v - 0.5f);
        }

        // 6b) 水平摆正（OrientAxis::U）：倒置直角梯形（顶边长 6、底边长 4、左侧直角边长 3）→ 最长直角边(长 6)水平且位于下方
        {
            Mesh m;
            // 顶边 (2-3) 长 6 在 v=3，底边 (0-1) 长 4 在 v=0，左边 (0-3) 垂直构成直角
            m.addPolygon({Vec3{0, 0, 0}, Vec3{4, 0, 0}, Vec3{6, 3, 0}, Vec3{0, 3, 0}},
                         {Vec2{0, 0}, Vec2{4, 0}, Vec2{6, 3}, Vec2{0, 3}});
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = orientIslands(m, topo, sel, OrientAxis::U);
            TEST_CHECK(r.ok && r.changed == 1);
            // 原顶边 (2-3, 长 6) 摆正后仍水平且翻到下方（v 小于原底边 0-1）
            TEST_CHECK(std::fabs(m.uvs[3].v - m.uvs[2].v) < 1e-3f);
            TEST_CHECK(m.uvs[2].v < m.uvs[0].v - 1.0f);
        }

        // 6c) 水平摆正（OrientAxis::U）直角边优先于更长斜边：3-4-5 直角三角形，选长 4 直角边（非长 5 斜边）水平且在下方
        {
            Mesh m;
            const std::vector<Vec2> uvs = {
                rotVec({0.0f, 0.0f}, 33.0f), // 直角顶点
                rotVec({4.0f, 0.0f}, 33.0f), // 长 4 直角边终点
                rotVec({0.0f, 3.0f}, 33.0f)  // 长 3 直角边终点（斜边 1-2 长 5）
            };
            m.addPolygon({Vec3{0, 0, 0}, Vec3{4, 0, 0}, Vec3{0, 3, 0}}, uvs);
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = orientIslands(m, topo, sel, OrientAxis::U);
            TEST_CHECK(r.ok && r.changed == 1);
            // 长 4 直角边 (0-1) 水平且位于顶点 2 下方
            TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 1e-3f);
            TEST_CHECK(m.uvs[0].v < m.uvs[2].v - 1.0f);
        }

        // 6d) 垂直摆正（OrientAxis::V）：3-4-5 直角三角形选长 4 直角边（非长 5 斜边）垂直对齐
        {
            Mesh m;
            const std::vector<Vec2> uvs = {
                rotVec({0.0f, 0.0f}, 20.0f),
                rotVec({4.0f, 0.0f}, 20.0f),
                rotVec({0.0f, 3.0f}, 20.0f)
            };
            m.addPolygon({Vec3{0, 0, 0}, Vec3{4, 0, 0}, Vec3{0, 3, 0}}, uvs);
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = orientIslands(m, topo, sel, OrientAxis::V);
            TEST_CHECK(r.ok && r.changed == 1);
            // 长 4 直角边 (0-1) 变为垂直
            TEST_CHECK(std::fabs(m.uvs[1].u - m.uvs[0].u) < 1e-3f);
        }

        // 6e) 无直角边回退最长边：钝角三角形（内角约 33.7° / 20.3° / 126.0°，无 90° 角）水平摆正选最长边且置于下方
        {
            Mesh m;
            // (0,0), (4.2, 0), (1.5, 1.0) 无 90° 角，最长边为 (0-1) 长 4.2；先旋转 150° 使其在上方且倾斜
            const std::vector<Vec2> uvs = {
                rotVec({0.0f, 0.0f}, 150.0f),
                rotVec({4.2f, 0.0f}, 150.0f),
                rotVec({1.5f, 1.0f}, 150.0f)
            };
            m.addPolygon({Vec3{0, 0, 0}, Vec3{4.2f, 0, 0}, Vec3{1.5f, 1.0f, 0}}, uvs);
            UvTopology topo;
            topo.build(m);
            Selection sel;
            syncSelectionMasks(m, topo, sel);
            const ToolResult r = orientIslands(m, topo, sel, OrientAxis::U);
            TEST_CHECK(r.ok && r.changed == 1);
            // 最长边 (0-1) 水平且位于顶点 2 下方
            TEST_CHECK(std::fabs(m.uvs[1].v - m.uvs[0].v) < 1e-3f);
            TEST_CHECK(m.uvs[0].v < m.uvs[2].v - 0.5f);
        }
    }
}

void testBatch78MultiStitchAnchor()
{
    auto faceUvArea = [](const Mesh& m, std::uint32_t fi) -> double {
        const Face& f = m.faces[fi];
        if (f.cornerCount < 3) return 0.0;
        const Vec2& p0 = m.uvs[m.corners[f.firstCorner].uv];
        double area = 0.0;
        for (std::uint32_t k = 1; k + 1 < f.cornerCount; ++k) {
            const Vec2& p1 = m.uvs[m.corners[f.firstCorner + k].uv];
            const Vec2& p2 = m.uvs[m.corners[f.firstCorner + k + 1].uv];
            area += 0.5 * (static_cast<double>(p1.u - p0.u) * static_cast<double>(p2.v - p0.v) -
                           static_cast<double>(p2.u - p0.u) * static_cast<double>(p1.v - p0.v));
        }
        return std::fabs(area);
    };

    // 1) 仅选小壳一侧边（2 条相邻接缝边）：固定小壳不动，将对侧大壳移动并等比缩放过来
    {
        Mesh g = procedural::makeGrid(2, 2); // 左侧 2 个面 (0, 2) 为小壳，右侧 2 个面 (1, 3) 为大壳
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        // 沿 u = 0.5 的 2 条中间边切开为左右两个壳
        std::vector<std::uint32_t> midEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() == 2) {
                const float ua = g.uvs[ue.a].u;
                const float ub = g.uvs[ue.b].u;
                if (std::fabs(ua - 0.5f) < 1e-4f && std::fabs(ub - 0.5f) < 1e-4f) {
                    midEdges.push_back(e);
                }
            }
        }
        TEST_CHECK(midEdges.size() == 2);
        TEST_CHECK(splitAlongUvEdges(g, topo, midEdges, &seams).ok);
        TEST_CHECK(topo.islandCount() == 2);

        const std::uint32_t smallIsland = topo.faceIsland(0);
        const std::uint32_t largeIsland = topo.faceIsland(1);
        TEST_CHECK(smallIsland != largeIsland);

        // 小壳缩小 0.5x，大壳放大 2.0x 并平移到远端
        std::vector<std::uint8_t> scaled(g.uvs.size(), 0);
        for (std::uint32_t f = 0; f < g.faces.size(); ++f) {
            const bool isSmall = (topo.faceIsland(f) == smallIsland);
            const Face& fc = g.faces[f];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t u = g.corners[fc.firstCorner + k].uv;
                if (scaled[u]) continue;
                scaled[u] = 1;
                if (isSmall) {
                    g.uvs[u].u *= 0.5f;
                    g.uvs[u].v *= 0.5f;
                } else {
                    g.uvs[u].u = 4.0f + (g.uvs[u].u - 0.5f) * 2.0f;
                    g.uvs[u].v = 2.0f + g.uvs[u].v * 2.0f;
                }
            }
        }
        const double smallAreaBefore = faceUvArea(g, 0);
        const double largeAreaBefore = faceUvArea(g, 1);
        TEST_CHECK(largeAreaBefore > smallAreaBefore * 10.0);

        std::vector<Vec2> smallFace0Before;
        for (std::uint32_t k = 0; k < g.faces[0].cornerCount; ++k) {
            smallFace0Before.push_back(g.uvs[g.corners[g.faces[0].firstCorner + k].uv]);
        }

        // 仅选中属于 smallIsland 的接缝边（2 条）
        MeshTopology surf;
        surf.build(g);
        std::vector<std::uint32_t> onlySmallSeamEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1 || topo.faceIsland(ue.faces[0]) != smallIsland) continue;
            const Face& fc = g.faces[ue.faces[0]];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const Corner& ca = g.corners[fc.firstCorner + k];
                const Corner& cb = g.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
                if ((ca.uv == ue.a && cb.uv == ue.b) || (ca.uv == ue.b && cb.uv == ue.a)) {
                    const std::uint32_t e3 = surf.findEdge(ca.vertex, cb.vertex);
                    if (e3 != kInvalidIndex && surf.edge(e3).faces.size() == 2) {
                        onlySmallSeamEdges.push_back(e);
                    }
                }
            }
        }
        TEST_CHECK(onlySmallSeamEdges.size() == 2);

        MultiStitchOptions opt;
        opt.scaleToMatch = true;
        opt.minScale = 0.1;
        opt.maxScale = 10.0;
        const MultiStitchResult mr = multiStitchUv(g, topo, onlySmallSeamEdges, &seams, opt);
        TEST_CHECK(mr.ok);
        TEST_CHECK(mr.stitchedEdges == 2);
        TEST_CHECK(mr.mergedIslands == 1);
        TEST_CHECK(mr.scaledIslands == 1);
        TEST_CHECK(topo.islandCount() == 1);
        // 小壳原地不动
        for (std::uint32_t k = 0; k < g.faces[0].cornerCount; ++k) {
            const Vec2 after = g.uvs[g.corners[g.faces[0].firstCorner + k].uv];
            TEST_CHECK(std::fabs(after.u - smallFace0Before[k].u) < 1e-4f);
            TEST_CHECK(std::fabs(after.v - smallFace0Before[k].v) < 1e-4f);
        }
        // 大壳被缩放到与小壳面积一致
        TEST_CHECK(std::fabs(faceUvArea(g, 1) - smallAreaBefore) < 1e-3);
    }

    // 2) 两侧边都在选中集合内（框选接缝两侧）：回退到面积较大壳不动，小壳缩放移向大壳
    {
        Mesh g = procedural::makeGrid(2, 2);
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        std::vector<std::uint32_t> midEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() == 2) {
                const float ua = g.uvs[ue.a].u;
                const float ub = g.uvs[ue.b].u;
                if (std::fabs(ua - 0.5f) < 1e-4f && std::fabs(ub - 0.5f) < 1e-4f) {
                    midEdges.push_back(e);
                }
            }
        }
        TEST_CHECK(splitAlongUvEdges(g, topo, midEdges, &seams).ok);
        const std::uint32_t smallIsland = topo.faceIsland(0);
        std::vector<std::uint8_t> scaled(g.uvs.size(), 0);
        for (std::uint32_t f = 0; f < g.faces.size(); ++f) {
            const bool isSmall = (topo.faceIsland(f) == smallIsland);
            const Face& fc = g.faces[f];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const std::uint32_t u = g.corners[fc.firstCorner + k].uv;
                if (scaled[u]) continue;
                scaled[u] = 1;
                if (isSmall) {
                    g.uvs[u].u *= 0.5f;
                    g.uvs[u].v *= 0.5f;
                } else {
                    g.uvs[u].u = 4.0f + (g.uvs[u].u - 0.5f) * 2.0f;
                    g.uvs[u].v = 2.0f + g.uvs[u].v * 2.0f;
                }
            }
        }
        const double largeAreaBefore = faceUvArea(g, 1);
        std::vector<Vec2> largeFace1Before;
        for (std::uint32_t k = 0; k < g.faces[1].cornerCount; ++k) {
            largeFace1Before.push_back(g.uvs[g.corners[g.faces[1].firstCorner + k].uv]);
        }

        MeshTopology surf;
        surf.build(g);
        std::vector<std::uint32_t> bothSeamEdges;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1) continue;
            const Face& fc = g.faces[ue.faces[0]];
            for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                const Corner& ca = g.corners[fc.firstCorner + k];
                const Corner& cb = g.corners[fc.firstCorner + (k + 1) % fc.cornerCount];
                if ((ca.uv == ue.a && cb.uv == ue.b) || (ca.uv == ue.b && cb.uv == ue.a)) {
                    const std::uint32_t e3 = surf.findEdge(ca.vertex, cb.vertex);
                    if (e3 != kInvalidIndex && surf.edge(e3).faces.size() == 2) {
                        bothSeamEdges.push_back(e);
                    }
                }
            }
        }
        TEST_CHECK(bothSeamEdges.size() == 4);

        MultiStitchOptions opt;
        opt.scaleToMatch = true;
        opt.minScale = 0.1;
        opt.maxScale = 10.0;
        const MultiStitchResult mr = multiStitchUv(g, topo, bothSeamEdges, &seams, opt);
        TEST_CHECK(mr.ok);
        TEST_CHECK(mr.stitchedEdges == 2);
        TEST_CHECK(mr.mergedIslands == 1);
        TEST_CHECK(topo.islandCount() == 1);
        // 大壳原地不动
        for (std::uint32_t k = 0; k < g.faces[1].cornerCount; ++k) {
            const Vec2 after = g.uvs[g.corners[g.faces[1].firstCorner + k].uv];
            TEST_CHECK(std::fabs(after.u - largeFace1Before[k].u) < 1e-4f);
            TEST_CHECK(std::fabs(after.v - largeFace1Before[k].v) < 1e-4f);
        }
        // 小壳被放大到与大壳面积一致
        TEST_CHECK(std::fabs(faceUvArea(g, 0) - largeAreaBefore) < 1e-3);
    }
}

void testBatch87MayaHotboxBatch1Tools()
{
    auto makeQuadIsland = [](Mesh& m, float cx, float cy, float w, float h, float rotDeg, float zOff) {
        const float rad = rotDeg * 3.14159265358979323846f / 180.0f;
        const float cs = std::cos(rad);
        const float sn = std::sin(rad);
        const float hw = 0.5f * w;
        const float hh = 0.5f * h;
        const Vec2 local[4] = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
        std::vector<Vec3> pos;
        std::vector<Vec2> uvs;
        for (int i = 0; i < 4; ++i) {
            pos.push_back(Vec3{local[i].u, local[i].v, zOff});
            uvs.push_back(Vec2{cx + local[i].u * cs - local[i].v * sn,
                               cy + local[i].u * sn + local[i].v * cs});
        }
        m.addPolygon(pos, uvs);
    };

    auto islandBox = [](const Mesh& m, const UvTopology& topo, std::uint32_t isl,
                        float& minU, float& maxU, float& minV, float& maxV) {
        minU = minV = 1e9f;
        maxU = maxV = -1e9f;
        for (std::uint32_t uv = 0; uv < m.uvs.size(); ++uv) {
            if (topo.vertexIsland(uv) == isl) {
                minU = std::min(minU, m.uvs[uv].u);
                maxU = std::max(maxU, m.uvs[uv].u);
                minV = std::min(minV, m.uvs[uv].v);
                maxV = std::max(maxV, m.uvs[uv].v);
            }
        }
    };

    // 1) invert_pin 往返一致性（部分选区 + 空选区全量）
    {
        Mesh m = procedural::makeGrid(2, 2);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        sel.mode = SelMode::Vertex;
        std::vector<std::uint8_t> pinned(m.uvs.size(), 0);
        pinned[0] = 1;
        pinned[2] = 1;
        const std::vector<std::uint8_t> orig = pinned;

        // 部分选区：选中 0, 1, 2
        sel.verts[0] = 1;
        sel.verts[1] = 1;
        sel.verts[2] = 1;
        const ToolResult r1 = invertPinnedUvs(m, topo, sel, pinned);
        TEST_CHECK(r1.ok && r1.changed == 3);
        TEST_CHECK(pinned[0] == 0 && pinned[1] == 1 && pinned[2] == 0 && pinned[3] == 0);
        const ToolResult r2 = invertPinnedUvs(m, topo, sel, pinned);
        TEST_CHECK(r2.ok && r2.changed == 3);
        TEST_CHECK(pinned == orig);

        // 空选区：对全部 UV 反转两次恢复原样
        std::fill(sel.verts.begin(), sel.verts.end(), 0);
        const ToolResult r3 = invertPinnedUvs(m, topo, sel, pinned);
        TEST_CHECK(r3.ok && r3.changed == static_cast<int>(m.uvs.size()));
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(pinned[i] == (orig[i] ? 0 : 1));
        }
        const ToolResult r4 = invertPinnedUvs(m, topo, sel, pinned);
        TEST_CHECK(r4.ok && pinned == orig);
    }

    // 2) gather_shells 收敛（整体包围盒收缩 + 中心距离收敛 + 保留尺寸/旋转）
    {
        Mesh m;
        makeQuadIsland(m, 0.0f, 0.0f, 0.3f, 0.2f, 25.0f, 0.0f);
        makeQuadIsland(m, 4.0f, 0.0f, 0.25f, 0.25f, 0.0f, 1.0f);
        makeQuadIsland(m, 8.0f, 5.0f, 0.4f, 0.15f, -35.0f, 2.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);
        TEST_CHECK(topo.islandCount() == 3);

        auto overallSpan = [&](float& spanU, float& spanV) {
            float minU = 1e9f, maxU = -1e9f, minV = 1e9f, maxV = -1e9f;
            for (const Vec2& p : m.uvs) {
                minU = std::min(minU, p.u);
                maxU = std::max(maxU, p.u);
                minV = std::min(minV, p.v);
                maxV = std::max(maxV, p.v);
            }
            spanU = maxU - minU;
            spanV = maxV - minV;
        };
        float beforeSpanU = 0.0f, beforeSpanV = 0.0f;
        overallSpan(beforeSpanU, beforeSpanV);
        const Vec2 edge0Before = m.uvs[1] - m.uvs[0]; // 验证旋转与长度完全保留

        const ToolResult r = gatherShells(m, topo, sel);
        TEST_CHECK(r.ok && r.islands == 3 && r.changed >= 2);
        float afterSpanU = 0.0f, afterSpanV = 0.0f;
        overallSpan(afterSpanU, afterSpanV);
        TEST_CHECK(afterSpanU < beforeSpanU * 0.3f);
        TEST_CHECK(afterSpanV < beforeSpanV * 0.3f);

        const Vec2 edge0After = m.uvs[1] - m.uvs[0];
        TEST_CHECK(std::fabs(edge0After.u - edge0Before.u) < 1e-5f);
        TEST_CHECK(std::fabs(edge0After.v - edge0Before.v) < 1e-5f);
    }

    // 3) stack_orient_shells 朝向与重合
    {
        Mesh m;
        makeQuadIsland(m, 0.2f, 0.2f, 0.6f, 0.2f, 33.0f, 0.0f);
        makeQuadIsland(m, 2.5f, 1.8f, 0.5f, 0.25f, -40.0f, 1.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = stackAndOrientShells(m, topo, sel);
        TEST_CHECK(r.ok && r.islands == 2);
        for (std::uint32_t isl = 0; isl < 2; ++isl) {
            float minU = 0.0f, maxU = 0.0f, minV = 0.0f, maxV = 0.0f;
            islandBox(m, topo, isl, minU, maxU, minV, maxV);
            TEST_CHECK(std::fabs(minU - 0.0f) < 1e-4f);
            TEST_CHECK(std::fabs(maxU - 1.0f) < 1e-4f);
            TEST_CHECK(std::fabs(minV - 0.0f) < 1e-4f);
            TEST_CHECK(std::fabs(maxV - 1.0f) < 1e-4f);
            // 验证底边已基本水平（轴对齐）
            const std::uint32_t base = isl * 4;
            const Vec2 e0 = m.uvs[base + 1] - m.uvs[base];
            const Vec2 e1 = m.uvs[base + 2] - m.uvs[base + 1];
            const bool aligned = (std::fabs(e0.v) < 1e-3f || std::fabs(e0.u) < 1e-3f)
                              && (std::fabs(e1.v) < 1e-3f || std::fabs(e1.u) < 1e-3f);
            TEST_CHECK(aligned);
        }
    }

    // 4) unstack_shells 分离（重叠壳被摊开且无重叠，保留尺寸；不重叠壳不动）
    {
        Mesh m;
        makeQuadIsland(m, 0.5f, 0.5f, 0.4f, 0.3f, 0.0f, 0.0f);
        makeQuadIsland(m, 0.51f, 0.49f, 0.4f, 0.3f, 0.0f, 1.0f);
        makeQuadIsland(m, 0.5f, 0.5f, 0.4f, 0.3f, 0.0f, 2.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = unstackShells(m, topo, sel, 0.02f);
        TEST_CHECK(r.ok && r.islands == 3 && r.changed >= 2);
        // 任意两个壳包围盒不再重叠，且尺寸保持 0.4 x 0.3
        for (std::uint32_t i = 0; i < 3; ++i) {
            float minUi, maxUi, minVi, maxVi;
            islandBox(m, topo, i, minUi, maxUi, minVi, maxVi);
            TEST_CHECK(std::fabs((maxUi - minUi) - 0.4f) < 1e-4f);
            TEST_CHECK(std::fabs((maxVi - minVi) - 0.3f) < 1e-4f);
            for (std::uint32_t j = i + 1; j < 3; ++j) {
                float minUj, maxUj, minVj, maxVj;
                islandBox(m, topo, j, minUj, maxUj, minVj, maxVj);
                const float ovU = std::min(maxUi, maxUj) - std::max(minUi, minUj);
                const float ovV = std::min(maxVi, maxVj) - std::max(minVi, minVj);
                TEST_CHECK(!(ovU > 1e-4f && ovV > 1e-4f));
            }
        }
        // 已分离状态下再次调用应无改动
        const ToolResult rAgain = unstackShells(m, topo, sel, 0.02f);
        TEST_CHECK(rAgain.ok && rAgain.changed == 0);
    }

    // 5) randomize_shells 发生变化且无 NaN（并验证确定性复现与位移受控）
    {
        Mesh m;
        makeQuadIsland(m, 0.25f, 0.25f, 0.2f, 0.2f, 0.0f, 0.0f);
        makeQuadIsland(m, 0.75f, 0.75f, 0.2f, 0.2f, 0.0f, 1.0f);
        Mesh mCopy = m;
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);

        const std::vector<Vec2> before = m.uvs;
        const ToolResult r = randomizeShells(m, topo, sel, 0.08f, 12.0f, 12345u);
        TEST_CHECK(r.ok && r.islands == 2 && r.changed == 2);
        bool anyChanged = false;
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(std::isfinite(m.uvs[i].u) && std::isfinite(m.uvs[i].v));
            const float dist = std::hypot(m.uvs[i].u - before[i].u, m.uvs[i].v - before[i].v);
            if (dist > 1e-4f) {
                anyChanged = true;
            }
            // 控制幅度避免飞出视野
            TEST_CHECK(dist < 0.5f);
        }
        TEST_CHECK(anyChanged);

        // 同种子严格可复现
        UvTopology topo2;
        topo2.build(mCopy);
        Selection sel2;
        syncSelectionMasks(mCopy, topo2, sel2);
        const ToolResult r2 = randomizeShells(mCopy, topo2, sel2, 0.08f, 12.0f, 12345u);
        TEST_CHECK(r2.ok);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(std::fabs(m.uvs[i].u - mCopy.uvs[i].u) < 1e-6f);
            TEST_CHECK(std::fabs(m.uvs[i].v - mCopy.uvs[i].v) < 1e-6f);
        }
    }
}

void testBatch88MayaHotboxBatch2Tools()
{
    muftest::beginSection("Batch 88 Maya Hotbox Batch 2 tools (straighten_border/stack_similar/cycle_uvs/measure_pixel)");

    auto makeQuadIsland = [](Mesh& m, float cx, float cy, float w, float h, float rotDeg, float z3d,
                             float scale3d = 1.0f) {
        const float hw = 0.5f * w;
        const float hh = 0.5f * h;
        const float rad = rotDeg * 3.14159265358979323846f / 180.0f;
        const float cs = std::cos(rad);
        const float sn = std::sin(rad);
        const Vec2 local[4] = {{-hw, -hh}, {hw, -hh}, {hw, hh}, {-hw, hh}};
        std::uint32_t vIdx[4];
        std::uint32_t uIdx[4];
        for (int k = 0; k < 4; ++k) {
            vIdx[k] = m.addPosition(Vec3{local[k].u * scale3d, local[k].v * scale3d, z3d});
            uIdx[k] = m.addUv(Vec2{cx + local[k].u * cs - local[k].v * sn,
                                   cy + local[k].u * sn + local[k].v * cs});
        }
        m.addFace(vIdx, uIdx, 4);
    };

    auto islandBox = [](const Mesh& m, const UvTopology& topo, std::uint32_t isl,
                        float& minU, float& maxU, float& minV, float& maxV) {
        minU = minV = 1e9f;
        maxU = maxV = -1e9f;
        for (std::uint32_t uv = 0; uv < m.uvs.size(); ++uv) {
            if (topo.vertexIsland(uv) == isl) {
                minU = std::min(minU, m.uvs[uv].u);
                maxU = std::max(maxU, m.uvs[uv].u);
                minV = std::min(minV, m.uvs[uv].v);
                maxV = std::max(maxV, m.uvs[uv].v);
            }
        }
    };

    // 1) straighten_border：3x3 网格边界波浪扰动后拉直，验证外边界共线、角点有序、无翻转、无 NaN
    {
        Mesh m;
        constexpr int N = 3; // 3x3 面，4x4 顶点
        auto vid = [&](int r, int c) -> std::uint32_t { return static_cast<std::uint32_t>(r * (N + 1) + c); };
        for (int r = 0; r <= N; ++r) {
            for (int c = 0; c <= N; ++c) {
                float u = static_cast<float>(c) / static_cast<float>(N);
                float v = static_cast<float>(r) / static_cast<float>(N);
                m.addPosition(Vec3{u, v, 0.0f});
                // 对外边界施加波浪扰动
                if (r == 0) v += (c == 1 ? 0.04f : (c == 2 ? -0.03f : 0.0f));
                if (r == N) v += (c == 1 ? -0.035f : (c == 2 ? 0.04f : 0.0f));
                if (c == 0) u += (r == 1 ? 0.03f : (r == 2 ? -0.025f : 0.0f));
                if (c == N) u += (r == 1 ? -0.03f : (r == 2 ? 0.035f : 0.0f));
                m.addUv(Vec2{u, v});
            }
        }
        for (int r = 0; r < N; ++r) {
            for (int c = 0; c < N; ++c) {
                const std::uint32_t quad[4] = {vid(r, c), vid(r, c + 1), vid(r + 1, c + 1), vid(r + 1, c)};
                m.addFace(quad, quad, 4);
            }
        }
        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = straightenBorder(m, topo, sel);
        TEST_CHECK(r.ok && r.islands == 1 && r.changed > 0);
        // 所有坐标有限
        for (const Vec2& p : m.uvs) {
            TEST_CHECK(std::isfinite(p.u) && std::isfinite(p.v));
        }
        // 四条外边界严格共线
        const float botV = m.uvs[vid(0, 0)].v;
        const float topV = m.uvs[vid(N, 0)].v;
        const float leftU = m.uvs[vid(0, 0)].u;
        const float rightU = m.uvs[vid(0, N)].u;
        for (int c = 0; c <= N; ++c) {
            TEST_CHECK(std::fabs(m.uvs[vid(0, c)].v - botV) < 1e-5f);
            TEST_CHECK(std::fabs(m.uvs[vid(N, c)].v - topV) < 1e-5f);
        }
        for (int rIdx = 0; rIdx <= N; ++rIdx) {
            TEST_CHECK(std::fabs(m.uvs[vid(rIdx, 0)].u - leftU) < 1e-5f);
            TEST_CHECK(std::fabs(m.uvs[vid(rIdx, N)].u - rightU) < 1e-5f);
        }
        // 角点与边界点顺序不翻转
        for (int c = 0; c < N; ++c) {
            TEST_CHECK(m.uvs[vid(0, c)].u < m.uvs[vid(0, c + 1)].u);
            TEST_CHECK(m.uvs[vid(N, c)].u < m.uvs[vid(N, c + 1)].u);
        }
        for (int rIdx = 0; rIdx < N; ++rIdx) {
            TEST_CHECK(m.uvs[vid(rIdx, 0)].v < m.uvs[vid(rIdx + 1, 0)].v);
            TEST_CHECK(m.uvs[vid(rIdx, N)].v < m.uvs[vid(rIdx + 1, N)].v);
        }
        // 所有面有符号面积仍为正（无翻转）
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            const Face& face = m.faces[f];
            double area2 = 0.0;
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const Vec2& a = m.uvs[m.corners[face.firstCorner + k].uv];
                const Vec2& b = m.uvs[m.corners[face.firstCorner + ((k + 1) % face.cornerCount)].uv];
                area2 += static_cast<double>(a.u) * b.v - static_cast<double>(b.u) * a.v;
            }
            TEST_CHECK(area2 > 1e-5);
        }
    }

    // 2) stack_similar_shells：2 个相似矩形壳（其中一个旋转 90°）应重合，第 3 个异形三角壳保持不动
    {
        Mesh m;
        // 壳 0：水平矩形 0.4 x 0.2，中心 (0.25, 0.25)
        makeQuadIsland(m, 0.25f, 0.25f, 0.4f, 0.2f, 0.0f, 0.0f, 1.0f);
        // 壳 1：与壳 0 拓扑与 3D 面积相同，但旋转 90° 且平移至 (1.5, 1.2)
        makeQuadIsland(m, 1.50f, 1.20f, 0.4f, 0.2f, 90.0f, 2.0f, 1.0f);
        // 壳 2：异形三角形壳（不同拓扑），放在 (3.0, 3.0)
        std::uint32_t tv[3];
        std::uint32_t tu[3];
        tv[0] = m.addPosition(Vec3{0.0f, 0.0f, 5.0f});
        tv[1] = m.addPosition(Vec3{0.6f, 0.0f, 5.0f});
        tv[2] = m.addPosition(Vec3{0.2f, 0.5f, 5.0f});
        tu[0] = m.addUv(Vec2{3.0f, 3.0f});
        tu[1] = m.addUv(Vec2{3.6f, 3.0f});
        tu[2] = m.addUv(Vec2{3.2f, 3.5f});
        m.addFace(tv, tu, 3);

        const Vec2 triBefore[3] = {m.uvs[tu[0]], m.uvs[tu[1]], m.uvs[tu[2]]};

        UvTopology topo;
        topo.build(m);
        Selection sel;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = stackSimilarShells(m, topo, sel, 0.10f);
        TEST_CHECK(r.ok && r.islands == 2 && r.changed == 1);

        // 壳 0 与壳 1 包围盒重合
        float minU0, maxU0, minV0, maxV0;
        float minU1, maxU1, minV1, maxV1;
        islandBox(m, topo, 0, minU0, maxU0, minV0, maxV0);
        islandBox(m, topo, 1, minU1, maxU1, minV1, maxV1);
        TEST_CHECK(std::fabs(minU0 - minU1) < 1e-4f);
        TEST_CHECK(std::fabs(maxU0 - maxU1) < 1e-4f);
        TEST_CHECK(std::fabs(minV0 - minV1) < 1e-4f);
        TEST_CHECK(std::fabs(maxV0 - maxV1) < 1e-4f);

        // 异形三角壳 2 逐位未动
        for (int k = 0; k < 3; ++k) {
            TEST_CHECK(m.uvs[tu[k]].u == triBefore[k].u && m.uvs[tu[k]].v == triBefore[k].v);
        }
    }

    // 3) cycle_uvs：面模式下四边形连点 4 次完整复原，且几何顶点顺序始终不变
    {
        Mesh m;
        makeQuadIsland(m, 0.5f, 0.5f, 0.4f, 0.4f, 0.0f, 0.0f);
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces.assign(m.faces.size(), 1);
        syncSelectionMasks(m, topo, sel);

        const std::uint32_t origVerts[4] = {
            m.corners[0].vertex, m.corners[1].vertex, m.corners[2].vertex, m.corners[3].vertex};
        const std::uint32_t origUvs[4] = {
            m.corners[0].uv, m.corners[1].uv, m.corners[2].uv, m.corners[3].uv};

        // 第 1 次：[u0,u1,u2,u3] -> [u1,u2,u3,u0]
        const ToolResult r1 = cycleUvs(m, topo, sel);
        TEST_CHECK(r1.ok && r1.changed == 1 && r1.islands == 1);
        TEST_CHECK(m.corners[0].uv == origUvs[1] && m.corners[1].uv == origUvs[2]
                   && m.corners[2].uv == origUvs[3] && m.corners[3].uv == origUvs[0]);
        for (int k = 0; k < 4; ++k) {
            TEST_CHECK(m.corners[k].vertex == origVerts[k]);
        }

        // 第 2、3、4 次后复原
        TEST_CHECK(cycleUvs(m, topo, sel).ok);
        TEST_CHECK(cycleUvs(m, topo, sel).ok);
        TEST_CHECK(cycleUvs(m, topo, sel).ok);
        for (int k = 0; k < 4; ++k) {
            TEST_CHECK(m.corners[k].uv == origUvs[k]);
            TEST_CHECK(m.corners[k].vertex == origVerts[k]);
        }

        // 非面模式应拒绝且不修改数据
        sel.mode = SelMode::Vertex;
        const ToolResult rWrongMode = cycleUvs(m, topo, sel);
        TEST_CHECK(!rWrongMode.ok && !rWrongMode.error.empty());
        for (int k = 0; k < 4; ++k) {
            TEST_CHECK(m.corners[k].uv == origUvs[k]);
        }
    }

    // 4) measure_pixel_distance：点模式 2 点与边模式 1 边精确计算 ΔU/ΔV/总距离，未满足条件给出友好提示
    {
        Mesh m;
        std::uint32_t v[4];
        std::uint32_t u[4];
        v[0] = m.addPosition(Vec3{0.0f, 0.0f, 0.0f});
        v[1] = m.addPosition(Vec3{1.0f, 0.0f, 0.0f});
        v[2] = m.addPosition(Vec3{1.0f, 1.0f, 0.0f});
        v[3] = m.addPosition(Vec3{0.0f, 1.0f, 0.0f});
        u[0] = m.addUv(Vec2{0.1f, 0.2f});
        u[1] = m.addUv(Vec2{0.6f, 0.2f});
        u[2] = m.addUv(Vec2{0.6f, 0.5f});
        u[3] = m.addUv(Vec2{0.1f, 0.5f});
        m.addFace(v, u, 4);

        UvTopology topo;
        topo.build(m);

        // 点模式选中 u[0]=(0.1,0.2) 与 u[2]=(0.6,0.5)，2048x2048
        Selection selV;
        selV.mode = SelMode::Vertex;
        selV.verts.assign(m.uvs.size(), 0);
        selV.verts[u[0]] = 1;
        selV.verts[u[2]] = 1;
        const PixelDistanceResult rv = measurePixelDistance(m, topo, selV, 2048, 2048);
        TEST_CHECK(rv.ok);
        TEST_CHECK(std::fabs(rv.deltaUPx - 1024.0) < 1e-2);
        TEST_CHECK(std::fabs(rv.deltaVPx - 614.4) < 1e-2);
        TEST_CHECK(std::fabs(rv.totalPx - std::hypot(1024.0, 614.4)) < 1e-2);

        // 非正方形贴图 2048x1024
        const PixelDistanceResult rvRect = measurePixelDistance(m, topo, selV, 2048, 1024);
        TEST_CHECK(rvRect.ok);
        TEST_CHECK(std::fabs(rvRect.deltaUPx - 1024.0) < 1e-2);
        TEST_CHECK(std::fabs(rvRect.deltaVPx - 307.2) < 1e-2);
        TEST_CHECK(std::fabs(rvRect.totalPx - std::hypot(1024.0, 307.2)) < 1e-2);

        // 边模式选中 (u[0], u[1])，长度 ΔU=0.5, ΔV=0 -> 1024px
        const std::uint32_t e01 = topo.findEdge(u[0], u[1]);
        TEST_CHECK(e01 != kInvalidIndex);
        Selection selE;
        selE.mode = SelMode::Edge;
        selE.edges.assign(topo.edgeCount(), 0);
        selE.edges[e01] = 1;
        const PixelDistanceResult re = measurePixelDistance(m, topo, selE, 2048);
        TEST_CHECK(re.ok);
        TEST_CHECK(std::fabs(re.deltaUPx - 1024.0) < 1e-2);
        TEST_CHECK(std::fabs(re.deltaVPx) < 1e-3);
        TEST_CHECK(std::fabs(re.totalPx - 1024.0) < 1e-2);

        // 选中 1 个顶点 -> 友好报错
        selV.verts[u[2]] = 0;
        const PixelDistanceResult rBadV = measurePixelDistance(m, topo, selV, 2048);
        TEST_CHECK(!rBadV.ok && !rBadV.error.empty());

        // 面模式 -> 友好报错
        Selection selF;
        selF.mode = SelMode::Face;
        selF.faces.assign(m.faces.size(), 1);
        const PixelDistanceResult rBadF = measurePixelDistance(m, topo, selF, 2048);
        TEST_CHECK(!rBadF.ok && !rBadF.error.empty());
    }
}

void testBatch90MayaHotboxBatch3Tools()
{
    muftest::beginSection("Batch 90 Maya Hotbox Batch 3 tools (match_uvs/symmetrize_uvs/map_border)");

    auto makeGridMesh = [](int nx, int ny) {
        Mesh m;
        std::vector<std::uint32_t> pIdx((nx + 1) * (ny + 1));
        std::vector<std::uint32_t> uIdx((nx + 1) * (ny + 1));
        for (int j = 0; j <= ny; ++j) {
            for (int i = 0; i <= nx; ++i) {
                const float x = static_cast<float>(i) / static_cast<float>(nx);
                const float y = static_cast<float>(j) / static_cast<float>(ny);
                pIdx[j * (nx + 1) + i] = m.addPosition(Vec3{x - 0.5f, y - 0.5f, 0.0f});
                uIdx[j * (nx + 1) + i] = m.addUv(Vec2{x, y});
            }
        }
        for (int j = 0; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const std::uint32_t fv[4] = {
                    pIdx[j * (nx + 1) + i],
                    pIdx[j * (nx + 1) + (i + 1)],
                    pIdx[(j + 1) * (nx + 1) + (i + 1)],
                    pIdx[(j + 1) * (nx + 1) + i],
                };
                const std::uint32_t fu[4] = {
                    uIdx[j * (nx + 1) + i],
                    uIdx[j * (nx + 1) + (i + 1)],
                    uIdx[(j + 1) * (nx + 1) + (i + 1)],
                    uIdx[(j + 1) * (nx + 1) + i],
                };
                m.addFace(fv, fu, 4);
            }
        }
        return m;
    };

    auto signedFaceArea = [](const Mesh& m, std::uint32_t f) -> double {
        const Face& fc = m.faces[f];
        double a = 0.0;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const Vec2& p0 = m.uvs[m.corners[fc.firstCorner + k].uv];
            const Vec2& p1 = m.uvs[m.corners[fc.firstCorner + ((k + 1) % fc.cornerCount)].uv];
            a += static_cast<double>(p0.u) * static_cast<double>(p1.v)
                 - static_cast<double>(p1.u) * static_cast<double>(p0.v);
        }
        return 0.5 * a;
    };

    // 1) match_uvs：近距离成对对齐 + 未选中/远点不动 + 钉住参考点 + 幂等 + 空选区/超容差保护
    {
        Mesh m;
        // 壳 A（左侧方形）与壳 B（右侧方形，左边界略微错开 0.02）
        const std::uint32_t pA[4] = {
            m.addPosition(Vec3{0, 0, 0}), m.addPosition(Vec3{1, 0, 0}),
            m.addPosition(Vec3{1, 1, 0}), m.addPosition(Vec3{0, 1, 0})
        };
        const std::uint32_t uA[4] = {
            m.addUv(Vec2{0.10f, 0.20f}), m.addUv(Vec2{0.40f, 0.20f}),
            m.addUv(Vec2{0.40f, 0.50f}), m.addUv(Vec2{0.10f, 0.50f})
        };
        m.addFace(pA, uA, 4);

        const std::uint32_t pB[4] = {
            m.addPosition(Vec3{1, 0, 0}), m.addPosition(Vec3{2, 0, 0}),
            m.addPosition(Vec3{2, 1, 0}), m.addPosition(Vec3{1, 1, 0})
        };
        const std::uint32_t uB[4] = {
            m.addUv(Vec2{0.42f, 0.21f}), m.addUv(Vec2{0.80f, 0.20f}),
            m.addUv(Vec2{0.80f, 0.50f}), m.addUv(Vec2{0.42f, 0.49f})
        };
        m.addFace(pB, uB, 4);

        UvTopology topo;
        topo.build(m);

        // 空选区保护：不改 UV
        Selection emptySel;
        emptySel.mode = SelMode::Vertex;
        emptySel.verts.assign(m.uvs.size(), 0);
        const std::vector<Vec2> beforeEmpty = m.uvs;
        const ToolResult rEmpty = matchUvs(m, topo, emptySel);
        TEST_CHECK(!rEmpty.ok && !rEmpty.error.empty());
        TEST_CHECK(m.uvs.size() == beforeEmpty.size());
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].u == beforeEmpty[i].u && m.uvs[i].v == beforeEmpty[i].v);
        }

        // 仅选两个远距离点 (uA[0]=(0.10,0.20), uB[1]=(0.80,0.20)) -> 超容差不匹配
        Selection farSel;
        farSel.mode = SelMode::Vertex;
        farSel.verts.assign(m.uvs.size(), 0);
        farSel.verts[uA[0]] = 1;
        farSel.verts[uB[1]] = 1;
        const ToolResult rFar = matchUvs(m, topo, farSel);
        TEST_CHECK(!rFar.ok && !rFar.error.empty());
        TEST_CHECK(std::fabs(m.uvs[uA[0]].u - 0.10f) < 1e-6f && std::fabs(m.uvs[uB[1]].u - 0.80f) < 1e-6f);

        // 选中 uA[1], uB[0]（距离 ~0.022）和 uA[0]（远点）；uA[2], uB[3] 未选中
        Selection sel;
        sel.mode = SelMode::Vertex;
        sel.verts.assign(m.uvs.size(), 0);
        sel.verts[uA[1]] = 1;
        sel.verts[uB[0]] = 1;
        sel.verts[uA[0]] = 1;
        const ToolResult r1 = matchUvs(m, topo, sel);
        TEST_CHECK(r1.ok && r1.changed == 2);
        // uA[1] 与 uB[0] 对齐到中点 (0.41, 0.205)
        TEST_CHECK(std::fabs(m.uvs[uA[1]].u - 0.41f) < 1e-4f && std::fabs(m.uvs[uA[1]].v - 0.205f) < 1e-4f);
        TEST_CHECK(std::fabs(m.uvs[uB[0]].u - 0.41f) < 1e-4f && std::fabs(m.uvs[uB[0]].v - 0.205f) < 1e-4f);
        // 远点 uA[0] 与未选中点 uA[2], uB[3] 保持不动
        TEST_CHECK(std::fabs(m.uvs[uA[0]].u - 0.10f) < 1e-6f);
        TEST_CHECK(std::fabs(m.uvs[uA[2]].u - 0.40f) < 1e-6f && std::fabs(m.uvs[uB[3]].u - 0.42f) < 1e-6f);

        // 幂等性：连续第 2 次执行改动为 0
        const ToolResult r2 = matchUvs(m, topo, sel);
        TEST_CHECK(r2.ok && r2.changed == 0);

        // 钉住参考点测试：uA[2] 钉住，选中 uA[2] 与 uB[3] -> uB[3] 吸附到 uA[2]
        Selection selPin;
        selPin.mode = SelMode::Vertex;
        selPin.verts.assign(m.uvs.size(), 0);
        selPin.verts[uA[2]] = 1;
        selPin.verts[uB[3]] = 1;
        std::vector<std::uint8_t> pins(m.uvs.size(), 0);
        pins[uA[2]] = 1;
        const ToolResult rPin = matchUvs(m, topo, selPin, 0.0f, &pins);
        TEST_CHECK(rPin.ok && rPin.changed == 1);
        TEST_CHECK(std::fabs(m.uvs[uA[2]].u - 0.40f) < 1e-6f && std::fabs(m.uvs[uA[2]].v - 0.50f) < 1e-6f);
        TEST_CHECK(std::fabs(m.uvs[uB[3]].u - 0.40f) < 1e-6f && std::fabs(m.uvs[uB[3]].v - 0.50f) < 1e-6f);
    }

    // 2) symmetrize_uvs：双侧对称平均（面模式 + 点模式）+ 单侧镜像对齐 + 幂等 + 空选区/无翻转/无 NaN
    {
        Mesh m = makeGridMesh(2, 2);
        // 扰动右侧顶点，破坏左右对称（原中心 U = 0.5）
        // 顶点索引：j*3 + i，(2,0)=2, (2,1)=5, (2,2)=8
        m.uvs[2] = Vec2{0.94f, 0.06f};
        m.uvs[5] = Vec2{0.96f, 0.55f};
        m.uvs[8] = Vec2{0.92f, 0.94f};
        UvTopology topo;
        topo.build(m);

        // 空选区保护
        Selection emptySel;
        emptySel.mode = SelMode::Face;
        emptySel.faces.assign(m.faces.size(), 0);
        const ToolResult rEmpty = symmetrizeUvs(m, topo, emptySel);
        TEST_CHECK(!rEmpty.ok && !rEmpty.error.empty());

        // 面模式全选 -> 双侧对称化
        Selection faceSel;
        faceSel.mode = SelMode::Face;
        faceSel.faces.assign(m.faces.size(), 1);
        const std::size_t origCorners = m.corners.size();
        const ToolResult r1 = symmetrizeUvs(m, topo, faceSel);
        TEST_CHECK(r1.ok && r1.changed > 0);
        TEST_CHECK(m.corners.size() == origCorners); // 不破坏共享顶点拓扑
        for (const Vec2& uv : m.uvs) {
            TEST_CHECK(std::isfinite(uv.u) && std::isfinite(uv.v));
        }
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            TEST_CHECK(signedFaceArea(m, f) > 0.0); // 无翻转
        }
        // 验证左右列对称：v 相等，u 关于中心轴对称
        const float uCenter = 0.5f * (m.uvs[0].u + m.uvs[2].u);
        for (int j = 0; j <= 2; ++j) {
            const Vec2& left = m.uvs[j * 3 + 0];
            const Vec2& right = m.uvs[j * 3 + 2];
            TEST_CHECK(std::fabs((left.u + right.u) - 2.0f * uCenter) < 1e-4f);
            TEST_CHECK(std::fabs(left.v - right.v) < 1e-4f);
        }

        // 幂等性：连续第 2 次执行改动为 0
        const ToolResult r2 = symmetrizeUvs(m, topo, faceSel);
        TEST_CHECK(r2.ok && r2.changed == 0);

        // 点模式单侧选区：修改左侧点 (0,1)=3，仅选左侧列 -> 镜像同步到右侧列 (2,1)=5
        Mesh m2 = makeGridMesh(2, 2);
        m2.uvs[3] = Vec2{0.08f, 0.58f};
        UvTopology topo2;
        topo2.build(m2);
        Selection leftSel;
        leftSel.mode = SelMode::Vertex;
        leftSel.verts.assign(m2.uvs.size(), 0);
        leftSel.verts[0] = 1;
        leftSel.verts[3] = 1;
        leftSel.verts[6] = 1;
        const ToolResult rOne = symmetrizeUvs(m2, topo2, leftSel);
        TEST_CHECK(rOne.ok && rOne.changed > 0);
        // 源侧 (0,1)=3 保持不变，目标侧 (2,1)=5 对齐到 (1.0 - 0.08, 0.58) = (0.92, 0.58)
        TEST_CHECK(std::fabs(m2.uvs[3].u - 0.08f) < 1e-5f && std::fabs(m2.uvs[3].v - 0.58f) < 1e-5f);
        TEST_CHECK(std::fabs(m2.uvs[5].u - 0.92f) < 1e-4f && std::fabs(m2.uvs[5].v - 0.58f) < 1e-4f);
        for (std::uint32_t f = 0; f < m2.faces.size(); ++f) {
            TEST_CHECK(signedFaceArea(m2, f) > 0.0);
        }
    }

    // 3) map_border：外边界按弧长映射到 [0,1]x[0,1] + 内部点松弛 + 幂等 + 封闭壳保护 + 无翻转/无 NaN
    {
        Mesh m = makeGridMesh(3, 3);
        // 施加平移、缩放与波浪扰动，使边界远离 [0,1] 方形
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            const float u = m.uvs[i].u;
            const float v = m.uvs[i].v;
            m.uvs[i] = Vec2{0.25f + 0.50f * u + 0.03f * std::sin(v * 6.28318f),
                            0.20f + 0.45f * v + 0.03f * std::sin(u * 6.28318f)};
        }
        UvTopology topo;
        topo.build(m);
        Selection sel;
        sel.mode = SelMode::Island;
        sel.faces.assign(m.faces.size(), 1);

        const ToolResult r1 = mapBorder(m, topo, sel);
        TEST_CHECK(r1.ok && r1.changed > 0 && r1.islands == 1);

        // 所有 UV 有限且落在 [0,1]x[0,1] 内
        for (const Vec2& uv : m.uvs) {
            TEST_CHECK(std::isfinite(uv.u) && std::isfinite(uv.v));
            TEST_CHECK(uv.u >= -1e-5f && uv.u <= 1.0f + 1e-5f);
            TEST_CHECK(uv.v >= -1e-5f && uv.v <= 1.0f + 1e-5f);
        }
        // 外边界全部顶点恰好位于 [0,1] 方形边界上
        for (int j = 0; j <= 3; ++j) {
            for (int i = 0; i <= 3; ++i) {
                const bool onBorder = (i == 0 || i == 3 || j == 0 || j == 3);
                const Vec2& uv = m.uvs[j * 4 + i];
                if (onBorder) {
                    const bool onSquareEdge =
                        std::fabs(uv.u) < 1e-4f || std::fabs(uv.u - 1.0f) < 1e-4f
                        || std::fabs(uv.v) < 1e-4f || std::fabs(uv.v - 1.0f) < 1e-4f;
                    TEST_CHECK(onSquareEdge);
                } else {
                    TEST_CHECK(uv.u > 0.02f && uv.u < 0.98f && uv.v > 0.02f && uv.v < 0.98f);
                }
            }
        }
        // 无翻转、无退化
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            TEST_CHECK(signedFaceArea(m, f) > 1e-5);
        }

        // 幂等性：连续第 2 次执行改动为 0
        const ToolResult r2 = mapBorder(m, topo, sel);
        TEST_CHECK(r2.ok && r2.changed == 0);

        // 封闭壳保护（无外边界的四面体）：返回失败提示且不改 UV
        Mesh closed;
        const std::uint32_t cp[4] = {
            closed.addPosition(Vec3{0, 0, 0}), closed.addPosition(Vec3{1, 0, 0}),
            closed.addPosition(Vec3{0, 1, 0}), closed.addPosition(Vec3{0, 0, 1})
        };
        const std::uint32_t cu[4] = {
            closed.addUv(Vec2{0.1f, 0.1f}), closed.addUv(Vec2{0.9f, 0.1f}),
            closed.addUv(Vec2{0.5f, 0.9f}), closed.addUv(Vec2{0.5f, 0.4f})
        };
        const std::uint32_t f0[3] = {cp[0], cp[1], cp[2]}; const std::uint32_t u0[3] = {cu[0], cu[1], cu[2]};
        const std::uint32_t f1[3] = {cp[0], cp[3], cp[1]}; const std::uint32_t u1[3] = {cu[0], cu[3], cu[1]};
        const std::uint32_t f2[3] = {cp[1], cp[3], cp[2]}; const std::uint32_t u2[3] = {cu[1], cu[3], cu[2]};
        const std::uint32_t f3[3] = {cp[2], cp[3], cp[0]}; const std::uint32_t u3[3] = {cu[2], cu[3], cu[0]};
        closed.addFace(f0, u0, 3);
        closed.addFace(f1, u1, 3);
        closed.addFace(f2, u2, 3);
        closed.addFace(f3, u3, 3);
        UvTopology closedTopo;
        closedTopo.build(closed);
        Selection closedSel;
        closedSel.mode = SelMode::Island;
        const std::vector<Vec2> closedBefore = closed.uvs;
        const ToolResult rClosed = mapBorder(closed, closedTopo, closedSel);
        TEST_CHECK(!rClosed.ok && !rClosed.error.empty());
        for (std::size_t i = 0; i < closed.uvs.size(); ++i) {
            TEST_CHECK(closed.uvs[i].u == closedBefore[i].u && closed.uvs[i].v == closedBefore[i].v);
        }
    }
}

void testBatch91InteractionAndUndoFixes()
{
    muftest::beginSection("Batch 91: rigid shell snap, face nearest snap, sub-element align, rotation & selection eq");

    // 1A) 刚体整壳吸附：全选 UV 壳拖动时按单一平移增量整体吸附，不形变
    {
        Mesh m = procedural::makeGrid(2, 2); // 壳 0：9 个 UV 点 [0,1]^2，缩放到 [0, 0.2]^2
        for (Vec2& p : m.uvs) {
            p.u *= 0.2f;
            p.v *= 0.2f;
        }
        // 壳 1：静止参考面 [0.50, 0.70] x [0.50, 0.70]
        m.addPolygon({Vec3{2, 0, 0}, Vec3{3, 0, 0}, Vec3{3, 1, 0}, Vec3{2, 1, 0}},
                     {Vec2{0.50f, 0.50f}, Vec2{0.70f, 0.50f}, Vec2{0.70f, 0.70f}, Vec2{0.50f, 0.70f}});
        UvTopology topo;
        topo.build(m);

        std::vector<std::uint32_t> shell0Uvs{0, 1, 2, 3, 4, 5, 6, 7, 8};
        std::vector<std::uint32_t> partialUvs{0, 1, 2};
        TEST_CHECK(isWholeShellSelection(m, topo, shell0Uvs));
        TEST_CHECK(!isWholeShellSelection(m, topo, partialUvs));

        // 右上角点 uv[8] = (0.2, 0.2)，壳中心 pivot = (0.1, 0.1)。
        // 拖 raw = (0.292, 0.294) 使右上角点接近壳 1 左下角 (0.50, 0.50)，此时 pivot+raw = (0.392, 0.394) 远超半径。
        const std::vector<Vec2> baseUvs = m.uvs;
        SnapOptions opt;
        opt.targets = SnapVertex | SnapEdge;
        opt.maxDistance = 0.03f;
        opt.rigidShellSnap = true;
        opt.baseUvs = &baseUvs;
        const SnapResult sr = computeSnapDelta(m, topo, shell0Uvs, Vec2{0.1f, 0.1f}, Vec2{0.292f, 0.294f}, opt);
        TEST_CHECK(sr.snapped);
        TEST_CHECK(sr.hitTarget == SnapVertex);
        TEST_CHECK_NEAR(sr.delta.u, 0.30f, 1e-5f);
        TEST_CHECK_NEAR(sr.delta.v, 0.30f, 1e-5f);

        // 对整壳所有 9 个点施加同一平移增量，校验相对几何刚体不变、右上角精确落点 (0.5, 0.5)
        for (const std::uint32_t idx : shell0Uvs) {
            m.uvs[idx] = baseUvs[idx] + sr.delta;
        }
        TEST_CHECK_NEAR(m.uvs[8].u, 0.50f, 1e-5f);
        TEST_CHECK_NEAR(m.uvs[8].v, 0.50f, 1e-5f);
        for (std::size_t i = 0; i < shell0Uvs.size(); ++i) {
            const Vec2 relBefore = baseUvs[shell0Uvs[i]] - baseUvs[shell0Uvs[0]];
            const Vec2 relAfter = m.uvs[shell0Uvs[i]] - m.uvs[shell0Uvs[0]];
            TEST_CHECK_NEAR(relAfter.u, relBefore.u, 1e-6f);
            TEST_CHECK_NEAR(relAfter.v, relBefore.v, 1e-6f);
        }
    }

    // 1B) 面模式吸附：按光标/参考点到候选顶点与候选边的距离比较，谁更近就吸附到谁
    {
        Mesh m;
        m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                     {Vec2{0.0f, 0.0f}, Vec2{0.2f, 0.0f}, Vec2{0.2f, 0.2f}, Vec2{0.0f, 0.2f}});
        m.addPolygon({Vec3{2, 0, 0}, Vec3{3, 0, 0}, Vec3{3, 1, 0}, Vec3{2, 1, 0}},
                     {Vec2{0.5f, 0.5f}, Vec2{0.7f, 0.5f}, Vec2{0.7f, 0.7f}, Vec2{0.5f, 0.7f}});
        UvTopology topo;
        topo.build(m);

        SnapOptions opt;
        opt.targets = SnapGrid; // 即使仅默认网格勾选，面模式下也同时比较候选顶点与候选边
        opt.selMode = SelMode::Face;
        opt.maxDistance = 0.05f;
        opt.hasReferencePoint = true;
        opt.referencePoint = Vec2{0.1f, 0.1f};

        // 靠近顶点 (0.5, 0.5)：参考点探测 (0.494, 0.495)（位于外角象限，距顶点最近且边投影退化为端点）
        const SnapResult nearVert =
            computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.1f, 0.1f}, Vec2{0.394f, 0.395f}, opt);
        TEST_CHECK(nearVert.snapped);
        TEST_CHECK(nearVert.hitTarget == SnapVertex);
        TEST_CHECK_NEAR(nearVert.snappedPoint.u, 0.5f, 1e-5f);
        TEST_CHECK_NEAR(nearVert.snappedPoint.v, 0.5f, 1e-5f);

        // 靠近底边中段 (0.6, 0.5)：参考点探测 (0.60, 0.49) -> 距边仅 0.01，距端点 > 0.10 -> 吸附到边
        const SnapResult nearEdge =
            computeSnapDelta(m, topo, {0, 1, 2, 3}, Vec2{0.1f, 0.1f}, Vec2{0.50f, 0.39f}, opt);
        TEST_CHECK(nearEdge.snapped);
        TEST_CHECK(nearEdge.hitTarget == SnapEdge);
        TEST_CHECK_NEAR(nearEdge.snappedPoint.u, 0.6f, 1e-5f);
        TEST_CHECK_NEAR(nearEdge.snappedPoint.v, 0.5f, 1e-5f);
    }

    // 2) 对齐功能：点 / 边 / 面模式仅对齐所选子元素，未选中 UV 逐位不变；孤岛模式维持整壳对齐
    {
        Mesh base = procedural::makeGrid(2, 2); // 岛 0：uv 0..8 在 [0,1]^2，4 个面
        // 岛 1：独立面 uv 9..12 在 [1.5, 1.8] x [0.2, 0.6]
        base.addPolygon({Vec3{3, 0, 0}, Vec3{4, 0, 0}, Vec3{4, 1, 0}, Vec3{3, 1, 0}},
                        {Vec2{1.5f, 0.2f}, Vec2{1.8f, 0.2f}, Vec2{1.8f, 0.6f}, Vec2{1.5f, 0.6f}});
        UvTopology topo;
        topo.build(base);

        // 2a) 点模式：仅选岛 0 的 3 个顶点 (0, 4, 2) -> 左对齐 MinU / 垂直中 CenterV
        {
            Mesh m = base;
            Selection sel;
            resetSelection(m, topo, sel);
            sel.mode = SelMode::Vertex;
            sel.verts[0] = 1; // (0.0, 0.0)
            sel.verts[4] = 1; // (0.5, 0.5)
            sel.verts[2] = 1; // (1.0, 0.0)
            syncSelectionMasks(m, topo, sel);

            const ToolResult r = alignIslands(m, topo, sel, AlignEdge::MinU);
            TEST_CHECK(r.ok && r.changed == 2);
            TEST_CHECK_NEAR(m.uvs[0].u, 0.0f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[4].u, 0.0f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[2].u, 0.0f, 1e-6f);
            for (std::size_t i = 0; i < m.uvs.size(); ++i) {
                if (i == 0 || i == 4 || i == 2) continue;
                TEST_CHECK(m.uvs[i].u == base.uvs[i].u && m.uvs[i].v == base.uvs[i].v);
            }
        }

        // 2b) 边模式：仅选 1 条边 (uv 0 -> uv 1)，执行右对齐 MaxU -> 仅两端点对齐到 0.5，其余逐位不变
        {
            Mesh m = base;
            Selection sel;
            resetSelection(m, topo, sel);
            sel.mode = SelMode::Edge;
            const std::uint32_t e01 = topo.findEdge(0, 1);
            TEST_CHECK(e01 != kInvalidIndex);
            sel.edges[e01] = 1;
            syncSelectionMasks(m, topo, sel);

            const ToolResult r = alignIslands(m, topo, sel, AlignEdge::MaxU);
            TEST_CHECK(r.ok && r.changed == 1);
            TEST_CHECK_NEAR(m.uvs[0].u, 0.5f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[1].u, 0.5f, 1e-6f);
            for (std::size_t i = 2; i < m.uvs.size(); ++i) {
                TEST_CHECK(m.uvs[i].u == base.uvs[i].u && m.uvs[i].v == base.uvs[i].v);
            }
        }

        // 2c) 面模式：仅选岛 0 的面 0 (uv 0,1,4,3)，执行顶对齐 MaxV -> 仅这 4 点对齐到 0.5，未选中点逐位不变
        {
            Mesh m = base;
            Selection sel;
            resetSelection(m, topo, sel);
            sel.mode = SelMode::Face;
            sel.faces[0] = 1;
            syncSelectionMasks(m, topo, sel);

            const ToolResult r = alignIslands(m, topo, sel, AlignEdge::MaxV);
            TEST_CHECK(r.ok && r.changed == 2);
            for (const std::uint32_t idx : {0u, 1u, 3u, 4u}) {
                TEST_CHECK_NEAR(m.uvs[idx].v, 0.5f, 1e-6f);
            }
            for (std::size_t i = 0; i < m.uvs.size(); ++i) {
                if (i == 0 || i == 1 || i == 3 || i == 4) continue;
                TEST_CHECK(m.uvs[i].u == base.uvs[i].u && m.uvs[i].v == base.uvs[i].v);
            }
        }

        // 2d) 孤岛模式：全选两壳执行左对齐 MinU -> 岛 1 刚体平移到 minU = 0.0 且宽度 0.3 保持不变
        {
            Mesh m = base;
            Selection sel;
            resetSelection(m, topo, sel);
            sel.mode = SelMode::Island;
            std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(1));
            syncSelectionMasks(m, topo, sel);

            const ToolResult r = alignIslands(m, topo, sel, AlignEdge::MinU);
            TEST_CHECK(r.ok && r.changed == 1);
            TEST_CHECK_NEAR(m.uvs[9].u, 0.0f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[10].u, 0.3f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[11].u, 0.3f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[12].u, 0.0f, 1e-6f);
        }
    }

    // 3) 选区包围盒中心旋转不变性（非对称密点壳：包围盒中心 != 顶点数均值）
    {
        std::vector<Vec2> pts = {
            Vec2{0.0f, 0.0f}, Vec2{0.05f, 0.0f}, Vec2{0.10f, 0.0f},
            Vec2{0.0f, 0.5f}, Vec2{0.0f, 1.0f},  Vec2{1.0f, 1.0f}, Vec2{1.0f, 0.0f}
        };
        auto bboxCenter = [](const std::vector<Vec2>& v) {
            double minU = 1e30, maxU = -1e30, minV = 1e30, maxV = -1e30;
            for (const Vec2& p : v) {
                minU = std::min(minU, static_cast<double>(p.u));
                maxU = std::max(maxU, static_cast<double>(p.u));
                minV = std::min(minV, static_cast<double>(p.v));
                maxV = std::max(maxV, static_cast<double>(p.v));
            }
            return Vec2{static_cast<float>(0.5 * (minU + maxU)), static_cast<float>(0.5 * (minV + maxV))};
        };
        const Vec2 c0 = bboxCenter(pts);
        TEST_CHECK_NEAR(c0.u, 0.5f, 1e-6f);
        TEST_CHECK_NEAR(c0.v, 0.5f, 1e-6f);
        // 连续 4 次绕包围盒中心精确旋转 90°，中心不变且无漂移还原原坐标
        std::vector<Vec2> cur = pts;
        for (int step = 0; step < 4; ++step) {
            const Vec2 piv = bboxCenter(cur);
            TEST_CHECK_NEAR(piv.u, c0.u, 1e-6f);
            TEST_CHECK_NEAR(piv.v, c0.v, 1e-6f);
            for (Vec2& p : cur) {
                const double du = static_cast<double>(p.u) - piv.u;
                const double dv = static_cast<double>(p.v) - piv.v;
                p = Vec2{static_cast<float>(piv.u - dv), static_cast<float>(piv.v + du)};
            }
        }
        for (std::size_t i = 0; i < pts.size(); ++i) {
            TEST_CHECK_NEAR(cur[i].u, pts[i].u, 1e-6f);
            TEST_CHECK_NEAR(cur[i].v, pts[i].v, 1e-6f);
        }
    }

    // 4) Selection 相等性比较（用于选区撤销去重与模式/分量变更检测）
    {
        Mesh m = procedural::makeGrid(2, 2);
        UvTopology topo;
        topo.build(m);
        Selection a, b;
        resetSelection(m, topo, a);
        resetSelection(m, topo, b);
        TEST_CHECK(a == b);
        a.verts[0] = 1;
        syncSelectionMasks(m, topo, a);
        TEST_CHECK(a != b);
        b = a;
        TEST_CHECK(a == b);
        b.mode = SelMode::Face;
        TEST_CHECK(a != b);
    }
}

void testBatch99MayaHotboxPracticalItems()
{
    muftest::beginSection("Batch 99: Maya hotbox remaining practical items");

    auto signedFaceArea = [](const Mesh& m, std::uint32_t f) -> double {
        const Face& fc = m.faces[f];
        double area2 = 0.0;
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            const Vec2& a = m.uvs[m.corners[fc.firstCorner + k].uv];
            const Vec2& b = m.uvs[m.corners[fc.firstCorner + (k + 1) % fc.cornerCount].uv];
            area2 += static_cast<double>(a.u) * b.v - static_cast<double>(b.u) * a.v;
        }
        return 0.5 * area2;
    };

    auto makeTwoShellsMesh = []() -> Mesh {
        Mesh m;
        // 壳 0（较大：0.4 x 0.4，位于 [0.0, 0.4] x [0.0, 0.4]）
        m.addPolygon({Vec3{0, 0, 0}, Vec3{2, 0, 0}, Vec3{2, 2, 0}, Vec3{0, 2, 0}},
                     {Vec2{0.0f, 0.0f}, Vec2{0.4f, 0.0f}, Vec2{0.4f, 0.4f}, Vec2{0.0f, 0.4f}});
        // 壳 1（较小：0.2 x 0.2，位于 [0.8, 1.0] x [0.6, 0.8]）
        m.addPolygon({Vec3{3, 0, 0}, Vec3{4, 0, 0}, Vec3{4, 1, 0}, Vec3{3, 1, 0}},
                     {Vec2{0.8f, 0.6f}, Vec2{1.0f, 0.6f}, Vec2{1.0f, 0.8f}, Vec2{0.8f, 0.8f}});
        return m;
    };

    // 1) snap_and_stack_shells：空选区/单壳保护 + 双壳刚体叠合 + 幂等 + 无 NaN
    {
        Mesh m = makeTwoShellsMesh();
        UvTopology topo;
        topo.build(m);
        const std::vector<Vec2> orig = m.uvs;

        Selection emptySel;
        resetSelection(m, topo, emptySel);
        emptySel.mode = SelMode::Island;
        TEST_CHECK(!snapAndStackShells(m, topo, emptySel).ok);
        TEST_CHECK(m.uvs == orig);

        Selection singleSel;
        resetSelection(m, topo, singleSel);
        singleSel.mode = SelMode::Island;
        singleSel.faces[0] = 1;
        syncSelectionMasks(m, topo, singleSel);
        TEST_CHECK(!snapAndStackShells(m, topo, singleSel).ok);
        TEST_CHECK(m.uvs == orig);

        Selection bothSel;
        resetSelection(m, topo, bothSel);
        bothSel.mode = SelMode::Island;
        bothSel.faces[0] = 1;
        bothSel.faces[1] = 1;
        syncSelectionMasks(m, topo, bothSel);
        const ToolResult r1 = snapAndStackShells(m, topo, bothSel);
        TEST_CHECK(r1.ok && r1.changed == 1 && r1.islands == 2);
        // 壳 1 中心应与壳 0 中心 (0.2, 0.2) 叠合
        const float c1u = 0.5f * (m.uvs[4].u + m.uvs[6].u);
        const float c1v = 0.5f * (m.uvs[4].v + m.uvs[6].v);
        TEST_CHECK_NEAR(c1u, 0.2f, 1e-5f);
        TEST_CHECK_NEAR(c1v, 0.2f, 1e-5f);
        for (const Vec2& p : m.uvs) TEST_CHECK(std::isfinite(p.u) && std::isfinite(p.v));

        const ToolResult r2 = snapAndStackShells(m, topo, bothSel);
        TEST_CHECK(r2.ok && r2.changed == 0);
    }

    // 2) snap_together：双壳最近顶点捕捉贴合 + 幂等
    {
        Mesh m = makeTwoShellsMesh();
        UvTopology topo;
        topo.build(m);
        Selection bothSel;
        resetSelection(m, topo, bothSel);
        bothSel.mode = SelMode::Island;
        bothSel.faces[0] = 1;
        bothSel.faces[1] = 1;
        syncSelectionMasks(m, topo, bothSel);

        const ToolResult r1 = snapShellsTogether(m, topo, bothSel);
        TEST_CHECK(r1.ok && r1.changed == 1 && r1.islands == 2);
        // 壳 1 左下角 (0.8, 0.6) 应捕捉贴合到壳 0 右上角 (0.4, 0.4)
        TEST_CHECK_NEAR(m.uvs[4].u, 0.4f, 1e-5f);
        TEST_CHECK_NEAR(m.uvs[4].v, 0.4f, 1e-5f);
        const ToolResult r2 = snapShellsTogether(m, topo, bothSel);
        TEST_CHECK(r2.ok && r2.changed == 0);
    }

    // 3) delete_uvs：点模式分离共享点 / 单面独占点保护 / 面模式安全分离清理且不破坏 3D 拓扑
    {
        Mesh m = procedural::makeGrid(2, 2); // 4 面, 9 UV 点, 中心点 4 被 4 面共享
        UvTopology topo;
        topo.build(m);
        const std::size_t origPosCount = m.positions.size();
        const std::size_t origFaceCount = m.faces.size();

        // 空选区保护
        Selection emptySel;
        resetSelection(m, topo, emptySel);
        TEST_CHECK(!deleteUvs(m, topo, emptySel).ok);

        // 边模式保护
        Selection edgeSel;
        resetSelection(m, topo, edgeSel);
        edgeSel.mode = SelMode::Edge;
        edgeSel.edges[0] = 1;
        syncSelectionMasks(m, topo, edgeSel);
        TEST_CHECK(!deleteUvs(m, topo, edgeSel).ok);

        // 点模式：选中中心共享点 4 -> 分离为独立 UV 顶点
        Selection vSel;
        resetSelection(m, topo, vSel);
        vSel.mode = SelMode::Vertex;
        vSel.verts[4] = 1;
        syncSelectionMasks(m, topo, vSel);
        const ToolResult rv = deleteUvs(m, topo, vSel);
        TEST_CHECK(rv.ok && rv.changed >= 1);
        TEST_CHECK(m.uvs.size() == 12); // 原 9 点 + 3 个分离副本
        TEST_CHECK(m.positions.size() == origPosCount && m.faces.size() == origFaceCount);
        for (const Corner& c : m.corners) {
            TEST_CHECK(c.uv < m.uvs.size());
            TEST_CHECK(std::isfinite(m.uvs[c.uv].u) && std::isfinite(m.uvs[c.uv].v));
        }

        // 单面独占点再次删除应给出失败提示且不改 UV
        topo.build(m);
        Selection soloSel;
        resetSelection(m, topo, soloSel);
        soloSel.mode = SelMode::Vertex;
        soloSel.verts[0] = 1; // 角点 0 仅被面 0 引用
        syncSelectionMasks(m, topo, soloSel);
        TEST_CHECK(!deleteUvs(m, topo, soloSel).ok);

        // 面模式：删除面 0 的 UV -> 与其他面断开共享并归零，未选中面坐标保持有效且无悬空索引
        Selection fSel;
        resetSelection(m, topo, fSel);
        fSel.mode = SelMode::Face;
        fSel.faces[0] = 1;
        syncSelectionMasks(m, topo, fSel);
        const ToolResult rf = deleteUvs(m, topo, fSel);
        TEST_CHECK(rf.ok && rf.changed == 1);
        TEST_CHECK(m.positions.size() == origPosCount && m.faces.size() == origFaceCount);
        const Face& f0 = m.faces[0];
        for (std::uint32_t k = 0; k < f0.cornerCount; ++k) {
            const std::uint32_t uv = m.corners[f0.firstCorner + k].uv;
            TEST_CHECK(uv < m.uvs.size());
            TEST_CHECK_NEAR(m.uvs[uv].u, 0.0f, 1e-6f);
            TEST_CHECK_NEAR(m.uvs[uv].v, 0.0f, 1e-6f);
        }
        for (const Corner& c : m.corners) {
            TEST_CHECK(c.uv < m.uvs.size());
            TEST_CHECK(std::isfinite(m.uvs[c.uv].u) && std::isfinite(m.uvs[c.uv].v));
        }
    }

    // 4) orient_to_target：多壳向最大参考壳主方向对齐 + 幂等
    {
        Mesh m = makeTwoShellsMesh();
        // 将较小的壳 1 旋转 30 度
        const float rad = 30.0f * 3.14159265f / 180.0f;
        const float ca = std::cos(rad), sa = std::sin(rad);
        const float cu = 0.9f, cv = 0.7f;
        for (int i = 4; i < 8; ++i) {
            const float x = m.uvs[i].u - cu;
            const float y = m.uvs[i].v - cv;
            m.uvs[i] = Vec2{cu + x * ca - y * sa, cv + x * sa + y * ca};
        }
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Island;
        sel.faces[0] = 1;
        sel.faces[1] = 1;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r1 = orientShellsToTarget(m, topo, sel);
        TEST_CHECK(r1.ok && r1.changed == 1);
        // 对齐后壳 1 底边应与参考壳（水平/垂直）一致，边向量接近坐标轴
        const Vec2 e = m.uvs[5] - m.uvs[4];
        TEST_CHECK(std::fabs(e.v) < 1e-4f || std::fabs(e.u) < 1e-4f);
        // 幂等
        const ToolResult r2 = orientShellsToTarget(m, topo, sel);
        TEST_CHECK(r2.ok && r2.changed == 0);
    }

    // 5) layout_u / layout_v：单轴紧致排列且另一轴逐位不变
    {
        Mesh m = makeTwoShellsMesh();
        UvTopology topo;
        topo.build(m);
        Selection allSel;
        resetSelection(m, topo, allSel);
        const std::vector<Vec2> beforeU = m.uvs;
        const ToolResult ru = layoutShellsAlongAxis(m, topo, allSel, true, 0.01f);
        TEST_CHECK(ru.ok && ru.changed == 1);
        // 壳 1 左边界应贴近 0.4 + 0.01 = 0.41，且所有点 V 坐标逐位不变
        TEST_CHECK_NEAR(m.uvs[4].u, 0.41f, 1e-5f);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].v == beforeU[i].v);
        }

        const std::vector<Vec2> beforeV = m.uvs;
        const ToolResult rv = layoutShellsAlongAxis(m, topo, allSel, false, 0.02f);
        TEST_CHECK(rv.ok && rv.changed == 1);
        // 壳 1 下边界应贴近 0.4 + 0.02 = 0.42，且所有点 U 坐标逐位不变
        TEST_CHECK_NEAR(m.uvs[4].v, 0.42f, 1e-5f);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].u == beforeV[i].u);
        }
    }

    // 6) unfold_u / unfold_v：单轴展开严格锁定另一轴不变 + pinned 保护 + 无翻转/无 NaN
    {
        Mesh m = procedural::makeGrid(2, 2);
        // 故意在 U 方向拉歪中间列，制造非均匀拉伸
        m.uvs[1].u = 0.25f;
        m.uvs[4].u = 0.25f;
        m.uvs[7].u = 0.25f;
        UvTopology topo;
        topo.build(m);
        Selection emptySel;
        resetSelection(m, topo, emptySel);
        std::vector<std::uint8_t> pins(m.uvs.size(), 0);
        pins[0] = 1; // 钉住左下角

        const std::vector<Vec2> beforeU = m.uvs;
        const ToolResult ru = unfoldAlongAxis(m, topo, emptySel, true, &pins, nullptr);
        TEST_CHECK(ru.ok && ru.changed > 0);
        TEST_CHECK(m.uvs[0] == beforeU[0]); // pinned 不动
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].v == beforeU[i].v); // V 轴逐位锁定不变
            TEST_CHECK(std::isfinite(m.uvs[i].u) && std::isfinite(m.uvs[i].v));
        }
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            TEST_CHECK(signedFaceArea(m, f) > 0.0);
        }

        // 沿 V 展开：故意在 V 方向拉歪中间行
        m.uvs[3].v = 0.20f;
        m.uvs[4].v = 0.20f;
        m.uvs[5].v = 0.20f;
        const std::vector<Vec2> beforeV = m.uvs;
        const ToolResult rv = unfoldAlongAxis(m, topo, emptySel, false, &pins, nullptr);
        TEST_CHECK(rv.ok && rv.changed > 0);
        TEST_CHECK(m.uvs[0] == beforeV[0]);
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            TEST_CHECK(m.uvs[i].u == beforeV[i].u); // U 轴逐位锁定不变
            TEST_CHECK(std::isfinite(m.uvs[i].u) && std::isfinite(m.uvs[i].v));
        }
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            TEST_CHECK(signedFaceArea(m, f) > 0.0);
        }
    }

    // 7) proj_normal：按平均 3D 法线正交基底投影 + 退化零法线安全回退
    {
        Mesh m;
        // 斜面四边形（法线朝 (1, 1, 1)）
        m.addPolygon({Vec3{0, 0, 1}, Vec3{1, 0, 0}, Vec3{1, 1, -1}, Vec3{0, 1, 0}},
                     {Vec2{0, 0}, Vec2{0, 0}, Vec2{0, 0}, Vec2{0, 0}});
        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        const ToolResult r = projectNormalBased(m, topo, sel);
        TEST_CHECK(r.ok && r.changed == 4);
        TEST_CHECK(std::fabs(signedFaceArea(m, 0)) > 0.1);
        for (const Vec2& p : m.uvs) {
            TEST_CHECK(std::isfinite(p.u) && std::isfinite(p.v));
        }

        // 退化零法线面（所有点共点）不产生 NaN
        Mesh degen;
        degen.addPolygon({Vec3{1, 1, 1}, Vec3{1, 1, 1}, Vec3{1, 1, 1}},
                         {Vec2{0, 0}, Vec2{0, 0}, Vec2{0, 0}});
        UvTopology dTopo;
        dTopo.build(degen);
        Selection dSel;
        resetSelection(degen, dTopo, dSel);
        const ToolResult rd = projectNormalBased(degen, dTopo, dSel);
        TEST_CHECK(rd.ok);
        for (const Vec2& p : degen.uvs) {
            TEST_CHECK(std::isfinite(p.u) && std::isfinite(p.v));
        }
    }

    // 8) 12 项选择转换与扩缩细分（3x3 四边形网格）
    {
        Mesh m = procedural::makeGrid(3, 3); // 9 面, 16 UV 点, 24 边
        UvTopology topo;
        topo.build(m);

        // 空选区保护
        Selection emptySel;
        resetSelection(m, topo, emptySel);
        TEST_CHECK(!selectContainedEdges(m, topo, emptySel).ok);
        TEST_CHECK(!selectEdgeRing(m, topo, emptySel).ok);
        TEST_CHECK(!selectEdgePerimeter(m, topo, emptySel).ok);
        TEST_CHECK(!growSelectionAlongLoop(m, topo, emptySel).ok);
        TEST_CHECK(!shrinkSelectionAlongLoop(m, topo, emptySel).ok);
        TEST_CHECK(!selectUvPerimeter(m, topo, emptySel).ok);
        TEST_CHECK(!selectUvEdgeLoop(m, topo, emptySel).ok);
        TEST_CHECK(!selectFacePath(m, topo, emptySel).ok);
        TEST_CHECK(!selectContainedFaces(m, topo, emptySel).ok);
        TEST_CHECK(!selectConnectedFaces(m, topo, emptySel).ok);
        TEST_CHECK(!selectFacePerimeter(m, topo, emptySel).ok);
        TEST_CHECK(!selectVertexPerimeter(m, topo, emptySel).ok);

        // 到包含的边（选全部 9 面 -> 内部边恰有 12 条）
        Selection s1;
        resetSelection(m, topo, s1);
        s1.mode = SelMode::Face;
        std::fill(s1.faces.begin(), s1.faces.end(), static_cast<std::uint8_t>(1));
        syncSelectionMasks(m, topo, s1);
        const ToolResult rCE = selectContainedEdges(m, topo, s1);
        TEST_CHECK(rCE.ok && s1.mode == SelMode::Edge && rCE.changed == 12);

        // 到边周长（选全部 9 面 -> 外周长边恰有 12 条）
        Selection s2;
        resetSelection(m, topo, s2);
        s2.mode = SelMode::Face;
        std::fill(s2.faces.begin(), s2.faces.end(), static_cast<std::uint8_t>(1));
        syncSelectionMasks(m, topo, s2);
        const ToolResult rEP = selectEdgePerimeter(m, topo, s2);
        TEST_CHECK(rEP.ok && s2.mode == SelMode::Edge && rEP.changed == 12);

        // 到环形边 + 沿循环方向扩大/收缩 + 到 UV 循环边
        const std::uint32_t midEdge = topo.findEdge(5, 6); // 第 1 行中间水平边
        TEST_CHECK(midEdge != kInvalidIndex);
        Selection sRing;
        resetSelection(m, topo, sRing);
        sRing.mode = SelMode::Edge;
        sRing.edges[midEdge] = 1;
        syncSelectionMasks(m, topo, sRing);
        const ToolResult rRing = selectEdgeRing(m, topo, sRing);
        TEST_CHECK(rRing.ok && sRing.mode == SelMode::Edge && rRing.changed == 4); // 4 条平行水平边

        Selection sLoop;
        resetSelection(m, topo, sLoop);
        sLoop.mode = SelMode::Edge;
        sLoop.edges[midEdge] = 1;
        syncSelectionMasks(m, topo, sLoop);
        const ToolResult rGL = growSelectionAlongLoop(m, topo, sLoop);
        TEST_CHECK(rGL.ok && rGL.changed == 2 && sLoop.count() == 3); // 整条 3 段水平循环边
        const ToolResult rSL = shrinkSelectionAlongLoop(m, topo, sLoop);
        TEST_CHECK(rSL.ok && rSL.changed == 2 && sLoop.count() == 1); // 缩回中间 1 段

        const ToolResult rUvLoop = selectUvEdgeLoop(m, topo, sLoop);
        TEST_CHECK(rUvLoop.ok && sLoop.mode == SelMode::Vertex && rUvLoop.changed == 4);

        // 到 UV 周长 / 到顶点周长（全选 9 面 -> 外圈 12 个顶点，内部 4 点排除）
        Selection sPerim;
        resetSelection(m, topo, sPerim);
        sPerim.mode = SelMode::Face;
        std::fill(sPerim.faces.begin(), sPerim.faces.end(), static_cast<std::uint8_t>(1));
        syncSelectionMasks(m, topo, sPerim);
        const ToolResult rUvP = selectUvPerimeter(m, topo, sPerim);
        TEST_CHECK(rUvP.ok && sPerim.mode == SelMode::Vertex && rUvP.changed == 12);

        Selection sVertP;
        resetSelection(m, topo, sVertP);
        sVertP.mode = SelMode::Face;
        std::fill(sVertP.faces.begin(), sVertP.faces.end(), static_cast<std::uint8_t>(1));
        syncSelectionMasks(m, topo, sVertP);
        const ToolResult rVP = selectVertexPerimeter(m, topo, sVertP);
        TEST_CHECK(rVP.ok && sVertP.mode == SelMode::Vertex && rVP.changed == 12);

        // 到面路径（选左下角面 0 与右上角面 8 -> BFS 最短路径共 5 面）
        Selection sFP;
        resetSelection(m, topo, sFP);
        sFP.mode = SelMode::Face;
        sFP.faces[0] = 1;
        sFP.faces[8] = 1;
        syncSelectionMasks(m, topo, sFP);
        const ToolResult rFP = selectFacePath(m, topo, sFP);
        TEST_CHECK(rFP.ok && sFP.mode == SelMode::Face && rFP.changed == 5);

        // 到包含的面 vs 到连接面（选中中心面 4 的 4 个角点：5,6,9,10 -> 包含面=1，连接面=9）
        Selection sCF;
        resetSelection(m, topo, sCF);
        sCF.mode = SelMode::Vertex;
        sCF.verts[5] = sCF.verts[6] = sCF.verts[9] = sCF.verts[10] = 1;
        syncSelectionMasks(m, topo, sCF);
        Selection sConn = sCF;
        const ToolResult rCF = selectContainedFaces(m, topo, sCF);
        TEST_CHECK(rCF.ok && sCF.mode == SelMode::Face && rCF.changed == 1 && sCF.faces[4] == 1);
        const ToolResult rConn = selectConnectedFaces(m, topo, sConn);
        TEST_CHECK(rConn.ok && sConn.mode == SelMode::Face && rConn.changed == 9);

        // 到面周长（全选 9 面 -> 外围 8 面，中心面 4 排除）
        Selection sFPerim;
        resetSelection(m, topo, sFPerim);
        sFPerim.mode = SelMode::Face;
        std::fill(sFPerim.faces.begin(), sFPerim.faces.end(), static_cast<std::uint8_t>(1));
        syncSelectionMasks(m, topo, sFPerim);
        const ToolResult rFPerim = selectFacePerimeter(m, topo, sFPerim);
        TEST_CHECK(rFPerim.ok && sFPerim.mode == SelMode::Face && rFPerim.changed == 8 && sFPerim.faces[4] == 0);
    }

    // 9) 顶点模式「创建 UV 壳」：选中中心面 4 的 4 个顶点切开独立为第 2 个 UV 壳
    {
        Mesh m = procedural::makeGrid(3, 3);
        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 1);

        Selection vSel;
        resetSelection(m, topo, vSel);
        vSel.mode = SelMode::Vertex;
        vSel.verts[5] = vSel.verts[6] = vSel.verts[9] = vSel.verts[10] = 1;
        syncSelectionMasks(m, topo, vSel);

        const SplitResult sr = createUvShellFromSelection(m, topo, vSel, nullptr);
        TEST_CHECK(sr.ok && sr.splitEdges == 4 && sr.newUvVertices > 0);
        TEST_CHECK(topo.islandCount() == 2);
        for (const Corner& c : m.corners) {
            TEST_CHECK(c.uv < m.uvs.size());
        }
    }
}

void testBatch101GhostUvFilteringAndWriteBackSafety()
{
    Mesh m = procedural::makeGrid(2, 2); // 4 面, 9 个活跃 UV 点 (0..8)
    const std::size_t liveUvCount = m.uvs.size();
    TEST_CHECK(liveUvCount == 9);

    // 模拟 3ds Max Detach 后 MNMap / Editable Mesh 残留的 3 个未引用（degree==0）幽灵 UV 点
    const std::uint32_t g0 = m.addUv(Vec2{50.0f, -30.0f});
    const std::uint32_t g1 = m.addUv(Vec2{0.5f, 0.5f});
    const std::uint32_t g2 = m.addUv(Vec2{-12.0f, 18.0f});
    TEST_CHECK(m.uvs.size() == liveUvCount + 3); // 保留原数组长度以确保坐标写回 TV index 1-to-1 安全

    // 1) uvBounds 过滤孤立幽灵点，不被 (50,-30) / (-12,18) 拉偏
    const Rect2 b = m.uvBounds();
    TEST_CHECK(b.min.u >= -1e-5f && b.max.u <= 1.0f + 1e-5f);
    TEST_CHECK(b.min.v >= -1e-5f && b.max.v <= 1.0f + 1e-5f);

    // 2) Topology：幽灵点无所属孤岛，活跃点均有效
    UvTopology topo;
    topo.build(m);
    for (std::uint32_t i = 0; i < liveUvCount; ++i) {
        TEST_CHECK(topo.vertexIsland(i) != kInvalidIndex);
    }
    TEST_CHECK(topo.vertexIsland(g0) == kInvalidIndex);
    TEST_CHECK(topo.vertexIsland(g1) == kInvalidIndex);
    TEST_CHECK(topo.vertexIsland(g2) == kInvalidIndex);

    // 3) PickIndex：点选与框选均不命中幽灵点
    PickIndex pick;
    pick.build(m, topo);
    const PickHit hitGhost = pick.pickVertex(m, Vec2{50.0f, -30.0f}, 0.5f);
    TEST_CHECK(!hitGhost.hit);
    const std::vector<std::uint32_t> boxed = pick.verticesInRect(m, Rect2{Vec2{-100.0f, -100.0f}, Vec2{100.0f, 100.0f}});
    TEST_CHECK(boxed.size() == liveUvCount);
    for (const std::uint32_t vi : boxed) {
        TEST_CHECK(vi < liveUvCount);
    }

    // 4) Selection：全选 / 反选 / 同步均不选中幽灵点
    Selection sel;
    resetSelection(m, topo, sel);
    sel.mode = SelMode::Vertex;
    selectAll(m, topo, sel);
    TEST_CHECK(sel.count() == liveUvCount);
    TEST_CHECK(sel.verts[g0] == 0 && sel.verts[g1] == 0 && sel.verts[g2] == 0);

    sel.verts[0] = 0;
    invertSelection(m, topo, sel);
    TEST_CHECK(sel.count() == 1 && sel.verts[0] == 1);
    TEST_CHECK(sel.verts[g0] == 0 && sel.verts[g1] == 0 && sel.verts[g2] == 0);

    sel.verts[g0] = 1;
    syncSelectionMasks(m, topo, sel);
    TEST_CHECK(sel.verts[g0] == 0);

    // 5) RenderBuffers：所有绘制索引均合法且不引用幽灵点
    const RenderBuffers rb = buildRenderBuffers(m);
    for (const std::uint32_t idx : rb.fillIndices) {
        TEST_CHECK(idx < liveUvCount);
    }
    for (const std::uint32_t idx : rb.edgeIndices) {
        TEST_CHECK(idx < liveUvCount);
    }
    for (const std::uint32_t idx : rb.seamIndices) {
        TEST_CHECK(idx < liveUvCount);
    }
}

void testBatch101AutoProjectSelectionOnly()
{
    auto snapshotFaceCornerUvs = [](const Mesh& m, std::size_t f) {
        std::vector<Vec2> out;
        const Face& fc = m.faces[f];
        out.reserve(fc.cornerCount);
        for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
            out.push_back(m.uvs[m.corners[fc.firstCorner + k].uv]);
        }
        return out;
    };

    // 1) 面选区 + 自动 6 向投影（Box）：仅投影选中面，未选中面 UV 坐标逐位不变
    {
        Mesh m = procedural::makeCube();
        for (Vec2& uv : m.uvs) {
            uv.u += 10.0f;
            uv.v += 20.0f;
        }
        std::vector<std::vector<Vec2>> beforeFaces(m.faces.size());
        for (std::size_t f = 0; f < m.faces.size(); ++f) {
            beforeFaces[f] = snapshotFaceCornerUvs(m, f);
        }

        UvTopology topo;
        topo.build(m);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces[0] = 1;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = projectUvs(m, topo, ProjectionKind::Box, 2, &sel);
        TEST_CHECK(r.ok && r.changed == static_cast<int>(m.faces[0].cornerCount));

        // 选中面 0 已投影至 [0,1] 区间
        const std::vector<Vec2> f0After = snapshotFaceCornerUvs(m, 0);
        for (const Vec2& p : f0After) {
            TEST_CHECK(p.u >= -1e-5f && p.u <= 1.0f + 1e-5f);
            TEST_CHECK(p.v >= -1e-5f && p.v <= 1.0f + 1e-5f);
        }
        // 未选中面 1..5 UV 坐标逐位不变
        for (std::size_t f = 1; f < m.faces.size(); ++f) {
            const std::vector<Vec2> after = snapshotFaceCornerUvs(m, f);
            TEST_CHECK(after.size() == beforeFaces[f].size());
            for (std::size_t k = 0; k < after.size(); ++k) {
                TEST_CHECK(after[k].u == beforeFaces[f][k].u && after[k].v == beforeFaces[f][k].v);
            }
        }
    }

    // 2) 边选区 + 自动平面投影：仅投影关联面，不波及非关联面
    {
        Mesh m = procedural::makeGrid(2, 2); // 4 面：0,1,2,3
        for (Vec2& uv : m.uvs) {
            uv.u += 5.0f;
            uv.v += 7.0f;
        }
        const std::vector<Vec2> f3Before = snapshotFaceCornerUvs(m, 3); // 右上面 3，与左下边 (0,1) 无关

        UvTopology topo;
        topo.build(m);
        const std::uint32_t e01 = topo.findEdge(0, 1);
        TEST_CHECK(e01 != kInvalidIndex);
        Selection sel;
        resetSelection(m, topo, sel);
        sel.mode = SelMode::Edge;
        sel.edges[e01] = 1;
        syncSelectionMasks(m, topo, sel);

        const ToolResult r = projectUvs(m, topo, ProjectionKind::Planar, -1, &sel);
        TEST_CHECK(r.ok && r.changed > 0);

        const std::vector<Vec2> f3After = snapshotFaceCornerUvs(m, 3);
        TEST_CHECK(f3After.size() == f3Before.size());
        for (std::size_t k = 0; k < f3After.size(); ++k) {
            TEST_CHECK(f3After[k].u == f3Before[k].u && f3After[k].v == f3Before[k].v);
        }
    }

    // 3) 空选区：按原有语义投影整个物体
    {
        Mesh m = procedural::makeCube();
        for (Vec2& uv : m.uvs) {
            uv.u += 10.0f;
            uv.v += 20.0f;
        }
        UvTopology topo;
        topo.build(m);
        Selection emptySel;
        resetSelection(m, topo, emptySel);

        const ToolResult r = projectUvs(m, topo, ProjectionKind::Box, 2, &emptySel);
        TEST_CHECK(r.ok && r.changed == static_cast<int>(m.corners.size()));
        for (const Vec2& p : m.uvs) {
            TEST_CHECK(p.u >= -1e-5f && p.u <= 1.0f + 1e-5f);
            TEST_CHECK(p.v >= -1e-5f && p.v <= 1.0f + 1e-5f);
        }
    }
}

} // namespace

int runUvToolsTests()
{
    testSelectionTools();
    testGroupCuts();
    testIslandTools();
    testCopyUdim();
    testLinearAlign();
    testStraightenEdges();
    testSmartSeamTopologyOpen();
    testProjectionAuto();
    testUvMarkerPersist();
    testAlignIslandsToSelectedEdge();
    testSelectOverlappingFaces();
    testBatch73CoreFixes();
    testBatch77UvCoreUpgrades();
    testBatch78MultiStitchAnchor();
    testBatch87MayaHotboxBatch1Tools();
    testBatch88MayaHotboxBatch2Tools();
    testBatch90MayaHotboxBatch3Tools();
    testBatch91InteractionAndUndoFixes();
    testBatch99MayaHotboxPracticalItems();
    testBatch101GhostUvFilteringAndWriteBackSafety();
    testBatch101AutoProjectSelectionOnly();
    return 0;
}
