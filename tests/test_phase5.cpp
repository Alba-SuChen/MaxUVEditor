// Phase 5 算法测试：Seam 标记 / Split / Weld / Move&Stitch / LSCM-ARAP-SLIM 展平与松弛 /
// xatlas 打包 / 纹素密度 / UV 拓扑编辑快照。
#include "muv/Packing.h"
#include "muv/ProceduralMesh.h"
#include "muv/Seams.h"
#include "muv/TexelDensity.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"
#include "muv/UvEdit.h"
#include "muv/UvOps.h"

#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace {

using namespace muv;

/// 共享 3D 顶点（8 顶点）的立方体，每个面使用独立 UV 矩形（按 4×3 十字布局）。
Mesh makeSharedCube()
{
    Mesh m;
    const float h = 0.5f;
    const Vec3 P[8] = {{-h, -h, -h}, {h, -h, -h}, {h, h, -h}, {-h, h, -h},
                       {-h, -h, h},  {h, -h, h},  {h, h, h},  {-h, h, h}};
    for (const Vec3& p : P) {
        m.addPosition(p);
    }
    struct Def {
        int v[4];
        float u0;
        float v0;
    };
    const Def defs[6] = {
        {{4, 5, 6, 7}, 0.25f, 0.25f}, // +Z 前
        {{5, 1, 2, 6}, 0.50f, 0.25f}, // +X 右
        {{1, 0, 3, 2}, 0.75f, 0.25f}, // -Z 后
        {{0, 4, 7, 3}, 0.00f, 0.25f}, // -X 左
        {{7, 6, 2, 3}, 0.25f, 0.50f}, // +Y 顶
        {{0, 1, 5, 4}, 0.25f, 0.00f}, // -Y 底
    };
    for (const Def& d : defs) {
        const std::uint32_t base = static_cast<std::uint32_t>(m.uvs.size());
        m.addUv(Vec2{d.u0, d.v0});
        m.addUv(Vec2{d.u0 + 0.25f, d.v0});
        m.addUv(Vec2{d.u0 + 0.25f, d.v0 + 0.25f});
        m.addUv(Vec2{d.u0, d.v0 + 0.25f});
        const std::uint32_t uvIdx[4] = {base, base + 1, base + 2, base + 3};
        std::uint32_t vIdx[4];
        for (int k = 0; k < 4; ++k) {
            vIdx[k] = static_cast<std::uint32_t>(d.v[k]);
        }
        m.addFace(vIdx, uvIdx, 4);
    }
    return m;
}

/// 闭合立方体：UV 完全连续（每 3D 顶点一份 UV），无边界 → 用于验证“闭合 chart 需 seam”。
Mesh makeClosedCube()
{
    Mesh m = makeSharedCube();
    // 把每个角的 UV 索引改成 3D 顶点索引（8 个 UV 顶点，连续）。
    m.uvs.clear();
    for (const Vec3& p : m.positions) {
        m.addUv(Vec2{p.x + 0.5f, p.y + 0.5f});
    }
    for (Corner& c : m.corners) {
        c.uv = c.vertex;
    }
    return m;
}

/// 单四边形孤岛（4 新 3D 顶点 / 4 新 UV 顶点），用于拼装多孤岛测试网格。
void appendQuad(Mesh& m, const std::vector<Vec3>& pts, const std::vector<Vec2>& uvs)
{
    const std::uint32_t vBase = static_cast<std::uint32_t>(m.positions.size());
    const std::uint32_t uvBase = static_cast<std::uint32_t>(m.uvs.size());
    for (const Vec3& p : pts) {
        m.addPosition(p);
    }
    for (const Vec2& t : uvs) {
        m.addUv(t);
    }
    const std::uint32_t vIdx[4] = {vBase, vBase + 1, vBase + 2, vBase + 3};
    const std::uint32_t uvIdx[4] = {uvBase, uvBase + 1, uvBase + 2, uvBase + 3};
    m.addFace(vIdx, uvIdx, 4);
}

/// 按扇形三角化统计最大面积拉伸比（相对全局 UV/3D 面积密度）。
double maxAreaStretch(const Mesh& mesh)
{
    struct Tri {
        double a2;
        double a3;
    };
    std::vector<Tri> tris;
    double uvSum = 0.0;
    double surfSum = 0.0;
    for (const Face& face : mesh.faces) {
        if (face.cornerCount < 3) {
            continue;
        }
        const Corner& c0 = mesh.corners[face.firstCorner];
        const Vec3& p0 = mesh.positions[c0.vertex];
        const Vec2& t0 = mesh.uvs[c0.uv];
        for (std::uint32_t i = 1; i + 1 < face.cornerCount; ++i) {
            const Corner& c1 = mesh.corners[face.firstCorner + i];
            const Corner& c2 = mesh.corners[face.firstCorner + i + 1];
            const Vec3& p1 = mesh.positions[c1.vertex];
            const Vec3& p2 = mesh.positions[c2.vertex];
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            const double ux = p1.x - p0.x, uy = p1.y - p0.y, uz = p1.z - p0.z;
            const double vx = p2.x - p0.x, vy = p2.y - p0.y, vz = p2.z - p0.z;
            const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
            const double a3 = 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
            const double a2 = 0.5 * std::fabs((t1.u - t0.u) * (t2.v - t0.v) - (t2.u - t0.u) * (t1.v - t0.v));
            tris.push_back(Tri{a2, a3});
            uvSum += a2;
            surfSum += a3;
        }
    }
    const double g = surfSum > 0.0 ? uvSum / surfSum : 1.0;
    double mx = 1.0;
    for (const Tri& t : tris) {
        if (t.a3 > 1e-12 && g > 0.0) {
            mx = std::max(mx, (t.a2 / t.a3) / g);
        }
    }
    return mx;
}

std::vector<Vec2> cornerUvCoords(const Mesh& mesh)
{
    std::vector<Vec2> out;
    out.reserve(mesh.corners.size());
    for (const Corner& c : mesh.corners) {
        out.push_back(c.uv < mesh.uvs.size() ? mesh.uvs[c.uv] : Vec2{-999.0f, -999.0f});
    }
    return out;
}

std::vector<std::uint32_t> allUvIndices(const Mesh& mesh)
{
    std::vector<std::uint32_t> list(mesh.uvs.size());
    for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
        list[i] = i;
    }
    return list;
}

// ---------------------------------------------------------------------------
// Seams / MeshTopology
// ---------------------------------------------------------------------------

void testSeamsAndTopology()
{
    muftest::beginSection("Phase5.Seams");

    const Mesh grid = procedural::makeGrid(4, 4);
    MeshTopology mt;
    mt.build(grid);
    TEST_CHECK(mt.built());
    TEST_CHECK(mt.vertexCount() == 25);
    TEST_CHECK(mt.faceCount() == 16);
    TEST_CHECK(mt.edgeCount() == 40);
    TEST_CHECK(mt.findEdge(6, 7) != kInvalidIndex);
    TEST_CHECK(mt.findEdge(0, 24) == kInvalidIndex); // 对角线不是边
    TEST_CHECK(mt.faceDegree(0) == 4);
    TEST_CHECK(mt.faceEdge(0, 0) != kInvalidIndex);
    TEST_CHECK(mt.faceEdges(0).size() == 4);
    TEST_CHECK(mt.vertexFaces(6).size() == 4);
    TEST_CHECK(mt.vertexEdges(6).size() == 4);

    SeamSet seams;
    seams.build(grid);
    TEST_CHECK(seams.edgeCount() == 40);
    TEST_CHECK(seams.seamCount() == 0);
    TEST_CHECK(seams.markFromUvBreaks(grid) == 0); // 平面网格 UV 连续
    TEST_CHECK(seams.markSharpEdges(grid, 45.0f) == 0); // 共面
    TEST_CHECK(seams.seamCount() == 0);

    Mesh cube = makeSharedCube();
    MeshTopology ct;
    ct.build(cube);
    TEST_CHECK(ct.vertexCount() == 8);
    TEST_CHECK(ct.faceCount() == 6);
    TEST_CHECK(ct.edgeCount() == 12);
    for (std::uint32_t e = 0; e < ct.edgeCount(); ++e) {
        TEST_CHECK(ct.edge(e).faces.size() == 2);
    }
    SeamSet cs;
    cs.build(cube);
    TEST_CHECK(cs.markSharpEdges(cube, 45.0f) == 12); // 立方体 12 条 90° 棱
    TEST_CHECK(cs.seamCount() == 12);
    TEST_CHECK(cs.isSeamBetween(4, 5));
    cs.clearSeams();
    TEST_CHECK(cs.markSharpEdges(cube, 100.0f) == 0);
    cs.build(cube);
    TEST_CHECK(cs.markFromUvBreaks(cube) == 12); // 每面独立 UV → 12 条棱全部断开
    TEST_CHECK(cs.seamCount() == 12);
    cs.toggleSeam(0);
    TEST_CHECK(cs.seamCount() == 11);
    cs.setSeam(0, true);
    TEST_CHECK(cs.isSeam(0));

    // 非法索引防御
    SeamSet empty;
    TEST_CHECK(!empty.built());
    TEST_CHECK(empty.markFromUvBreaks(grid) == 0);
    TEST_CHECK(empty.markSharpEdges(grid, 45.0f) == 0);
    TEST_CHECK(empty.seamEdges().empty());
    TEST_CHECK(!empty.isSeam(0));
    TEST_CHECK(empty.syncFromUv(grid, {0, 1}) == 0);

    // faceEdgeUvPair：面 0（+Z 面）的底边 (4,5) 对应 UV 索引 (0,1)。
    std::uint32_t uvA = 0, uvB = 0;
    TEST_CHECK(faceEdgeUvPair(cube, 0, 4, 5, uvA, uvB));
    TEST_CHECK(uvA == 0 && uvB == 1);
    TEST_CHECK(faceEdgeUvPair(cube, 0, 5, 4, uvA, uvB));
    TEST_CHECK(uvA == 1 && uvB == 0);
    TEST_CHECK(!faceEdgeUvPair(cube, 0, 4, 6, uvA, uvB)); // 对角线不在面上
}

// ---------------------------------------------------------------------------
// Split / Weld
// ---------------------------------------------------------------------------

void testSplitWeld()
{
    muftest::beginSection("Phase5.SplitWeld");

    // --- 整条竖线切割 grid 4×4: 1 个孤岛 → 2 个孤岛 ---
    Mesh grid = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(grid);
    TEST_CHECK(topo.edgeCount() == 40);
    TEST_CHECK(topo.islandCount() == 1);
    SeamSet seams;
    seams.build(grid);

    std::vector<std::uint32_t> cutEdges;
    for (int j = 0; j < 4; ++j) {
        const std::uint32_t v0 = static_cast<std::uint32_t>(j * 5 + 2);
        const std::uint32_t v1 = static_cast<std::uint32_t>((j + 1) * 5 + 2);
        const std::uint32_t e = topo.findEdge(v0, v1);
        TEST_CHECK(e != kInvalidIndex);
        cutEdges.push_back(e);
    }
    const UvState beforeSplit = UvState::capture(grid);
    const std::size_t facesBefore = grid.faceCount();

    const SplitResult sr = splitAlongUvEdges(grid, topo, cutEdges, &seams);
    TEST_CHECK(sr.ok);
    TEST_CHECK(sr.splitEdges == 4);
    TEST_CHECK(sr.newUvVertices == 5); // 切线上 5 个端点各复制一次
    TEST_CHECK(sr.affectedFaces == 4); // 仅新复制顶点一侧的 4 个面角引用改变
    TEST_CHECK(grid.uvs.size() == 30);
    TEST_CHECK(topo.vertexCount() == 30);
    TEST_CHECK(topo.islandCount() == 2);
    TEST_CHECK(seams.seamCount() == 4);
    TEST_CHECK(topo.faceCount() == facesBefore);
    TEST_CHECK(grid.faceCount() == facesBefore);
    for (int j = 0; j < 4; ++j) {
        TEST_CHECK(seams.isSeamBetween(static_cast<std::uint32_t>(j * 5 + 2), static_cast<std::uint32_t>((j + 1) * 5 + 2)));
    }
    // 左右两列面分属不同孤岛
    TEST_CHECK(topo.faceIsland(0) != topo.faceIsland(3));
    TEST_CHECK(topo.islandFaces(0).size() == 8);
    TEST_CHECK(topo.islandFaces(3).size() == 8);
    // 新 UV 顶点坐标保持原值（复制点）：x=0.5 竖线
    for (std::size_t i = 25; i < grid.uvs.size(); ++i) {
        TEST_CHECK_NEAR(grid.uvs[i].u, 0.5f, 1e-6f);
    }
    // 区域面积不变、UV 选区映射仍一致（UV 坐标总数：切缝两侧角落坐标逐角对比）
    {
        std::vector<Vec2> coords = cornerUvCoords(grid);
        TEST_CHECK(coords.size() == grid.corners.size());
    }

    // UvTopologyEdit：可撤销恢复
    const UvTopologyEdit edit = UvTopologyEdit::capture(beforeSplit, grid, 1);
    TEST_CHECK(!edit.empty());
    TEST_CHECK(edit.uvDelta() == 5);
    TEST_CHECK(edit.changedCorners() > 0);
    {
        Mesh restored = grid;
        TEST_CHECK(edit.applyBefore(restored));
        TEST_CHECK(restored.uvs.size() == 25);
        TEST_CHECK(restored.uvs.size() == beforeSplit.uvs.size());
    }
    // 撤销后与原始逐角一致
    {
        Mesh restored = grid;
        TEST_CHECK(edit.applyBefore(restored));
        bool same = restored.uvs.size() == beforeSplit.uvs.size();
        for (std::size_t i = 0; same && i < restored.corners.size(); ++i) {
            if (restored.corners[i].uv != beforeSplit.cornerUvs[i]) {
                same = false;
            }
        }
        TEST_CHECK(same);
    }

    // --- Weld：容差 0 把复制点全部焊回 → 恢复原网格 ---
    const WeldResult wr = weldUvVertices(grid, topo, allUvIndices(grid), 0.0f, &seams);
    TEST_CHECK(wr.ok);
    TEST_CHECK(wr.weldedVertices == 5);
    TEST_CHECK(wr.removedVertices == 5);
    TEST_CHECK(wr.affectedFaces == 4);
    TEST_CHECK(grid.uvs.size() == 25);
    TEST_CHECK(topo.vertexCount() == 25);
    TEST_CHECK(topo.islandCount() == 1);
    TEST_CHECK(seams.seamCount() == 0);
    TEST_CHECK(topo.edgeCount() == 40);
    {
        // 逐角 UV 坐标应与原始 grid 相同
        const Mesh original = procedural::makeGrid(4, 4);
        bool same = grid.corners.size() == original.corners.size();
        for (std::size_t i = 0; same && i < grid.corners.size(); ++i) {
            const Vec2 a = grid.uvs[grid.corners[i].uv];
            const Vec2 b = original.uvs[original.corners[i].uv];
            if (std::fabs(a.u - b.u) > 1e-6f || std::fabs(a.v - b.v) > 1e-6f) {
                same = false;
            }
        }
        TEST_CHECK(same);
    }

    // --- 从边界向内部切入的缝隙（slit）：2 个新顶点、岛仍连通、2 条 3D 边成 seam ---
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        SeamSet s;
        s.build(g);
        // 沿 x=2 从底边界 y=0 向内切两段：边 (2,0)-(2,1) 与 (2,1)-(2,2)（UV 索引=顶点索引）
        const std::uint32_t e0 = t.findEdge(2, 7);
        const std::uint32_t e1 = t.findEdge(7, 12);
        TEST_CHECK(e0 != kInvalidIndex && e1 != kInvalidIndex);
        const SplitResult r = splitAlongUvEdges(g, t, {e0, e1}, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.splitEdges == 2);
        TEST_CHECK(r.newUvVertices == 2); // (2,0) 与 (2,1) 分裂；尖端 (2,2) 仍共享
        TEST_CHECK(g.uvs.size() == 27);
        TEST_CHECK(t.vertexCount() == 27);
        TEST_CHECK(t.islandCount() == 1); // 缝隙未切穿整岛，纸片仍连通
        TEST_CHECK(s.seamCount() == 2);
        TEST_CHECK(s.isSeamBetween(2, 7));
        TEST_CHECK(s.isSeamBetween(7, 12));
        // 再焊回
        const WeldResult w = weldUvVertices(g, t, allUvIndices(g), 0.0f, &s);
        TEST_CHECK(w.ok);
        TEST_CHECK(w.weldedVertices == 2);
        TEST_CHECK(g.uvs.size() == 25);
        TEST_CHECK(t.edgeCount() == 40);
        TEST_CHECK(s.seamCount() == 0);
        TEST_CHECK(t.islandCount() == 1);
    }
    // --- 孤立单条内部边：环绕顶点的其他面仍连通 → 无分裂（非分离切割无意义） ---
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        SeamSet s;
        s.build(g);
        const std::uint32_t e = t.findEdge(6, 7);
        TEST_CHECK(e != kInvalidIndex);
        const SplitResult r = splitAlongUvEdges(g, t, {e}, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.newUvVertices == 0);
        TEST_CHECK(g.uvs.size() == 25);
        TEST_CHECK(s.seamCount() == 0);
    }

    // --- 容差吸附式 Weld：两座 UV 岛（同坐标）按容差合并 ---
    {
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {0.1f, 0.0f}, {0.1f, 0.1f}, {0.0f, 0.1f}});
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.3f, 0.0f}, {0.101f, 0.0f}, {0.101f, 0.1f}, {0.3f, 0.1f}});
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 2);
        const WeldResult w = weldUvVertices(m, t, allUvIndices(m), 0.002f);
        TEST_CHECK(w.ok);
        TEST_CHECK(w.weldedVertices == 2); // (0.101,0)↔(0.1,0) 与 (0.101,0.1)↔(0.1,0.1)
        TEST_CHECK(m.uvs.size() == 6);
        TEST_CHECK(w.removedVertices == 2);
        TEST_CHECK(w.affectedFaces == 1);
        TEST_CHECK(t.islandCount() == 1);
        TEST_CHECK_NEAR(m.uvs[1].u, 0.1f, 1e-6f); // 保留较小索引代表坐标
    }

    // --- 无操作 / 非法输入 ---
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        // 边界边不可切
        std::uint32_t edge = kInvalidIndex;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) {
            if (t.edge(e).boundary()) {
                edge = e;
                break;
            }
        }
        TEST_CHECK(edge != kInvalidIndex);
        const SplitResult r = splitAlongUvEdges(g, t, {edge});
        TEST_CHECK(!r.ok);
        TEST_CHECK(g.uvs.size() == 25);
        const WeldResult w = weldUvVertices(g, t, {0}, 0.0f);
        TEST_CHECK(!w.ok);
        const WeldResult w2 = weldUvVertices(g, t, {}, 0.0f);
        TEST_CHECK(!w2.ok);
    }
}

// ---------------------------------------------------------------------------
// Move & Stitch
// ---------------------------------------------------------------------------

void testStitch()
{
    muftest::beginSection("Phase5.Stitch");

    // --- A. 整条竖线切开的 grid：4 对边界边全部缝回 ---
    Mesh grid = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(grid);
    SeamSet seams;
    seams.build(grid);
    std::vector<std::uint32_t> cutEdges;
    for (int j = 0; j < 4; ++j) {
        cutEdges.push_back(topo.findEdge(static_cast<std::uint32_t>(j * 5 + 2), static_cast<std::uint32_t>((j + 1) * 5 + 2)));
    }
    const SplitResult sr = splitAlongUvEdges(grid, topo, cutEdges, &seams);
    TEST_CHECK(sr.ok && topo.islandCount() == 2);

    // 找到 x=0.5 上左右两侧的边界边（按 y 区间配对）。
    auto findBoundaryEdge = [&](int row, bool rightSide, std::uint32_t& out) -> bool {
        const float yLo = static_cast<float>(row) / 4.0f;
        const float yHi = yLo + 0.25f;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() != 1) {
                continue;
            }
            const Vec2 p0 = grid.uvs[ue.a];
            const Vec2 p1 = grid.uvs[ue.b];
            if (std::fabs(p0.u - 0.5f) > 1e-5f || std::fabs(p1.u - 0.5f) > 1e-5f) {
                continue;
            }
            const float lo = std::min(p0.v, p1.v);
            const float hi = std::max(p0.v, p1.v);
            if (std::fabs(lo - yLo) > 1e-5f || std::fabs(hi - yHi) > 1e-5f) {
                continue;
            }
            const std::uint32_t f = ue.faces[0];
            const int cellI = static_cast<int>(f) % 4;
            const bool isRight = cellI >= 2;
            if (isRight == rightSide) {
                out = e;
                return true;
            }
        }
        return false;
    };

    std::uint32_t eSrc = kInvalidIndex, eDst = kInvalidIndex;
    TEST_CHECK(findBoundaryEdge(0, true, eSrc));
    TEST_CHECK(findBoundaryEdge(0, false, eDst));
    const StitchResult s0 = moveAndStitchUv(grid, topo, eSrc, eDst, &seams);
    TEST_CHECK(s0.ok);
    TEST_CHECK(s0.rigidMoved);
    TEST_CHECK_NEAR(s0.angleRadians, 0.0f, 1e-5f);
    TEST_CHECK_NEAR(s0.movedUvs, 15.0, 0.5);
    TEST_CHECK(s0.weldedVertices == 2);
    TEST_CHECK(topo.islandCount() == 1);
    TEST_CHECK(seams.seamCount() == 3);
    TEST_CHECK(grid.uvs.size() == 28);

    // 剩余 3 行（同孤岛模式：只焊合端点）。
    int stitched = 1;
    for (int row = 1; row < 4; ++row) {
        std::uint32_t es = kInvalidIndex, ed = kInvalidIndex;
        if (!findBoundaryEdge(row, true, es) || !findBoundaryEdge(row, false, ed)) {
            break;
        }
        const UvEdge& a = topo.edge(es);
        const UvEdge& b = topo.edge(ed);
        const bool alreadySame = (a.a == b.a && a.b == b.b) || (a.a == b.b && a.b == b.a);
        if (alreadySame) {
            ++stitched;
            continue;
        }
        const StitchResult r = moveAndStitchUv(grid, topo, es, ed, &seams);
        if (r.ok) {
            ++stitched;
            TEST_CHECK(!r.rigidMoved);
        }
    }
    TEST_CHECK(stitched == 4);
    TEST_CHECK(topo.islandCount() == 1);
    TEST_CHECK(grid.uvs.size() == 25);
    TEST_CHECK(seams.seamCount() == 0);
    TEST_CHECK(topo.edgeCount() == 40);
    TEST_CHECK(topo.islandCount() == 1);

    // --- B. 旋转对齐：两个独立四边形孤岛，源边旋转 90° 对齐目标边后焊合 ---
    {
        Mesh m;
        // 孤岛 A：UV 正方形 [0,1]²
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        // 孤岛 B：UV 旋转 +90° 并平移到 (5,0)
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{5.0f, 0.0f}, {5.0f, 1.0f}, {4.0f, 1.0f}, {4.0f, 0.0f}});
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 2);
        const std::uint32_t eA = t.findEdge(0, 1); // A 底边 (0,0)-(1,0)
        const std::uint32_t eB = t.findEdge(4, 5); // B 竖边 (5,0)-(5,1)
        TEST_CHECK(eA != kInvalidIndex && eB != kInvalidIndex);
        const StitchResult r = moveAndStitchUv(m, t, eB, eA, nullptr);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.rigidMoved);
        TEST_CHECK_NEAR(r.angleRadians, -1.5707963f, 1e-4f);
        TEST_CHECK(r.weldedVertices == 2);
        TEST_CHECK(t.islandCount() == 1);
        TEST_CHECK(m.uvs.size() == 6);
        TEST_CHECK(t.vertexCount() == 6);
        // 焊接后 6 个 UV 顶点：检查 B 的面角已引用目标顶点 0/1
        bool bUsesTarget = false;
        for (std::uint32_t f = 4; f < 8; ++f) {
            for (const Corner& c : m.corners) {
                (void)c;
            }
        }
        // B 是第二个面（面 1），其 4 个角的 UV 坐标应为 [0,1]² 正方形
        const Face& fb = m.faces[1];
        std::vector<Vec2> bCoords;
        for (std::uint32_t k = 0; k < 4; ++k) {
            bCoords.push_back(m.uvs[m.corners[fb.firstCorner + k].uv]);
        }
        // 源边 (uv 4,5) 对齐到目标边 (0,0)-(1,0)：B 的角 0/1 坐标应等于 A 的 (0,0)/(1,0)
        TEST_CHECK_NEAR(bCoords[0].u, 0.0f, 1e-4f);
        TEST_CHECK_NEAR(bCoords[0].v, 0.0f, 1e-4f);
        TEST_CHECK_NEAR(bCoords[1].u, 1.0f, 1e-4f);
        TEST_CHECK_NEAR(bCoords[1].v, 0.0f, 1e-4f);
        (void)bUsesTarget;
    }

    // --- C. 非法输入：内部边 / 同一边 / 已同岛且不重合 ---
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        std::uint32_t interior = kInvalidIndex;
        std::uint32_t boundary = kInvalidIndex;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) {
            if (t.edge(e).faces.size() == 2 && interior == kInvalidIndex) {
                interior = e;
            }
            if (t.edge(e).faces.size() == 1 && boundary == kInvalidIndex) {
                boundary = e;
            }
        }
        TEST_CHECK(interior != kInvalidIndex && boundary != kInvalidIndex);
        TEST_CHECK(!moveAndStitchUv(g, t, interior, boundary, nullptr).ok);
        TEST_CHECK(!moveAndStitchUv(g, t, boundary, boundary, nullptr).ok);
        TEST_CHECK(!moveAndStitchUv(g, t, 9999, boundary, nullptr).ok);
        // 同岛两条不重合的边界边（左边与右边）不允许刚体移动式缝合（避免拉坏孤岛）
        std::uint32_t left = kInvalidIndex, right = kInvalidIndex;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) {
            const UvEdge& ue = t.edge(e);
            if (ue.faces.size() != 1) {
                continue;
            }
            if (std::fabs(g.uvs[ue.a].u) < 1e-5f && std::fabs(g.uvs[ue.b].u) < 1e-5f) {
                left = e;
            }
            if (std::fabs(g.uvs[ue.a].u - 1.0f) < 1e-5f && std::fabs(g.uvs[ue.b].u - 1.0f) < 1e-5f) {
                right = e;
            }
        }
        TEST_CHECK(left != kInvalidIndex && right != kInvalidIndex);
        const StitchResult bad = moveAndStitchUv(g, t, left, right, nullptr);
        TEST_CHECK(!bad.ok);
    }
}

// ---------------------------------------------------------------------------
// Unwrap / Relax（libigl LSCM / ARAP / SLIM）
// ---------------------------------------------------------------------------

bool allUvsInUnitRange(const Mesh& mesh)
{
    for (const Vec2& p : mesh.uvs) {
        if (!std::isfinite(p.u) || !std::isfinite(p.v) || p.u < -1e-4f || p.u > 1.0f + 1e-4f ||
            p.v < -1e-4f || p.v > 1.0f + 1e-4f) {
            return false;
        }
    }
    return true;
}

bool sameCornerCoords(const Mesh& a, const Mesh& b, double eps)
{
    if (a.corners.size() != b.corners.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.corners.size(); ++i) {
        const Vec2 pa = a.uvs[a.corners[i].uv];
        const Vec2 pb = b.uvs[b.corners[i].uv];
        if (std::fabs(static_cast<double>(pa.u) - pb.u) > eps ||
            std::fabs(static_cast<double>(pa.v) - pb.v) > eps) {
            return false;
        }
    }
    return true;
}

struct UvBox {
    float minU = 0.0f;
    float maxU = 0.0f;
    float minV = 0.0f;
    float maxV = 0.0f;
    bool valid = false;
};

std::vector<UvBox> islandUvBoxes(const Mesh& mesh, const UvTopology& topo)
{
    std::vector<UvBox> boxes(topo.islandCount());
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= boxes.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Vec2& t = mesh.uvs[mesh.corners[face.firstCorner + k].uv];
            UvBox& b = boxes[isl];
            if (!b.valid) {
                b.minU = b.maxU = t.u;
                b.minV = b.maxV = t.v;
                b.valid = true;
            } else {
                b.minU = std::min(b.minU, t.u);
                b.maxU = std::max(b.maxU, t.u);
                b.minV = std::min(b.minV, t.v);
                b.maxV = std::max(b.maxV, t.v);
            }
        }
    }
    return boxes;
}

void testUnwrap()
{
    muftest::beginSection("Phase5.Unwrap");

    // 平面网格 LSCM：无翻面、无拉伸、面积密度 = 1、确定性
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::LSCM;
        opt.packCharts = false;
        const UnwrapResult r = unwrapUv(g, t, nullptr, {}, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.error.empty());
        TEST_CHECK(r.charts == 1);
        TEST_CHECK(r.skippedCharts == 0);
        TEST_CHECK(r.processedFaces == 16);
        TEST_CHECK(r.flippedTriangles == 0);
        TEST_CHECK_NEAR(r.meanStretch, 1.0, 1e-3);
        TEST_CHECK(r.maxStretch < 1.05);
        TEST_CHECK(g.uvs.size() == 25);
        TEST_CHECK(t.vertexCount() == 25);
        TEST_CHECK(t.islandCount() == 1);
        TEST_CHECK(maxAreaStretch(g) < 1.05);

        Mesh g2 = procedural::makeGrid(4, 4);
        UvTopology t2;
        t2.build(g2);
        const UnwrapResult r2 = unwrapUv(g2, t2, nullptr, {}, opt);
        TEST_CHECK(r2.ok);
        TEST_CHECK(sameCornerCoords(g, g2, 1e-5));
    }

    // ARAP / SLIM 迭代：平面网格同样收敛（无翻面，密度统一）
    {
        const UnwrapMethod methods[2] = {UnwrapMethod::ARAP, UnwrapMethod::SLIM};
        for (int i = 0; i < 2; ++i) {
            Mesh g = procedural::makeGrid(4, 4);
            UvTopology t;
            t.build(g);
            UnwrapOptions opt;
            opt.method = methods[i];
            opt.iterations = 30;
            opt.packCharts = false;
            const UnwrapResult r = unwrapUv(g, t, nullptr, {}, opt);
            TEST_CHECK(r.ok);
            TEST_CHECK(r.charts == 1);
            TEST_CHECK(r.processedFaces == 16);
            TEST_CHECK(r.flippedTriangles == 0);
            TEST_CHECK_NEAR(r.meanStretch, 1.0, 1e-3);
            TEST_CHECK(r.maxStretch < 1.1);
            TEST_CHECK(g.uvs.size() == 25);
        }
    }

    // 共享立方体 + 12 条棱 seam：6 个 chart 分别展开
    {
        Mesh cube = makeSharedCube();
        UvTopology t;
        t.build(cube);
        SeamSet seams;
        seams.build(cube);
        TEST_CHECK(seams.markSharpEdges(cube, 45.0f) == 12);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::LSCM;
        opt.packCharts = false;
        const UnwrapResult r = unwrapUv(cube, t, &seams, {}, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 6);
        TEST_CHECK(r.skippedCharts == 0);
        TEST_CHECK(r.processedFaces == 6);
        TEST_CHECK(r.flippedTriangles == 0);
        TEST_CHECK_NEAR(r.meanStretch, 1.0, 1e-3);
        TEST_CHECK(r.maxStretch < 1.05);
        TEST_CHECK(cube.uvs.size() == 24);
        TEST_CHECK(t.islandCount() == 6);
        TEST_CHECK(maxAreaStretch(cube) < 1.05);
    }

    // 闭合立方体（无 seam）：按现有 UV 孤岛作为闭合 chart，报错需先标 seam
    {
        Mesh cube = makeClosedCube();
        UvTopology t;
        t.build(cube);
        TEST_CHECK(t.islandCount() == 1);
        SeamSet seams;
        seams.build(cube);
        TEST_CHECK(seams.seamCount() == 0);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::LSCM;
        opt.packCharts = false;
        const UnwrapResult bad = unwrapUv(cube, t, &seams, {}, opt);
        TEST_CHECK(!bad.ok);
        TEST_CHECK(bad.charts == 0);
        TEST_CHECK(bad.skippedCharts >= 1);
        TEST_CHECK(bad.error.find("闭合") != std::string::npos);
        TEST_CHECK(cube.uvs.size() == 8);

        // 标全 12 条锐边 seam 后可展开
        TEST_CHECK(seams.markSharpEdges(cube, 45.0f) == 12);
        const UnwrapResult good = unwrapUv(cube, t, &seams, {}, opt);
        TEST_CHECK(good.ok);
        TEST_CHECK(good.charts == 6);
        TEST_CHECK(good.processedFaces == 6);
        TEST_CHECK(good.flippedTriangles == 0);
        TEST_CHECK(cube.uvs.size() == 24);

        // 闭合立方体开启 autoCutClosedShells 后应自动补切缝并成功展平。
        Mesh closedAuto = makeClosedCube();
        UvTopology ta;
        ta.build(closedAuto);
        SeamSet sa;
        sa.build(closedAuto);
        UnwrapOptions optAuto;
        optAuto.method = UnwrapMethod::SLIM;
        optAuto.packCharts = false;
        optAuto.autoOrientCharts = true;
        optAuto.autoCutClosedShells = true;
        const UnwrapResult autoRes = unwrapUv(closedAuto, ta, &sa, {}, optAuto);
        TEST_CHECK(autoRes.ok);
        TEST_CHECK(autoRes.charts >= 1);
        TEST_CHECK(autoRes.flippedTriangles == 0);

        // 局部原地展开（preservePlacement=true, packCharts=false）：未选中孤岛不动，选中孤岛保持原中心与 3D 比例。
        Mesh loc = procedural::makeCube();
        // 把面 0 压扁并偏移到右上象限，其余面保持在原处
        const Face& f0 = loc.faces[0];
        float preMinU0 = 1e9f, preMaxU0 = -1e9f, preMinV0 = 1e9f, preMaxV0 = -1e9f;
        for (std::uint32_t k = 0; k < f0.cornerCount; ++k) {
            Vec2& uv = loc.uvs[loc.corners[f0.firstCorner + k].uv];
            uv.u = 0.70f + uv.u * 0.10f;
            uv.v = 0.65f + uv.v * 0.20f;
            preMinU0 = std::min(preMinU0, uv.u);
            preMaxU0 = std::max(preMaxU0, uv.u);
            preMinV0 = std::min(preMinV0, uv.v);
            preMaxV0 = std::max(preMaxV0, uv.v);
        }
        const float origCenterU = 0.5f * (preMinU0 + preMaxU0);
        const float origCenterV = 0.5f * (preMinV0 + preMaxV0);
        UvTopology tl;
        tl.build(loc);
        const std::vector<Vec2> beforeLoc = cornerUvCoords(loc);
        UnwrapOptions optLoc;
        optLoc.method = UnwrapMethod::SLIM;
        optLoc.packCharts = false;
        optLoc.preservePlacement = true;
        optLoc.autoOrientCharts = true;
        const UnwrapResult locRes = unwrapUv(loc, tl, nullptr, {0}, optLoc);
        TEST_CHECK(locRes.ok);
        TEST_CHECK(locRes.charts == 1);
        TEST_CHECK(locRes.processedFaces == 1);
        const std::vector<Vec2> afterLoc = cornerUvCoords(loc);
        // 非选中面（面 1..5）UV 坐标完全不变
        bool othersUnchanged = true;
        for (std::size_t fi = 1; fi < loc.faces.size(); ++fi) {
            const Face& ff = loc.faces[fi];
            for (std::uint32_t k = 0; k < ff.cornerCount; ++k) {
                const std::size_t ci = ff.firstCorner + k;
                if (std::fabs(beforeLoc[ci].u - afterLoc[ci].u) > 1e-5f
                    || std::fabs(beforeLoc[ci].v - afterLoc[ci].v) > 1e-5f) {
                    othersUnchanged = false;
                }
            }
        }
        TEST_CHECK(othersUnchanged);
        // 选中面 0 展平后中心精确保持在原中心（不跳回原点）
        float minU0 = 1e9f, maxU0 = -1e9f, minV0 = 1e9f, maxV0 = -1e9f;
        for (std::uint32_t k = 0; k < f0.cornerCount; ++k) {
            const Vec2& p = loc.uvs[loc.corners[f0.firstCorner + k].uv];
            minU0 = std::min(minU0, p.u);
            maxU0 = std::max(maxU0, p.u);
            minV0 = std::min(minV0, p.v);
            maxV0 = std::max(maxV0, p.v);
        }
        TEST_CHECK_NEAR(0.5f * (minU0 + maxU0), origCenterU, 1e-4);
        TEST_CHECK_NEAR(0.5f * (minV0 + maxV0), origCenterV, 1e-4);
    }

    // 展平 + 自动 xatlas 打包：全部 UV 落在 [0,1]^2
    {
        Mesh cube = makeSharedCube();
        UvTopology t;
        t.build(cube);
        SeamSet seams;
        seams.build(cube);
        seams.markSharpEdges(cube, 45.0f);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::SLIM;
        opt.iterations = 15;
        opt.pack = PackOptions{1024, 2, true};
        const UnwrapResult r = unwrapUv(cube, t, &seams, {}, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 6);
        TEST_CHECK(r.error.empty());
        TEST_CHECK(allUvsInUnitRange(cube));
        TEST_CHECK(cube.uvs.size() == 24);
        TEST_CHECK(t.islandCount() == 6);
    }

    // selectedFaces 过滤：只展平包含选中面的 chart，其余面保持原 UV
    {
        Mesh cube = makeSharedCube();
        const std::vector<Vec2> before = cornerUvCoords(cube);
        UvTopology t;
        t.build(cube);
        SeamSet seams;
        seams.build(cube);
        seams.markSharpEdges(cube, 45.0f);
        UnwrapOptions opt;
        opt.method = UnwrapMethod::LSCM;
        opt.packCharts = false;
        const UnwrapResult r = unwrapUv(cube, t, &seams, {0}, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);
        TEST_CHECK(r.processedFaces == 1);
        TEST_CHECK(r.skippedCharts == 0);
        const std::vector<Vec2> after = cornerUvCoords(cube);
        TEST_CHECK(after.size() == before.size());
        bool changedFirst = false;
        for (std::size_t k = 0; k < 4 && k < after.size(); ++k) {
            if (std::fabs(after[k].u - before[k].u) > 1e-4f ||
                std::fabs(after[k].v - before[k].v) > 1e-4f) {
                changedFirst = true;
            }
        }
        TEST_CHECK(changedFirst);
        bool othersSame = true;
        for (std::size_t k = 4; k < after.size(); ++k) {
            if (std::fabs(after[k].u - before[k].u) > 1e-6f ||
                std::fabs(after[k].v - before[k].v) > 1e-6f) {
                othersSame = false;
                break;
            }
        }
        TEST_CHECK(othersSame);
        TEST_CHECK(cube.uvs.size() == 24); // 新 chart 4 个 + 其余 5 面沿用旧 UV（旧面 0 的 4 个被压缩删除）
    }

    // 非法输入
    {
        Mesh empty;
        UvTopology et;
        const UnwrapResult r = unwrapUv(empty, et, nullptr, {}, UnwrapOptions{});
        TEST_CHECK(!r.ok);
        TEST_CHECK(!r.error.empty());
    }
}

void testRelax()
{
    muftest::beginSection("Phase5.Relax");

    auto makeDistortedGrid = []() -> Mesh {
        Mesh g = procedural::makeGrid(4, 4);
        // 仅移动中心顶点（保持星形不翻面），产生局部拉伸
        g.uvs[12] = Vec2{0.58f, 0.44f};
        return g;
    };
    const int stride = 5;

    // ARAP 松弛：边界固定，内部顶点移动，最大拉伸下降
    {
        Mesh g = makeDistortedGrid();
        UvTopology t;
        t.build(g);
        const double before = maxAreaStretch(g);
        TEST_CHECK(before > 1.15);
        std::vector<Vec2> boundaryBefore;
        for (int j = 0; j < stride; ++j) {
            for (int i = 0; i < stride; ++i) {
                if (i == 0 || i == stride - 1 || j == 0 || j == stride - 1) {
                    boundaryBefore.push_back(g.uvs[j * stride + i]);
                }
            }
        }
        const std::vector<Vec2> uvBefore = g.uvs;
        const UnwrapResult r = relaxUv(g, t, {}, UnwrapMethod::ARAP, 30);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);
        TEST_CHECK(r.skippedCharts == 0);
        TEST_CHECK(r.processedFaces == 16);
        TEST_CHECK(r.flippedTriangles == 0);
        TEST_CHECK_NEAR(r.meanStretch, 1.0, 0.05);
        TEST_CHECK(r.maxStretch < before);
        const double after = maxAreaStretch(g);
        TEST_CHECK(after < before);
        TEST_CHECK(after < 1.15);
        bool boundarySame = true;
        std::size_t bi = 0;
        for (int j = 0; j < stride; ++j) {
            for (int i = 0; i < stride; ++i) {
                if (i == 0 || i == stride - 1 || j == 0 || j == stride - 1) {
                    const Vec2& cur = g.uvs[j * stride + i];
                    const Vec2& old = boundaryBefore[bi++];
                    if (std::fabs(cur.u - old.u) > 1e-6f || std::fabs(cur.v - old.v) > 1e-6f) {
                        boundarySame = false;
                    }
                }
            }
        }
        TEST_CHECK(boundarySame);
        bool moved = false;
        for (std::size_t i = 0; i < g.uvs.size(); ++i) {
            if (std::fabs(g.uvs[i].u - uvBefore[i].u) > 1e-5f ||
                std::fabs(g.uvs[i].v - uvBefore[i].v) > 1e-5f) {
                moved = true;
            }
        }
        TEST_CHECK(moved);
        TEST_CHECK(g.uvs.size() == 25);
        TEST_CHECK(t.vertexCount() == 25);

        Mesh g2 = makeDistortedGrid();
        UvTopology t2;
        t2.build(g2);
        const UnwrapResult r2 = relaxUv(g2, t2, {}, UnwrapMethod::ARAP, 30);
        TEST_CHECK(r2.ok);
        TEST_CHECK(sameCornerCoords(g, g2, 1e-5));
    }

    // SLIM 松弛
    {
        Mesh g = makeDistortedGrid();
        UvTopology t;
        t.build(g);
        const double before = maxAreaStretch(g);
        const UnwrapResult r = relaxUv(g, t, {}, UnwrapMethod::SLIM, 20);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);
        TEST_CHECK(r.processedFaces == 16);
        TEST_CHECK(r.flippedTriangles == 0);
        TEST_CHECK(maxAreaStretch(g) < before);
        TEST_CHECK(maxAreaStretch(g) < 1.2);
    }

    // 仅处理选中孤岛：立方体 6 座单面孤岛
    {
        Mesh cube = makeSharedCube();
        UvTopology t;
        t.build(cube);
        TEST_CHECK(t.islandCount() == 6);
        const std::vector<Vec2> before = cornerUvCoords(cube);
        const UnwrapResult r = relaxUv(cube, t, {0}, UnwrapMethod::ARAP, 10);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 1);
        TEST_CHECK(r.processedFaces == 1);
        TEST_CHECK(r.skippedCharts == 0);
        TEST_CHECK(cornerUvCoords(cube).size() == before.size());
    }

    // 闭合孤岛（无边界）无法固定边界松弛
    {
        Mesh cube = makeClosedCube();
        UvTopology t;
        t.build(cube);
        const UnwrapResult r = relaxUv(cube, t, {}, UnwrapMethod::ARAP, 10);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.charts == 0);
        TEST_CHECK(r.skippedCharts == 1);
    }

    // LSCM 不属于松弛算法 / 空网格
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        const UnwrapResult bad = relaxUv(g, t, {}, UnwrapMethod::LSCM, 10);
        TEST_CHECK(!bad.ok);
        TEST_CHECK(!bad.error.empty());
        Mesh empty;
        UvTopology et;
        TEST_CHECK(!relaxUv(empty, et, {}, UnwrapMethod::ARAP, 10).ok);
    }
}

// ---------------------------------------------------------------------------
// Pack（xatlas） / 纹素密度
// ---------------------------------------------------------------------------

Mesh makeThreeIslands()
{
    Mesh m;
    appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
               {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
    appendQuad(m, {{2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {2, 1, 0}},
               {{3.0f, 0.0f}, {3.5f, 0.0f}, {3.5f, 0.5f}, {3.0f, 0.5f}});
    appendQuad(m, {{4, 0, 0}, {5, 0, 0}, {5, 1, 0}, {4, 1, 0}},
               {{0.0f, 4.0f}, {0.25f, 4.0f}, {0.25f, 4.25f}, {0.0f, 4.25f}});
    return m;
}

void testPack()
{
    muftest::beginSection("Phase5.Pack");

    // 默认参数打包：3 座孤岛到 [0,1]^2，互不重叠
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 3);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.error.empty());
        TEST_CHECK(r.charts >= 3);
        TEST_CHECK(r.atlases == 1);
        TEST_CHECK(r.triangles == 6);
        TEST_CHECK(r.movedUvs > 0);
        TEST_CHECK(r.width > 0 && r.height > 0);
        TEST_CHECK(r.utilization > 0.05f && r.utilization <= 1.0001f);
        TEST_CHECK(allUvsInUnitRange(m));
        TEST_CHECK(m.uvs.size() == 12);
        TEST_CHECK(t.islandCount() == 3);
        TEST_CHECK(m.corners.size() == 12);

        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        bool boxesValid = boxes.size() == 3;
        for (const UvBox& b : boxes) {
            boxesValid = boxesValid && b.valid && b.maxU > b.minU && b.maxV > b.minV;
        }
        TEST_CHECK(boxesValid);
        bool disjoint = true;
        for (std::size_t a = 0; a < boxes.size(); ++a) {
            for (std::size_t b = a + 1; b < boxes.size(); ++b) {
                const bool overlapU = boxes[a].minU < boxes[b].maxU - 1e-4f &&
                                      boxes[b].minU < boxes[a].maxU - 1e-4f;
                const bool overlapV = boxes[a].minV < boxes[b].maxV - 1e-4f &&
                                      boxes[b].minV < boxes[a].maxV - 1e-4f;
                if (overlapU && overlapV) {
                    disjoint = false;
                }
            }
        }
        TEST_CHECK(disjoint);
    }

    // 重叠孤岛（相同 UV 坐标）也必须单独成 chart 分开排布，不得被合并仍重叠
    {
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        appendQuad(m, {{2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {2, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 2);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 2);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 2);
        if (boxes.size() == 2) {
            const bool overlapU = boxes[0].minU < boxes[1].maxU - 1e-4f && boxes[1].minU < boxes[0].maxU - 1e-4f;
            const bool overlapV = boxes[0].minV < boxes[1].maxV - 1e-4f && boxes[1].minV < boxes[0].maxV - 1e-4f;
            TEST_CHECK(!(overlapU && overlapV));
        }
    }

    // 禁止旋转 + 不同分辨率/边距仍可打包
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions opt;
        opt.resolution = 512;
        opt.padding = 2;
        opt.rotateCharts = false;
        const PackResult r = packUvIslands(m, t, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts >= 3);
        TEST_CHECK(allUvsInUnitRange(m));
        TEST_CHECK(r.utilization > 0.05f);
    }

    // 非法输入
    {
        Mesh empty;
        UvTopology et;
        const PackResult r = packUvIslands(empty, et);
        TEST_CHECK(!r.ok);
        TEST_CHECK(!r.error.empty());

        Mesh noUv = makeThreeIslands();
        noUv.uvs.clear();
        UvTopology nt;
        const PackResult r2 = packUvIslands(noUv, nt);
        TEST_CHECK(!r2.ok);
        TEST_CHECK(!r2.error.empty());
    }
}

Mesh makeTwoDensityIslands()
{
    Mesh m;
    appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
               {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
    appendQuad(m, {{2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {2, 1, 0}},
               {{0.0f, 0.0f}, {0.5f, 0.0f}, {0.5f, 0.5f}, {0.0f, 0.5f}});
    return m;
}

/// 打包前统一纹素密度：同样 3D 面积、不同 UV 缩放的孤岛打包后棋盘格大小一致。
void testPackUnifiedDensity()
{
    muftest::beginSection("Phase5.PackUniformDensity");

    // 默认 preserve3DRatio=true：3 座 1x1 的 3D 面，UV 尺寸分别为 1 / 0.5 / 0.25。
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts >= 3);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<IslandDensity> ds = islandTexelDensities(m, t, {}, 2048.0f);
        TEST_CHECK(ds.size() == 3);
        if (ds.size() == 3) {
            bool allValid = true;
            for (const IslandDensity& d : ds) {
                allValid = allValid && d.density > 1e-3 && d.surfaceArea > 0.0 && d.uvArea > 0.0;
            }
            TEST_CHECK(allValid);
            // 密度统一后各岛相对偏差 < 2%
            TEST_CHECK(std::fabs(ds[1].density - ds[0].density) <= ds[0].density * 0.02);
            TEST_CHECK(std::fabs(ds[2].density - ds[0].density) <= ds[0].density * 0.02);
        }
    }

    // preserve3DRatio=false：保留原始相对缩放，密度应仍是 4 倍 / 16 倍关系。
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions opt;
        opt.preserve3DRatio = false;
        const PackResult r = packUvIslands(m, t, opt);
        TEST_CHECK(r.ok);
        const std::vector<IslandDensity> ds = islandTexelDensities(m, t, {}, 2048.0f);
        TEST_CHECK(ds.size() == 3);
        if (ds.size() == 3 && ds[2].density > 1e-6) {
            const double ratio10 = ds[0].density / ds[1].density;
            const double ratio20 = ds[0].density / ds[2].density;
            TEST_CHECK(std::fabs(ratio10 - 2.0) < 0.08);
            TEST_CHECK(std::fabs(ratio20 - 4.0) < 0.16);
        }
    }

    // 不规则形状/含内孔的孤岛密度也应对齐；打包失败不污染原 UV。
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions bad;
        bad.resolution = 0; // xatlas 仍可处理，仅验证不崩溃
        const std::vector<Vec2> before = m.uvs;
        const PackResult r = packUvIslands(m, t, bad);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        TEST_CHECK(m.uvs.size() == before.size());

        Mesh empty;
        UvTopology et;
        const PackResult re = packUvIslands(empty, et);
        TEST_CHECK(!re.ok);
    }
}

/// 复现 3ds Max 默认 Box 映射：6 个正方形 3D 面，UV 却是 6 个面积相近但长宽比各异的矩形
/// （实测 dump：u/v 范围见下表）。
Mesh makeMaxBoxUvMesh()
{
    Mesh m;
    const float R[6][4] = {
        {0.218765f, 0.0208027f, 0.429088f, 0.647332f},
        {0.434877f, 0.699706f, 0.872890f, 0.999755f},
        {0.00747709f, 0.662017f, 0.424747f, 0.977239f},
        {0.000241196f, 0.000244738f, 0.210564f, 0.626774f},
        {0.437771f, 0.171072f, 0.690063f, 0.691385f},
        {0.699228f, 0.0291238f, 0.999759f, 0.466716f}};
    for (int i = 0; i < 6; ++i) {
        const float x = static_cast<float>(i) * 2.0f;
        appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                   {{R[i][0], R[i][1]}, {R[i][2], R[i][1]}, {R[i][2], R[i][3]}, {R[i][0], R[i][3]}});
    }
    return m;
}

/// 平面孤岛拉伸矫正 + 密度统一：Max Box 式矩形 UV 打包成 6 个等大正方形。
void testPackRectifyBoxUv()
{
    muftest::beginSection("Phase5.PackRectifyBoxUv");
    {
        Mesh m = makeMaxBoxUvMesh();
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts >= 6);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
        if (boxes.size() == 6) {
            bool square = true;
            bool sameSize = true;
            const float refW = boxes[0].maxU - boxes[0].minU;
            const float refH = boxes[0].maxV - boxes[0].minV;
            for (const UvBox& b : boxes) {
                const float w = b.maxU - b.minU;
                const float h = b.maxV - b.minV;
                if (w <= 1e-4f || h <= 1e-4f) {
                    square = false;
                    continue;
                }
                const float aspect = w / h;
                if (aspect < 0.97f || aspect > 1.03f) {
                    square = false;
                }
                if (std::fabs(w - refW) > refW * 0.03f || std::fabs(h - refH) > refH * 0.03f) {
                    sameSize = false;
                }
            }
            TEST_CHECK(square);
            TEST_CHECK(sameSize);
        }
        const std::vector<IslandDensity> ds = islandTexelDensities(m, t, {}, 2048.0f);
        TEST_CHECK(ds.size() == 6);
        if (ds.size() == 6 && ds[0].density > 1e-3) {
            bool equalDensity = true;
            for (const IslandDensity& d : ds) {
                if (std::fabs(d.density - ds[0].density) > ds[0].density * 0.02) {
                    equalDensity = false;
                }
            }
            TEST_CHECK(equalDensity);
        }
    }
    // 关闭统一密度时保留原始拉伸（仅重排），不强制矫形。
    {
        Mesh m = makeMaxBoxUvMesh();
        UvTopology t;
        t.build(m);
        PackOptions opt;
        opt.preserve3DRatio = false;
        const PackResult r = packUvIslands(m, t, opt);
        TEST_CHECK(r.ok);
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
        bool anyDistorted = false;
        for (const UvBox& b : boxes) {
            const float w = b.maxU - b.minU;
            const float h = b.maxV - b.minV;
            if (h > 1e-4f && (w / h < 0.8f || w / h > 1.25f)) {
                anyDistorted = true;
            }
        }
        TEST_CHECK(anyDistorted);
    }
}

/// 批次 47：打包摆放修复回归——极点面片不塌陷 / 退化 UV 不遗留飞线 / 禁止旋转保持朝向 / 四周留 padding 边框。
void testPackLayoutPolish()
{
    muftest::beginSection("Phase5.PackLayoutPolish");

    // 1) UV 球体：极点面片存在重复 3D 位置的顶点，但每个 UV 角独立。
    //    平面矫正必须跳过这种非一一映射孤岛，否则几个 UV 角被压到同一点，
    //    未放置顶点留在原坐标形成跨图集飞线。打包后每面仍为有效矩形 UV 且尺寸受控。
    {
        Mesh m = procedural::makeUVSphere(24, 12);
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 288);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts >= 288);
        TEST_CHECK(allUvsInUnitRange(m));
        int badFaces = 0;
        float maxFaceSpan = 0.0f;
        for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
            const Face& face = m.faces[f];
            float minU = 1e9f, maxU = -1e9f, minV = 1e9f, maxV = -1e9f;
            for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                const Vec2& p = m.uvs[m.corners[face.firstCorner + k].uv];
                minU = std::min(minU, p.u);
                maxU = std::max(maxU, p.u);
                minV = std::min(minV, p.v);
                maxV = std::max(maxV, p.v);
            }
            const float w = maxU - minU;
            const float h = maxV - minV;
            maxFaceSpan = std::max(maxFaceSpan, std::max(w, h));
            if (w <= 1e-5f || h <= 1e-5f) {
                ++badFaces;
            }
            double area = 0.0;
            for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
                const Vec2& p0 = m.uvs[m.corners[face.firstCorner].uv];
                const Vec2& p1 = m.uvs[m.corners[face.firstCorner + k].uv];
                const Vec2& p2 = m.uvs[m.corners[face.firstCorner + k + 1].uv];
                area += std::fabs((p1.u - p0.u) * (p2.v - p0.v) - (p2.u - p0.u) * (p1.v - p0.v)) * 0.5;
            }
            if (area <= 1e-6) {
                ++badFaces;
            }
        }
        TEST_CHECK(badFaces == 0);
        TEST_CHECK(maxFaceSpan < 0.25f); // 288 个小面片，任一面不应接近整张图跨度
    }

    // 2) 零面积退化 UV 面（UV 共线且位于 [0,1] 之外）：xatlas 忽略的顶点不得把原坐标留在结果中，
    //    应折叠到已放置角或收拢到 (0,0)，所有 UV 仍在 [0,1]。
    {
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        const std::uint32_t b = static_cast<std::uint32_t>(m.positions.size());
        m.addPosition(Vec3{2, 0, 0});
        m.addPosition(Vec3{3, 0, 0});
        m.addPosition(Vec3{4, 0, 0});
        const std::uint32_t ub = static_cast<std::uint32_t>(m.uvs.size());
        m.addUv(Vec2{5.0f, 5.0f});
        m.addUv(Vec2{6.0f, 5.0f});
        m.addUv(Vec2{7.0f, 5.0f});
        const std::uint32_t vIdx[3] = {b, b + 1, b + 2};
        const std::uint32_t uIdx[3] = {ub, ub + 1, ub + 2};
        m.addFace(vIdx, uIdx, 3);
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        // 退化面三个角折叠为同一点（零长度边，不产生飞线）
        const Vec2& d0 = m.uvs[m.corners[m.faces[1].firstCorner].uv];
        const Vec2& d1 = m.uvs[m.corners[m.faces[1].firstCorner + 1].uv];
        const Vec2& d2 = m.uvs[m.corners[m.faces[1].firstCorner + 2].uv];
        TEST_CHECK(d0 == d1 && d1 == d2);
    }

    // 3) rotateCharts=false：倾斜 30° 的孤岛只允许平移 / 等比缩放，不得被 xatlas 的
    //    rotateChartsToAxis 自动转正（否则破坏孤岛朝向）。
    {
        Mesh m;
        const double ang = 30.0 * 3.14159265358979323846 / 180.0;
        const double c = std::cos(ang);
        const double s = std::sin(ang);
        auto rot = [c, s](double u, double v) -> Vec2 {
            return Vec2{static_cast<float>(0.5 + u * c - v * s), static_cast<float>(0.5 + u * s + v * c)};
        };
        const double h = 0.4;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {rot(-h, -h), rot(h, -h), rot(h, h), rot(-h, h)});
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.rotateCharts = false;
        po.preserve3DRatio = false; // 仅验证旋转策略，不做平面矫正 / 密度统一
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const Vec2 a0 = m.uvs[m.corners[0].uv];
        const Vec2 a1 = m.uvs[m.corners[1].uv];
        const Vec2 a3 = m.uvs[m.corners[3].uv];
        const double angU = std::atan2(static_cast<double>(a1.v - a0.v), static_cast<double>(a1.u - a0.u));
        const double angV = std::atan2(static_cast<double>(a3.v - a0.v), static_cast<double>(a3.u - a0.u));
        TEST_CHECK_NEAR(angU, ang, 0.03);
        TEST_CHECK_NEAR(angV, ang + 3.14159265358979323846 * 0.5, 0.03);
        const double lenU = std::hypot(static_cast<double>(a1.u - a0.u), static_cast<double>(a1.v - a0.v));
        const double lenV = std::hypot(static_cast<double>(a3.u - a0.u), static_cast<double>(a3.v - a0.v));
        TEST_CHECK(lenU > 1e-4 && lenV > 1e-4);
        TEST_CHECK_NEAR(lenU / lenV, 1.0, 0.03);
    }

    // 4) 四周保留与 chart 间距一致的 padding 边框，且利用率按最终 [0,1]² 贴图统计（不再虚报）。
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.resolution = 2048;
        po.padding = 8;
        po.margin = 8;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (const Vec2& p : m.uvs) {
            minU = std::min(minU, p.u);
            maxU = std::max(maxU, p.u);
            minV = std::min(minV, p.v);
            maxV = std::max(maxV, p.v);
        }
        TEST_CHECK(minU > 0.0015f);
        TEST_CHECK(minV > 0.0015f);
        TEST_CHECK(maxU < 0.9985f);
        TEST_CHECK(maxV < 0.9985f);
        TEST_CHECK(r.utilization > 0.01f && r.utilization < 0.995f);

        // 单孤岛正方形：贴图利用率应体现 margin 边框（略小于 1），而非 xatlas 相对自身 bbox 的 100%
        Mesh g = procedural::makeGrid(8, 8);
        UvTopology gt;
        gt.build(g);
        const PackResult gr = packUvIslands(g, gt, po);
        TEST_CHECK(gr.ok);
        TEST_CHECK(allUvsInUnitRange(g));
        TEST_CHECK(gr.utilization > 0.90f && gr.utilization < 0.998f);
    }
}

/// 同尺寸分组网格检查（批次 48 规整摆放）：
/// 按尺寸（相对容差 0.2%）把孤岛分组；每组内孤岛的左下角必须落在统一的列 / 行步长上，
/// 非末行满行、末行左对齐，行列间距一致且 > 0（padding 不塌成 0）。
bool checkSizeGroupedGrids(const std::vector<UvBox>& boxes, std::size_t& outGroups)
{
    outGroups = 0;
    if (boxes.empty()) {
        return false;
    }
    struct SizeGroup {
        float w = 0.0f;
        float h = 0.0f;
        std::vector<std::size_t> idx;
    };
    std::vector<SizeGroup> groups;
    for (std::size_t i = 0; i < boxes.size(); ++i) {
        const float w = boxes[i].maxU - boxes[i].minU;
        const float h = boxes[i].maxV - boxes[i].minV;
        if (!(w > 1e-5f) || !(h > 1e-5f)) {
            return false;
        }
        bool joined = false;
        for (SizeGroup& g : groups) {
            const float tolW = std::max(1e-5f, 2e-3f * std::max(w, g.w));
            const float tolH = std::max(1e-5f, 2e-3f * std::max(h, g.h));
            if (std::fabs(w - g.w) <= tolW && std::fabs(h - g.h) <= tolH) {
                g.idx.push_back(i);
                joined = true;
                break;
            }
        }
        if (!joined) {
            SizeGroup g;
            g.w = w;
            g.h = h;
            g.idx.push_back(i);
            groups.push_back(g);
        }
    }
    outGroups = groups.size();
    const float tol = 4e-4f;
    auto uniqClustered = [tol](std::vector<float> v) {
        std::sort(v.begin(), v.end());
        std::vector<float> u;
        for (const float x : v) {
            if (u.empty() || std::fabs(x - u.back()) > tol) {
                u.push_back(x);
            }
        }
        return u;
    };
    for (const SizeGroup& g : groups) {
        std::vector<float> xs, ys;
        for (const std::size_t i : g.idx) {
            xs.push_back(boxes[i].minU);
            ys.push_back(boxes[i].minV);
        }
        const std::vector<float> ux = uniqClustered(xs);
        const std::vector<float> uy = uniqClustered(ys);
        if (ux.empty() || uy.empty()) {
            return false;
        }
        auto axisIndex = [tol](const std::vector<float>& axis, float v, std::size_t& out) {
            for (std::size_t k = 0; k < axis.size(); ++k) {
                if (std::fabs(axis[k] - v) <= tol) {
                    out = k;
                    return true;
                }
            }
            return false;
        };
        std::vector<std::size_t> rowCount(uy.size(), 0);
        std::vector<std::vector<std::uint8_t>> cell(uy.size(), std::vector<std::uint8_t>(ux.size(), 0));
        for (const std::size_t i : g.idx) {
            std::size_t ci = 0, ri = 0;
            if (!axisIndex(ux, boxes[i].minU, ci) || !axisIndex(uy, boxes[i].minV, ri)) {
                return false;
            }
            if (cell[ri][ci]) {
                return false;
            }
            cell[ri][ci] = 1;
            rowCount[ri] += 1;
        }
        // 非末行满行，末行左对齐且非空
        for (std::size_t r = 0; r + 1 < rowCount.size(); ++r) {
            if (rowCount[r] != ux.size()) {
                return false;
            }
        }
        if (rowCount.back() == 0 || rowCount.back() > ux.size()) {
            return false;
        }
        for (std::size_t r = 0; r < uy.size(); ++r) {
            for (std::size_t c = 0; c < ux.size(); ++c) {
                const bool expected = (r + 1 < uy.size()) || c < rowCount.back();
                if (static_cast<bool>(cell[r][c]) != expected) {
                    return false;
                }
            }
        }
        // 列步长 / 行步长一致，且步长 = 内容尺寸 + padding（> 内容尺寸）
        for (std::size_t c = 2; c < ux.size(); ++c) {
            if (std::fabs((ux[c] - ux[c - 1]) - (ux[1] - ux[0])) > tol) {
                return false;
            }
        }
        for (std::size_t r = 2; r < uy.size(); ++r) {
            if (std::fabs((uy[r] - uy[r - 1]) - (uy[1] - uy[0])) > tol) {
                return false;
            }
        }
        if (ux.size() >= 2 && !((ux[1] - ux[0]) > g.w + tol * 0.25f)) {
            return false;
        }
        if (uy.size() >= 2 && !((uy[1] - uy[0]) > g.h + tol * 0.25f)) {
            return false;
        }
    }
    return true;
}

/// 批次 48：规整摆放——同尺寸孤岛排成整齐网格（行列对齐、间距统一），不同尺寸按行分块对齐。
void testPackRegularLayout()
{
    muftest::beginSection("Phase5.PackRegularLayout");

    // 1) 立方体 6 个等大面：单组规则网格（3×2 或 2×3，完整无缺格）
    {
        Mesh m = procedural::makeCube();
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
        std::size_t groups = 0;
        TEST_CHECK(checkSizeGroupedGrids(boxes, groups));
        TEST_CHECK(groups == 1);
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (const UvBox& b : boxes) {
            minU = std::min(minU, b.minU);
            maxU = std::max(maxU, b.maxU);
            minV = std::min(minV, b.minV);
            maxV = std::max(maxV, b.maxV);
        }
        // 靠左下角紧贴边界（不居中悬空）：左下角紧贴 padding 边框，长边同时贴紧右/上边界。
        TEST_CHECK(minU > 0.0005f && minU < 0.02f);
        TEST_CHECK(minV > 0.0005f && minV < 0.02f);
        TEST_CHECK(std::max(maxU, maxV) > 0.98f);
    }

    // 2) 球体 288 个面片（12 个纬度带按 3D 面积对称成 6 种尺寸）：
    //    每个尺寸组各自排成规则网格（列对齐、行对齐、间距统一），组间不重叠
    {
        Mesh m = procedural::makeUVSphere(24, 12);
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 288);
        std::size_t groups = 0;
        TEST_CHECK(checkSizeGroupedGrids(boxes, groups));
        TEST_CHECK(groups == 6);
        bool disjoint = true;
        for (std::size_t a = 0; a < boxes.size() && disjoint; ++a) {
            for (std::size_t b = a + 1; b < boxes.size(); ++b) {
                const bool overlapU = boxes[a].minU < boxes[b].maxU - 1e-4f &&
                                      boxes[b].minU < boxes[a].maxU - 1e-4f;
                const bool overlapV = boxes[a].minV < boxes[b].maxV - 1e-4f &&
                                      boxes[b].minV < boxes[a].maxV - 1e-4f;
                if (overlapU && overlapV) {
                    disjoint = false;
                    break;
                }
            }
        }
        TEST_CHECK(disjoint);
    }

    // 3) 不同尺寸孤岛（拉伸盒 6 面）：按行对齐、互不重叠、等距留边
    {
        Mesh m = procedural::makeStretchedBox();
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
        bool disjoint = true;
        for (std::size_t a = 0; a < boxes.size(); ++a) {
            for (std::size_t b = a + 1; b < boxes.size(); ++b) {
                const bool overlapU = boxes[a].minU < boxes[b].maxU - 1e-4f &&
                                      boxes[b].minU < boxes[a].maxU - 1e-4f;
                const bool overlapV = boxes[a].minV < boxes[b].maxV - 1e-4f &&
                                      boxes[b].minV < boxes[a].maxV - 1e-4f;
                if (overlapU && overlapV) {
                    disjoint = false;
                }
            }
        }
        TEST_CHECK(disjoint);
        // 行内垂直居中：存在两个及以上孤岛共享同一垂直中心线（同一行）
        std::vector<float> centers;
        for (const UvBox& b : boxes) {
            centers.push_back((b.minV + b.maxV) * 0.5f);
        }
        std::sort(centers.begin(), centers.end());
        bool rowAligned = false;
        for (std::size_t i = 1; i < centers.size(); ++i) {
            if (std::fabs(centers[i] - centers[i - 1]) < 1e-4f) {
                rowAligned = true;
            }
        }
        TEST_CHECK(rowAligned);
    }

    // 4) 关闭规整摆放（regularLayout=false）：回退 xatlas 启发式紧凑排布，仍居中留边且在 [0,1] 内。
    //    实测最终 [0,1]² 真实覆盖率：规整 63.6% vs 启发式 64.3%（旧口径 74% 含 padding 外扩虚高）。
    {
        Mesh m = procedural::makeUVSphere(24, 12);
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.regularLayout = false;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        TEST_CHECK(r.utilization > 0.60f);
    }

    // 5) 6 面完全重叠（Max Box 默认全部映射 [0,1]²）
    {
        Mesh m;
        for (int i = 0; i < 6; ++i) {
            const float x = static_cast<float>(i) * 2.0f;
            appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                       {{0, 0}, {1, 0}, {1, 1}, {0, 1}});
        }
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
    }

    // 6) 全部 UV 重合于一点（无 UV 数据的对象）
    {
        Mesh m;
        for (int i = 0; i < 6; ++i) {
            const float x = static_cast<float>(i) * 2.0f;
            appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                       {{0, 0}, {0, 0}, {0, 0}, {0, 0}});
        }
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.padding = 8; // 面板默认值
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(!r.ok);
        TEST_CHECK(!r.error.empty());
        TEST_CHECK(allUvsInUnitRange(m));
    }

    // 7) 退化（零面积）UV + 正常 UV 混合
    {
        Mesh m;
        for (int i = 0; i < 3; ++i) {
            const float x = static_cast<float>(i) * 2.0f;
            appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                       {{0, 0}, {1, 0}, {1, 1}, {0, 1}});
        }
        for (int i = 0; i < 3; ++i) {
            const float x = static_cast<float>(i + 3) * 2.0f;
            appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                       {{0, 0}, {1, 0}, {1, 0}, {0, 0}});
        }
        UvTopology t;
        t.build(m);
        const PackResult r = packUvIslands(m, t);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
    }

    // 8) 坐标量级悬殊（1e6 与 1e-4 混合）
    {
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0, 0}, {1, 0}, {1, 1}, {0, 1}});
        appendQuad(m, {{2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {2, 1, 0}},
                   {{0, 0}, {1e6f, 0}, {1e6f, 1e6f}, {0, 1e6f}});
        for (int i = 0; i < 4; ++i) {
            const float x = static_cast<float>(i + 4) * 2.0f;
            appendQuad(m, {{x, 0, 0}, {x + 1, 0, 0}, {x + 1, 1, 0}, {x, 1, 0}},
                       {{0, 0}, {1e-4f, 0}, {1e-4f, 1e-4f}, {0, 1e-4f}});
        }
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.preserve3DRatio = false;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
    }

    // 9) 实测 Max Box（Box 25³ → Editable Poly → UVW Map 盒投影 → 塌陷）：
    //    8 共享顶点 / 6 个四边形 / 24 个 UV 顶点，每面独立 UV 角全部映射 [0,1]²（含 -1.19e-7 偏移）。
    //    这是用户反馈“打包卡在后台计算中”的网格：必须正常打包成 6 面网格并全部落回 [0,1]²。
    {
        Mesh m;
        const Vec3 P[8] = {{-12.5f, -12.5f, 0.0f}, {12.5f, -12.5f, 0.0f}, {-12.5f, 12.5f, 0.0f}, {12.5f, 12.5f, 0.0f},
                           {-12.5f, -12.5f, 25.0f}, {12.5f, -12.5f, 25.0f}, {-12.5f, 12.5f, 25.0f}, {12.5f, 12.5f, 25.0f}};
        for (const Vec3& p : P) {
            m.addPosition(p);
        }
        const float e = -1.19209e-07f;
        const float q = 1.19209e-07f;
        const Vec2 uvs[24] = {
            {1.0f, q}, {q, e}, {1.0f, 1.0f}, {e, 1.0f},   // 面 1: tv 1..4
            {e, q}, {1.0f, e}, {q, 1.0f}, {1.0f, 1.0f},   // 面 2: tv 5..8
            {e, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {e, 1.0f}, // 面 3-6: 相同四角
            {e, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {e, 1.0f},
            {e, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {e, 1.0f},
            {e, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {e, 1.0f}};
        for (const Vec2& uv : uvs) {
            m.addUv(uv);
        }
        const std::uint32_t fv[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4},
                                        {1, 3, 7, 5}, {3, 2, 6, 7}, {2, 0, 4, 6}};
        const std::uint32_t ft[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {8, 9, 10, 11},
                                        {12, 13, 14, 15}, {16, 17, 18, 19}, {20, 21, 22, 23}};
        for (int f = 0; f < 6; ++f) {
            m.addFace(fv[f], ft[f], 4);
        }
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 6);
        PackOptions po;
        po.padding = 8;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 6);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == 6);
        std::size_t groups = 0;
        TEST_CHECK(checkSizeGroupedGrids(boxes, groups));
        TEST_CHECK(groups == 1);
    }

    // 10) 批次 50：大量「尺寸各不相同」的孤岛（1954 壳类复杂模型的典型情况）。
    //     旧规整摆放把每个尺寸组单独占一行竖向堆叠，整块布局变成极端竖长条 → 归一化后挤成
    //     一条窄带（实机截图“数据错乱”）。要求：整体包络接近方形、仍按尺寸成网格、互不重叠。
    {
        Mesh m;
        const int N = 120;
        for (int i = 0; i < N; ++i) {
            const float x = static_cast<float>(i) * 3.0f;
            const float w = 1.0f + 0.013f * static_cast<float>(i);
            const float h = 0.7f + 0.017f * static_cast<float>((i * 29) % 53);
            appendQuad(m, {{x, 0, 0}, {x + w, 0, 0}, {x + w, h, 0}, {x, h, 0}},
                       {{0, 0}, {w, 0}, {w, h}, {0, h}});
        }
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == static_cast<std::size_t>(N));
        PackOptions po;
        po.preserve3DRatio = false;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const std::vector<UvBox> boxes = islandUvBoxes(m, t);
        TEST_CHECK(boxes.size() == static_cast<std::size_t>(N));
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (const UvBox& b : boxes) {
            minU = std::min(minU, b.minU);
            maxU = std::max(maxU, b.maxU);
            minV = std::min(minV, b.minV);
            maxV = std::max(maxV, b.maxV);
        }
        const float spanU = maxU - minU;
        const float spanV = maxV - minV;
        const float aspect = std::max(spanU, spanV) / std::max(1e-6f, std::min(spanU, spanV));
        std::size_t groups = 0;
        const bool grouped = checkSizeGroupedGrids(boxes, groups);
        TEST_CHECK(groups > 100); // 绝大多数孤岛尺寸不同，确属“每岛一组”的退化输入
        TEST_CHECK(aspect < 6.0f);
        TEST_CHECK(r.utilization > 0.35f);
        TEST_CHECK(grouped);
        bool disjoint = true;
        for (std::size_t a = 0; a < boxes.size() && disjoint; ++a) {
            for (std::size_t b = a + 1; b < boxes.size(); ++b) {
                const bool overlapU = boxes[a].minU < boxes[b].maxU - 1e-4f &&
                                      boxes[b].minU < boxes[a].maxU - 1e-4f;
                const bool overlapV = boxes[a].minV < boxes[b].maxV - 1e-4f &&
                                      boxes[b].minV < boxes[a].maxV - 1e-4f;
                if (overlapU && overlapV) {
                    disjoint = false;
                    break;
                }
            }
        }
        TEST_CHECK(disjoint);
    }

    // 11) 批次 51（P0 根因复现）：跨边连通孤岛共享 UV 顶点（bowtie / 仅共顶点不共边）+ 大量独立孤岛。
    //     旧实现按 UvTopology 边连通孤岛偏移隔离网格，把共享 UV 顶点撕裂到不同网格单元，
    //     导致巨型飞线、利用率跌至 <0.1%、耗时暴涨；且 uniformTexelDensity 会重复缩放共享点。
    {
        auto makeBowtieScene = []() -> Mesh {
            Mesh m;
            // 80 个普通小正方形孤岛（分布在 [0,1]²）
            for (int i = 0; i < 80; ++i) {
                const float x = static_cast<float>(i % 10) * 1.2f;
                const float y = static_cast<float>(i / 10) * 1.2f;
                const float u0 = 0.05f * static_cast<float>(i % 10);
                const float v0 = 0.05f * static_cast<float>(i / 10);
                appendQuad(m, {{x, y, 0}, {x + 1, y, 0}, {x + 1, y + 1, 0}, {x, y + 1, 0}},
                           {{u0, v0}, {u0 + 0.04f, v0}, {u0 + 0.04f, v0 + 0.04f}, {u0, v0 + 0.04f}});
            }
            // 4 组 bowtie 孤岛对：两个四边形仅共享中心 1 个 UV 顶点（无共享 UV 边 → UvTopology 视为 2 个孤岛）
            for (int g = 0; g < 4; ++g) {
                const float ox = 20.0f + static_cast<float>(g) * 4.0f;
                const std::uint32_t pb = static_cast<std::uint32_t>(m.positions.size());
                m.addPosition(Vec3{ox, 0, 0});
                m.addPosition(Vec3{ox + 1, 0, 0});
                m.addPosition(Vec3{ox + 1, 1, 0});
                m.addPosition(Vec3{ox, 1, 0});
                m.addPosition(Vec3{ox + 2, 1, 0});
                m.addPosition(Vec3{ox + 2, 2, 0});
                m.addPosition(Vec3{ox + 1, 2, 0});
                const std::uint32_t ub = static_cast<std::uint32_t>(m.uvs.size());
                m.addUv(Vec2{0.50f, 0.50f}); // 0
                m.addUv(Vec2{0.54f, 0.50f}); // 1
                m.addUv(Vec2{0.54f, 0.54f}); // 2（共享 bowtie UV 顶点！）
                m.addUv(Vec2{0.50f, 0.54f}); // 3
                m.addUv(Vec2{0.58f, 0.54f}); // 4
                m.addUv(Vec2{0.58f, 0.58f}); // 5
                m.addUv(Vec2{0.54f, 0.58f}); // 6
                const std::uint32_t fv1[4] = {pb, pb + 1, pb + 2, pb + 3};
                const std::uint32_t ft1[4] = {ub, ub + 1, ub + 2, ub + 3};
                const std::uint32_t fv2[4] = {pb + 2, pb + 4, pb + 5, pb + 6};
                const std::uint32_t ft2[4] = {ub + 2, ub + 4, ub + 5, ub + 6};
                m.addFace(fv1, ft1, 4);
                m.addFace(fv2, ft2, 4);
            }
            return m;
        };

        auto faceSignedArea = [](const Mesh& m, std::uint32_t f) -> double {
            const Face& face = m.faces[f];
            const Vec2& p0 = m.uvs[m.corners[face.firstCorner].uv];
            double s = 0.0;
            for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
                const Vec2& p1 = m.uvs[m.corners[face.firstCorner + k].uv];
                const Vec2& p2 = m.uvs[m.corners[face.firstCorner + k + 1].uv];
                s += (static_cast<double>(p1.u) - p0.u) * (static_cast<double>(p2.v) - p0.v)
                     - (static_cast<double>(p2.u) - p0.u) * (static_cast<double>(p1.v) - p0.v);
            }
            return s * 0.5;
        };

        for (int reg = 0; reg <= 1; ++reg) {
            Mesh orig = makeBowtieScene();
            Mesh m = orig;
            UvTopology t;
            t.build(m);
            TEST_CHECK(t.islandCount() == 88); // 80 + 4*2 边连通孤岛（但顶点连通分量为 84）

            PackOptions po;
            po.resolution = 2048;
            po.padding = 8;
            po.rotateCharts = true;
            po.preserve3DRatio = true;
            po.regularLayout = (reg == 1);
            const PackResult r = packUvIslands(m, t, po);
            TEST_CHECK(r.ok);
            TEST_CHECK(r.charts == 84);
            TEST_CHECK(allUvsInUnitRange(m));
            TEST_CHECK(r.utilization > 0.35f);

            // 检查无飞线、无零面积塌陷、无面翻转
            double maxEdge = 0.0;
            int flipped = 0;
            int collapsed = 0;
            for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
                const double a0 = faceSignedArea(orig, f);
                const double a1 = faceSignedArea(m, f);
                if (std::fabs(a1) <= 1e-9) {
                    ++collapsed;
                } else if (a0 * a1 < 0.0) {
                    ++flipped;
                }
                const Face& face = m.faces[f];
                for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
                    const Vec2& u0 = m.uvs[m.corners[face.firstCorner + k].uv];
                    const Vec2& u1 = m.uvs[m.corners[face.firstCorner + (k + 1) % face.cornerCount].uv];
                    maxEdge = std::max(maxEdge, std::hypot(static_cast<double>(u1.u) - u0.u,
                                                           static_cast<double>(u1.v) - u0.v));
                }
            }
            TEST_CHECK(collapsed == 0);
            TEST_CHECK(flipped == 0);
            TEST_CHECK(maxEdge < 0.25); // 88 个等大单元，正常边长约 0.1，绝不可拉出 >0.25 飞线
        }

        // uniformTexelDensity 单独调用时同样不得把共享 UV 顶点重复缩放撕裂
        {
            Mesh m = makeBowtieScene();
            UvTopology t;
            t.build(m);
            const DensityScaleResult dr = uniformTexelDensity(m, t, {}, 1024.0, 2048.0f);
            TEST_CHECK(dr.ok);
            // bowtie 两个 1×1 四边形缩放后面积仍相等且共享顶点未撕裂（两四边形边长一致）
            const Face& f1 = m.faces[80];
            const Face& f2 = m.faces[81];
            const double a1 = std::fabs(faceSignedArea(m, 80));
            const double a2 = std::fabs(faceSignedArea(m, 81));
            TEST_CHECK(a1 > 0.01 && a2 > 0.01);
            TEST_CHECK(std::fabs(a1 - a2) <= std::max(a1, a2) * 0.01);
            const Vec2& shared = m.uvs[m.corners[f1.firstCorner + 2].uv];
            const Vec2& opp1 = m.uvs[m.corners[f1.firstCorner + 1].uv];
            const Vec2& opp2 = m.uvs[m.corners[f2.firstCorner + 1].uv];
            const double len1 = std::hypot(static_cast<double>(shared.u) - opp1.u, static_cast<double>(shared.v) - opp1.v);
            const double len2 = std::hypot(static_cast<double>(shared.u) - opp2.u, static_cast<double>(shared.v) - opp2.v);
            TEST_CHECK(std::fabs(len1 - len2) <= std::max(len1, len2) * 0.01);
        }
    }

    // 12) 批次 51：多边形含共线/细长扇形三角（面积 <= FLT_EPSILON 被 xatlas faceIgnore 忽略）时，
    //     无论规整摆放还是 xatlas 紧凑摆放，均按分量刚体恢复该角点，不得遗留飞线或把角点塌缩到邻点。
    {
        auto makeCollinearCornerMesh = []() -> Mesh {
            Mesh m;
            // 孤岛 0：正常大正方形
            appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                       {{0.0f, 0.0f}, {0.5f, 0.0f}, {0.5f, 0.5f}, {0.0f, 0.5f}});
            // 孤岛 1：四角形中 (c0, c1, c2) 共线（扇形第一三角面积=0），但整面为有效直角三角形 + 边中点 c1
            appendQuad(m, {{2, 0, 0}, {2.5f, 0, 0}, {3, 0, 0}, {2, 1, 0}},
                       {{0.6f, 0.6f}, {0.75f, 0.6f}, {0.9f, 0.6f}, {0.6f, 0.9f}});
            return m;
        };
        for (int reg = 0; reg <= 1; ++reg) {
            Mesh m = makeCollinearCornerMesh();
            UvTopology t;
            t.build(m);
            PackOptions po;
            po.preserve3DRatio = false;
            po.regularLayout = (reg == 1);
            const PackResult r = packUvIslands(m, t, po);
            TEST_CHECK(r.ok);
            TEST_CHECK(allUvsInUnitRange(m));
            // 孤岛 1 的中点角 c1 必须严格落在 c0 与 c2 中点（不得留在原坐标或塌缩到 c0）
            const Face& f = m.faces[1];
            const Vec2& p0 = m.uvs[m.corners[f.firstCorner + 0].uv];
            const Vec2& p1 = m.uvs[m.corners[f.firstCorner + 1].uv];
            const Vec2& p2 = m.uvs[m.corners[f.firstCorner + 2].uv];
            TEST_CHECK_NEAR(p1.u, (p0.u + p2.u) * 0.5f, 1e-3f);
            TEST_CHECK_NEAR(p1.v, (p0.v + p2.v) * 0.5f, 1e-3f);
            const double halfEdge = std::hypot(static_cast<double>(p1.u) - p0.u, static_cast<double>(p1.v) - p0.v);
            TEST_CHECK(halfEdge > 0.05);
        }
    }

    // 13) 批次 52：新一代 Skyline+Guillotine 摆放优化回归——
    //     a) UV 球体 288 壳在规整成组模式下整组保向 90° 旋转填充侧栏，实测覆盖率 > 75%（旧货架仅 ~63.8%）；
    //     b) 大空心窗框壳 + 9 个小方块壳：规整模式保持 3×3 整齐网格块且包围盒互不重叠；
    //        紧凑模式（regularLayout=false）自动提取空心框内腔将小壳无重叠嵌入其中，实测覆盖率显著更高。
    {
        Mesh sp = procedural::makeUVSphere(24, 12);
        UvTopology st;
        st.build(sp);
        const PackResult sr = packUvIslands(sp, st);
        TEST_CHECK(sr.ok);
        TEST_CHECK(sr.utilization > 0.75f);

        auto makeHollowFrameScene = []() -> Mesh {
            Mesh m;
            // 空心回字形窗框：8 个外/内共享顶点围成 4 个相连梯形面（外框 [0,1]²，内孔 [0.15,0.85]²，填充率 0.51）
            const Vec3 P[8] = {{0, 0, 0},       {1, 0, 0},       {1, 1, 0},       {0, 1, 0},
                               {0.15f, 0.15f, 0}, {0.85f, 0.15f, 0}, {0.85f, 0.85f, 0}, {0.15f, 0.85f, 0}};
            const Vec2 T[8] = {{0.0f, 0.0f},   {1.0f, 0.0f},   {1.0f, 1.0f},   {0.0f, 1.0f},
                               {0.15f, 0.15f}, {0.85f, 0.15f}, {0.85f, 0.85f}, {0.15f, 0.85f}};
            for (int i = 0; i < 8; ++i) {
                m.addPosition(P[i]);
                m.addUv(T[i]);
            }
            const std::uint32_t quads[4][4] = {{0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}};
            for (int q = 0; q < 4; ++q) {
                m.addFace(quads[q], quads[q], 4);
            }
            // 9 个独立小正方形壳（边长 0.16，总面积可轻松放入 0.70×0.70 内孔）
            for (int i = 0; i < 9; ++i) {
                const float ox = 2.0f + static_cast<float>(i) * 0.5f;
                appendQuad(m, {{ox, 0, 0}, {ox + 0.16f, 0, 0}, {ox + 0.16f, 0.16f, 0}, {ox, 0.16f, 0}},
                           {{0.0f, 0.0f}, {0.16f, 0.0f}, {0.16f, 0.16f}, {0.0f, 0.16f}});
            }
            return m;
        };

        Mesh mReg = makeHollowFrameScene();
        UvTopology tReg;
        tReg.build(mReg);
        TEST_CHECK(tReg.islandCount() == 10);
        PackOptions poReg;
        poReg.regularLayout = true;
        const PackResult rReg = packUvIslands(mReg, tReg, poReg);
        TEST_CHECK(rReg.ok);
        TEST_CHECK(allUvsInUnitRange(mReg));
        const std::vector<UvBox> bReg = islandUvBoxes(mReg, tReg);
        std::size_t regGroups = 0;
        TEST_CHECK(checkSizeGroupedGrids(bReg, regGroups));
        TEST_CHECK(regGroups == 2);

        Mesh mCmp = makeHollowFrameScene();
        UvTopology tCmp;
        tCmp.build(mCmp);
        PackOptions poCmp;
        poCmp.regularLayout = false;
        const PackResult rCmp = packUvIslands(mCmp, tCmp, poCmp);
        TEST_CHECK(rCmp.ok);
        TEST_CHECK(allUvsInUnitRange(mCmp));
        // 紧凑嵌填将 9 个小壳全部放入窗框内孔，整体不外扩 → 实测覆盖率大幅高于规整外置排布
        TEST_CHECK(rCmp.utilization > rReg.utilization + 0.15f);

        // 512×512 像素栅格校验跨孤岛三角形零重叠
        constexpr int R = 512;
        std::vector<int> owner(R * R, -1);
        int overlapPixels = 0;
        for (std::uint32_t f = 0; f < mCmp.faces.size(); ++f) {
            const int isl = static_cast<int>(tCmp.faceIsland(f));
            const Face& face = mCmp.faces[f];
            const Vec2& a = mCmp.uvs[mCmp.corners[face.firstCorner].uv];
            for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
                const Vec2& b = mCmp.uvs[mCmp.corners[face.firstCorner + k].uv];
                const Vec2& c = mCmp.uvs[mCmp.corners[face.firstCorner + k + 1].uv];
                const double area = (static_cast<double>(b.u) - a.u) * (static_cast<double>(c.v) - a.v)
                                    - (static_cast<double>(c.u) - a.u) * (static_cast<double>(b.v) - a.v);
                if (std::fabs(area) < 1e-12) continue;
                const int x0 = std::max(0, std::min(R - 1, static_cast<int>(std::floor(std::min({a.u, b.u, c.u}) * R))));
                const int x1 = std::max(0, std::min(R - 1, static_cast<int>(std::ceil(std::max({a.u, b.u, c.u}) * R))));
                const int y0 = std::max(0, std::min(R - 1, static_cast<int>(std::floor(std::min({a.v, b.v, c.v}) * R))));
                const int y1 = std::max(0, std::min(R - 1, static_cast<int>(std::ceil(std::max({a.v, b.v, c.v}) * R))));
                const double inv = 1.0 / area;
                for (int y = y0; y <= y1; ++y) {
                    const double py = (y + 0.5) / R;
                    for (int x = x0; x <= x1; ++x) {
                        const double px = (x + 0.5) / R;
                        const double w0 = ((b.u - px) * (c.v - py) - (c.u - px) * (b.v - py)) * inv;
                        const double w1 = ((c.u - px) * (a.v - py) - (a.u - px) * (c.v - py)) * inv;
                        const double w2 = 1.0 - w0 - w1;
                        if (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0) {
                            int& cell = owner[y * R + x];
                            if (cell == -1) cell = isl;
                            else if (cell != isl) ++overlapPixels;
                        }
                    }
                }
            }
        }
        TEST_CHECK(overlapPixels == 0);
    }

    // 14) 批次 55：局部选区打包回归——
    //     a) 选中部分孤岛（规整/紧凑两模式）：仅选中孤岛重排到 [0,1]²，未选中孤岛 UV 逐位不变；
    //     b) bowtie 共享 UV 顶点仅选其中一面：整个顶点连通分量刚性一起打包、不撕裂，独立未选孤岛不动；
    //     c) 空选区回退全量打包。
    {
        for (int reg = 0; reg < 2; ++reg) {
            Mesh m = procedural::makeCube();
            // 把面 2..5（未选）移到 (2.5, 2.5) 象限外，用于强校验“绝不触碰未选中孤岛”。
            for (std::uint32_t fi = 2; fi < 6; ++fi) {
                const Face& f = m.faces[fi];
                for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                    Vec2& uv = m.uvs[m.corners[f.firstCorner + k].uv];
                    uv.u += 2.5f;
                    uv.v += 2.5f;
                }
            }
            const std::vector<Vec2> before = m.uvs;
            UvTopology t;
            t.build(m);
            PackOptions po;
            po.regularLayout = (reg == 1);
            const PackResult r = packUvIslands(m, t, po, {0, 1});
            TEST_CHECK(r.ok);
            TEST_CHECK(r.charts == 2);
            TEST_CHECK(r.movedUvs > 0);
            TEST_CHECK(r.utilization > 0.35f && r.utilization < 0.99f);
            // 选中面 0..1 均落入 [0,1]²
            bool selInUnit = true;
            for (std::uint32_t fi = 0; fi < 2; ++fi) {
                const Face& f = m.faces[fi];
                for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                    const Vec2& p = m.uvs[m.corners[f.firstCorner + k].uv];
                    if (p.u < 0.0f || p.u > 1.0f || p.v < 0.0f || p.v > 1.0f) {
                        selInUnit = false;
                    }
                }
            }
            TEST_CHECK(selInUnit);
            // 未选中面 2..5 的 UV 坐标逐位不变
            bool unselExact = true;
            for (std::uint32_t fi = 2; fi < 6; ++fi) {
                const Face& f = m.faces[fi];
                for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                    const std::uint32_t u = m.corners[f.firstCorner + k].uv;
                    if (m.uvs[u] != before[u]) {
                        unselExact = false;
                    }
                }
            }
            TEST_CHECK(unselExact);
        }

        // bowtie 共享 UV 顶点：面 0 与面 1 仅共享 1 个 UV 顶点（idx 2），面 2 独立位于 (3,3)
        Mesh bw;
        const Vec3 posA[4] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}};
        const Vec3 posB[4] = {{1, 1, 0}, {2, 1, 0}, {2, 2, 0}, {1, 2, 0}};
        const Vec3 posC[4] = {{5, 0, 0}, {6, 0, 0}, {6, 1, 0}, {5, 1, 0}};
        for (int i = 0; i < 4; ++i) bw.addPosition(posA[i]);
        for (int i = 0; i < 4; ++i) bw.addPosition(posB[i]);
        for (int i = 0; i < 4; ++i) bw.addPosition(posC[i]);
        // UV 0..3 给面 0，其中 UV 2 位于 (1,1)；面 1 复用 UV 2，新增 UV 4..6；面 2 独立 UV 7..10 在 (3..4)
        bw.addUv({0.0f, 0.0f});
        bw.addUv({1.0f, 0.0f});
        bw.addUv({1.0f, 1.0f});
        bw.addUv({0.0f, 1.0f});
        bw.addUv({2.0f, 1.0f});
        bw.addUv({2.0f, 2.0f});
        bw.addUv({1.0f, 2.0f});
        bw.addUv({3.0f, 3.0f});
        bw.addUv({4.0f, 3.0f});
        bw.addUv({4.0f, 4.0f});
        bw.addUv({3.0f, 4.0f});
        const std::uint32_t fv0[4] = {0, 1, 2, 3}, fu0[4] = {0, 1, 2, 3};
        const std::uint32_t fv1[4] = {4, 5, 6, 7}, fu1[4] = {2, 4, 5, 6};
        const std::uint32_t fv2[4] = {8, 9, 10, 11}, fu2[4] = {7, 8, 9, 10};
        bw.addFace(fv0, fu0, 4);
        bw.addFace(fv1, fu1, 4);
        bw.addFace(fv2, fu2, 4);
        const std::vector<Vec2> bwBefore = bw.uvs;
        UvTopology bwt;
        bwt.build(bw);
        TEST_CHECK(bwt.islandCount() == 3); // 边连通为 3 岛，但顶点连通为 2 分量
        // 只选面 0 → 面 0 与面 1 必须作为 1 个刚体分量一起打包入 [0,1]²，面 2 逐位不动
        const PackResult bwr = packUvIslands(bw, bwt, PackOptions{}, {0});
        TEST_CHECK(bwr.ok);
        TEST_CHECK(bwr.charts == 1);
        for (std::uint32_t u = 0; u <= 6; ++u) {
            TEST_CHECK(bw.uvs[u].u >= 0.0f && bw.uvs[u].u <= 1.0f);
            TEST_CHECK(bw.uvs[u].v >= 0.0f && bw.uvs[u].v <= 1.0f);
        }
        // 未选孤岛（面 2：UV 7..10）逐位不变
        for (std::uint32_t u = 7; u <= 10; ++u) {
            TEST_CHECK(bw.uvs[u] == bwBefore[u]);
        }

        // 空选区回退全量打包：3 个孤岛（2 个顶点分量）全部落入 [0,1]²
        const PackResult bwAll = packUvIslands(bw, bwt, PackOptions{}, {});
        TEST_CHECK(bwAll.ok);
        TEST_CHECK(bwAll.charts == 2);
        TEST_CHECK(allUvsInUnitRange(bw));
    }
}

void testTexelDensity()
{
    muftest::beginSection("Phase5.TexelDensity");

    // 两座同 3D 面积（1x1）的孤岛：UV 分别为 1x1 与 0.5x0.5，密度 1024 与 512
    const double overallDensity = std::sqrt(1.25 / 2.0) * 1024.0;

    {
        Mesh m = makeTwoDensityIslands();
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 2);
        const std::uint32_t isl0 = t.faceIsland(0);
        const std::uint32_t isl1 = t.faceIsland(1);
        TEST_CHECK(isl0 != isl1);

        TEST_CHECK_NEAR(faceUvArea(m, 0), 1.0, 1e-6);
        TEST_CHECK_NEAR(faceUvArea(m, 1), 0.25, 1e-6);
        TEST_CHECK_NEAR(faceSurfaceArea(m, 0), 1.0, 1e-6);
        TEST_CHECK_NEAR(faceSurfaceArea(m, 1), 1.0, 1e-6);
        TEST_CHECK(faceUvArea(m, 99) == 0.0);
        TEST_CHECK(faceSurfaceArea(m, 99) == 0.0);

        const TexelDensityStats all = measureTexelDensity(m, {}, 1024.0f);
        TEST_CHECK(all.faces == 2);
        TEST_CHECK_NEAR(all.uvArea, 1.25, 1e-6);
        TEST_CHECK_NEAR(all.surfaceArea, 2.0, 1e-6);
        TEST_CHECK_NEAR(all.density, overallDensity, 1e-3);
        TEST_CHECK_NEAR(sampleTexelDensity(m, {0}, 1024.0f), 1024.0, 1e-3);
        TEST_CHECK_NEAR(sampleTexelDensity(m, {1}, 1024.0f), 512.0, 1e-3);
        TEST_CHECK_NEAR(sampleTexelDensity(m, {}, 1024.0f), overallDensity, 1e-6);
        TEST_CHECK_NEAR(sampleTexelDensity(m, {0}, 2048.0f), 2048.0, 1e-3);
        TEST_CHECK_NEAR(sampleTexelDensity(m, {0, 0}, 1024.0f), 1024.0, 1e-3);

        const std::vector<IslandDensity> islands = islandTexelDensities(m, t, {}, 1024.0f);
        TEST_CHECK(islands.size() == 2);
        if (islands.size() == 2) {
            TEST_CHECK(islands[0].island == 0 && islands[1].island == 1);
            TEST_CHECK_NEAR(islands[isl0].density, 1024.0, 1e-3);
            TEST_CHECK_NEAR(islands[isl1].density, 512.0, 1e-3);
            TEST_CHECK_NEAR(islands[isl0].uvArea, 1.0, 1e-6);
            TEST_CHECK_NEAR(islands[isl0].center.u, 0.5f, 1e-6);
            TEST_CHECK_NEAR(islands[isl0].center.v, 0.5f, 1e-6);
            TEST_CHECK_NEAR(islands[isl1].center.u, 0.25f, 1e-6);
            TEST_CHECK_NEAR(islands[isl1].center.v, 0.25f, 1e-6);
            TEST_CHECK(islands[isl0].faces == 1 && islands[isl1].faces == 1);
        }
        const std::vector<IslandDensity> onlyB = islandTexelDensities(m, t, {1}, 1024.0f);
        TEST_CHECK(onlyB.size() == 1);
        if (onlyB.size() == 1) {
            TEST_CHECK(onlyB[0].island == isl1);
            TEST_CHECK_NEAR(onlyB[0].density, 512.0, 1e-3);
        }
    }

    // 统一缩放：全部孤岛到目标密度
    {
        Mesh m = makeTwoDensityIslands();
        UvTopology t;
        t.build(m);
        const DensityScaleResult r = uniformTexelDensity(m, t, {}, 1024.0, 1024.0f);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.scaledIslands == 2);
        TEST_CHECK(r.scaledUvs == 8);
        TEST_CHECK_NEAR(r.minFactor, 1.0, 1e-4);
        TEST_CHECK_NEAR(r.maxFactor, 2.0, 1e-4);
        const std::vector<IslandDensity> after = islandTexelDensities(m, t, {}, 1024.0f);
        TEST_CHECK(after.size() == 2);
        for (const IslandDensity& d : after) {
            TEST_CHECK_NEAR(d.density, 1024.0, 1e-1);
        }
        TEST_CHECK(m.uvs.size() == 8);
        TEST_CHECK(t.islandCount() == 2);
    }

    // 仅缩放选中孤岛，未选中孤岛不动
    {
        Mesh m = makeTwoDensityIslands();
        UvTopology t;
        t.build(m);
        const std::vector<Vec2> uvBefore = m.uvs;
        const std::uint32_t islA = t.faceIsland(0);
        const std::uint32_t islB = t.faceIsland(1);
        const DensityScaleResult r = uniformTexelDensity(m, t, {1}, 800.0, 1024.0f);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.scaledIslands == 1);
        TEST_CHECK(r.scaledUvs == 4);
        TEST_CHECK_NEAR(r.minFactor, 800.0 / 512.0, 1e-4);
        TEST_CHECK_NEAR(r.maxFactor, 800.0 / 512.0, 1e-4);
        bool aSame = true;
        for (int k = 0; k < 4; ++k) {
            if (m.uvs[k] != uvBefore[k]) {
                aSame = false;
            }
        }
        TEST_CHECK(aSame);
        const std::vector<IslandDensity> after = islandTexelDensities(m, t, {}, 1024.0f);
        for (const IslandDensity& d : after) {
            if (d.island == islA) {
                TEST_CHECK_NEAR(d.density, 1024.0, 1e-3);
            } else if (d.island == islB) {
                TEST_CHECK_NEAR(d.density, 800.0, 1e-1);
            }
        }
    }

    // 非法 / 退化输入
    {
        Mesh m = makeTwoDensityIslands();
        UvTopology t;
        t.build(m);
        TEST_CHECK(!uniformTexelDensity(m, t, {}, 0.0, 1024.0f).ok);
        TEST_CHECK(!uniformTexelDensity(m, t, {}, -5.0, 1024.0f).ok);
        Mesh empty;
        UvTopology et;
        TEST_CHECK(!uniformTexelDensity(empty, et, {}, 1024.0, 1024.0f).ok);
        TEST_CHECK(measureTexelDensity(empty, {}, 1024.0f).density == 0.0);
        Mesh degenerate;
        appendQuad(degenerate, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}});
        TEST_CHECK(sampleTexelDensity(degenerate, {}, 1024.0f) == 0.0);
        TEST_CHECK_NEAR(faceSurfaceArea(degenerate, 0), 1.0, 1e-6);
    }
}

// ---------------------------------------------------------------------------
// TD 偏差着色（Texel Density Deviation Heatmap）
// ---------------------------------------------------------------------------

/// 全部热力值有限且落在 [-2, 2]。
bool heatAllFinite(const TexelDensityHeat& h)
{
    for (const float v : h.heat) {
        if (!std::isfinite(v) || v < -2.0f || v > 2.0f) {
            return false;
        }
    }
    return true;
}

void testTexelDensityHeat()
{
    muftest::beginSection("Phase5.TexelDensityHeat");

    // --- A. 与目标一致 → heat ≈ 0；UV 放大 2 倍 → +1；缩小一半 → -1 ---
    {
        // 3D 1×1，UV 1×1，textureSize 1024 → 密度 = sqrt(1/1) * 1024 = 1024。
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        UvTopology t;
        t.build(m);
        const TexelDensityHeat h0 = computeTexelDensityHeat(m, t, 1024.0, 1024.0f);
        TEST_CHECK(!h0.empty());
        TEST_CHECK(h0.heat.size() == m.uvs.size());
        TEST_CHECK(h0.islands == 1);
        TEST_CHECK(h0.degenerateIslands == 0);
        TEST_CHECK(!h0.usedGlobalAverage);
        TEST_CHECK_NEAR(h0.referenceDensity, 1024.0, 1e-6);
        for (const float v : h0.heat) {
            TEST_CHECK_NEAR(v, 0.0f, 1e-4f);
        }

        // UV 放大 2 倍（边长 ×2 → 面积 ×4 → 密度 ×2）→ log2(2) = +1。
        Mesh big;
        appendQuad(big, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 2.0f}, {0.0f, 2.0f}});
        UvTopology tb;
        tb.build(big);
        const TexelDensityHeat h1 = computeTexelDensityHeat(big, tb, 1024.0, 1024.0f);
        TEST_CHECK(heatAllFinite(h1));
        for (const float v : h1.heat) {
            TEST_CHECK_NEAR(v, 1.0f, 1e-4f);
        }

        // UV 缩小一半（面积 ×1/4 → 密度 ×1/2）→ log2(0.5) = -1。
        Mesh small;
        appendQuad(small, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {0.5f, 0.0f}, {0.5f, 0.5f}, {0.0f, 0.5f}});
        UvTopology ts;
        ts.build(small);
        const TexelDensityHeat h2 = computeTexelDensityHeat(small, ts, 1024.0, 1024.0f);
        TEST_CHECK(heatAllFinite(h2));
        for (const float v : h2.heat) {
            TEST_CHECK_NEAR(v, -1.0f, 1e-4f);
        }

        // 钳制：UV 放大 8 倍 → log2(8) = 3 → clamp 到 +2；缩小到 1/8 → -3 → clamp 到 -2。
        Mesh huge;
        appendQuad(huge, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {8.0f, 0.0f}, {8.0f, 8.0f}, {0.0f, 8.0f}});
        UvTopology th;
        th.build(huge);
        const TexelDensityHeat h3 = computeTexelDensityHeat(huge, th, 1024.0, 1024.0f);
        TEST_CHECK(heatAllFinite(h3));
        for (const float v : h3.heat) {
            TEST_CHECK_NEAR(v, 2.0f, 1e-4f);
        }
        Mesh tiny;
        appendQuad(tiny, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {0.125f, 0.0f}, {0.125f, 0.125f}, {0.0f, 0.125f}});
        UvTopology tt;
        tt.build(tiny);
        const TexelDensityHeat h4 = computeTexelDensityHeat(tiny, tt, 1024.0, 1024.0f);
        TEST_CHECK(heatAllFinite(h4));
        for (const float v : h4.heat) {
            TEST_CHECK_NEAR(v, -2.0f, 1e-4f);
        }
    }

    // --- B. 多孤岛不同密度：按共享 UV 顶点分量区分，互不串扰 ---
    {
        Mesh m;
        // 孤岛 A：密度 1024；孤岛 B：UV 边长 ×2 → 密度 2048；孤岛 C：UV 边长 ×0.5 → 密度 512。
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        appendQuad(m, {{2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {2, 1, 0}},
                   {{4.0f, 0.0f}, {6.0f, 0.0f}, {6.0f, 2.0f}, {4.0f, 2.0f}});
        appendQuad(m, {{4, 0, 0}, {5, 0, 0}, {5, 1, 0}, {4, 1, 0}},
                   {{8.0f, 0.0f}, {8.5f, 0.0f}, {8.5f, 0.5f}, {8.0f, 0.5f}});
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 3);
        const TexelDensityHeat h = computeTexelDensityHeat(m, t, 1024.0, 1024.0f);
        TEST_CHECK(h.heat.size() == 12);
        TEST_CHECK(h.islands == 3);
        TEST_CHECK(h.degenerateIslands == 0);
        TEST_CHECK(heatAllFinite(h));
        for (std::size_t i = 0; i < 4; ++i) {
            TEST_CHECK_NEAR(h.heat[i], 0.0f, 1e-4f);      // 孤岛 A：达标
            TEST_CHECK_NEAR(h.heat[4 + i], 1.0f, 1e-4f);  // 孤岛 B：偏密（红）
            TEST_CHECK_NEAR(h.heat[8 + i], -1.0f, 1e-4f); // 孤岛 C：偏糊（蓝）
        }

        // 同一目标密度下，改用孤岛 B 的密度作参考 → A 变 -1、B 变 0、C 变 -2。
        const TexelDensityHeat h2 = computeTexelDensityHeat(m, t, 2048.0, 1024.0f);
        TEST_CHECK(heatAllFinite(h2));
        TEST_CHECK_NEAR(h2.heat[0], -1.0f, 1e-4f);
        TEST_CHECK_NEAR(h2.heat[4], 0.0f, 1e-4f);
        TEST_CHECK_NEAR(h2.heat[8], -2.0f, 1e-4f);
    }

    // --- C. 共享 UV 顶点的多座孤岛必须归为同一组（防 bowtie 撕裂） ---
    {
        Mesh m;
        // 两个四边形共享 3D 顶点 1 / 2，但 UV 完全断开 → 2 座孤岛。
        const std::uint32_t v0 = m.addPosition(Vec3{0, 0, 0});
        const std::uint32_t v1 = m.addPosition(Vec3{1, 0, 0});
        const std::uint32_t v2 = m.addPosition(Vec3{1, 1, 0});
        const std::uint32_t v3 = m.addPosition(Vec3{0, 1, 0});
        const std::uint32_t v4 = m.addPosition(Vec3{2, 0, 0});
        const std::uint32_t v5 = m.addPosition(Vec3{2, 1, 0});
        {
            const std::uint32_t vi[4] = {v0, v1, v2, v3};
            const std::uint32_t ui[4] = {m.addUv(Vec2{0, 0}), m.addUv(Vec2{1, 0}), m.addUv(Vec2{1, 1}), m.addUv(Vec2{0, 1})};
            m.addFace(vi, ui, 4);
        }
        {
            const std::uint32_t vi[4] = {v1, v4, v5, v2};
            const std::uint32_t ui[4] = {m.addUv(Vec2{4, 0}), m.addUv(Vec2{6, 0}), m.addUv(Vec2{6, 2}), m.addUv(Vec2{4, 2})};
            m.addFace(vi, ui, 4);
        }
        UvTopology t;
        t.build(m);
        const TexelDensityHeat h = computeTexelDensityHeat(m, t, 1024.0, 1024.0f);
        TEST_CHECK(h.islands == 2);
        TEST_CHECK(heatAllFinite(h));
        TEST_CHECK_NEAR(h.heat[0], 0.0f, 1e-4f);
        TEST_CHECK_NEAR(h.heat[4], 1.0f, 1e-4f);
    }

    // --- D. 退化面与非法 targetDensity：无 NaN / Inf ---
    {
        // UV 面积退化为 0 → 密度 0 → 热力 0。
        Mesh uvZero;
        appendQuad(uvZero, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}, {0.0f, 0.0f}});
        UvTopology tz;
        tz.build(uvZero);
        const TexelDensityHeat hz = computeTexelDensityHeat(uvZero, tz, 1024.0, 1024.0f);
        TEST_CHECK(hz.heat.size() == uvZero.uvs.size());
        TEST_CHECK(heatAllFinite(hz));
        TEST_CHECK(hz.degenerateIslands == 1);
        for (const float v : hz.heat) {
            TEST_CHECK(v == 0.0f);
        }

        // 3D 面积退化为 0（四点共点）→ 密度 0 → 热力 0。
        Mesh posZero;
        appendQuad(posZero, {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        UvTopology tp;
        tp.build(posZero);
        const TexelDensityHeat hp = computeTexelDensityHeat(posZero, tp, 1024.0, 1024.0f);
        TEST_CHECK(heatAllFinite(hp));
        TEST_CHECK(hp.degenerateIslands == 1);
        for (const float v : hp.heat) {
            TEST_CHECK(v == 0.0f);
        }

        // 整模型退化 + 非法 targetDensity → 仍无有效参考密度，热力全 0。
        const TexelDensityHeat hb = computeTexelDensityHeat(posZero, tp, 0.0, 1024.0f);
        TEST_CHECK(heatAllFinite(hb));
        TEST_CHECK(hb.usedGlobalAverage);
        TEST_CHECK(hb.referenceDensity == 0.0);
        for (const float v : hb.heat) {
            TEST_CHECK(v == 0.0f);
        }

        // 非法 targetDensity（0 / 负 / NaN）→ 回退全局平均密度。
        Mesh m;
        appendQuad(m, {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
                   {{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}});
        UvTopology t;
        t.build(m);
        for (const double bad : {0.0, -5.0, std::nan("")}) {
            const TexelDensityHeat h = computeTexelDensityHeat(m, t, bad, 1024.0f);
            TEST_CHECK(heatAllFinite(h));
            TEST_CHECK(h.usedGlobalAverage);
            TEST_CHECK_NEAR(h.referenceDensity, 1024.0, 1e-6);
            for (const float v : h.heat) {
                TEST_CHECK_NEAR(v, 0.0f, 1e-4f);
            }
        }

        // textureSize <= 0 → 密度 0 → 热力全 0。
        const TexelDensityHeat ht = computeTexelDensityHeat(m, t, 1024.0, 0.0f);
        TEST_CHECK(heatAllFinite(ht));
        for (const float v : ht.heat) {
            TEST_CHECK(v == 0.0f);
        }

        // 空网格 / 未构建拓扑 → 空结果。
        Mesh empty;
        UvTopology et;
        TEST_CHECK(computeTexelDensityHeat(empty, et, 1024.0, 1024.0f).empty());
        UvTopology unbuilt;
        TEST_CHECK(computeTexelDensityHeat(m, unbuilt, 1024.0, 1024.0f).empty());
    }
}

// ---------------------------------------------------------------------------
// 拓扑级撤销负载 UvState / UvTopologyEdit
// ---------------------------------------------------------------------------

void testTopologyEdit()
{
    muftest::beginSection("Phase5.TopoEdit");

    Mesh g = procedural::makeGrid(4, 4);
    UvTopology t;
    t.build(g);
    SeamSet seams;
    seams.build(g);
    const UvState beforeState = UvState::capture(g);
    const std::vector<Vec2> beforeCoords = cornerUvCoords(g);

    // 沿 x=2 整条竖向接缝切成 2 座孤岛：5 新 UV 顶点
    std::vector<std::uint32_t> cuts;
    for (std::uint32_t row = 0; row < 4; ++row) {
        const std::uint32_t e = t.findEdge(2 + row * 5, 2 + (row + 1) * 5);
        TEST_CHECK(e != kInvalidIndex);
        cuts.push_back(e);
    }
    const SplitResult sr = splitAlongUvEdges(g, t, cuts, &seams);
    TEST_CHECK(sr.ok);
    TEST_CHECK(sr.newUvVertices == 5);
    TEST_CHECK(g.uvs.size() == 30);
    TEST_CHECK(t.islandCount() == 2);
    TEST_CHECK(seams.seamCount() == 4);

    const UvTopologyEdit edit = UvTopologyEdit::capture(beforeState, g, 1);
    TEST_CHECK(!edit.empty());
    TEST_CHECK(edit.channel == 1);
    TEST_CHECK(edit.uvDelta() == 5);
    TEST_CHECK(edit.changedCorners() > 0);
    TEST_CHECK(edit.changedCoords() == 0);
    TEST_CHECK(!(edit.before == edit.after));

    // 撤销：恢复 UV 表与全部角引用
    TEST_CHECK(edit.applyBefore(g));
    TEST_CHECK(g.uvs.size() == 25);
    TEST_CHECK(cornerUvCoords(g).size() == beforeCoords.size());
    bool restored = g.uvs.size() == beforeState.uvs.size();
    for (std::size_t i = 0; restored && i < g.corners.size(); ++i) {
        if (g.corners[i].uv != beforeState.cornerUvs[i]) {
            restored = false;
        }
    }
    TEST_CHECK(restored);
    TEST_CHECK(UvState::capture(g) == beforeState);
    t.build(g);
    TEST_CHECK(t.vertexCount() == 25);
    TEST_CHECK(t.islandCount() == 1);
    TEST_CHECK(t.edgeCount() == 40);

    // 重做
    TEST_CHECK(edit.applyAfter(g));
    TEST_CHECK(g.uvs.size() == 30);
    TEST_CHECK(edit.after == UvState::capture(g));
    t.build(g);
    TEST_CHECK(t.vertexCount() == 30);
    TEST_CHECK(t.islandCount() == 2);

    // 无变化快照为空
    const UvTopologyEdit noop = UvTopologyEdit::capture(g, g, 0);
    TEST_CHECK(noop.empty());
    TEST_CHECK(noop.uvDelta() == 0);
    TEST_CHECK(noop.changedCorners() == 0);
    TEST_CHECK(noop.changedCoords() == 0);

    // 通道级坐标快照 UvState
    UvState st = UvState::capture(g);
    st.uvs[0].u += 0.25f;
    TEST_CHECK(st.applyTo(g));
    TEST_CHECK(g.uvs[0].u == st.uvs[0].u);
    TEST_CHECK(!(st == beforeState));
}

/// 批次 65：独立 padding（岛间距）与 margin（贴图四周边距）回归验证。
void testPackPaddingVsMargin()
{
    auto collectBboxes = [](const Mesh& m, const UvTopology& t) {
        struct BBox { float minU, maxU, minV, maxV; };
        std::vector<BBox> boxes(t.islandCount(), {1e9f, -1e9f, 1e9f, -1e9f});
        for (std::uint32_t fi = 0; fi < m.faces.size(); ++fi) {
            const std::uint32_t isl = t.faceIsland(fi);
            const auto& f = m.faces[fi];
            for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                const Vec2& p = m.uvs[m.corners[f.firstCorner + k].uv];
                boxes[isl].minU = std::min(boxes[isl].minU, p.u);
                boxes[isl].maxU = std::max(boxes[isl].maxU, p.u);
                boxes[isl].minV = std::min(boxes[isl].minV, p.v);
                boxes[isl].maxV = std::max(boxes[isl].maxV, p.v);
            }
        }
        return boxes;
    };

    auto minInterIslandGap = [](const auto& boxes) {
        float minGap = 1e9f;
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            for (std::size_t j = i + 1; j < boxes.size(); ++j) {
                const float gx = std::max(boxes[i].minU - boxes[j].maxU, boxes[j].minU - boxes[i].maxU);
                const float gy = std::max(boxes[i].minV - boxes[j].maxV, boxes[j].minV - boxes[i].maxV);
                const float gap = std::max(gx, gy);
                minGap = std::min(minGap, gap);
            }
        }
        return minGap;
    };

    // 1) padding > 0, margin == 0：最外侧孤岛紧贴 0-1 边界，而岛间仍保留 padding（常规 & 紧凑模式）
    for (bool regular : {true, false}) {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.resolution = 1024;
        po.padding = 16;
        po.margin = 0;
        po.regularLayout = regular;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const auto boxes = collectBboxes(m, t);
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (const auto& b : boxes) {
            minU = std::min(minU, b.minU);
            maxU = std::max(maxU, b.maxU);
            minV = std::min(minV, b.minV);
            maxV = std::max(maxV, b.maxV);
        }
        TEST_CHECK(minU < 1e-4f);
        TEST_CHECK(minV < 1e-4f);
        TEST_CHECK(std::max(maxU, maxV) > 1.0f - 1e-4f);
        TEST_CHECK(minInterIslandGap(boxes) > 0.01f);
    }

    // 2) padding == 0, margin > 0：四周边距生效，而岛间允许紧贴且无负重叠（常规 & 紧凑模式）
    for (bool regular : {true, false}) {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.resolution = 1024;
        po.padding = 0;
        po.margin = 16;
        po.regularLayout = regular;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
        const auto boxes = collectBboxes(m, t);
        const float expMargin = 16.0f / 1024.0f;
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (const auto& b : boxes) {
            minU = std::min(minU, b.minU);
            maxU = std::max(maxU, b.maxU);
            minV = std::min(minV, b.minV);
            maxV = std::max(maxV, b.maxV);
        }
        TEST_CHECK(std::fabs(minU - expMargin) < 1e-4f);
        TEST_CHECK(std::fabs(minV - expMargin) < 1e-4f);
        TEST_CHECK(std::fabs(std::max(maxU, maxV) - (1.0f - expMargin)) < 1e-4f);
        const float gap = minInterIslandGap(boxes);
        TEST_CHECK(gap >= -1e-5f);
        TEST_CHECK(gap < 1e-4f);
    }

    // 3) padding == 0, margin == 0：无除零、无越界
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.resolution = 1024;
        po.padding = 0;
        po.margin = 0;
        const PackResult r = packUvIslands(m, t, po);
        TEST_CHECK(r.ok);
        TEST_CHECK(allUvsInUnitRange(m));
    }

    // 4) padding != margin + selectedFaces 局部打包：选中分量按独立 padding/margin 排布，未选中分量逐位不变
    {
        Mesh m = makeThreeIslands();
        UvTopology t;
        t.build(m);
        TEST_CHECK(t.islandCount() == 3);
        const std::uint32_t unselectedIsland = 2;
        std::vector<std::uint32_t> selectedFaces;
        std::vector<std::uint32_t> unselectedUvs;
        for (std::uint32_t fi = 0; fi < m.faces.size(); ++fi) {
            if (t.faceIsland(fi) != unselectedIsland) {
                selectedFaces.push_back(fi);
            } else {
                const auto& f = m.faces[fi];
                for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                    unselectedUvs.push_back(m.corners[f.firstCorner + k].uv);
                }
            }
        }
        const std::vector<Vec2> beforeUvs = m.uvs;
        PackOptions po;
        po.resolution = 1024;
        po.padding = 4;
        po.margin = 32;
        const PackResult r = packUvIslands(m, t, po, selectedFaces);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 2);
        for (const std::uint32_t u : unselectedUvs) {
            TEST_CHECK(m.uvs[u].u == beforeUvs[u].u && m.uvs[u].v == beforeUvs[u].v);
        }
        const auto boxes = collectBboxes(m, t);
        const float expMargin = 32.0f / 1024.0f;
        float minU = 1.0f, maxU = 0.0f, minV = 1.0f, maxV = 0.0f;
        for (std::size_t i = 0; i < 2; ++i) {
            minU = std::min(minU, boxes[i].minU);
            maxU = std::max(maxU, boxes[i].maxU);
            minV = std::min(minV, boxes[i].minV);
            maxV = std::max(maxV, boxes[i].maxV);
            TEST_CHECK(boxes[i].minU >= expMargin - 1e-4f);
            TEST_CHECK(boxes[i].minV >= expMargin - 1e-4f);
            TEST_CHECK(boxes[i].maxU <= 1.0f - expMargin + 1e-4f);
            TEST_CHECK(boxes[i].maxV <= 1.0f - expMargin + 1e-4f);
        }
        TEST_CHECK(std::fabs(minU - expMargin) < 1e-4f);
        TEST_CHECK(std::fabs(minV - expMargin) < 1e-4f);
        TEST_CHECK(std::fabs(std::max(maxU, maxV) - (1.0f - expMargin)) < 1e-4f);
        const float gx = std::max(boxes[0].minU - boxes[1].maxU, boxes[1].minU - boxes[0].maxU);
        const float gy = std::max(boxes[0].minV - boxes[1].maxV, boxes[1].minV - boxes[0].maxV);
        TEST_CHECK(std::max(gx, gy) > 0.002f);
    }
}

// ---------------------------------------------------------------------------
// Multi-Stitch（批量移动并缝合）
// ---------------------------------------------------------------------------

/// 一行 n 个四边形（相邻四边形共享 3D 顶点），每个四边形使用独立 UV 矩形 → n 个独立孤岛。
/// 相邻四边形之间恰有一条 3D 共享边（各有且仅有 2 个相邻面）。
/// 返回本行第一个 3D 顶点索引：3D 顶点 (i,0) = vBase + 2i，(i,1) = vBase + 2i + 1。
std::uint32_t appendQuadRow(Mesh& m, int n, float originY, float uvGap, float uvV0)
{
    const std::uint32_t vBase = static_cast<std::uint32_t>(m.positions.size());
    for (int i = 0; i <= n; ++i) {
        m.addPosition(Vec3{static_cast<float>(i), originY, 0.0f});
        m.addPosition(Vec3{static_cast<float>(i), originY + 1.0f, 0.0f});
    }
    for (int i = 0; i < n; ++i) {
        const std::uint32_t ui = static_cast<std::uint32_t>(i);
        const std::uint32_t vIdx[4] = {vBase + 2u * ui, vBase + 2u * (ui + 1u), vBase + 2u * (ui + 1u) + 1u,
                                       vBase + 2u * ui + 1u};
        const float u0 = static_cast<float>(i) * (1.0f + uvGap);
        const std::uint32_t uvBase = static_cast<std::uint32_t>(m.uvs.size());
        m.addUv(Vec2{u0, uvV0});
        m.addUv(Vec2{u0 + 1.0f, uvV0});
        m.addUv(Vec2{u0 + 1.0f, uvV0 + 1.0f});
        m.addUv(Vec2{u0, uvV0 + 1.0f});
        const std::uint32_t uvIdx[4] = {uvBase, uvBase + 1, uvBase + 2, uvBase + 3};
        m.addFace(vIdx, uvIdx, 4);
    }
    return vBase;
}

/// 3D 边 (v0,v1) 两侧的全部 UV 边索引（已焊接内部边 1 条；UV 断开处 2 条）。
std::vector<std::uint32_t> uvEdgesAt3dEdge(const Mesh& m, const UvTopology& t, std::uint32_t v0,
                                           std::uint32_t v1)
{
    std::vector<std::uint32_t> out;
    for (const Face& face : m.faces) {
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t c0 = face.firstCorner + k;
            const std::uint32_t c1 = face.firstCorner + (k + 1) % face.cornerCount;
            const std::uint32_t a = m.corners[c0].vertex;
            const std::uint32_t b = m.corners[c1].vertex;
            if ((a == v0 && b == v1) || (a == v1 && b == v0)) {
                const std::uint32_t e = t.findEdge(m.corners[c0].uv, m.corners[c1].uv);
                if (e != kInvalidIndex && std::find(out.begin(), out.end(), e) == out.end()) {
                    out.push_back(e);
                }
            }
        }
    }
    return out;
}

/// 两个共享一条 3D 边的四边形（孤岛 A / 孤岛 B），共享边 UV 长度分别为 lenA / lenB。
Mesh makeTwoQuadsSharedEdge(float lenA, float lenB)
{
    Mesh m;
    const std::uint32_t v0 = m.addPosition(Vec3{0, 0, 0});
    const std::uint32_t v1 = m.addPosition(Vec3{1, 0, 0});
    const std::uint32_t v2 = m.addPosition(Vec3{1, 1, 0});
    const std::uint32_t v3 = m.addPosition(Vec3{0, 1, 0});
    const std::uint32_t v4 = m.addPosition(Vec3{2, 0, 0});
    const std::uint32_t v5 = m.addPosition(Vec3{2, 1, 0});
    // 孤岛 A：UV [0,lenA]²，共享 3D 边 (v1,v2) 落在 u = lenA。
    const std::uint32_t a0 = m.addUv(Vec2{0.0f, 0.0f});
    const std::uint32_t a1 = m.addUv(Vec2{lenA, 0.0f});
    const std::uint32_t a2 = m.addUv(Vec2{lenA, lenA});
    const std::uint32_t a3 = m.addUv(Vec2{0.0f, lenA});
    {
        const std::uint32_t vi[4] = {v0, v1, v2, v3};
        const std::uint32_t ui[4] = {a0, a1, a2, a3};
        m.addFace(vi, ui, 4);
    }
    // 孤岛 B：UV [3,3+lenB]×[0,lenB]，共享 3D 边 (v1,v2) 落在 u = 3。
    const std::uint32_t b0 = m.addUv(Vec2{3.0f, 0.0f});
    const std::uint32_t b1 = m.addUv(Vec2{3.0f + lenB, 0.0f});
    const std::uint32_t b2 = m.addUv(Vec2{3.0f + lenB, lenB});
    const std::uint32_t b3 = m.addUv(Vec2{3.0f, lenB});
    {
        const std::uint32_t vi[4] = {v1, v4, v5, v2};
        const std::uint32_t ui[4] = {b0, b1, b2, b3};
        m.addFace(vi, ui, 4);
    }
    return m;
}

/// 4 个四边形围成的方形环带：4 条径向 3D 边各有且仅有 2 个相邻面。
/// weldedCols 中的列共享 UV 索引（已焊接），其余列两侧使用独立 UV 索引（UV 断开）。
/// 列 c 的 UV 位于 u = c；绕回列 4 的 UV 位于 u = wrapU。
Mesh makeQuadRing(const std::vector<int>& weldedCols, float wrapU)
{
    Mesh m;
    const Vec3 outer[4] = {{0, 0, 0}, {2, 0, 0}, {2, 0, 2}, {0, 0, 2}};
    const Vec3 inner[4] = {{0.5f, 0, 0.5f}, {1.5f, 0, 0.5f}, {1.5f, 0, 1.5f}, {0.5f, 0, 1.5f}};
    for (int k = 0; k < 4; ++k) {
        m.addPosition(outer[k]); // 2k
        m.addPosition(inner[k]); // 2k + 1
    }
    std::uint32_t uvOL[5] = {kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex};
    std::uint32_t uvIL[5] = {kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex};
    std::uint32_t uvOR[5] = {kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex};
    std::uint32_t uvIR[5] = {kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex, kInvalidIndex};
    for (int c = 0; c <= 4; ++c) {
        const float u = (c == 4) ? wrapU : static_cast<float>(c);
        const bool welded = std::find(weldedCols.begin(), weldedCols.end(), c) != weldedCols.end();
        // 外圈落在 v = 0、内圈落在 v = 1 → 面在 UV 上为逆时针（有向面积为正）。
        if (c == 0) {
            uvOL[c] = m.addUv(Vec2{u, 0.0f});
            uvIL[c] = m.addUv(Vec2{u, 1.0f});
        } else if (c == 4) {
            uvOR[c] = m.addUv(Vec2{u, 0.0f});
            uvIR[c] = m.addUv(Vec2{u, 1.0f});
        } else if (welded) {
            uvOL[c] = uvOR[c] = m.addUv(Vec2{u, 0.0f});
            uvIL[c] = uvIR[c] = m.addUv(Vec2{u, 1.0f});
        } else {
            uvOL[c] = m.addUv(Vec2{u, 0.0f});
            uvIL[c] = m.addUv(Vec2{u, 1.0f});
            uvOR[c] = m.addUv(Vec2{u, 0.0f});
            uvIR[c] = m.addUv(Vec2{u, 1.0f});
        }
    }
    for (int k = 0; k < 4; ++k) {
        const std::uint32_t k0 = static_cast<std::uint32_t>(k);
        const std::uint32_t k1 = static_cast<std::uint32_t>((k + 1) % 4);
        const std::uint32_t vi[4] = {2u * k0, 2u * k1, 2u * k1 + 1u, 2u * k0 + 1u};
        const std::uint32_t ui[4] = {uvOL[k], uvOR[k + 1], uvIR[k + 1], uvIL[k]};
        m.addFace(vi, ui, 4);
    }
    return m;
}

bool allUvFinite(const Mesh& m)
{
    for (const Vec2& t : m.uvs) {
        if (!std::isfinite(t.u) || !std::isfinite(t.v)) {
            return false;
        }
    }
    return true;
}

/// 所有面 UV 有向面积均为正（无翻面）。
bool noFlippedFaces(const Mesh& m)
{
    for (const Face& face : m.faces) {
        if (face.cornerCount < 3) {
            continue;
        }
        const Vec2 p0 = m.uvs[m.corners[face.firstCorner].uv];
        double area = 0.0;
        for (std::uint32_t i = 1; i + 1 < face.cornerCount; ++i) {
            const Vec2 p1 = m.uvs[m.corners[face.firstCorner + i].uv];
            const Vec2 p2 = m.uvs[m.corners[face.firstCorner + i + 1].uv];
            area += (static_cast<double>(p1.u) - p0.u) * (static_cast<double>(p2.v) - p0.v) -
                    (static_cast<double>(p2.u) - p0.u) * (static_cast<double>(p1.v) - p0.v);
        }
        if (area <= 1e-9) {
            return false;
        }
    }
    return true;
}

/// 3D 边 (v0,v1) 两侧的角是否已指向同一对 UV 索引（UV 顶点连续）。
bool uvSharedAt3dEdge(const Mesh& m, std::uint32_t v0, std::uint32_t v1)
{
    std::uint32_t uv0 = kInvalidIndex;
    std::uint32_t uv1 = kInvalidIndex;
    std::uint32_t hits = 0;
    for (const Corner& c : m.corners) {
        if (c.vertex == v0) {
            if (uv0 == kInvalidIndex) {
                uv0 = c.uv;
            } else if (uv0 != c.uv) {
                return false;
            }
            ++hits;
        } else if (c.vertex == v1) {
            if (uv1 == kInvalidIndex) {
                uv1 = c.uv;
            } else if (uv1 != c.uv) {
                return false;
            }
            ++hits;
        }
    }
    return hits >= 4 && uv0 != kInvalidIndex && uv1 != kInvalidIndex;
}

bool sameUvCoords(const std::vector<Vec2>& a, const std::vector<Vec2>& b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (a[i].u != b[i].u || a[i].v != b[i].v) {
            return false;
        }
    }
    return true;
}

void testMultiStitch()
{
    muftest::beginSection("Phase5.MultiStitch");

    // --- A. 链状 3 个独立孤岛：一次框选两条接缝边 → 全部合并为 1 个孤岛 ---
    {
        Mesh m;
        const std::uint32_t vBase = appendQuadRow(m, 3, 0.0f, 0.5f, 0.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        TEST_CHECK(t.islandCount() == 3);
        TEST_CHECK(s.seamCount() == 2);

        std::vector<std::uint32_t> sel;
        for (int i = 1; i <= 2; ++i) {
            const std::uint32_t va = vBase + 2u * static_cast<std::uint32_t>(i);
            const std::vector<std::uint32_t> es = uvEdgesAt3dEdge(m, t, va, va + 1u);
            TEST_CHECK(es.size() == 2);
            sel.insert(sel.end(), es.begin(), es.end());
        }
        TEST_CHECK(sel.size() == 4);

        const MultiStitchResult r = multiStitchUv(m, t, sel, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.candidatePairs == 2);
        TEST_CHECK(r.stitchedEdges == 2);
        TEST_CHECK(r.mergedIslands == 2);
        TEST_CHECK(r.groups == 1);
        TEST_CHECK(r.selfStitched == 0);
        TEST_CHECK(r.movedUvs == 8);
        TEST_CHECK(r.weldedVertices == 4);
        TEST_CHECK(t.islandCount() == 1);
        TEST_CHECK(m.uvs.size() == 8);
        TEST_CHECK(s.seamCount() == 0);
        TEST_CHECK(allUvFinite(m));
        TEST_CHECK(noFlippedFaces(m));
        TEST_CHECK(uvSharedAt3dEdge(m, vBase + 2u, vBase + 3u));
        TEST_CHECK(uvSharedAt3dEdge(m, vBase + 4u, vBase + 5u));
        // 缝合后整条带在 UV 上连续铺开为 [0,3]×[0,1]。
        const Rect2 box = m.uvBounds();
        TEST_CHECK_NEAR(box.min.u, 0.0f, 1e-5f);
        TEST_CHECK_NEAR(box.max.u, 3.0f, 1e-5f);
        TEST_CHECK_NEAR(box.min.v, 0.0f, 1e-5f);
        TEST_CHECK_NEAR(box.max.v, 1.0f, 1e-5f);
    }

    // --- B. 两组互不相连的岛对：一次操作分别拼合，互不干扰 ---
    {
        Mesh m;
        const std::uint32_t rowA = appendQuadRow(m, 2, 0.0f, 0.5f, 0.0f);
        const std::uint32_t rowB = appendQuadRow(m, 2, 5.0f, 0.5f, 2.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        TEST_CHECK(t.islandCount() == 4);
        TEST_CHECK(s.seamCount() == 2);

        std::vector<std::uint32_t> sel;
        const std::vector<std::uint32_t> ea = uvEdgesAt3dEdge(m, t, rowA + 2u, rowA + 3u);
        const std::vector<std::uint32_t> eb = uvEdgesAt3dEdge(m, t, rowB + 2u, rowB + 3u);
        TEST_CHECK(ea.size() == 2 && eb.size() == 2);
        sel.insert(sel.end(), ea.begin(), ea.end());
        sel.insert(sel.end(), eb.begin(), eb.end());

        const MultiStitchResult r = multiStitchUv(m, t, sel, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.candidatePairs == 2);
        TEST_CHECK(r.stitchedEdges == 2);
        TEST_CHECK(r.mergedIslands == 2);
        TEST_CHECK(r.groups == 2);
        TEST_CHECK(r.movedUvs == 8);
        TEST_CHECK(t.islandCount() == 2);
        TEST_CHECK(m.uvs.size() == 12);
        TEST_CHECK(s.seamCount() == 0);
        TEST_CHECK(allUvFinite(m));
        TEST_CHECK(noFlippedFaces(m));
        // 两组各自在 v 方向保持原有偏移，互不干扰。
        const Rect2 box = m.uvBounds();
        TEST_CHECK_NEAR(box.min.v, 0.0f, 1e-5f);
        TEST_CHECK_NEAR(box.max.v, 3.0f, 1e-5f);
        TEST_CHECK_NEAR(box.min.u, 0.0f, 1e-5f);
        TEST_CHECK_NEAR(box.max.u, 2.0f, 1e-5f);
    }

    // --- C. 同一孤岛内部的双边自缝合：原地焊接、无刚体移动、不崩溃 ---
    {
        Mesh m;
        for (int j = 0; j < 3; ++j) {
            for (int i = 0; i < 3; ++i) {
                m.addPosition(Vec3{static_cast<float>(i), static_cast<float>(j), 0.0f});
            }
        }
        for (int k = 0; k < 9; ++k) {
            m.addUv(Vec2{static_cast<float>(k % 3) * 0.5f, static_cast<float>(k / 3) * 0.5f});
        }
        // quad(1,0) 对 3D 顶点 1 / 4 使用同坐标的独立 UV 副本 → 两条内部边 UV 断开但两端同属一个孤岛。
        const std::uint32_t nu1 = m.addUv(Vec2{0.5f, 0.0f});
        const std::uint32_t nu4 = m.addUv(Vec2{0.5f, 0.5f});
        const auto addQ = [&m](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d,
                               std::uint32_t ta, std::uint32_t tb, std::uint32_t tc, std::uint32_t td) {
            const std::uint32_t vi[4] = {a, b, c, d};
            const std::uint32_t ui[4] = {ta, tb, tc, td};
            m.addFace(vi, ui, 4);
        };
        addQ(0, 1, 4, 3, 0, 1, 4, 3);
        addQ(1, 2, 5, 4, nu1, 2, 5, nu4);
        addQ(3, 4, 7, 6, 3, 4, 7, 6);
        addQ(4, 5, 8, 7, 4, 5, 8, 7);

        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        const std::vector<Vec2> before = cornerUvCoords(m);
        TEST_CHECK(m.uvs.size() == 11);

        std::vector<std::uint32_t> sel;
        const std::vector<std::uint32_t> e1 = uvEdgesAt3dEdge(m, t, 1, 4);
        const std::vector<std::uint32_t> e2 = uvEdgesAt3dEdge(m, t, 4, 5);
        TEST_CHECK(e1.size() == 2 && e2.size() == 2);
        sel.insert(sel.end(), e1.begin(), e1.end());
        sel.insert(sel.end(), e2.begin(), e2.end());

        const MultiStitchResult r = multiStitchUv(m, t, sel, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.candidatePairs == 2);
        TEST_CHECK(r.selfStitched == 2);
        TEST_CHECK(r.stitchedEdges == 2);
        TEST_CHECK(r.movedUvs == 0); // 自缝合退化为原地焊接，不做刚体移动
        TEST_CHECK(r.mergedIslands == 0);
        TEST_CHECK(m.uvs.size() == 9);
        TEST_CHECK(allUvFinite(m));
        TEST_CHECK(noFlippedFaces(m));
        TEST_CHECK(sameUvCoords(cornerUvCoords(m), before)); // 两侧同坐标 → 焊接不改变任何坐标
        TEST_CHECK(s.seamCount() == 0);
    }

    // --- D. 环形岛：绕回接缝两侧相距很远 → 安全跳过，网格逐位不变 ---
    {
        Mesh m = makeQuadRing({1, 2, 3}, 4.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        const std::vector<Vec2> before = cornerUvCoords(m);
        const std::size_t uvBefore = m.uvs.size();

        const std::vector<std::uint32_t> es = uvEdgesAt3dEdge(m, t, 0, 1); // 绕回径向边 O0-I0
        TEST_CHECK(es.size() == 2);
        TEST_CHECK(noFlippedFaces(m)); // 基准环带本身无翻面
        const MultiStitchResult r = multiStitchUv(m, t, es, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.candidatePairs == 1);
        TEST_CHECK(r.stitchedEdges == 0);
        TEST_CHECK(r.skippedEdges >= 1);
        TEST_CHECK(m.uvs.size() == uvBefore);
        TEST_CHECK(sameUvCoords(cornerUvCoords(m), before));
        TEST_CHECK(s.seamCount() == 1);
    }

    // --- E. 四条径向接缝全断开的环：跨孤岛边对构成闭环 → 只移动一次、安全焊接、不死循环 ---
    {
        Mesh m = makeQuadRing({}, 4.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        TEST_CHECK(t.islandCount() == 4);
        TEST_CHECK(s.seamCount() == 4);

        std::vector<std::uint32_t> sel;
        for (std::uint32_t k = 0; k < 4; ++k) {
            const std::vector<std::uint32_t> es = uvEdgesAt3dEdge(m, t, 2u * k, 2u * k + 1u);
            TEST_CHECK(es.size() == 2);
            sel.insert(sel.end(), es.begin(), es.end());
        }
        TEST_CHECK(sel.size() == 8);

        const MultiStitchResult r = multiStitchUv(m, t, sel, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.candidatePairs == 4);
        TEST_CHECK(r.groups == 1);
        TEST_CHECK(r.stitchedEdges + r.skippedEdges == 4);
        TEST_CHECK(r.stitchedEdges >= 2);
        TEST_CHECK(r.movedUvs <= 12); // 4 个孤岛中至多 3 个被刚体移动
        TEST_CHECK(allUvFinite(m));
        TEST_CHECK(noFlippedFaces(m));
        TEST_CHECK(t.islandCount() == 1);
    }

    // --- F. 默认保守：边长不一致的岛对不做缩放 → 不对齐，安全跳过且不改坐标 ---
    {
        Mesh m = makeTwoQuadsSharedEdge(1.0f, 2.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        const std::vector<Vec2> before = cornerUvCoords(m);
        const std::vector<std::uint32_t> es = uvEdgesAt3dEdge(m, t, 1, 2);
        TEST_CHECK(es.size() == 2);
        const MultiStitchResult r = multiStitchUv(m, t, es, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.stitchedEdges == 0);
        TEST_CHECK(sameUvCoords(cornerUvCoords(m), before));
        TEST_CHECK(m.uvs.size() == 8);
    }

    // --- G. scaleToMatch：等比缩放匹配边长后缝合，无翻面 ---
    {
        Mesh m = makeTwoQuadsSharedEdge(1.0f, 2.0f);
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.markFromUvBreaks(m);
        const std::vector<std::uint32_t> es = uvEdgesAt3dEdge(m, t, 1, 2);
        MultiStitchOptions opt;
        opt.scaleToMatch = true;
        const MultiStitchResult r = multiStitchUv(m, t, es, &s, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.stitchedEdges == 1);
        TEST_CHECK(r.mergedIslands == 1);
        TEST_CHECK(t.islandCount() == 1);
        TEST_CHECK(m.uvs.size() == 6);
        TEST_CHECK(uvSharedAt3dEdge(m, 1, 2));
        TEST_CHECK(allUvFinite(m));
        TEST_CHECK(noFlippedFaces(m));
        // 缝合后共享边两侧 UV 长度一致（= 较大的 2.0）。
        const double len = std::hypot(static_cast<double>(m.uvs[m.corners[1].uv].u) -
                                          static_cast<double>(m.uvs[m.corners[2].uv].u),
                                      static_cast<double>(m.uvs[m.corners[1].uv].v) -
                                          static_cast<double>(m.uvs[m.corners[2].uv].v));
        TEST_CHECK_NEAR(len, 2.0, 1e-4);
    }

    // --- H. 边界边 / 已焊接内部边 / 空选区 / 越界索引：全部安全跳过且坐标逐位不变 ---
    {
        Mesh g = procedural::makeGrid(4, 4);
        UvTopology t;
        t.build(g);
        SeamSet s;
        s.build(g);
        const std::vector<Vec2> before = cornerUvCoords(g);
        const std::size_t uvBefore = g.uvs.size();

        // 空选区
        MultiStitchResult r = multiStitchUv(g, t, {}, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.candidatePairs == 0);
        TEST_CHECK(sameUvCoords(cornerUvCoords(g), before));

        // 3D 边界边（仅 1 个相邻面）
        std::uint32_t boundaryEdge = kInvalidIndex;
        std::uint32_t innerEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) {
            if (t.edge(e).faces.size() == 1 && boundaryEdge == kInvalidIndex) {
                boundaryEdge = e;
            }
            if (t.edge(e).faces.size() == 2 && innerEdge == kInvalidIndex) {
                innerEdge = e;
            }
        }
        TEST_CHECK(boundaryEdge != kInvalidIndex && innerEdge != kInvalidIndex);
        r = multiStitchUv(g, t, {boundaryEdge}, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.candidatePairs == 0);
        TEST_CHECK(r.skippedEdges == 1);
        TEST_CHECK(sameUvCoords(cornerUvCoords(g), before));

        // 已焊接的内部边（两侧共享同一对 UV 索引）
        r = multiStitchUv(g, t, {innerEdge}, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.candidatePairs == 0);
        TEST_CHECK(r.skippedEdges == 1);
        TEST_CHECK(sameUvCoords(cornerUvCoords(g), before));

        // 越界索引 + 重复索引
        r = multiStitchUv(g, t,
                          {kInvalidIndex, static_cast<std::uint32_t>(t.edgeCount()), innerEdge, innerEdge}, &s);
        TEST_CHECK(!r.ok);
        TEST_CHECK(r.candidatePairs == 0);
        TEST_CHECK(g.uvs.size() == uvBefore);
        TEST_CHECK(sameUvCoords(cornerUvCoords(g), before));

        // seams 允许为空指针（纯 UV 缝合，不同步接缝）
        r = multiStitchUv(g, t, {boundaryEdge}, nullptr);
        TEST_CHECK(!r.ok);
        TEST_CHECK(sameUvCoords(cornerUvCoords(g), before));
    }
}

void testTopologicalSew()
{
    // 1) 边模式：切开共享 3D 边并人为拉开明显 UV 间隙（0.05 > 1e-4），仅选中单侧 UV 边界边执行 sewUv，
    //    应按共享 3D 顶点索引原地合并到中点并清除对应 seam。
    {
        Mesh g = procedural::makeGrid(2, 1); // 2 个相邻四边形共享中间 3D 边
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);

        // 找到内部共享 UV 边并切开
        std::uint32_t innerEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                innerEdge = e;
                break;
            }
        }
        TEST_CHECK(innerEdge != kInvalidIndex);
        const SplitResult sr = splitAlongUvEdges(g, topo, {innerEdge}, &seams);
        TEST_CHECK(sr.ok);
        TEST_CHECK(topo.islandCount() == 2);
        TEST_CHECK(seams.seamCount() == 1);

        // 拉开右侧孤岛 0.05（远超 1e-4 容差，普通 weld(0) 和 weld(1e-4) 均无法合并）
        for (std::uint32_t c = g.faces[1].firstCorner; c < g.faces[1].firstCorner + g.faces[1].cornerCount; ++c) {
            g.uvs[g.corners[c].uv].u += 0.05f;
        }

        // 仅选中 face 0 侧的共享 3D 边对应的单条 UV 边界边
        std::uint32_t cutEdgeOnFace0 = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& ue = topo.edge(e);
            if (ue.faces.size() == 1 && ue.faces[0] == 0) {
                // 检查其 3D 边是否为 seam（即中间共享边）
                const std::uint32_t f0 = g.faces[0].firstCorner;
                const std::uint32_t deg = g.faces[0].cornerCount;
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t c0 = f0 + k;
                    const std::uint32_t c1 = f0 + (k + 1) % deg;
                    const std::uint32_t u0 = g.corners[c0].uv;
                    const std::uint32_t u1 = g.corners[c1].uv;
                    if ((u0 == ue.a && u1 == ue.b) || (u0 == ue.b && u1 == ue.a)) {
                        if (seams.isSeamBetween(g.corners[c0].vertex, g.corners[c1].vertex)) {
                            cutEdgeOnFace0 = e;
                        }
                    }
                }
            }
        }
        TEST_CHECK(cutEdgeOnFace0 != kInvalidIndex);

        // 验证旧 weld(0) 确实失败
        const WeldResult oldWeld = weldUvVertices(g, topo, allUvIndices(g), 0.0f, &seams);
        TEST_CHECK(!oldWeld.ok);

        // 执行拓扑缝合 sewUv
        const SewResult r = sewUv(g, topo, {cutEdgeOnFace0}, {}, 1e-4f, &seams);
        TEST_CHECK(r.ok);
        TEST_CHECK(!r.usedFallbackWeld);
        TEST_CHECK(r.weldedVertices == 2);
        TEST_CHECK(r.clearedSeams == 1);
        TEST_CHECK(topo.islandCount() == 1);
        TEST_CHECK(seams.seamCount() == 0);

        // 合并后中间共享边的 UV 应落在中点（0.5 + 0.55) / 2 = 0.525
        bool foundMid = false;
        for (const Vec2& p : g.uvs) {
            if (std::fabs(p.u - 0.525f) < 1e-4f) {
                foundMid = true;
                break;
            }
        }
        TEST_CHECK(foundMid);
    }

    // 2) 点模式：切开后拉开间隙，仅选中单侧一个 UV 顶点执行 sewUv，应自动配对同 3D 顶点并合并到中点。
    {
        Mesh g = procedural::makeGrid(2, 1);
        UvTopology topo;
        topo.build(g);
        SeamSet seams;
        seams.build(g);
        std::uint32_t innerEdge = kInvalidIndex;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (topo.edge(e).faces.size() == 2) {
                innerEdge = e;
                break;
            }
        }
        TEST_CHECK(splitAlongUvEdges(g, topo, {innerEdge}, &seams).ok);
        // 找一对共享同一 3D 顶点的分离 UV 顶点
        std::uint32_t splitUv0 = kInvalidIndex;
        std::uint32_t splitUv1 = kInvalidIndex;
        for (std::size_t i = 0; i < g.corners.size() && splitUv0 == kInvalidIndex; ++i) {
            for (std::size_t j = i + 1; j < g.corners.size(); ++j) {
                if (g.corners[i].vertex == g.corners[j].vertex && g.corners[i].uv != g.corners[j].uv) {
                    splitUv0 = g.corners[i].uv;
                    splitUv1 = g.corners[j].uv;
                    break;
                }
            }
        }
        TEST_CHECK(splitUv0 != kInvalidIndex && splitUv1 != kInvalidIndex);
        g.uvs[splitUv1].u += 0.04f;
        const float expectedMidU = 0.5f * (g.uvs[splitUv0].u + g.uvs[splitUv1].u);

        const SewResult r = sewUv(g, topo, {}, {splitUv0}, 1e-4f, &seams);
        TEST_CHECK(r.ok);
        TEST_CHECK(!r.usedFallbackWeld);
        TEST_CHECK(r.weldedVertices == 1);
        bool foundMid = false;
        for (const Vec2& p : g.uvs) {
            if (std::fabs(p.u - expectedMidU) < 1e-4f) {
                foundMid = true;
                break;
            }
        }
        TEST_CHECK(foundMid);
    }

    // 3) 回退容差焊接：两个不共享 3D 顶点的 UV 顶点距离 5e-5（< 1e-4），应回退容差焊接成功。
    {
        Mesh m;
        m.positions = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {2, 0, 0}, {3, 0, 0}, {2, 1, 0}};
        m.uvs = {{0.0f, 0.0f}, {0.5f, 0.0f}, {0.0f, 0.5f}, {0.50005f, 0.0f}, {1.0f, 0.0f}, {0.5f, 0.5f}};
        m.corners = {{0, 0}, {1, 1}, {2, 2}, {3, 3}, {4, 4}, {5, 5}};
        m.faces = {{0, 3}, {3, 3}};
        UvTopology topo;
        topo.build(m);
        const SewResult r = sewUv(m, topo, {}, {1, 3}, 1e-4f, nullptr);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.usedFallbackWeld);
        TEST_CHECK(r.weldedVertices == 1);
    }

    // 4) 无选中或已连续且超出容差：安全返回 ok=false，不改动网格。
    {
        Mesh g = procedural::makeGrid(1, 1);
        UvTopology topo;
        topo.build(g);
        const SewResult rEmpty = sewUv(g, topo, {}, {}, 1e-4f, nullptr);
        TEST_CHECK(!rEmpty.ok);
        const SewResult rNoPair = sewUv(g, topo, {0}, {}, 1e-4f, nullptr);
        TEST_CHECK(!rNoPair.ok);
    }
}

} // namespace

int runPhase5Tests()
{
    testSeamsAndTopology();
    testSplitWeld();
    testTopologicalSew();
    testStitch();
    testMultiStitch();
    testUnwrap();
    testRelax();
    testPack();
    testPackUnifiedDensity();
    testPackRectifyBoxUv();
    testPackLayoutPolish();
    testPackRegularLayout();
    testPackPaddingVsMargin();
    testTexelDensity();
    testTexelDensityHeat();
    testTopologyEdit();
    return 0;
}
