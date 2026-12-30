// Phase 6：边界条件与崩溃测试（非流形几何体 / 退化面 / 损坏结构 / 非有限坐标）。
// 目标：所有入口对异常输入安全降级、不崩溃、不传播 NaN，不要求语义上“成功”。
#include "test_common.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "muv/Distortion.h"
#include "muv/MeshGuard.h"
#include "muv/Overlay3D.h"
#include "muv/Packing.h"
#include "muv/RenderData.h"
#include "muv/Selection.h"
#include "muv/SubObjectMap.h"
#include "muv/TexelDensity.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"
#include "muv/UvOps.h"

using namespace muv;

namespace {

bool allFiniteUvs(const Mesh& m)
{
    for (const Vec2& t : m.uvs) {
        if (!std::isfinite(t.u) || !std::isfinite(t.v)) {
            return false;
        }
    }
    return true;
}

bool allFiniteOverlay(const Overlay3DData& d)
{
    for (const Vec3& p : d.markers) {
        if (!finiteVec3(p)) return false;
    }
    for (const auto& s : d.segments) {
        if (!finiteVec3(s.first) || !finiteVec3(s.second)) return false;
    }
    for (const auto& s : d.fillSegments) {
        if (!finiteVec3(s.first) || !finiteVec3(s.second)) return false;
    }
    for (const auto& s : d.seamSegments) {
        if (!finiteVec3(s.first) || !finiteVec3(s.second)) return false;
    }
    return true;
}

/// 非流形测试网格：三张四边形共用同一条 3D 边 (0,1) 与同一条 UV 边 (uv 0,1)。
/// 位置 0..7；UV 0..7（共用 0/1 作为脊线，其余每面独立）。
Mesh makeNonManifoldFan()
{
    Mesh m;
    m.positions = {
        Vec3{0.0f, 0.0f, 0.0f},  // 0 脊线
        Vec3{1.0f, 0.0f, 0.0f},  // 1 脊线
        Vec3{0.0f, 1.0f, 0.0f},  // 2 A
        Vec3{1.0f, 1.0f, 0.0f},  // 3 A
        Vec3{1.0f, 0.0f, 1.0f},  // 4 B
        Vec3{0.0f, 0.0f, 1.0f},  // 5 B
        Vec3{1.0f, 0.0f, -1.0f}, // 6 C
        Vec3{0.0f, 0.0f, -1.0f}, // 7 C
    };
    m.uvs = {
        Vec2{0.0f, 0.0f},  // 0 共享
        Vec2{1.0f, 0.0f},  // 1 共享
        Vec2{0.0f, 1.0f},  // 2 A
        Vec2{1.0f, 1.0f},  // 3 A
        Vec2{1.0f, 0.5f},  // 4 B
        Vec2{0.0f, 0.5f},  // 5 B
        Vec2{1.0f, -0.5f}, // 6 C
        Vec2{0.0f, -0.5f}, // 7 C
    };
    const std::uint32_t vA[4] = {0, 1, 3, 2};
    const std::uint32_t uA[4] = {0, 1, 3, 2};
    const std::uint32_t vB[4] = {0, 1, 4, 5};
    const std::uint32_t uB[4] = {0, 1, 5, 4};
    const std::uint32_t vC[4] = {0, 1, 6, 7};
    const std::uint32_t uC[4] = {0, 1, 7, 6};
    m.addFace(vA, uA, 4, 0);
    m.addFace(vB, uB, 4, 0);
    m.addFace(vC, uC, 4, 0);
    return m;
}

void testInspectMesh()
{
    muftest::beginSection("robustness: inspect mesh (non-manifold / degenerate / malformed)");

    const Mesh fan = makeNonManifoldFan();
    const MeshSanity fs = inspectMesh(fan);
    TEST_CHECK(fs.nonManifoldEdges == 1);
    TEST_CHECK(fs.nonManifoldUvEdges == 1);
    TEST_CHECK(!fs.hasInvalid());
    TEST_CHECK(fs.hasNonManifold());
    TEST_CHECK(fs.degenerateFaces == 0);

    // 同顶点索引三角形的三条边都不构成流形问题
    Mesh tri;
    tri.positions = {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{0, 1, 0}};
    tri.uvs = {Vec2{0, 0}, Vec2{1, 0}, Vec2{0, 1}};
    const std::uint32_t v[3] = {0, 1, 2};
    const std::uint32_t u[3] = {0, 1, 2};
    tri.addFace(v, u, 3, 0);
    const MeshSanity ts = inspectMesh(tri);
    TEST_CHECK(!ts.hasInvalid() && !ts.hasNonManifold() && ts.degenerateFaces == 0);

    // 损坏结构：角区间越界、零/二角面、uint32 溢出角数、越界 vertex/uv
    Mesh bad;
    bad.positions.resize(4);
    bad.uvs.resize(4);
    const std::uint32_t qv[4] = {0, 1, 2, 3};
    const std::uint32_t qu[4] = {0, 1, 2, 3};
    bad.addFace(qv, qu, 4, 0);
    bad.faces.push_back(Face{2, 2, 0});                    // 二角退化面
    bad.faces.push_back(Face{100, 4, 0});                  // firstCorner 越界
    bad.faces.push_back(Face{0, 0xffffffffu, 0});          // cornerCount 溢出
    bad.corners.push_back(Corner{999u, 0u});               // 角 4：vertex 越界
    bad.corners.push_back(Corner{0u, 999u});               // 角 5：uv 越界
    bad.corners.push_back(Corner{0u, 0u});                 // 角 6：合法
    bad.faces.push_back(Face{4, 3, 0});                    // 含两个越界角
    const MeshSanity bs = inspectMesh(bad);
    TEST_CHECK(bs.invalidFaces == 2);
    TEST_CHECK(bs.degenerateFaces == 1);
    TEST_CHECK(bs.invalidCorners == 2);
    TEST_CHECK(bs.hasInvalid());

    // 非有限坐标：位置 NaN / UV Inf
    Mesh nf;
    nf.positions = {Vec3{0, 0, 0}, Vec3{std::numeric_limits<float>::quiet_NaN(), 0, 0}, Vec3{0, 1, 0}};
    nf.uvs = {Vec2{0, 0}, Vec2{std::numeric_limits<float>::infinity(), 0}, Vec2{0, 1}};
    nf.addFace(v, u, 3, 0);
    const MeshSanity ns = inspectMesh(nf);
    TEST_CHECK(ns.nonFiniteCorners >= 1);
    TEST_CHECK(ns.hasInvalid());
    (void)ts;

    // 空网格
    Mesh empty;
    const MeshSanity es = inspectMesh(empty);
    TEST_CHECK(!es.hasInvalid() && !es.hasNonManifold() && es.degenerateFaces == 0);
}

void testNonManifoldOps()
{
    muftest::beginSection("robustness: non-manifold geometry ops");

    Mesh mesh = makeNonManifoldFan();
    UvTopology topo;
    topo.build(mesh);
    TEST_CHECK(topo.faceCount() == 3);
    TEST_CHECK(topo.vertexCount() == mesh.uvs.size());
    TEST_CHECK(topo.islandCount() == 1); // 三个面通过共享 UV 脊线边相连

    // 3D 拓扑：共享边 3 个面
    SeamSet seams;
    seams.build(mesh);
    TEST_CHECK(seams.built());
    const std::uint32_t spine3d = seams.findEdge(0, 1);
    TEST_CHECK(spine3d != kInvalidIndex);
    TEST_CHECK(seams.surface().edge(spine3d).faces.size() == 3);

    // 缝线标记：markFromUvBreaks 应保持安全；共享 UV 一致时不标 seam
    const std::size_t addedBreak = seams.markFromUvBreaks(mesh);
    TEST_CHECK(addedBreak == 0);
    const std::size_t addedSharp = seams.markSharpEdges(mesh, 60.0f);
    TEST_CHECK(addedSharp == 0); // 仅处理严格两面边，>2 面边跳过
    seams.syncAllFromUv(mesh);

    // 非流形 UV 边（3 面共享）：边环 / 边循环有界且不崩溃
    const std::uint32_t uvSpine = topo.findEdge(0, 1);
    TEST_CHECK(uvSpine != kInvalidIndex);
    TEST_CHECK(topo.edge(uvSpine).faces.size() == 3);
    TEST_CHECK(!topo.vertexEdges(0).empty());
    TEST_CHECK(!topo.vertexFaces(0).empty());
    const std::vector<std::uint32_t> loop = edgeLoop(topo, uvSpine);
    const std::vector<std::uint32_t> ring = edgeRing(topo, uvSpine);
    TEST_CHECK(loop.size() <= topo.edgeCount());
    TEST_CHECK(ring.size() <= topo.edgeCount());
    TEST_CHECK(edgeLoop(topo, 999999).empty());
    TEST_CHECK(edgeRing(topo, 999999).empty());

    // 选择 / 3D 覆盖层：各模式全选不崩溃，输出不含 NaN
    for (const SelMode mode : {SelMode::Vertex, SelMode::Edge, SelMode::Face, SelMode::Island}) {
        Selection sel;
        sel.mode = mode;
        resetSelection(mesh, topo, sel);
        selectAll(mesh, topo, sel);
        syncSelectionMasks(mesh, topo, sel);
        Overlay3DOptions opts;
        opts.showSelection = true;
        opts.showSeams = true;
        opts.faceFill = true;
        opts.faceFillStrength = 1.0f;
        const Overlay3DData data = buildOverlay3D(mesh, topo, mode, sel, opts);
        TEST_CHECK(allFiniteOverlay(data));
        if (mode == SelMode::Face || mode == SelMode::Island) {
            TEST_CHECK(!data.fillSegments.empty());
        }
    }

    // 展平（seams 路径）：非流形 3D 边不再把三张面并入同一 chart → 3 个独立 chart
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        s.setSeam(0, true); // 任意标记一条边界边，使 unwrap 走 seam 划分路径
        UnwrapOptions opts;
        opts.method = UnwrapMethod::LSCM;
        opts.packCharts = false;
        const UnwrapResult r = unwrapUv(m, t, &s, {}, opts);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.charts == 3);
        TEST_CHECK(r.processedFaces == 3);
        TEST_CHECK(allFiniteUvs(m));
    }

    // 展平（无 seam，按 UV 孤岛）：多面共享脊线；即使求解失败也必须安全返回
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        UnwrapOptions opts;
        opts.method = UnwrapMethod::LSCM;
        opts.packCharts = false;
        const UnwrapResult r = unwrapUv(m, t, nullptr, {}, opts);
        TEST_CHECK(allFiniteUvs(m));
        (void)r;
    }

    // 松弛（ARAP / SLIM）：安全返回
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        const UnwrapResult r = relaxUv(m, t, {}, UnwrapMethod::ARAP, 5);
        TEST_CHECK(allFiniteUvs(m));
        (void)r;
    }

    // Split：沿 3 面共享的 UV 脊线边切割，三张面全部在端点处分出独立 UV 顶点
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        SeamSet s;
        s.build(m);
        const std::uint32_t e = t.findEdge(0, 1);
        const SplitResult r = splitAlongUvEdges(m, t, {e}, &s);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.newUvVertices == 4); // uv0 / uv1 各分裂出 2 个新顶点
        TEST_CHECK(r.affectedFaces == 2); // 保留原 UV 索引的一组不改变，其余两组面角改写
        TEST_CHECK(t.faceCount() == 3);
    }

    // Weld：非流形网格上焊合全部 UV 顶点（含大容差），不崩溃且 UV 保持有限
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        std::vector<std::uint32_t> all(m.uvs.size());
        for (std::uint32_t i = 0; i < all.size(); ++i) all[i] = i;
        const WeldResult r0 = weldUvVertices(m, t, all, 0.0f, nullptr);
        TEST_CHECK(allFiniteUvs(m));
        TEST_CHECK(m.uvs.size() <= 8);
        (void)r0;
        Mesh m2 = makeNonManifoldFan();
        UvTopology t2;
        t2.build(m2);
        const WeldResult r1 = weldUvVertices(m2, t2, all, 0.75f, nullptr);
        TEST_CHECK(allFiniteUvs(m2));
        (void)r1;
    }

    // Stitch：取两条 UV 边界边尝试缝合，结果安全（同岛未对齐时直接拒绝）
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        std::vector<std::uint32_t> borders;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) {
            if (t.edge(e).faces.size() == 1) borders.push_back(e);
        }
        TEST_CHECK(borders.size() >= 2);
        if (borders.size() >= 2) {
            const StitchResult r = moveAndStitchUv(m, t, borders[0], borders[1], nullptr);
            TEST_CHECK(allFiniteUvs(m));
            (void)r;
        }
    }

    // Pack / 纹素密度 / 畸变 / 渲染缓冲：非流形几何体安全处理
    {
        Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        PackOptions po;
        po.resolution = 512;
        po.padding = 2;
        po.rotateCharts = false;
        const PackResult pr = packUvIslands(m, t, po);
        TEST_CHECK(allFiniteUvs(m));
        if (pr.ok) {
            for (const Vec2& uv : m.uvs) {
                TEST_CHECK(uv.u >= -1e-4f && uv.u <= 1.0001f);
                TEST_CHECK(uv.v >= -1e-4f && uv.v <= 1.0001f);
            }
        }
    }
    {
        const Mesh m = makeNonManifoldFan();
        const TexelDensityStats stats = measureTexelDensity(m, {}, 1024.0f);
        TEST_CHECK(std::isfinite(stats.density) && stats.faces == 3);
        Mesh copy = makeNonManifoldFan();
        UvTopology t;
        t.build(copy);
        const DensityScaleResult ds = uniformTexelDensity(copy, t, {}, 64.0, 1024.0f);
        TEST_CHECK(allFiniteUvs(copy));
        (void)ds;

        const DistortionField field = computeDistortion(m);
        TEST_CHECK(field.areaHeat.size() == m.uvs.size());
        for (const float h : field.areaHeat) TEST_CHECK(std::isfinite(h));
        for (const float h : field.angleHeat) TEST_CHECK(std::isfinite(h));

        const RenderBuffers rb = buildRenderBuffers(m);
        TEST_CHECK(rb.fillIndices.size() % 3 == 0);
        TEST_CHECK(rb.edgeIndices.size() % 2 == 0);
        TEST_CHECK(rb.seamIndices.size() % 2 == 0);
    }

    // 子对象映射：全选顶点 / 边不崩溃
    {
        const Mesh m = makeNonManifoldFan();
        UvTopology t;
        t.build(m);
        Selection sel;
        sel.mode = SelMode::Vertex;
        resetSelection(m, t, sel);
        selectAll(m, t, sel);
        const SubObjectSelection sub = uvSelectionToSubObject(m, t, SelMode::Vertex, sel);
        TEST_CHECK(sub.level == 1);
        TEST_CHECK(sub.verts.size() == m.positions.size());
        const SubSelection back = subObjectToUvSelection(m, t, sub);
        TEST_CHECK(back.valid);
    }
}

void testMalformedMeshOps()
{
    muftest::beginSection("robustness: malformed mesh ops");

    // 1 个合法四边形 + 多个损坏面（越界角区间 / 溢出角数 / 越界 vertex 与 uv）
    Mesh m;
    m.positions = {Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}};
    m.uvs = {Vec2{0, 0}, Vec2{1, 0}, Vec2{1, 1}, Vec2{0, 1}};
    const std::uint32_t v[4] = {0, 1, 2, 3};
    const std::uint32_t u[4] = {0, 1, 2, 3};
    m.addFace(v, u, 4, 0);
    m.faces.push_back(Face{2, 2, 0});           // 退化面
    m.faces.push_back(Face{9999, 4, 0});        // 角区间越界
    m.faces.push_back(Face{0, 0xffffffffu, 0}); // 角数溢出
    m.corners.push_back(Corner{777u, 0u});      // 角 4：vertex 越界
    m.corners.push_back(Corner{0u, 777u});      // 角 5：uv 越界
    m.corners.push_back(Corner{1u, 1u});        // 角 6：合法
    m.faces.push_back(Face{4, 3, 0});           // 含越界角的 3 角面

    const MeshSanity sanity = inspectMesh(m);
    TEST_CHECK(sanity.hasInvalid());

    // 拓扑构建
    UvTopology topo;
    topo.build(m);
    TEST_CHECK(topo.built());
    TEST_CHECK(topo.faceCount() == m.faces.size());
    TEST_CHECK(topo.faceDegree(0) == 4);
    TEST_CHECK(topo.faceDegree(1) == 0);
    TEST_CHECK(topo.faceDegree(2) == 0);
    TEST_CHECK(topo.faceDegree(3) == 0);
    for (std::uint32_t f = 0; f < m.faces.size(); ++f) {
        const std::uint32_t deg = topo.faceDegree(f);
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t e = topo.faceEdge(f, k);
            TEST_CHECK(e == kInvalidIndex || e < topo.edgeCount());
        }
    }
    TEST_CHECK(topo.faceEdge(2, 0) == kInvalidIndex);
    TEST_CHECK(topo.vertexEdges(0xffffffffu).empty());
    TEST_CHECK(topo.vertexFaces(0xffffffffu).empty());

    // SeamSet：拓扑与标记
    SeamSet seams;
    seams.build(m);
    TEST_CHECK(seams.built());
    seams.markFromUvBreaks(m);
    seams.markSharpEdges(m, 30.0f);
    seams.syncAllFromUv(m);
    TEST_CHECK(seams.seamEdges().size() <= seams.surface().edgeCount());

    // 覆盖层：各模式全选
    for (const SelMode mode : {SelMode::Vertex, SelMode::Edge, SelMode::Face, SelMode::Island}) {
        Selection sel;
        sel.mode = mode;
        resetSelection(m, topo, sel);
        selectAll(m, topo, sel);
        Overlay3DData d = buildOverlay3D(m, topo, mode, sel, Overlay3DOptions{});
        TEST_CHECK(allFiniteOverlay(d));
        // 额外覆盖：直接传入超长 / 错位的 selection 掩码
        Selection weird = sel;
        weird.verts.resize(1000, 1);
        weird.edges.resize(1000, 1);
        weird.faces.resize(1000, 1);
        d = buildOverlay3D(m, topo, mode, weird, Overlay3DOptions{});
        TEST_CHECK(allFiniteOverlay(d));
    }

    // UV 操作：split / weld / stitch
    {
        Mesh c = m;
        UvTopology t;
        t.build(c);
        std::vector<std::uint32_t> edges;
        for (std::uint32_t e = 0; e < t.edgeCount(); ++e) edges.push_back(e);
        const SplitResult sr = splitAlongUvEdges(c, t, edges, nullptr);
        TEST_CHECK(c.corners.size() == c.corners.size()); // 不崩溃；无实质断言
        (void)sr;

        Mesh c2 = m;
        UvTopology t2;
        t2.build(c2);
        std::vector<std::uint32_t> uvs = {0, 1, 2, 3, 99u, 0xffffffffu};
        const WeldResult wr = weldUvVertices(c2, t2, uvs, 0.25f, nullptr);
        TEST_CHECK(wr.removedVertices <= 4);
        TEST_CHECK(allFiniteUvs(c2));

        Mesh c3 = m;
        UvTopology t3;
        t3.build(c3);
        const StitchResult st = moveAndStitchUv(c3, t3, 0, 1, nullptr);
        (void)st;
        const StitchResult st2 = moveAndStitchUv(c3, t3, 0xffffffu, 0xfffffff0u, nullptr);
        TEST_CHECK(!st2.ok);
    }

    // 展开 / 松弛
    {
        Mesh c = m;
        UvTopology t;
        t.build(c);
        UnwrapOptions opts;
        opts.method = UnwrapMethod::LSCM;
        opts.packCharts = false;
        const UnwrapResult ur = unwrapUv(c, t, nullptr, {}, opts);
        TEST_CHECK(allFiniteUvs(c));
        (void)ur;

        Mesh c2 = m;
        UvTopology t2;
        t2.build(c2);
        const UnwrapResult rr = relaxUv(c2, t2, {}, UnwrapMethod::SLIM, 3);
        TEST_CHECK(allFiniteUvs(c2));
        (void)rr;
    }

    // Pack：只把合法四边形交给 xatlas
    {
        Mesh c = m;
        UvTopology t;
        t.build(c);
        PackOptions po;
        po.resolution = 256;
        po.padding = 2;
        PackResult pr = packUvIslands(c, t, po);
        TEST_CHECK(allFiniteUvs(c));
        if (pr.ok) {
            TEST_CHECK(pr.triangles == 2);
        }
    }

    // 纹素密度 / 畸变 / 渲染缓冲 / 子对象映射
    {
        const TexelDensityStats stats = measureTexelDensity(m, {}, 1024.0f);
        TEST_CHECK(std::isfinite(stats.density));
        TEST_CHECK(std::isfinite(stats.uvArea) && std::isfinite(stats.surfaceArea));
        TEST_CHECK(faceUvArea(m, 0) > 0.0);
        TEST_CHECK(faceUvArea(m, 2) == 0.0);
        TEST_CHECK(faceSurfaceArea(m, 3) == 0.0);
        TEST_CHECK(faceSurfaceArea(m, 9999) == 0.0);

        const DistortionField field = computeDistortion(m);
        TEST_CHECK(field.areaHeat.size() == m.uvs.size());
        for (const float h : field.areaHeat) TEST_CHECK(std::isfinite(h));

        const RenderBuffers rb = buildRenderBuffers(m);
        TEST_CHECK(rb.fillIndices.size() % 3 == 0);

        Selection sel;
        sel.mode = SelMode::Vertex;
        resetSelection(m, topo, sel);
        selectAll(m, topo, sel);
        const SubObjectSelection sub = uvSelectionToSubObject(m, topo, SelMode::Vertex, sel);
        TEST_CHECK(sub.verts.size() == m.positions.size());
        const SubSelection back = subObjectToUvSelection(m, topo, sub);
        TEST_CHECK(back.valid);

        // 极端索引查询（角索引越界的面）：安全返回失败而非越界读取
        std::uint32_t uvA = kInvalidIndex;
        std::uint32_t uvB = kInvalidIndex;
        TEST_CHECK(!faceEdgeUvPair(m, 2, 0, 1, uvA, uvB));
        TEST_CHECK(!faceEdgeUvPair(m, 9999, 0, 1, uvA, uvB));
        TEST_CHECK(faceEdgeUvPair(m, 0, 0, 1, uvA, uvB));
    }
}

void testNonFiniteOps()
{
    muftest::beginSection("robustness: non-finite coordinates");

    Mesh m;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    m.positions = {Vec3{0, 0, 0}, Vec3{nan, 0, 0}, Vec3{0, 1, 0}, Vec3{1, 0, inf}};
    m.uvs = {Vec2{0, 0}, Vec2{inf, 0}, Vec2{0, 1}, Vec2{1, nan}};
    const std::uint32_t v0[3] = {0, 1, 2};
    const std::uint32_t u0[3] = {0, 1, 2};
    const std::uint32_t v1[3] = {0, 3, 2};
    const std::uint32_t u1[3] = {0, 3, 2};
    m.addFace(v0, u0, 3, 0);
    m.addFace(v1, u1, 3, 0);

    const MeshSanity sanity = inspectMesh(m);
    TEST_CHECK(sanity.nonFiniteCorners > 0);
    TEST_CHECK(sanity.hasInvalid());

    UvTopology topo;
    topo.build(m);
    Selection sel;
    sel.mode = SelMode::Face;
    resetSelection(m, topo, sel);
    selectAll(m, topo, sel);
    Overlay3DOptions opts;
    opts.showSeams = true;
    opts.showSelection = true;
    opts.faceFill = true;
    const Overlay3DData data = buildOverlay3D(m, topo, SelMode::Face, sel, opts);
    TEST_CHECK(allFiniteOverlay(data));

    // 折线链：含 NaN / Inf 的线段必须跳过，不产生 llround 量化异常
    const std::vector<std::pair<Vec3, Vec3>> segs = {
        {Vec3{nan, 0, 0}, Vec3{1, 0, 0}},
        {Vec3{0, 0, 0}, Vec3{inf, 0, 0}},
        {Vec3{0, 0, 0}, Vec3{1, 0, 0}},
        {Vec3{1, 0, 0}, Vec3{1, 1, 0}},
    };
    const std::vector<std::vector<Vec3>> chains = chainOverlaySegments(segs, 8, 64);
    TEST_CHECK(!chains.empty());
    for (const auto& chain : chains) {
        for (const Vec3& p : chain) TEST_CHECK(finiteVec3(p));
    }

    // Pack：所有三角形含非有限坐标 → 拒绝并返回错误，不崩溃
    {
        Mesh c = m;
        UvTopology t;
        t.build(c);
        PackOptions po;
        po.resolution = 256;
        po.padding = 2;
        const PackResult pr = packUvIslands(c, t, po);
        TEST_CHECK(!pr.ok);
        TEST_CHECK(!pr.error.empty());
        TEST_CHECK(c.uvs.size() == m.uvs.size()); // 失败不改变网格
    }

    // 展开：含 NaN 的 chart 被跳过，不写坏 UV
    {
        Mesh c = m;
        UvTopology t;
        t.build(c);
        UnwrapOptions wo;
        wo.method = UnwrapMethod::LSCM;
        wo.packCharts = false;
        const UnwrapResult ur = unwrapUv(c, t, nullptr, {}, wo);
        if (ur.ok) {
            TEST_CHECK(allFiniteUvs(c));
        } else {
            TEST_CHECK(c.uvs.size() == m.uvs.size()); // 失败回退：输入保持原样
        }
    }

    // 纹素密度 / 畸变 / 渲染缓冲 / 覆盖层链
    {
        const TexelDensityStats stats = measureTexelDensity(m, {}, 1024.0f);
        TEST_CHECK(std::isfinite(stats.density));
        const DistortionField field = computeDistortion(m);
        for (const float h : field.areaHeat) TEST_CHECK(std::isfinite(h));
        for (const float h : field.angleHeat) TEST_CHECK(std::isfinite(h));
        const RenderBuffers rb = buildRenderBuffers(m);
        TEST_CHECK(rb.fillIndices.size() % 3 == 0);
        // 对含 NaN 的网格直接 weld / split 不崩溃
        Mesh c = m;
        UvTopology t;
        t.build(c);
        std::vector<std::uint32_t> all(c.uvs.size());
        for (std::uint32_t i = 0; i < all.size(); ++i) all[i] = i;
        weldUvVertices(c, t, all, 0.1f, nullptr);
        splitAlongUvEdges(c, t, {}, nullptr);
        TEST_CHECK(c.uvs.size() <= 4);
    }
}

} // namespace

int runRobustnessTests()
{
    testInspectMesh();
    testNonManifoldOps();
    testMalformedMeshOps();
    testNonFiniteOps();
    return 0;
}
