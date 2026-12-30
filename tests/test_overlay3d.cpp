// 3D 视口覆盖层数据单元测试：UV 选区 → 3D 线段 / 标记，UV 切线提取，开关与上限。
#include "test_common.h"

#include <cmath>
#include <cstdint>
#include <vector>

#include "muv/MultiMesh.h"
#include "muv/Overlay3D.h"
#include "muv/ProceduralMesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

using namespace muv;

namespace {

// 带一条接缝的四边形平面：2 个并排四边形，中间 3D 边 (1,4) 在 UV 上被拆成两条边。
Mesh makeSeamQuadStrip()
{
    Mesh m;
    for (int i = 0; i < 6; ++i) {
        m.positions.push_back(Vec3{static_cast<float>(i % 3), static_cast<float>(i / 3), 0.0f});
    }
    for (int i = 0; i < 4; ++i) m.uvs.push_back(Vec2{static_cast<float>(i) * 0.25f, 0.0f});
    for (int i = 0; i < 4; ++i) m.uvs.push_back(Vec2{static_cast<float>(i) * 0.25f, 1.0f});
    const std::uint32_t lv[4] = {0, 3, 4, 1};
    const std::uint32_t lu[4] = {0, 4, 5, 1};
    m.addFace(lv, lu, 4, 0);
    const std::uint32_t rv[4] = {1, 4, 5, 2};
    const std::uint32_t ru[4] = {2, 6, 7, 3};
    m.addFace(rv, ru, 4, 0);
    return m;
}

void testSeams()
{
    muftest::beginSection("overlay3d: seams");
    const Mesh m = makeSeamQuadStrip();
    UvTopology topo;
    topo.build(m);

    Selection sel;
    resetSelection(m, topo, sel);

    Overlay3DOptions opts;
    opts.showSelection = false;
    const Overlay3DData data = buildOverlay3D(m, topo, sel.mode, sel, opts);
    // 2 个四边形共 7 条 3D 边（6 条外边界 + 1 条接缝），全部是 UV 边界边。
    TEST_CHECK(data.seamSegments.size() == 7);
    TEST_CHECK(data.markers.empty() && data.segments.empty() && data.fillSegments.empty());

    // 关闭 3D 切线后不产生任何切线数据。
    opts.showSeams = false;
    const Overlay3DData none = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(none.seamSegments.empty());
    TEST_CHECK(none.empty());

    // 切线上限截断。
    opts.showSeams = true;
    opts.maxSeamSegments = 3;
    const Overlay3DData capped = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(capped.seamSegments.size() == 3);
}

void testVertexMarkers()
{
    muftest::beginSection("overlay3d: vertex markers");
    const Mesh m = makeSeamQuadStrip();
    UvTopology topo;
    topo.build(m);

    Selection sel;
    resetSelection(m, topo, sel);
    sel.mode = SelMode::Vertex;
    sel.verts[0] = 1; // 左面 uv 0 → 3D 顶点 0
    sel.verts[6] = 1; // 右面 uv 6 → 3D 顶点 4
    syncSelectionMasks(m, topo, sel);

    Overlay3DOptions opts;
    opts.showSeams = false;
    const Overlay3DData data = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(data.markers.size() == 2);
    TEST_CHECK(data.segments.empty());

    // 接缝处同一 3D 顶点的多份 UV 只画一个标记。
    sel.verts[5] = 1; // 左面 uv 5 同样属于 3D 顶点 4
    const Overlay3DData merged = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(merged.markers.size() == 2);
}

void testEdgeSegments()
{
    muftest::beginSection("overlay3d: edge segments");
    const Mesh m = makeSeamQuadStrip();
    UvTopology topo;
    topo.build(m);

    Selection sel;
    resetSelection(m, topo, sel);
    sel.mode = SelMode::Edge;
    // 选中接缝两侧的两条 UV 边（左面右竖边 + 右面左竖边，同一条 3D 边 (1,4)）。
    const std::uint32_t leftEdge = topo.findEdge(1, 5);
    const std::uint32_t rightEdge = topo.findEdge(2, 6);
    TEST_CHECK(leftEdge != kInvalidIndex && rightEdge != kInvalidIndex);
    sel.edges[leftEdge] = 1;
    sel.edges[rightEdge] = 1;
    syncSelectionMasks(m, topo, sel);

    Overlay3DOptions opts;
    opts.showSeams = false;
    const Overlay3DData data = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(data.segments.size() == 1); // 3D 边去重
    TEST_CHECK(data.fillSegments.empty());
}

void testFaceFill()
{
    muftest::beginSection("overlay3d: face fill");
    const Mesh m = makeSeamQuadStrip();
    UvTopology topo;
    topo.build(m);

    Selection sel;
    resetSelection(m, topo, sel);
    sel.mode = SelMode::Face;
    sel.faces[0] = 1;
    syncSelectionMasks(m, topo, sel);

    Overlay3DOptions opts;
    opts.showSeams = false;

    // 3D面亮 开启：4 条边界 + 剖面线（选中面 ≤30 → 3 档，四边形再补 3 条交叉线）。
    const Overlay3DData filled = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(filled.segments.size() == 4);
    TEST_CHECK(filled.fillSegments.size() == 6);

    // 3D面亮强度：0.5 时剖面线档数从 3 降为 2（四边形 2 条，不再追加交叉线）。
    opts.faceFillStrength = 0.5f;
    const Overlay3DData half = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(half.segments.size() == 4);
    TEST_CHECK(half.fillSegments.size() == 2);
    // 强度 0：不生成填充（视觉关闭）。
    opts.faceFillStrength = 0.0f;
    const Overlay3DData zero = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(zero.fillSegments.empty());
    opts.faceFillStrength = 1.0f;

    // 3D面亮 关闭：仅线框高亮。
    opts.faceFill = false;
    const Overlay3DData wire = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(wire.segments.size() == 4);
    TEST_CHECK(wire.fillSegments.empty());

    // 壳模式以面掩码为准。
    sel.mode = SelMode::Island;
    const Overlay3DData island = buildOverlay3D(m, topo, sel.mode, sel, opts);
    TEST_CHECK(island.segments.size() == 4);

    // 填充上限截断。
    opts.faceFill = true;
    opts.maxFillSegments = 2;
    const Overlay3DData capped = buildOverlay3D(m, topo, SelMode::Face, sel, opts);
    TEST_CHECK(capped.fillSegments.size() == 2);
}

void testClosedCubeSeams()
{
    muftest::beginSection("overlay3d: welded cube seams");
    const Mesh m = procedural::makeWeldedCube();
    UvTopology topo;
    topo.build(m);

    Selection sel;
    resetSelection(m, topo, sel);

    Overlay3DOptions opts;
    opts.showSelection = false;
    const Overlay3DData data = buildOverlay3D(m, topo, sel.mode, sel, opts);
    // 立方体 12 条 3D 边：十字展开后全部是 UV 边界（含接缝）。
    TEST_CHECK(data.seamSegments.size() == 12);

    // 闭合立方体（UV 连续）：没有 UV 边界边。
    const Mesh closed = procedural::makeClosedCube();
    UvTopology closedTopo;
    closedTopo.build(closed);
    Selection closedSel;
    resetSelection(closed, closedTopo, closedSel);
    const Overlay3DData closedData = buildOverlay3D(closed, closedTopo, closedSel.mode, closedSel, opts);
    TEST_CHECK(closedData.seamSegments.empty());
}

void testGuards()
{
    muftest::beginSection("overlay3d: guards");
    const Mesh empty;
    UvTopology topo;
    const Overlay3DData data = buildOverlay3D(empty, topo, SelMode::Face, Selection{});
    TEST_CHECK(data.empty());

    // 掩码尺寸不匹配时安全返回（不越界）。
    const Mesh m = makeSeamQuadStrip();
    UvTopology built;
    built.build(m);
    Selection bad;
    bad.mode = SelMode::Face; // 掩码为空
    const Overlay3DData guarded = buildOverlay3D(m, built, bad.mode, bad);
    TEST_CHECK(guarded.markers.empty() && guarded.segments.empty() && guarded.fillSegments.empty());
}

void testChainSegments()
{
    muftest::beginSection("overlay3d: chain segments");
    const Vec3 a{0, 0, 0}, b{1, 0, 0}, c{2, 0, 0}, d{2, 1, 0};
    const std::vector<std::pair<Vec3, Vec3>> open{
        {a, b}, {c, b}, {c, d}, {a, b} // 含重复与反向段
    };
    const auto chains = chainOverlaySegments(open);
    TEST_CHECK(chains.size() == 1);
    TEST_CHECK(chains[0].size() == 4);

    const std::vector<std::pair<Vec3, Vec3>> loop{{a, b}, {b, c}, {c, a}};
    const auto loops = chainOverlaySegments(loop);
    TEST_CHECK(loops.size() == 1);
    TEST_CHECK(loops[0].size() == 4);
    const Vec3& first = loops[0].front();
    const Vec3& last = loops[0].back();
    TEST_CHECK(std::fabs(first.x - last.x) < 1e-5f && std::fabs(first.y - last.y) < 1e-5f
               && std::fabs(first.z - last.z) < 1e-5f);

    // 上限守卫
    const auto limitedChains = chainOverlaySegments(open, 1, 3);
    TEST_CHECK(limitedChains.size() == 1 && limitedChains[0].size() <= 3);
    TEST_CHECK(chainOverlaySegments(open, 0, 100).empty());
    TEST_CHECK(chainOverlaySegments(open, 10, 1).empty());
}

void testFaceRangeSlice()
{
    muftest::beginSection("overlay3d: face range slice (merged parts)");
    // 两个对象拼成合并网格：A 为接缝四边形条（位于 x 0..2），B 为偏移到 x 10..11 的四边形。
    const Mesh a = makeSeamQuadStrip();
    Mesh b;
    b.positions = {Vec3{10.0f, 0.0f, 0.0f}, Vec3{11.0f, 0.0f, 0.0f}, Vec3{11.0f, 1.0f, 0.0f}, Vec3{10.0f, 1.0f, 0.0f}};
    b.uvs = {Vec2{0.0f, 0.0f}, Vec2{1.0f, 0.0f}, Vec2{1.0f, 1.0f}, Vec2{0.0f, 1.0f}};
    const std::uint32_t bvi[4] = {0, 1, 2, 3};
    const std::uint32_t bui[4] = {0, 1, 2, 3};
    b.addFace(bvi, bui, 4, 0);
    const std::vector<const Mesh*> inputs = {&a, &b};
    MergedMesh merged;
    TEST_CHECK(mergeMeshes(inputs, merged));
    TEST_CHECK(merged.parts.size() == 2);
    const MeshPart& mpA = merged.parts[0];
    const MeshPart& mpB = merged.parts[1];
    UvTopology topo;
    topo.build(merged.mesh);
    const std::size_t aBegin = mpA.faceStart;
    const std::size_t aEnd = mpA.faceStart + mpA.faceCount;
    const std::size_t bBegin = mpB.faceStart;
    const std::size_t bEnd = mpB.faceStart + mpB.faceCount;

    // 边模式：各选一条边（A 的接缝边 + B 的一条边）。
    Selection sel;
    resetSelection(merged.mesh, topo, sel);
    sel.mode = SelMode::Edge;
    const std::uint32_t eA = topo.findEdge(1, 5); // A 左面右竖边（3D 顶点 1 - 4）
    const std::uint32_t eB = topo.findEdge(mpB.uvStart + 0, mpB.uvStart + 1);
    TEST_CHECK(eA != kInvalidIndex && eB != kInvalidIndex);
    sel.edges[eA] = 1;
    sel.edges[eB] = 1;
    syncSelectionMasks(merged.mesh, topo, sel);

    Overlay3DOptions opts;
    opts.showSeams = false;
    const Overlay3DData fullEdges = buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts);
    TEST_CHECK(fullEdges.segments.size() == 2);
    const Overlay3DData sliceA =
        buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, aBegin, aEnd);
    const Overlay3DData sliceB =
        buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, bBegin, bEnd);
    TEST_CHECK(sliceA.segments.size() == 1 && sliceB.segments.size() == 1);
    if (sliceA.segments.size() == 1 && sliceB.segments.size() == 1) {
        TEST_CHECK(sliceA.segments[0].first.x <= 2.0f && sliceA.segments[0].second.x <= 2.0f);
        TEST_CHECK(sliceB.segments[0].first.x >= 10.0f && sliceB.segments[0].second.x >= 10.0f);
    }

    // 面模式 + 切线：只选 B 的面，A 分片不应有选中高亮；两分片切线条数之和 == 全量切线条数。
    resetSelection(merged.mesh, topo, sel);
    sel.mode = SelMode::Face;
    sel.faces[bBegin] = 1;
    syncSelectionMasks(merged.mesh, topo, sel);
    opts.showSeams = true;
    const Overlay3DData full = buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts);
    const Overlay3DData partA = buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, aBegin, aEnd);
    const Overlay3DData partB = buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, bBegin, bEnd);
    TEST_CHECK(partA.segments.empty() && partA.fillSegments.empty());
    TEST_CHECK(partB.segments.size() == 4 && partB.fillSegments.size() == 6);
    TEST_CHECK(!partA.seamSegments.empty() && !partB.seamSegments.empty());
    TEST_CHECK(full.seamSegments.size() == partA.seamSegments.size() + partB.seamSegments.size());
    for (const auto& seg : partB.fillSegments) {
        TEST_CHECK(seg.first.x >= 10.0f && seg.second.x >= 10.0f);
    }

    // 空 / 越界 / 反向区间安全返回空数据。
    const Overlay3DData beyond =
        buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, merged.mesh.faces.size() + 5, merged.mesh.faces.size() + 10);
    TEST_CHECK(beyond.empty());
    const Overlay3DData reversed = buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, 2, 1);
    TEST_CHECK(reversed.empty());
    // 切片区间只覆盖 B 时，结果与 B 分片完全一致（独立于前面已切出的其它区间）。
    const Overlay3DData again =
        buildOverlay3D(merged.mesh, topo, sel.mode, sel, opts, bBegin, bEnd);
    TEST_CHECK(again.segments.size() == partB.segments.size()
               && again.fillSegments.size() == partB.fillSegments.size()
               && again.seamSegments.size() == partB.seamSegments.size());
}

} // namespace

int runOverlay3DTests()
{
    testSeams();
    testVertexMarkers();
    testEdgeSegments();
    testFaceFill();
    testClosedCubeSeams();
    testGuards();
    testChainSegments();
    testFaceRangeSlice();
    return 0;
}
