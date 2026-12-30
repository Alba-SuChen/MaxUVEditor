#include "test_common.h"

#include "muv/ProceduralMesh.h"
#include "muv/Seams.h"
#include "muv/SubObjectMap.h"
#include "muv/UvOps.h"

namespace {

// 带一条接缝的四边形平面：2 个并排四边形，中间边在 UV 上被拆成两条边（接缝）。
muv::Mesh makeSeamQuadStrip()
{
    muv::Mesh m;
    // 3D 顶点：0..5（上排 0,1,2；下排 3,4,5）
    for (int i = 0; i < 6; ++i) {
        m.positions.push_back(muv::Vec3{static_cast<float>(i % 3), static_cast<float>(i / 3), 0.0f});
    }
    // 4 列 UV：左面用 UV 0,1,4,5；右面用 UV 2,3,6,7（不共享中间列 → 接缝）
    for (int i = 0; i < 4; ++i) m.uvs.push_back(muv::Vec2{static_cast<float>(i) * 0.25f, 0.0f});
    for (int i = 0; i < 4; ++i) m.uvs.push_back(muv::Vec2{static_cast<float>(i) * 0.25f, 1.0f});
    const std::uint32_t lv[4] = {0, 3, 4, 1};
    const std::uint32_t lu[4] = {0, 4, 5, 1};
    m.addFace(lv, lu, 4, 0);
    const std::uint32_t rv[4] = {1, 4, 5, 2};
    const std::uint32_t ru[4] = {2, 6, 7, 3};
    m.addFace(rv, ru, 4, 0);
    return m;
}

// 顶点模式：选左面左上角 UV → 3D 顶点 0；反向选 3D 顶点 0 → UV 0（仅该面角）。
void testVertexRoundTrip()
{
    muftest::beginSection("subobject map: vertex round trip");
    const muv::Mesh m = makeSeamQuadStrip();
    muv::UvTopology topo;
    topo.build(m);

    muv::Selection sel;
    muv::resetSelection(m, topo, sel);
    sel.mode = muv::SelMode::Vertex;
    sel.verts[0] = 1; // 左面 uv 0 → 3D 顶点 0
    sel.verts[6] = 1; // 右面 uv 6 → 3D 顶点 4（接缝处属于 3D 顶点 4）
    muv::syncSelectionMasks(m, topo, sel);

    const muv::SubObjectSelection sub = muv::uvSelectionToSubObject(m, topo, sel.mode, sel);
    TEST_CHECK(sub.level == 1);
    TEST_CHECK(sub.verts.size() == 6);
    TEST_CHECK(sub.verts[0] == 1);
    TEST_CHECK(sub.verts[4] == 1);
    TEST_CHECK(sub.verts[1] == 0 && sub.verts[2] == 0 && sub.verts[3] == 0 && sub.verts[5] == 0);

    const muv::SubSelection back = muv::subObjectToUvSelection(m, topo, sub);
    TEST_CHECK(back.valid);
    TEST_CHECK(back.mode == muv::SelMode::Vertex);
    TEST_CHECK(back.selection.verts[0] == 1);
    TEST_CHECK(back.selection.verts[6] == 1);
    // 3D 顶点 0 只关联 UV 0；3D 顶点 4 关联 UV 5/6（左面右下、右面左下）
    TEST_CHECK(back.selection.verts[5] == 1);
    TEST_CHECK(back.selection.count() == 3);
}

// 边模式：3D 顶点对 (1,4) 在接缝处对应两条 UV 边（左面右竖边 + 右面左竖边）。
void testEdgeSeamPair()
{
    muftest::beginSection("subobject map: seam edge pair");
    const muv::Mesh m = makeSeamQuadStrip();
    muv::UvTopology topo;
    topo.build(m);

    muv::SubObjectSelection sub;
    sub.level = 2;
    sub.edgePairs.push_back({1, 4}); // 3D 接缝竖边

    const muv::SubSelection uv = muv::subObjectToUvSelection(m, topo, sub);
    TEST_CHECK(uv.valid);
    TEST_CHECK(uv.mode == muv::SelMode::Edge);
    TEST_CHECK(uv.selection.count() == 2);
    // 两条边都应连接 (uv1,uv5) 与 (uv2,uv6)
    const std::uint32_t e1 = topo.findEdge(1, 5);
    const std::uint32_t e2 = topo.findEdge(2, 6);
    TEST_CHECK(e1 != muv::kInvalidIndex);
    TEST_CHECK(e2 != muv::kInvalidIndex);
    TEST_CHECK(uv.selection.edges[e1] == 1);
    TEST_CHECK(uv.selection.edges[e2] == 1);
    // 端点掩码由同步派生：4 个 UV 顶点
    TEST_CHECK(uv.selection.count() == 2);
    TEST_CHECK(uv.selection.verts[1] == 1 && uv.selection.verts[5] == 1);
    TEST_CHECK(uv.selection.verts[2] == 1 && uv.selection.verts[6] == 1);

    // 反向：选中两条 UV 边 → 去重后仍只有 1 个 3D 边端点对 (1,4)
    const muv::SubObjectSelection back = muv::uvSelectionToSubObject(m, topo, uv.mode, uv.selection);
    TEST_CHECK(back.level == 2);
    TEST_CHECK(back.edgePairs.size() == 1);
    TEST_CHECK(back.edgePairs[0].first == 1 && back.edgePairs[0].second == 4);
}

// 面模式与 Island 模式：面索引直接映射，Island 以面掩码映射。
void testFaceAndIsland()
{
    muftest::beginSection("subobject map: face & island");
    const muv::Mesh m = makeSeamQuadStrip();
    muv::UvTopology topo;
    topo.build(m);

    muv::SubObjectSelection sub;
    sub.level = 3;
    sub.faces = {1, 1};

    const muv::SubSelection uv = muv::subObjectToUvSelection(m, topo, sub);
    TEST_CHECK(uv.valid && uv.mode == muv::SelMode::Face);
    TEST_CHECK(uv.selection.faces[0] == 1 && uv.selection.faces[1] == 1);
    TEST_CHECK(uv.selection.count() == 2);
    // 两面所有顶点都应被派生选中：UV 0..7 全选
    TEST_CHECK(uv.selection.verts[0] == 1 && uv.selection.verts[7] == 1);

    // 3D 面 1 → UV 面 1，反推回 3D
    sub.faces = {0, 1};
    const muv::SubObjectSelection back = muv::uvSelectionToSubObject(m, topo, uv.mode, uv.selection);
    TEST_CHECK(back.level == 3);
    TEST_CHECK(back.faces[0] == 1 && back.faces[1] == 1);

    // Island 模式按面映射
    muv::Selection islandSel;
    muv::resetSelection(m, topo, islandSel);
    islandSel.mode = muv::SelMode::Island;
    islandSel.faces[1] = 1;
    muv::syncSelectionMasks(m, topo, islandSel);
    const muv::SubObjectSelection isub = muv::uvSelectionToSubObject(m, topo, muv::SelMode::Island, islandSel);
    TEST_CHECK(isub.level == 3);
    TEST_CHECK(isub.faces[0] == 0 && isub.faces[1] == 1);

    // 对象层级：valid=false，不改 UV 选区
    muv::SubObjectSelection objectLevel;
    objectLevel.level = 0;
    const muv::SubSelection empty = muv::subObjectToUvSelection(m, topo, objectLevel);
    TEST_CHECK(!empty.valid);
}

// 立方体 6 孤岛（每面独立 UV）：选一面 → 3D 面与 UV 面 1:1；全选 → 全部映射。
void testCubeIslands()
{
    muftest::beginSection("subobject map: cube islands");
    muv::Mesh m = muv::procedural::makeCube();
    muv::UvTopology topo;
    topo.build(m);
    TEST_CHECK(topo.islandCount() == 6);

    muv::Selection sel;
    muv::resetSelection(m, topo, sel);
    sel.mode = muv::SelMode::Face;
    sel.faces[2] = 1;
    muv::syncSelectionMasks(m, topo, sel);

    const muv::SubObjectSelection sub = muv::uvSelectionToSubObject(m, topo, sel.mode, sel);
    TEST_CHECK(sub.level == 3);
    TEST_CHECK(sub.faces[2] == 1);
    std::size_t faceSum = 0;
    for (std::uint8_t v : sub.faces) faceSum += v;
    TEST_CHECK(faceSum == 1);

    // 3D 顶点：立方体面 2 的四个角顶点全部映射
    muv::Selection vsel;
    muv::resetSelection(m, topo, vsel);
    vsel.mode = muv::SelMode::Vertex;
    const muv::Face& f2 = m.faces[2];
    for (std::uint32_t k = 0; k < f2.cornerCount; ++k) {
        vsel.verts[m.corners[f2.firstCorner + k].uv] = 1;
    }
    muv::syncSelectionMasks(m, topo, vsel);
    const muv::SubObjectSelection vsub = muv::uvSelectionToSubObject(m, topo, vsel.mode, vsel);
    TEST_CHECK(vsub.level == 1);
    for (std::uint32_t k = 0; k < f2.cornerCount; ++k) {
        TEST_CHECK(vsub.verts[m.corners[f2.firstCorner + k].vertex] == 1);
    }
}

// 网格平面 8x8：整行边 Loop 映射回 3D 后覆盖整行 3D 顶点对，可反向还原。
void testGridRoundTrip()
{
    muftest::beginSection("subobject map: grid loop round trip");
    muv::Mesh m = muv::procedural::makeGrid(8, 8);
    muv::UvTopology topo;
    topo.build(m);

    // 找一条内部水平边（line y=0.5 上）
    std::uint32_t seed = muv::kInvalidIndex;
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        const muv::UvEdge& ed = topo.edge(e);
        const muv::Vec2 a = m.uvs[ed.a];
        const muv::Vec2 b = m.uvs[ed.b];
        if (std::abs(a.v - b.v) < 1e-5f && std::abs(a.v - 0.5f) < 1e-4f) {
            seed = e;
            break;
        }
    }
    TEST_CHECK(seed != muv::kInvalidIndex);
    if (seed == muv::kInvalidIndex) return;

    const std::vector<std::uint32_t> loop = muv::edgeLoop(topo, seed);
    TEST_CHECK(loop.size() == 8);

    muv::Selection sel;
    muv::resetSelection(m, topo, sel);
    sel.mode = muv::SelMode::Edge;
    for (std::uint32_t e : loop) sel.edges[e] = 1;
    muv::syncSelectionMasks(m, topo, sel);

    const muv::SubObjectSelection sub = muv::uvSelectionToSubObject(m, topo, sel.mode, sel);
    TEST_CHECK(sub.level == 2);
    TEST_CHECK(sub.edgePairs.size() == 8);
    for (const auto& p : sub.edgePairs) {
        TEST_CHECK(m.positions[p.first].y == m.positions[p.second].y);
    }
    // 8 列 → 3D 顶点对 8 个，全部水平；反向映射应还原 8 条 UV 边
    const muv::SubSelection back = muv::subObjectToUvSelection(m, topo, sub);
    TEST_CHECK(back.valid && back.mode == muv::SelMode::Edge);
    TEST_CHECK(back.selection.count() == 8);
    for (std::uint32_t e : loop) {
        TEST_CHECK(back.selection.edges[e] == 1);
    }
}

// 3D 边级别切开（Editable Poly 四边形网格）：3D 边映射为内部 UV 边 → 切开分离孤岛 + 标记 seam；重复切开不产生新边。
void testSubObjectCutEdgeMode()
{
    muftest::beginSection("subobject map: cut from 3D edge selection");
    muv::Mesh m = muv::procedural::makeGrid(2, 2); // 3x3 顶点（0..8），4 个四边形，1 个 UV 孤岛
    muv::UvTopology topo;
    topo.build(m);
    muv::SeamSet seams;
    seams.build(m);
    TEST_CHECK(topo.islandCount() == 1);
    TEST_CHECK(seams.seamCount() == 0);

    // 选中间竖线两条 3D 边（含逆序与重复，检验归一化与去重）：(1,4) 与 (7,4)
    muv::SubObjectSelection sub;
    sub.level = 2;
    sub.edgePairs = {{4, 1}, {1, 4}, {7, 4}};

    bool matchedAny = false;
    const std::vector<std::uint32_t> cuts = muv::collectSubObjectCutUvEdges(m, topo, sub, &matchedAny);
    TEST_CHECK(matchedAny);
    TEST_CHECK(cuts.size() == 2);

    const muv::SplitResult res = muv::splitAlongUvEdges(m, topo, cuts, &seams);
    TEST_CHECK(res.ok);
    TEST_CHECK(res.splitEdges == 2);
    TEST_CHECK(res.newUvVertices == 3);
    TEST_CHECK(topo.islandCount() == 2);
    TEST_CHECK(seams.seamCount() == 2);

    // 已切开的边再次映射：matchedAny=true，但内部可切边为空（均已为 UV 边界）
    bool matchedAfter = false;
    const std::vector<std::uint32_t> cutsAfter = muv::collectSubObjectCutUvEdges(m, topo, sub, &matchedAfter);
    TEST_CHECK(matchedAfter);
    TEST_CHECK(cutsAfter.empty());
}

// 3D 面级别切开（Editable Poly 四边形 + Editable Mesh 三角网格）：仅切选中面集外边界，不切内部共享边/对角线。
void testSubObjectCutFaceMode()
{
    muftest::beginSection("subobject map: cut from 3D face selection (poly & tri)");
    // 1) 四边形网格（Editable Poly）：选左侧 2 个相邻面（face 0 与 face 2），共享内部水平边不切，仅切 2 条竖直外边界边
    {
        muv::Mesh m = muv::procedural::makeGrid(2, 2);
        muv::UvTopology topo;
        topo.build(m);
        muv::SeamSet seams;
        seams.build(m);

        muv::SubObjectSelection sub;
        sub.level = 3;
        sub.faces.assign(m.faces.size(), 0);
        sub.faces[0] = 1;
        sub.faces[2] = 1;

        bool matchedAny = false;
        const std::vector<std::uint32_t> cuts = muv::collectSubObjectCutUvEdges(m, topo, sub, &matchedAny);
        TEST_CHECK(matchedAny);
        TEST_CHECK(cuts.size() == 2);

        const muv::SplitResult res = muv::splitAlongUvEdges(m, topo, cuts, &seams);
        TEST_CHECK(res.ok);
        TEST_CHECK(topo.islandCount() == 2);
        TEST_CHECK(seams.seamCount() == 2);
    }

    // 2) 三角网格（Editable Mesh）：2x2 网格拆成 8 个三角形，选中组成左下四边形的 2 个三角形，
    //    内部对角线不被切开，仅沿外边界 2 条内部边分离出独立 UV 壳。
    {
        muv::Mesh quad = muv::procedural::makeGrid(2, 2);
        muv::Mesh tri;
        tri.positions = quad.positions;
        tri.uvs = quad.uvs;
        for (const muv::Face& f : quad.faces) {
            const muv::Corner& c0 = quad.corners[f.firstCorner + 0];
            const muv::Corner& c1 = quad.corners[f.firstCorner + 1];
            const muv::Corner& c2 = quad.corners[f.firstCorner + 2];
            const muv::Corner& c3 = quad.corners[f.firstCorner + 3];
            const std::uint32_t v0[3] = {c0.vertex, c1.vertex, c2.vertex};
            const std::uint32_t u0[3] = {c0.uv, c1.uv, c2.uv};
            tri.addFace(v0, u0, 3, 0);
            const std::uint32_t v1[3] = {c0.vertex, c2.vertex, c3.vertex};
            const std::uint32_t u1[3] = {c0.uv, c2.uv, c3.uv};
            tri.addFace(v1, u1, 3, 0);
        }
        muv::UvTopology topo;
        topo.build(tri);
        muv::SeamSet seams;
        seams.build(tri);
        TEST_CHECK(topo.islandCount() == 1);

        muv::SubObjectSelection sub;
        sub.level = 3;
        sub.faces.assign(tri.faces.size(), 0);
        sub.faces[0] = 1;
        sub.faces[1] = 1; // 同属左下四边形的两个三角形

        bool matchedAny = false;
        const std::vector<std::uint32_t> cuts = muv::collectSubObjectCutUvEdges(tri, topo, sub, &matchedAny);
        TEST_CHECK(matchedAny);
        TEST_CHECK(cuts.size() == 2); // 仅右侧与上侧 2 条外边界，不含对角线

        const muv::SplitResult res = muv::splitAlongUvEdges(tri, topo, cuts, &seams);
        TEST_CHECK(res.ok);
        TEST_CHECK(topo.islandCount() == 2);
        TEST_CHECK(seams.seamCount() == 2);
    }

    // 3) 已独立的 UV 壳（立方体单面）+ 对象/顶点层级边界校验
    {
        muv::Mesh cube = muv::procedural::makeCube();
        muv::UvTopology topo;
        topo.build(cube);

        muv::SubObjectSelection faceSub;
        faceSub.level = 3;
        faceSub.faces.assign(cube.faces.size(), 0);
        faceSub.faces[0] = 1;
        bool matchedFace = false;
        TEST_CHECK(muv::collectSubObjectCutUvEdges(cube, topo, faceSub, &matchedFace).empty());
        TEST_CHECK(matchedFace);

        muv::SubObjectSelection objSub;
        objSub.level = 0;
        bool matchedObj = true;
        TEST_CHECK(muv::collectSubObjectCutUvEdges(cube, topo, objSub, &matchedObj).empty());
        TEST_CHECK(!matchedObj);

        muv::SubObjectSelection vertSub;
        vertSub.level = 1;
        vertSub.verts.assign(cube.positions.size(), 1);
        bool matchedVert = true;
        TEST_CHECK(muv::collectSubObjectCutUvEdges(cube, topo, vertSub, &matchedVert).empty());
        TEST_CHECK(!matchedVert);
    }
}

} // namespace

int runSubObjectMapTests()
{
    testVertexRoundTrip();
    testEdgeSeamPair();
    testFaceAndIsland();
    testCubeIslands();
    testGridRoundTrip();
    testSubObjectCutEdgeMode();
    testSubObjectCutFaceMode();
    return 0;
}
