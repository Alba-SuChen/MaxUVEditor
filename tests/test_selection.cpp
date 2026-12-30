// Phase 4 单元测试：UV 拓扑 / Loop 与 Ring / 选区转换 / 均匀网格拾取 / 框选 / 吸附。
#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "muv/Picking.h"
#include "muv/ProceduralMesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "TransformBoxPolicy.h"
#include "ViewportDragPolicy.h"

using namespace muv;

namespace {

std::uint32_t gridUvIndex(int cells, int i, int j)
{
    return static_cast<std::uint32_t>(j * (cells + 1) + i);
}

bool containsIndex(const std::vector<std::uint32_t>& list, std::uint32_t v)
{
    return std::find(list.begin(), list.end(), v) != list.end();
}

std::vector<std::uint32_t> sortedCopy(std::vector<std::uint32_t> v)
{
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    return v;
}

} // namespace

static void testTopologyGrid()
{
    muftest::beginSection("topology: grid 4x4");
    const Mesh mesh = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(mesh);
    TEST_CHECK(topo.built());
    TEST_CHECK(topo.vertexCount() == 25);
    TEST_CHECK(topo.faceCount() == 16);
    TEST_CHECK(topo.edgeCount() == 40); // 水平 5 行×4 + 竖直 5 列×4
    TEST_CHECK(topo.islandCount() == 1);

    // 面 0 = 左下角格 [0,0.25]²，四条边互不相同且首尾角点对应
    const std::uint32_t e0 = topo.faceEdge(0, 0);
    const std::uint32_t e1 = topo.faceEdge(0, 1);
    const std::uint32_t e2 = topo.faceEdge(0, 2);
    const std::uint32_t e3 = topo.faceEdge(0, 3);
    TEST_CHECK(e0 != kInvalidIndex && e1 != kInvalidIndex && e2 != kInvalidIndex && e3 != kInvalidIndex);
    TEST_CHECK(e0 != e1 && e1 != e2 && e2 != e3 && e0 != e3);
    TEST_CHECK(topo.faceEdge(0, 4) == kInvalidIndex);
    TEST_CHECK(topo.faceEdge(99, 0) == kInvalidIndex);
    TEST_CHECK(topo.faceDegree(0) == 4);

    // 边 (0,1) 与 (1,6) 共享上边；findEdge 顺序无关
    const std::uint32_t uv00 = gridUvIndex(4, 0, 0);
    const std::uint32_t uv10 = gridUvIndex(4, 1, 0);
    const std::uint32_t uv01 = gridUvIndex(4, 0, 1);
    const std::uint32_t uv11 = gridUvIndex(4, 1, 1);
    const std::uint32_t bottom = topo.findEdge(uv00, uv10);
    TEST_CHECK(bottom != kInvalidIndex && topo.findEdge(uv10, uv00) == bottom);
    TEST_CHECK(topo.findEdge(uv00, uv11) == kInvalidIndex); // 对角线不是边
    TEST_CHECK(topo.findEdge(uv00, uv00) == kInvalidIndex);
    TEST_CHECK(topo.edge(bottom).a == uv00 && topo.edge(bottom).b == uv10);
    TEST_CHECK(topo.edge(bottom).faces.size() == 1); // 边界边
    TEST_CHECK(topo.edge(bottom).boundary());

    // 内部顶点 (1,1) 周围：4 个面、4 条边；角点 (0,0)：1 面、2 边
    TEST_CHECK(topo.vertexFaces(uv11).size() == 4);
    TEST_CHECK(topo.vertexEdges(uv11).size() == 4);
    TEST_CHECK(topo.vertexFaces(uv00).size() == 1);
    TEST_CHECK(topo.vertexEdges(uv00).size() == 2);
    TEST_CHECK(topo.vertexFaces(0).size() == 1);
    // 邻接表升序去重
    TEST_CHECK(topo.vertexFaces(uv11) == sortedCopy(topo.vertexFaces(uv11)));
    TEST_CHECK(topo.vertexEdges(uv11) == sortedCopy(topo.vertexEdges(uv11)));

    // 内部边被两个面共享
    const std::uint32_t inner = topo.findEdge(uv11, gridUvIndex(4, 2, 1));
    TEST_CHECK(inner != kInvalidIndex && topo.edge(inner).faces.size() == 2 && !topo.edge(inner).boundary());

    // 全网格一个孤岛
    for (std::uint32_t f = 0; f < topo.faceCount(); ++f) {
        TEST_CHECK(topo.faceIsland(f) == 0);
    }
    TEST_CHECK(topo.vertexIsland(uv11) == 0);
    TEST_CHECK(topo.islandFaces(5).size() == 16);
    TEST_CHECK(topo.islandFaces(99).empty());
}

static void testTopologySeamsAndIslands()
{
    muftest::beginSection("topology: cube / sphere seams");
    const Mesh cube = procedural::makeCube();
    UvTopology ct;
    ct.build(cube);
    TEST_CHECK(ct.faceCount() == 6);
    TEST_CHECK(ct.vertexCount() == 24); // 每个面独立 UV
    TEST_CHECK(ct.edgeCount() == 24);
    TEST_CHECK(ct.islandCount() == 6);  // 十字展开的 6 个面互不连通
    TEST_CHECK(edgeLoop(ct, 0).size() == 1); // UV 不连通：Loop 不跨接缝
    TEST_CHECK(edgeRing(ct, 0).size() == 2); // 同一四边形内的对边（种子边 + 对边）

    const Mesh sphere = procedural::makeUVSphere(12, 6);
    UvTopology st;
    st.build(sphere);
    TEST_CHECK(st.faceCount() == static_cast<std::uint32_t>(12 * 6));
    TEST_CHECK(st.islandCount() == static_cast<std::uint32_t>(12 * 6));
    TEST_CHECK(st.edgeCount() == static_cast<std::uint32_t>(12 * 6 * 4));

    // 空网格 / 退化边
    Mesh empty;
    UvTopology et;
    et.build(empty);
    TEST_CHECK(et.built() && et.faceCount() == 0 && et.edgeCount() == 0 && et.islandCount() == 0);
    TEST_CHECK(edgeLoop(et, 0).empty() && edgeRing(et, 0).empty());
}

static void testLoopAndRing()
{
    muftest::beginSection("topology: edge loop / ring (grid 4x4)");
    const Mesh mesh = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(mesh);

    // 内部水平边 (0.25,0.5)-(0.5,0.5)
    const std::uint32_t a = gridUvIndex(4, 1, 2);
    const std::uint32_t b = gridUvIndex(4, 2, 2);
    const std::uint32_t seed = topo.findEdge(a, b);
    TEST_CHECK(seed != kInvalidIndex);
    TEST_CHECK(topo.edge(seed).faces.size() == 2);

    // Loop：该行 4 条水平边（u 方向 4 段，v = 0.5）
    const std::vector<std::uint32_t> loop = edgeLoop(topo, seed);
    TEST_CHECK(loop.size() == 4);
    TEST_CHECK(loop.front() == seed);
    TEST_CHECK(sortedCopy(loop).size() == 4);
    for (const std::uint32_t e : loop) {
        const UvEdge& edge = topo.edge(e);
        TEST_CHECK_NEAR(mesh.uvs[edge.a].v, 0.5, 1e-6);
        TEST_CHECK_NEAR(mesh.uvs[edge.b].v, 0.5, 1e-6);
        TEST_CHECK_NEAR(std::fabs(mesh.uvs[edge.b].u - mesh.uvs[edge.a].u), 0.25, 1e-6);
    }

    // Ring：该列 v = 0,0.25,0.5,0.75,1 上堆叠的 5 条水平边
    const std::vector<std::uint32_t> ring = edgeRing(topo, seed);
    TEST_CHECK(ring.size() == 5);
    TEST_CHECK(ring.front() == seed);
    TEST_CHECK(sortedCopy(ring).size() == 5);
    for (const std::uint32_t e : ring) {
        const UvEdge& edge = topo.edge(e);
        TEST_CHECK_NEAR(mesh.uvs[edge.a].v, mesh.uvs[edge.b].v, 1e-6);
        TEST_CHECK_NEAR(mesh.uvs[edge.a].u, 0.25, 1e-6);
        TEST_CHECK_NEAR(mesh.uvs[edge.b].u, 0.5, 1e-6);
    }

    // 对称：内部竖直边 (0.5,0.25)-(0.5,0.5)：Loop = 该列 4 条竖边；Ring = 该行 5 条竖边
    const std::uint32_t vseed = topo.findEdge(gridUvIndex(4, 2, 1), gridUvIndex(4, 2, 2));
    TEST_CHECK(vseed != kInvalidIndex);
    const std::vector<std::uint32_t> vLoop = edgeLoop(topo, vseed);
    const std::vector<std::uint32_t> vRing = edgeRing(topo, vseed);
    TEST_CHECK(vLoop.size() == 4);
    TEST_CHECK(vRing.size() == 5);
    for (const std::uint32_t e : vLoop) {
        TEST_CHECK_NEAR(mesh.uvs[topo.edge(e).a].u, 0.5, 1e-6);
    }
    for (const std::uint32_t e : vRing) {
        TEST_CHECK_NEAR(mesh.uvs[topo.edge(e).a].v, 0.25, 1e-6);
    }

    // 边界种子：端边与中段边均应沿底行双向延伸选中全部 4 条水平边，且在角点停靠不拐弯；Ring 只有种子那一侧方向
    const std::uint32_t boundarySeed = topo.findEdge(gridUvIndex(4, 0, 0), gridUvIndex(4, 1, 0));
    TEST_CHECK(edgeLoop(topo, boundarySeed).size() == 4);
    const std::uint32_t boundaryMid = topo.findEdge(gridUvIndex(4, 1, 0), gridUvIndex(4, 2, 0));
    const std::vector<std::uint32_t> bMidLoop = edgeLoop(topo, boundaryMid);
    TEST_CHECK(bMidLoop.size() == 4);
    TEST_CHECK(sortedCopy(bMidLoop).size() == 4);
    for (const std::uint32_t e : bMidLoop) {
        TEST_CHECK_NEAR(mesh.uvs[topo.edge(e).a].v, 0.0, 1e-6);
        TEST_CHECK_NEAR(mesh.uvs[topo.edge(e).b].v, 0.0, 1e-6);
    }
    TEST_CHECK(edgeRing(topo, boundarySeed).size() == 5);
    TEST_CHECK(edgeLoop(topo, 9999).empty() && edgeRing(topo, 9999).empty());

    // 更大网格：16×16 内部水平边 Loop=16，Ring=17
    const Mesh big = procedural::makeGrid(16, 16);
    UvTopology bt;
    bt.build(big);
    const std::uint32_t bseed = bt.findEdge(gridUvIndex(16, 5, 8), gridUvIndex(16, 6, 8));
    TEST_CHECK(bseed != kInvalidIndex);
    TEST_CHECK(edgeLoop(bt, bseed).size() == 16);
    TEST_CHECK(edgeRing(bt, bseed).size() == 17);
}

static void testEdgeLoopStopsAndClosed()
{
    muftest::beginSection("topology: edgeLoop seam / triangle / ngon / pole / closed");

    auto addQuad = [](Mesh& m, std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d) {
        Face f;
        f.firstCorner = static_cast<std::uint32_t>(m.corners.size());
        f.cornerCount = 4;
        m.corners.push_back(Corner{a, a});
        m.corners.push_back(Corner{b, b});
        m.corners.push_back(Corner{c, c});
        m.corners.push_back(Corner{d, d});
        m.faces.push_back(f);
    };
    auto addTri = [](Mesh& m, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
        Face f;
        f.firstCorner = static_cast<std::uint32_t>(m.corners.size());
        f.cornerCount = 3;
        m.corners.push_back(Corner{a, a});
        m.corners.push_back(Corner{b, b});
        m.corners.push_back(Corner{c, c});
        m.faces.push_back(f);
    };

    // 1. UV 接缝断开停靠：4×2 网格在列 2 处断开为左右两座 2×2 UV 孤岛
    {
        Mesh m;
        auto pushGridIsland = [&](float uOffset) {
            const std::uint32_t base = static_cast<std::uint32_t>(m.uvs.size());
            for (int j = 0; j <= 2; ++j) {
                for (int i = 0; i <= 2; ++i) {
                    const float u = uOffset + static_cast<float>(i) * 0.25f;
                    const float v = static_cast<float>(j) * 0.25f;
                    m.positions.push_back(Vec3{u, v, 0.0f});
                    m.uvs.push_back(Vec2{u, v});
                }
            }
            for (int j = 0; j < 2; ++j) {
                for (int i = 0; i < 2; ++i) {
                    const std::uint32_t v00 = base + static_cast<std::uint32_t>(j * 3 + i);
                    const std::uint32_t v10 = v00 + 1;
                    const std::uint32_t v11 = v00 + 4;
                    const std::uint32_t v01 = v00 + 3;
                    addQuad(m, v00, v10, v11, v01);
                }
            }
            return base;
        };
        const std::uint32_t leftBase = pushGridIsland(0.0f);
        const std::uint32_t rightBase = pushGridIsland(0.5f);
        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 2);
        const std::uint32_t leftSeed = topo.findEdge(leftBase + 3, leftBase + 4);
        const std::uint32_t rightSeed = topo.findEdge(rightBase + 3, rightBase + 4);
        TEST_CHECK(leftSeed != kInvalidIndex && rightSeed != kInvalidIndex);
        const std::vector<std::uint32_t> leftLoop = edgeLoop(topo, leftSeed);
        TEST_CHECK(leftLoop.size() == 2);
        TEST_CHECK(!containsIndex(leftLoop, rightSeed));
    }

    // 2. 三角形停靠：4×2 网格中把第 (2,0) 格拆成两个三角形，中线水平循环边在接触三角形顶点处自然停靠
    {
        Mesh m;
        for (int j = 0; j <= 2; ++j) {
            for (int i = 0; i <= 4; ++i) {
                const float u = static_cast<float>(i) * 0.25f;
                const float v = static_cast<float>(j) * 0.5f;
                m.positions.push_back(Vec3{u, v, 0.0f});
                m.uvs.push_back(Vec2{u, v});
            }
        }
        auto idx = [](int i, int j) { return static_cast<std::uint32_t>(j * 5 + i); };
        for (int j = 0; j < 2; ++j) {
            for (int i = 0; i < 4; ++i) {
                const std::uint32_t v00 = idx(i, j);
                const std::uint32_t v10 = idx(i + 1, j);
                const std::uint32_t v11 = idx(i + 1, j + 1);
                const std::uint32_t v01 = idx(i, j + 1);
                if (i == 2 && j == 0) {
                    addTri(m, v00, v10, v11);
                    addTri(m, v00, v11, v01);
                } else {
                    addQuad(m, v00, v10, v11, v01);
                }
            }
        }
        UvTopology topo;
        topo.build(m);
        // 种子边 (0,1)-(1,1)：经 (1,1)（4 个四边形）走到 (1,1)-(2,1)，在 (2,1) 遇三角形停靠 → 共 2 条边
        const std::uint32_t seed = topo.findEdge(idx(0, 1), idx(1, 1));
        TEST_CHECK(seed != kInvalidIndex);
        const std::vector<std::uint32_t> loop = edgeLoop(topo, seed);
        TEST_CHECK(loop.size() == 2);
        TEST_CHECK(containsIndex(loop, topo.findEdge(idx(1, 1), idx(2, 1))));
        TEST_CHECK(!containsIndex(loop, topo.findEdge(idx(2, 1), idx(3, 1))));
    }

    // 3. 极点停靠（5-pole 与 3-pole）：N 个四边形围着中心极点 0 排列，从外圈向极点延伸应在极点处停止
    for (const int valence : {3, 5}) {
        Mesh m;
        // 顶点 0：中心极点；1..valence：内圈辐射点；valence+1..2*valence：外角点
        m.positions.push_back(Vec3{0.0f, 0.0f, 0.0f});
        m.uvs.push_back(Vec2{0.5f, 0.5f});
        for (int k = 0; k < valence; ++k) {
            const float a = static_cast<float>(k) * 6.2831853f / static_cast<float>(valence);
            m.positions.push_back(Vec3{std::cos(a), std::sin(a), 0.0f});
            m.uvs.push_back(Vec2{0.5f + 0.25f * std::cos(a), 0.5f + 0.25f * std::sin(a)});
        }
        for (int k = 0; k < valence; ++k) {
            const float a = (static_cast<float>(k) + 0.5f) * 6.2831853f / static_cast<float>(valence);
            m.positions.push_back(Vec3{1.5f * std::cos(a), 1.5f * std::sin(a), 0.0f});
            m.uvs.push_back(Vec2{0.5f + 0.4f * std::cos(a), 0.5f + 0.4f * std::sin(a)});
        }
        for (int k = 0; k < valence; ++k) {
            const std::uint32_t r0 = static_cast<std::uint32_t>(1 + k);
            const std::uint32_t c0 = static_cast<std::uint32_t>(1 + valence + k);
            const std::uint32_t r1 = static_cast<std::uint32_t>(1 + (k + 1) % valence);
            addQuad(m, 0, r0, c0, r1);
        }
        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.vertexEdges(0).size() == static_cast<std::size_t>(valence));
        const std::uint32_t spoke = topo.findEdge(0, 1);
        TEST_CHECK(spoke != kInvalidIndex);
        // 辐条一端是 valence!=4 的极点 0，另一端是边界顶点 1 → 仅返回自身 1 条边，绝不转弯穿透极点
        const std::vector<std::uint32_t> loop = edgeLoop(topo, spoke);
        TEST_CHECK(loop.size() == 1 && loop[0] == spoke);
    }

    // 4. 闭合环防死循环：8 列 × 2 行首尾焊接的四边形圆柱带（内部环 8 边 + 开放边界环 8 边）
    {
        constexpr int cols = 8;
        constexpr int rows = 2;
        Mesh m;
        for (int j = 0; j <= rows; ++j) {
            for (int i = 0; i < cols; ++i) {
                const float a = static_cast<float>(i) * 6.2831853f / static_cast<float>(cols);
                const float r = 0.2f + 0.15f * static_cast<float>(j);
                m.positions.push_back(Vec3{r * std::cos(a), r * std::sin(a), 0.0f});
                m.uvs.push_back(Vec2{0.5f + r * std::cos(a), 0.5f + r * std::sin(a)});
            }
        }
        auto idx = [cols](int i, int j) { return static_cast<std::uint32_t>(j * cols + (i % cols)); };
        for (int j = 0; j < rows; ++j) {
            for (int i = 0; i < cols; ++i) {
                addQuad(m, idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
            }
        }
        UvTopology topo;
        topo.build(m);

        // 中间内部闭合环：8 条边，无重复、无死循环
        const std::uint32_t innerSeed = topo.findEdge(idx(0, 1), idx(1, 1));
        TEST_CHECK(innerSeed != kInvalidIndex);
        const std::vector<std::uint32_t> innerLoop = edgeLoop(topo, innerSeed);
        TEST_CHECK(innerLoop.size() == static_cast<std::size_t>(cols));
        TEST_CHECK(sortedCopy(innerLoop).size() == static_cast<std::size_t>(cols));

        // 顶部边界闭合环：每个顶点 3 边 2 四边形 → 沿同侧开放边界绕一圈选中 8 条边，无死循环
        const std::uint32_t outerSeed = topo.findEdge(idx(0, rows), idx(1, rows));
        TEST_CHECK(outerSeed != kInvalidIndex);
        const std::vector<std::uint32_t> outerLoop = edgeLoop(topo, outerSeed);
        TEST_CHECK(outerLoop.size() == static_cast<std::size_t>(cols));
        TEST_CHECK(sortedCopy(outerLoop).size() == static_cast<std::size_t>(cols));
    }
}

static void testSelectionBasics()
{
    muftest::beginSection("selection: masks / convert / all / invert");
    const Mesh mesh = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(mesh);

    Selection sel;
    sel.mode = SelMode::Vertex;
    resetSelection(mesh, topo, sel);
    TEST_CHECK(sel.empty() && sel.count() == 0);
    TEST_CHECK(sel.verts.size() == 25 && sel.edges.size() == 40 && sel.faces.size() == 16);
    TEST_CHECK(selectedUvVertices(mesh, topo, sel).empty());

    // 面 5（cell(1,1)）的四个角：6,7,12,11
    const std::uint32_t f5[4] = {6, 7, 12, 11};
    for (const std::uint32_t uv : f5) {
        sel.verts[uv] = 1;
    }
    syncSelectionMasks(mesh, topo, sel);
    TEST_CHECK(sel.count() == 4);
    TEST_CHECK(sel.faces[5] == 1);
    for (std::uint32_t f = 0; f < 16; ++f) {
        if (f != 5) TEST_CHECK(sel.faces[f] == 0);
    }
    TEST_CHECK(sel.edges[topo.findEdge(6, 7)] == 1);
    TEST_CHECK(sel.edges[topo.findEdge(7, 12)] == 1);
    TEST_CHECK(sel.edges[topo.findEdge(12, 11)] == 1);
    TEST_CHECK(sel.edges[topo.findEdge(11, 6)] == 1);
    TEST_CHECK(topo.findEdge(6, 12) == kInvalidIndex);

    // 顶点选区 → 边：四条方边；→ 面：仅面 5；→ 顶点：回到 4 个角
    convertSelection(mesh, topo, sel, SelMode::Edge);
    TEST_CHECK(sel.mode == SelMode::Edge && sel.count() == 4);
    TEST_CHECK(sel.verts[6] == 1 && sel.verts[12] == 1);
    convertSelection(mesh, topo, sel, SelMode::Face);
    TEST_CHECK(sel.mode == SelMode::Face && sel.count() == 1 && sel.faces[5] == 1);
    TEST_CHECK((selectedUvVertices(mesh, topo, sel) == std::vector<std::uint32_t>{6, 7, 11, 12}));
    convertSelection(mesh, topo, sel, SelMode::Vertex);
    TEST_CHECK(sel.count() == 4);
    TEST_CHECK(sel.faces[5] == 1);

    // 边 → 面：面 0 的四条边全部选中 → 仅面 0
    Selection es;
    es.mode = SelMode::Edge;
    resetSelection(mesh, topo, es);
    for (std::uint32_t k = 0; k < 4; ++k) {
        es.edges[topo.faceEdge(0, k)] = 1;
    }
    syncSelectionMasks(mesh, topo, es);
    TEST_CHECK(es.count() == 4);
    TEST_CHECK(es.faces[0] == 1 && es.faces[1] == 0 && es.faces[4] == 0);
    convertSelection(mesh, topo, es, SelMode::Face);
    TEST_CHECK(es.count() == 1 && es.faces[0] == 1);
    convertSelection(mesh, topo, es, SelMode::Edge);
    TEST_CHECK(es.count() == 4);

    // 仅选一条边：面掩码为空（不误选相邻面），顶点掩码为两端点
    Selection one;
    one.mode = SelMode::Edge;
    resetSelection(mesh, topo, one);
    one.edges[topo.findEdge(6, 7)] = 1;
    syncSelectionMasks(mesh, topo, one);
    TEST_CHECK(one.count() == 1);
    TEST_CHECK(one.verts[6] == 1 && one.verts[7] == 1 && one.verts[12] == 0);
    for (std::uint32_t f = 0; f < 16; ++f) TEST_CHECK(one.faces[f] == 0);

    // 面 → 边：面 5 → 4 条边
    Selection fs;
    fs.mode = SelMode::Face;
    resetSelection(mesh, topo, fs);
    fs.faces[5] = 1;
    syncSelectionMasks(mesh, topo, fs);
    TEST_CHECK(fs.count() == 1 && fs.edges[topo.findEdge(11, 12)] == 1);
    convertSelection(mesh, topo, fs, SelMode::Edge);
    TEST_CHECK(fs.count() == 4);
    TEST_CHECK(fs.faces[5] == 1);

    // 全选 / 反选 / 清空
    Selection all;
    all.mode = SelMode::Vertex;
    selectAll(mesh, topo, all);
    TEST_CHECK(all.count() == 25 && all.edges[0] == 1 && all.faces[0] == 1);
    all.mode = SelMode::Edge;
    selectAll(mesh, topo, all);
    TEST_CHECK(all.count() == 40 && all.verts[0] == 1 && all.faces[15] == 1);
    all.mode = SelMode::Face;
    selectAll(mesh, topo, all);
    TEST_CHECK(all.count() == 16);
    invertSelection(mesh, topo, all);
    TEST_CHECK(all.empty() && all.verts[0] == 0 && all.edges[0] == 0);
    invertSelection(mesh, topo, all);
    TEST_CHECK(all.count() == 16);

    // 孤岛模式：活动掩码是面；单面孤岛换算为 4 个顶点
    Selection isl;
    isl.mode = SelMode::Island;
    resetSelection(mesh, topo, isl);
    isl.faces[5] = 1;
    syncSelectionMasks(mesh, topo, isl);
    TEST_CHECK(isl.count() == 1 && isl.verts[6] == 1 && isl.verts[7] == 1);
    convertSelection(mesh, topo, isl, SelMode::Vertex);
    TEST_CHECK(isl.count() == 4);

    // 尺寸失配时自动重置而不是越界
    Selection stale;
    stale.mode = SelMode::Face;
    stale.faces.assign(3, 1);
    syncSelectionMasks(mesh, topo, stale);
    TEST_CHECK(stale.faces.size() == 16 && stale.count() == 0);
    convertSelection(mesh, topo, stale, SelMode::Edge);
    TEST_CHECK(stale.edges.size() == 40 && stale.empty());
    TEST_CHECK(selectedUvVertices(mesh, topo, stale).empty());
}

static void testPicking()
{
    muftest::beginSection("picking: vertex / edge / face on grid 4x4");
    const Mesh mesh = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(mesh);
    PickIndex pick;
    pick.build(mesh, topo);
    TEST_CHECK(pick.built());
    TEST_CHECK(pick.resolution() >= 4 && pick.resolution() <= 256);

    // 最近顶点 (0.25,0.25) = 索引 6
    PickHit v = pick.pickVertex(mesh, Vec2{0.26f, 0.24f}, 0.03f);
    TEST_CHECK(v.hit && v.index == 6);
    TEST_CHECK_NEAR(v.distance, std::sqrt(0.01f * 0.01f + 0.01f * 0.01f), 1e-5);
    TEST_CHECK(!pick.pickVertex(mesh, Vec2{0.26f, 0.24f}, 0.01f).hit);
    TEST_CHECK(pick.pickVertex(mesh, Vec2{0.51f, 0.5f}, 0.02f).index == 12);
    TEST_CHECK(!pick.pickVertex(mesh, Vec2{2.0f, 2.0f}, 0.1f).hit);
    TEST_CHECK(pick.pickVertex(mesh, Vec2{-5.0f, -5.0f}, 0.1f).hit == false);

    // 最近边：水平边 (0.25,0.25)-(0.5,0.25)（uv 6-7）
    PickHit e = pick.pickEdge(mesh, topo, Vec2{0.36f, 0.27f}, 0.03f);
    const std::uint32_t expectEdge = topo.findEdge(6, 7);
    TEST_CHECK(e.hit && e.index == expectEdge);
    TEST_CHECK_NEAR(e.distance, 0.02f, 1e-5);
    TEST_CHECK(!pick.pickEdge(mesh, topo, Vec2{0.36f, 0.27f}, 0.015f).hit);
    // 端点外延：仍按线段最近距离
    TEST_CHECK(pick.pickEdge(mesh, topo, Vec2{0.4f, 0.23f}, 0.03f).index == expectEdge);
    // 竖直边 (0.25,0.25)-(0.25,0.5)（uv 6-11）
    TEST_CHECK(pick.pickEdge(mesh, topo, Vec2{0.26f, 0.4f}, 0.03f).index == topo.findEdge(6, 11));

    // 面拾取（含边界与外部）
    PickHit f = pick.pickFace(mesh, Vec2{0.37f, 0.37f});
    TEST_CHECK(f.hit && f.index == 5);
    TEST_CHECK(pick.pickFace(mesh, Vec2{0.24f, 0.1f}).index == 0);
    TEST_CHECK(pick.pickFace(mesh, Vec2{0.26f, 0.1f}).index == 1);
    TEST_CHECK(pick.pickFace(mesh, Vec2{0.25f, 0.1f}).index == 0); // 边界归属最小面索引
    TEST_CHECK(!pick.pickFace(mesh, Vec2{-0.1f, 0.5f}).hit);
    TEST_CHECK(!pick.pickFace(mesh, Vec2{1.1f, 0.5f}).hit);

    // 部分框选 [0.2,0.55]²：顶点 4 个；边 12 条（4x4 网格上与该矩形相交的所有边）；
    // 面 9 个（与该矩形有重叠的 3x3 个格子面）
    const Rect2 rect{Vec2{0.2f, 0.2f}, Vec2{0.55f, 0.55f}};
    const std::vector<std::uint32_t> rv = pick.verticesInRect(mesh, rect);
    TEST_CHECK((rv == std::vector<std::uint32_t>{6, 7, 11, 12}));
    const std::vector<std::uint32_t> re = pick.edgesInRect(mesh, topo, rect);
    TEST_CHECK(re.size() == 12);
    TEST_CHECK((re == sortedCopy(pick.edgesInRect(mesh, topo, rect))));
    const std::vector<std::uint32_t> rf = pick.facesInRect(mesh, rect);
    TEST_CHECK(rf.size() == 9);
    TEST_CHECK(std::binary_search(rf.begin(), rf.end(), std::uint32_t{0}));
    TEST_CHECK(std::binary_search(rf.begin(), rf.end(), std::uint32_t{5}));
    TEST_CHECK(std::binary_search(rf.begin(), rf.end(), std::uint32_t{10}));
    // 框完全落在单个面内部且不含任何顶点/边 [0.27,0.29]² → 顶点 0、边 0、面 1（面 5）
    const Rect2 tiny{Vec2{0.27f, 0.27f}, Vec2{0.29f, 0.29f}};
    TEST_CHECK(pick.verticesInRect(mesh, tiny).empty());
    TEST_CHECK(pick.edgesInRect(mesh, topo, tiny).empty());
    const std::vector<std::uint32_t> tf = pick.facesInRect(mesh, tiny);
    TEST_CHECK((tf == std::vector<std::uint32_t>{5}));
    // 仅覆盖顶点 (0.5,0.5) 所在网格点附近的小框：4 条入射边、4 个相邻面
    const Rect2 corner{Vec2{0.49f, 0.49f}, Vec2{0.51f, 0.51f}};
    TEST_CHECK(pick.verticesInRect(mesh, corner).size() == 1);
    TEST_CHECK(pick.edgesInRect(mesh, topo, corner).size() == 4);
    TEST_CHECK(pick.facesInRect(mesh, corner).size() == 4);
    // 反向 / 退化矩形与全范围
    TEST_CHECK(pick.verticesInRect(mesh, Rect2{Vec2{0.55f, 0.55f}, Vec2{0.2f, 0.2f}}).empty());
    TEST_CHECK(pick.facesInRect(mesh, Rect2{Vec2{0.0f, 0.0f}, Vec2{1.0f, 1.0f}}).size() == 16);
    TEST_CHECK(pick.verticesInRect(mesh, Rect2{Vec2{0.0f, 0.0f}, Vec2{1.0f, 1.0f}}).size() == 25);
    TEST_CHECK(pick.edgesInRect(mesh, topo, Rect2{Vec2{0.0f, 0.0f}, Vec2{1.0f, 1.0f}}).size() == 40);
}

static void testPickingMatchesBruteForce()
{
    muftest::beginSection("picking: grid acceleration vs brute force (grid 8x8)");
    const Mesh mesh = procedural::makeGrid(8, 8);
    UvTopology topo;
    topo.build(mesh);
    PickIndex pick;
    pick.build(mesh, topo);

    std::uint32_t state = 0x1234567u;
    auto next01 = [&state]() {
        state = state * 1664525u + 1013904223u;
        return static_cast<float>((state >> 8) & 0xffffffu) / static_cast<float>(0x1000000u);
    };

    const float tol = 0.05f;
    int mismatches = 0;
    for (int iter = 0; iter < 200; ++iter) {
        const Vec2 p{next01() * 1.2f - 0.1f, next01() * 1.2f - 0.1f};

        // 顶点
        PickHit bv;
        float bestD = 1e30f;
        for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
            const float d = std::sqrt((mesh.uvs[i].u - p.u) * (mesh.uvs[i].u - p.u)
                                      + (mesh.uvs[i].v - p.v) * (mesh.uvs[i].v - p.v));
            if (d <= tol && (d < bestD - 1e-12f || (std::fabs(d - bestD) <= 1e-12f && i < bv.index))) {
                bestD = d;
                bv.hit = true;
                bv.index = i;
                bv.distance = d;
            }
        }
        const PickHit av = pick.pickVertex(mesh, p, tol);
        if (av.hit != bv.hit || (av.hit && (av.index != bv.index || std::fabs(av.distance - bv.distance) > 1e-4f))) {
            ++mismatches;
        }

        // 边
        PickHit be;
        bestD = 1e30f;
        for (std::uint32_t ei = 0; ei < topo.edgeCount(); ++ei) {
            const UvEdge& edge = topo.edge(ei);
            const float d = pointSegmentDistance(p, mesh.uvs[edge.a], mesh.uvs[edge.b]);
            if (d <= tol && (d < bestD - 1e-12f || (std::fabs(d - bestD) <= 1e-12f && ei < be.index))) {
                bestD = d;
                be.hit = true;
                be.index = ei;
                be.distance = d;
            }
        }
        const PickHit ae = pick.pickEdge(mesh, topo, p, tol);
        if (ae.hit != be.hit || (ae.hit && (ae.index != be.index || std::fabs(ae.distance - be.distance) > 1e-4f))) {
            ++mismatches;
        }

        // 面
        PickHit bf;
        for (std::uint32_t fi = 0; fi < mesh.faces.size(); ++fi) {
            if (pointInPolygonFan(mesh, fi, p)) {
                bf.hit = true;
                bf.index = fi;
                break;
            }
        }
        const PickHit af = pick.pickFace(mesh, p);
        if (af.hit != bf.hit || (af.hit && af.index != bf.index)) {
            ++mismatches;
        }
    }
    TEST_CHECK(mismatches == 0);

    // 空网格拾取安全
    Mesh empty;
    UvTopology et;
    et.build(empty);
    PickIndex ep;
    ep.build(empty, et);
    TEST_CHECK(ep.built() && ep.resolution() == 0);
    TEST_CHECK(!ep.pickVertex(empty, Vec2{0, 0}, 1.0f).hit);
    TEST_CHECK(!ep.pickFace(empty, Vec2{0, 0}).hit);
    TEST_CHECK(!ep.pickEdge(empty, et, Vec2{0, 0}, 1.0f).hit);
    TEST_CHECK(ep.verticesInRect(empty, Rect2{Vec2{0, 0}, Vec2{1, 1}}).empty());
}

static void testSnapping()
{
    muftest::beginSection("snapping");
    TEST_CHECK_NEAR(snapScalar(0.33f, 0.05f), 0.35f, 1e-6);
    TEST_CHECK_NEAR(snapScalar(-0.03f, 0.05f), -0.05f, 1e-6);
    TEST_CHECK_NEAR(snapScalar(0.3125f, 0.0f), 0.3125f, 1e-7);

    const Vec2 pivot{0.3125f, 0.3125f};
    const Vec2 d = snappedDelta(pivot, Vec2{0.10f, 0.0f}, 0.05f);
    TEST_CHECK_NEAR(d.u, 0.0875f, 1e-5);  // 目标 0.4125 → 0.40
    TEST_CHECK_NEAR(d.v, -0.0125f, 1e-5); // 目标 0.3125 → 0.30
    const Vec2 raw = snappedDelta(pivot, Vec2{0.1f, 0.2f}, 0.0f);
    TEST_CHECK_NEAR(raw.u, 0.1f, 1e-7);
    TEST_CHECK_NEAR(raw.v, 0.2f, 1e-7);

    // 已在网格上的枢轴：位移吸附到步长整数倍
    const Vec2 onGrid = snappedDelta(Vec2{0.5f, 0.5f}, Vec2{0.12f, -0.07f}, 0.05f);
    TEST_CHECK_NEAR(onGrid.u, 0.10f, 1e-5);
    TEST_CHECK_NEAR(onGrid.v, -0.05f, 1e-5);
}

static void testViewportDragPolicy()
{
    muftest::beginSection("viewport drag policy: vertex/edge face-interior marquee vs face/island direct");
    const Mesh mesh = procedural::makeGrid(2, 2); // 4 个 0.5x0.5 的面，UV 在 [0, 1]^2
    UvTopology topo;
    topo.build(mesh);
    PickIndex pick;
    pick.build(mesh, topo);
    const std::vector<std::uint8_t> noPin;
    const float tol = 0.03f;

    const Vec2 faceCenter{0.25f, 0.25f};     // 面 0 内部空白处
    const Vec2 otherFaceCenter{0.75f, 0.75f}; // 面 3 内部空白处
    const Vec2 outsidePos{1.5f, 1.5f};      // 图集外空白处
    const Vec2 v00Pos = mesh.uvs[0];        // (0, 0)
    const Vec2 v10Pos = mesh.uvs[1];        // (0.5, 0)
    const Vec2 v22Pos = mesh.uvs[8];        // (1.0, 1.0)
    const Vec2 bottomEdgeMid{0.25f, 0.0f};  // 面 0 底边 (0-1) 中点
    const Vec2 topEdgeMid{0.75f, 1.0f};     // 面 3 顶边 (7-8) 中点

    auto classify = [&](const Selection& sel, const Vec2& world, bool isSelect, bool rotScale, bool gizmoHit) {
        return classifyViewportDrag(mesh, topo, pick, sel, noPin, world, tol,
                                    true, false, isSelect, rotScale, gizmoHit);
    };

    // 1) 顶点模式：即使面 0 的 4 个顶点全选，从面内空白处起拖也必须框选；命中已选点/手柄才变换，命中未选点保留直拖。
    {
        Selection sel;
        resetSelection(mesh, topo, sel);
        sel.mode = SelMode::Vertex;
        sel.verts[0] = 1;
        sel.verts[1] = 1;
        sel.verts[3] = 1;
        sel.verts[4] = 1;
        syncSelectionMasks(mesh, topo, sel);

        TEST_CHECK(classify(sel, faceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, faceCenter, false, true, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, faceCenter, true, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, otherFaceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, v00Pos, false, false, false) == ViewportDragIntent::DirectTransform);
        TEST_CHECK(classify(sel, v10Pos, false, true, false) == ViewportDragIntent::DirectTransform);
        TEST_CHECK(classify(sel, v00Pos, true, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, v22Pos, false, false, false) == ViewportDragIntent::ImplicitTransform);
        TEST_CHECK(classify(sel, faceCenter, false, false, true) == ViewportDragIntent::DirectTransform);

        Selection emptySel;
        resetSelection(mesh, topo, emptySel);
        emptySel.mode = SelMode::Vertex;
        TEST_CHECK(classify(emptySel, faceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(emptySel, v00Pos, false, false, false) == ViewportDragIntent::ImplicitTransform);
    }

    // 2) 边模式：即使面 0 的 4 条边全选，从面内空白处起拖也必须框选；命中已选边/手柄才变换，命中未选边保留直拖。
    {
        Selection sel;
        resetSelection(mesh, topo, sel);
        sel.mode = SelMode::Edge;
        for (std::uint32_t k = 0; k < 4; ++k) {
            const std::uint32_t e = topo.faceEdge(0, k);
            TEST_CHECK(e != kInvalidIndex);
            sel.edges[e] = 1;
        }
        syncSelectionMasks(mesh, topo, sel);

        TEST_CHECK(classify(sel, faceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, faceCenter, false, true, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, faceCenter, true, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, otherFaceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, bottomEdgeMid, false, false, false) == ViewportDragIntent::DirectTransform);
        TEST_CHECK(classify(sel, bottomEdgeMid, false, true, false) == ViewportDragIntent::DirectTransform);
        TEST_CHECK(classify(sel, bottomEdgeMid, true, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(sel, topEdgeMid, false, false, false) == ViewportDragIntent::ImplicitTransform);
        TEST_CHECK(classify(sel, faceCenter, false, false, true) == ViewportDragIntent::DirectTransform);

        Selection emptySel;
        resetSelection(mesh, topo, emptySel);
        emptySel.mode = SelMode::Edge;
        TEST_CHECK(classify(emptySel, faceCenter, false, false, false) == ViewportDragIntent::Marquee);
        TEST_CHECK(classify(emptySel, bottomEdgeMid, false, false, false) == ViewportDragIntent::ImplicitTransform);
    }

    // 3) 面模式 & 孤岛模式：保持原交互不变（已选面/孤岛内起拖直接变换，未选面/孤岛内起拖悬停直拖，空白处框选）。
    for (const SelMode m : {SelMode::Face, SelMode::Island}) {
        Selection sel;
        resetSelection(mesh, topo, sel);
        sel.mode = m;
        sel.faces[0] = 1;
        syncSelectionMasks(mesh, topo, sel);

        TEST_CHECK(classify(sel, faceCenter, false, false, false) == ViewportDragIntent::DirectTransform);
        TEST_CHECK(classify(sel, otherFaceCenter, false, false, false) == ViewportDragIntent::ImplicitTransform);
        TEST_CHECK(classify(sel, outsidePos, false, false, false) == ViewportDragIntent::Marquee);
    }
}

static void testRepeatedMovePickIndexRebuild()
{
    muftest::beginSection("repeated move pick index rebuild");

    Mesh mesh = procedural::makeGrid(2, 2);
    UvTopology topo;
    topo.build(mesh);
    PickIndex pick;
    pick.build(mesh, topo);

    Selection sel;
    resetSelection(mesh, topo, sel);
    sel.mode = SelMode::Island;
    std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(1));
    syncSelectionMasks(mesh, topo, sel);

    const std::vector<std::uint8_t> pinned(mesh.uvs.size(), 0);
    const std::vector<Vec2> initialUvs = mesh.uvs;
    const Vec2 stepDelta{1.35f, 0.95f};

    Vec2 center{0.25f, 0.25f}; // face 0 初始中心
    for (int step = 1; step <= 5; ++step) {
        const Vec2 prevCenter = center;
        for (std::size_t i = 0; i < mesh.uvs.size(); ++i) {
            mesh.uvs[i] = mesh.uvs[i] + stepDelta;
        }
        center = center + stepDelta;

        // 模拟 updateUvVertices / endGizmoDrag 置 pickDirty_ = true 后由 ensurePickIndex 重建
        pick.build(mesh, topo);

        // 验证坐标精确累计（无跳回原位）
        for (std::size_t i = 0; i < mesh.uvs.size(); ++i) {
            const Vec2 expected = initialUvs[i] + Vec2{stepDelta.u * static_cast<float>(step),
                                                      stepDelta.v * static_cast<float>(step)};
            TEST_CHECK_NEAR(mesh.uvs[i].u, expected.u, 1e-5);
            TEST_CHECK_NEAR(mesh.uvs[i].v, expected.v, 1e-5);
        }

        // 新坐标点选与免点轴直拖命中 100%，旧坐标不再命中
        const PickHit newHit = pick.pickFace(mesh, center);
        TEST_CHECK(newHit.hit && newHit.index == 0);
        const PickHit oldHit = pick.pickFace(mesh, prevCenter);
        TEST_CHECK(!oldHit.hit);

        TEST_CHECK(canDirectTransformAt(mesh, topo, pick, sel, pinned, center, 0.02f));
        TEST_CHECK(!canDirectTransformAt(mesh, topo, pick, sel, pinned, prevCenter, 0.02f));

        ImplicitTransformTarget implicitHit;
        TEST_CHECK(findImplicitTransformTarget(mesh, topo, pick, SelMode::Face, pinned,
                                               center, 0.02f, false, &implicitHit));
        TEST_CHECK(implicitHit.kind == 'f' && implicitHit.index == 0);
    }
}

static void testTransformBoxPolicy()
{
    muftest::beginSection("transform box: one-way edge/corner scale, ctrl uniform, move hit priority & NaN guard");

    const Vec2 bmin{0.2f, 0.2f};
    const Vec2 bmax{0.8f, 0.7f};
    const Vec2 bl{0.2f, 0.2f};
    const Vec2 br{0.8f, 0.2f};
    const Vec2 tr{0.8f, 0.7f};
    const Vec2 tl{0.2f, 0.7f};
    const Vec2 mid{0.5f, 0.45f};

    // 1) 边中点单向锚定缩放：对侧边与另一轴坐标必须逐位不变
    {
        // 右中点拉伸到 2x 宽（0.8 -> 1.4，对侧左边 0.2 固定）
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleRight, bmin, bmax, Vec2{0.8f, 0.45f}, Vec2{1.4f, 0.60f},
            0.2f, false, false);
        TEST_CHECK_NEAR(r.anchor.u, 0.2f, 1e-6);
        TEST_CHECK_NEAR(r.fu, 2.0f, 1e-5);
        TEST_CHECK(r.fv == 1.0f);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, r);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, r);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        TEST_CHECK(blOut.u == bl.u && blOut.v == bl.v);
        TEST_CHECK(tlOut.u == tl.u && tlOut.v == tl.v);
        TEST_CHECK_NEAR(brOut.u, 1.4f, 1e-5);
        TEST_CHECK(brOut.v == br.v);
        TEST_CHECK_NEAR(trOut.u, 1.4f, 1e-5);
        TEST_CHECK(trOut.v == tr.v);
    }
    {
        // 左中点向左拉伸到 2x 宽（0.2 -> -0.4，对侧右边 0.8 固定）
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleLeft, bmin, bmax, Vec2{0.2f, 0.45f}, Vec2{-0.4f, 0.10f},
            0.2f, false, false);
        TEST_CHECK_NEAR(r.anchor.u, 0.8f, 1e-6);
        TEST_CHECK_NEAR(r.fu, 2.0f, 1e-5);
        TEST_CHECK(r.fv == 1.0f);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, r);
        TEST_CHECK(brOut.u == br.u && brOut.v == br.v);
        TEST_CHECK(trOut.u == tr.u && trOut.v == tr.v);
        TEST_CHECK_NEAR(blOut.u, -0.4f, 1e-5);
        TEST_CHECK(blOut.v == bl.v);
    }
    {
        // 上中点向上拉伸到 2x 高（0.7 -> 1.2，对侧底边 0.2 固定）
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleTop, bmin, bmax, Vec2{0.5f, 0.7f}, Vec2{0.9f, 1.2f},
            0.2f, false, false);
        TEST_CHECK_NEAR(r.anchor.v, 0.2f, 1e-6);
        TEST_CHECK(r.fu == 1.0f);
        TEST_CHECK_NEAR(r.fv, 2.0f, 1e-5);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, r);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        TEST_CHECK(blOut.u == bl.u && blOut.v == bl.v);
        TEST_CHECK(brOut.u == br.u && brOut.v == br.v);
        TEST_CHECK(trOut.u == tr.u);
        TEST_CHECK_NEAR(trOut.v, 1.2f, 1e-5);
    }
    {
        // 下中点向下拉伸到 2x 高（0.2 -> -0.3，对侧顶边 0.7 固定）
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleBottom, bmin, bmax, Vec2{0.5f, 0.2f}, Vec2{0.1f, -0.3f},
            0.2f, false, false);
        TEST_CHECK_NEAR(r.anchor.v, 0.7f, 1e-6);
        TEST_CHECK(r.fu == 1.0f);
        TEST_CHECK_NEAR(r.fv, 2.0f, 1e-5);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, r);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, r);
        TEST_CHECK(tlOut.u == tl.u && tlOut.v == tl.v);
        TEST_CHECK(trOut.u == tr.u && trOut.v == tr.v);
        TEST_CHECK(blOut.u == bl.u);
        TEST_CHECK_NEAR(blOut.v, -0.3f, 1e-5);
    }

    // 2) 四角点对角锚定自由双向缩放（对角点逐位不变，反向越界钳制下限不翻转不退化）
    {
        // 右上角 TR -> 锚定左下角 BL(0.2, 0.2)，U 放大 2x，V 压缩 0.5x
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerTR, bmin, bmax, tr, Vec2{1.4f, 0.45f},
            0.2f, false, false);
        TEST_CHECK(r.anchor.u == bl.u && r.anchor.v == bl.v);
        TEST_CHECK_NEAR(r.fu, 2.0f, 1e-5);
        TEST_CHECK_NEAR(r.fv, 0.5f, 1e-5);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, r);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, r);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        TEST_CHECK(blOut.u == bl.u && blOut.v == bl.v);
        TEST_CHECK_NEAR(trOut.u, 1.4f, 1e-5);
        TEST_CHECK_NEAR(trOut.v, 0.45f, 1e-5);
        TEST_CHECK(tlOut.u == tl.u);
        TEST_CHECK_NEAR(tlOut.v, 0.45f, 1e-5);
        TEST_CHECK_NEAR(brOut.u, 1.4f, 1e-5);
        TEST_CHECK(brOut.v == br.v);
    }
    {
        // 左上角 TL -> 锚定右下角 BR(0.8, 0.2)
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerTL, bmin, bmax, tl, Vec2{0.5f, 1.2f},
            0.2f, false, false);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, r);
        TEST_CHECK(brOut.u == br.u && brOut.v == br.v);
        TEST_CHECK_NEAR(tlOut.u, 0.5f, 1e-5);
        TEST_CHECK_NEAR(tlOut.v, 1.2f, 1e-5);
    }
    {
        // 右下角 BR -> 锚定左上角 TL(0.2, 0.7)
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerBR, bmin, bmax, br, Vec2{1.1f, -0.3f},
            0.2f, false, false);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, r);
        const Vec2 brOut = applyTransformBoxScalePoint(br, r);
        TEST_CHECK(tlOut.u == tl.u && tlOut.v == tl.v);
        TEST_CHECK_NEAR(brOut.u, 1.1f, 1e-5);
        TEST_CHECK_NEAR(brOut.v, -0.3f, 1e-5);
    }
    {
        // 左下角 BL -> 锚定右上角 TR(0.8, 0.7)，且拖过对角线时钳制最小正倍率 0.01 防翻转/退化
        const TransformBoxScaleResult r = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerBL, bmin, bmax, bl, Vec2{1.5f, 1.5f},
            0.2f, false, false);
        TEST_CHECK_NEAR(r.fu, 0.01f, 1e-6);
        TEST_CHECK_NEAR(r.fv, 0.01f, 1e-6);
        const Vec2 trOut = applyTransformBoxScalePoint(tr, r);
        TEST_CHECK(trOut.u == tr.u && trOut.v == tr.v);
    }

    // 3) Ctrl + 左键等比缩放（边中点以对侧边固定、角点以对角点固定，两轴同倍率）
    {
        const TransformBoxScaleResult rEdge = computeTransformBoxScale(
            TransformBoxHandle::ScaleRight, bmin, bmax, Vec2{0.8f, 0.45f}, Vec2{1.4f, 0.45f},
            0.2f, true, false);
        TEST_CHECK_NEAR(rEdge.fu, 2.0f, 1e-5);
        TEST_CHECK_NEAR(rEdge.fv, 2.0f, 1e-5);
        const Vec2 blOut = applyTransformBoxScalePoint(bl, rEdge);
        const Vec2 tlOut = applyTransformBoxScalePoint(tl, rEdge);
        TEST_CHECK(blOut.u == bl.u);
        TEST_CHECK(tlOut.u == tl.u);
        TEST_CHECK_NEAR(tlOut.v - blOut.v, 2.0f * (tl.v - bl.v), 1e-5);

        const TransformBoxScaleResult rCorner = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerTR, bmin, bmax, tr, Vec2{1.4f, 0.8f},
            0.2f, true, false);
        TEST_CHECK_NEAR(rCorner.fu, 2.0f, 1e-5);
        TEST_CHECK_NEAR(rCorner.fv, 2.0f, 1e-5);
        const Vec2 blCornerOut = applyTransformBoxScalePoint(bl, rCorner);
        TEST_CHECK(blCornerOut.u == bl.u && blCornerOut.v == bl.v);
    }

    // 4) 统一变换框命中优先级与移动交互放宽（缩放/旋转 > 选区/变换框内部直拖 > 空白框选）
    {
        const TransformBoxScreenRect box{100.0f, 300.0f, 100.0f, 260.0f, 200.0f, 180.0f};
        // 四角 / 四边中点 / 外侧旋转耳优先命中
        TEST_CHECK(hitTestUnifiedGizmoScreen(100.0f, 100.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f)
                   == TransformBoxHandle::ScaleCornerTL);
        TEST_CHECK(hitTestUnifiedGizmoScreen(300.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f)
                   == TransformBoxHandle::ScaleRight);
        TEST_CHECK(hitTestUnifiedGizmoScreen(88.0f, 88.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f)
                   == TransformBoxHandle::Rotate);
        TEST_CHECK(hitTestUnifiedGizmoScreen(200.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f)
                   == TransformBoxHandle::Center);
        // 框内非手柄位置：屏幕手柄测试返回 None，但 isPointInsideTransformBoxScreen 为 true
        const float innerX = 140.0f;
        const float innerY = 140.0f;
        TEST_CHECK(hitTestUnifiedGizmoScreen(innerX, innerY, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f)
                   == TransformBoxHandle::None);
        TEST_CHECK(isPointInsideTransformBoxScreen(innerX, innerY, box));
        TEST_CHECK(!isPointInsideTransformBoxScreen(20.0f, 20.0f, box));

        // 优先级：显式缩放手柄始终优先于内部移动
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::ScaleCornerTR, true, true, SelMode::Face, true)
                   == TransformBoxHandle::ScaleCornerTR);
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::Rotate, true, true, SelMode::Island, true)
                   == TransformBoxHandle::Rotate);
        // 面/孤岛模式：即使未点中轴箭头或中心方块，框内任意位置直接返回 Center 平移
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, false, true, SelMode::Face, true)
                   == TransformBoxHandle::Center);
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, false, true, SelMode::Island, true)
                   == TransformBoxHandle::Center);
        // 点/边模式：命中已选点/边直接移动，空白处仍返回 None 进框选（不破坏批次 62 行为）
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, true, true, SelMode::Vertex, true)
                   == TransformBoxHandle::Center);
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, false, true, SelMode::Vertex, true)
                   == TransformBoxHandle::None);
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, false, true, SelMode::Edge, true)
                   == TransformBoxHandle::None);
        // 空白区外部始终返回 None（进入框选），全部钉住时也返回 None
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, false, false, SelMode::Face, true)
                   == TransformBoxHandle::None);
        TEST_CHECK(resolveUnifiedDragHandle(TransformBoxHandle::None, true, true, SelMode::Face, false)
                   == TransformBoxHandle::None);

        // 5) 批次 104：统一变换框与 U/V 坐标轴解耦命中测试
        // 5a) 隐藏坐标轴 (showAxes=false) 时：角点/边中点缩放与外侧旋转柄仍命中，中心与 U/V 轴与中心旋转环不再拦截
        TEST_CHECK(hitTestUnifiedGizmoScreen(100.0f, 100.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::ScaleCornerTL);
        TEST_CHECK(hitTestUnifiedGizmoScreen(300.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::ScaleRight);
        TEST_CHECK(hitTestUnifiedGizmoScreen(88.0f, 88.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::Rotate);
        TEST_CHECK(hitTestUnifiedGizmoScreen(200.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::None);
        TEST_CHECK(hitTestUnifiedGizmoScreen(235.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::None);
        TEST_CHECK(hitTestUnifiedGizmoScreen(200.0f, 145.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::None);
        TEST_CHECK(hitTestUnifiedGizmoScreen(254.0f, 180.0f, 200.0f, 180.0f, &box, 1.0f, 64.0f, 54.0f, false)
                   == TransformBoxHandle::None);

        // 5b) 隐藏变换框 (box=nullptr) 但显示坐标轴 (showAxes=true) 时：仅中心/U/V轴/旋转环命中，框角点不命中
        TEST_CHECK(hitTestUnifiedGizmoScreen(100.0f, 100.0f, 200.0f, 180.0f, nullptr, 1.0f, 64.0f, 54.0f, true)
                   == TransformBoxHandle::None);
        TEST_CHECK(hitTestUnifiedGizmoScreen(200.0f, 180.0f, 200.0f, 180.0f, nullptr, 1.0f, 64.0f, 54.0f, true)
                   == TransformBoxHandle::Center);
        TEST_CHECK(hitTestUnifiedGizmoScreen(235.0f, 180.0f, 200.0f, 180.0f, nullptr, 1.0f, 64.0f, 54.0f, true)
                   == TransformBoxHandle::AxisU);
        TEST_CHECK(hitTestUnifiedGizmoScreen(200.0f, 145.0f, 200.0f, 180.0f, nullptr, 1.0f, 64.0f, 54.0f, true)
                   == TransformBoxHandle::AxisV);
    }

    // 5) 退化包围盒与 NaN / Inf 保护
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        const TransformBoxScaleResult rNan = computeTransformBoxScale(
            TransformBoxHandle::ScaleCornerTR, bmin, bmax, tr, Vec2{nan, inf}, 0.2f, false, false);
        TEST_CHECK(std::isfinite(rNan.fu) && std::isfinite(rNan.fv));
        TEST_CHECK(rNan.fu == 1.0f && rNan.fv == 1.0f);

        // 零宽度包围盒（minU == maxU）不除零、不产生 NaN
        const TransformBoxScaleResult rDeg = computeTransformBoxScale(
            TransformBoxHandle::ScaleRight, Vec2{0.5f, 0.2f}, Vec2{0.5f, 0.7f},
            Vec2{0.5f, 0.45f}, Vec2{0.7f, 0.45f}, 0.2f, false, false);
        TEST_CHECK(std::isfinite(rDeg.fu) && rDeg.fu >= 0.01f);
        TEST_CHECK(std::isfinite(rDeg.fv) && rDeg.fv >= 0.01f);
        const Vec2 pOut = applyTransformBoxScalePoint(mid, rDeg);
        TEST_CHECK(std::isfinite(pOut.u) && std::isfinite(pOut.v));
    }
}

int runSelectionTests()
{
    testTopologyGrid();
    testTopologySeamsAndIslands();
    testLoopAndRing();
    testEdgeLoopStopsAndClosed();
    testSelectionBasics();
    testPicking();
    testPickingMatchesBruteForce();
    testSnapping();
    testViewportDragPolicy();
    testRepeatedMovePickIndexRebuild();
    testTransformBoxPolicy();
    return 0;
}
