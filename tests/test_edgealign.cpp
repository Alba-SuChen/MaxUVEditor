// EdgeAlign core tests: shell boundary classification, target profile extraction,
// curve sampling, bounds / curve-match alignment across the 11 modes, ARAP relaxation,
// pin handling and robustness against empty / invalid input.
#include "muv/EdgeAlign.h"
#include "muv/ProceduralMesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

using namespace muv;

// ---------------------------------------------------------------------------
// Builders
// ---------------------------------------------------------------------------

// Single quad whose UV square is [u0, u1] x [v0, v1] (positions are a unit square).
Mesh makeQuad(float u0, float v0, float u1, float v1)
{
    Mesh m;
    m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}, Vec3{0, 1, 0}},
                 {Vec2{u0, v0}, Vec2{u1, v0}, Vec2{u1, v1}, Vec2{u0, v1}});
    return m;
}

// Two islands: island 0 UV [0, 0.5]^2, island 1 UV [0.8, 0.81]^2.
Mesh twoIslands()
{
    Mesh m;
    const Vec3 a[4] = {{0, 0, 0}, {0.5f, 0, 0}, {0.5f, 0.5f, 0}, {0, 0.5f, 0}};
    const Vec2 ta[4] = {{0, 0}, {0.5f, 0}, {0.5f, 0.5f}, {0, 0.5f}};
    const Vec3 b[4] = {{1, 1, 0}, {1.01f, 1, 0}, {1.01f, 1.01f, 0}, {1, 1.01f, 0}};
    const Vec2 tb[4] = {{0.8f, 0.8f}, {0.81f, 0.8f}, {0.81f, 0.81f}, {0.8f, 0.81f}};
    m.addPolygon(std::vector<Vec3>(a, a + 4), std::vector<Vec2>(ta, ta + 4));
    m.addPolygon(std::vector<Vec3>(b, b + 4), std::vector<Vec2>(tb, tb + 4));
    return m;
}

// 4x2 grid whose UV bottom edge is flat at v = 0.2 and top edge forms a tent
// (0.6, 0.8, 1.0, 0.8, 0.6) spanning u in [uBase, uBase + 4 * uStep].
Mesh makeTentTarget(float uBase, float uStep)
{
    Mesh m;
    const float rowV[3][5] = {
        {0.2f, 0.2f, 0.2f, 0.2f, 0.2f},
        {0.5f, 0.5f, 0.5f, 0.5f, 0.5f},
        {0.6f, 0.8f, 1.0f, 0.8f, 0.6f},
    };
    std::uint32_t vid[3][5] = {};
    std::uint32_t uvid[3][5] = {};
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 5; ++i) {
            const float x = static_cast<float>(i) / 4.0f;
            const float y = static_cast<float>(j) / 2.0f;
            vid[j][i] = m.addPosition(Vec3{x, y, 0.0f});
            uvid[j][i] = m.addUv(Vec2{uBase + static_cast<float>(i) * uStep, rowV[j][i]});
        }
    }
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 4; ++i) {
            const std::uint32_t vs[4] = {vid[j][i], vid[j][i + 1], vid[j + 1][i + 1], vid[j + 1][i]};
            const std::uint32_t ts[4] = {uvid[j][i], uvid[j][i + 1], uvid[j + 1][i + 1], uvid[j + 1][i]};
            m.addFace(vs, ts, 4);
        }
    }
    return m;
}

// 2x2 grid (3x3 shared UV vertices) whose top row is uneven: v = 0.9, 1.0, 0.9.
Mesh makeUnevenTop()
{
    Mesh m;
    const float topV[3] = {0.9f, 1.0f, 0.9f};
    std::uint32_t vid[3][3] = {};
    std::uint32_t uvid[3][3] = {};
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            const float x = static_cast<float>(i) * 0.5f;
            const float y = static_cast<float>(j) * 0.5f;
            const float v = (j == 2) ? topV[i] : static_cast<float>(j) * 0.5f;
            vid[j][i] = m.addPosition(Vec3{x, y, 0.0f});
            uvid[j][i] = m.addUv(Vec2{x, v});
        }
    }
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 2; ++i) {
            const std::uint32_t vs[4] = {vid[j][i], vid[j][i + 1], vid[j + 1][i + 1], vid[j + 1][i]};
            const std::uint32_t ts[4] = {uvid[j][i], uvid[j][i + 1], uvid[j + 1][i + 1], uvid[j + 1][i]};
            m.addFace(vs, ts, 4);
        }
    }
    return m;
}

// 3x3 grid with the center cell removed: one UV shell whose outer contour is the 4x4
// vertex frame and which has a rectangular inner hole (UV vertices 5, 6, 9, 10).
Mesh makeHoledGrid()
{
    Mesh m;
    std::uint32_t idx[4][4] = {};
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 4; ++i) {
            const float u = static_cast<float>(i) / 3.0f;
            const float v = static_cast<float>(j) / 3.0f;
            idx[j][i] = m.addPosition(Vec3{u, v, 0.0f});
            m.addUv(Vec2{u, v});
        }
    }
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            if (i == 1 && j == 1) {
                continue; // center cell removed -> inner hole
            }
            const std::uint32_t vs[4] = {idx[j][i], idx[j][i + 1], idx[j + 1][i + 1], idx[j + 1][i]};
            m.addFace(vs, vs, 4);
        }
    }
    return m;
}

std::uint32_t findUv(const Mesh& m, float u, float v, float eps = 1e-4f)
{
    for (std::uint32_t i = 0; i < m.uvs.size(); ++i) {
        if (std::fabs(m.uvs[i].u - u) < eps && std::fabs(m.uvs[i].v - v) < eps) {
            return i;
        }
    }
    return kInvalidIndex;
}

bool containsUv(const std::vector<std::uint32_t>& list, std::uint32_t uid)
{
    return std::find(list.begin(), list.end(), uid) != list.end();
}

Selection emptySelection()
{
    return Selection{};
}

// ---------------------------------------------------------------------------
// 1. Boundary classification
// ---------------------------------------------------------------------------

void testBoundaryClassification()
{
    muftest::beginSection("edge align: shell boundary classification");

    const Mesh grid = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(grid);
    TEST_CHECK(topo.islandCount() == 1);

    const ShellBoundaryInfo info = classifyShellBoundaries(grid, topo, 0);
    TEST_CHECK(!info.empty());
    TEST_CHECK(info.topVerts.size() == 5);
    TEST_CHECK(info.bottomVerts.size() == 5);
    TEST_CHECK(info.leftVerts.size() == 5);
    TEST_CHECK(info.rightVerts.size() == 5);
    TEST_CHECK(info.borderVerts.size() == 16);
    TEST_CHECK(info.topEdges.size() == 4);
    TEST_CHECK(info.bottomEdges.size() == 4);
    TEST_CHECK(info.leftEdges.size() == 4);
    TEST_CHECK(info.rightEdges.size() == 4);
    TEST_CHECK_NEAR(info.bbox.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(info.bbox.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(info.bbox.max.u, 1.0, 1e-6);
    TEST_CHECK_NEAR(info.bbox.max.v, 1.0, 1e-6);

    bool topOk = true;
    for (const AlignSegment& s : info.topEdges) {
        if (std::fabs(s.a.v - 1.0f) > 1e-5f || std::fabs(s.b.v - 1.0f) > 1e-5f || s.a.u > s.b.u) {
            topOk = false;
        }
    }
    TEST_CHECK(topOk);
    bool bottomOk = true;
    for (const AlignSegment& s : info.bottomEdges) {
        if (std::fabs(s.a.v) > 1e-5f || std::fabs(s.b.v) > 1e-5f || s.a.u > s.b.u) {
            bottomOk = false;
        }
    }
    TEST_CHECK(bottomOk);
    bool leftOk = true;
    for (const AlignSegment& s : info.leftEdges) {
        if (std::fabs(s.a.u) > 1e-5f || std::fabs(s.b.u) > 1e-5f || s.a.v > s.b.v) {
            leftOk = false;
        }
    }
    TEST_CHECK(leftOk);
    bool rightOk = true;
    for (const AlignSegment& s : info.rightEdges) {
        if (std::fabs(s.a.u - 1.0f) > 1e-5f || std::fabs(s.b.u - 1.0f) > 1e-5f || s.a.v > s.b.v) {
            rightOk = false;
        }
    }
    TEST_CHECK(rightOk);

    bool disjoint = true;
    for (std::uint32_t uid : info.topVerts) {
        if (containsUv(info.bottomVerts, uid)) disjoint = false;
    }
    TEST_CHECK(disjoint);

    // Invalid shell id / unbuilt topology -> empty result.
    TEST_CHECK(classifyShellBoundaries(grid, topo, 99).empty());
    UvTopology unbuilt;
    TEST_CHECK(classifyShellBoundaries(grid, unbuilt, 0).empty());
    const Mesh empty;
    TEST_CHECK(classifyShellBoundaries(empty, topo, 0).empty());

    // Closed shell (no boundary edges) falls back to bbox extremes.
    const Mesh closed = procedural::makeClosedCube();
    UvTopology closedTopo;
    closedTopo.build(closed);
    TEST_CHECK(closedTopo.islandCount() == 1);
    const ShellBoundaryInfo ci = classifyShellBoundaries(closed, closedTopo, 0);
    TEST_CHECK(!ci.empty());
    TEST_CHECK(ci.topEdges.empty() && ci.bottomEdges.empty());
    TEST_CHECK(!ci.topVerts.empty());
    TEST_CHECK(!ci.bottomVerts.empty());
    TEST_CHECK(!ci.leftVerts.empty());
    TEST_CHECK(!ci.rightVerts.empty());
    TEST_CHECK(!ci.borderVerts.empty());
    TEST_CHECK_NEAR(ci.bbox.max.v, closed.uvBounds().max.v, 1e-6);

    // Uneven top boundary: the two slanted top edges are classified as top.
    const Mesh uneven = makeUnevenTop();
    UvTopology unevenTopo;
    unevenTopo.build(uneven);
    const ShellBoundaryInfo ui = classifyShellBoundaries(uneven, unevenTopo, 0);
    TEST_CHECK(ui.topVerts.size() == 3);
    TEST_CHECK(ui.topEdges.size() == 2);
    TEST_CHECK(ui.bottomVerts.size() == 3);
    TEST_CHECK(ui.leftVerts.size() == 3);
    TEST_CHECK(ui.rightVerts.size() == 3);
    TEST_CHECK(ui.borderVerts.size() == 8);
}

// ---------------------------------------------------------------------------
// 1.5 Shell with an inner hole
// ---------------------------------------------------------------------------

void testShellWithHole()
{
    muftest::beginSection("edge align: shell with inner hole");

    const Mesh holed = makeHoledGrid();
    UvTopology topo;
    topo.build(holed);
    TEST_CHECK(topo.islandCount() == 1);
    const ShellBoundaryInfo info = classifyShellBoundaries(holed, topo, 0);
    TEST_CHECK(!info.empty());
    // Outer contour: 4 vertices per side; the hole edges must not enter any side group.
    TEST_CHECK(info.topVerts.size() == 4);
    TEST_CHECK(info.bottomVerts.size() == 4);
    TEST_CHECK(info.leftVerts.size() == 4);
    TEST_CHECK(info.rightVerts.size() == 4);
    TEST_CHECK(info.borderVerts.size() == 12);
    TEST_CHECK(info.topEdges.size() == 3);
    TEST_CHECK(info.bottomEdges.size() == 3);
    TEST_CHECK(info.leftEdges.size() == 3);
    TEST_CHECK(info.rightEdges.size() == 3);
    const std::uint32_t holeVerts[4] = {5, 6, 9, 10};
    bool holeExcluded = true;
    for (std::uint32_t hv : holeVerts) {
        if (containsUv(info.borderVerts, hv) || containsUv(info.topVerts, hv)
            || containsUv(info.bottomVerts, hv) || containsUv(info.leftVerts, hv)
            || containsUv(info.rightVerts, hv)) {
            holeExcluded = false;
        }
    }
    TEST_CHECK(holeExcluded);
    TEST_CHECK(info.holeVerts.size() == 4);
    bool holeListed = true;
    for (std::uint32_t hv : holeVerts) {
        if (!containsUv(info.holeVerts, hv)) holeListed = false;
    }
    TEST_CHECK(holeListed);

    // Target profile only contains the outer contour segments.
    const TargetUvProfile profile = extractTargetUvProfile(holed, topo);
    TEST_CHECK(!profile.empty());
    TEST_CHECK(profile.topSegments.size() == 3);
    TEST_CHECK(profile.bottomSegments.size() == 3);
    TEST_CHECK(profile.leftSegments.size() == 3);
    TEST_CHECK(profile.rightSegments.size() == 3);
    bool topAtOne = true;
    for (const AlignSegment& s : profile.topSegments) {
        if (std::fabs(s.a.v - 1.0f) > 1e-5f || std::fabs(s.b.v - 1.0f) > 1e-5f) topAtOne = false;
    }
    TEST_CHECK(topAtOne);
    TEST_CHECK(profile.topPoints3d.size() == 4);

    // Aligning the shell onto its own bounds must be a no-op (the hole is not flattened).
    EdgeAlignOptions opt;
    opt.method = EdgeAlignMethod::Bounds;
    opt.mode = EdgeAlignMode::AllFour;
    opt.flattenAlignedEdges = true;
    opt.relaxSides = false;
    {
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        const ToolResult r = alignUvEdgesToTarget(src, t, profile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed == 0);
        const std::uint32_t holeA = static_cast<std::uint32_t>(1 * 4 + 1);
        TEST_CHECK_NEAR(src.uvs[holeA].v, 1.0 / 3.0, 1e-5);

        // Same no-op with four-edge relaxation enabled: the hole contour is a shell boundary
        // and must stay locked like the outer frame instead of being deformed by ARAP.
        Mesh srcRelax = makeHoledGrid();
        UvTopology tr;
        tr.build(srcRelax);
        EdgeAlignOptions relaxSelf = opt;
        relaxSelf.relaxSides = true;
        relaxSelf.relaxAxis = RelaxAxis::UV;
        const ToolResult rr = alignUvEdgesToTarget(srcRelax, tr, profile, emptySelection(), relaxSelf);
        TEST_CHECK(rr.ok);
        TEST_CHECK(rr.changed == 0);
        for (std::uint32_t hv : holeVerts) {
            const float hu = static_cast<float>((hv % 4)) / 3.0f;
            const float hvv = static_cast<float>((hv / 4)) / 3.0f;
            TEST_CHECK_NEAR(srcRelax.uvs[hv].u, hu, 1e-5);
            TEST_CHECK_NEAR(srcRelax.uvs[hv].v, hvv, 1e-5);
        }
    }

    // Bounds AllFour onto a different rectangle: hole vertices scale proportionally and stay inside.
    const Mesh targetMesh = makeQuad(0.2f, 0.1f, 0.8f, 0.9f);
    UvTopology targetTopo;
    targetTopo.build(targetMesh);
    const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);
    {
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        const ToolResult r = alignUvEdgesToTarget(src, t, target, emptySelection(), opt);
        TEST_CHECK(r.ok);
        const std::uint32_t holeA = static_cast<std::uint32_t>(1 * 4 + 1);
        const std::uint32_t holeB = static_cast<std::uint32_t>(2 * 4 + 2);
        TEST_CHECK_NEAR(src.uvs[holeA].u, 0.4, 1e-4);
        TEST_CHECK_NEAR(src.uvs[holeA].v, 0.1 + 0.8 / 3.0, 1e-4);
        TEST_CHECK_NEAR(src.uvs[holeB].u, 0.6, 1e-4);
        TEST_CHECK_NEAR(src.uvs[holeB].v, 0.1 + 0.8 * 2.0 / 3.0, 1e-4);
        const ShellBoundaryInfo after = classifyShellBoundaries(src, t, 0);
        bool outerOk = true;
        for (std::uint32_t uid : after.topVerts) {
            if (std::fabs(src.uvs[uid].v - 0.9f) > 1e-5f) outerOk = false;
        }
        for (std::uint32_t uid : after.bottomVerts) {
            if (std::fabs(src.uvs[uid].v - 0.1f) > 1e-5f) outerOk = false;
        }
        for (std::uint32_t uid : after.leftVerts) {
            if (std::fabs(src.uvs[uid].u - 0.2f) > 1e-5f) outerOk = false;
        }
        for (std::uint32_t uid : after.rightVerts) {
            if (std::fabs(src.uvs[uid].u - 0.8f) > 1e-5f) outerOk = false;
        }
        TEST_CHECK(outerOk);
    }

    // keepPins on AllFour pins only the 12 outer contour vertices.
    {
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        EdgeAlignOptions pinOpt = opt;
        pinOpt.keepPins = true;
        std::vector<std::uint32_t> newly;
        const ToolResult r = alignUvEdgesToTarget(src, t, target, emptySelection(), pinOpt, nullptr, &newly);
        TEST_CHECK(r.ok);
        TEST_CHECK(newly.size() == 12);
        bool noHolePinned = true;
        for (std::uint32_t hv : holeVerts) {
            if (containsUv(newly, hv)) noHolePinned = false;
        }
        TEST_CHECK(noHolePinned);
    }

    // TopAndBottom + UOnly relaxation on a holed shell: V is locked (scaled by bounds),
    // U is relaxed to the 3D proportion and the hole stays rectangular.
    {
        const Mesh tbTargetMesh = makeQuad(0.2f, 0.1f, 0.8f, 0.5f);
        UvTopology tbTargetTopo;
        tbTargetTopo.build(tbTargetMesh);
        const TargetUvProfile tbTarget = extractTargetUvProfile(tbTargetMesh, tbTargetTopo);
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        EdgeAlignOptions tbOpt;
        tbOpt.method = EdgeAlignMethod::Bounds;
        tbOpt.mode = EdgeAlignMode::TopAndBottom;
        tbOpt.flattenAlignedEdges = true;
        tbOpt.relaxSides = true;
        tbOpt.relaxAxis = RelaxAxis::UOnly;
        tbOpt.relaxIterations = 25;
        tbOpt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, t, tbTarget, emptySelection(), tbOpt);
        TEST_CHECK(r.ok);
        const Rect2 bb = src.uvBounds();
        // Target height 0.4 on a unit square in 3D -> U-only relax shrinks width to 0.4.
        TEST_CHECK_NEAR(bb.min.u, 0.3, 1e-3);
        TEST_CHECK_NEAR(bb.max.u, 0.7, 1e-3);
        TEST_CHECK_NEAR(bb.min.v, 0.1, 1e-5);
        TEST_CHECK_NEAR(bb.max.v, 0.5, 1e-5);
        const std::uint32_t holeA = static_cast<std::uint32_t>(1 * 4 + 1);
        const std::uint32_t holeB = static_cast<std::uint32_t>(2 * 4 + 2);
        TEST_CHECK_NEAR(src.uvs[holeA].u, 0.3 + 0.4 / 3.0, 1e-3);
        TEST_CHECK_NEAR(src.uvs[holeA].v, 0.1 + 0.4 / 3.0, 1e-5);
        TEST_CHECK_NEAR(src.uvs[holeB].u, 0.3 + 0.4 * 2.0 / 3.0, 1e-3);
        TEST_CHECK_NEAR(src.uvs[holeB].v, 0.1 + 0.4 * 2.0 / 3.0, 1e-5);
    }

    // CurveMatch TopAndBottom on a tent target: hole vertices interpolate between the
    // top / bottom curves by their interior V ratio instead of snapping to the border.
    {
        const Mesh tentMesh = makeTentTarget(0.0f, 0.25f);
        UvTopology tentTopo;
        tentTopo.build(tentMesh);
        const TargetUvProfile tent = extractTargetUvProfile(tentMesh, tentTopo);
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        EdgeAlignOptions curveOpt;
        curveOpt.method = EdgeAlignMethod::CurveMatch;
        curveOpt.mode = EdgeAlignMode::TopAndBottom;
        curveOpt.curveMatchBy = CurveMatchBy::Normalized;
        curveOpt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, t, tent, emptySelection(), curveOpt);
        TEST_CHECK(r.ok);
        const std::uint32_t holeA = static_cast<std::uint32_t>(1 * 4 + 1);
        // Top curve at u = 1/3 is 0.8 + (1/3 - 1/4) / 0.25 * 0.2; bottom curve is 0.2.
        const double vt = 0.8 + (1.0 / 3.0 - 0.25) / 0.25 * 0.2;
        const double expect = 0.2 + (1.0 / 3.0) * (vt - 0.2);
        TEST_CHECK_NEAR(src.uvs[holeA].v, expect, 1e-4);
        TEST_CHECK(src.uvs[holeA].v > 0.25f && src.uvs[holeA].v < 0.8f);
    }

    // Relaxed AllFour alignment onto a different rectangle: the hole boundary is locked
    // with the outer frame, so hole vertices stay exactly at their proportional positions.
    {
        Mesh src = makeHoledGrid();
        UvTopology t;
        t.build(src);
        EdgeAlignOptions relaxOpt = opt;
        relaxOpt.relaxSides = true;
        relaxOpt.relaxAxis = RelaxAxis::UV;
        const ToolResult r = alignUvEdgesToTarget(src, t, target, emptySelection(), relaxOpt);
        TEST_CHECK(r.ok);
        bool finite = true;
        for (const Vec2& p : src.uvs) {
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) finite = false;
        }
        TEST_CHECK(finite);
        const std::uint32_t holeA = static_cast<std::uint32_t>(1 * 4 + 1);
        const std::uint32_t holeB = static_cast<std::uint32_t>(2 * 4 + 2);
        TEST_CHECK_NEAR(src.uvs[holeA].u, 0.4, 1e-5);
        TEST_CHECK_NEAR(src.uvs[holeA].v, 0.1 + 0.8 / 3.0, 1e-5);
        TEST_CHECK_NEAR(src.uvs[holeB].u, 0.6, 1e-5);
        TEST_CHECK_NEAR(src.uvs[holeB].v, 0.1 + 0.8 * 2.0 / 3.0, 1e-5);
    }
}

// ---------------------------------------------------------------------------
// 2. Target profile extraction
// ---------------------------------------------------------------------------

void testTargetProfile()
{
    muftest::beginSection("edge align: target profile extraction");

    const Mesh grid = procedural::makeGrid(4, 4);
    UvTopology topo;
    topo.build(grid);
    const TargetUvProfile p = extractTargetUvProfile(grid, topo);
    TEST_CHECK(!p.empty());
    TEST_CHECK_NEAR(p.bbox.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.bbox.max.u, 1.0, 1e-6);
    TEST_CHECK_NEAR(p.bbox.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.bbox.max.v, 1.0, 1e-6);
    TEST_CHECK(p.topSegments.size() == 4);
    TEST_CHECK(p.bottomSegments.size() == 4);
    TEST_CHECK(p.leftSegments.size() == 4);
    TEST_CHECK(p.rightSegments.size() == 4);
    TEST_CHECK_NEAR(p.topURange.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.topURange.v, 1.0, 1e-6);
    TEST_CHECK_NEAR(p.bottomURange.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.bottomURange.v, 1.0, 1e-6);
    TEST_CHECK_NEAR(p.leftVRange.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.leftVRange.v, 1.0, 1e-6);
    TEST_CHECK_NEAR(p.rightVRange.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(p.rightVRange.v, 1.0, 1e-6);
    TEST_CHECK(p.topPoints3d.size() == 5);
    TEST_CHECK(p.bottomPoints3d.size() == 5);
    TEST_CHECK(p.leftPoints3d.size() == 5);
    TEST_CHECK(p.rightPoints3d.size() == 5);

    // Segments sorted: top/bottom by ascending u, left/right by ascending v.
    bool topSorted = true;
    for (std::size_t i = 1; i < p.topSegments.size(); ++i) {
        if (p.topSegments[i - 1].a.u > p.topSegments[i].a.u + 1e-6f) topSorted = false;
    }
    TEST_CHECK(topSorted);
    bool leftSorted = true;
    for (std::size_t i = 1; i < p.leftSegments.size(); ++i) {
        if (p.leftSegments[i - 1].a.v > p.leftSegments[i].a.v + 1e-6f) leftSorted = false;
    }
    TEST_CHECK(leftSorted);

    bool topPtsOk = true;
    for (const UvPoint3D& q : p.topPoints3d) {
        if (std::fabs(q.uv.v - 1.0f) > 1e-5f || std::fabs(q.pos.y - 1.0f) > 1e-5f) topPtsOk = false;
    }
    TEST_CHECK(topPtsOk);

    // Subset of shells: only the requested shell bbox / points are included.
    const Mesh two = twoIslands();
    UvTopology twoTopo;
    twoTopo.build(two);
    TEST_CHECK(twoTopo.islandCount() == 2);
    const TargetUvProfile pa = extractTargetUvProfile(two, twoTopo, {0});
    const TargetUvProfile pb = extractTargetUvProfile(two, twoTopo, {1});
    TEST_CHECK(!pa.empty() && !pb.empty());
    TEST_CHECK_NEAR(pa.bbox.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(pa.bbox.max.u, 0.5, 1e-6);
    TEST_CHECK_NEAR(pa.bbox.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(pa.bbox.max.v, 0.5, 1e-6);
    TEST_CHECK_NEAR(pb.bbox.min.u, 0.8, 1e-6);
    TEST_CHECK_NEAR(pb.bbox.max.u, 0.81, 1e-6);
    TEST_CHECK_NEAR(pb.bbox.min.v, 0.8, 1e-6);
    TEST_CHECK_NEAR(pb.bbox.max.v, 0.81, 1e-6);
    const TargetUvProfile pall = extractTargetUvProfile(two, twoTopo);
    TEST_CHECK_NEAR(pall.bbox.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(pall.bbox.max.u, 0.81, 1e-6);

    // Invalid request / empty inputs.
    TEST_CHECK(extractTargetUvProfile(two, twoTopo, {99}).empty());
    UvTopology unbuilt;
    TEST_CHECK(extractTargetUvProfile(grid, unbuilt).empty());
    const Mesh empty;
    TEST_CHECK(extractTargetUvProfile(empty, twoTopo).empty());

    // Quad target with a specific rectangle: segment ranges reflect the quad.
    const Mesh quad = makeQuad(0.25f, 0.2f, 0.75f, 0.8f);
    UvTopology quadTopo;
    quadTopo.build(quad);
    const TargetUvProfile qp = extractTargetUvProfile(quad, quadTopo);
    TEST_CHECK(!qp.empty());
    TEST_CHECK(qp.topSegments.size() == 1);
    TEST_CHECK(qp.bottomSegments.size() == 1);
    TEST_CHECK(qp.leftSegments.size() == 1);
    TEST_CHECK(qp.rightSegments.size() == 1);
    TEST_CHECK_NEAR(qp.topURange.u, 0.25, 1e-6);
    TEST_CHECK_NEAR(qp.topURange.v, 0.75, 1e-6);
    TEST_CHECK_NEAR(qp.leftVRange.u, 0.2, 1e-6);
    TEST_CHECK_NEAR(qp.leftVRange.v, 0.8, 1e-6);
    TEST_CHECK_NEAR(qp.topSegments[0].a.u, 0.25, 1e-6);
    TEST_CHECK_NEAR(qp.topSegments[0].b.u, 0.75, 1e-6);
    TEST_CHECK_NEAR(qp.topSegments[0].a.v, 0.8, 1e-6);

    // Closed shell: empty directional edge lists get bbox-edge fallback segments.
    const Mesh closed = procedural::makeClosedCube();
    UvTopology closedTopo;
    closedTopo.build(closed);
    const TargetUvProfile cp = extractTargetUvProfile(closed, closedTopo);
    TEST_CHECK(!cp.empty());
    TEST_CHECK(cp.topSegments.size() == 1);
    TEST_CHECK_NEAR(cp.topSegments[0].a.v, cp.bbox.max.v, 1e-6);
    TEST_CHECK_NEAR(cp.topSegments[0].b.v, cp.bbox.max.v, 1e-6);
    TEST_CHECK(!cp.topPoints3d.empty());

    // Tent target: 4 top segments and a u range [0, 1].
    const Mesh tent = makeTentTarget(0.0f, 0.25f);
    UvTopology tentTopo;
    tentTopo.build(tent);
    const TargetUvProfile tp = extractTargetUvProfile(tent, tentTopo);
    TEST_CHECK(tp.topSegments.size() == 4);
    TEST_CHECK(tp.bottomSegments.size() == 4);
    TEST_CHECK_NEAR(tp.bbox.min.v, 0.2, 1e-6);
    TEST_CHECK_NEAR(tp.bbox.max.v, 1.0, 1e-6);
    TEST_CHECK_NEAR(tp.topURange.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(tp.topURange.v, 1.0, 1e-6);
    TEST_CHECK(tp.topPoints3d.size() == 5);
}

// ---------------------------------------------------------------------------
// 3. Curve sampling
// ---------------------------------------------------------------------------

void testCurveSampling()
{
    muftest::beginSection("edge align: polyline sampling");

    const std::vector<AlignSegment> flat = {{Vec2{0.0f, 1.0f}, Vec2{1.0f, 1.0f}}};
    TEST_CHECK_NEAR(sampleCurveVAtU(flat, 0.5f), 1.0, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(flat, -1.0f), 1.0, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(flat, 2.0f), 1.0, 1e-6);

    // Sloped line: linear interpolation.
    const std::vector<AlignSegment> slope = {{Vec2{0.0f, 0.0f}, Vec2{1.0f, 1.0f}}};
    TEST_CHECK_NEAR(sampleCurveVAtU(slope, 0.25f), 0.25, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(slope, 0.75f), 0.75, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(slope, -1.0f), 0.0, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(slope, 2.0f), 1.0, 1e-6);

    // Tent polyline.
    const std::vector<AlignSegment> tent = {
        {Vec2{0.0f, 0.6f}, Vec2{0.25f, 0.8f}},
        {Vec2{0.25f, 0.8f}, Vec2{0.50f, 1.0f}},
        {Vec2{0.50f, 1.0f}, Vec2{0.75f, 0.8f}},
        {Vec2{0.75f, 0.8f}, Vec2{1.00f, 0.6f}},
    };
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.0f), 0.6, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.125f), 0.7, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.25f), 0.8, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.5f), 1.0, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.625f), 0.9, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 0.875f), 0.7, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, -0.2f), 0.6, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(tent, 1.2f), 0.6, 1e-6);

    // Overlapping segments: preferMax / preferMin choose the extremum.
    const std::vector<AlignSegment> both = {
        {Vec2{0.0f, 0.2f}, Vec2{1.0f, 0.2f}},
        {Vec2{0.0f, 0.8f}, Vec2{1.0f, 0.8f}},
    };
    TEST_CHECK_NEAR(sampleCurveVAtU(both, 0.5f, true), 0.8, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU(both, 0.5f, false), 0.2, 1e-6);

    // Degenerate zero-length / non-finite segments are ignored.
    const float nanVal = std::numeric_limits<float>::quiet_NaN();
    const std::vector<AlignSegment> junk = {
        {Vec2{0.5f, 0.5f}, Vec2{0.5f, 0.5f}},
        {Vec2{nanVal, 0.0f}, Vec2{1.0f, 0.0f}},
    };
    TEST_CHECK_NEAR(sampleCurveVAtU(junk, 0.5f, true), 0.5, 1e-6);
    TEST_CHECK_NEAR(sampleCurveVAtU({}, 0.5f), 0.0, 1e-6);

    // sampleCurveUAtV: mirrored behaviours.
    const std::vector<AlignSegment> vert = {{Vec2{0.3f, 0.0f}, Vec2{0.3f, 1.0f}}};
    TEST_CHECK_NEAR(sampleCurveUAtV(vert, 0.5f), 0.3, 1e-6);
    TEST_CHECK_NEAR(sampleCurveUAtV(vert, -1.0f), 0.3, 1e-6);
    TEST_CHECK_NEAR(sampleCurveUAtV(vert, 2.0f), 0.3, 1e-6);
    const std::vector<AlignSegment> vslope = {{Vec2{0.1f, 0.0f}, Vec2{0.5f, 0.4f}}};
    TEST_CHECK_NEAR(sampleCurveUAtV(vslope, 0.2f), 0.3, 1e-6);
    TEST_CHECK_NEAR(sampleCurveUAtV(vslope, 0.45f), 0.5, 1e-6);
    const std::vector<AlignSegment> vboth = {
        {Vec2{0.2f, 0.0f}, Vec2{0.2f, 1.0f}},
        {Vec2{0.8f, 0.0f}, Vec2{0.8f, 1.0f}},
    };
    TEST_CHECK_NEAR(sampleCurveUAtV(vboth, 0.5f, true), 0.2, 1e-6);
    TEST_CHECK_NEAR(sampleCurveUAtV(vboth, 0.5f, false), 0.8, 1e-6);
    TEST_CHECK_NEAR(sampleCurveUAtV({}, 0.5f), 0.0, 1e-6);
}

// ---------------------------------------------------------------------------
// 4. Bounds mode across all 11 alignment modes
// ---------------------------------------------------------------------------

struct BoundsCase {
    EdgeAlignMode mode;
    const char* name;
    double minU;
    double maxU;
    double minV;
    double maxV;
};

void testBoundsModes()
{
    muftest::beginSection("edge align: bounds mode / 11 modes");

    // Target rectangle: U [0.25, 0.75], V [0.2, 0.8].
    const Mesh targetMesh = makeQuad(0.25f, 0.2f, 0.75f, 0.8f);
    UvTopology targetTopo;
    targetTopo.build(targetMesh);
    const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);
    TEST_CHECK(!target.empty());

    const BoundsCase cases[] = {
        {EdgeAlignMode::TopAndBottom, "top_and_bottom", 0.0, 1.0, 0.2, 0.8},
        {EdgeAlignMode::AllFour, "all_four", 0.25, 0.75, 0.2, 0.8},
        {EdgeAlignMode::TopToTop, "top_to_top", 0.0, 1.0, -0.2, 0.8},
        {EdgeAlignMode::BottomToBottom, "bottom_to_bottom", 0.0, 1.0, 0.2, 1.2},
        {EdgeAlignMode::TopToBottom, "top_to_bottom", 0.0, 1.0, -0.8, 0.2},
        {EdgeAlignMode::BottomToTop, "bottom_to_top", 0.0, 1.0, 0.8, 1.8},
        {EdgeAlignMode::LeftAndRight, "left_and_right", 0.25, 0.75, 0.0, 1.0},
        {EdgeAlignMode::LeftToLeft, "left_to_left", 0.25, 1.25, 0.0, 1.0},
        {EdgeAlignMode::RightToRight, "right_to_right", -0.25, 0.75, 0.0, 1.0},
        {EdgeAlignMode::LeftToRight, "left_to_right", 0.75, 1.75, 0.0, 1.0},
        {EdgeAlignMode::RightToLeft, "right_to_left", -0.75, 0.25, 0.0, 1.0},
    };

    for (const BoundsCase& c : cases) {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const ShellBoundaryInfo before = classifyShellBoundaries(src, topo, 0);

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = c.mode;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        opt.keepPins = false;
        const Selection none = emptySelection();
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, none, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed > 0);
        if (!r.ok) {
            continue;
        }

        const Rect2 bb = src.uvBounds();
        TEST_CHECK_NEAR(bb.min.u, c.minU, 1e-5);
        TEST_CHECK_NEAR(bb.max.u, c.maxU, 1e-5);
        TEST_CHECK_NEAR(bb.min.v, c.minV, 1e-5);
        TEST_CHECK_NEAR(bb.max.v, c.maxV, 1e-5);

        // Boundary lines must be perfectly flat after flattening.
        bool flatOk = true;
        const auto checkV = [&](const std::vector<std::uint32_t>& ids, float expect) {
            for (const std::uint32_t uid : ids) {
                if (std::fabs(src.uvs[uid].v - expect) > 1e-5f) {
                    flatOk = false;
                }
            }
        };
        const auto checkU = [&](const std::vector<std::uint32_t>& ids, float expect) {
            for (const std::uint32_t uid : ids) {
                if (std::fabs(src.uvs[uid].u - expect) > 1e-5f) {
                    flatOk = false;
                }
            }
        };
        switch (c.mode) {
        case EdgeAlignMode::TopAndBottom:
            checkV(before.topVerts, 0.8f);
            checkV(before.bottomVerts, 0.2f);
            break;
        case EdgeAlignMode::AllFour:
            checkV(before.topVerts, 0.8f);
            checkV(before.bottomVerts, 0.2f);
            checkU(before.leftVerts, 0.25f);
            checkU(before.rightVerts, 0.75f);
            break;
        case EdgeAlignMode::TopToTop:
            checkV(before.topVerts, 0.8f);
            break;
        case EdgeAlignMode::BottomToBottom:
            checkV(before.bottomVerts, 0.2f);
            break;
        case EdgeAlignMode::TopToBottom:
            checkV(before.topVerts, 0.2f);
            break;
        case EdgeAlignMode::BottomToTop:
            checkV(before.bottomVerts, 0.8f);
            break;
        case EdgeAlignMode::LeftAndRight:
            checkU(before.leftVerts, 0.25f);
            checkU(before.rightVerts, 0.75f);
            break;
        case EdgeAlignMode::LeftToLeft:
            checkU(before.leftVerts, 0.25f);
            break;
        case EdgeAlignMode::RightToRight:
            checkU(before.rightVerts, 0.75f);
            break;
        case EdgeAlignMode::LeftToRight:
            checkU(before.leftVerts, 0.75f);
            break;
        case EdgeAlignMode::RightToLeft:
            checkU(before.rightVerts, 0.25f);
            break;
        }
        TEST_CHECK(flatOk);
    }

    // Grid 4x4 aligned to the full [0, 1]^2 bounds must be a no-op without relax.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const Mesh full = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
        UvTopology fullTopo;
        fullTopo.build(full);
        const TargetUvProfile fullProfile = extractTargetUvProfile(full, fullTopo);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::AllFour;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, fullProfile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed == 0);
    }
}

// ---------------------------------------------------------------------------
// 5. Flatten toggle on an uneven top boundary
// ---------------------------------------------------------------------------

void testFlattenToggle()
{
    muftest::beginSection("edge align: flatten aligned edges toggle");

    const Mesh targetMesh = makeQuad(0.0f, 0.2f, 1.0f, 0.8f);
    UvTopology targetTopo;
    targetTopo.build(targetMesh);
    const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);
    TEST_CHECK(!target.empty());

    EdgeAlignOptions flatOpt;
    flatOpt.method = EdgeAlignMethod::Bounds;
    flatOpt.mode = EdgeAlignMode::TopAndBottom;
    flatOpt.relaxSides = false;

    // flatten = false: V scaled linearly (0.9 -> 0.74, 1.0 -> 0.8).
    {
        Mesh src = makeUnevenTop();
        UvTopology topo;
        topo.build(src);
        const std::uint32_t corner = findUv(src, 0.0f, 0.9f);
        const std::uint32_t center = findUv(src, 0.5f, 1.0f);
        TEST_CHECK(corner != kInvalidIndex && center != kInvalidIndex);
        flatOpt.flattenAlignedEdges = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), flatOpt);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(src.uvs[corner].v, 0.74, 1e-5);
        TEST_CHECK_NEAR(src.uvs[center].v, 0.8, 1e-5);
        TEST_CHECK_NEAR(src.uvs[corner].u, 0.0, 1e-6);
    }

    // flatten = true: every top boundary vertex is clamped onto the target V.
    {
        Mesh src = makeUnevenTop();
        UvTopology topo;
        topo.build(src);
        const std::uint32_t corner = findUv(src, 0.0f, 0.9f);
        const std::uint32_t center = findUv(src, 0.5f, 1.0f);
        TEST_CHECK(corner != kInvalidIndex && center != kInvalidIndex);
        flatOpt.flattenAlignedEdges = true;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), flatOpt);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(src.uvs[corner].v, 0.8, 1e-5);
        TEST_CHECK_NEAR(src.uvs[center].v, 0.8, 1e-5);
        const ShellBoundaryInfo info = classifyShellBoundaries(src, topo, 0);
        bool topFlat = true;
        for (const std::uint32_t uid : info.topVerts) {
            if (std::fabs(src.uvs[uid].v - 0.8f) > 1e-5f) topFlat = false;
        }
        TEST_CHECK(topFlat);
    }
}

// ---------------------------------------------------------------------------
// 6. Curve-match mode (normalized / absolute / nearest 3D)
// ---------------------------------------------------------------------------

void testCurveMatchModes()
{
    muftest::beginSection("edge align: curve match modes");

    // Target tent spanning u in [0, 1]; v in [0.2, 1.0].
    const Mesh tentMesh = makeTentTarget(0.0f, 0.25f);
    UvTopology tentTopo;
    tentTopo.build(tentMesh);
    const TargetUvProfile tentProfile = extractTargetUvProfile(tentMesh, tentTopo);
    TEST_CHECK(!tentProfile.empty());

    const float tentTop[5] = {0.6f, 0.8f, 1.0f, 0.8f, 0.6f};
    const auto gridV = [](const Mesh& m, int i, int j) {
        return m.uvs[static_cast<std::size_t>(j * 5 + i)].v;
    };

    // 6a. TopAndBottom + CurveMatch (normalized): top follows the tent, bottom is flat.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const std::vector<Vec2> before = src.uvs;
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::CurveMatch;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.curveMatchBy = CurveMatchBy::Normalized;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, tentProfile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed > 0);
        bool topOk = true;
        for (int i = 0; i < 5; ++i) {
            if (std::fabs(gridV(src, i, 4) - tentTop[i]) > 1e-4f) topOk = false;
            if (std::fabs(gridV(src, i, 0) - 0.2f) > 1e-4f) topOk = false;
        }
        TEST_CHECK(topOk);
        // Interior row at v = 0.5 (normalized 0.5): 0.2 + 0.5 * (1.0 - 0.2) = 0.6.
        TEST_CHECK_NEAR(gridV(src, 2, 2), 0.6, 1e-4);
        // U coordinates stay untouched in TopAndBottom mode.
        bool uSame = true;
        for (std::size_t i = 0; i < src.uvs.size(); ++i) {
            if (std::fabs(src.uvs[i].u - before[i].u) > 1e-5f) uSame = false;
        }
        TEST_CHECK(uSame);
    }

    // 6b. Bounds on the same tent profile only flattens to the target V range.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, tentProfile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        bool flatTop = true;
        for (int i = 0; i < 5; ++i) {
            if (std::fabs(gridV(src, i, 4) - 1.0f) > 1e-4f) flatTop = false;
            if (std::fabs(gridV(src, i, 0) - 0.2f) > 1e-4f) flatTop = false;
        }
        TEST_CHECK(flatTop);
    }

    // 6c. CurveMatch AllFour: all four boundaries plus bilinear interior transition.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::CurveMatch;
        opt.mode = EdgeAlignMode::AllFour;
        opt.curveMatchBy = CurveMatchBy::Normalized;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, tentProfile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        bool topOk = true;
        for (int i = 0; i < 5; ++i) {
            if (std::fabs(gridV(src, i, 4) - tentTop[i]) > 1e-4f) topOk = false;
            if (std::fabs(gridV(src, i, 0) - 0.2f) > 1e-4f) topOk = false;
        }
        TEST_CHECK(topOk);
        // Left / right columns keep u = 0 / 1; interior center goes to (0.5, 0.6).
        bool lrOk = true;
        for (int j = 0; j < 5; ++j) {
            if (std::fabs(src.uvs[static_cast<std::size_t>(j * 5)].u) > 1e-4f) lrOk = false;
            if (std::fabs(src.uvs[static_cast<std::size_t>(j * 5 + 4)].u - 1.0f) > 1e-4f) lrOk = false;
        }
        TEST_CHECK(lrOk);
        const std::uint32_t center = static_cast<std::uint32_t>(2 * 5 + 2);
        TEST_CHECK_NEAR(src.uvs[center].u, 0.5, 1e-4);
        TEST_CHECK_NEAR(src.uvs[center].v, 0.6, 1e-4);
    }

    // 6d. CurveMatch TopToTop / TopToBottom preserve the original V offset to the matched edge.
    {
        Mesh tt = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(tt);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::CurveMatch;
        opt.mode = EdgeAlignMode::TopToTop;
        opt.curveMatchBy = CurveMatchBy::Normalized;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(tt, topo, tentProfile, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(gridV(tt, 0, 4), 0.6, 1e-4);   // top corner follows tent corner
        TEST_CHECK_NEAR(gridV(tt, 2, 4), 1.0, 1e-4);   // top center stays at peak
        TEST_CHECK_NEAR(gridV(tt, 2, 0), 0.0, 1e-4);   // bottom center: 1.0 - (1 - 0)
        TEST_CHECK_NEAR(gridV(tt, 0, 0), -0.4, 1e-4);  // bottom corner: 0.6 - (1 - 0)

        Mesh tb = procedural::makeGrid(4, 4);
        UvTopology topo2;
        topo2.build(tb);
        opt.mode = EdgeAlignMode::TopToBottom;
        const ToolResult r2 = alignUvEdgesToTarget(tb, topo2, tentProfile, emptySelection(), opt);
        TEST_CHECK(r2.ok);
        // Target bottom is flat at 0.2 -> whole shell shifts so the top edge sits on 0.2.
        TEST_CHECK_NEAR(gridV(tb, 2, 4), 0.2, 1e-4);
        TEST_CHECK_NEAR(gridV(tb, 0, 4), 0.2, 1e-4);
        TEST_CHECK_NEAR(gridV(tb, 2, 0), -0.8, 1e-4);
    }

    // 6e. Shifted tent target (u in [0.5, 1.5]): absolute / normalized / nearest 3D differ.
    const Mesh shiftedMesh = makeTentTarget(0.5f, 0.25f);
    UvTopology shiftedTopo;
    shiftedTopo.build(shiftedMesh);
    const TargetUvProfile shifted = extractTargetUvProfile(shiftedMesh, shiftedTopo);
    TEST_CHECK(!shifted.empty());
    TEST_CHECK_NEAR(shifted.bbox.min.u, 0.5, 1e-6);
    TEST_CHECK_NEAR(shifted.bbox.max.u, 1.5, 1e-6);
    TEST_CHECK_NEAR(shifted.topURange.u, 0.5, 1e-6);
    TEST_CHECK_NEAR(shifted.topURange.v, 1.5, 1e-6);

    const float expectAbs[5] = {0.6f, 0.6f, 0.6f, 0.8f, 1.0f};
    const float expectNorm[5] = {0.6f, 0.8f, 1.0f, 0.8f, 0.6f};
    const float expectNear[5] = {0.6f, 0.8f, 1.0f, 0.8f, 0.6f};
    struct CurveCase {
        CurveMatchBy by;
        const float* expect;
        const char* name;
    };
    const CurveCase curveCases[] = {
        {CurveMatchBy::Absolute, expectAbs, "absolute"},
        {CurveMatchBy::Normalized, expectNorm, "normalized"},
        {CurveMatchBy::Nearest3D, expectNear, "nearest3d"},
    };
    for (const CurveCase& cc : curveCases) {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::CurveMatch;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.curveMatchBy = cc.by;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, shifted, emptySelection(), opt);
        TEST_CHECK(r.ok);
        bool ok = true;
        for (int i = 0; i < 5; ++i) {
            if (std::fabs(gridV(src, i, 4) - cc.expect[i]) > 1e-4f) ok = false;
            if (std::fabs(gridV(src, i, 0) - 0.2f) > 1e-4f) ok = false;
        }
        TEST_CHECK(ok);
        (void)cc.name;
    }
}

// ---------------------------------------------------------------------------
// 7. ARAP relaxation, pinned mask and keepPins
// ---------------------------------------------------------------------------

std::vector<std::uint32_t> unionSorted(std::vector<std::uint32_t> a, const std::vector<std::uint32_t>& b)
{
    a.insert(a.end(), b.begin(), b.end());
    std::sort(a.begin(), a.end());
    a.erase(std::unique(a.begin(), a.end()), a.end());
    return a;
}

void testRelaxation()
{
    muftest::beginSection("edge align: relaxation");

    const Mesh fullMesh = makeQuad(0.0f, 0.0f, 1.0f, 1.0f);
    UvTopology fullTopo;
    fullTopo.build(fullMesh);
    const TargetUvProfile full = extractTargetUvProfile(fullMesh, fullTopo);

    // 7a. Regular grid onto its own bounds: U-only relaxation is a fixed point.
    {
        Mesh src = procedural::makeGrid(6, 6);
        UvTopology topo;
        topo.build(src);
        const std::vector<Vec2> before = src.uvs;
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, full, emptySelection(), opt);
        TEST_CHECK(r.ok);
        float maxDev = 0.0f;
        for (std::size_t i = 0; i < src.uvs.size(); ++i) {
            maxDev = std::max(maxDev, std::fabs(src.uvs[i].u - before[i].u));
            maxDev = std::max(maxDev, std::fabs(src.uvs[i].v - before[i].v));
        }
        TEST_CHECK(maxDev < 0.02f);
        // Locked top / bottom V rows stay exact.
        bool rowsOk = true;
        for (int i = 0; i < 7; ++i) {
            if (std::fabs(src.uvs[static_cast<std::size_t>(6 * 7 + i)].v - 1.0f) > 1e-5f) rowsOk = false;
            if (std::fabs(src.uvs[static_cast<std::size_t>(i)].v) > 1e-5f) rowsOk = false;
        }
        TEST_CHECK(rowsOk);
    }

    // 7b. A displaced interior vertex is restored toward its 3D proportion.
    {
        Mesh src = procedural::makeGrid(6, 6);
        const std::uint32_t mid = static_cast<std::uint32_t>(3 * 7 + 3);
        src.uvs[mid].u = 0.25f;
        UvTopology topo;
        topo.build(src);

        EdgeAlignOptions off;
        off.method = EdgeAlignMethod::Bounds;
        off.mode = EdgeAlignMode::TopAndBottom;
        off.relaxSides = false;
        Mesh without = src;
        const ToolResult r0 = alignUvEdgesToTarget(without, topo, full, emptySelection(), off);
        TEST_CHECK(r0.ok);
        TEST_CHECK_NEAR(without.uvs[mid].u, 0.25, 1e-5); // U untouched without relaxation

        EdgeAlignOptions on = off;
        on.relaxSides = true;
        on.relaxAxis = RelaxAxis::UOnly;
        on.relaxIterations = 25;
        on.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, full, emptySelection(), on);
        TEST_CHECK(r.ok);
        TEST_CHECK(src.uvs[mid].u > 0.35f);
        TEST_CHECK(src.uvs[mid].u < 0.65f);
        TEST_CHECK_NEAR(src.uvs[mid].v, 0.5, 1e-4);
    }

    // 7c. Full UV relaxation also frees interior V while keeping the edge rows locked.
    {
        Mesh src = procedural::makeGrid(6, 6);
        const std::uint32_t mid = static_cast<std::uint32_t>(3 * 7 + 3);
        src.uvs[mid].u = 0.25f;
        src.uvs[mid].v = 0.35f;
        UvTopology topo;
        topo.build(src);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UV;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, full, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(src.uvs[mid].u > 0.3f);
        TEST_CHECK(src.uvs[mid].v > 0.4f);
        bool rowsOk = true;
        for (int i = 0; i < 7; ++i) {
            if (std::fabs(src.uvs[static_cast<std::size_t>(6 * 7 + i)].v - 1.0f) > 1e-5f) rowsOk = false;
            if (std::fabs(src.uvs[static_cast<std::size_t>(i)].v) > 1e-5f) rowsOk = false;
        }
        TEST_CHECK(rowsOk);
        bool finite = true;
        for (const Vec2& t : src.uvs) {
            if (!std::isfinite(t.u) || !std::isfinite(t.v)) finite = false;
        }
        TEST_CHECK(finite);
    }
}

void testPins()
{
    muftest::beginSection("edge align: pins and keepPins");

    const Mesh targetMesh = makeQuad(0.25f, 0.2f, 0.75f, 0.8f);
    UvTopology targetTopo;
    targetTopo.build(targetMesh);
    const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);

    // 8a. A pinned top vertex is skipped by both alignment and relaxation.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const std::uint32_t pinnedUv = findUv(src, 0.25f, 1.0f);
        const std::uint32_t otherTop = findUv(src, 0.5f, 1.0f);
        TEST_CHECK(pinnedUv != kInvalidIndex && otherTop != kInvalidIndex);
        std::vector<std::uint8_t> pins(src.uvs.size(), 0);
        pins[pinnedUv] = 1;

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), opt, &pins);
        TEST_CHECK(r.ok);
        TEST_CHECK_NEAR(src.uvs[pinnedUv].u, 0.25, 1e-6);
        TEST_CHECK_NEAR(src.uvs[pinnedUv].v, 1.0, 1e-6);
        TEST_CHECK_NEAR(src.uvs[otherTop].v, 0.8, 1e-5);
    }

    // 8b. Everything pinned -> nothing changes.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const std::vector<Vec2> before = src.uvs;
        std::vector<std::uint8_t> pins(src.uvs.size(), 1);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.relaxSides = true;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), opt, &pins);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.changed == 0);
        bool same = true;
        for (std::size_t i = 0; i < src.uvs.size(); ++i) {
            if (src.uvs[i].u != before[i].u || src.uvs[i].v != before[i].v) same = false;
        }
        TEST_CHECK(same);
    }

    // 8c. keepPins reports the newly locked boundary vertices.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const ShellBoundaryInfo info = classifyShellBoundaries(src, topo, 0);

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.relaxSides = false;
        opt.keepPins = true;
        std::vector<std::uint32_t> newly;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), opt, nullptr, &newly);
        TEST_CHECK(r.ok);
        const std::vector<std::uint32_t> expectTb = unionSorted(info.topVerts, info.bottomVerts);
        TEST_CHECK(newly == expectTb);
        TEST_CHECK(newly.size() == 10);

        // keepPins = false -> output cleared, nothing reported.
        Mesh src2 = procedural::makeGrid(4, 4);
        UvTopology topo2;
        topo2.build(src2);
        std::vector<std::uint32_t> stale = {7, 8};
        opt.keepPins = false;
        const ToolResult r0 = alignUvEdgesToTarget(src2, topo2, target, emptySelection(), opt, nullptr, &stale);
        TEST_CHECK(r0.ok);
        TEST_CHECK(stale.empty());

        // AllFour pins all boundary vertices.
        Mesh src3 = procedural::makeGrid(4, 4);
        UvTopology topo3;
        topo3.build(src3);
        const ShellBoundaryInfo info3 = classifyShellBoundaries(src3, topo3, 0);
        std::vector<std::uint32_t> newlyFour;
        opt.mode = EdgeAlignMode::AllFour;
        opt.keepPins = true;
        const ToolResult r3 = alignUvEdgesToTarget(src3, topo3, target, emptySelection(), opt, nullptr, &newlyFour);
        TEST_CHECK(r3.ok);
        TEST_CHECK(newlyFour == info3.borderVerts);
        TEST_CHECK(newlyFour.size() == 16);
    }
}

// ---------------------------------------------------------------------------
// 8. Selection scope and robustness
// ---------------------------------------------------------------------------

void testSelectionScopeAndRobustness()
{
    muftest::beginSection("edge align: selection scope and robustness");

    const Mesh two = twoIslands();
    UvTopology twoTopo;
    twoTopo.build(two);
    const TargetUvProfile pShell1 = extractTargetUvProfile(two, twoTopo, {1});
    TEST_CHECK(!pShell1.empty());

    // Selection covers only island 0 -> island 1 must remain untouched.
    {
        Mesh src = twoIslands();
        UvTopology topo;
        topo.build(src);
        Selection sel;
        resetSelection(src, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces[0] = 1;
        syncSelectionMasks(src, topo, sel);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, pShell1, sel, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK_NEAR(src.uvs[0].v, 0.8, 1e-5);
        TEST_CHECK_NEAR(src.uvs[1].v, 0.8, 1e-5);
        TEST_CHECK_NEAR(src.uvs[2].v, 0.81, 1e-5);
        TEST_CHECK_NEAR(src.uvs[3].v, 0.81, 1e-5);
        // Island 1 untouched.
        TEST_CHECK_NEAR(src.uvs[4].u, 0.8, 1e-6);
        TEST_CHECK_NEAR(src.uvs[4].v, 0.8, 1e-6);
        TEST_CHECK_NEAR(src.uvs[6].u, 0.81, 1e-6);
        TEST_CHECK_NEAR(src.uvs[6].v, 0.81, 1e-6);
    }

    // Empty selection -> every shell is processed.
    {
        Mesh src = twoIslands();
        UvTopology topo;
        topo.build(src);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, pShell1, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 2);
        TEST_CHECK_NEAR(src.uvs[2].v, 0.81, 1e-5);
        TEST_CHECK_NEAR(src.uvs[4].v, 0.8, 1e-6);
    }

    // Robustness: empty / invalid inputs fail gracefully and leave the mesh intact.
    {
        Mesh src = procedural::makeGrid(4, 4);
        UvTopology topo;
        topo.build(src);
        const std::vector<Vec2> before = src.uvs;

        const ToolResult rEmpty = alignUvEdgesToTarget(src, topo, TargetUvProfile{}, emptySelection());
        TEST_CHECK(!rEmpty.ok);
        TEST_CHECK(!rEmpty.error.empty());
        TEST_CHECK(rEmpty.changed == 0);
        TEST_CHECK(rEmpty.islands == 0);

        UvTopology unbuilt;
        const ToolResult rNoTopo = alignUvEdgesToTarget(src, unbuilt, extractTargetUvProfile(src, topo),
                                                        emptySelection());
        TEST_CHECK(!rNoTopo.ok);

        Mesh emptyMesh;
        UvTopology emptyTopo;
        emptyTopo.build(emptyMesh);
        const ToolResult rNoMesh = alignUvEdgesToTarget(emptyMesh, emptyTopo,
                                                        extractTargetUvProfile(src, topo), emptySelection());
        TEST_CHECK(!rNoMesh.ok);

        bool same = true;
        for (std::size_t i = 0; i < src.uvs.size(); ++i) {
            if (src.uvs[i].u != before[i].u || src.uvs[i].v != before[i].v) same = false;
        }
        TEST_CHECK(same);
    }

    // Single-cell grid aligned onto its own profile: valid no-op.
    {
        Mesh src = procedural::makeGrid(1, 1);
        UvTopology topo;
        topo.build(src);
        const TargetUvProfile p = extractTargetUvProfile(src, topo);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, p, emptySelection(), opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed == 0);

        // Curve mode on the same profile is also a no-op.
        opt.method = EdgeAlignMethod::CurveMatch;
        opt.curveMatchBy = CurveMatchBy::Normalized;
        const ToolResult r2 = alignUvEdgesToTarget(src, topo, p, emptySelection(), opt);
        TEST_CHECK(r2.ok);
        TEST_CHECK(r2.changed == 0);
    }

    // keepPins with a null output pointer is accepted.
    {
        Mesh src = procedural::makeGrid(2, 2);
        UvTopology topo;
        topo.build(src);
        const TargetUvProfile p = extractTargetUvProfile(src, topo);
        EdgeAlignOptions opt;
        opt.keepPins = true;
        opt.relaxSides = false;
        const ToolResult r = alignUvEdgesToTarget(src, topo, p, emptySelection(), opt, nullptr, nullptr);
        TEST_CHECK(r.ok);
    }
}

// 4-quad square annulus shell (outer [0,1]^2, centered hole [0.25,0.75]^2) plus a
// separate target quad with UV [0.598, 0.902] x [1.028, 1.473]. mirrorU flips the
// shell's UV horizontally so its UV winding is mirrored relative to the 3D faces.
Mesh makeAnnulusWithTarget(bool mirrorU)
{
    Mesh m;
    const float layout[8][2] = {
        {0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f},
        {0.25f, 0.75f}, {0.75f, 0.75f}, {0.75f, 0.25f}, {0.25f, 0.25f},
    };
    for (int i = 0; i < 8; ++i) {
        m.addPosition(Vec3{layout[i][0], layout[i][1], 0.0f});
    }
    for (int i = 0; i < 8; ++i) {
        const float u = mirrorU ? 1.0f - layout[i][0] : layout[i][0];
        m.addUv(Vec2{u, layout[i][1]});
    }
    const int faces[4][4] = {
        {3, 4, 5, 2}, {2, 5, 6, 1}, {1, 6, 7, 0}, {0, 7, 4, 3},
    };
    for (int f = 0; f < 4; ++f) {
        std::uint32_t vs[4];
        for (int k = 0; k < 4; ++k) {
            vs[k] = static_cast<std::uint32_t>(faces[f][k]);
        }
        m.addFace(vs, vs, 4);
    }
    // Target island: unit 3D square mapped to the target UV rectangle.
    const std::uint32_t baseV = static_cast<std::uint32_t>(m.positions.size());
    const std::uint32_t baseUv = static_cast<std::uint32_t>(m.uvs.size());
    for (int i = 0; i < 4; ++i) {
        m.addPosition(Vec3{layout[i][0], layout[i][1], 0.0f});
        const float tu = (i == 1 || i == 2) ? 0.902f : 0.598f;
        const float tv = (i >= 2) ? 1.473f : 1.028f;
        m.addUv(Vec2{tu, tv});
    }
    const std::uint32_t q[4] = {baseV, baseV + 1, baseV + 2, baseV + 3};
    const std::uint32_t qt[4] = {baseUv, baseUv + 1, baseUv + 2, baseUv + 3};
    m.addFace(q, qt, 4);
    return m;
}

// Mirrors every UV horizontally (3D faces untouched) -> CW UV winding relative to 3D.
Mesh mirrorUvInU(Mesh src)
{
    for (Vec2& t : src.uvs) {
        t.u = 1.0f - t.u;
    }
    return src;
}

void testMirroredUvRelaxation()
{
    muftest::beginSection("edge align: mirrored UV winding relaxation");

    // 9a. 4-quad square annulus (like a cube face with a square hole) aligned top/bottom
    // with U-only relaxation: mirrored UV winding must relax to the same 3D-proportional
    // rectangle as the non-mirrored one (no skew / narrowing).
    float widths[2] = {0.0f, 0.0f};
    float holeWidths[2] = {0.0f, 0.0f};
    for (int pass = 0; pass < 2; ++pass) {
        Mesh src = makeAnnulusWithTarget(pass == 1);
        UvTopology topo;
        topo.build(src);
        TEST_CHECK(topo.islandCount() == 2);
        const TargetUvProfile target = extractTargetUvProfile(src, topo, {1});
        Selection sel;
        resetSelection(src, topo, sel);
        sel.mode = SelMode::Face;
        sel.faces[0] = 1;
        syncSelectionMasks(src, topo, sel);

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, sel, opt);
        TEST_CHECK(r.ok);
        TEST_CHECK(r.islands == 1);
        TEST_CHECK(r.changed == 8);

        float u0 = std::numeric_limits<float>::max();
        float u1 = -std::numeric_limits<float>::max();
        float v0 = std::numeric_limits<float>::max();
        float v1 = -std::numeric_limits<float>::max();
        float hu0 = std::numeric_limits<float>::max();
        float hu1 = -std::numeric_limits<float>::max();
        float hv0 = std::numeric_limits<float>::max();
        float hv1 = -std::numeric_limits<float>::max();
        for (int i = 0; i < 8; ++i) {
            const Vec2& p = src.uvs[static_cast<std::size_t>(i)];
            u0 = std::min(u0, p.u);
            u1 = std::max(u1, p.u);
            v0 = std::min(v0, p.v);
            v1 = std::max(v1, p.v);
            if (i >= 4) {
                hu0 = std::min(hu0, p.u);
                hu1 = std::max(hu1, p.u);
                hv0 = std::min(hv0, p.v);
                hv1 = std::max(hv1, p.v);
            }
        }
        widths[pass] = u1 - u0;
        holeWidths[pass] = hu1 - hu0;

        // Top / bottom rows are flattened onto the target V range.
        TEST_CHECK_NEAR(v0, 1.028f, 1e-4f);
        TEST_CHECK_NEAR(v1, 1.473f, 1e-4f);
        // 3D square annulus at V scale 0.445 -> exact 3D-proportional U width is 0.445
        // (no diagonal-scale narrowing or pinwheel skew).
        TEST_CHECK_NEAR(widths[pass], 0.445f, 0.005f);
        // Outer box centered on the original U center; top/bottom centers aligned.
        TEST_CHECK_NEAR(0.5f * (u0 + u1), 0.5f, 0.005f);
        const float botCenter = 0.5f * (src.uvs[0].u + src.uvs[1].u);
        const float topCenter = 0.5f * (src.uvs[2].u + src.uvs[3].u);
        TEST_CHECK(std::fabs(topCenter - botCenter) < 0.005f);
        // Hole stays centered and keeps ~50% of the outer width / height.
        TEST_CHECK_NEAR(0.5f * (hu0 + hu1), 0.5f, 0.005f);
        TEST_CHECK(holeWidths[pass] > 0.21f && holeWidths[pass] < 0.235f);
        TEST_CHECK(holeWidths[pass] / widths[pass] > 0.48f && holeWidths[pass] / widths[pass] < 0.52f);
        TEST_CHECK(hv1 - hv0 > 0.21f && hv1 - hv0 < 0.23f);
        TEST_CHECK_NEAR(0.5f * (hv0 + hv1), 1.2505f, 0.005f);
    }
    TEST_CHECK_NEAR(widths[0], widths[1], 0.005f);
    TEST_CHECK_NEAR(holeWidths[0], holeWidths[1], 0.005f);

    // 9b. Mirrored 6x6 grid: U-only relaxation onto its own bounds is a fixed point, and a
    // displaced interior vertex is still restored to the center.
    {
        Mesh src = mirrorUvInU(procedural::makeGrid(6, 6));
        UvTopology topo;
        topo.build(src);
        const TargetUvProfile self = extractTargetUvProfile(src, topo);
        const std::vector<Vec2> before = src.uvs;
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, self, emptySelection(), opt);
        TEST_CHECK(r.ok);
        float maxDev = 0.0f;
        for (std::size_t i = 0; i < src.uvs.size(); ++i) {
            maxDev = std::max(maxDev, std::fabs(src.uvs[i].u - before[i].u));
            maxDev = std::max(maxDev, std::fabs(src.uvs[i].v - before[i].v));
        }
        TEST_CHECK(maxDev < 0.03f);

        Mesh disp = mirrorUvInU(procedural::makeGrid(6, 6));
        const std::uint32_t mid = static_cast<std::uint32_t>(3 * 7 + 3);
        disp.uvs[mid].u = 0.75f;
        UvTopology dispTopo;
        dispTopo.build(disp);
        const ToolResult r2 = alignUvEdgesToTarget(disp, dispTopo, self, emptySelection(), opt);
        TEST_CHECK(r2.ok);
        TEST_CHECK(disp.uvs[mid].u > 0.4f && disp.uvs[mid].u < 0.6f);
        TEST_CHECK_NEAR(disp.uvs[mid].v, 0.5f, 1e-4f);
    }

    // 9c. Mirrored grid left/right aligned onto a 0.4-wide target: V-only relaxation
    // shrinks V to the same 0.4 scale, centered on the original V center.
    {
        Mesh src = mirrorUvInU(procedural::makeGrid(6, 6));
        UvTopology topo;
        topo.build(src);
        const Mesh targetMesh = makeQuad(0.2f, 0.1f, 0.6f, 0.9f);
        UvTopology targetTopo;
        targetTopo.build(targetMesh);
        const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);
        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::LeftAndRight;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly; // LR series locks U and relaxes V
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(src, topo, target, emptySelection(), opt);
        TEST_CHECK(r.ok);
        float u0 = std::numeric_limits<float>::max();
        float u1 = -std::numeric_limits<float>::max();
        float v0 = std::numeric_limits<float>::max();
        float v1 = -std::numeric_limits<float>::max();
        for (const Vec2& p : src.uvs) {
            u0 = std::min(u0, p.u);
            u1 = std::max(u1, p.u);
            v0 = std::min(v0, p.v);
            v1 = std::max(v1, p.v);
        }
        TEST_CHECK_NEAR(u0, 0.2f, 1e-4f);
        TEST_CHECK_NEAR(u1, 0.6f, 1e-4f);
        TEST_CHECK(v1 - v0 > 0.38f && v1 - v0 < 0.42f);
        TEST_CHECK_NEAR(0.5f * (v0 + v1), 0.5f, 0.01f);
        const Vec2& mid = src.uvs[3 * 7 + 3];
        TEST_CHECK_NEAR(mid.u, 0.4f, 0.03f);
        TEST_CHECK_NEAR(mid.v, 0.5f, 0.03f);
    }

    // 9d. Exact Box001 Island 4 topology from build/debug_box.max (30.2078^2 cube face
    // with 17.3113^2 centered hole), mirrored in U (negative signed UV area), aligned
    // TopAndBottom + UOnly onto the whole-model height [0.00390625, 0.996094] (H=0.9922)
    // and tested both with original quad corner order and rotated corner start order.
    for (int rotateCorner = 0; rotateCorner < 2; ++rotateCorner) {
        Mesh m;
        // 3D positions of Box001 Island 4 (Y = +15.1039 plane):
        // 0:BL(v3), 1:BR(v2), 2:HBR(v10), 3:HBL(v11), 4:TR(v6), 5:TL(v7), 6:HTL(v15), 7:HTR(v14)
        const Vec3 pos[8] = {
            {15.1039f, 15.1039f, 0.0f},      {-15.1039f, 15.1039f, 0.0f},
            {-8.65566f, 15.1039f, 6.44825f}, {8.65566f, 15.1039f, 6.44825f},
            {-15.1039f, 15.1039f, 30.2078f}, {15.1039f, 15.1039f, 30.2078f},
            {8.65566f, 15.1039f, 23.7596f},  {-8.65566f, 15.1039f, 23.7596f},
        };
        const Vec2 rawUv[8] = {
            {0.635001f, 0.00390625f}, {0.946641f, 0.00390625f},
            {0.880117f, 0.0704298f},  {0.701524f, 0.0704298f},
            {0.946641f, 0.315546f},   {0.635001f, 0.315546f},
            {0.701524f, 0.249023f},   {0.880117f, 0.249023f},
        };
        for (int i = 0; i < 8; ++i) {
            m.addPosition(pos[i]);
            m.addUv(Vec2{1.0f - rawUv[i].u, rawUv[i].v}); // mirrored in U -> negative signed area
        }
        const std::uint32_t q0[4] = {0, 1, 2, 3};
        const std::uint32_t q1[4] = {4, 5, 6, 7};
        const std::uint32_t q2Orig[4] = {5, 0, 3, 6};
        const std::uint32_t q2Rot[4] = {0, 3, 6, 5};
        const std::uint32_t q3[4] = {1, 4, 7, 2};
        m.addFace(q0, q0, 4);
        m.addFace(q1, q1, 4);
        m.addFace(rotateCorner ? q2Rot : q2Orig, rotateCorner ? q2Rot : q2Orig, 4);
        m.addFace(q3, q3, 4);

        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        const ShellBoundaryInfo info = classifyShellBoundaries(m, topo, 0);
        TEST_CHECK(info.holeVerts.size() == 4);
        TEST_CHECK(info.borderVerts.size() == 4);

        const Mesh targetMesh = makeQuad(0.00390625f, 0.00390625f, 0.946641f, 0.996094f);
        UvTopology targetTopo;
        targetTopo.build(targetMesh);
        const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(m, topo, target, emptySelection(), opt);
        TEST_CHECK(r.ok);

        const float idealH = 0.996094f - 0.00390625f;
        // Top and bottom edges strictly horizontally aligned.
        TEST_CHECK_NEAR(m.uvs[0].v, 0.00390625f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[1].v, 0.00390625f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[4].v, 0.996094f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[5].v, 0.996094f, 1e-4f);
        // Outer widths match 3D square proportion (~0.9922), no narrowing or trapezoid.
        const float botW = std::fabs(m.uvs[1].u - m.uvs[0].u);
        const float topW = std::fabs(m.uvs[4].u - m.uvs[5].u);
        TEST_CHECK_NEAR(botW, idealH, 0.005f);
        TEST_CHECK_NEAR(topW, idealH, 0.005f);
        TEST_CHECK(std::fabs(topW - botW) < 0.003f);
        // Left & right sides vertical without skew (old code had skew ~0.034 / trapDiff ~0.017).
        TEST_CHECK(std::fabs(m.uvs[5].u - m.uvs[0].u) < 0.003f);
        TEST_CHECK(std::fabs(m.uvs[4].u - m.uvs[1].u) < 0.003f);
        // Hole strictly inside outer frame and preserves ~57.3% width ratio.
        const float outerMinU = std::min({m.uvs[0].u, m.uvs[1].u, m.uvs[4].u, m.uvs[5].u});
        const float outerMaxU = std::max({m.uvs[0].u, m.uvs[1].u, m.uvs[4].u, m.uvs[5].u});
        const float holeMinU = std::min({m.uvs[2].u, m.uvs[3].u, m.uvs[6].u, m.uvs[7].u});
        const float holeMaxU = std::max({m.uvs[2].u, m.uvs[3].u, m.uvs[6].u, m.uvs[7].u});
        TEST_CHECK(holeMinU > outerMinU + 0.15f);
        TEST_CHECK(holeMaxU < outerMaxU - 0.15f);
        TEST_CHECK_NEAR((holeMaxU - holeMinU) / botW, 17.3113f / 30.2078f, 0.01f);
    }

    // 9e. Non-square 3D wall with off-center inner hole (1.5 x 1.0, hole [0.2,0.7]x[0.35,0.8]),
    // negative signed UV area (mirrored in U), and heavily trapezoidal + sheared initial UV
    // (botW=0.40, topW=0.15, shear=+0.06). TopAndBottom + UOnly onto V=[0.2, 0.8] (H=0.6)
    // must recover a clean 0.90-wide rectangle with the inner hole strictly inside.
    {
        Mesh m;
        const float p3[8][2] = {
            {0.0f, 0.0f}, {1.5f, 0.0f}, {1.5f, 1.0f}, {0.0f, 1.0f},
            {0.2f, 0.35f}, {0.7f, 0.35f}, {0.7f, 0.8f}, {0.2f, 0.8f},
        };
        for (int i = 0; i < 8; ++i) {
            m.addPosition(Vec3{p3[i][0], p3[i][1], 0.0f});
            const float xn = 1.0f - p3[i][0] / 1.5f; // mirrored U -> negative signed area
            const float yn = p3[i][1];
            const float wScale = 0.40f - 0.25f * yn; // trapezoidal: 0.40 bottom -> 0.15 top
            const float u = 0.5f + (xn - 0.5f) * wScale + 0.06f * yn;
            const float v = 0.1f + 0.35f * yn;
            m.addUv(Vec2{u, v});
        }
        const std::uint32_t faces[4][4] = {
            {0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7},
        };
        for (int f = 0; f < 4; ++f) {
            m.addFace(faces[f], faces[f], 4);
        }

        UvTopology topo;
        topo.build(m);
        TEST_CHECK(topo.islandCount() == 1);
        const Mesh targetMesh = makeQuad(0.1f, 0.2f, 0.4f, 0.8f);
        UvTopology targetTopo;
        targetTopo.build(targetMesh);
        const TargetUvProfile target = extractTargetUvProfile(targetMesh, targetTopo);

        EdgeAlignOptions opt;
        opt.method = EdgeAlignMethod::Bounds;
        opt.mode = EdgeAlignMode::TopAndBottom;
        opt.flattenAlignedEdges = true;
        opt.relaxSides = true;
        opt.relaxAxis = RelaxAxis::UOnly;
        opt.relaxIterations = 25;
        opt.relaxStrength = 0.65f;
        const ToolResult r = alignUvEdgesToTarget(m, topo, target, emptySelection(), opt);
        TEST_CHECK(r.ok);

        // Outer top/bottom stay horizontally aligned.
        TEST_CHECK_NEAR(m.uvs[0].v, 0.2f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[1].v, 0.2f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[2].v, 0.8f, 1e-4f);
        TEST_CHECK_NEAR(m.uvs[3].v, 0.8f, 1e-4f);
        // Ideal width = 0.6 * 1.5 = 0.90; no narrowing or trapezoidal skew.
        const float botW = std::fabs(m.uvs[1].u - m.uvs[0].u);
        const float topW = std::fabs(m.uvs[2].u - m.uvs[3].u);
        TEST_CHECK_NEAR(botW, 0.90f, 0.01f);
        TEST_CHECK_NEAR(topW, 0.90f, 0.01f);
        TEST_CHECK(std::fabs(topW - botW) < 0.01f);
        TEST_CHECK(std::fabs(m.uvs[3].u - m.uvs[0].u) < 0.01f);
        TEST_CHECK(std::fabs(m.uvs[2].u - m.uvs[1].u) < 0.01f);
        // Inner hole does not penetrate outer frame and keeps 3D width ~0.30.
        const float outerMinU = std::min({m.uvs[0].u, m.uvs[1].u, m.uvs[2].u, m.uvs[3].u});
        const float outerMaxU = std::max({m.uvs[0].u, m.uvs[1].u, m.uvs[2].u, m.uvs[3].u});
        const float holeMinU = std::min({m.uvs[4].u, m.uvs[5].u, m.uvs[6].u, m.uvs[7].u});
        const float holeMaxU = std::max({m.uvs[4].u, m.uvs[5].u, m.uvs[6].u, m.uvs[7].u});
        const float holeMinV = std::min({m.uvs[4].v, m.uvs[5].v, m.uvs[6].v, m.uvs[7].v});
        const float holeMaxV = std::max({m.uvs[4].v, m.uvs[5].v, m.uvs[6].v, m.uvs[7].v});
        TEST_CHECK(holeMinU > outerMinU + 0.08f);
        TEST_CHECK(holeMaxU < outerMaxU - 0.08f);
        TEST_CHECK(holeMinV > 0.2f + 0.08f);
        TEST_CHECK(holeMaxV < 0.8f - 0.08f);
        TEST_CHECK_NEAR(holeMaxU - holeMinU, 0.30f, 0.01f);
    }
}

void runEdgeAlignTestsImpl()
{
    testBoundaryClassification();
    testShellWithHole();
    testTargetProfile();
    testCurveSampling();
    testBoundsModes();
    testFlattenToggle();
    testCurveMatchModes();
    testRelaxation();
    testMirroredUvRelaxation();
    testPins();
    testSelectionScopeAndRobustness();
}

} // namespace

void runEdgeAlignTests()
{
    runEdgeAlignTestsImpl();
}
