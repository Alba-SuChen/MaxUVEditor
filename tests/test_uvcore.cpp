// uvcore 单元测试：Mesh 数据结构、内置演示网格、脏标记防抖与 UV 编辑记录。
#include "test_common.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>

#include "muv/DirtyFlags.h"
#include "muv/Distortion.h"
#include "muv/Mesh.h"
#include "muv/ProceduralMesh.h"
#include "muv/RenderData.h"
#include "muv/Texture.h"
#include "muv/UvEdit.h"
#include "SceneSyncPolicy.h"

using namespace muv;

static void testEmptyMesh()
{
    muftest::beginSection("empty mesh");
    Mesh m;
    TEST_CHECK(m.empty());
    TEST_CHECK(m.faceCount() == 0 && m.cornerCount() == 0 && m.uvCount() == 0 && m.vertexCount() == 0);
    TEST_CHECK(m.uvBounds().empty());
    TEST_CHECK(m.positionBounds().empty());
    TEST_CHECK(m.triangleCount() == 0);
}

static void testManualMesh()
{
    muftest::beginSection("manual mesh");
    Mesh m;
    const std::uint32_t v0 = m.addPosition(Vec3{0, 0, 0});
    const std::uint32_t v1 = m.addPosition(Vec3{1, 0, 0});
    const std::uint32_t v2 = m.addPosition(Vec3{1, 1, 0});
    const std::uint32_t v3 = m.addPosition(Vec3{0, 1, 0});
    TEST_CHECK((v0 == 0 && v1 == 1 && v2 == 2 && v3 == 3));

    const std::uint32_t t0 = m.addUv(Vec2{0.0f, 0.0f});
    const std::uint32_t t1 = m.addUv(Vec2{0.5f, 0.0f});
    const std::uint32_t t2 = m.addUv(Vec2{0.5f, 0.5f});
    const std::uint32_t t3 = m.addUv(Vec2{0.0f, 0.5f});

    const std::uint32_t verts[4] = {v0, v1, v2, v3};
    const std::uint32_t uvs[4] = {t0, t1, t2, t3};
    const std::uint32_t f0 = m.addFace(verts, uvs, 4, 2);
    TEST_CHECK(f0 == 0);
    TEST_CHECK(m.faceCount() == 1 && m.cornerCount() == 4);
    TEST_CHECK(m.faces[0].firstCorner == 0 && m.faces[0].cornerCount == 4 && m.faces[0].material == 2);
    TEST_CHECK(m.corners[2].vertex == v2 && m.corners[2].uv == t2);
    TEST_CHECK(m.triangleCount() == 2);

    // 第二个面与第一个面共享位置/UV 索引
    const std::uint32_t verts2[3] = {v1, v2, v3};
    const std::uint32_t uvs2[3] = {t1, t2, t3};
    m.addFace(verts2, uvs2, 3, 3);
    TEST_CHECK(m.faceCount() == 2 && m.cornerCount() == 7);
    TEST_CHECK(m.faces[1].firstCorner == 4 && m.faces[1].cornerCount == 3 && m.faces[1].material == 3);
    TEST_CHECK(m.triangleCount() == 3);

    const Rect2 uv = m.uvBounds();
    TEST_CHECK_NEAR(uv.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.u, 0.5, 1e-6);
    TEST_CHECK_NEAR(uv.max.v, 0.5, 1e-6);
    TEST_CHECK_NEAR(uv.width(), 0.5, 1e-6);
    TEST_CHECK_NEAR(uv.height(), 0.5, 1e-6);
    TEST_CHECK_NEAR(uv.center().u, 0.25, 1e-6);
    TEST_CHECK_NEAR(uv.center().v, 0.25, 1e-6);

    // addPolygon：不等长输入按较短者截断，不越界
    const std::uint32_t f2 = m.addPolygon({Vec3{0, 0, 0}, Vec3{1, 0, 0}, Vec3{1, 1, 0}},
                                          {Vec2{0, 0}, Vec2{1, 0}});
    TEST_CHECK(f2 == 2);
    TEST_CHECK(m.faces[2].cornerCount == 2);
    TEST_CHECK(m.triangleCount() == 3); // 2 角的面不计入三角形

    m.clear();
    TEST_CHECK(m.empty() && m.cornerCount() == 0 && m.uvCount() == 0 && m.vertexCount() == 0);
}

static void testGrid()
{
    muftest::beginSection("procedural grid 16x16");
    const Mesh g = procedural::makeGrid(16, 16);
    TEST_CHECK(!g.empty());
    TEST_CHECK(g.faceCount() == 256);
    TEST_CHECK(g.cornerCount() == 1024);
    TEST_CHECK(g.vertexCount() == 289);
    TEST_CHECK(g.uvCount() == 289);
    TEST_CHECK(g.triangleCount() == 512);

    bool allQuads = true;
    for (const Face& f : g.faces) {
        if (f.cornerCount != 4) allQuads = false;
    }
    TEST_CHECK(allQuads);

    const Rect2 uv = g.uvBounds();
    TEST_CHECK_NEAR(uv.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.u, 1.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.v, 1.0, 1e-6);

    // 防御：非法参数被钳制到至少 1x1
    const Mesh tiny = procedural::makeGrid(0, -3);
    TEST_CHECK(tiny.faceCount() == 1 && tiny.corners.size() == 4);
}

static void testCube()
{
    muftest::beginSection("procedural cube");
    const Mesh c = procedural::makeCube();
    TEST_CHECK(c.faceCount() == 6);
    TEST_CHECK(c.cornerCount() == 24);
    TEST_CHECK(c.vertexCount() == 24);
    TEST_CHECK(c.uvCount() == 24);
    TEST_CHECK(c.triangleCount() == 12);

    double totalUvArea = 0.0;
    bool allQuarter = true;
    for (const Face& f : c.faces) {
        if (f.cornerCount != 4) {
            allQuarter = false;
            continue;
        }
        const Vec2 a = c.uvs[c.corners[f.firstCorner + 0].uv];
        const Vec2 b = c.uvs[c.corners[f.firstCorner + 1].uv];
        const Vec2 d = c.uvs[c.corners[f.firstCorner + 2].uv];
        const Vec2 e = c.uvs[c.corners[f.firstCorner + 3].uv];
        const double area = 0.5 * std::fabs((b.u - a.u) * (d.v - a.v) - (b.v - a.v) * (d.u - a.u))
                          + 0.5 * std::fabs((d.u - a.u) * (e.v - a.v) - (d.v - a.v) * (e.u - a.u));
        totalUvArea += area;
        if (std::fabs(area - 0.0625) > 1e-6) {
            allQuarter = false;
        }
    }
    TEST_CHECK(allQuarter);
    TEST_CHECK_NEAR(totalUvArea, 0.375, 1e-6);

    // 十字展开占 4×3 格（每格 0.25）：U 方向铺满 [0,1]，V 方向为 [0, 0.75]
    const Rect2 uv = c.uvBounds();
    TEST_CHECK_NEAR(uv.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.u, 1.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.v, 0.75, 1e-6);
    TEST_CHECK_NEAR(uv.height(), 0.75, 1e-6);

    // 位置包围盒应为 [-0.5, 0.5]^2
    const Rect2 pb = c.positionBounds();
    TEST_CHECK_NEAR(pb.min.u, -0.5, 1e-6);
    TEST_CHECK_NEAR(pb.max.u, 0.5, 1e-6);
    TEST_CHECK_NEAR(pb.min.v, -0.5, 1e-6);
    TEST_CHECK_NEAR(pb.max.v, 0.5, 1e-6);
}

static void testSphere()
{
    muftest::beginSection("procedural uv sphere 24x12");
    const Mesh s = procedural::makeUVSphere(24, 12);
    TEST_CHECK(s.faceCount() == 288);
    TEST_CHECK(s.cornerCount() == 1152);
    TEST_CHECK(s.uvCount() == 1152); // 每个面角独立 UV，接缝两侧不共享
    TEST_CHECK(s.vertexCount() == 25 * 13);
    TEST_CHECK(s.triangleCount() == 576);

    const Rect2 uv = s.uvBounds();
    TEST_CHECK_NEAR(uv.min.u, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.min.v, 0.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.u, 1.0, 1e-6);
    TEST_CHECK_NEAR(uv.max.v, 1.0, 1e-6);

    bool allIndexValid = true;
    for (const Corner& k : s.corners) {
        if (k.uv >= s.uvCount() || k.vertex >= s.vertexCount()) allIndexValid = false;
    }
    TEST_CHECK(allIndexValid);

    // 钳制检查
    const Mesh tiny = procedural::makeUVSphere(1, 1);
    TEST_CHECK(tiny.faceCount() == 3 * 2);
}

static void testDirtyFlags()
{
    muftest::beginSection("dirty flags");
    const DirtyFlag f = DirtyFlag::Selection | DirtyFlag::Topology;
    TEST_CHECK(hasFlag(f, DirtyFlag::Selection));
    TEST_CHECK(hasFlag(f, DirtyFlag::Topology));
    TEST_CHECK(!hasFlag(f, DirtyFlag::Deleted));
    TEST_CHECK(anyFlag(f));
    TEST_CHECK(!anyFlag(DirtyFlag::None));

    DirtyFlag g = DirtyFlag::Deleted;
    g |= DirtyFlag::Subobject;
    TEST_CHECK(hasFlag(g, DirtyFlag::Deleted) && hasFlag(g, DirtyFlag::Subobject));
    TEST_CHECK((f & DirtyFlag::Topology) == DirtyFlag::Topology);

    // 组合后的任何标记都应可被 hasFlag 命中
    const DirtyFlag all = DirtyFlag::Selection | DirtyFlag::Topology | DirtyFlag::Subobject | DirtyFlag::Deleted | DirtyFlag::Manual;
    TEST_CHECK(hasFlag(all, DirtyFlag::Selection) && hasFlag(all, DirtyFlag::Manual));
}

static void testDebounceGate()
{
    muftest::beginSection("debounce gate");
    DebounceGate gate(120);
    DirtyFlag out = DirtyFlag::None;

    TEST_CHECK(!gate.takeDue(0, out));
    TEST_CHECK(!gate.pending(0));

    // 空标记请求被忽略
    gate.request(DirtyFlag::None, 1000);
    TEST_CHECK(!gate.pending(5000));
    TEST_CHECK(!gate.takeDue(5000, out));

    // 单事件：静默窗口内未到期，到期后恰好放行一次
    gate.request(DirtyFlag::Topology, 1000);
    TEST_CHECK(!gate.pending(1119));
    TEST_CHECK(!gate.takeDue(1119, out));
    TEST_CHECK(gate.pending(1120));
    TEST_CHECK(gate.takeDue(1120, out));
    TEST_CHECK(out == DirtyFlag::Topology);
    out = DirtyFlag::None;
    TEST_CHECK(!gate.takeDue(1300, out));
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::None);

    // 连续事件按位合并，并从最后一次事件重新计时
    gate.request(DirtyFlag::Selection, 2000);
    gate.request(DirtyFlag::Subobject, 2050);
    TEST_CHECK(!gate.pending(2169));
    TEST_CHECK(!gate.takeDue(2169, out));
    TEST_CHECK(gate.takeDue(2170, out));
    TEST_CHECK(out == (DirtyFlag::Selection | DirtyFlag::Subobject));

    // 静默期间若不断有事件，不触发刷新
    gate.request(DirtyFlag::Selection, 3000);
    gate.request(DirtyFlag::Topology, 3100);
    TEST_CHECK(!gate.pending(3130));
    TEST_CHECK(!gate.takeDue(3150, out));
    TEST_CHECK(gate.pending(3220));
    TEST_CHECK(gate.takeDue(3220, out));
    TEST_CHECK(hasFlag(out, DirtyFlag::Selection) && hasFlag(out, DirtyFlag::Topology));

    // 时钟回退保护
    gate.request(DirtyFlag::Manual, 5000);
    TEST_CHECK(!gate.takeDue(4900, out));
    TEST_CHECK(gate.pending(5020));
    TEST_CHECK(gate.takeDue(5020, out));
    TEST_CHECK(out == DirtyFlag::Manual);

    // reset 清空累计状态
    gate.request(DirtyFlag::Deleted, 6000);
    gate.reset();
    TEST_CHECK(!gate.pending(7000));
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::None);

    // 最长合并延迟：拖拽期间连续事件不断重置静默窗口，仍按上限强制放行一次
    DebounceGate dragGate(120);
    dragGate.setMaxDelayMs(180);
    dragGate.request(DirtyFlag::Topology, 8000);
    dragGate.request(DirtyFlag::Topology, 8120); // 静默窗口被重置，但首次事件仍是 8000
    TEST_CHECK(!dragGate.takeDue(8179, out));
    TEST_CHECK(dragGate.pending(8180));
    TEST_CHECK(dragGate.takeDue(8180, out));
    TEST_CHECK(out == DirtyFlag::Topology);
    // 放行后下一轮重新从首次事件计时
    dragGate.request(DirtyFlag::Selection, 8200);
    TEST_CHECK(!dragGate.takeDue(8290, out));
    TEST_CHECK(dragGate.takeDue(8380, out));
    TEST_CHECK(out == DirtyFlag::Selection);
    // reset 同时清空首次事件基准
    dragGate.request(DirtyFlag::Manual, 8500);
    dragGate.reset();
    dragGate.request(DirtyFlag::Manual, 9000);
    TEST_CHECK(!dragGate.takeDue(9090, out));
    TEST_CHECK(dragGate.takeDue(9120, out)); // 重置后静默窗口从 9000 重新计时
}

static void testExclusiveSyncAndDeferredPolicy()
{
    muftest::beginSection("exclusive sync echo discard and deferred policy");

    // 1) 自身写回成功路径：丢弃 exclusive 期间的 MappingChanged/TopologyChanged 回声，120ms 后不触发回拉
    DebounceGate gate(120);
    ExclusiveSyncState ex;
    DirtyFlag out = DirtyFlag::None;

    ex.begin();
    TEST_CHECK(ex.isExclusive());
    TEST_CHECK(!ex.markDirty(DirtyFlag::Topology, gate, 100));
    TEST_CHECK(ex.pendingAfterExclusive() == DirtyFlag::Topology);
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::None);
    TEST_CHECK(!ex.end(true, gate, 110));
    TEST_CHECK(!ex.isExclusive());
    TEST_CHECK(ex.pendingAfterExclusive() == DirtyFlag::None);
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::None);
    TEST_CHECK(!gate.takeDue(230, out)); // 120ms 后无回拉

    // 2) 嵌套 exclusive（如 onPanelEdit 内嵌套 persistUvMarkersToNode）：内层不提前放行，外层丢弃
    ex.begin();
    ex.begin();
    TEST_CHECK(ex.depth() == 2);
    TEST_CHECK(!ex.markDirty(DirtyFlag::Topology, gate, 300));
    TEST_CHECK(!ex.end(true, gate, 305));
    TEST_CHECK(ex.depth() == 1);
    TEST_CHECK(!ex.end(true, gate, 310));
    TEST_CHECK(ex.depth() == 0);
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::None);
    TEST_CHECK(!gate.takeDue(500, out));

    // 3) 写回失败路径（discardPending=false）：挂起脏标记送入 gate，120ms 后触发回退刷新
    ex.begin();
    TEST_CHECK(!ex.markDirty(DirtyFlag::Topology, gate, 600));
    TEST_CHECK(ex.end(false, gate, 610));
    TEST_CHECK(gate.pendingFlags() == DirtyFlag::Topology);
    TEST_CHECK(!gate.takeDue(729, out));
    TEST_CHECK(gate.takeDue(730, out));
    TEST_CHECK(out == DirtyFlag::Topology);

    // 4) exclusive 外真实外部事件（例如 Ctrl+Z 撤销触发 requestGlobalRefresh）：正常生效
    TEST_CHECK(ex.markDirty(DirtyFlag::Manual, gate, 800));
    TEST_CHECK(gate.takeDue(920, out));
    TEST_CHECK(out == DirtyFlag::Manual);

    // 5) 交互期间延迟同步决策
    using muvmax::DeferredSyncAction;
    using muvmax::decideDeferredSyncAction;
    TEST_CHECK(decideDeferredSyncAction(false, true, false, true, 100, true, 100) == DeferredSyncAction::None);
    TEST_CHECK(decideDeferredSyncAction(true, true, true, true, 200, true, 100) == DeferredSyncAction::SkipStaleCommit);
    TEST_CHECK(decideDeferredSyncAction(true, true, false, true, 100, true, 100) == DeferredSyncAction::SkipIdentical);
    TEST_CHECK(decideDeferredSyncAction(true, true, false, true, 100, true, 300) == DeferredSyncAction::Apply);
    TEST_CHECK(decideDeferredSyncAction(true, false, true, true, 200, true, 100) == DeferredSyncAction::Apply);

    // 6) 锁定模型 UV（Lock UV）状态机测试
    using muvmax::LockSyncDecision;
    using muvmax::LockUvState;
    LockUvState lock;
    TEST_CHECK(!lock.locked);
    TEST_CHECK(!lock.hasTarget());
    TEST_CHECK(!lock.lockSingle(0));
    TEST_CHECK(!lock.locked);
    TEST_CHECK(lock.decideSync(false, false, 0, {}, false) == LockSyncDecision::PassThrough);

    // 单对象锁定：空选区 / 切到其他对象均保留快照，同对象允许刷新，节点删除后自动解锁
    TEST_CHECK(lock.lockSingle(1001));
    TEST_CHECK(lock.locked && lock.hasTarget() && !lock.merged);
    TEST_CHECK(lock.decideSync(false, false, 0, {}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, false, 2002, {}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, true, 1001, {1001, 2002}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, false, 1001, {}, true) == LockSyncDecision::RefreshLocked);
    TEST_CHECK(lock.decideSync(false, false, 0, {}, false) == LockSyncDecision::UnlockAndSync);
    TEST_CHECK(lock.decideSync(true, false, 1001, {}, false) == LockSyncDecision::UnlockAndSync);

    // 多物体合并锁定：顺序无关匹配，取消选择 / 子集切换均忽略，目标存活失效自动解锁
    TEST_CHECK(!lock.lockMerged({0, 0}));
    TEST_CHECK(lock.lockMerged({3001, 3002}));
    TEST_CHECK(lock.locked && lock.merged && lock.mergedHandles.size() == 2);
    TEST_CHECK(lock.decideSync(false, false, 0, {}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, false, 3001, {}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, true, 3002, {3002, 3001}, true) == LockSyncDecision::RefreshLocked);
    TEST_CHECK(lock.decideSync(true, true, 3001, {3001, 3003}, true) == LockSyncDecision::IgnoreSelection);
    TEST_CHECK(lock.decideSync(true, true, 3001, {3001, 3002}, false) == LockSyncDecision::UnlockAndSync);

    // 手动解锁后立即恢复 PassThrough
    lock.unlock();
    TEST_CHECK(!lock.locked && !lock.hasTarget());
    TEST_CHECK(lock.decideSync(false, false, 0, {}, false) == LockSyncDecision::PassThrough);
    TEST_CHECK(lock.decideSync(true, false, 9999, {}, true) == LockSyncDecision::PassThrough);
}

static void testUvEdit()
{
    muftest::beginSection("uv channel edit record");
    const std::vector<Vec2> src = {Vec2{0.0f, 0.0f}, Vec2{0.5f, 0.25f}, Vec2{1.0f, 1.0f}};

    const UvChannelEdit off = UvChannelEdit::offset(src, Vec2{0.1f, -0.2f}, 2);
    TEST_CHECK(off.channel == 2);
    TEST_CHECK(off.consistent());
    TEST_CHECK(!off.empty());
    TEST_CHECK(off.changedCount() == 3);
    TEST_CHECK(off.before == src);
    TEST_CHECK_NEAR(off.after[1].u, 0.6, 1e-6);
    TEST_CHECK_NEAR(off.after[1].v, 0.05, 1e-6);

    std::vector<Vec2> target = off.after;
    TEST_CHECK(off.applyBefore(target));
    TEST_CHECK_NEAR(target[0].u, 0.0, 1e-6);
    TEST_CHECK_NEAR(target[1].v, 0.25, 1e-6);
    TEST_CHECK(off.applyAfter(target));
    TEST_CHECK_NEAR(target[2].u, 1.1, 1e-6);
    TEST_CHECK_NEAR(target[2].v, 0.8, 1e-6);

    // 零偏移 = 无变更
    const UvChannelEdit zero = UvChannelEdit::offset(src, Vec2{0.0f, 0.0f});
    TEST_CHECK(zero.channel == 1);
    TEST_CHECK(zero.consistent());
    TEST_CHECK(zero.empty());
    TEST_CHECK(zero.changedCount() == 0);

    // 缩放：绕 (0.5, 0.5) 放大 2 倍
    const UvChannelEdit sc = UvChannelEdit::scale(src, Vec2{0.5f, 0.5f}, 2.0f);
    TEST_CHECK(sc.changedCount() == 3);
    TEST_CHECK_NEAR(sc.after[0].u, -0.5, 1e-6);
    TEST_CHECK_NEAR(sc.after[0].v, -0.5, 1e-6);
    TEST_CHECK_NEAR(sc.after[1].u, 0.5, 1e-6);
    TEST_CHECK_NEAR(sc.after[1].v, 0.0, 1e-6);
    TEST_CHECK_NEAR(sc.after[2].u, 1.5, 1e-6);
    TEST_CHECK_NEAR(sc.after[2].v, 1.5, 1e-6);

    // 长度不一致防御
    std::vector<Vec2> shortTarget = {Vec2{0.0f, 0.0f}};
    TEST_CHECK(!off.applyAfter(shortTarget));
    TEST_CHECK(!off.applyBefore(shortTarget));
    TEST_CHECK(shortTarget.size() == 1);
    UvChannelEdit bad;
    bad.before = src;
    bad.after = {Vec2{0.0f, 0.0f}};
    TEST_CHECK(!bad.consistent());
    TEST_CHECK(bad.empty());
    TEST_CHECK(bad.changedCount() == 0);
}

// ---------------- Phase 3：渲染缓冲布局 / 局部同步 / 拉伸热力 / 程序化贴图 ----------------

static void testRenderBuffersGrid()
{
    muftest::beginSection("render buffers: grid");
    const muv::Mesh grid = muv::procedural::makeGrid(2, 2);
    const muv::RenderBuffers rb = muv::buildRenderBuffers(grid);

    TEST_CHECK(rb.uvVertexCount() == grid.uvCount());
    TEST_CHECK(rb.vertexPositions.size() == grid.uvCount() * 2);
    TEST_CHECK(rb.fillTriangleCount() == 8);
    TEST_CHECK(rb.fillIndices.size() == 24);
    TEST_CHECK(rb.edgeCount() == 12); // 2×2 网格共 12 条 UV 边
    TEST_CHECK(rb.seamCount() == 0);
    TEST_CHECK(rb.totalEdgeCount() == 12);

    bool posOk = true;
    for (std::size_t i = 0; i < grid.uvCount(); ++i) {
        if (rb.vertexPositions[i * 2] != grid.uvs[i].u || rb.vertexPositions[i * 2 + 1] != grid.uvs[i].v) {
            posOk = false;
            break;
        }
    }
    TEST_CHECK(posOk);

    bool idxOk = true;
    for (const std::uint32_t i : rb.fillIndices) {
        if (i >= grid.uvCount()) idxOk = false;
    }
    for (const std::uint32_t i : rb.edgeIndices) {
        if (i >= grid.uvCount()) idxOk = false;
    }
    TEST_CHECK(idxOk);

    // 空网格 / 无面的网格应得到空缓冲而不崩溃
    muv::Mesh empty;
    const muv::RenderBuffers emptyRb = muv::buildRenderBuffers(empty);
    TEST_CHECK(emptyRb.vertexPositions.empty());
    TEST_CHECK(emptyRb.fillIndices.empty());
    TEST_CHECK(emptyRb.edgeIndices.empty());
    TEST_CHECK(emptyRb.seamIndices.empty());
    TEST_CHECK(emptyRb.totalEdgeCount() == 0);
}

static muv::Mesh weldTestMesh(muv::Mesh m)
{
    auto q = [](float v) -> std::int64_t {
        return static_cast<std::int64_t>(std::llround(static_cast<double>(v) * 100000.0));
    };
    struct Key3 {
        std::int64_t x, y, z;
        bool operator==(const Key3& o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct Key3Hash {
        std::size_t operator()(const Key3& k) const noexcept
        {
            return static_cast<std::size_t>(k.x * 73856093ll ^ k.y * 19349663ll ^ k.z * 83492791ll);
        }
    };
    struct Key2 {
        std::int64_t u, v;
        bool operator==(const Key2& o) const { return u == o.u && v == o.v; }
    };
    struct Key2Hash {
        std::size_t operator()(const Key2& k) const noexcept
        {
            return static_cast<std::size_t>(k.u * 73856093ll ^ k.v * 19349663ll);
        }
    };

    std::unordered_map<Key3, std::uint32_t, Key3Hash> posMap;
    std::vector<muv::Vec3> newPos;
    std::vector<std::uint32_t> posRemap(m.positions.size(), 0);
    for (std::size_t i = 0; i < m.positions.size(); ++i) {
        const Key3 k{q(m.positions[i].x), q(m.positions[i].y), q(m.positions[i].z)};
        auto it = posMap.find(k);
        if (it == posMap.end()) {
            const std::uint32_t id = static_cast<std::uint32_t>(newPos.size());
            newPos.push_back(m.positions[i]);
            posMap.emplace(k, id);
            posRemap[i] = id;
        } else {
            posRemap[i] = it->second;
        }
    }

    std::unordered_map<Key2, std::uint32_t, Key2Hash> uvMap;
    std::vector<muv::Vec2> newUvs;
    std::vector<std::uint32_t> uvRemap(m.uvs.size(), 0);
    for (std::size_t i = 0; i < m.uvs.size(); ++i) {
        const Key2 k{q(m.uvs[i].u), q(m.uvs[i].v)};
        auto it = uvMap.find(k);
        if (it == uvMap.end()) {
            const std::uint32_t id = static_cast<std::uint32_t>(newUvs.size());
            newUvs.push_back(m.uvs[i]);
            uvMap.emplace(k, id);
            uvRemap[i] = id;
        } else {
            uvRemap[i] = it->second;
        }
    }

    for (muv::Corner& c : m.corners) {
        if (c.vertex < posRemap.size()) c.vertex = posRemap[c.vertex];
        if (c.uv < uvRemap.size()) c.uv = uvRemap[c.uv];
    }
    m.positions = std::move(newPos);
    m.uvs = std::move(newUvs);
    return m;
}

static void testRenderBuffersSeams()
{
    muftest::beginSection("render buffers: seams");
    // 立方体十字展开：5 条展开内部共享边（普通边），7 条被切开的 3D 棱各产生 2 条视觉接缝边（共 14）
    const muv::Mesh cube = weldTestMesh(muv::procedural::makeCube());
    const muv::RenderBuffers cb = muv::buildRenderBuffers(cube);
    TEST_CHECK(cb.uvVertexCount() == cube.uvCount());
    TEST_CHECK(cb.fillTriangleCount() == 12);
    TEST_CHECK(cb.fillIndices.size() == 36);
    TEST_CHECK(cb.edgeCount() == 5);
    TEST_CHECK(cb.seamCount() == 14);
    TEST_CHECK(cb.totalEdgeCount() == 19);

    bool idxOk = true;
    for (const std::uint32_t i : cb.edgeIndices) {
        if (i >= cube.uvCount()) idxOk = false;
    }
    for (const std::uint32_t i : cb.seamIndices) {
        if (i >= cube.uvCount()) idxOk = false;
    }
    TEST_CHECK(idxOk);

    // UV 球：1 条经线被切开 → 顶部/底部的接缝列各产生 rings 条视觉接缝边（24×12 → 24 条）
    const muv::Mesh sphere = weldTestMesh(muv::procedural::makeUVSphere(24, 12));
    const muv::RenderBuffers sb = muv::buildRenderBuffers(sphere);
    TEST_CHECK(sb.uvVertexCount() == sphere.uvCount());
    TEST_CHECK(sb.fillTriangleCount() == 24 * 12 * 2);
    TEST_CHECK(sb.fillIndices.size() == 24 * 12 * 2 * 3);
    TEST_CHECK(sb.seamCount() == 24);
    TEST_CHECK(sb.edgeCount() == 588);
    TEST_CHECK(sb.totalEdgeCount() == 612);
}

static void testRenderBuffersScale()
{
    muftest::beginSection("render buffers: 100x100 grid");
    const muv::Mesh grid = muv::procedural::makeGrid(100, 100);
    const muv::RenderBuffers rb = muv::buildRenderBuffers(grid);
    TEST_CHECK(rb.uvVertexCount() == 101 * 101);
    TEST_CHECK(rb.fillTriangleCount() == 100 * 100 * 2);
    TEST_CHECK(rb.fillIndices.size() == 100 * 100 * 2 * 3);
    TEST_CHECK(rb.edgeCount() == 101 * 100 * 2);
    TEST_CHECK(rb.seamCount() == 0);

    bool idxOk = true;
    for (const std::uint32_t i : rb.fillIndices) {
        if (i >= rb.uvVertexCount()) idxOk = false;
    }
    for (const std::uint32_t i : rb.edgeIndices) {
        if (i >= rb.uvVertexCount()) idxOk = false;
    }
    TEST_CHECK(idxOk);
}

static void testRenderBuffersHighDensityNoFalseSeams()
{
    muftest::beginSection("render buffers: high density no false seams");
    // 1) 40 万面量级高密度网格（450x450 = 405,000 三角面）：内部共享边不得误标为 seam
    const muv::Mesh hi = muv::procedural::makeGrid(450, 450);
    const muv::RenderBuffers hiRb = muv::buildRenderBuffers(hi);
    TEST_CHECK(hiRb.fillTriangleCount() == 450u * 450u * 2u);
    TEST_CHECK(hiRb.edgeCount() == 451u * 450u * 2u);
    TEST_CHECK(hiRb.seamCount() == 0);

    // 2) 非均匀极密区域（局部边长远小于包围盒对角线 1e-4）：过去粗量化碰撞会把普通内部边误判为 seam
    muv::Mesh dense = muv::procedural::makeGrid(10, 10);
    for (std::size_t i = 0; i < dense.positions.size(); ++i) {
        const std::size_t r = i / 11;
        const std::size_t c = i % 11;
        const float x = (c == 10) ? 100.0f : static_cast<float>(c) * 1e-4f;
        const float y = (r == 10) ? 100.0f : static_cast<float>(r) * 1e-4f;
        dense.positions[i] = muv::Vec3{x, y, 0.0f};
        dense.uvs[i] = muv::Vec2{x * 0.01f, y * 0.01f};
    }
    const muv::RenderBuffers denseRb = muv::buildRenderBuffers(dense);
    TEST_CHECK(denseRb.edgeCount() == 11u * 10u * 2u);
    TEST_CHECK(denseRb.seamCount() == 0);
}

static void testSyncVertexPositions()
{
    muftest::beginSection("sync vertex positions (glBufferSubData range)");
    muv::Mesh grid = muv::procedural::makeGrid(3, 3);
    muv::RenderBuffers rb = muv::buildRenderBuffers(grid);

    // 无变化
    std::vector<std::uint32_t> none;
    TEST_CHECK(!muv::syncVertexPositions(rb, grid.uvs, none).changed);

    std::vector<std::uint32_t> all;
    for (std::uint32_t i = 0; i < grid.uvCount(); ++i) {
        all.push_back(i);
    }
    const muv::VertexUpdate same = muv::syncVertexPositions(rb, grid.uvs, all);
    TEST_CHECK(!same.changed);
    TEST_CHECK(same.count == 0);
    TEST_CHECK(same.rangeCount() == 0);

    // 同时移动顶点 4 与 8（含一个越界索引）：脏区间应为 [4, 8]，实际变更 2 个
    grid.uvs[4] = muv::Vec2{0.61f, 0.39f};
    grid.uvs[8] = muv::Vec2{0.77f, 0.88f};
    const muv::VertexUpdate upd = muv::syncVertexPositions(rb, grid.uvs, {4, 8, 9999});
    TEST_CHECK(upd.changed);
    TEST_CHECK(upd.first == 4);
    TEST_CHECK(upd.last == 8);
    TEST_CHECK(upd.count == 2);
    TEST_CHECK(upd.rangeCount() == 5);
    TEST_CHECK_NEAR(rb.vertexPositions[4 * 2], 0.61, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[4 * 2 + 1], 0.39, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[8 * 2], 0.77, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[8 * 2 + 1], 0.88, 1e-6);
    // 未指定的顶点保持原值
    TEST_CHECK_NEAR(rb.vertexPositions[5 * 2], grid.uvs[5].u, 1e-6);

    // 再次同步同一批索引：无变更
    TEST_CHECK(!muv::syncVertexPositions(rb, grid.uvs, {4, 8}).changed);

    // 单顶点更新
    grid.uvs[2] = muv::Vec2{0.12f, 0.34f};
    const muv::VertexUpdate single = muv::syncVertexPositions(rb, grid.uvs, {2});
    TEST_CHECK(single.changed);
    TEST_CHECK(single.first == 2 && single.last == 2);
    TEST_CHECK(single.count == 1);

    // 连续区间刷新 [0, 2]
    grid.uvs[0] = muv::Vec2{0.11f, 0.0f};
    grid.uvs[1] = muv::Vec2{0.22f, 0.0f};
    grid.uvs[2] = muv::Vec2{0.33f, 0.0f};
    const muv::VertexUpdate rng = muv::syncVertexPositionsRange(rb, grid.uvs, 0, 2);
    TEST_CHECK(rng.changed);
    TEST_CHECK(rng.first == 0 && rng.last == 2);
    TEST_CHECK(rng.count == 3);
    TEST_CHECK_NEAR(rb.vertexPositions[0], 0.11, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[2], 0.22, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[4], 0.33, 1e-6);

    // 越界/倒置区间防御
    TEST_CHECK(!muv::syncVertexPositionsRange(rb, grid.uvs, 5, 2).changed);
    TEST_CHECK(!muv::syncVertexPositionsRange(rb, grid.uvs, 9999, 10000).changed);

    // 单点写入
    TEST_CHECK(muv::updateVertexPosition(rb, 7, muv::Vec2{0.7f, 0.7f}));
    TEST_CHECK(!muv::updateVertexPosition(rb, 9999, muv::Vec2{0.0f, 0.0f}));
    TEST_CHECK_NEAR(rb.vertexPositions[7 * 2], 0.7, 1e-6);
    TEST_CHECK_NEAR(rb.vertexPositions[7 * 2 + 1], 0.7, 1e-6);
}

static void testRenderBuffersSelectionPartition()
{
    muftest::beginSection("render buffers: selection partition (no cross-bleed)");

    // 1) 相邻两面（2×1 网格，共用 2 个 UV 顶点与 1 条共享边）：仅选面 0
    const muv::Mesh twoQuads = muv::procedural::makeGrid(2, 1);
    const muv::RenderBuffers rb = muv::buildRenderBuffers(twoQuads);
    TEST_CHECK(rb.fillTriangleFaces.size() == rb.fillTriangleCount());
    TEST_CHECK(rb.fillTriangleCount() == 4);
    TEST_CHECK(rb.edgeCount() == 7);

    muv::UvTopology topo;
    topo.build(twoQuads);
    muv::Selection sel;
    sel.mode = muv::SelMode::Face;
    muv::resetSelection(twoQuads, topo, sel);
    sel.faces[0] = 1;
    muv::syncSelectionMasks(twoQuads, topo, sel);

    const muv::SelectionRenderBatches faceBatches =
        muv::partitionRenderBuffersBySelection(rb, topo, sel);
    // 仅面 0 的 2 个三角形进入选中段；相邻未选中面 1 的 2 个三角形完全留在未选中段
    TEST_CHECK(faceBatches.fillSelectedCount == 6);
    TEST_CHECK(faceBatches.fillUnselectedCount == 6);
    TEST_CHECK(faceBatches.fillIndices.size() == 12);
    // 仅面 0 的 4 条边进入选中段；面 1 的其余 3 条边（即使与面 0 共用顶点）完全留在未选中段
    TEST_CHECK(faceBatches.edgeSelectedCount == 8);
    TEST_CHECK(faceBatches.edgeUnselectedCount == 6);
    TEST_CHECK(faceBatches.edgeIndices.size() == 14);
    for (std::size_t i = 0; i < faceBatches.edgeUnselectedCount; i += 2) {
        const std::uint32_t e = topo.findEdge(faceBatches.edgeIndices[i], faceBatches.edgeIndices[i + 1]);
        TEST_CHECK(e != muv::kInvalidIndex);
        bool touchesFace0 = false;
        for (const std::uint32_t f : topo.edge(e).faces) {
            if (f == 0) touchesFace0 = true;
        }
        TEST_CHECK(!touchesFace0);
    }

    // 2) 孤岛模式：同样按每个面自身状态拆分，不向未选中面溢出
    sel.mode = muv::SelMode::Island;
    const muv::SelectionRenderBatches islandBatches =
        muv::partitionRenderBuffersBySelection(rb, topo, sel);
    TEST_CHECK(islandBatches.fillSelectedCount == 6);
    TEST_CHECK(islandBatches.fillUnselectedCount == 6);
    TEST_CHECK(islandBatches.edgeSelectedCount == 8);
    TEST_CHECK(islandBatches.edgeUnselectedCount == 6);

    // 3) 边模式：仅选中两面共享的中间边，面填充全部未选中，相邻未选中边不进入选中段
    std::uint32_t sharedEdge = muv::kInvalidIndex;
    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
        if (topo.edge(e).faces.size() == 2) {
            sharedEdge = e;
            break;
        }
    }
    TEST_CHECK(sharedEdge != muv::kInvalidIndex);
    sel.mode = muv::SelMode::Edge;
    muv::resetSelection(twoQuads, topo, sel);
    sel.edges[sharedEdge] = 1;
    muv::syncSelectionMasks(twoQuads, topo, sel);

    const muv::SelectionRenderBatches edgeBatches =
        muv::partitionRenderBuffersBySelection(rb, topo, sel);
    TEST_CHECK(edgeBatches.fillSelectedCount == 0);
    TEST_CHECK(edgeBatches.fillUnselectedCount == 12);
    TEST_CHECK(edgeBatches.edgeSelectedCount == 2);
    TEST_CHECK(edgeBatches.edgeUnselectedCount == 12);
    TEST_CHECK(topo.findEdge(edgeBatches.edgeIndices[edgeBatches.edgeUnselectedCount],
                             edgeBatches.edgeIndices[edgeBatches.edgeUnselectedCount + 1]) == sharedEdge);

    // 4) 顶点模式：所有面/边归入未选中段（保持既有顶点选中绘制行为不变）
    sel.mode = muv::SelMode::Vertex;
    muv::resetSelection(twoQuads, topo, sel);
    sel.verts[0] = 1;
    muv::syncSelectionMasks(twoQuads, topo, sel);
    const muv::SelectionRenderBatches vertBatches =
        muv::partitionRenderBuffersBySelection(rb, topo, sel);
    TEST_CHECK(vertBatches.fillSelectedCount == 0);
    TEST_CHECK(vertBatches.fillUnselectedCount == 12);
    TEST_CHECK(vertBatches.edgeSelectedCount == 0);
    TEST_CHECK(vertBatches.edgeUnselectedCount == 14);

    // 5) 含接缝边的焊接网格（UV 球）：面模式下仅选接缝旁 1 个面，相邻未选中接缝边不串色
    const muv::Mesh sphere = weldTestMesh(muv::procedural::makeUVSphere(6, 4));
    const muv::RenderBuffers sphereRb = muv::buildRenderBuffers(sphere);
    muv::UvTopology sphereTopo;
    sphereTopo.build(sphere);
    muv::Selection sphereSel;
    sphereSel.mode = muv::SelMode::Face;
    muv::resetSelection(sphere, sphereTopo, sphereSel);
    sphereSel.faces[0] = 1;
    muv::syncSelectionMasks(sphere, sphereTopo, sphereSel);

    const muv::SelectionRenderBatches sphereBatches =
        muv::partitionRenderBuffersBySelection(sphereRb, sphereTopo, sphereSel);
    TEST_CHECK(sphereBatches.fillSelectedCount == 6);
    TEST_CHECK(sphereBatches.fillUnselectedCount == sphereRb.fillIndices.size() - 6);
    // 面 0 位于经线接缝旁：自身有 1 条接缝边 + 3 条普通边；其余接缝边（含与面 0 共用顶点的相邻接缝边）全部留在未选中段
    TEST_CHECK(sphereBatches.seamSelectedCount == 2);
    TEST_CHECK(sphereBatches.seamUnselectedCount == sphereRb.seamIndices.size() - 2);
    TEST_CHECK(sphereBatches.edgeSelectedCount == 6);
    TEST_CHECK(sphereBatches.edgeUnselectedCount == sphereRb.edgeIndices.size() - 6);

    // 6) 连续切换选区回归：同一网格（2×2 共 4 面）连续执行 选面 A → 改选面 B → 多选面 A+B → 全不选
    const muv::Mesh grid2 = muv::procedural::makeGrid(2, 2);
    const muv::RenderBuffers gridRb = muv::buildRenderBuffers(grid2);
    muv::UvTopology gridTopo;
    gridTopo.build(grid2);
    muv::Selection seqSel;
    seqSel.mode = muv::SelMode::Face;
    muv::resetSelection(grid2, gridTopo, seqSel);

    auto faceUvSet = [&](std::uint32_t f) {
        std::vector<std::uint32_t> uvs;
        const muv::Face& face = grid2.faces[f];
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            uvs.push_back(grid2.corners[face.firstCorner + k].uv);
        }
        return uvs;
    };
    auto triBelongsToFace = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t f) {
        const std::vector<std::uint32_t> uvs = faceUvSet(f);
        auto has = [&](std::uint32_t v) { return std::find(uvs.begin(), uvs.end(), v) != uvs.end(); };
        return has(a) && has(b) && has(c);
    };

    // 6a) 选面 A (0)
    seqSel.faces[0] = 1;
    muv::syncSelectionMasks(grid2, gridTopo, seqSel);
    const muv::SelectionRenderBatches bA = muv::partitionRenderBuffersBySelection(gridRb, gridTopo, seqSel);
    TEST_CHECK(bA.fillSelectedCount == 6 && bA.fillUnselectedCount == 18);
    TEST_CHECK(bA.edgeSelectedCount == 8 && bA.edgeUnselectedCount == 16);
    for (std::size_t i = bA.fillUnselectedCount; i + 2 < bA.fillIndices.size(); i += 3) {
        TEST_CHECK(triBelongsToFace(bA.fillIndices[i], bA.fillIndices[i + 1], bA.fillIndices[i + 2], 0));
    }
    for (std::size_t i = 0; i + 2 < bA.fillUnselectedCount; i += 3) {
        TEST_CHECK(!triBelongsToFace(bA.fillIndices[i], bA.fillIndices[i + 1], bA.fillIndices[i + 2], 0));
    }

    // 6b) 改选面 B (1)
    muv::clearSelection(seqSel);
    seqSel.faces[1] = 1;
    muv::syncSelectionMasks(grid2, gridTopo, seqSel);
    const muv::SelectionRenderBatches bB = muv::partitionRenderBuffersBySelection(gridRb, gridTopo, seqSel);
    TEST_CHECK(bB.fillSelectedCount == 6 && bB.fillUnselectedCount == 18);
    TEST_CHECK(bB.edgeSelectedCount == 8 && bB.edgeUnselectedCount == 16);
    for (std::size_t i = bB.fillUnselectedCount; i + 2 < bB.fillIndices.size(); i += 3) {
        TEST_CHECK(triBelongsToFace(bB.fillIndices[i], bB.fillIndices[i + 1], bB.fillIndices[i + 2], 1));
        TEST_CHECK(!triBelongsToFace(bB.fillIndices[i], bB.fillIndices[i + 1], bB.fillIndices[i + 2], 0));
    }

    // 6c) 多选面 A + B (0, 1)
    seqSel.faces[0] = 1;
    seqSel.faces[1] = 1;
    muv::syncSelectionMasks(grid2, gridTopo, seqSel);
    const muv::SelectionRenderBatches bAB = muv::partitionRenderBuffersBySelection(gridRb, gridTopo, seqSel);
    TEST_CHECK(bAB.fillSelectedCount == 12 && bAB.fillUnselectedCount == 12);
    TEST_CHECK(bAB.edgeSelectedCount == 14 && bAB.edgeUnselectedCount == 10);
    for (std::size_t i = bAB.fillUnselectedCount; i + 2 < bAB.fillIndices.size(); i += 3) {
        const bool ok = triBelongsToFace(bAB.fillIndices[i], bAB.fillIndices[i + 1], bAB.fillIndices[i + 2], 0)
                     || triBelongsToFace(bAB.fillIndices[i], bAB.fillIndices[i + 1], bAB.fillIndices[i + 2], 1);
        TEST_CHECK(ok);
    }

    // 6d) 全不选
    muv::clearSelection(seqSel);
    muv::syncSelectionMasks(grid2, gridTopo, seqSel);
    const muv::SelectionRenderBatches bNone = muv::partitionRenderBuffersBySelection(gridRb, gridTopo, seqSel);
    TEST_CHECK(bNone.fillSelectedCount == 0 && bNone.fillUnselectedCount == 24);
    TEST_CHECK(bNone.edgeSelectedCount == 0 && bNone.edgeUnselectedCount == 24);
}

static void testDistortion()
{
    muftest::beginSection("distortion field");

    // 平面网格：3D 与 UV 完全一致 → 全局面积比 1，面积/角度热力均为 0
    const muv::Mesh grid = muv::procedural::makeGrid(8, 8);
    const muv::DistortionField gf = muv::computeDistortion(grid);
    TEST_CHECK(gf.areaHeat.size() == grid.uvCount());
    TEST_CHECK(gf.angleHeat.size() == grid.uvCount());
    TEST_CHECK(gf.triangles == 8 * 8 * 2);
    TEST_CHECK(gf.degenerateTriangles == 0);
    TEST_CHECK_NEAR(gf.globalScale, 1.0, 1e-4);
    float maxArea = 0.0f;
    float maxAngle = 0.0f;
    for (std::size_t i = 0; i < gf.areaHeat.size(); ++i) {
        maxArea = std::max(maxArea, std::fabs(gf.areaHeat[i]));
        maxAngle = std::max(maxAngle, std::fabs(gf.angleHeat[i]));
    }
    TEST_CHECK(maxArea < 1e-4);
    TEST_CHECK(maxAngle < 1e-4);

    // 立方体：六个面均匀缩放（UV 0.25² / 3D 1）→ 归一化后热力为 0
    const muv::Mesh cube = muv::procedural::makeCube();
    const muv::DistortionField cf = muv::computeDistortion(cube);
    TEST_CHECK(cf.triangles == 12);
    TEST_CHECK_NEAR(cf.globalScale, 0.0625, 1e-5);
    float cubeMaxArea = 0.0f;
    float cubeMaxAngle = 0.0f;
    for (std::size_t i = 0; i < cf.areaHeat.size(); ++i) {
        cubeMaxArea = std::max(cubeMaxArea, std::fabs(cf.areaHeat[i]));
        cubeMaxAngle = std::max(cubeMaxAngle, std::fabs(cf.angleHeat[i]));
    }
    TEST_CHECK(cubeMaxArea < 1e-3);
    TEST_CHECK(cubeMaxAngle < 1e-3);

    // 两块等大的 3D 面片：A 的 UV 面积与 3D 相同，B 的 UV 面积放大 4 倍
    // 全局比 = (1 + 4) / (1 + 1) = 2.5 → A: log2(0.4) 压缩（蓝），B: log2(1.6) 拉伸（红）
    muv::Mesh two;
    two.addPolygon({muv::Vec3{0, 0, 0}, muv::Vec3{1, 0, 0}, muv::Vec3{1, 1, 0}, muv::Vec3{0, 1, 0}},
                   {muv::Vec2{0, 0}, muv::Vec2{1, 0}, muv::Vec2{1, 1}, muv::Vec2{0, 1}});
    two.addPolygon({muv::Vec3{2, 0, 0}, muv::Vec3{3, 0, 0}, muv::Vec3{3, 1, 0}, muv::Vec3{2, 1, 0}},
                   {muv::Vec2{0, 0}, muv::Vec2{2, 0}, muv::Vec2{2, 2}, muv::Vec2{0, 2}});
    const muv::DistortionField tf = muv::computeDistortion(two);
    TEST_CHECK(tf.triangles == 4);
    TEST_CHECK_NEAR(tf.globalScale, 2.5, 1e-6);
    const float logA = std::log2(0.4f);
    const float logB = std::log2(1.6f);
    for (int i = 0; i < 4; ++i) {
        TEST_CHECK_NEAR(tf.areaHeat[static_cast<std::size_t>(i)], logA, 1e-5);
        TEST_CHECK_NEAR(tf.angleHeat[static_cast<std::size_t>(i)], 0.0, 1e-5);
    }
    for (int i = 4; i < 8; ++i) {
        TEST_CHECK_NEAR(tf.areaHeat[static_cast<std::size_t>(i)], logB, 1e-5);
        TEST_CHECK_NEAR(tf.angleHeat[static_cast<std::size_t>(i)], 0.0, 1e-5);
    }

    // 非均匀拉伸（仅在 U 方向拉长 2 倍）：面积被全局比归一后为 0，但角度发生变形
    muv::Mesh skewed;
    skewed.addPolygon({muv::Vec3{0, 0, 0}, muv::Vec3{1, 0, 0}, muv::Vec3{1, 1, 0}, muv::Vec3{0, 1, 0}},
                      {muv::Vec2{0, 0}, muv::Vec2{2, 0}, muv::Vec2{2, 1}, muv::Vec2{0, 1}});
    const muv::DistortionField sf = muv::computeDistortion(skewed);
    TEST_CHECK(sf.triangles == 2);
    for (std::size_t i = 0; i < sf.areaHeat.size(); ++i) {
        TEST_CHECK_NEAR(sf.areaHeat[i], 0.0, 1e-4);
    }
    const float expectDev = (0.785398163f - 0.463647609f) / 1.570796327f; // 0.2048
    TEST_CHECK_NEAR(sf.angleHeat[0], expectDev, 1e-4);
    TEST_CHECK_NEAR(sf.angleHeat[1], 0.0, 1e-4);
    TEST_CHECK_NEAR(sf.angleHeat[2], expectDev, 1e-4);
    TEST_CHECK_NEAR(sf.angleHeat[3], 0.0, 1e-4);

    // UV 面积坍缩为 0：面积热力取压缩下界 -2，角度失真取 1
    muv::Mesh collapsed;
    collapsed.addPolygon({muv::Vec3{0, 0, 0}, muv::Vec3{1, 0, 0}, muv::Vec3{0, 1, 0}},
                         {muv::Vec2{0.5f, 0.5f}, muv::Vec2{0.5f, 0.5f}, muv::Vec2{0.5f, 0.5f}});
    const muv::DistortionField clf = muv::computeDistortion(collapsed);
    TEST_CHECK(clf.triangles == 1);
    TEST_CHECK_NEAR(clf.globalScale, 1.0, 1e-6);
    for (std::size_t i = 0; i < clf.areaHeat.size(); ++i) {
        TEST_CHECK_NEAR(clf.areaHeat[i], -2.0, 1e-6);
        TEST_CHECK_NEAR(clf.angleHeat[i], 1.0, 1e-6);
    }

    // 3D 退化（共线）但 UV 仍有面积：按无穷拉伸 / 最大角度失真计入，不产生 NaN
    muv::Mesh degenerate;
    degenerate.addPolygon({muv::Vec3{0, 0, 0}, muv::Vec3{1, 0, 0}, muv::Vec3{2, 0, 0}},
                          {muv::Vec2{0, 0}, muv::Vec2{0.5f, 0}, muv::Vec2{1, 1}});
    const muv::DistortionField df = muv::computeDistortion(degenerate);
    TEST_CHECK(df.triangles == 0);
    TEST_CHECK(df.degenerateTriangles == 1);
    TEST_CHECK_NEAR(df.globalScale, 1.0, 1e-6);
    for (std::size_t i = 0; i < df.areaHeat.size(); ++i) {
        TEST_CHECK_NEAR(df.areaHeat[i], 2.0, 1e-6);
        TEST_CHECK_NEAR(df.angleHeat[i], 1.0, 1e-6);
    }

    // 3D 与 UV 同时退化（面积都为 0）：完全跳过，热力保持中性
    muv::Mesh fullyDegenerate;
    fullyDegenerate.addPolygon({muv::Vec3{0, 0, 0}, muv::Vec3{1, 0, 0}, muv::Vec3{2, 0, 0}},
                               {muv::Vec2{0, 0}, muv::Vec2{0.5f, 0}, muv::Vec2{1, 0}});
    const muv::DistortionField ff = muv::computeDistortion(fullyDegenerate);
    TEST_CHECK(ff.triangles == 0);
    TEST_CHECK(ff.degenerateTriangles == 1);
    for (std::size_t i = 0; i < ff.areaHeat.size(); ++i) {
        TEST_CHECK(ff.areaHeat[i] == 0.0f && ff.angleHeat[i] == 0.0f);
    }

    // 空网格
    const muv::Mesh empty;
    const muv::DistortionField ef = muv::computeDistortion(empty);
    TEST_CHECK(ef.empty());
    TEST_CHECK(ef.triangles == 0);

    // 色带：蓝(-1) → 绿(0) → 红(+1)
    const muv::Rgb cNeg = muv::distortionRamp(-1.0f);
    const muv::Rgb cZero = muv::distortionRamp(0.0f);
    const muv::Rgb cPos = muv::distortionRamp(1.0f);
    TEST_CHECK(cNeg.b > cNeg.g && cNeg.g > cNeg.r);
    TEST_CHECK(cZero.g > cZero.r && cZero.g > cZero.b);
    TEST_CHECK(cPos.r > cPos.g && cPos.g > cPos.b);
    TEST_CHECK_NEAR(cZero.r, 0.22, 1e-6);
    TEST_CHECK_NEAR(cZero.g, 0.80, 1e-6);
    TEST_CHECK_NEAR(cZero.b, 0.42, 1e-6);
    TEST_CHECK_NEAR(cNeg.b, 0.95, 1e-6);
    TEST_CHECK_NEAR(cPos.r, 0.95, 1e-6);
    const muv::Rgb cHalfPos = muv::distortionRamp(0.5f);
    TEST_CHECK(cHalfPos.r > cHalfPos.g && cHalfPos.g > cHalfPos.b);
    const muv::Rgb cHalfNeg = muv::distortionRamp(-0.5f);
    TEST_CHECK(cHalfNeg.b > cHalfNeg.g && cHalfNeg.g > cHalfNeg.r);
    // 越界钳制
    const muv::Rgb cClampHi = muv::distortionRamp(5.0f);
    const muv::Rgb cClampLo = muv::distortionRamp(-5.0f);
    TEST_CHECK(cClampHi.r == cPos.r && cClampHi.g == cPos.g && cClampHi.b == cPos.b);
    TEST_CHECK(cClampLo.r == cNeg.r && cClampLo.g == cNeg.g && cClampLo.b == cNeg.b);
}

static void testTexture()
{
    muftest::beginSection("procedural checker texture");
    const muv::TextureImage img = muv::makeCheckerTexture(64, 4);
    TEST_CHECK(!img.empty());
    TEST_CHECK(img.width == 64 && img.height == 64);
    TEST_CHECK(img.rgba.size() == 64u * 64u * 4u);

    // 16px 一格：对角同色、相邻异色
    const std::uint8_t* p00 = img.pixel(0, 0);
    const std::uint8_t* pRight = img.pixel(16, 0);
    const std::uint8_t* pDown = img.pixel(0, 16);
    const std::uint8_t* pDiag = img.pixel(16, 16);
    TEST_CHECK(p00[0] == pDiag[0] && p00[1] == pDiag[1] && p00[2] == pDiag[2]);
    TEST_CHECK(pRight[0] == pDown[0] && pRight[1] == pDown[1] && pRight[2] == pDown[2]);
    TEST_CHECK(p00[0] != pRight[0] || p00[1] != pRight[1] || p00[2] != pRight[2]);
    TEST_CHECK(p00[0] >= 190 && pRight[0] <= 110); // 浅色格 / 深色格

    bool alphaOk = true;
    for (std::size_t i = 3; i < img.rgba.size(); i += 4) {
        if (img.rgba[i] != 255) {
            alphaOk = false;
            break;
        }
    }
    TEST_CHECK(alphaOk);

    // 非法尺寸 / 非法格数防御
    TEST_CHECK(muv::makeCheckerTexture(0, 4).empty());
    TEST_CHECK(muv::makeCheckerTexture(-8, 4).empty());
    const muv::TextureImage single = muv::makeCheckerTexture(8, 0); // cells 钳制为 1 → 单色
    TEST_CHECK(!single.empty());
    const std::uint8_t* s0 = single.pixel(0, 0);
    const std::uint8_t* s1 = single.pixel(7, 7);
    TEST_CHECK(s0[0] == s1[0] && s0[1] == s1[1] && s0[2] == s1[2]);
}

// 源码编码冒烟测试：确认中文字面量按 UTF-8 执行字符集写入二进制（防止 MSVC 字符集配置退化导致界面乱码）
static void testSourceEncoding()
{
    muftest::beginSection("source encoding (utf-8 literals)");
    const char* narrow = "演示模型";
    const unsigned char expect[] = {0xE6, 0xBC, 0x94, 0xE7, 0xA4, 0xBA, 0xE6, 0xA8, 0xA1, 0xE5, 0x9E, 0x8B};
    bool narrowOk = true;
    for (int i = 0; i < 12; ++i) {
        if (static_cast<unsigned char>(narrow[i]) != expect[i]) narrowOk = false;
    }
    if (!narrowOk) {
        std::printf("narrow literal bytes:");
        for (int i = 0; i < 12; ++i) std::printf(" %02x", static_cast<unsigned char>(narrow[i]));
        std::printf("\n");
    }
    TEST_CHECK(narrowOk);

    const char16_t* wide = u"演示模型";
    TEST_CHECK(wide[0] == 0x6F14 && wide[1] == 0x793A && wide[2] == 0x6A21 && wide[3] == 0x578B);

    // P2-5：静态扫描 src/ 全部源码，禁止在 QStringLiteral("...") 中出现任何非 ASCII 字节
    // （MSVC v141 + /execution-charset:utf-8 下 QStringLiteral("中文") 会按 CP936 解码导致编译期乱码）。
    namespace fs = std::filesystem;
    const fs::path srcDir = fs::u8path(__FILE__).parent_path().parent_path() / "src";
    TEST_CHECK(fs::exists(srcDir) && fs::is_directory(srcDir));
    int scannedFiles = 0;
    int badLiterals = 0;
    if (fs::exists(srcDir) && fs::is_directory(srcDir)) {
        const std::string needle = "QStringLiteral(";
        for (const auto& entry : fs::recursive_directory_iterator(srcDir)) {
            if (!entry.is_regular_file()) {
                continue;
            }
            const std::string ext = entry.path().extension().u8string();
            if (ext != ".h" && ext != ".hpp" && ext != ".cpp" && ext != ".cc") {
                continue;
            }
            ++scannedFiles;
            std::ifstream in(entry.path(), std::ios::binary);
            if (!in) {
                continue;
            }
            std::string line;
            int lineNo = 0;
            while (std::getline(in, line)) {
                ++lineNo;
                // 跳过单行注释中的示例文字
                const std::size_t commentPos = line.find("//");
                const std::string code = (commentPos == std::string::npos) ? line : line.substr(0, commentPos);
                std::size_t pos = 0;
                while ((pos = code.find(needle, pos)) != std::string::npos) {
                    pos += needle.size();
                    while (pos < code.size() && (code[pos] == ' ' || code[pos] == '\t')) {
                        ++pos;
                    }
                    if (pos >= code.size() || code[pos] != '"') {
                        continue;
                    }
                    ++pos; // 跳过起始引号
                    bool nonAscii = false;
                    while (pos < code.size()) {
                        const unsigned char ch = static_cast<unsigned char>(code[pos]);
                        if (ch == '\\' && pos + 1 < code.size()) {
                            pos += 2;
                            continue;
                        }
                        if (ch == '"') {
                            ++pos;
                            break;
                        }
                        if (ch >= 0x80) {
                            nonAscii = true;
                        }
                        ++pos;
                    }
                    if (nonAscii) {
                        ++badLiterals;
                        std::printf("[FAIL] non-ASCII QStringLiteral in %s:%d\n",
                                    entry.path().u8string().c_str(), lineNo);
                    }
                }
            }
        }
    }
    TEST_CHECK(scannedFiles >= 20);
    TEST_CHECK(badLiterals == 0);
}

// 网格内容指纹：后台异步任务过期判定用；任何坐标 / 拓扑 / 材质改动都必须改变指纹。
static void testMeshContentHash()
{
    muftest::beginSection("mesh content hash");
    const Mesh grid = procedural::makeGrid(2, 2);
    const std::uint64_t h0 = meshContentHash(grid);
    TEST_CHECK(h0 == meshContentHash(grid)); // 确定性
    TEST_CHECK(h0 != meshContentHash(Mesh{})); // 非空 vs 空

    { // UV 坐标变化
        Mesh m = grid;
        m.uvs[0].u += 0.01f;
        TEST_CHECK(meshContentHash(m) != h0);
    }
    { // 3D 位置变化
        Mesh m = grid;
        m.positions[0].x += 0.5f;
        TEST_CHECK(meshContentHash(m) != h0);
    }
    { // 角引用的 UV 索引变化
        Mesh m = grid;
        TEST_CHECK(m.corners.size() >= 2);
        m.corners[0].uv = (m.corners[0].uv + 1) % static_cast<std::uint32_t>(m.uvs.size());
        TEST_CHECK(meshContentHash(m) != h0);
    }
    { // 角引用的 3D 顶点索引变化
        Mesh m = grid;
        m.corners[0].vertex = (m.corners[0].vertex + 1) % static_cast<std::uint32_t>(m.positions.size());
        TEST_CHECK(meshContentHash(m) != h0);
    }
    { // 面材质变化
        Mesh m = grid;
        m.faces[0].material += 1;
        TEST_CHECK(meshContentHash(m) != h0);
    }
    { // 面数变化（删掉一个面）
        Mesh m = grid;
        m.faces.pop_back();
        TEST_CHECK(meshContentHash(m) != h0);
    }
}

int runCameraTests(); // test_camera.cpp
int runSelectionTests(); // test_selection.cpp
int runSubObjectMapTests(); // test_subobjectmap.cpp
int runOverlay3DTests(); // test_overlay3d.cpp
int runPhase5Tests(); // test_phase5.cpp
int runUvToolsTests(); // test_uvtools.cpp
int runRobustnessTests(); // test_robustness.cpp
void runActionCatalogTests(); // test_actions.cpp
void runMultiMeshTests(); // test_multimesh.cpp
void runEdgeAlignTests(); // test_edgealign.cpp
void runOptimizeTests();  // test_optimize.cpp

int main()
{
    testEmptyMesh();
    testManualMesh();
    testGrid();
    testCube();
    testSphere();
    testDirtyFlags();
    testDebounceGate();
    testExclusiveSyncAndDeferredPolicy();
    testUvEdit();
    testMeshContentHash();
    testRenderBuffersGrid();
    testRenderBuffersSeams();
    testRenderBuffersScale();
    testRenderBuffersHighDensityNoFalseSeams();
    testSyncVertexPositions();
    testRenderBuffersSelectionPartition();
    testDistortion();
    testTexture();
    testSourceEncoding();
    runCameraTests();
    runSelectionTests();
    runSubObjectMapTests();
    muftest::beginSection("Overlay3D");
    runOverlay3DTests();
    muftest::beginSection("Phase5");
    runPhase5Tests();
    muftest::beginSection("UvTools");
    runUvToolsTests();
    muftest::beginSection("Robustness");
    runRobustnessTests();
    muftest::beginSection("Actions");
    runActionCatalogTests();
    muftest::beginSection("MultiMesh");
    runMultiMeshTests();
    muftest::beginSection("EdgeAlign");
    runEdgeAlignTests();
    muftest::beginSection("Optimize");
    runOptimizeTests();
    return muftest::finish("muv_tests");
}
