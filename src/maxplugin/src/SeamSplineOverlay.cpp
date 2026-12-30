#include "SeamSplineOverlay.h"

#include <QApplication>

#include <GetCOREInterface.h>
#include <hold.h>
#include <inode.h>
#include <notify.h>
#include <splshape.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <limits>
#include <string>

namespace muvmax {

namespace {

const MCHAR* const kOverlayName = _T("MaxUVDock_SeamOverlay");
constexpr std::size_t kMaxSplines = 6000;
constexpr std::size_t kMaxKnots = 24000;
constexpr int kRebuildDelayMs = 120;
/// 拖拽（move/rotate/scale 或顶点拖拽）期间 theHold.Holding() 为真，走原地更新时缩短排程延迟。
constexpr int kHoldRebuildDelayMs = 30;
constexpr int kBusyRetryMs = 150;

bool isMaxBusy(Interface* ip)
{
    if (!ip) {
        return true;
    }
    if (theHold.Holding()) {
        return true;
    }
    Interface10* ip10 = GetCOREInterface10();
    if (ip10 && ip10->IsCreatingObject()) {
        return true;
    }
    return false;
}

/// 轻量诊断日志：仅在关键状态变化时追加，便于验收深度遮挡与开关。
/// 默认关闭（零常驻 IO）：设置环境变量 MUV_DEBUG=1 后启动 Max 才写 %TEMP%\muv_seam_overlay.log。
bool debugLogEnabled()
{
    static const bool enabled = []() {
        char buf[8] = {};
        const DWORD n = ::GetEnvironmentVariableA("MUV_DEBUG", buf, static_cast<DWORD>(sizeof(buf)));
        return n > 0 && buf[0] == '1';
    }();
    return enabled;
}

void traceSeam(const char* event, const char* detail = "")
{
    if (!debugLogEnabled()) {
        return;
    }
    wchar_t dir[MAX_PATH];
    const DWORD n = ::GetTempPathW(MAX_PATH, dir);
    if (n == 0 || n >= MAX_PATH) {
        return;
    }
    std::wstring path(dir);
    path += L"muv_seam_overlay.log";
    FILE* fp = nullptr;
    if (_wfopen_s(&fp, path.c_str(), L"a") != 0 || !fp) {
        return;
    }
    std::fprintf(fp, "%s %s\n", event, detail);
    std::fclose(fp);
}

std::uint64_t mixHash(std::uint64_t h, std::uint64_t v)
{
    h ^= v;
    return h * 1099511628211ULL;
}

std::uint64_t floatBits(float v)
{
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return bits;
}

std::uint64_t signatureOf(const std::vector<std::vector<muv::Vec3>>& chains, const Matrix3& tm)
{
    std::uint64_t h = 1469598103934665603ULL;
    h = mixHash(h, chains.size());
    for (const auto& ch : chains) {
        h = mixHash(h, ch.size());
        for (const muv::Vec3& p : ch) {
            h = mixHash(h, floatBits(p.x));
            h = mixHash(h, floatBits(p.y));
            h = mixHash(h, floatBits(p.z));
        }
    }
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 3; ++c) {
            h = mixHash(h, floatBits(tm[r][c]));
        }
    }
    return h;
}

/// 首目标沿用固定名，其余追加 _2 / _3 ...（与固定名前缀匹配）。
MSTR overlayNodeName(std::size_t index)
{
    if (index == 0) {
        return MSTR(kOverlayName);
    }
    wchar_t buf[96];
    std::swprintf(buf, sizeof(buf) / sizeof(buf[0]), L"%s_%zu", kOverlayName, index + 1);
    return MSTR(buf);
}

/// 匹配本插件创建的临时切线样条线（固定名或固定名前缀 + "_"）。
bool isOverlayNode(INode* node)
{
    if (!node) {
        return false;
    }
    const MCHAR* raw = node->GetName();
    if (!raw) {
        return false;
    }
    const std::wstring name(raw);
    const std::wstring base(kOverlayName);
    if (name.compare(0, base.size(), base) != 0) {
        return false;
    }
    if (name.size() > base.size() && name[base.size()] != L'_') {
        return false;
    }
    Object* obj = node->GetObjectRef();
    return obj && obj->ClassID() == splineShapeClassID;
}

/// 取当前句柄对应的有效切线节点（句柄失效 / 名字或类型被用户改掉时返回 nullptr）。
INode* findOverlayNode(Interface* ip, ULONG handle)
{
    if (!ip || handle == 0) {
        return nullptr;
    }
    INode* node = ip->GetINodeByHandle(handle);
    return (node && isOverlayNode(node)) ? node : nullptr;
}

/// 把切线折线写入 BezierShape（调用方负责先清空旧样条）；返回写入的节点总数。
std::size_t fillBezierShape(BezierShape& bez, const std::vector<std::vector<muv::Vec3>>& chains)
{
    bez.steps = 0;
    bez.optimize = FALSE;
    std::size_t knots = 0;
    for (const auto& chain : chains) {
        if (bez.splineCount >= static_cast<int>(kMaxSplines)
            || knots + chain.size() > kMaxKnots) {
            break;
        }
        Spline3D* sp = bez.NewSpline();
        if (!sp) {
            break;
        }
        bool ok = true;
        for (const muv::Vec3& v : chain) {
            const Point3 p(v.x, v.y, v.z);
            SplineKnot knot(KTYPE_CORNER, LTYPE_LINE, p, p, p);
            if (!sp->AddKnot(knot)) {
                ok = false;
                break;
            }
            ++knots;
        }
        if (!ok) {
            break;
        }
    }
    return knots;
}

/// 递归删除场景中全部本插件的临时切线样条线（含孤儿节点）；返回删除数量。
int deleteNamedNodes(INode* node, int& visited)
{
    if (!node || visited > 20000) {
        return 0;
    }
    ++visited;
    int removed = 0;
    const int childCount = node->NumberOfChildren();
    for (int i = childCount - 1; i >= 0; --i) {
        INode* child = node->GetChildNode(i);
        if (isOverlayNode(child)) {
            if (GetCOREInterface()->DeleteNode(child, FALSE) == 1) {
                ++removed;
            }
        } else {
            removed += deleteNamedNodes(child, visited);
        }
    }
    return removed;
}


} // namespace

SeamSplineOverlay::~SeamSplineOverlay()
{
    uninstall();
    delete timer_;
    timer_ = nullptr;
}

bool SeamSplineOverlay::install()
{
    if (installed_) {
        return true;
    }
    // 清理上次 Max 异常退出残留的同名样条线。
    clearAllNamed();
    const int codes[] = {NOTIFY_FILE_PRE_SAVE, NOTIFY_FILE_POST_SAVE, NOTIFY_FILE_PRE_OPEN,
                         NOTIFY_SYSTEM_PRE_RESET, NOTIFY_SYSTEM_PRE_NEW};
    for (int code : codes) {
        RegisterNotification(&SeamSplineOverlay::notifyProc, this, code);
    }
    installed_ = true;
    traceSeam("INSTALL", "driven by SceneSync tick");
    return true;
}

void SeamSplineOverlay::uninstall()
{
    if (installed_) {
        const int codes[] = {NOTIFY_FILE_PRE_SAVE, NOTIFY_FILE_POST_SAVE, NOTIFY_FILE_PRE_OPEN,
                             NOTIFY_SYSTEM_PRE_RESET, NOTIFY_SYSTEM_PRE_NEW};
        for (int code : codes) {
            UnRegisterNotification(&SeamSplineOverlay::notifyProc, this, code);
        }
        installed_ = false;
    }
    pending_ = false;
    cleanupPending_ = false;
    if (timer_) {
        timer_->stop();
    }
    clear();
}

void SeamSplineOverlay::setSceneGuard(std::function<void()> before, std::function<void()> after)
{
    beforeSceneEdit_ = std::move(before);
    afterSceneEdit_ = std::move(after);
}

void SeamSplineOverlay::setColor(COLORREF color)
{
    if (color_ == color) {
        return;
    }
    color_ = color;
    Interface* ip = GetCOREInterface();
    if (!ip) {
        return;
    }
    bool changed = false;
    for (const Target& t : targets_) {
        INode* node = findOverlayNode(ip, t.nodeHandle);
        if (node) {
            node->SetWireColor(color_);
            changed = true;
        }
    }
    if (changed) {
        ip->RedrawViews(ip->GetTime());
    }
}

bool SeamSplineOverlay::hasOverlay() const
{
    for (const Target& t : targets_) {
        if (t.nodeHandle != 0) {
            return true;
        }
    }
    return false;
}

void SeamSplineOverlay::armTimer(int delayMs)
{
    ensureTimer();
    if (timer_) {
        timer_->start(delayMs);
    }
}

bool SeamSplineOverlay::requestRebuild(const std::vector<SeamOverlayPart>& parts)
{
    if (!installed_) {
        clear();
        return false;
    }
    Interface* ip = GetCOREInterface();
    std::vector<Target> next;
    next.reserve(parts.size());
    std::size_t totalSegments = 0;
    std::size_t totalChains = 0;
    for (const SeamOverlayPart& part : parts) {
        if (part.seamSegments.empty()) {
            continue;
        }
        std::vector<std::vector<muv::Vec3>> chains =
            muv::chainOverlaySegments(part.seamSegments, kMaxSplines, kMaxKnots);
        if (chains.empty()) {
            continue;
        }
        Target t;
        t.key = part.key;
        t.tm = part.tm;
        t.signature = signatureOf(chains, part.tm);
        t.chains = std::move(chains);
        // 复用同 key 的已有节点句柄（仍需校验节点仍存活，否则按新建处理触发重建）。
        for (const Target& old : targets_) {
            if (old.key == t.key) {
                if (old.nodeHandle != 0 && findOverlayNode(ip, old.nodeHandle)) {
                    t.nodeHandle = old.nodeHandle;
                }
                break;
            }
        }
        totalSegments += part.seamSegments.size();
        totalChains += t.chains.size();
        next.push_back(std::move(t));
    }
    if (next.empty()) {
        clear();
        return false;
    }

    // 已移除目标：记录旧句柄待删除（去重）。
    for (const Target& old : targets_) {
        bool keep = false;
        for (const Target& t : next) {
            if (t.key == old.key) {
                keep = true;
                break;
            }
        }
        if (!keep && old.nodeHandle != 0) {
            if (std::find(pendingDelete_.begin(), pendingDelete_.end(), old.nodeHandle) == pendingDelete_.end()) {
                pendingDelete_.push_back(old.nodeHandle);
            }
        }
    }

    bool same = pendingDelete_.empty() && next.size() == targets_.size();
    bool allLive = true;
    if (same) {
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (next[i].key != targets_[i].key || next[i].signature != targets_[i].signature
                || next[i].nodeHandle != targets_[i].nodeHandle) {
                same = false;
                break;
            }
        }
        for (const Target& t : targets_) {
            if (t.nodeHandle == 0 || !findOverlayNode(ip, t.nodeHandle)) {
                allLive = false;
                break;
            }
        }
    }
    if (same && (pending_ || allLive)) {
        return true; // 切线未变，无需重建
    }

    targets_ = std::move(next);
    pending_ = true;
    cleanupPending_ = false;
    // 拖拽期间（hold 活动）走原地更新，可用更短排程延迟以降低跟随滞后；常规仍是 120ms。
    const int delay = (hasOverlay() && theHold.Holding()) ? kHoldRebuildDelayMs : kRebuildDelayMs;
    dueMs_ = nowMs() + delay;
    armTimer(delay);
    char detail[192];
    std::snprintf(detail, sizeof(detail), "parts=%zu segments=%zu chains=%zu delete=%zu",
                  targets_.size(), totalSegments, totalChains, pendingDelete_.size());
    traceSeam("REQUEST_REBUILD", detail);
    return true;
}

bool SeamSplineOverlay::requestRebuild(const muv::Overlay3DData& seamData, const Matrix3& objectTm)
{
    if (!installed_ || seamData.seamSegments.empty()) {
        clear();
        return false;
    }
    std::vector<SeamOverlayPart> parts;
    parts.reserve(1);
    SeamOverlayPart part;
    part.key = 0;
    part.seamSegments = seamData.seamSegments;
    part.tm = objectTm;
    parts.push_back(std::move(part));
    return requestRebuild(parts);
}

std::int64_t SeamSplineOverlay::nowMs()
{
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

void SeamSplineOverlay::ensureTimer()
{
    if (timer_) {
        return;
    }
    // 首次排程时 Qt 事件循环必然已就绪（UV 编辑器已打开），此时创建 QTimer 才可靠。
    timer_ = new QTimer();
    QObject::connect(timer_, &QTimer::timeout, qApp, [this]() { onTimer(); });
    traceSeam("TIMER_CREATED", qApp ? "qApp=ok" : "qApp=null");
}

void SeamSplineOverlay::tick()
{
    onTimer();
}

void SeamSplineOverlay::onTimer()
{
    if (!pending_ || nowMs() < dueMs_) {
        return;
    }
    Interface* ip = GetCOREInterface();
    Interface10* ip10 = GetCOREInterface10();
    const bool creating = ip10 && ip10->IsCreatingObject();
    const bool holding = theHold.Holding();
    if (!ip || creating || (cleanupPending_ && holding)) {
        dueMs_ = nowMs() + kBusyRetryMs;
        armTimer(kBusyRetryMs);
        traceSeam("TIMER_BUSY_RETRY", creating ? "creating" : "hold-clear");
        return;
    }
    if (cleanupPending_) {
        if (timer_) {
            timer_->stop();
        }
        cleanupPending_ = false;
        clearAllNamed(); // 事务期结束：补做延迟清理（保留 chains 供保存后恢复）
        ip->RedrawViews(ip->GetTime());
        return;
    }
    // 事务期（拖拽顶点 / move-rotate-scale 期间 theHold.Holding() 为真）不能增删节点；
    // 但全部目标已有切线节点时可在 HoldSuspend 下原地重建样条，从而拖拽期间就能实时跟随；
    // 有目标尚无节点或需要删除旧节点时延迟重试。
    bool missing = false;
    for (const Target& t : targets_) {
        if (!findOverlayNode(ip, t.nodeHandle)) {
            missing = true;
            break;
        }
    }
    if (holding && (missing || !pendingDelete_.empty())) {
        dueMs_ = nowMs() + kBusyRetryMs;
        armTimer(kBusyRetryMs);
        traceSeam("TIMER_BUSY_RETRY", missing ? "no-node" : "delete");
        return;
    }
    if (timer_) {
        timer_->stop();
    }
    pending_ = false;
    if (targets_.empty()) {
        clearAllNamed(); // 之前处于事务期未能清理的临时样条线
        ip->RedrawViews(ip->GetTime());
        return;
    }
    rebuildNow();
}

void SeamSplineOverlay::rebuildNow()
{
    Interface* ip = GetCOREInterface();
    if (!ip || targets_.empty()) {
        traceSeam("REBUILD_FAIL", ip ? "targets empty" : "interface null");
        return;
    }
    if (beforeSceneEdit_) {
        beforeSceneEdit_();
    }
    {
        HoldSuspend suspend; // 不进撤销栈：Ctrl+Z 不撤销临时切线样条线
        for (std::size_t i = 0; i < targets_.size(); ++i) {
            Target& t = targets_[i];
            INode* existing = findOverlayNode(ip, t.nodeHandle);
            if (existing) {
                // 已有节点：原地重建样条（不增删节点）。
                // 拖拽期间 theHold.Holding() 为真，无法安全 CreateObjectNode/DeleteNode，但暂停录制后
                // 重写既有 SplineShape 的样条可实时跟随节点移动旋转缩放与顶点拖拽。
                Object* ref = existing->GetObjectRef();
                SplineShape* shape = (ref && ref->ClassID() == splineShapeClassID)
                                         ? static_cast<SplineShape*>(ref)
                                         : nullptr;
                if (shape) {
                    BezierShape& bez = shape->GetShape();
                    bez.NewShape(); // 删除全部旧样条，保留节点本身
                    const std::size_t knots = fillBezierShape(bez, t.chains);
                    // 关键：直接编辑 BezierShape 后必须重建选择集与几何缓存（等价于 MAXScript updateShape）。
                    bez.UpdateSels();
                    bez.InvalidateGeomCache();
                    shape->InvalidateChannels(GEOM_CHANNEL | TOPO_CHANNEL);
                    existing->SetNodeTM(ip->GetTime(), t.tm);
                    shape->NotifyDependents(FOREVER, PART_GEOM, REFMSG_CHANGE);
                    char detail[192];
                    std::snprintf(detail, sizeof(detail), "inplace splines=%d knots=%zu handle=%lu target=%zu/%zu",
                                  bez.splineCount, knots, static_cast<unsigned long>(t.nodeHandle),
                                  i + 1, targets_.size());
                    traceSeam("REBUILD_OK", detail);
                    continue;
                }
                // 句柄被复用 / 对象类型不符：先移除再走新建
                ip->DeleteNode(existing, FALSE);
                t.nodeHandle = 0;
            }

            void* raw = ip->CreateInstance(SHAPE_CLASS_ID, splineShapeClassID);
            auto* shape = static_cast<SplineShape*>(raw);
            if (!shape) {
                // SplineShape 注册在 SHAPE_CLASS_ID 超类下（见 SDK 示例 section.cpp），
                // 用 GEOMOBJECT_CLASS_ID 查询会返回 nullptr。
                traceSeam("REBUILD_FAIL", "CreateInstance returned null");
                continue;
            }
            BezierShape& bez = shape->GetShape();
            const std::size_t knots = fillBezierShape(bez, t.chains);

            // 关键：直接编辑 BezierShape 后必须重建选择集与几何缓存（等价于 MAXScript updateShape），
            // 否则 SplineShape 没有可显示的折线缓存，视口完全看不到切线。
            bez.UpdateSels();
            bez.InvalidateGeomCache();

            if (bez.splineCount > 0) {
                INode* node = ip->CreateObjectNode(shape);
                if (node) {
                    node->SetName(overlayNodeName(i));
                    // 切线颜色（默认参考 wirecolor 40,245,95）：SetWireColor 需要 COLORREF（RGB 宏），
                    // 不能把 0..255 传给 Color(float 0..1)::toRGB()，否则分量溢出成错误颜色。
                    node->SetWireColor(color_);
                    node->Freeze(TRUE);
                    node->SetRenderable(FALSE);
                    node->SetCastShadows(FALSE);
                    node->IgnoreExtents(TRUE);
                    // showFrozenInGray = false（对齐参考）：冻结时保留绿色 wirecolor 而非灰色。
                    node->SetShowFrozenWithMtl(TRUE);
                    Matrix3 tm = t.tm;
                    node->SetNodeTM(ip->GetTime(), tm);
                    t.nodeHandle = node->GetHandle();
                    shape->InvalidateChannels(GEOM_CHANNEL | TOPO_CHANNEL);
                    char detail[192];
                    std::snprintf(detail, sizeof(detail), "splines=%d knots=%zu handle=%lu target=%zu/%zu",
                                  bez.splineCount, knots, static_cast<unsigned long>(t.nodeHandle),
                                  i + 1, targets_.size());
                    traceSeam("REBUILD_OK_FULL", detail);
                } else {
                    traceSeam("REBUILD_FAIL", "CreateObjectNode returned null");
                }
            } else {
                traceSeam("REBUILD_FAIL", "no splines");
            }
        }

        // 删除已移除目标的旧节点（不在 targets_ 中的残留切线节点）。
        for (const ULONG handle : pendingDelete_) {
            if (INode* node = findOverlayNode(ip, handle)) {
                ip->DeleteNode(node, FALSE);
            }
        }
        pendingDelete_.clear();
    }
    if (afterSceneEdit_) {
        afterSceneEdit_();
    }
    ip->RedrawViews(ip->GetTime());
}

void SeamSplineOverlay::clearAllNamed(bool forceForSave)
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        return;
    }
    Interface10* ip10 = GetCOREInterface10();
    const bool inTransaction = theHold.Holding() || (ip10 && ip10->IsCreatingObject());
    if (inTransaction && !forceForSave) {
        // 事务期禁止增删节点：延迟到安全时机再清理（重建前需整段重来）。
        for (Target& t : targets_) {
            t.signature = 0;
        }
        pending_ = true;
        cleanupPending_ = true;
        dueMs_ = nowMs() + kBusyRetryMs;
        armTimer(kBusyRetryMs);
        return;
    }
    if (inTransaction && forceForSave) {
        // 存盘前（NOTIFY_FILE_PRE_SAVE）严禁延迟清理，否则冻结临时样条会被存进 .max 造成孤儿绿线：
        // 在 HoldSuspend 保护下立即强制清理。
        traceSeam("PRE_SAVE_FORCE_CLEAR", "forcing cleanup during active transaction");
    }
    if (beforeSceneEdit_) {
        beforeSceneEdit_();
    }
    {
        HoldSuspend suspend;
        int visited = 0;
        deleteNamedNodes(ip->GetRootNode(), visited);
    }
    if (afterSceneEdit_) {
        afterSceneEdit_();
    }
    // 保留 targets_ 的 chains / tm：保存完成后（NOTIFY_FILE_POST_SAVE）可自动恢复切线显示。
    for (Target& t : targets_) {
        t.nodeHandle = 0;
        t.signature = 0;
    }
    pendingDelete_.clear();
    pending_ = false;
    cleanupPending_ = false;
    if (timer_) {
        timer_->stop();
    }
}

void SeamSplineOverlay::clear()
{
    const bool had = hasOverlay() || !targets_.empty() || pending_ || !pendingDelete_.empty();
    targets_.clear();
    pendingDelete_.clear();
    pending_ = false;
    cleanupPending_ = false;
    if (timer_) {
        timer_->stop();
    }
    if (!had) {
        return;
    }
    Interface* ip = GetCOREInterface();
    Interface10* ip10 = GetCOREInterface10();
    if (!ip || theHold.Holding() || (ip10 && ip10->IsCreatingObject())) {
        pending_ = true;
        cleanupPending_ = true;
        dueMs_ = nowMs() + kBusyRetryMs;
        armTimer(kBusyRetryMs);
        return;
    }
    int removed = 0;
    if (beforeSceneEdit_) {
        beforeSceneEdit_();
    }
    {
        HoldSuspend suspend;
        int visited = 0;
        removed = deleteNamedNodes(ip->GetRootNode(), visited);
    }
    if (afterSceneEdit_) {
        afterSceneEdit_();
    }
    if (removed > 0) {
        ip->RedrawViews(ip->GetTime());
    }
    traceSeam("CLEAR");
}

void SeamSplineOverlay::notifyProc(void* param, NotifyInfo* info)
{
    auto* self = static_cast<SeamSplineOverlay*>(param);
    if (!self || !info) {
        return;
    }
    if (info->intcode == NOTIFY_FILE_POST_SAVE) {
        if (!self->targets_.empty()) {
            for (Target& t : self->targets_) {
                t.signature = 0;
            }
            self->pending_ = true;
            self->cleanupPending_ = false;
            self->dueMs_ = nowMs() + kRebuildDelayMs;
            self->armTimer(kRebuildDelayMs);
            // 保存前（PRE_SAVE）已清理切线节点，保存后必须整段重建（新句柄）：日志以此区分正常恢复与拖拽异常。
            traceSeam("POST_SAVE_RESTORE", "rebuild after save");
        }
        return;
    }
    self->clearAllNamed(info->intcode == NOTIFY_FILE_PRE_SAVE);
}

} // namespace muvmax
