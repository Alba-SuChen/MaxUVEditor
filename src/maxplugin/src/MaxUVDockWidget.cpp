#include "MaxUVDockWidget.h"
#include "WindowSizePolicy.h"

#include <windows.h>
#include <max.h>
#include <custcont.h>

#include <QApplication>
#include <QEvent>
#include <QLabel>
#include <QVBoxLayout>

#include <cstdio>
#include <string>


namespace {

bool isOurs(HWND root, HWND w)
{
    return w && (w == root || ::IsChild(root, w));
}

HWND resolveTopLevelOwner(HWND raw)
{
    if (!raw || !::IsWindow(raw)) {
        return nullptr;
    }
    HWND root = ::GetAncestor(raw, GA_ROOT);
    return (root && ::IsWindow(root)) ? root : raw;
}

/// 对照实验模式（无需重启 Max，改 %TEMP%\muv_dock_variant.flag 后关闭并重新打开浮窗即生效）：
///   (空/其它)    = Qt::Window（无全局置顶，Owner 绑定 Max 主窗口）+ 完整面板（默认）
///   win_notop    = Qt::Window（无置顶）+ 完整面板
///   tool_top     = 无 owner Qt::Tool + 置顶 + 完整面板
///   tool_notop   = 无 owner Qt::Tool（无置顶）+ 完整面板
///   empty_top    = Qt::Window + 置顶 + 只有 QLabel（不创建 UVEditorPanel / QOpenGLWidget）
///   empty_notop  = Qt::Window（无置顶）+ 只有 QLabel
///   empty_noact  = Qt::Window + 置顶 + WS_EX_NOACTIVATE + 只有 QLabel（不参与激活）
std::string readDockVariant()
{
    wchar_t dir[MAX_PATH];
    if (::GetTempPathW(MAX_PATH, dir) == 0) {
        return {};
    }
    std::wstring path(dir);
    path += L"muv_dock_variant.flag";
    FILE* fp = nullptr;
    if (_wfopen_s(&fp, path.c_str(), L"rb") != 0 || !fp) {
        return {};
    }
    char buf[64] = {};
    const std::size_t n = std::fread(buf, 1, sizeof(buf) - 1, fp);
    std::fclose(fp);
    std::string s(buf, n);
    while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ' || s.back() == '\t')) {
        s.pop_back();
    }
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) {
        s.erase(s.begin());
    }
    return s;
}

bool isEmptyVariant(const std::string& v)
{
    return v == "empty_top" || v == "empty_notop" || v == "empty_noact";
}

Qt::WindowFlags flagsForVariant(const std::string& v)
{
    const bool tool = (v == "tool_top" || v == "tool_notop");
    const bool forceTop = (v == "tool_top" || v == "empty_top" || v == "empty_noact");
    Qt::WindowFlags f = (tool ? Qt::Tool : Qt::Window)
                        | Qt::WindowTitleHint | Qt::WindowCloseButtonHint
                        | Qt::WindowMinimizeButtonHint | Qt::WindowMaximizeButtonHint;
    if (forceTop) {
        f |= Qt::WindowStaysOnTopHint;
    }
    return f;
}

} // namespace

// 注意：不要用 Qt::Tool。在 3ds Max 的 Qt 集成下，Qt::Tool 顶层窗口的 Qt 活动窗口状态
// 会在浮窗与 QmaxMainWindow 之间高频翻转。本窗口保持普通 Qt::Window 且不传 Qt parent，
// 再通过 GWLP_HWNDPARENT 绑定 Win32 Owner HWND 到 3ds Max 主窗口，实现仅在 Max 内置顶。
MaxUVDockWidget::MaxUVDockWidget(QWidget* parent)
    : QWidget(parent, flagsForVariant(readDockVariant()))
{
    setObjectName(objectNameValue());
    setWindowTitle(QString::fromUtf8("UV 编辑器 (3ds Max 专版) " MUV_APP_VERSION " 中文版"));
    setMinimumSize(muvui::kMinWindowWidth, muvui::kMinWindowHeight);
    resize(muvui::kDefaultWindowWidth, muvui::kDefaultWindowHeight);
    // 关闭窗口即销毁对象：QPointer 自动置空，再次打开菜单时按最新 muv_dock_variant.flag 重建。
    setAttribute(Qt::WA_DeleteOnClose, true);
    if (qApp) {
        qApp->installEventFilter(this);
    }

    const std::string variant = readDockVariant();
    if (variant == "empty_noact") {
        // 对照：不参与窗口激活（WS_EX_NOACTIVATE），验证是否为激活争夺导致频闪。
        const HWND h = reinterpret_cast<HWND>(winId());
        if (h) {
            ::SetWindowLongPtrW(h, GWL_EXSTYLE,
                                ::GetWindowLongPtrW(h, GWL_EXSTYLE) | WS_EX_NOACTIVATE);
        }
    }
    if (isEmptyVariant(variant) || variant == "empty_noact") {
        auto* label = new QLabel(
            QString::fromUtf8("MaxUVEditor 窗口对照（%1）").arg(QString::fromStdString(variant)), this);
        label->setAlignment(Qt::AlignCenter);
        label->setStyleSheet(QStringLiteral("background:#203040;color:#dde6f0;font-size:16px;"));
        auto* lay = new QVBoxLayout(this);
        lay->setContentsMargins(0, 0, 0, 0);
        lay->addWidget(label);
        return;
    }

    panel_ = new UVEditorPanel(this);
    auto* lay = new QVBoxLayout(this);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);
    lay->addWidget(panel_);
}

MaxUVDockWidget::~MaxUVDockWidget()
{
    if (qApp) {
        qApp->removeEventFilter(this);
    }
    restoreMaxAccelerators();
}

QString MaxUVDockWidget::objectNameValue()
{
    return QStringLiteral("MaxUVDockUVEditorDock");
}

void MaxUVDockWidget::disableMaxAccelerators()
{
    if (accelDisabled_) {
        return;
    }
    // 只关闭原本处于启用状态的加速键，避免破坏 Max 自己的模态 / 文本输入状态。
    if (::AcceleratorsEnabled()) {
        ::DisableAccelerators();
        accelDisabled_ = true;
    }
}

void MaxUVDockWidget::restoreMaxAccelerators()
{
    if (!accelDisabled_) {
        return;
    }
    ::EnableAccelerators();
    accelDisabled_ = false;
}

bool MaxUVDockWidget::isForegroundOwnedByDock() const
{
    const HWND dockHwnd = reinterpret_cast<HWND>(winId());
    const HWND fg = ::GetForegroundWindow();
    if (!fg || !dockHwnd) {
        return false;
    }
    DWORD pid = 0;
    ::GetWindowThreadProcessId(fg, &pid);
    if (pid != ::GetCurrentProcessId()) {
        return false;
    }
    for (HWND h = fg; h; h = ::GetWindow(h, GW_OWNER)) {
        if (h == dockHwnd) {
            return true;
        }
    }
    if (QWidget* aw = QApplication::activeWindow()) {
        if ((aw == this || isAncestorOf(aw)) && reinterpret_cast<HWND>(aw->winId()) == fg) {
            return true;
        }
    }
    return false;
}

bool MaxUVDockWidget::eventFilter(QObject* watched, QEvent* event)
{
    if (event && watched && watched->isWidgetType()) {
        const QEvent::Type t = event->type();
        QWidget* w = static_cast<QWidget*>(watched);
        if (w->isWindow() && (w == this || isAncestorOf(w))) {
            if (t == QEvent::WindowActivate && isVisible()) {
                disableMaxAccelerators();
            } else if (w != this
                       && (t == QEvent::WindowDeactivate || t == QEvent::Hide || t == QEvent::Close)) {
                // 插件子对话框失活 / 隐藏 / 关闭时，若前台已切回 Max 主窗口或其它应用，立即恢复 Max 加速键。
                if (!isForegroundOwnedByDock()) {
                    restoreMaxAccelerators();
                }
            }
        }
    }
    return QWidget::eventFilter(watched, event);
}

bool MaxUVDockWidget::event(QEvent* e)
{
    switch (e->type()) {
    case QEvent::WindowActivate:
        // 浮窗持有键盘焦点期间必须禁用 3ds Max 全局加速键：否则在 UV 编辑器里按 1/2/3/4
        // 会穿透到 Max，触发它的子对象层级切换（重建命令面板、激活主窗口），表现为
        // 主窗口抢焦点、浮窗频闪。等价于参考项目使用的 qtmax.DisableMaxAcceleratorsOnFocus。
        disableMaxAccelerators();
        syncOwnerBinding(true);
        break;
    case QEvent::Show:
        syncOwnerBinding(true);
        if (isActiveWindow() || ::GetForegroundWindow() == reinterpret_cast<HWND>(winId())) {
            disableMaxAccelerators();
        }
        break;
    case QEvent::WindowDeactivate: {
        // 失活原因可能只是焦点转到了本插件自己的 Qt 顶层对话框（新建 / 复制通道、
        // 棋盘格设置、热键速查、文件对话框等）。此时继续禁用 Max 全局加速键，避免在
        // 对话框中输入数字 / 字母时穿透触发 Max 命令；只有焦点回到 Max 主窗口或其它
        // 应用时才恢复加速键。
        if (!isForegroundOwnedByDock()) {
            restoreMaxAccelerators();
        }
        break;
    }
    case QEvent::Resize:
        if (rememberSizeEnabled_ && isVisible() && panel_) {
            panel_->setWindowSizePref(width(), height(), true);
        }
        break;
    case QEvent::Hide:
        restoreMaxAccelerators();
        break;
    case QEvent::Close:
        if (rememberSizeEnabled_ && panel_) {
            panel_->setWindowSizePref(width(), height(), false);
            panel_->savePrefs(nullptr);
        }
        restoreMaxAccelerators();
        emit closing();
        break;
    default:
        break;
    }
    return QWidget::event(e);
}

bool MaxUVDockWidget::isActiveForeground() const
{
    const HWND hwnd = reinterpret_cast<HWND>(winId());
    if (!hwnd) {
        return false;
    }
    // 严格判定（AND）：必须是本窗口为 Win32 前台，且键盘焦点也在本窗口（或其子窗口）内。
    // 不再用 isActiveWindow() 兜底，避免 Qt 内部状态不一致时误判为"已持有焦点"。
    return ::GetForegroundWindow() == hwnd && isOurs(hwnd, ::GetFocus());
}

void MaxUVDockWidget::restoreFocus()
{
    if (!isVisible()) {
        return;
    }
    const HWND hwnd = reinterpret_cast<HWND>(winId());
    if (!hwnd) {
        return;
    }

    // 单次恢复：仅在状态确实不对时才动，避免与 Max 拉扯造成窗口频闪。
    const bool fgOurs = (::GetForegroundWindow() == hwnd);
    const bool focusOurs = isOurs(hwnd, ::GetFocus());
    if (fgOurs && focusOurs) {
        return;
    }
    if (!fgOurs) {
        // 同进程内 Max 主窗口为前台时 SetForegroundWindow 允许成功。
        ::SetForegroundWindow(hwnd);
        activateWindow();
    }
    if (!isOurs(hwnd, ::GetFocus())) {
        ::SetFocus(hwnd);
    }
}

void MaxUVDockWidget::syncOwnerBinding(bool refreshZOrder)
{
    const HWND hwnd = reinterpret_cast<HWND>(winId());
    if (!hwnd || !::IsWindow(hwnd)) {
        return;
    }
    bool changed = false;
    if (ownerWindow_) {
        if (QWindow* wh = windowHandle()) {
            if (wh->transientParent() != ownerWindow_.data()) {
                wh->setTransientParent(ownerWindow_.data());
                changed = true;
            }
        }
    }
    if (ownerHwnd_) {
        const HWND owner = resolveTopLevelOwner(reinterpret_cast<HWND>(ownerHwnd_));
        if (owner) {
            ownerHwnd_ = owner;
            if (::GetWindow(hwnd, GW_OWNER) != owner) {
                ::SetWindowLongPtrW(hwnd, GWLP_HWNDPARENT, reinterpret_cast<LONG_PTR>(owner));
                changed = true;
            }
        }
    }
    if (refreshZOrder || changed) {
        ::SetWindowPos(hwnd, HWND_TOP, 0, 0, 0, 0,
                       SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE | SWP_FRAMECHANGED);
    }
}

void MaxUVDockWidget::attachOwnerHwnd(void* ownerHwnd, QWindow* transientParent)
{
    if (ownerHwnd) {
        HWND resolved = resolveTopLevelOwner(reinterpret_cast<HWND>(ownerHwnd));
        ownerHwnd_ = resolved ? static_cast<void*>(resolved) : ownerHwnd;
    }
    if (transientParent) {
        ownerWindow_ = transientParent;
    }
    syncOwnerBinding(false);
}

