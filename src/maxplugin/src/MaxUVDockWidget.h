#pragma once

#include <QPointer>
#include <QWidget>
#include <QWindow>

#include "UVEditorPanel.h"

/// 独立浮动窗口：包住共享的 UVEditorPanel，不加入 3ds Max 停靠区，作为工具窗口浮在主界面之上。
///
/// 置顶：普通顶层窗口（Qt::Window），通过 GWLP_HWNDPARENT 将 Owner HWND 绑定至 3ds Max 主窗口，
/// 不使用全局 Qt::WindowStaysOnTopHint / Qt::Tool；在 Max 内保持位于主视口上方，切换其他软件时不遮挡。
///
/// 焦点：不拦截窗口消息、不做轮询恢复；仅在面板写回 Max 前后做一次性的焦点补偿
/// （FocusGuard，且只有当浮窗原本在前台而写回后失去前台时才执行）。
///
/// 键盘加速键：3ds Max 的全局加速表默认会穿透到浮窗（按 1/2/3/4 会同时触发 Max 的
/// 子对象层级切换，重建命令面板并激活主窗口，导致主窗口抢焦点、浮窗频闪）。
/// 因此窗口激活时调用 DisableAccelerators()；失活到其它窗口时恢复（但若前台仍是本插件
/// 自己的 Qt 顶层对话框则继续保持禁用，避免对话框输入穿透到 Max），隐藏 / 销毁时恢复
/// （与 qtmax 的 DisableMaxAcceleratorsOnFocus 等价）。
class MaxUVDockWidget : public QWidget {
    Q_OBJECT

public:
    explicit MaxUVDockWidget(QWidget* parent = nullptr);
    ~MaxUVDockWidget() override;

    /// 面板指针；对照空窗口模式（muv_dock_variant=empty_*）下为 nullptr。
    UVEditorPanel* panel() const { return panel_; }

    /// 窗口对象名（保持稳定）。
    static QString objectNameValue();

    /// 本浮窗当前是否持有前台 / 键盘焦点。
    bool isActiveForeground() const;

    /// 一次性把前台 / 键盘焦点补回本浮动窗口；已持有则不做任何操作（避免闪烁）。
    void restoreFocus();

    /// 将顶层窗口的原生 Win32 Owner 与 Qt transientParent 双重绑定至 3ds Max 主窗口，仅在 Max 内保持置顶。
    void attachOwnerHwnd(void* ownerHwnd, QWindow* transientParent = nullptr);

    /// 启用/关闭用户手动缩放尺寸记忆（初始定位完成后再开启，避免覆盖持久化尺寸）。
    void setRememberSizeEnabled(bool enabled) { rememberSizeEnabled_ = enabled; }

signals:
    /// 浮动窗口收到关闭事件时触发（用于及时清理 3D 切线与选中高亮覆盖层）。
    void closing();

protected:
    bool event(QEvent* e) override;
    /// 监听本浮窗及其子对话框（新增通道 / 棋盘格设置 / 热键速查 / 文件对话框等）的
    /// WindowActivate：从 Max 主窗口切回对话框时重新禁用 Max 加速键。
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    void syncOwnerBinding(bool refreshZOrder);
    bool isForegroundOwnedByDock() const;
    void disableMaxAccelerators();
    void restoreMaxAccelerators();

    UVEditorPanel* panel_ = nullptr;
    void* ownerHwnd_ = nullptr;
    QPointer<QWindow> ownerWindow_;
    bool accelDisabled_ = false;       ///< 是否由本窗口关闭了 Max 全局加速键（只恢复自己关掉的）
    bool rememberSizeEnabled_ = false; ///< 是否记录用户手动缩放后的窗口尺寸
};
