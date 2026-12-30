#pragma once

// Phase 6：把编辑器核心操作注册为 3ds Max ActionTable / ActionCallback，
// 暴露给「自定义用户界面（CUI）→ 键盘」快捷键系统（类别 MaxUVEditor）。

#include "EditorActionCatalog.h"

#include <windows.h>
#include <max.h>
#include <actiontable.h>

#include <functional>
#include <memory>
#include <vector>

namespace muvmax {

struct EditorActionsCallbacks;

/// ActionTable + ActionCallback 的生命周期封装。
class EditorActions {
public:
    /// 执行动作（返回是否已执行）。
    using Executor = std::function<bool(int actionId)>;
    /// 查询开关类动作的当前勾选状态。
    using CheckedQuery = std::function<bool(int actionId)>;

    EditorActions() = default;
    ~EditorActions();

    EditorActions(const EditorActions&) = delete;
    EditorActions& operator=(const EditorActions&) = delete;

    /// 注册动作上下文 / 动作表并激活回调；重复调用安全（更新回调后复用同一张表）。
    bool install(Executor executor, CheckedQuery checked = {});
    /// 停用动作表回调；动作表保留在 Max 的 CUI 系统中（由 Max 在退出时释放）。
    void uninstall();
    bool installed() const { return installed_; }
    int actionCount() const;

    /// 动作定义表（按 ID 升序）。
    static const std::vector<EditorActionDef>& definitions();

private:
    ActionTable* table_ = nullptr;
    ActionCallback* callback_ = nullptr;
    std::shared_ptr<EditorActionsCallbacks> callbacks_;
    bool installed_ = false;
};

} // namespace muvmax
