#include "EditorActions.h"

#include <GetCOREInterface.h>
#include <maxapi.h>

#include <cstdio>
#include <cstdlib>
#include <string>

namespace muvmax {

// 动作表 / 上下文 ID：取 32 位随机常量，避免与 Max 内置表（0..7）及其它插件冲突。
namespace {

constexpr ActionTableId kEditorTableId = 0x4D555631;      // 'MUV1'
constexpr ActionContextId kEditorContextId = 0x4D555632;  // 'MUV2'
const MCHAR* const kTableName = _T("MaxUVEditor");
const MCHAR* const kCategoryText = _T("MaxUVEditor - UV 编辑器");

/// 轻量诊断日志：与切线日志一致，仅在 MUV_DEBUG=1 时写 %TEMP%\muv_actions.log。
bool debugLogEnabled()
{
    static const bool enabled = []() {
        char buf[8] = {};
        const DWORD n = ::GetEnvironmentVariableA("MUV_DEBUG", buf, static_cast<DWORD>(sizeof(buf)));
        return n > 0 && buf[0] == '1';
    }();
    return enabled;
}

void traceActions(const char* event, const char* detail = "")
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
    path += L"muv_actions.log";
    FILE* fp = nullptr;
    if (_wfopen_s(&fp, path.c_str(), L"a") != 0 || !fp) {
        return;
    }
    std::fprintf(fp, "%s %s\n", event, detail);
    std::fclose(fp);
}

/// UTF-8 文本（源文件 / 配置均为 UTF-8）转 SDK 宽字符串。
MSTR utf8ToMstr(const char* text)
{
    if (!text || !*text) {
        return MSTR();
    }
    const int n = ::MultiByteToWideChar(CP_UTF8, 0, text, -1, nullptr, 0);
    if (n <= 1) {
        return MSTR();
    }
    std::wstring wide(static_cast<std::size_t>(n - 1), L'\0');
    ::MultiByteToWideChar(CP_UTF8, 0, text, -1, &wide[0], n);
    return MSTR(wide.c_str());
}

class EditorActionCallback : public ActionCallback {
public:
    explicit EditorActionCallback(std::shared_ptr<EditorActionsCallbacks> callbacks)
        : callbacks_(std::move(callbacks))
    {
    }

    BOOL ExecuteAction(int id) override;

private:
    std::shared_ptr<EditorActionsCallbacks> callbacks_;
};

class EditorActionItem : public ActionItem {
public:
    EditorActionItem(const EditorActionDef& def, std::shared_ptr<EditorActionsCallbacks> callbacks)
        : def_(def)
        , callbacks_(std::move(callbacks))
    {
    }

    int GetId() override { return def_.id; }

    BOOL ExecuteAction() override;

    void GetButtonText(MSTR& buttonText) override { buttonText = utf8ToMstr(def_.text); }
    void GetMenuText(MSTR& menuText) override { menuText = utf8ToMstr(def_.text); }
    void GetDescriptionText(MSTR& descText) override { descText = utf8ToMstr(def_.description); }
    void GetCategoryText(MSTR& catText) override { catText = kCategoryText; }

    BOOL IsChecked() override;

    BOOL IsItemVisible() override { return TRUE; }
    BOOL IsEnabled() override { return TRUE; }

    void DeleteThis() override { delete this; }

private:
    EditorActionDef def_;
    std::shared_ptr<EditorActionsCallbacks> callbacks_;
};

} // namespace

struct EditorActionsCallbacks {
    EditorActions::Executor exec;
    EditorActions::CheckedQuery checked;
};

BOOL EditorActionCallback::ExecuteAction(int id)
{
    if (!callbacks_ || !callbacks_->exec) {
        return FALSE;
    }
    return callbacks_->exec(id) ? TRUE : FALSE;
}

BOOL EditorActionItem::ExecuteAction()
{
    if (!callbacks_ || !callbacks_->exec) {
        return FALSE;
    }
    return callbacks_->exec(def_.id) ? TRUE : FALSE;
}

BOOL EditorActionItem::IsChecked()
{
    if (!def_.toggle || !callbacks_ || !callbacks_->checked) {
        return FALSE;
    }
    return callbacks_->checked(def_.id) ? TRUE : FALSE;
}

const std::vector<EditorActionDef>& EditorActions::definitions()
{
    return editorActionDefs();
}

EditorActions::~EditorActions()
{
    // 卸载阶段只停用回调；动作表由 Max 在退出时接管释放。
    if (installed_) {
        uninstall();
    }
}

bool EditorActions::install(Executor executor, CheckedQuery checked)
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        return false;
    }
    IActionManager* am = ip->GetActionManager();
    if (!am) {
        return false;
    }
    if (!callbacks_) {
        callbacks_ = std::make_shared<EditorActionsCallbacks>();
    }
    callbacks_->exec = std::move(executor);
    callbacks_->checked = std::move(checked);

    if (!table_) {
        MSTR tableName(kTableName);
        auto* table = new ActionTable(kEditorTableId, kEditorContextId, tableName);
        for (const EditorActionDef& def : definitions()) {
            table->AppendOperation(new EditorActionItem(def, callbacks_));
        }
        table_ = table;
        // 上下文已存在时返回 FALSE，可忽略。
        am->RegisterActionContext(kEditorContextId, kTableName);
        am->RegisterActionTable(table_);
    }
    delete callback_;
    callback_ = new EditorActionCallback(callbacks_);
    const int activated = am->ActivateActionTable(callback_, kEditorTableId);
    installed_ = true;
    char detail[160];
    std::snprintf(detail, sizeof(detail), "table=0x%lx count=%d activated=%d context=0x%lx",
                  static_cast<unsigned long>(kEditorTableId), actionCount(), activated,
                  static_cast<unsigned long>(kEditorContextId));
    traceActions("ACTIONS_INSTALL", detail);
    return true;
}

void EditorActions::uninstall()
{
    if (!installed_) {
        return;
    }
    Interface* ip = GetCOREInterface();
    IActionManager* am = ip ? ip->GetActionManager() : nullptr;
    if (am && callback_) {
        am->DeactivateActionTable(callback_, kEditorTableId);
    }
    delete callback_;
    callback_ = nullptr;
    installed_ = false;
    traceActions("ACTIONS_UNINSTALL", "");
}

int EditorActions::actionCount() const
{
    return table_ ? table_->Count() : 0;
}

} // namespace muvmax
