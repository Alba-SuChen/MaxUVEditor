// MaxUVEditor 3ds Max 全局插件（.gup）入口。
// Phase 1：GUP 生命周期 -> 初始化 Qt 停靠窗口 -> 注册菜单项 -> 清理。
// Phase 2：场景监听（INodeEventCallback + 防抖）-> 选中对象 UV 读取显示 -> 原生 Undo/Redo 写回验证。
// 实际 UV 编辑界面由共享的 UVEditorPanel（src/uvui）提供，这里只负责 Max 侧接入。
//
// 目标版本：3ds Max 2020（SDK 2020 + Qt 5.11.2 + MSVC v141）。

#include <windows.h>

#include <max.h>
#include <iparamb2.h>
#include <stdmat.h>
#include <TextureMapIndexConstants.h>
#include <gup.h>
#include <guplib.h>
#include <plugapi.h>
#include <imenuman.h>
#include <iMenus.h>
#include <actiontable.h>
#include <modstack.h>
#include <polyobj.h>
#include <triobj.h>
#include <GetCOREInterface.h>
#include <notify.h>
#include <iunwrap.h>
#include <maxscript/maxscript.h>
#include <Qt/QmaxMainWindow.h>
#include <QAction>
#include <QColor>
#include <QDir>
#include <QFileInfo>
#include <QGuiApplication>
#include <QIcon>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QScreen>
#include <QTimer>
#include <QToolBar>

#include <QPointer>
#include <QString>
#include <QWidget>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

#include "MaxUVDockWidget.h"
#include "CheckerMaterial.h"
#include "EditorActions.h"
#include "FocusTrace.h"
#include "MeshBridge.h"
#include "SceneSync.h"
#include "SceneSyncPolicy.h"
#include "SubObjectBridge.h"
#include "UVUndo.h"
#include "UvStateStore.h"
#include "UVViewport.h"
#include "SeamSplineOverlay.h"
#include "ViewportOverlay.h"
#include "muv/Overlay3D.h"
#include "UiPrefs.h"
#include "muv/UvEdit.h"
#include "muv/UvPersist.h"

#define MAXUVDOCK_CLASS_ID Class_ID(0x7b3a1d44, 0x5c2e6f18)

class MaxUVDockGUP;
class MaxUVDockMenuCallback;

namespace {

enum : UINT {
    kMenuItemOpenEditor = 1,
    kMenuItemRefresh = 2,
    kMenuItemOffsetUv = 3,
};

HINSTANCE g_hInstance = nullptr;
MaxUVDockGUP* g_gup = nullptr;

// 3ds Max 默认 UVW 通道编号（Mesh::mapVerts(1) / MNMesh::M(1) 均为通道 1）。
constexpr int kUvMapChannel = 1;

/// UV to 3D sub-object selection sync switch: off by default because SetSubObjectLevel /
/// NotifyDependents in the writeback activates the Max main window and steals dock focus.
/// Create %TEMP%\\muv_enable_3d_sync.flag to enable.
bool sync3dSelectionEnabled()
{
    wchar_t dir[MAX_PATH];
    const DWORD n = ::GetTempPathW(MAX_PATH, dir);
    if (n == 0 || n >= MAX_PATH) {
        return false;
    }
    std::wstring path(dir);
    path += L"muv_enable_3d_sync.flag";
    return ::GetFileAttributesW(path.c_str()) != INVALID_FILE_ATTRIBUTES;
}

std::uint64_t mixSig(std::uint64_t h, std::uint64_t v)
{
    h ^= v;
    return h * 1099511628211ULL;
}

std::uint64_t mixSigFloat(std::uint64_t h, float v)
{
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    return mixSig(h, bits);
}

std::uint64_t mixClassId(std::uint64_t h, const Class_ID& id)
{
    return mixSig(h, (static_cast<std::uint64_t>(static_cast<std::uint32_t>(id.PartA())) << 32)
                         | static_cast<std::uint32_t>(id.PartB()));
}

/// 重绘兜底用的轻量“模型签名”：节点句柄 + 变换 + 修改器栈 + 求值几何顶点 / 面数 + 顶点位置。
/// 仅用于检测 SceneSync 事件监听可能遗漏的改动（脚本 / 插件 / 撤销恢复等），不参与正常同步路径。
std::uint64_t computeModelSignature(Interface* ip, INode* node)
{
    if (!ip || !node) {
        return 0;
    }
    const TimeValue t = ip->GetTime();
    std::uint64_t h = 1469598103934665603ULL;
    h = mixSig(h, static_cast<std::uint64_t>(Animatable::GetHandleByAnim(node)));
    const Matrix3 tm = node->GetObjectTM(t);
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 3; ++c) {
            h = mixSigFloat(h, tm[r][c]);
        }
    }

    Object* ref = node->GetObjectRef();
    Object* base = ref;
    if (ref && ref->SuperClassID() == GEN_DERIVOB_CLASS_ID) {
        auto* dobj = static_cast<IDerivedObject*>(ref);
        const int count = dobj->NumModifiers();
        h = mixSig(h, static_cast<std::uint64_t>(count));
        for (int i = 0; i < count; ++i) {
            Modifier* mod = dobj->GetModifier(i);
            if (!mod) {
                continue;
            }
            h = mixSig(h, static_cast<std::uint64_t>(Animatable::GetHandleByAnim(mod)));
            h = mixClassId(h, mod->ClassID());
        }
        base = dobj->GetObjRef();
    }
    if (base) {
        h = mixClassId(h, base->ClassID());
    }

    // 求值结果（对齐渲染 / 读写实际看到的几何）。
    const ObjectState& os = node->EvalWorldState(t);
    Object* obj = os.obj;
    if (!obj) {
        return h;
    }
    h = mixClassId(h, obj->ClassID());
    if (obj->ClassID() == polyObjectClassID) {
        const MNMesh& mm = static_cast<PolyObject*>(obj)->GetMesh();
        h = mixSig(h, static_cast<std::uint64_t>(mm.numv));
        h = mixSig(h, static_cast<std::uint64_t>(mm.numf));
        for (int i = 0; i < mm.numv; ++i) {
            const Point3& p = mm.v[i].p;
            h = mixSigFloat(h, p.x);
            h = mixSigFloat(h, p.y);
            h = mixSigFloat(h, p.z);
        }
    } else if (obj->CanConvertToType(Class_ID(TRIOBJ_CLASS_ID, 0))) {
        TriObject* tri = static_cast<TriObject*>(obj->ConvertToType(t, Class_ID(TRIOBJ_CLASS_ID, 0)));
        if (tri) {
            const Mesh& m = tri->GetMesh();
            h = mixSig(h, static_cast<std::uint64_t>(m.numVerts));
            h = mixSig(h, static_cast<std::uint64_t>(m.numFaces));
            for (int i = 0; i < m.numVerts; ++i) {
                const Point3& p = m.verts[i];
                h = mixSigFloat(h, p.x);
                h = mixSigFloat(h, p.y);
                h = mixSigFloat(h, p.z);
            }
            if (tri != obj) {
                tri->DeleteThis();
            }
        }
    }
    return h;
}

COLORREF parseSeamColor(const QString& hex, COLORREF fallback)
{
    const QColor color(hex);
    if (!color.isValid()) {
        return fallback;
    }
    return RGB(color.red(), color.green(), color.blue());
}

/// 加载 26x26 工具栏及主窗口图标：优先读取同目录 MaxUVEditor_icon.png / .ico（兼容旧名 MaxUVDock_icon.png），缺失时矢量兜底。
QIcon loadMaxToolbarIcon()
{
    wchar_t modulePath[MAX_PATH] = {};
    if (g_hInstance && ::GetModuleFileNameW(g_hInstance, modulePath, MAX_PATH) > 0) {
        const QFileInfo gupInfo(QString::fromWCharArray(modulePath));
        const QDir gupDir = gupInfo.absoluteDir();
        const QString icoPath = gupDir.filePath(QStringLiteral("MaxUVEditor_icon.ico"));
        const QString pngPath = gupDir.filePath(QStringLiteral("MaxUVEditor_icon.png"));
        const QString legacyPng = gupDir.filePath(QStringLiteral("MaxUVDock_icon.png"));
        QIcon icon;
        if (QFileInfo::exists(icoPath)) {
            icon = QIcon(icoPath);
        }
        if (QFileInfo::exists(pngPath)) {
            QPixmap pm(pngPath);
            if (!pm.isNull()) {
                icon.addPixmap(pm.scaled(26, 26, Qt::KeepAspectRatio, Qt::SmoothTransformation));
                icon.addPixmap(pm.scaled(32, 32, Qt::KeepAspectRatio, Qt::SmoothTransformation));
                icon.addPixmap(pm.scaled(64, 64, Qt::KeepAspectRatio, Qt::SmoothTransformation));
            }
        } else if (icon.isNull() && QFileInfo::exists(legacyPng)) {
            QPixmap pm(legacyPng);
            if (!pm.isNull()) {
                icon.addPixmap(pm.scaled(26, 26, Qt::KeepAspectRatio, Qt::SmoothTransformation));
            }
        }
        if (!icon.isNull()) {
            return icon;
        }
    }
    // 兜底矢量图标（26x26 暗蓝底 + 亮青 UV 网格）
    QPixmap fallback(26, 26);
    fallback.fill(Qt::transparent);
    QPainter p(&fallback);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setBrush(QColor(0x3D, 0x5A, 0x73));
    p.setPen(QPen(QColor(0x79, 0xA8, 0xC6), 1.4));
    p.drawRoundedRect(2, 2, 22, 22, 4, 4);
    p.setPen(QPen(QColor(0xE8, 0xF2, 0xF8), 1.3));
    p.drawRect(6, 6, 14, 14);
    p.drawLine(13, 6, 13, 20);
    p.drawLine(6, 13, 20, 13);
    p.setBrush(QColor(0xFF, 0x66, 0x33));
    p.setPen(Qt::NoPen);
    p.drawEllipse(QPointF(13.0, 13.0), 2.2, 2.2);
    return QIcon(fallback);
}

} // namespace

QString extractBitmapPathFromTexmap(Texmap* tex, TimeValue t,
                                    std::unordered_set<Animatable*>& visited, int depth,
                                    QString* firstRawPath)
{
    if (!tex || depth > 16 || !visited.insert(tex).second) {
        return QString();
    }
    if (tex->ClassID() == Class_ID(BMTEX_CLASS_ID, 0)) {
        auto* bm = static_cast<BitmapTex*>(tex);
        MSTR fullPath;
        QString candidate;
        if (bm->GetMap().GetFullFilePath(fullPath) && !fullPath.isNull() && fullPath.Length() > 0) {
            candidate = QString::fromWCharArray(fullPath.data());
        } else if (const MCHAR* raw = bm->GetMapName()) {
            candidate = QString::fromWCharArray(raw);
        }
        candidate = candidate.trimmed();
        if (!candidate.isEmpty()) {
            if (firstRawPath && firstRawPath->isEmpty()) {
                *firstRawPath = candidate;
            }
            if (QFileInfo::exists(candidate)) {
                return candidate;
            }
        }
        return QString();
    }
    const int nSub = tex->NumSubTexmaps();
    for (int i = 0; i < nSub; ++i) {
        if (Texmap* sub = tex->GetSubTexmap(i)) {
            QString found = extractBitmapPathFromTexmap(sub, t, visited, depth + 1, firstRawPath);
            if (!found.isEmpty()) {
                return found;
            }
        }
    }
    const int nPb = tex->NumParamBlocks();
    for (int pbi = 0; pbi < nPb; ++pbi) {
        IParamBlock2* pb = tex->GetParamBlock(pbi);
        if (!pb) {
            continue;
        }
        ParamBlockDesc2* desc = pb->GetDesc();
        if (!desc) {
            continue;
        }
        for (int pi = 0; pi < desc->count; ++pi) {
            const ParamDef& pd = desc->paramdefs[pi];
            if (pd.type == TYPE_TEXMAP) {
                if (Texmap* sub = pb->GetTexmap(pd.ID, t)) {
                    QString found = extractBitmapPathFromTexmap(sub, t, visited, depth + 1, firstRawPath);
                    if (!found.isEmpty()) {
                        return found;
                    }
                }
            }
        }
    }
    return QString();
}

bool isDiffuseSlotName(const QString& lowerName)
{
    return lowerName.contains(QStringLiteral("base_color"))
           || lowerName.contains(QStringLiteral("basecolor"))
           || lowerName.contains(QStringLiteral("base color"))
           || lowerName.contains(QStringLiteral("diffuse"))
           || lowerName.contains(QStringLiteral("albedo"))
           || lowerName == QStringLiteral("color_map");
}

QString extractDiffuseTextureFromMtl(Mtl* mtl, TimeValue t,
                                     std::unordered_set<Animatable*>& visited, int depth,
                                     QString* firstRawPath)
{
    if (!mtl || depth > 16 || !visited.insert(mtl).second) {
        return QString();
    }
    // 1) Multi/Sub-Object 材质：逐子材质查找
    if (mtl->IsMultiMtl()) {
        const int nSub = mtl->NumSubMtls();
        for (int i = 0; i < nSub; ++i) {
            if (Mtl* sub = mtl->GetSubMtl(i)) {
                QString found = extractDiffuseTextureFromMtl(sub, t, visited, depth + 1, firstRawPath);
                if (!found.isEmpty()) {
                    return found;
                }
            }
        }
        return QString();
    }
    // 2) Standard / StdMat2：优先读取 ID_DI（Diffuse Color 槽位）
    if (mtl->ClassID() == Class_ID(DMTL_CLASS_ID, 0) || mtl->ClassID() == Class_ID(DMTL2_CLASS_ID, 0)) {
        if (Texmap* diff = mtl->GetSubTexmap(ID_DI)) {
            QString found = extractBitmapPathFromTexmap(diff, t, visited, depth + 1, firstRawPath);
            if (!found.isEmpty()) {
                return found;
            }
        }
    }
    // 3) PhysicalMaterial / Arnold / VRay / PBR 材质：按 ParamBlock2 参数名匹配 BaseColor / Diffuse
    const int nPb = mtl->NumParamBlocks();
    for (int pbi = 0; pbi < nPb; ++pbi) {
        IParamBlock2* pb = mtl->GetParamBlock(pbi);
        if (!pb) {
            continue;
        }
        ParamBlockDesc2* desc = pb->GetDesc();
        if (!desc) {
            continue;
        }
        for (int pi = 0; pi < desc->count; ++pi) {
            const ParamDef& pd = desc->paramdefs[pi];
            if (pd.type != TYPE_TEXMAP || !pd.int_name) {
                continue;
            }
            const QString pname = QString::fromWCharArray(pd.int_name).toLower();
            if (!isDiffuseSlotName(pname)) {
                continue;
            }
            if (Texmap* sub = pb->GetTexmap(pd.ID, t)) {
                QString found = extractBitmapPathFromTexmap(sub, t, visited, depth + 1, firstRawPath);
                if (!found.isEmpty()) {
                    return found;
                }
            }
        }
    }
    // 4) SubTexmap 槽位名匹配（兼容各类第三方材质）
    const int nTex = mtl->NumSubTexmaps();
    for (int i = 0; i < nTex; ++i) {
        Texmap* sub = mtl->GetSubTexmap(i);
        if (!sub) {
            continue;
        }
        const QString slotName = QString::fromWCharArray(mtl->GetSubTexmapSlotName(i).data()).toLower();
        if (isDiffuseSlotName(slotName)) {
            QString found = extractBitmapPathFromTexmap(sub, t, visited, depth + 1, firstRawPath);
            if (!found.isEmpty()) {
                return found;
            }
        }
    }
    // 5) 包装类材质（Blend / Shell / DoubleSided 等）递归子材质
    const int nSubMtl = mtl->NumSubMtls();
    for (int i = 0; i < nSubMtl; ++i) {
        if (Mtl* sub = mtl->GetSubMtl(i)) {
            QString found = extractDiffuseTextureFromMtl(sub, t, visited, depth + 1, firstRawPath);
            if (!found.isEmpty()) {
                return found;
            }
        }
    }
    // 6) 兜底：若上述槽位未命中，取首个可用 SubTexmap（如自定义材质无命名槽）
    for (int i = 0; i < nTex; ++i) {
        if (Texmap* sub = mtl->GetSubTexmap(i)) {
            QString found = extractBitmapPathFromTexmap(sub, t, visited, depth + 1, firstRawPath);
            if (!found.isEmpty()) {
                return found;
            }
        }
    }
    return QString();
}

void collectAllBitmapPathsFromTexmap(Texmap* tex, TimeValue t,
                                     std::unordered_set<Animatable*>& visited, int depth,
                                     QStringList& outPaths, std::unordered_set<std::wstring>& seenLower,
                                     QString* firstRawPath)
{
    if (!tex || depth > 16 || !visited.insert(tex).second) {
        return;
    }
    if (tex->ClassID() == Class_ID(BMTEX_CLASS_ID, 0)) {
        auto* bm = static_cast<BitmapTex*>(tex);
        MSTR fullPath;
        QString candidate;
        if (bm->GetMap().GetFullFilePath(fullPath) && !fullPath.isNull() && fullPath.Length() > 0) {
            candidate = QString::fromWCharArray(fullPath.data());
        } else if (const MCHAR* raw = bm->GetMapName()) {
            candidate = QString::fromWCharArray(raw);
        }
        candidate = candidate.trimmed();
        if (!candidate.isEmpty()) {
            if (firstRawPath && firstRawPath->isEmpty()) {
                *firstRawPath = candidate;
            }
            if (QFileInfo::exists(candidate)) {
                const std::wstring key = candidate.toLower().toStdWString();
                if (seenLower.insert(key).second) {
                    outPaths.push_back(candidate);
                }
            }
        }
        return;
    }
    const int nSub = tex->NumSubTexmaps();
    for (int i = 0; i < nSub; ++i) {
        if (Texmap* sub = tex->GetSubTexmap(i)) {
            collectAllBitmapPathsFromTexmap(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
        }
    }
    const int nPb = tex->NumParamBlocks();
    for (int pbi = 0; pbi < nPb; ++pbi) {
        IParamBlock2* pb = tex->GetParamBlock(pbi);
        if (!pb) {
            continue;
        }
        ParamBlockDesc2* desc = pb->GetDesc();
        if (!desc) {
            continue;
        }
        for (int pi = 0; pi < desc->count; ++pi) {
            const ParamDef& pd = desc->paramdefs[pi];
            if (pd.type == TYPE_TEXMAP) {
                if (Texmap* sub = pb->GetTexmap(pd.ID, t)) {
                    collectAllBitmapPathsFromTexmap(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
                }
            }
        }
    }
}

void collectAllTexturesFromMtl(Mtl* mtl, TimeValue t,
                               std::unordered_set<Animatable*>& visited, int depth,
                               QStringList& outPaths, std::unordered_set<std::wstring>& seenLower,
                               QString* firstRawPath)
{
    if (!mtl || depth > 16 || !visited.insert(mtl).second) {
        return;
    }
    // 1) Multi/Sub-Object 材质：逐子材质采集
    if (mtl->IsMultiMtl()) {
        const int nSub = mtl->NumSubMtls();
        for (int i = 0; i < nSub; ++i) {
            if (Mtl* sub = mtl->GetSubMtl(i)) {
                collectAllTexturesFromMtl(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
            }
        }
        return;
    }
    // 2) Standard / StdMat2：优先采集 ID_DI（Diffuse Color）
    if (mtl->ClassID() == Class_ID(DMTL_CLASS_ID, 0) || mtl->ClassID() == Class_ID(DMTL2_CLASS_ID, 0)) {
        if (Texmap* diff = mtl->GetSubTexmap(ID_DI)) {
            collectAllBitmapPathsFromTexmap(diff, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
        }
    }
    // 3) ParamBlock2：先采集 BaseColor/Diffuse 槽位，再采集其余全部 TYPE_TEXMAP 槽位
    const int nPb = mtl->NumParamBlocks();
    for (int pass = 0; pass < 2; ++pass) {
        for (int pbi = 0; pbi < nPb; ++pbi) {
            IParamBlock2* pb = mtl->GetParamBlock(pbi);
            if (!pb) {
                continue;
            }
            ParamBlockDesc2* desc = pb->GetDesc();
            if (!desc) {
                continue;
            }
            for (int pi = 0; pi < desc->count; ++pi) {
                const ParamDef& pd = desc->paramdefs[pi];
                if (pd.type != TYPE_TEXMAP) {
                    continue;
                }
                const QString pname = pd.int_name ? QString::fromWCharArray(pd.int_name).toLower() : QString();
                const bool isDiff = isDiffuseSlotName(pname);
                if ((pass == 0 && !isDiff) || (pass == 1 && isDiff)) {
                    continue;
                }
                if (Texmap* sub = pb->GetTexmap(pd.ID, t)) {
                    collectAllBitmapPathsFromTexmap(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
                }
            }
        }
    }
    // 4) SubTexmaps：同样先 Diffuse/BaseColor，再其余所有槽位
    const int nTex = mtl->NumSubTexmaps();
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = 0; i < nTex; ++i) {
            Texmap* sub = mtl->GetSubTexmap(i);
            if (!sub) {
                continue;
            }
            const QString slotName = QString::fromWCharArray(mtl->GetSubTexmapSlotName(i).data()).toLower();
            const bool isDiff = isDiffuseSlotName(slotName);
            if ((pass == 0 && !isDiff) || (pass == 1 && isDiff)) {
                continue;
            }
            collectAllBitmapPathsFromTexmap(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
        }
    }
    // 5) 包装类材质（Blend / Shell / DoubleSided 等）递归子材质
    const int nSubMtl = mtl->NumSubMtls();
    for (int i = 0; i < nSubMtl; ++i) {
        if (Mtl* sub = mtl->GetSubMtl(i)) {
            collectAllTexturesFromMtl(sub, t, visited, depth + 1, outPaths, seenLower, firstRawPath);
        }
    }
}

INode* resolveLiveNodeHandle(std::uint64_t handle)
{
    if (handle == 0 || handle == static_cast<std::uint64_t>(Animatable::kInvalidAnimHandle)) {
        return nullptr;
    }
    Animatable* anim = Animatable::GetAnimByHandle(static_cast<AnimHandle>(handle));
    if (!anim || anim->SuperClassID() != BASENODE_CLASS_ID) {
        return nullptr;
    }
    INode* node = static_cast<INode*>(anim);
    if (node->TestAFlag(A_IS_DELETED) || (!node->IsRootNode() && node->GetParentNode() == nullptr)) {
        return nullptr;
    }
    return node;
}

class MaxUVDockMenuCallback : public DynamicMenuCallback {
public:
    void MenuItemSelected(int itemId) override;
};

class MaxUVDockGUP : public GUP {
public:
    MaxUVDockGUP() = default;
    ~MaxUVDockGUP() override
    {
        uninstallSceneNotifications();
        actions_.uninstall();
        seamOverlay_.uninstall();
        overlay_.uninstall();
        if (sync_) {
            sync_->stop();
            delete sync_;
            sync_ = nullptr;
        }
        ShutdownUi();
        RemoveMaxToolbar();
        checker_.restoreAll(); // 插件卸载：把临时棋盘格材质还原为节点原材质
    }

    // ---- GUP 生命周期 ----
    DWORD Start() override
    {
        g_gup = this;
        RegisterMenu();
        InstallMaxToolbar(0);
        // Phase 6：把编辑器核心操作注册到 Max CUI / 快捷键系统（ActionTable + ActionCallback）。
        actions_.install([this](int id) { return executeEditorAction(id); },
                         [this](int id) { return isEditorActionChecked(id); });

        overlay_.install(); // 3D 视口覆盖层（UV 选中高亮）
        overlay_.setFollowCheck([this]() { checkModelFollow(); }); // 重绘兜底：签名比对未捕获的编辑
        lastFollowSig_ = 0;
        seamOverlay_.setSceneGuard(
            [this]() { if (sync_) sync_->beginExclusive(); },
            [this]() { if (sync_) sync_->endExclusive(true); });
        seamOverlay_.install(); // 3D 切线：冻结样条线，走硬件深度缓冲
        installSceneNotifications(); // 文件打开/重置/新建时失效棋盘格材质缓存，防止悬垂指针崩溃

        sync_ = new SceneSync();
        sync_->setMapChannel(kUvMapChannel);
        sync_->setSink([this](const SyncResult& result) { onSceneSync(result); });
        sync_->setTickHandler([this]() { seamOverlay_.tick(); });
        sync_->start(); // 事件管理器不可用时仍保留菜单与手动刷新能力

        if (dock_ && sync_) {
            sync_->flushNow();
        }
        return GUPRESULT_KEEP;
    }

    void Stop() override
    {
        uninstallSceneNotifications();
        actions_.uninstall();
        seamOverlay_.clear();
        seamOverlay_.uninstall();
        overlay_.clear();
        overlay_.uninstall();
        if (sync_) {
            sync_->stop();
        }
        ShutdownUi();
        RemoveMaxToolbar();
        checker_.restoreAll();
        if (sync_) {
            delete sync_;
            sync_ = nullptr;
        }
        UnregisterMenu();
        g_gup = nullptr;
    }

    void DeleteThis() override { delete this; }

    // ---- 停靠窗口 ----
    void ShowUVEditor()
    {
        Interface* ip = GetCOREInterface();
        if (!ip) {
            return;
        }
        auto* mainWindow = ip->GetQmaxMainWindow();
        if (!mainWindow) {
            return;
        }

        HWND ownerHwnd = reinterpret_cast<HWND>(mainWindow->winId());
        if (!ownerHwnd) {
            ownerHwnd = ip->GetMAXHWnd();
        }
        if (ownerHwnd) {
            if (HWND root = ::GetAncestor(ownerHwnd, GA_ROOT)) {
                ownerHwnd = root;
            }
        }
        QWindow* mainWindowHandle = mainWindow->windowHandle();

        if (!dock_) {
            // 保持 Qt parent 为 nullptr（避免 Qt::Tool owned 窗口激活回环），
            // 改用 Win32 GWLP_HWNDPARENT 与 Qt transientParent 双重绑定至 3ds Max 顶层主窗口：
            // 仅在 Max 内保持位于主视口上方，切换至其他软件时不遮挡。
            dock_ = new MaxUVDockWidget(nullptr);
            dock_->attachOwnerHwnd(ownerHwnd, mainWindowHandle);
            dock_->setWindowIcon(loadMaxToolbarIcon());
            QObject::connect(dock_, &MaxUVDockWidget::closing, dock_, [this]() { onEditorClosed(); });
            QObject::connect(dock_, &QObject::destroyed, dock_, [this]() { onEditorClosed(); });
            // 对照空窗口模式（muv_dock_variant=empty_*）下 panel() 为 nullptr。
            if (UVEditorPanel* panel = dock_->panel()) {
                panel->setSceneMode(true);
                // Phase 4：UV 拖拽编辑 → 写回 Max 并接入原生撤销栈（fade 到 onPanelEdit）
                panel->setEditHandler([this](const std::vector<muv::Vec2>& before, const std::vector<muv::Vec2>& after) {
                    onPanelEdit(before, after);
                });
                // 批次 78：UV 拖拽期间节流实时预览写回 3D 模型（不压入撤销栈，松手后由 onPanelEdit 统一提交）
                panel->setLivePreviewHandler([this](const std::vector<muv::Vec2>& current) {
                    onPanelLivePreview(current);
                });
                // Phase 4：UV 选区变化 → 同步 3D 子对象选择（Editable Poly / Editable Mesh）
                panel->setSelectionHandler([this](muv::SelMode mode, const muv::Selection& selection) {
                    onPanelSelection(mode, selection);
                });
                // 批次 91：点 / 边 / 面 / 孤岛选区变更纳入 3ds Max 原生撤销栈（与 UV 变换撤销互不冲突）
                panel->setSelectionUndoHandler([this](const muv::Selection& before, const muv::Selection& after) {
                    QPointer<UVViewport> vp = (dock_ && dock_->panel()) ? dock_->panel()->viewport() : nullptr;
                    if (!vp) {
                        return;
                    }
                    muvmax::commitUvSelectionChange(
                        before, after,
                        [this, vp](const muv::Selection& restored) {
                            if (!vp) {
                                return;
                            }
                            vp->applyUndoSelection(restored);
                            onPanelSelection(restored.mode, restored);
                        },
                        _T("MaxUVEditor 选择变更"));
                });
                // Phase 5：Split / Weld / Stitch / Flatten 等 UV 拓扑级编辑 → 写回并进入原生撤销栈
                panel->setTopologyEditHandler([this](const muv::UvTopologyEdit& edit) { onPanelTopologyEdit(edit); });
                // P2-12：接缝 / 钉住标记变化 → 持久化到当前节点用户属性（单对象可编辑模式）
                QObject::connect(panel->viewport(), &UVViewport::seamChanged, panel, [this]() { persistUvMarkersToNode(); });
                QObject::connect(panel->viewport(), &UVViewport::pinnedChanged, panel, [this]() { persistUvMarkersToNode(); });
                QObject::connect(panel->viewport(), &UVViewport::interactionEnded, panel, [this]() { flushPendingSceneSync(); });
                // UV 通道管理 / 写回 Max / 打开原生 Edit UVWs
                panel->setSceneCommandHandler([this](const QString& command, int arg0, int arg1, QString* message) {
                    return handleSceneCommand(command, arg0, arg1, message);
                });
                // 棋盘格 → 3D 模型表面映射（无损还原原材质）
                panel->setCheckerMeshHandler([this](const CheckerMeshState& state, QString* message) {
                    return handleCheckerMesh(state, message);
                });
                // 3D 视口覆盖层：「3D面亮」/「3D切线」开关变化时重建覆盖层数据
                panel->setOverlay3DHandler([this](bool, bool) { updateOverlay3D(); });
                // 批次 75：UV 编辑器无选区执行「切开」时，读取 3ds Max 主视口边/面子对象选择
                panel->setSceneSubObjectQueryHandler([this](muv::SubObjectSelection& outSub, QString* reason) {
                    return queryMaxSubObjectForCut(outSub, reason);
                });
                // 锁定模型 UV（Lock UV）开关
                QObject::connect(panel, &UVEditorPanel::uvLockToggled, panel, [this](bool locked) {
                    onUvLockToggled(locked);
                });
                // 偏好持久化：%APPDATA%/MaxUVDock/prefs.json（样式 / Tiling / 强度 / 暗化 / 映射开关 / 背景图 / 视图开关）
                panel->setPrefsPath(uiprefs::defaultPath());
                panel->loadPrefs(nullptr);
                panel->setAvailableChannels({}, currentChannel());
                if (!hasCached_) {
                    panel->setMesh(nullptr, QString::fromUtf8("未选中对象"));
                    panel->setNotice(QString::fromUtf8("在 3ds Max 中选择一个 Editable Poly / Editable Mesh 对象"));
                }
            }
            // 独立浮动工具窗口：不加入 Max 停靠区，首次打开居中于主窗口（不吸附右下角）。
            // 若存在有效已保存尺寸则恢复，否则按 1.415:1 默认尺寸（1104x780，高度不变）并按当前显示器工作区等比钳制。
            QScreen* screen = mainWindow->windowHandle() ? mainWindow->windowHandle()->screen() : nullptr;
            if (!screen) {
                screen = QGuiApplication::screenAt(mainWindow->frameGeometry().center());
            }
            if (!screen) {
                screen = QGuiApplication::primaryScreen();
            }
            const QRect avail = screen ? screen->availableGeometry() : QRect(0, 0, 1920, 1080);
            const UiPrefs prefs = dock_->panel()
                ? dock_->panel()->currentPrefs()
                : uiprefs::load(uiprefs::defaultPath());
            const muvui::WindowSizeResult sz = muvui::resolveWindowSize(
                prefs.windowSizeVersion, prefs.windowWidth, prefs.windowHeight,
                avail.width(), avail.height(), 40);

            const QRect mw = mainWindow->frameGeometry();
            int x = mw.center().x() - sz.width / 2;
            int y = mw.center().y() - sz.height / 2;
            x = qBound(avail.left() + 20, x, qMax(avail.left() + 20, avail.right() - sz.width - 19));
            y = qBound(avail.top() + 20, y, qMax(avail.top() + 20, avail.bottom() - sz.height - 39));
            dock_->setGeometry(x, y, sz.width, sz.height);

            if (UVEditorPanel* panel = dock_->panel()) {
                if (!sz.usedSavedSize || sz.clampedToScreen) {
                    panel->setWindowSizePref(sz.width, sz.height, false);
                }
                if (prefs.windowSizeMigrated || !sz.usedSavedSize) {
                    panel->savePrefs(nullptr);
                }
            }
            dock_->setRememberSizeEnabled(true);

            const char* sourceTag = sz.usedSavedSize
                ? "prefs.json(saved)"
                : (prefs.windowSizeMigrated ? "reset_1104x780(upgraded_old_prefs)" : "default_1104x780");
            char sizeLog[512];
            std::snprintf(
                sizeLog, sizeof(sizeLog),
                "[MaxUVEditor] ShowUVEditor size=%dx%d avail=%dx%d source=%s saved=%dx%d ver=%d clamped=%d",
                sz.width, sz.height, avail.width(), avail.height(), sourceTag,
                prefs.windowWidth, prefs.windowHeight, prefs.windowSizeVersion,
                sz.clampedToScreen ? 1 : 0);
            muvtrace::log("%s", sizeLog);
            ::OutputDebugStringA(sizeLog);
            ::OutputDebugStringA("\n");
        }
        dock_->attachOwnerHwnd(ownerHwnd, mainWindowHandle);
        dock_->show();
        dock_->attachOwnerHwnd(ownerHwnd, mainWindowHandle);
        dock_->raise();
        dock_->activateWindow();
        if (sync_) {
            sync_->flushNow();
        }
    }

    // ---- 菜单动作 ----
    void RefreshSelected()
    {
        ShowUVEditor();
        if (sync_) {
            sync_->flushNow();
        }
    }

    // ---- Phase 6：ActionTable / CUI 快捷键动作分派 ----
    /// 执行 CUI / 快捷键动作；除「打开 / 刷新」外均先显示编辑器窗口再交给面板工具箱。
    bool executeEditorAction(int id)
    {
        if (id == muvmax::kActOpenEditor) {
            ShowUVEditor();
            return true;
        }
        if (id == muvmax::kActRefreshSelected) {
            RefreshSelected();
            return true;
        }
        ShowUVEditor();
        UVEditorPanel* panel = dock_ ? dock_->panel() : nullptr;
        if (!panel) {
            return false;
        }
        // 插件层特殊分派：工具模式与 3D 视口显示开关（面板直接方法）；其余动作统一
        // 通过 EditorActionCatalog 的映射表交给 UVEditorPanel::triggerToolkitAction。
        switch (id) {
        case muvmax::kActToolSelect: panel->setToolMode(0); return true;
        case muvmax::kActToolMove: panel->setToolMode(1); return true;
        case muvmax::kActToolRotate: panel->setToolMode(2); return true;
        case muvmax::kActToolScale: panel->setToolMode(3); return true;
        case muvmax::kActFaceFill3d:
            panel->setHighlight3dFaceFill(!panel->highlight3dFaceFill());
            return true;
        case muvmax::kActShowSeams3d:
            panel->setShow3dSeams(!panel->show3dSeams());
            return true;
        default:
            break;
        }
        const char* toolkitId = muvmax::editorActionToolkitId(id);
        if (!toolkitId || !*toolkitId) {
            return false;
        }
        panel->triggerToolkitAction(QString::fromLatin1(toolkitId));
        return true;
    }

    /// 开关类动作的勾选状态（CUI 按钮 / 菜单勾号）；编辑器未打开时一律未勾选。
    bool isEditorActionChecked(int id)
    {
        UVEditorPanel* panel = dock_ ? dock_->panel() : nullptr;
        if (!panel) {
            return false;
        }
        switch (id) {
        case muvmax::kActModeVertex: return panel->selModeIndex() == 0;
        case muvmax::kActModeEdge: return panel->selModeIndex() == 1;
        case muvmax::kActModeFace: return panel->selModeIndex() == 2;
        case muvmax::kActModeIsland: return panel->selModeIndex() == 3;
        case muvmax::kActToolSelect: return panel->toolMode() == 0;
        case muvmax::kActToolMove: return panel->toolMode() == 1;
        case muvmax::kActToolRotate: return panel->toolMode() == 2;
        case muvmax::kActToolScale: return panel->toolMode() == 3;
        case muvmax::kActFaceFill3d: return panel->highlight3dFaceFill();
        case muvmax::kActShowSeams3d: return panel->show3dSeams();
        case muvmax::kActLockUvToggle: return panel->uvLocked();
        default: break;
        }
        UVViewport* vp = panel->viewport();
        if (!vp) {
            return false;
        }
        switch (id) {
        case muvmax::kActViewGrid: return vp->showGrid();
        case muvmax::kActViewFaces: return vp->showFaces();
        case muvmax::kActViewWire: return vp->showWireframe();
        case muvmax::kActViewBorders: return vp->showBorders();
        case muvmax::kActViewIsolate: return vp->isolateSelection();
        case muvmax::kActViewChecker: return vp->showChecker();
        case muvmax::kActViewDim: return vp->checkerDim();
        case muvmax::kActEdgeAlignToggleOverlay: return vp->hasTargetOverlay() && vp->targetOverlayVisible();
        case muvmax::kActHotboxToggle: return vp->hotboxEnabled();
        default: return false;
        }
    }

    /// Phase 2 撤销/重做验收命令：把选中对象的 UV 通道整体沿 U 偏移 +0.1，可 Ctrl+Z / Ctrl+Y。
    void OffsetSelectedUv()
    {
        ShowUVEditor();
        Interface* ip = GetCOREInterface();
        INode* node = displayedNode(ip);
        if (!node) {
            setPanelNotice(QString::fromUtf8("未选中对象或选中对象正在刷新：请先选择一个 Editable Poly / Editable Mesh"));
            return;
        }
        if (!muvmax::isNodeDirectlyEditable(node)) {
            setPanelNotice(QString::fromUtf8("当前对象不可写回：仅支持无修改器的 Editable Poly / Editable Mesh"));
            return;
        }

        const int channel = currentChannel();
        std::vector<muv::Vec2> before;
        std::wstring reason;
        if (!muvmax::readNodeUvArray(node, channel, before, &reason)) {
            setPanelNotice(reason.empty() ? QString::fromUtf8("读取 UV 失败") : QString::fromStdWString(reason));
            return;
        }

        const muv::UvChannelEdit edit =
            muv::UvChannelEdit::offset(before, muv::Vec2{0.1f, 0.0f}, static_cast<std::uint32_t>(channel));
        if (edit.empty()) {
            setPanelNotice(QString::fromUtf8("UV 没有变化"));
            return;
        }

        if (sync_) {
            sync_->beginExclusive();
        }
        const bool ok = muvmax::commitUvEdit(node, channel, edit.after, _T("UV 偏移"),
                                              &SceneSync::requestGlobalRefresh, &reason);
        if (sync_) {
            sync_->endExclusive(ok);
        }
        if (!ok) {
            setPanelNotice(reason.empty() ? QString::fromUtf8("写入 UV 失败") : QString::fromStdWString(reason));
            return;
        }
        // 撤销对象在 Ctrl+Z / Ctrl+Y 后会通过 requestGlobalRefresh 触发重新读取；
        // 这里立即刷新一次让本次写入的结果马上显示。
        if (sync_) {
            sync_->flushNow();
        }
    }

private:
    /// 当前使用的 UV 映射通道（1 = 默认 UVW 通道）。
    int currentChannel() const { return sync_ ? sync_->mapChannel() : kUvMapChannel; }

    /// 校验当前锁定目标（单对象或合并多对象）是否全部仍存活。
    bool isLockTargetAlive() const
    {
        if (!lockState_.hasTarget()) {
            return false;
        }
        if (lockState_.merged) {
            for (const std::uint64_t h : lockState_.mergedHandles) {
                if (!resolveLiveNodeHandle(h)) {
                    return false;
                }
            }
            return true;
        }
        return resolveLiveNodeHandle(lockState_.primaryHandle) != nullptr;
    }

    void onUvLockToggled(bool locked)
    {
        if (!locked) {
            lockState_.unlock();
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        bool ok = false;
        if (hasCached_ && cached_.hasSelection) {
            if (cached_.merged && !cached_.parts.empty()) {
                std::vector<std::uint64_t> handles;
                handles.reserve(cached_.parts.size());
                for (const muv::MeshPart& p : cached_.parts) {
                    handles.push_back(p.nodeKey);
                }
                ok = lockState_.lockMerged(handles);
            } else if (cached_.nodeHandle != 0) {
                ok = lockState_.lockSingle(cached_.nodeHandle);
            }
        }
        if (!ok || !isLockTargetAlive()) {
            lockState_.unlock();
            if (dock_ && dock_->panel()) {
                dock_->panel()->setUvLocked(false, false);
            }
            setPanelNotice(QString::fromUtf8("当前没有可锁定的模型 UV"));
        }
    }

    /// 锁定状态下若目标当前未被 Max 选中，直接按已保存 AnimHandle 刷新面板通道与 UV 快照；
    /// 否则走常规 SceneSync::flushNow()。
    void refreshLockedOrFlush(Interface* ip)
    {
        if (!lockState_.locked) {
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        if (!isLockTargetAlive()) {
            lockState_.unlock();
            if (dock_ && dock_->panel()) {
                dock_->panel()->setUvLocked(false, false);
            }
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        if (!ip) {
            return;
        }
        const TimeValue t = ip->GetTime();
        const int ch = currentChannel();
        if (!lockState_.merged) {
            INode* node = resolveLiveNodeHandle(lockState_.primaryHandle);
            if (!node) {
                return;
            }
            SyncResult r;
            r.hasSelection = true;
            r.nodeHandle = lockState_.primaryHandle;
            r.nodeUnchanged = true;
            r.selectedCount = 1;
            r.activeChannel = ch;
            muvmax::listNodeUvChannels(node, r.channels, nullptr);
            if (r.channels.empty()) {
                r.channels.push_back(1);
            }
            muvmax::ReadMeshResult rm;
            std::wstring reason;
            if (muvmax::readNodeMesh(node, t, ch, rm, &reason)) {
                r.mesh = std::make_shared<muv::Mesh>(std::move(rm.mesh));
                r.writable = rm.writable;
                r.hasUvChannel = rm.hasUvChannel;
                r.hasModifiers = rm.hasModifiers;
                r.label = QString::fromWCharArray(node->GetName());
                r.notice = cached_.notice;
                onSceneSync(r);
            }
        } else {
            std::vector<INode*> nodes;
            if (!displayedNodes(ip, nodes) || nodes.empty()) {
                return;
            }
            std::vector<muv::Mesh> meshes;
            std::vector<std::uint64_t> keys;
            std::vector<int> commonCh;
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                muvmax::ReadMeshResult rm;
                if (!muvmax::readNodeMesh(nodes[i], t, ch, rm, nullptr) || !rm.writable) {
                    return;
                }
                meshes.push_back(std::move(rm.mesh));
                keys.push_back(lockState_.mergedHandles[i]);
                std::vector<int> chans;
                muvmax::listNodeUvChannels(nodes[i], chans, nullptr);
                if (i == 0) {
                    commonCh = chans;
                } else {
                    std::vector<int> inter;
                    for (int c : commonCh) {
                        if (std::find(chans.begin(), chans.end(), c) != chans.end()) {
                            inter.push_back(c);
                        }
                    }
                    commonCh = std::move(inter);
                }
            }
            std::vector<const muv::Mesh*> meshPtrs;
            meshPtrs.reserve(meshes.size());
            for (const muv::Mesh& m : meshes) {
                meshPtrs.push_back(&m);
            }
            muv::MergedMesh mm;
            if (muv::mergeMeshes(meshPtrs, mm)) {
                for (std::size_t i = 0; i < mm.parts.size() && i < keys.size(); ++i) {
                    mm.parts[i].nodeKey = keys[i];
                }
                SyncResult r;
                r.hasSelection = true;
                r.writable = true;
                r.hasUvChannel = true;
                r.merged = true;
                r.nodeHandle = lockState_.primaryHandle;
                r.nodeUnchanged = true;
                r.selectedCount = static_cast<int>(nodes.size());
                r.activeChannel = ch;
                r.channels = commonCh.empty() ? std::vector<int>{1} : commonCh;
                r.parts = std::move(mm.parts);
                r.mesh = std::make_shared<muv::Mesh>(std::move(mm.mesh));
                r.label = cached_.label;
                r.notice = cached_.notice;
                onSceneSync(r);
            }
        }
    }

    /// 当前面板正在显示 / 允许写回的节点。
    /// 锁定模式下按已保存 AnimHandle 判活返回；非锁定模式下按当前选中对象句柄校验。
    INode* displayedNode(Interface* ip) const
    {
        if (!ip || !hasCached_ || cached_.nodeHandle == 0) {
            return nullptr;
        }
        if (lockState_.locked) {
            if (!isLockTargetAlive()) {
                return nullptr;
            }
            return resolveLiveNodeHandle(lockState_.primaryHandle);
        }
        if (ip->GetSelNodeCount() <= 0) {
            return nullptr;
        }
        INode* node = ip->GetSelNode(0);
        if (!node) {
            return nullptr;
        }
        if (static_cast<std::uint64_t>(Animatable::GetHandleByAnim(node)) != cached_.nodeHandle) {
            return nullptr;
        }
        return node;
    }

    /// 批次 31：多物体合并模式下按分片句柄校验当前选中对象集合，并按 parts 顺序返回各节点。
    /// 锁定模式下按已保存 AnimHandle 列表判活返回。
    bool displayedNodes(Interface* ip, std::vector<INode*>& nodes) const
    {
        nodes.clear();
        if (!ip || !hasCached_ || !cached_.merged || cached_.parts.empty()) {
            return false;
        }
        if (lockState_.locked && lockState_.merged) {
            if (lockState_.mergedHandles.size() != cached_.parts.size()) {
                return false;
            }
            for (const std::uint64_t h : lockState_.mergedHandles) {
                INode* n = resolveLiveNodeHandle(h);
                if (!n) {
                    nodes.clear();
                    return false;
                }
                nodes.push_back(n);
            }
            return true;
        }
        const int selCount = ip->GetSelNodeCount();
        if (selCount != static_cast<int>(cached_.parts.size())) {
            return false;
        }
        std::vector<INode*> selected;
        selected.reserve(static_cast<std::size_t>(selCount));
        for (int i = 0; i < selCount; ++i) {
            if (INode* n = ip->GetSelNode(i)) {
                selected.push_back(n);
            }
        }
        if (selected.size() != cached_.parts.size()) {
            return false;
        }
        std::vector<bool> used(selected.size(), false);
        for (const muv::MeshPart& part : cached_.parts) {
            INode* found = nullptr;
            for (std::size_t j = 0; j < selected.size(); ++j) {
                if (!used[j]
                    && static_cast<std::uint64_t>(Animatable::GetHandleByAnim(selected[j])) == part.nodeKey) {
                    used[j] = true;
                    found = selected[j];
                    break;
                }
            }
            if (!found) {
                nodes.clear();
                return false;
            }
            nodes.push_back(found);
        }
        return true;
    }

    /// 批次 31：多物体坐标级编辑写回（每对象 UV 切片一次性提交为单条撤销记录）。
    void handleMergedCoordinateEdit(Interface* ip, int channel, const std::vector<muv::Vec2>& before,
                                    const std::vector<muv::Vec2>& after)
    {
        std::vector<INode*> nodes;
        if (!displayedNodes(ip, nodes)) {
            setPanelNotice(QString::fromUtf8("选中对象已切换：本次 UV 变更未写回，正在刷新"));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        std::vector<std::vector<muv::Vec2>> slices;
        std::string splitError;
        if (!muv::splitUvSlices(cached_.parts, after.size(), after, slices, &splitError)) {
            setPanelNotice(QString::fromUtf8("多物体写回失败：%1").arg(QString::fromStdString(splitError)));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        std::vector<std::vector<muv::Vec2>> beforeSlices;
        const bool hasBeforeSlices =
            before.size() == after.size()
            && muv::splitUvSlices(cached_.parts, before.size(), before, beforeSlices, nullptr);
        for (INode* n : nodes) {
            if (!muvmax::isNodeDirectlyEditable(n)) {
                setPanelNotice(QString::fromUtf8("只读对象：多物体 UV 变更已丢弃（仅支持无修改器的 Editable Poly / Editable Mesh）"));
                if (sync_) {
                    sync_->flushNow();
                }
                return;
            }
        }

        if (sync_) {
            sync_->beginExclusive();
        }
        std::wstring reason;
        const bool ok = muvmax::commitMultiUvEdits(nodes, channel, slices, _T("UV 编辑（多物体）"),
                                                   &SceneSync::requestGlobalRefresh, &reason,
                                                   hasBeforeSlices ? &beforeSlices : nullptr);
        if (ok) {
            persistUvMarkersToNode(); // P2-10：多物体写回成功后同步各节点 seam / 钉住标记
            if (hasPendingSceneSync_) {
                committedDuringInteraction_ = true;
            }
        }
        if (sync_) {
            sync_->endExclusive(ok);
        }
        if (!ok) {
            setPanelNotice(reason.empty() ? QString::fromUtf8("多物体 UV 写回失败") : QString::fromStdWString(reason));
            if (sync_) {
                sync_->flushNow(); // 写回失败：重读场景回退到对象真实 UV
            }
            return;
        }
        setPanelNotice(hasCached_ ? cached_.notice : QString());
        updateOverlay3D();
    }

    /// 批次 31：多物体 UV 拓扑级编辑写回（拆分片 → 单条撤销记录 → 重读场景重建规范合并网格）。
    /// P2-10：新增面编辑（UDIM 复制）按分片克隆各对象对应面，同样共用一条原生撤销记录。
    void handleMergedTopologyEdit(Interface* ip, int channel, const muv::UvTopologyEdit& edit)
    {
        std::vector<INode*> nodes;
        if (!displayedNodes(ip, nodes)) {
            reportPanelError(QString::fromUtf8("选中对象已切换：UV 拓扑变更未写回，正在刷新"));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        for (INode* n : nodes) {
            if (!muvmax::isNodeDirectlyEditable(n)) {
                reportPanelError(QString::fromUtf8("只读对象：多物体 UV 拓扑变更已丢弃（仅支持无修改器的 Editable Poly / Editable Mesh）"));
                if (sync_) {
                    sync_->flushNow();
                }
                return;
            }
        }
        const bool faceCopy = !edit.appendedFaceSources.empty();
        if (faceCopy && (!cached_.mesh || cached_.mesh->faces.empty())) {
            reportPanelError(QString::fromUtf8("多物体复制到下一 UDIM 失败：合并网格不可用"));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        std::vector<muv::PartTopologyEdit> partEdits;
        std::string splitError;
        const bool splitOk = faceCopy
                                 ? muv::splitFaceCopyEdit(cached_.parts, *cached_.mesh, edit, partEdits, &splitError)
                                 : muv::splitTopologyEdit(cached_.parts, edit.after.cornerUvs.size(), edit, partEdits, &splitError);
        if (!splitOk) {
            reportPanelError(QString::fromUtf8("多物体拓扑写回失败：%1").arg(QString::fromStdString(splitError)));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        std::vector<muv::UvTopologyEdit> edits(partEdits.size());
        for (std::size_t i = 0; i < partEdits.size(); ++i) {
            edits[i].channel = static_cast<std::uint32_t>(channel);
            edits[i].before = std::move(partEdits[i].before);
            edits[i].after = std::move(partEdits[i].after);
            edits[i].appendedFaceSources = std::move(partEdits[i].appendedFaceSources);
        }

        if (sync_) {
            sync_->beginExclusive();
        }
        std::wstring reason;
        const MCHAR* undoTitle = faceCopy ? _T("UV 复制到下一 UDIM（多物体）") : _T("UV 拓扑编辑（多物体）");
        const bool ok = faceCopy
                            ? muvmax::commitMultiUvFaceCopy(nodes, channel, edits, undoTitle,
                                                            &SceneSync::requestGlobalRefresh, &reason)
                            : muvmax::commitMultiUvTopologyEdits(nodes, channel, edits, undoTitle,
                                                                 &SceneSync::requestGlobalRefresh, &reason);
        if (ok) {
            persistUvMarkersToNode(); // P2-10：多物体拓扑编辑成功后同步各节点 seam / 钉住标记
            if (hasPendingSceneSync_) {
                committedDuringInteraction_ = true;
            }
        }
        if (sync_) {
            sync_->endExclusive(ok);
        }
        if (!ok) {
            reportPanelError(reason.empty() ? QString::fromUtf8("多物体 UV 拓扑写回失败") : QString::fromStdWString(reason));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        if (sync_) {
            sync_->clearPushedSubSelection();
            sync_->flushNow(); // 拓扑变化后从场景重建规范分片布局（分片 UV 区间重新对齐）
        }
        setPanelNotice(hasCached_ ? cached_.notice : QString());
        updateOverlay3D();
    }

    /// 批次 31：多物体「写回 UV 到 3ds Max」：只提交有变化的节点，单条撤销记录。
    bool pushMergedToMax(Interface* ip, QString* message)
    {
        auto fail = [message](const QString& text) {
            if (message) {
                *message = text;
            }
            return false;
        };
        UVEditorPanel* panel = dock_ ? dock_->panel() : nullptr;
        const std::shared_ptr<const muv::Mesh> mesh = panel ? panel->currentMesh() : nullptr;
        if (!mesh) {
            return fail(QString::fromUtf8("未选中对象"));
        }
        std::vector<INode*> nodes;
        if (!displayedNodes(ip, nodes)) {
            return fail(QString::fromUtf8("选中对象已切换，请稍后重试"));
        }
        std::vector<std::vector<muv::Vec2>> slices;
        std::string splitError;
        if (!muv::splitUvSlices(cached_.parts, mesh->uvs.size(), mesh->uvs, slices, &splitError)) {
            return fail(QString::fromUtf8("UV 分片与合并网格不一致：%1").arg(QString::fromStdString(splitError)));
        }
        const int channel = currentChannel();
        std::vector<INode*> changedNodes;
        std::vector<std::vector<muv::Vec2>> changedAfters;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            if (!muvmax::isNodeDirectlyEditable(nodes[i])) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 写回"));
            }
            std::vector<muv::Vec2> current;
            std::wstring reason;
            if (!muvmax::readNodeUvArray(nodes[i], channel, current, &reason)) {
                return fail(reason.empty() ? QString::fromUtf8("读取 Max 当前 UV 失败") : QString::fromStdWString(reason));
            }
            if (current.size() != slices[i].size()) {
                return fail(QString::fromUtf8("UV 顶点数量与 Max 不一致，无法写回"));
            }
            if (current != slices[i]) {
                changedNodes.push_back(nodes[i]);
                changedAfters.push_back(std::move(slices[i]));
            }
        }
        if (changedNodes.empty()) {
            return fail(QString::fromUtf8("当前 UV 与 Max 中一致，无需写回"));
        }
        {
            FocusGuard focusGuard(dock_);
            if (sync_) {
                sync_->beginExclusive();
            }
            std::wstring reason;
            const bool ok = muvmax::commitMultiUvEdits(changedNodes, channel, changedAfters, _T("UV 写回 Max（多物体）"),
                                                       &SceneSync::requestGlobalRefresh, &reason);
            if (sync_) {
                sync_->endExclusive(ok);
            }
            if (!ok) {
                return fail(reason.empty() ? QString::fromUtf8("写回 Max 失败") : QString::fromStdWString(reason));
            }
        }
        if (message) {
            *message = QString::fromUtf8("已将 %1 个对象的 UV 写回 Max 通道 %2")
                           .arg(static_cast<int>(changedNodes.size()))
                           .arg(channel);
        }
        return true;
    }

    /// 批次 46：多物体合并模式下新建 / 复制 UV 通道（对全部选中对象生效，共用一条原生撤销记录）。
    /// isNew=true：target=arg0、source=arg1（0=平面投影生成初始 UV）；isNew=false：source=arg0、target=arg1。
    bool commitMergedChannelState(Interface* ip, bool isNew, int arg0, int arg1, QString* message)
    {
        auto fail = [message](const QString& text) {
            if (message) {
                *message = text;
            }
            return false;
        };
        auto succeed = [message](const QString& text) {
            if (message) {
                *message = text;
            }
            return true;
        };
        auto reasonText = [](const std::wstring& reason, const char* fallback) {
            return reason.empty() ? QString::fromUtf8(fallback) : QString::fromStdWString(reason);
        };
        if (!ip) {
            return fail(QString::fromUtf8("3ds Max 未就绪"));
        }
        std::vector<INode*> nodes;
        if (!displayedNodes(ip, nodes) || nodes.empty()) {
            return fail(QString::fromUtf8("选中对象已切换，请稍后重试"));
        }
        const int target = isNew ? arg0 : arg1;
        const int source = isNew ? arg1 : arg0;
        const QString opName = isNew ? QString::fromUtf8("新建") : QString::fromUtf8("复制");
        if (target < 1 || target >= MAX_MESHMAPS) {
            return fail(QString::fromUtf8("目标通道号超出范围（1-99）"));
        }
        if (source < 0 || source >= MAX_MESHMAPS || (!isNew && source < 1)) {
            return fail(QString::fromUtf8("源通道号超出范围"));
        }
        if (source >= 1 && source == target) {
            return fail(QString::fromUtf8("源通道与目标通道相同"));
        }
        for (INode* n : nodes) {
            if (!n || !muvmax::isNodeDirectlyEditable(n)) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh %1 UV 通道").arg(opName));
            }
        }
        std::vector<muv::UvState> afters(nodes.size());
        int existedCount = 0;
        for (std::size_t i = 0; i < nodes.size(); ++i) {
            INode* n = nodes[i];
            const QString nodeName = QString::fromWCharArray(n->GetName());
            std::wstring genReason;
            if (isNew && source == 0) {
                if (!muvmax::makePlanarUvState(n, afters[i], &genReason)) {
                    return fail(QString::fromUtf8("对象「%1」生成平面投影初始 UV 失败：%2")
                                    .arg(nodeName)
                                    .arg(reasonText(genReason, "几何为空或类型不支持")));
                }
            } else if (!muvmax::readNodeUvState(n, source, afters[i], &genReason)) {
                // 源通道必须对每个选中对象都可用，否则整体不写回。
                return fail(QString::fromUtf8("对象「%1」的源通道 Channel %2 不存在或为空：%3")
                                .arg(nodeName)
                                .arg(source)
                                .arg(reasonText(genReason, "读取源通道失败")));
            }
            muv::UvState before;
            if (muvmax::readNodeUvState(n, target, before, nullptr)) {
                ++existedCount;
            }
        }

        int changedCount = 0;
        {
            FocusGuard focusGuard(dock_);
            if (sync_) {
                sync_->beginExclusive();
            }
            std::wstring reason;
            const MCHAR* undoTitle = isNew ? _T("UV 新建通道（多物体）") : _T("UV 复制通道（多物体）");
            const bool ok = muvmax::commitMultiUvChannelStates(nodes, target, afters, true, undoTitle,
                                                               &SceneSync::requestGlobalRefresh, &reason,
                                                               &changedCount);
            if (sync_) {
                sync_->endExclusive();
            }
            if (!ok) {
                return fail(reasonText(reason, isNew ? "新建 UV 通道失败" : "复制 UV 通道失败"));
            }
        }
        if (sync_) {
            sync_->clearPushedSubSelection();
            sync_->setMapChannel(target);
            sync_->flushNow(); // 通道写回后刷新，合并网格读取新通道（全部对象已启用目标通道）
        }

        const int total = static_cast<int>(nodes.size());
        const int skipped = total - changedCount;
        const QString skipNote = skipped > 0
                                     ? QString::fromUtf8("；%1 个对象通道内容一致未改动").arg(skipped)
                                     : QString();
        if (isNew) {
            const QString sourceText = source >= 1 ? QString::fromUtf8("复制自 Channel %1").arg(source)
                                                   : QString::fromUtf8("平面投影");
            if (existedCount <= 0) {
                return succeed(QString::fromUtf8("已为 %1 个对象新建 Channel %2（%3）%4")
                                   .arg(total)
                                   .arg(target)
                                   .arg(sourceText)
                                   .arg(skipNote));
            }
            if (existedCount >= total) {
                return succeed(QString::fromUtf8("已为 %1 个对象覆盖 Channel %2（%3）%4")
                                   .arg(total)
                                   .arg(target)
                                   .arg(sourceText)
                                   .arg(skipNote));
            }
            return succeed(QString::fromUtf8("已为 %1 个对象设置 Channel %2（新建 %3 · 覆盖 %4；%5）%6")
                               .arg(total)
                               .arg(target)
                               .arg(total - existedCount)
                               .arg(existedCount)
                               .arg(sourceText)
                               .arg(skipNote));
        }
        const QString coverNote = existedCount > 0
                                      ? QString::fromUtf8("（覆盖 %1 个原通道）").arg(existedCount)
                                      : QString();
        return succeed(QString::fromUtf8("已将 %1 个对象的 Channel %2 复制到 Channel %3%4%5")
                           .arg(total)
                           .arg(source)
                           .arg(target)
                           .arg(coverNote)
                           .arg(skipNote));
    }

    /// 面板场景命令（UV 通道管理 / 写回 Max / 打开原生 Edit UVWs）。
    bool handleSceneCommand(const QString& command, int arg0, int arg1, QString* message)
    {
        auto fail = [message](const QString& text) {
            if (message) {
                *message = text;
            }
            return false;
        };
        auto succeed = [message](const QString& text) {
            if (message) {
                *message = text;
            }
            return true;
        };
        auto reasonText = [](const std::wstring& reason, const char* fallback) {
            return reason.empty() ? QString::fromUtf8(fallback) : QString::fromStdWString(reason);
        };

        Interface* ip = GetCOREInterface();
        // 面板显示对象与当前选中对象一致时才允许操作；切换中的防抖窗口里按命令各自返回明确原因。
        // （checker_restore 不依赖节点，选中为空时仍需工作。）
        INode* node = displayedNode(ip);

        // 批次 31/46：多物体合并模式下仅「转为 Editable Poly」仍要求先单选对象；
        // 通道新建 / 复制对全部选中对象生效，原生 Edit UVWs 为单对象窗口（打开首个选中对象）。
        if (cached_.merged && (command == QStringLiteral("convert_editable")
                               || command == QStringLiteral("can_convert_editable"))) {
            return fail(QString::fromUtf8("多物体合并模式不支持该操作：请先单选一个对象再执行"));
        }

        if (command == QStringLiteral("set_channel")) {            const int channel = arg0;
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (channel < 1 || channel >= MAX_MESHMAPS) {
                return fail(QString::fromUtf8("通道号超出范围（1-99）"));
            }
            if (cached_.merged) {
                // 合并模式要求所有选中对象都启用目标通道。
                std::vector<INode*> selNodes;
                if (!displayedNodes(ip, selNodes)) {
                    return fail(QString::fromUtf8("选中对象已切换，请稍后重试"));
                }
                for (INode* n : selNodes) {
                    std::vector<int> chans;
                    std::wstring reason;
                    if (!muvmax::listNodeUvChannels(n, chans, &reason)) {
                        return fail(QString::fromUtf8("对象 %1 无法枚举 UV 通道").arg(QString::fromWCharArray(n->GetName())));
                    }
                    if (std::find(chans.begin(), chans.end(), channel) == chans.end()) {
                        return fail(QString::fromUtf8("对象 %1 没有启用的 Channel %2")
                                        .arg(QString::fromWCharArray(n->GetName()))
                                        .arg(channel));
                    }
                }
            }
            std::vector<int> channels;
            std::wstring reason;
            if (!muvmax::listNodeUvChannels(node, channels, &reason)) {
                return fail(reasonText(reason, "该对象无法枚举 UV 通道"));
            }
            if (std::find(channels.begin(), channels.end(), channel) == channels.end()) {
                return fail(QString::fromUtf8("对象没有启用的 Channel %1").arg(channel));
            }
            if (sync_) {
                sync_->setMapChannel(channel);
            }
            refreshLockedOrFlush(ip);
            return succeed(QString::fromUtf8("当前通道：Channel %1").arg(channel));
        }

        if (command == QStringLiteral("channel_new")) {
            const int target = arg0;
            const int copyFrom = arg1;
            if (cached_.merged) {
                return commitMergedChannelState(ip, true, target, copyFrom, message);
            }
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (target < 1 || target >= MAX_MESHMAPS) {
                return fail(QString::fromUtf8("目标通道号超出范围（1-99）"));
            }
            if (!muvmax::isNodeDirectlyEditable(node)) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 新建 UV 通道"));
            }
            if (copyFrom == target) {
                return fail(QString::fromUtf8("源通道与目标通道相同"));
            }
            muv::UvState after;
            std::wstring reason;
            if (copyFrom >= 1) {
                if (copyFrom >= MAX_MESHMAPS) {
                    return fail(QString::fromUtf8("源通道号超出范围"));
                }
                if (!muvmax::readNodeUvState(node, copyFrom, after, &reason)) {
                    return fail(reasonText(reason, "读取源通道失败"));
                }
            } else if (!muvmax::makePlanarUvState(node, after, &reason)) {
                return fail(reasonText(reason, "生成平面投影初始 UV 失败"));
            }
            bool existed = false;
            {
                muv::UvState tmp;
                existed = muvmax::readNodeUvState(node, target, tmp, nullptr);
            }
            {
                FocusGuard focusGuard(dock_);
                if (sync_) {
                    sync_->beginExclusive();
                }
                const bool ok = muvmax::commitUvChannelState(node, target, after, true, _T("UV 新建通道"),
                                                              &SceneSync::requestGlobalRefresh, &reason);
                if (sync_) {
                    sync_->endExclusive();
                }
                if (!ok) {
                    return fail(reasonText(reason, "新建 UV 通道失败"));
                }
            }
            if (sync_) {
                sync_->clearPushedSubSelection();
                sync_->setMapChannel(target);
                sync_->flushNow();
            }
            return succeed(QString::fromUtf8("%1 Channel %2%3")
                               .arg(existed ? QString::fromUtf8("已覆盖") : QString::fromUtf8("已新建"))
                               .arg(target)
                               .arg(copyFrom >= 1 ? QString::fromUtf8("（复制自 Channel %1）").arg(copyFrom)
                                                  : QString::fromUtf8("（平面投影）")));
        }

        if (command == QStringLiteral("channel_copy")) {
            const int src = arg0;
            const int dst = arg1;
            if (cached_.merged) {
                return commitMergedChannelState(ip, false, src, dst, message);
            }
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (src < 1 || src >= MAX_MESHMAPS || dst < 1 || dst >= MAX_MESHMAPS) {
                return fail(QString::fromUtf8("通道号超出范围（1-99）"));
            }
            if (src == dst) {
                return fail(QString::fromUtf8("源通道与目标通道相同"));
            }
            if (!muvmax::isNodeDirectlyEditable(node)) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 复制 UV 通道"));
            }
            muv::UvState after;
            std::wstring reason;
            if (!muvmax::readNodeUvState(node, src, after, &reason)) {
                return fail(reasonText(reason, "源通道不存在或为空"));
            }
            bool existed = false;
            {
                muv::UvState tmp;
                existed = muvmax::readNodeUvState(node, dst, tmp, nullptr);
            }
            {
                FocusGuard focusGuard(dock_);
                if (sync_) {
                    sync_->beginExclusive();
                }
                const bool ok = muvmax::commitUvChannelState(node, dst, after, true, _T("UV 复制通道"),
                                                              &SceneSync::requestGlobalRefresh, &reason);
                if (sync_) {
                    sync_->endExclusive();
                }
                if (!ok) {
                    return fail(reasonText(reason, "复制 UV 通道失败"));
                }
            }
            if (sync_) {
                sync_->clearPushedSubSelection();
                sync_->setMapChannel(dst);
            }
            refreshLockedOrFlush(ip);
            return succeed(QString::fromUtf8("已将 Channel %1 复制到 Channel %2%3")
                               .arg(src)
                               .arg(dst)
                               .arg(existed ? QString::fromUtf8("（覆盖原通道）") : QString()));
        }

        if (command == QStringLiteral("channel_clear")) {
            const int target = arg0;
            if (target < 1 || target >= MAX_MESHMAPS) {
                return fail(QString::fromUtf8("通道号超出范围（1-99）"));
            }
            auto makeZeroUv = [](INode* n, muv::UvState& out, std::wstring* r) -> bool {
                muv::UvState cur;
                if (muvmax::readNodeUvState(n, 1, cur, r) && !cur.cornerUvs.empty()) {
                    out.uvs = {muv::Vec2{0.0f, 0.0f}};
                    out.cornerUvs.assign(cur.cornerUvs.size(), 0u);
                    return true;
                }
                muvmax::ReadMeshResult rm;
                if (!muvmax::readNodeMesh(n, 0, 1, rm, r) || rm.mesh.corners.empty()) {
                    return false;
                }
                out.uvs = {muv::Vec2{0.0f, 0.0f}};
                out.cornerUvs.assign(rm.mesh.corners.size(), 0u);
                return true;
            };
            if (cached_.merged) {
                std::vector<INode*> selNodes;
                if (!displayedNodes(ip, selNodes) || selNodes.empty()) {
                    return fail(QString::fromUtf8("选中对象已切换，请稍后重试"));
                }
                std::vector<muv::UvState> afters(selNodes.size());
                std::wstring reason;
                for (std::size_t i = 0; i < selNodes.size(); ++i) {
                    if (!muvmax::isNodeDirectlyEditable(selNodes[i])) {
                        return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 清空 UV 通道"));
                    }
                    if (target == 1 && !makeZeroUv(selNodes[i], afters[i], &reason)) {
                        return fail(reasonText(reason, "构造 Channel 1 清零状态失败"));
                    }
                }
                int changedCount = 0;
                {
                    FocusGuard focusGuard(dock_);
                    if (sync_) {
                        sync_->beginExclusive();
                    }
                    const bool ok = muvmax::commitMultiUvChannelStates(
                        selNodes, target, afters, target == 1,
                        target == 1 ? _T("UV 清空通道 1（多物体）") : _T("UV 删除通道（多物体）"),
                        &SceneSync::requestGlobalRefresh, &reason, &changedCount);
                    if (sync_) {
                        sync_->endExclusive();
                    }
                    if (!ok) {
                        return fail(reasonText(reason, "删除 / 清空 UV 通道失败"));
                    }
                }
                if (sync_) {
                    sync_->clearPushedSubSelection();
                    if (target >= 2 && currentChannel() == target) {
                        sync_->setMapChannel(1);
                    }
                }
                refreshLockedOrFlush(ip);
                return succeed(target == 1
                                   ? QString::fromUtf8("已清零 %1 个对象的 Channel 1 UV 坐标").arg(changedCount)
                                   : QString::fromUtf8("已删除 %1 个对象的 Channel %2").arg(changedCount).arg(target));
            }
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (!muvmax::isNodeDirectlyEditable(node)) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 删除 / 清空 UV 通道"));
            }
            muv::UvState after;
            std::wstring reason;
            if (target == 1) {
                if (!makeZeroUv(node, after, &reason)) {
                    return fail(reasonText(reason, "构造 Channel 1 清零状态失败"));
                }
            }
            {
                FocusGuard focusGuard(dock_);
                if (sync_) {
                    sync_->beginExclusive();
                }
                const bool ok = muvmax::commitUvChannelState(
                    node, target, after, target == 1,
                    target == 1 ? _T("UV 清空通道 1") : _T("UV 删除通道"),
                    &SceneSync::requestGlobalRefresh, &reason);
                if (sync_) {
                    sync_->endExclusive();
                }
                if (!ok) {
                    return fail(reasonText(reason, "删除 / 清空 UV 通道失败"));
                }
            }
            if (sync_) {
                sync_->clearPushedSubSelection();
                if (target >= 2 && currentChannel() == target) {
                    sync_->setMapChannel(1);
                }
            }
            refreshLockedOrFlush(ip);
            return succeed(target == 1
                               ? QString::fromUtf8("已将 Channel 1 UV 坐标清零复位为 (0, 0)")
                               : QString::fromUtf8("已删除 Channel %1 并刷新通道列表").arg(target));
        }

        if (command == QStringLiteral("bg_image_pick_model")) {
            std::vector<INode*> candidates;
            if (cached_.merged) {
                displayedNodes(ip, candidates);
            } else if (node) {
                candidates.push_back(node);
            } else if (ip && ip->GetSelNodeCount() > 0) {
                if (INode* sel0 = ip->GetSelNode(0)) {
                    candidates.push_back(sel0);
                }
            }
            if (candidates.empty()) {
                if (dock_ && dock_->panel()) {
                    dock_->panel()->setModelTexturePaths(QStringList());
                }
                return fail(QString::fromUtf8("未选中对象，无法拾取模型贴图"));
            }
            const TimeValue t = ip ? ip->GetTime() : 0;
            bool anyMtl = false;
            QStringList collectedPaths;
            std::unordered_set<std::wstring> seenLower;
            QString firstRawPath;
            for (INode* cand : candidates) {
                Mtl* mtl = checker_.originalMaterialForNode(cand);
                if (!mtl) {
                    continue;
                }
                anyMtl = true;
                std::unordered_set<Animatable*> visited;
                collectAllTexturesFromMtl(mtl, t, visited, 0, collectedPaths, seenLower, &firstRawPath);
            }
            if (dock_ && dock_->panel()) {
                dock_->panel()->setModelTexturePaths(collectedPaths);
            }
            if (!anyMtl) {
                return fail(QString::fromUtf8("当前选中模型未指定材质，无法拾取背景贴图"));
            }
            if (collectedPaths.isEmpty()) {
                if (!firstRawPath.isEmpty()) {
                    return fail(QString::fromUtf8("模型材质中的贴图文件不存在：%1").arg(firstRawPath));
                }
                return fail(QString::fromUtf8("模型材质中未找到可用的 BitmapTex 贴图"));
            }
            if (!dock_ || !dock_->panel()) {
                return fail(QString::fromUtf8("UV 编辑器面板未打开"));
            }
            const QString& foundPath = collectedPaths.front();
            QString loadErr;
            if (!dock_->panel()->loadBackgroundImageFromPath(foundPath, &loadErr)) {
                return fail(loadErr.isEmpty() ? QString::fromUtf8("加载模型贴图失败") : loadErr);
            }
            if (collectedPaths.size() > 1) {
                return succeed(QString::fromUtf8("已拾取模型贴图 (1/%1)：%2")
                                   .arg(collectedPaths.size())
                                   .arg(QFileInfo(foundPath).fileName()));
            }
            return succeed(QString::fromUtf8("已拾取模型贴图到背景：%1").arg(QFileInfo(foundPath).fileName()));
        }

        if (command == QStringLiteral("can_convert_editable")) {
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            std::wstring reason;
            if (!muvmax::canConvertNodeToEditablePoly(node, &reason)) {
                return fail(reasonText(reason, "只读对象无法自动转换为 Editable Poly"));
            }
            return succeed(QString());
        }

        if (command == QStringLiteral("convert_editable")) {
            if (!node) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (muvmax::isNodeDirectlyEditable(node)) {
                return succeed(QString::fromUtf8("对象已可直接编辑"));
            }
            std::wstring reason;
            const QString nodeName = QString::fromWCharArray(node->GetName());
            {
                FocusGuard focusGuard(dock_);
                if (!muvmax::convertNodeToEditablePoly(node, &reason)) {
                    return fail(reasonText(reason, "转换为 Editable Poly 失败"));
                }
            }
            if (sync_) {
                sync_->clearPushedSubSelection();
            }
            if (ip) {
                ip->RedrawViews(ip->GetTime());
            }
            SceneSync::requestGlobalRefresh();
            return succeed(QString::fromUtf8("已将 %1 转为 Editable Poly，正在继续执行工具...").arg(nodeName));
        }

        if (command == QStringLiteral("pull_from_max") || command == QStringLiteral("refresh")) {
            if (!sync_) {
                return fail(QString::fromUtf8("场景同步未就绪"));
            }
            if (sync_) {
                sync_->flushNow();
            }
            return succeed(QString::fromUtf8("已从 3ds Max 重新读取当前对象 UV"));
        }

        // 批次 34：撤回 / 前进 —— 直接驱动 3ds Max 原生撤销栈（编辑器在场景模式下不再维护本地历史）。
        if (command == QStringLiteral("undo") || command == QStringLiteral("redo")) {
            if (!ip) {
                return fail(QString::fromUtf8("3ds Max 未就绪"));
            }
            const bool isUndo = (command == QStringLiteral("undo"));
            {
                FocusGuard focusGuard(dock_);
                const BOOL ok = ExecuteMAXScriptScript(isUndo ? _T("max undo") : _T("max redo"), TRUE, nullptr);
                if (!ok) {
                    return fail(isUndo ? QString::fromUtf8("撤回失败：3ds Max 原生撤销栈中没有可撤回的操作")
                                       : QString::fromUtf8("前进失败：3ds Max 原生重做栈中没有可重做的操作"));
                }
                if (sync_) {
                    sync_->flushNow();
                }
                if (ip) {
                    ip->RedrawViews(ip->GetTime());
                }
            }
            return succeed(isUndo ? QString::fromUtf8("已撤回（3ds Max 原生撤销）")
                                  : QString::fromUtf8("已前进（3ds Max 原生重做）"));
        }

        if (command == QStringLiteral("push_to_max")) {
            if (cached_.merged) {
                return pushMergedToMax(ip, message);
            }
            if (!dock_ || !dock_->panel()) {
                return fail(QString::fromUtf8("UV 编辑器未打开"));
            }
            const std::shared_ptr<const muv::Mesh> mesh = dock_->panel()->currentMesh();
            if (!node || !mesh) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            if (!muvmax::isNodeDirectlyEditable(node)) {
                return fail(QString::fromUtf8("仅支持无修改器的 Editable Poly / Editable Mesh 写回"));
            }
            const int channel = currentChannel();
            std::vector<muv::Vec2> current;
            std::wstring reason;
            if (!muvmax::readNodeUvArray(node, channel, current, &reason)) {
                return fail(reasonText(reason, "读取 Max 当前 UV 失败"));
            }
            if (current.size() != mesh->uvs.size()) {
                return fail(QString::fromUtf8("UV 顶点数量与 Max 不一致，无法写回"));
            }
            if (current == mesh->uvs) {
                return fail(QString::fromUtf8("当前 UV 与 Max 中一致，无需写回"));
            }
            {
                FocusGuard focusGuard(dock_);
                if (sync_) {
                    sync_->beginExclusive();
                }
                const bool ok = muvmax::commitUvEdit(node, channel, mesh->uvs, _T("UV 写回 Max"),
                                                      &SceneSync::requestGlobalRefresh, &reason);
                if (sync_) {
                    sync_->endExclusive(ok);
                }
                if (!ok) {
                    return fail(reasonText(reason, "写回 Max 失败"));
                }
            }
            return succeed(QString::fromUtf8("已将 %1 个 UV 写回 Max 通道 %2")
                               .arg(static_cast<qulonglong>(mesh->uvs.size()))
                               .arg(channel));
        }

        if (command == QStringLiteral("open_native_max")) {
            if (!ip) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            // 批次 46：合并模式下原生 Edit UVWs 为单对象窗口，打开首个选中对象；
            // 其余选中对象不受影响（可单选后各自打开）。
            INode* nativeNode = node;
            int mergedCount = 0;
            if (cached_.merged) {
                std::vector<INode*> nodes;
                if (!displayedNodes(ip, nodes) || nodes.empty()) {
                    return fail(QString::fromUtf8("选中对象已切换，请稍后重试"));
                }
                nativeNode = nodes.front();
                mergedCount = static_cast<int>(nodes.size());
            }
            if (!nativeNode) {
                return fail(QString::fromUtf8("未选中对象"));
            }
            const QString nativeName = QString::fromWCharArray(nativeNode->GetName());
            Modifier* unwrap = nullptr;
            Object* ref = nativeNode->GetObjectRef();
            if (ref && ref->SuperClassID() == GEN_DERIVOB_CLASS_ID) {
                IDerivedObject* dobj = static_cast<IDerivedObject*>(ref);
                for (int i = 0; i < dobj->NumModifiers(); ++i) {
                    Modifier* m = dobj->GetModifier(i);
                    if (m && m->ClassID() == UNWRAP_CLASSID) {
                        unwrap = m;
                        break;
                    }
                }
            }
            bool added = false;
            if (!unwrap) {
                void* instance = ip->CreateInstance(OSM_CLASS_ID, UNWRAP_CLASSID);
                Modifier* mod = static_cast<Modifier*>(instance);
                if (!mod) {
                    return fail(QString::fromUtf8("无法创建 Unwrap UVW 修改器"));
                }
                Interface7* ip7 = GetCOREInterface7();
                if (!ip7 || ip7->AddModifier(*nativeNode, *mod) != 0) {
                    return fail(QString::fromUtf8("添加 Unwrap UVW 修改器失败"));
                }
                unwrap = mod;
                added = true;
            }
            IUnwrapMod* iu = GetIUnwrapInterface(static_cast<Animatable*>(unwrap));
            if (!iu) {
                return fail(QString::fromUtf8("无法获取 Unwrap UVW 接口"));
            }
            const int channel = currentChannel();
            iu->fnSetMapChannel(channel);
            iu->fnUpdatemap();
            ip->SetCommandPanelTaskMode(TASK_MODE_MODIFY);
            if (Interface7* ip7 = GetCOREInterface7()) {
                ip7->SetCurEditObject(unwrap, nativeNode);
            }
            iu->fnEdit();
            if (sync_) {
                sync_->flushNow(); // 新增修改器后对象转为只读预览，刷新面板状态
            }
            if (mergedCount > 1) {
                return succeed(added
                                   ? QString::fromUtf8("已为对象「%1」添加 Unwrap UVW 修改器并打开 Max 原生 Edit UVWs（合并模式仅打开首个对象；该对象转为只读预览）")
                                         .arg(nativeName)
                                   : QString::fromUtf8("已为对象「%1」打开 Max 原生 Edit UVWs（Channel %2；合并模式仅打开首个对象）")
                                         .arg(nativeName)
                                         .arg(channel));
            }
            return succeed(added ? QString::fromUtf8("已添加 Unwrap UVW 修改器并打开 Max 原生 Edit UVWs（带修改器对象在本插件中为只读预览）")
                                 : QString::fromUtf8("已打开 Max 原生 Edit UVWs（Channel %1）").arg(channel));
        }

        if (command == QStringLiteral("checker_restore")) {
            FocusGuard focusGuard(dock_);
            if (sync_) {
                sync_->beginExclusive();
            }
            const int restored = checker_.restoreAll();
            if (sync_) {
                sync_->endExclusive(true);
            }
            checkerState_.onMesh = false;
            if (dock_ && dock_->panel()) {
                // 关闭面板侧的映射开关，避免下次左键开启棋盘格时又覆盖模型材质
                dock_->panel()->setCheckerOnMesh(false);
            }
            return succeed(restored > 0 ? QString::fromUtf8("已还原 %1 个 3D 模型的原始材质").arg(restored)
                                        : QString::fromUtf8("当前没有需要还原的临时棋盘格材质"));
        }

        return fail(QString::fromUtf8("未知的场景命令：%1").arg(command));
    }

    /// 面板棋盘格状态 → 3D 模型表面材质同步（对齐参考实现 _sync_bridge_checker_state）。
    bool handleCheckerMesh(const CheckerMeshState& state, QString* message)
    {
        checkerState_ = state;
        return syncCheckerMaterials(message);
    }

    /// 按最近一次面板状态同步棋盘格材质：关闭映射时无损还原原材质，
    /// 开启时先还原已离开会话的节点，再应用到当前选中的节点。
    bool syncCheckerMaterials(QString* message)
    {
        Interface* ip = GetCOREInterface();
        if (!ip) {
            if (message) {
                *message = QString::fromUtf8("3ds Max 接口不可用");
            }
            return false;
        }

        std::vector<INode*> nodes;
        const int count = ip->GetSelNodeCount();
        nodes.reserve(count > 0 ? count : 0);
        for (int i = 0; i < count; ++i) {
            if (INode* node = ip->GetSelNode(i)) {
                nodes.push_back(node);
            }
        }

        FocusGuard focusGuard(dock_);
        if (sync_) {
            sync_->beginExclusive();
        }
        bool ok = true;
        if (!checkerState_.showChecker || !checkerState_.onMesh) {
            const int restored = checker_.restoreAll();
            if (message) {
                *message = restored > 0 ? QString::fromUtf8("已还原 %1 个 3D 模型的原始材质").arg(restored)
                                        : QString();
            }
        } else {
            muvmax::CheckerMaterialParams params;
            params.styleIndex = checkerState_.styleIndex;
            params.cells = checkerState_.cells;
            params.tilingU = checkerState_.tilingU;
            params.tilingV = checkerState_.tilingV;
            params.mapChannel = currentChannel();
            std::wstring reason;
            const int applied = checker_.syncNodes(nodes, params, &reason);
            ok = !reason.empty() ? false : true;
            if (message) {
                if (!reason.empty()) {
                    *message = QString::fromStdWString(reason);
                } else if (applied > 0) {
                    *message = QString::fromUtf8("棋盘格已映射到 %1 个 3D 模型（Channel %2）")
                                   .arg(applied)
                                   .arg(params.mapChannel);
                } else {
                    *message = QString::fromUtf8("未选中对象：仅 2D 视口显示棋盘格");
                }
            }
        }
        if (sync_) {
            sync_->endExclusive(ok);
        }
        return ok;
    }

    /// 面板写回 3ds Max（SetSubObjectLevel / RedrawViews / NotifyDependents）可能把主窗口
    /// 带到前台。用 RAII 记录写回前浮窗是否持有焦点，仅在"写回前是浮窗、写回后不是"时
    /// 做一次性恢复（覆盖所有提前 return 路径），避免循环抢焦点。
    class FocusGuard {
    public:
        explicit FocusGuard(const QPointer<MaxUVDockWidget>& dock) : dock_(dock)
        {
            if (dock_) {
                wasActive_ = dock_->isActiveForeground();
            }
        }
        ~FocusGuard()
        {
            if (dock_ && wasActive_ && !dock_->isActiveForeground()) {
                dock_->restoreFocus();
            }
        }

    private:
        QPointer<MaxUVDockWidget> dock_;
        bool wasActive_ = false;
    };

    void onEditorClosed()
    {
        seamOverlay_.clear();
        overlay_.clear();
        if (checker_.hasOverride()) {
            if (sync_) {
                sync_->beginExclusive();
            }
            checker_.restoreAll();
            if (sync_) {
                sync_->endExclusive(true);
            }
        }
        lastFollowSig_ = 0;
        if (sync_) {
            sync_->ensurePolling();
        }
    }

    void ShutdownUi()
    {
        seamOverlay_.clear();
        overlay_.clear();
        if (dock_) {
            dock_->hide();
            delete dock_.data();
            dock_ = nullptr;
        }
    }

    /// P2-12 / P2-10：把面板 seam / 钉住标记写入节点用户属性（单对象直接写；多物体合并按分片切片后分别写）。
    void persistUvMarkersToNode()
    {
        if (suppressMarkerPersist_ || !hasCached_ || !dock_ || !dock_->panel()
            || !dock_->panel()->viewport()) {
            return;
        }
        Interface* ip = GetCOREInterface();
        if (!ip) {
            return;
        }
        const std::string payload = dock_->panel()->viewport()->exportUvMarkers();
        muv::PersistedUvMarkers markers;
        if (!muv::decodeUvMarkers(payload, markers)) {
            return;
        }
        if (cached_.merged) {
            std::vector<INode*> nodes;
            if (!displayedNodes(ip, nodes) || nodes.size() != cached_.parts.size()) {
                return; // 选中对象集合已变化：放弃本次写入，避免错写
            }
            for (INode* n : nodes) {
                if (!muvmax::isNodeDirectlyEditable(n)) {
                    return;
                }
            }
            std::vector<muv::PersistedUvMarkers> partMarkers(cached_.parts.size());
            for (std::size_t i = 0; i < cached_.parts.size(); ++i) {
                partMarkers[i] = muv::sliceMarkersForPart(markers, cached_.parts[i]);
            }
            if (sync_) {
                sync_->beginExclusive();
            }
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                muvmax::writeNodeUvMarkers(nodes[i], muv::encodeUvMarkers(partMarkers[i]));
            }
            if (sync_) {
                sync_->endExclusive(true);
            }
            return;
        }
        INode* node = displayedNode(ip);
        if (!node || !muvmax::isNodeDirectlyEditable(node)) {
            return;
        }
        if (sync_) {
            sync_->beginExclusive();
        }
        muvmax::writeNodeUvMarkers(node, payload);
        if (sync_) {
            sync_->endExclusive(true);
        }
    }

    void flushPendingSceneSync()
    {
        const bool hasPending = hasPendingSceneSync_;
        const bool committed = committedDuringInteraction_;
        hasPendingSceneSync_ = false;
        committedDuringInteraction_ = false;
        if (!hasPending) {
            return;
        }
        SyncResult pending = std::move(pendingSceneSync_);
        pendingSceneSync_ = SyncResult{};
        const bool sameNode = hasCached_ && pending.nodeHandle == cached_.nodeHandle
                              && pending.merged == cached_.merged;
        const std::shared_ptr<const muv::Mesh> curMesh =
            (dock_ && dock_->panel()) ? dock_->panel()->currentMesh() : nullptr;
        const std::uint64_t curHash = curMesh ? muv::meshContentHash(*curMesh) : 0;
        const std::uint64_t pendHash = pending.mesh ? muv::meshContentHash(*pending.mesh) : 0;
        const muvmax::DeferredSyncAction action = muvmax::decideDeferredSyncAction(
            true, sameNode, committed, curMesh != nullptr, curHash,
            pending.mesh != nullptr, pendHash);
        if (action == muvmax::DeferredSyncAction::Apply) {
            onSceneSync(pending);
        }
    }

    void onSceneSync(const SyncResult& result)
    {
        if (dock_ && dock_->isVisible() && dock_->panel() && dock_->panel()->isInteracting()) {
            pendingSceneSync_ = result;
            hasPendingSceneSync_ = true;
            return;
        }
        bool unlockedByDeadTarget = false;
        if (lockState_.locked) {
            std::vector<std::uint64_t> incomingHandles;
            if (result.merged && !result.parts.empty()) {
                incomingHandles.reserve(result.parts.size());
                for (const muv::MeshPart& p : result.parts) {
                    incomingHandles.push_back(p.nodeKey);
                }
            }
            const muvmax::LockSyncDecision dec = lockState_.decideSync(
                result.hasSelection, result.merged, result.nodeHandle, incomingHandles, isLockTargetAlive());
            if (dec == muvmax::LockSyncDecision::IgnoreSelection) {
                return;
            }
            if (dec == muvmax::LockSyncDecision::UnlockAndSync) {
                lockState_.unlock();
                unlockedByDeadTarget = true;
                if (dock_ && dock_->panel()) {
                    dock_->panel()->setUvLocked(false, false);
                }
            }
        }
        // Phase 4：仅 3D 子对象选择变化（轻量路径）：不重读网格，只把 3D 选区映射为 UV 选区。
        if (result.subOnly) {
            if (dock_ && dock_->panel() && result.hasSubSelection) {
                dock_->panel()->applySceneSelection(result.subSelection.mode, result.subSelection.selection);
                updateOverlay3D();
            }
            return;
        }

        const bool panelHasMesh = dock_ && dock_->panel() && dock_->panel()->currentMesh() != nullptr;
        const bool preserveView = panelHasMesh && cached_.hasSelection && result.nodeUnchanged && cached_.mesh != nullptr;
        cached_ = result;
        hasCached_ = true;
        if (!dock_ || !dock_->isVisible()) {
            if (seamOverlay_.hasOverlay()) {
                seamOverlay_.clear();
            }
            overlay_.clear();
            lastFollowSig_ = 0;
            return;
        }
        UVEditorPanel* panel = dock_->panel();
        if (!panel) {
            return;
        }
        panel->setAvailableChannels(cached_.channels, cached_.activeChannel);
        panel->setEditable(cached_.hasSelection && cached_.writable);
        panel->setMergedSelection(cached_.hasSelection && cached_.merged);
        if (cached_.mesh) {
            panel->setMesh(cached_.mesh, cached_.label, preserveView);
            // P2-12 / P2-10：换对象 / 首次载入时恢复节点用户属性中的接缝与钉住标记（合并模式为合并坐标系串）；
            // 同对象刷新保留面板当前状态。
            if (!preserveView && !cached_.uvMarkers.empty() && panel->viewport()) {
                suppressMarkerPersist_ = true;
                panel->viewport()->restoreUvMarkers(cached_.uvMarkers);
                suppressMarkerPersist_ = false;
            }
        } else {
            panel->setMesh(nullptr, cached_.label, false);
            panel->setEditable(false);
        }
        // 新对象 / 同对象刷新后，把 3D 侧当前子对象选择映射回 UV 面板
        if (cached_.hasSubSelection) {
            panel->applySceneSelection(cached_.subSelection.mode, cached_.subSelection.selection);
        }
        panel->setNotice(unlockedByDeadTarget
                             ? QString::fromUtf8("已锁定对象已失效，已自动解除 UV 锁定")
                             : cached_.notice);

        // 同步当前目标模型材质中的全部贴图到顶部下拉选择栏
        {
            Interface* ip = GetCOREInterface();
            QStringList texPaths;
            if (cached_.hasSelection) {
                std::vector<INode*> candidates;
                if (cached_.merged) {
                    displayedNodes(ip, candidates);
                } else if (INode* n = displayedNode(ip)) {
                    candidates.push_back(n);
                }
                const TimeValue t = ip ? ip->GetTime() : 0;
                std::unordered_set<std::wstring> seenLower;
                for (INode* cand : candidates) {
                    Mtl* mtl = checker_.originalMaterialForNode(cand);
                    if (!mtl) {
                        continue;
                    }
                    std::unordered_set<Animatable*> visited;
                    collectAllTexturesFromMtl(mtl, t, visited, 0, texPaths, seenLower, nullptr);
                }
            }
            panel->setModelTexturePaths(texPaths);
        }

        // 棋盘格 3D 映射：选中对象变化后重新同步（还原离开会话的节点、映射新节点）。
        checkerState_ = panel->checkerMeshState();
        if (checkerState_.showChecker && checkerState_.onMesh) {
            syncCheckerMaterials(nullptr);
        } else {
            checker_.restoreAll();
        }

        updateOverlay3D();
    }

    /// 批次 78：拖拽期间节流实时预览写回 3ds Max 3D 模型（不入撤销栈，严格校验 AnimHandle 存活）。
    void onPanelLivePreview(const std::vector<muv::Vec2>& current)
    {
        if (current.empty() || !hasCached_ || !cached_.writable) {
            return;
        }
        FocusGuard focusGuard(dock_);
        Interface* ip = GetCOREInterface();
        if (!ip) {
            return;
        }
        const int channel = currentChannel();
        if (cached_.merged) {
            std::vector<INode*> nodes;
            if (!displayedNodes(ip, nodes) || nodes.empty()) {
                return;
            }
            std::vector<std::vector<muv::Vec2>> slices;
            if (!muv::splitUvSlices(cached_.parts, current.size(), current, slices, nullptr)
                || slices.size() != nodes.size()) {
                return;
            }
            for (INode* n : nodes) {
                if (!n || n->TestAFlag(A_IS_DELETED)
                    || !resolveLiveNodeHandle(static_cast<std::uint64_t>(Animatable::GetHandleByAnim(n)))
                    || !muvmax::isNodeDirectlyEditable(n)) {
                    return;
                }
            }
            if (sync_) {
                sync_->beginExclusive();
            }
            bool anyWritten = false;
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                if (muvmax::writeNodeUvArray(nodes[i], channel, slices[i], nullptr)) {
                    muvmax::notifyUvChanged(nodes[i], false);
                    anyWritten = true;
                }
            }
            if (anyWritten) {
                ip->RedrawViews(ip->GetTime());
            }
            if (sync_) {
                sync_->endExclusive(true);
            }
            return;
        }
        INode* node = displayedNode(ip);
        if (!node || node->TestAFlag(A_IS_DELETED)
            || !resolveLiveNodeHandle(static_cast<std::uint64_t>(Animatable::GetHandleByAnim(node)))
            || !muvmax::isNodeDirectlyEditable(node)) {
            return;
        }
        if (sync_) {
            sync_->beginExclusive();
        }
        if (muvmax::writeNodeUvArray(node, channel, current, nullptr)) {
            muvmax::notifyUvChanged(node);
        }
        if (sync_) {
            sync_->endExclusive(true);
        }
    }

    /// Phase 4：UV 视口拖拽 / 移动提交 → 写回当前对象 UV 通道并进入 Max 原生撤销栈。
    void onPanelEdit(const std::vector<muv::Vec2>& before, const std::vector<muv::Vec2>& after)
    {
        FocusGuard focusGuard(dock_);
        Interface* ip = GetCOREInterface();
        const int channel = currentChannel();
        if (cached_.merged) {
            handleMergedCoordinateEdit(ip, channel, before, after);
            return;
        }
        INode* node = displayedNode(ip);
        if (!node) {
            setPanelNotice(QString::fromUtf8("选中对象已切换：本次 UV 变更未写回，正在刷新"));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        if (!muvmax::isNodeDirectlyEditable(node)) {
            setPanelNotice(QString::fromUtf8("只读对象：UV 变更已丢弃（仅支持无修改器的 Editable Poly / Editable Mesh）"));
            return;
        }

        if (sync_) {
            sync_->beginExclusive();
        }
        std::wstring reason;
        const bool ok = muvmax::commitUvEdit(node, channel, after, _T("UV 编辑"),
                                              &SceneSync::requestGlobalRefresh, &reason,
                                              before.size() == after.size() ? &before : nullptr);
        if (ok) {
            persistUvMarkersToNode(); // P2-12：写回成功后同步 seam / 钉住标记
            if (hasPendingSceneSync_) {
                committedDuringInteraction_ = true;
            }
        }
        if (sync_) {
            sync_->endExclusive(ok);
        }
        if (!ok) {
            setPanelNotice(reason.empty() ? QString::fromUtf8("UV 写回失败") : QString::fromStdWString(reason));
            // 写回失败：重新读取场景，把面板中的本地修改回退为对象真实 UV
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        // 写回成功：不立即重读（面板网格已是编辑后的数据），恢复常规状态提示
        setPanelNotice(hasCached_ ? cached_.notice : QString());
        updateOverlay3D();
    }

    /// Phase 5：UV 拓扑级编辑提交 → 扩容 UV 映射顶点 + 写面角索引并进入原生撤销栈。
    void onPanelTopologyEdit(const muv::UvTopologyEdit& edit)
    {
        FocusGuard focusGuard(dock_);
        Interface* ip = GetCOREInterface();
        const int channel = currentChannel();
        if (cached_.merged) {
            handleMergedTopologyEdit(ip, channel, edit);
            return;
        }
        INode* node = displayedNode(ip);
        if (!node) {
            reportPanelError(QString::fromUtf8("选中对象已切换：UV 拓扑变更未写回，正在刷新"));
            if (sync_) {
                sync_->flushNow();
            }
            return;
        }
        if (!muvmax::isNodeDirectlyEditable(node)) {
            reportPanelError(QString::fromUtf8("只读对象：UV 拓扑变更已丢弃（仅支持无修改器的 Editable Poly / Editable Mesh）"));
            return;
        }
        if (edit.empty()) {
            return;
        }

        if (sync_) {
            sync_->beginExclusive();
        }
        std::wstring reason;
        // 带新增面的拓扑编辑（UDIM 复制）走克隆几何面 + UV 状态写回；其余走常规 UV 拓扑写回。
        const bool ok = !edit.appendedFaceSources.empty()
                            ? muvmax::commitUvFaceCopy(node, channel, edit, _T("UV 复制到下一 UDIM"),
                                                       &SceneSync::requestGlobalRefresh, &reason)
                            : muvmax::commitUvTopologyEdit(node, channel, edit, _T("UV 拓扑编辑"),
                                                           &SceneSync::requestGlobalRefresh, &reason);
        if (ok) {
            persistUvMarkersToNode(); // P2-12：拓扑编辑（切割 / 开缝 / 缝合）后同步 seam / 钉住标记
            if (hasPendingSceneSync_) {
                committedDuringInteraction_ = true;
            }
        }
        if (sync_) {
            sync_->endExclusive(ok);
        }
        if (!ok) {
            const QString text = reason.empty() ? QString::fromUtf8("UV 拓扑写回失败") : QString::fromStdWString(reason);
            reportPanelError(text);
            if (sync_) {
                sync_->flushNow(); // 写回失败：重读场景，回退面板到对象真实 UV
            }
            return;
        }
        if (sync_) {
            sync_->clearPushedSubSelection(); // UV 拓扑已变，旧的子对象选择回声标记作废
        }
        setPanelNotice(hasCached_ ? cached_.notice : QString());
        updateOverlay3D();
    }

    /// 重建 3D 视口覆盖层数据（UV 选中高亮走 gw 绘制；UV 切线走冻结样条线 + 深度缓冲）。
    /// 高亮只做绘制不改场景；切线样条线用 theHold.Suspend 包裹，不进撤销栈、不抢焦点。
    void updateOverlay3D()
    {
        UVEditorPanel* panel = dock_ ? dock_->panel() : nullptr;
        if (!panel || !panel->viewport()) {
            overlay_.clear();
            seamOverlay_.clear();
            return;
        }
        Interface* ip = GetCOREInterface();
        const std::shared_ptr<const muv::Mesh> mesh = panel->currentMesh();
        UVViewport* viewport = panel->viewport();
        if (!ip || !mesh || !viewport->topology().built()) {
            overlay_.clear();
            seamOverlay_.clear();
            lastFollowSig_ = 0;
            return;
        }
        muv::Overlay3DOptions options;
        options.showSelection = true;
        options.faceFill = panel->highlight3dFaceFill();
        options.faceFillStrength = panel->faceFillStrength();
        options.showSeams = panel->show3dSeams();
        const muv::SelMode mode = viewport->selMode();
        const muv::Selection& selection = viewport->selection();
        const muv::UvTopology& topo = viewport->topology();

        std::vector<muvmax::ViewportOverlay::Entry> entries;
        std::vector<muvmax::SeamOverlayPart> seamParts;
        std::uint64_t followSig = 0;
        if (cached_.merged) {
            // 批次 32：多物体合并模式按分片为每个对象生成各自物体空间的 3D 高亮与切线目标。
            std::vector<INode*> nodes;
            if (!displayedNodes(ip, nodes)) {
                overlay_.clear();
                seamOverlay_.clear();
                lastFollowSig_ = 0;
                return;
            }
            entries.reserve(nodes.size());
            seamParts.reserve(nodes.size());
            // 兜底基准签名与 checkModelFollow 合并模式保持一致（全部选中对象依次混合）。
            followSig = 1469598103934665603ULL;
            for (INode* n : nodes) {
                if (n) {
                    followSig = mixSig(followSig, computeModelSignature(ip, n));
                }
            }
            for (std::size_t i = 0; i < cached_.parts.size() && i < nodes.size(); ++i) {
                const muv::MeshPart& part = cached_.parts[i];
                INode* node = nodes[i];
                if (!node || part.faceCount == 0) {
                    continue;
                }
                const std::size_t faceBegin = static_cast<std::size_t>(part.faceStart);
                const std::size_t faceEnd = faceBegin + static_cast<std::size_t>(part.faceCount);
                const muv::Overlay3DData data =
                    muv::buildOverlay3D(*mesh, topo, mode, selection, options, faceBegin, faceEnd);
                entries.push_back(muvmax::ViewportOverlay::Entry{node->GetHandle(), data});
                if (options.showSeams && !data.seamSegments.empty()) {
                    muvmax::SeamOverlayPart sp;
                    sp.key = part.nodeKey;
                    sp.seamSegments = data.seamSegments;
                    sp.tm = node->GetObjectTM(ip->GetTime());
                    seamParts.push_back(std::move(sp));
                }
            }
        } else {
            INode* node = displayedNode(ip);
            if (!node) {
                overlay_.clear();
                seamOverlay_.clear();
                lastFollowSig_ = 0;
                return;
            }
            const muv::Overlay3DData data = muv::buildOverlay3D(*mesh, topo, mode, selection, options);
            entries.push_back(muvmax::ViewportOverlay::Entry{node->GetHandle(), data});
            if (options.showSeams && !data.seamSegments.empty()) {
                muvmax::SeamOverlayPart sp;
                sp.key = 0;
                sp.seamSegments = data.seamSegments;
                sp.tm = node->GetObjectTM(ip->GetTime());
                seamParts.push_back(std::move(sp));
            }
            followSig = computeModelSignature(ip, node);
        }

        overlay_.setEntries(std::move(entries));
        overlay_.requestRedraw();

        seamOverlay_.setColor(parseSeamColor(panel->seamColor(), RGB(40, 245, 95)));
        if (options.showSeams) {
            seamOverlay_.requestRebuild(seamParts);
            if (sync_) {
                sync_->ensurePolling(); // 驱动切线防抖重建的 20ms 心跳
            }
        } else {
            seamOverlay_.clear();
        }
        lastFollowSig_ = followSig; // 正常刷新后同步兜底基准签名
    }

    /// 重绘兜底：每 ~120ms 比对选中节点签名（句柄 / 变换 / 修改器栈 / 求值几何）。
    /// 发现 SceneSync 事件未覆盖的变化时，走同一防抖刷新链路；不直接改场景、不在绘制回调内重建。
    void checkModelFollow()
    {
        if (!dock_ || !dock_->panel() || !sync_) {
            return;
        }
        if (!dock_->panel()->currentMesh()) {
            lastFollowSig_ = 0;
            return;
        }
        Interface* ip = GetCOREInterface();
        if (!ip) {
            return;
        }
        if (cached_.merged) {
            // 批次 31：合并模式下把所有选中对象的签名合并作为兜底基准。
            std::vector<INode*> selNodes;
            if (!displayedNodes(ip, selNodes)) {
                lastFollowSig_ = 0;
                return;
            }
            std::uint64_t sig = 1469598103934665603ULL;
            for (INode* n : selNodes) {
                sig = mixSig(sig, computeModelSignature(ip, n));
            }
            if (lastFollowSig_ == 0) {
                lastFollowSig_ = sig;
                return;
            }
            if (sig != lastFollowSig_) {
                lastFollowSig_ = sig;
                sync_->markDirty(muv::DirtyFlag::Topology);
                sync_->ensurePolling();
            }
            return;
        }
        INode* node = displayedNode(ip);
        if (!node) {
            lastFollowSig_ = 0;
            return;
        }
        const std::uint64_t sig = computeModelSignature(ip, node);
        if (lastFollowSig_ == 0) {
            lastFollowSig_ = sig;
            return;
        }
        if (sig != lastFollowSig_) {
            lastFollowSig_ = sig;
            sync_->markDirty(muv::DirtyFlag::Topology);
            sync_->ensurePolling();
            seamOverlay_.tick(); // 若有挂起的切线重建，立即推进
        }
    }

    /// 批次 75：当 UV 编辑器无选区且触发「切开（cut）」时，读取 3ds Max 主视口当前
    /// 边/面子对象选择（仅无修改器的 Editable Poly / Editable Mesh；不改动 merged 限制）。
    bool queryMaxSubObjectForCut(muv::SubObjectSelection& outSub, QString* reason) const
    {
        outSub = muv::SubObjectSelection{};
        Interface* ip = GetCOREInterface();
        if (!ip || !dock_ || !dock_->panel() || !hasCached_) {
            return false;
        }
        if (cached_.merged) {
            if (reason) {
                *reason = QString::fromUtf8("多物体合并模式不支持直接读取 3ds Max 主视口子对象选择，请在 UV 编辑器中选择边或面");
            }
            return false;
        }
        const std::uint64_t expectedHandle = lockState_.locked ? lockState_.primaryHandle : cached_.nodeHandle;
        INode* liveNode = resolveLiveNodeHandle(expectedHandle);
        INode* node = displayedNode(ip);
        if (!liveNode || !node || liveNode != node) {
            if (reason) {
                *reason = QString::fromUtf8("当前对象已失效或已切换，请刷新后再试");
            }
            return false;
        }
        if (ip->GetSelNodeCount() != 1 || ip->GetSelNode(0) != node) {
            return false;
        }
        if (ip->GetSubObjectLevel() <= 0) {
            return false;
        }
        const std::shared_ptr<const muv::Mesh> mesh = dock_->panel()->currentMesh();
        if (!mesh) {
            return false;
        }
        std::wstring wreason;
        if (!muvmax::readSubObjectSelection(node, *mesh, outSub, &wreason, true)) {
            if (reason && !wreason.empty()) {
                *reason = QString::fromStdWString(wreason);
            }
            return false;
        }
        if (outSub.level == 2) {
            return !outSub.edgePairs.empty();
        }
        if (outSub.level == 3) {
            for (const std::uint8_t v : outSub.faces) {
                if (v) {
                    return true;
                }
            }
            return false;
        }
        if (outSub.level == 1 && reason) {
            *reason = QString::fromUtf8("3ds Max 当前处于顶点子对象层级，请切换到边或面级别后再执行切开");
        }
        return false;
    }

    /// Phase 4：UV 选区 → 3D 子对象选择（Editable Poly / Editable Mesh），屏蔽回环事件。
    void onPanelSelection(muv::SelMode mode, const muv::Selection& selection)
    {
        updateOverlay3D(); // 3D 视口覆盖层高亮（与 3D 子对象选择写回互不依赖）
        if (cached_.merged) {
            return; // 批次 31：合并模式下不向单个节点写 3D 子对象选择
        }
        if (!sync3dSelectionEnabled()) {
            (void)mode;
            (void)selection;
            return;
        }
        FocusGuard focusGuard(dock_);
        if (!dock_) {
            return;
        }
        Interface* ip = GetCOREInterface();
        INode* node = displayedNode(ip);
        if (!node) {
            return;
        }
        UVEditorPanel* panel = dock_->panel();
        if (!panel) {
            return;
        }
        const std::shared_ptr<const muv::Mesh> mesh = panel->currentMesh();
        if (!mesh) {
            return;
        }
        const muv::UvTopology& topo = panel->viewport()->topology();
        if (!topo.built()) {
            return;
        }
        if (sync_) {
            sync_->beginExclusive();
        }
        std::wstring reason;
        const muv::SubObjectSelection pushed = muv::uvSelectionToSubObject(*mesh, topo, mode, selection);
        const bool ok = muvmax::writeUvSelectionToSubObject(node, *mesh, topo, mode, selection, &reason);
        if (sync_) {
            if (ok) {
                // 记录刚写回的 3D 选区：随后 Max 发出的子对象选择事件按回声忽略，
                // 避免把同一 3D 顶点 / 边在接缝处的全部 UV 副本又映射回面板（框选一个点却高亮多个）。
                sync_->notePushedSubSelection(*mesh, topo, pushed);
            }
            sync_->endExclusive(ok);
        }
        (void)ok; // 只读对象 / 带修改器对象不支持子对象选择写回，静默忽略
    }

    void setPanelNotice(const QString& text)
    {
        if (dock_ && dock_->panel()) {
            dock_->panel()->setNotice(text);
        }
    }

    /// 工具执行期间的失败原因：面板不会用本地“完成”提示覆盖它。
    void reportPanelError(const QString& text)
    {
        if (dock_ && dock_->panel()) {
            dock_->panel()->reportHandlerError(text);
        }
    }

    void RegisterMenu()
    {
        IMenuManager* mm = GetCOREInterface() ? GetCOREInterface()->GetMenuManager() : nullptr;
        if (!mm) {
            return;
        }
        IMenu* mainBar = mm->GetMainMenuBar();
        if (!mainBar) {
            return;
        }
        // 上一次异常退出可能遗留菜单项，避免重复挂载导致菜单堆叠
        if (mm->FindMenu(_T("MaxUVEditor")) != nullptr) {
            return;
        }

        menu_ = new DynamicMenu(&menuCallback_);
        menu_->BeginSubMenu(_T("MaxUVEditor"));
        menu_->AddItem(0, kMenuItemOpenEditor, _T("打开 UV 编辑器"));
        menu_->AddItem(0, kMenuItemRefresh, _T("刷新选中对象 UV"));
        menu_->AddItem(0, kMenuItemOffsetUv, _T("测试：UV 偏移 +0.1（可撤销）"));
        menu_->EndSubMenu();

        menuAnchor_ = menu_->GetMenu()->GetItem(0);
        mainBar->AddItem(menuAnchor_, -1);
        mm->UpdateMenuBar();
    }

    void UnregisterMenu()
    {
        IMenuManager* mm = GetCOREInterface() ? GetCOREInterface()->GetMenuManager() : nullptr;
        if (mm) {
            if (IMenu* mainBar = mm->GetMainMenuBar()) {
                if (menuAnchor_) {
                    mainBar->RemoveItem(menuAnchor_);
                }
            }
            mm->UpdateMenuBar();
        }
        menuAnchor_ = nullptr;
        delete menu_;
        menu_ = nullptr;
    }

    void InstallMaxToolbar(int attempt)
    {
        Interface* ip = GetCOREInterface();
        QMainWindow* mainWin = ip ? ip->GetQmaxMainWindow() : nullptr;
        if (!mainWin) {
            if (attempt < 6) {
                QTimer::singleShot(800, [this, attempt]() {
                    if (g_gup == this) {
                        InstallMaxToolbar(attempt + 1);
                    }
                });
            }
            return;
        }
        // 清理可能残留的同名工具栏
        if (auto* existing = mainWin->findChild<QToolBar*>(QStringLiteral("MaxUVDockTopToolbar"))) {
            mainWin->removeToolBar(existing);
            existing->deleteLater();
        }
        auto* tb = new QToolBar(QString::fromUtf8("MaxUVEditor"), mainWin);
        tb->setObjectName(QStringLiteral("MaxUVDockTopToolbar"));
        tb->setMovable(true);
        tb->setFloatable(true);
        tb->setAllowedAreas(Qt::AllToolBarAreas);
        tb->setIconSize(QSize(26, 26));
        tb->setToolButtonStyle(Qt::ToolButtonIconOnly);
        tb->setStyleSheet(QStringLiteral(
            "QToolBar { spacing: 0px; padding: 0px; border: none; background: transparent; }"
            "QToolButton { padding: 0px; margin: 0px; min-width: 28px; min-height: 28px; max-width: 28px; max-height: 28px; border-radius: 3px; background: transparent; border: 1px solid transparent; }"
            "QToolButton:hover { background: rgba(82, 133, 166, 90); border: 1px solid #5285A6; }"
            "QToolButton:pressed { background: rgba(82, 133, 166, 150); border: 1px solid #79A8C6; }"));
        QAction* openAct = tb->addAction(loadMaxToolbarIcon(), QString::fromUtf8("MaxUVEditor"));
        openAct->setToolTip(QString::fromUtf8("打开 / 激活 UV 编辑器 (3ds Max 专版) " MUV_APP_VERSION " 中文版"));
        QObject::connect(openAct, &QAction::triggered, tb, [this]() {
            QTimer::singleShot(30, [this]() {
                if (g_gup == this) {
                    ShowUVEditor();
                }
            });
        });
        mainWin->addToolBar(Qt::TopToolBarArea, tb);
        tb->show();
        topToolbar_ = tb;
    }

    void RemoveMaxToolbar()
    {
        if (!topToolbar_) {
            return;
        }
        if (Interface* ip = GetCOREInterface()) {
            if (QMainWindow* mainWin = ip->GetQmaxMainWindow()) {
                mainWin->removeToolBar(topToolbar_);
            }
        }
        delete topToolbar_.data();
        topToolbar_.clear();
    }

    QPointer<MaxUVDockWidget> dock_;
    QPointer<QToolBar> topToolbar_;
    MaxUVDockMenuCallback menuCallback_;
    DynamicMenu* menu_ = nullptr;
    IMenuItem* menuAnchor_ = nullptr;
    SceneSync* sync_ = nullptr;
    SyncResult cached_;
    bool hasCached_ = false;
    muvmax::LockUvState lockState_;
    bool hasPendingSceneSync_ = false;
    bool committedDuringInteraction_ = false;
    SyncResult pendingSceneSync_;
    bool suppressMarkerPersist_ = false; ///< 恢复持久化标记期间屏蔽信号回写，避免自触发覆盖
    std::uint64_t lastFollowSig_ = 0; ///< 重绘兜底最近一次观察到的模型签名
    muvmax::ViewportOverlay overlay_;         ///< 3D 视口覆盖层（UV 选中高亮）
    muvmax::SeamSplineOverlay seamOverlay_;   ///< 3D 切线：冻结样条线（硬件深度缓冲）
    static void sceneNotifyProc(void* param, NotifyInfo* info)
    {
        auto* self = static_cast<MaxUVDockGUP*>(param);
        if (!self || !info) {
            return;
        }
        switch (info->intcode) {
        case NOTIFY_FILE_PRE_SAVE:
            // 存盘前必须还原临时棋盘格材质，防止 Max 将临时材质写入 .max 导致重载后丢失原材质（originalHandle 变 0）。
            self->restoreCheckerAfterSave_ = self->checker_.hasOverride();
            if (self->checker_.hasOverride() || self->checkerState_.onMesh) {
                self->checker_.restoreAll();
            }
            break;
        case NOTIFY_FILE_POST_SAVE:
            if (self->restoreCheckerAfterSave_) {
                self->restoreCheckerAfterSave_ = false;
                if (self->checkerState_.showChecker && self->checkerState_.onMesh) {
                    self->syncCheckerMaterials(nullptr);
                }
            }
            break;
        case NOTIFY_FILE_PRE_OPEN:
        case NOTIFY_FILE_POST_OPEN:
        case NOTIFY_SYSTEM_PRE_RESET:
        case NOTIFY_SYSTEM_PRE_NEW:
            self->restoreCheckerAfterSave_ = false;
            self->checker_.invalidate();
            self->lockState_.unlock();
            if (self->dock_ && self->dock_->panel()) {
                self->dock_->panel()->setUvLocked(false, false);
            }
            break;
        default:
            break;
        }
    }

    void installSceneNotifications()
    {
        if (sceneNotifyInstalled_) {
            return;
        }
        const int codes[] = {NOTIFY_FILE_PRE_SAVE, NOTIFY_FILE_POST_SAVE,
                             NOTIFY_FILE_PRE_OPEN, NOTIFY_FILE_POST_OPEN,
                             NOTIFY_SYSTEM_PRE_RESET, NOTIFY_SYSTEM_PRE_NEW};
        for (int code : codes) {
            RegisterNotification(&MaxUVDockGUP::sceneNotifyProc, this, code);
        }
        sceneNotifyInstalled_ = true;
    }

    void uninstallSceneNotifications()
    {
        if (!sceneNotifyInstalled_) {
            return;
        }
        const int codes[] = {NOTIFY_FILE_PRE_SAVE, NOTIFY_FILE_POST_SAVE,
                             NOTIFY_FILE_PRE_OPEN, NOTIFY_FILE_POST_OPEN,
                             NOTIFY_SYSTEM_PRE_RESET, NOTIFY_SYSTEM_PRE_NEW};
        for (int code : codes) {
            UnRegisterNotification(&MaxUVDockGUP::sceneNotifyProc, this, code);
        }
        sceneNotifyInstalled_ = false;
    }

    muvmax::CheckerMaterialManager checker_; ///< 棋盘格 → 3D 模型表面材质映射（无损还原）
    bool sceneNotifyInstalled_ = false;      ///< 场景切换/重置/新建/存盘通知是否已注册
    bool restoreCheckerAfterSave_ = false;   ///< 存盘前临时还原了棋盘格，存盘后恢复预览
    muvmax::EditorActions actions_;           ///< Phase 6：CUI / 快捷键动作表
    CheckerMeshState checkerState_;          ///< 面板最近一次推送的棋盘格状态
};

void MaxUVDockMenuCallback::MenuItemSelected(int itemId)
{
    if (!g_gup) {
        return;
    }
    switch (itemId) {
    case kMenuItemOpenEditor:
        g_gup->ShowUVEditor();
        break;
    case kMenuItemRefresh:
        g_gup->RefreshSelected();
        break;
    case kMenuItemOffsetUv:
        g_gup->OffsetSelectedUv();
        break;
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// ClassDesc2：把 GUP 暴露给 3ds Max 插件管理器
// ---------------------------------------------------------------------------
class MaxUVDockClassDesc : public ClassDesc2 {
public:
    int IsPublic() override { return TRUE; }
    void* Create(BOOL loading = FALSE) override
    {
        (void)loading;
        return new MaxUVDockGUP();
    }
    const TCHAR* ClassName() override { return _T("MaxUVEditor"); }
    SClass_ID SuperClassID() override { return GUP_CLASS_ID; }
    Class_ID ClassID() override { return MAXUVDOCK_CLASS_ID; }
    const TCHAR* Category() override { return _T("MaxUVEditor"); }
    const TCHAR* InternalName() override { return _T("MaxUVEditor"); }
    HINSTANCE HInstance() override { return g_hInstance; }
};

static MaxUVDockClassDesc g_maxUVDockClassDesc;

// ---------------------------------------------------------------------------
// 插件 DLL 导出（extern "C" + dllexport，x64 下导出名不修饰）
// ---------------------------------------------------------------------------
extern "C" {

#define MUV_TSTR2(x) _T(x)
#define MUV_TSTR(x) MUV_TSTR2(x)

__declspec(dllexport) const TCHAR* LibDescription()
{
    return _T("MaxUVEditor - UV 编辑器 (3ds Max 专版) ") MUV_TSTR(MUV_APP_VERSION) _T(" 中文版");
}

__declspec(dllexport) int LibNumberClasses()
{
    return 1;
}

__declspec(dllexport) ClassDesc* LibClassDesc(int i)
{
    return i == 0 ? &g_maxUVDockClassDesc : nullptr;
}

__declspec(dllexport) ULONG LibVersion()
{
    return VERSION_3DSMAX;
}

__declspec(dllexport) int LibInitialize()
{
    return 1;
}

__declspec(dllexport) void LibShutdown()
{
}

} // extern "C"

BOOL WINAPI DllMain(HINSTANCE hinstDLL, DWORD fdwReason, LPVOID /*lpvReserved*/)
{
    if (fdwReason == DLL_PROCESS_ATTACH) {
        g_hInstance = hinstDLL;
        DisableThreadLibraryCalls(g_hInstance);
    }
    return TRUE;
}
