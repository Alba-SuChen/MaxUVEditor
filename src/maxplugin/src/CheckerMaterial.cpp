#include "CheckerMaterial.h"

#include <GetCOREInterface.h>
#include <hold.h>
#include <stdmat.h>
#include <TextureMapIndexConstants.h>

#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QString>

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "CheckerTexture.h"

namespace muvmax {

namespace {

constexpr const wchar_t* kCheckerMaterialName = L"MaxUVDock_CheckerMat";
constexpr int kCheckerTextureSize = 1024;

void setReason(std::wstring* reason, const wchar_t* text)
{
    if (reason) {
        *reason = text;
    }
}

float clampTiling(float value)
{
    if (!std::isfinite(value)) {
        return 1.0f;
    }
    return std::min(64.0f, std::max(0.1f, value));
}

int clampChannel(int channel)
{
    return std::min(99, std::max(1, channel));
}

/// 递归刷新并重新激活还原后原材质及其漫反射/启用贴图在 Nitrous 视口中的显示，防止切回后模型发黑或贴图丢失。
void refreshRestoredMaterialTree(Interface* ip, Mtl* mtl, TimeValue t,
                                 std::unordered_set<Animatable*>& visited, int depth)
{
    if (!ip || !mtl || depth > 8 || !visited.insert(mtl).second) {
        return;
    }
    Interval valid = FOREVER;
    mtl->Update(t, valid);
    mtl->NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);

    const int subMtls = mtl->NumSubMtls();
    for (int i = 0; i < subMtls; ++i) {
        if (Mtl* sub = mtl->GetSubMtl(i)) {
            refreshRestoredMaterialTree(ip, sub, t, visited, depth + 1);
        }
    }

    bool activatedAny = false;
    auto refreshTex = [&](Texmap* tex, bool forceActivate) {
        if (!tex || !visited.insert(tex).second) {
            return;
        }
        tex->LoadMapFiles(t);
        Interval tv = FOREVER;
        tex->Update(t, tv);
        tex->NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
        if (forceActivate || tex->TestMtlFlag(MTL_TEX_DISPLAY_ENABLED)
            || mtl->TestMtlFlag(MTL_TEX_DISPLAY_ENABLED)) {
            ip->ActivateTexture(tex, mtl);
            activatedAny = true;
        }
    };

    // Standard / StdMat2 材质优先重激活主漫反射贴图（ID_DI）
    if (mtl->ClassID() == Class_ID(DMTL_CLASS_ID, 0)) {
        auto* stdMat = static_cast<StdMat2*>(mtl);
        if (stdMat->MapEnabled(ID_DI)) {
            if (Texmap* diffTex = stdMat->GetSubTexmap(ID_DI)) {
                const bool isBitmap = (diffTex->ClassID() == Class_ID(BMTEX_CLASS_ID, 0));
                refreshTex(diffTex, isBitmap || stdMat->TestMtlFlag(MTL_TEX_DISPLAY_ENABLED));
            }
        }
    }

    const int subTexs = mtl->NumSubTexmaps();
    for (int i = 0; i < subTexs; ++i) {
        Texmap* tex = mtl->GetSubTexmap(i);
        if (!tex || !mtl->SubTexmapOn(i)) {
            continue;
        }
        const bool isBitmapFallback = (!activatedAny && tex->ClassID() == Class_ID(BMTEX_CLASS_ID, 0));
        refreshTex(tex, isBitmapFallback);
    }
}

void refreshRestoredMaterial(Interface* ip, INode* node, Mtl* orig, TimeValue t)
{
    if (!ip || !orig) {
        return;
    }
    std::unordered_set<Animatable*> visited;
    refreshRestoredMaterialTree(ip, orig, t, visited, 0);
    if (node) {
        node->NotifyDependents(FOREVER, PART_MTL, REFMSG_CHANGE);
    }
}

} // namespace

CheckerMaterialManager::~CheckerMaterialManager()
{
    // 插件卸载：把所有被映射的节点还原为原始材质，避免把临时棋盘格留在场景里。
    restoreAll();
    invalidate();
}

void CheckerMaterialManager::invalidate()
{
    // 场景切换 / 重置 / 新建期间在 HoldSuspend 下释放全部强引用与缓存状态，绝不解引用已销毁的旧节点或旧 Mtl*。
    HoldSuspend holdSuspend;
    matHandle_ = 0;
    texHandle_ = 0;
    texPath_.clear();
    saved_.clear();
    paramsValid_ = false;
}

StdMat2* CheckerMaterialManager::resolveMaterial() const
{
    if (matHandle_ == 0) {
        return nullptr;
    }
    Animatable* anim = Animatable::GetAnimByHandle(matHandle_);
    if (!anim || anim->SuperClassID() != MATERIAL_CLASS_ID
        || anim->ClassID() != Class_ID(DMTL_CLASS_ID, 0)) {
        return nullptr;
    }
    return static_cast<StdMat2*>(anim);
}

BitmapTex* CheckerMaterialManager::resolveTexture() const
{
    if (texHandle_ == 0) {
        return nullptr;
    }
    Animatable* anim = Animatable::GetAnimByHandle(texHandle_);
    if (!anim || anim->SuperClassID() != TEXMAP_CLASS_ID
        || anim->ClassID() != Class_ID(BMTEX_CLASS_ID, 0)) {
        return nullptr;
    }
    return static_cast<BitmapTex*>(anim);
}

Mtl* CheckerMaterialManager::resolveMtlHandle(AnimHandle handle)
{
    if (handle == 0) {
        return nullptr;
    }
    Animatable* anim = Animatable::GetAnimByHandle(handle);
    if (!anim || anim->SuperClassID() != MATERIAL_CLASS_ID) {
        return nullptr;
    }
    return static_cast<Mtl*>(anim);
}

bool CheckerMaterialManager::isOurMaterial(Mtl* mtl) const
{
    if (!mtl) {
        return false;
    }
    StdMat2* mat = resolveMaterial();
    if (mat && mtl == static_cast<Mtl*>(mat)) {
        return true;
    }
    const MCHAR* name = mtl->GetName().data();
    return name != nullptr && std::wstring(name) == kCheckerMaterialName;
}

Mtl* CheckerMaterialManager::originalMaterialForNode(INode* node) const
{
    if (!node) {
        return nullptr;
    }
    Mtl* cur = node->GetMtl();
    if (!isOurMaterial(cur)) {
        return cur;
    }
    const auto it = saved_.find(node->GetHandle());
    if (it == saved_.end()) {
        return nullptr;
    }
    if (it->second.originalRef) {
        RefTargetHandle rt = it->second.originalRef->GetRef();
        if (rt && rt->SuperClassID() == MATERIAL_CLASS_ID) {
            return static_cast<Mtl*>(rt);
        }
    }
    return resolveMtlHandle(it->second.originalHandle);
}

bool CheckerMaterialManager::writeTextureFile(const CheckerMaterialParams& params, std::wstring* path,
                                             std::wstring* reason)
{
    const CheckerStyle style = checkerStyleAt(params.styleIndex);
    const int cells = std::min(128, std::max(1, params.cells));

    QDir dir(QDir::tempPath() + QStringLiteral("/MaxUVDock"));
    if (!dir.exists() && !QDir().mkpath(dir.absolutePath())) {
        setReason(reason, L"无法创建棋盘格贴图缓存目录");
        return false;
    }

    const QString fileName = QStringLiteral("checker_%1_%2_%3.png")
                                 .arg(checkerStyleId(style))
                                 .arg(cells)
                                 .arg(kCheckerTextureSize);
    const QString full = dir.absoluteFilePath(fileName);
    const QFileInfo info(full);
    if (!info.exists() || info.size() <= 0) {
        const QImage image = renderCheckerTile(cells, style, kCheckerTextureSize);
        if (image.isNull() || !image.save(full, "PNG")) {
            setReason(reason, L"写入棋盘格贴图失败");
            return false;
        }
    }
    if (path) {
        *path = QDir::toNativeSeparators(full).toStdWString();
    }
    return true;
}

bool CheckerMaterialManager::ensureMaterial(const CheckerMaterialParams& params, std::wstring* reason)
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        setReason(reason, L"3ds Max 接口不可用");
        return false;
    }
    const TimeValue t = ip->GetTime();

    std::wstring path;
    if (!writeTextureFile(params, &path, reason)) {
        return false;
    }

    StdMat2* mat = resolveMaterial();
    BitmapTex* tex = resolveTexture();
    bool mapChanged = false;
    if (!mat || !tex) {
        // 任一缓存句柄失效（场景切换 / 被 GC 回收）则整体置空重建。
        matHandle_ = 0;
        texHandle_ = 0;
        texPath_.clear();
        mat = NewDefaultStdMat();
        tex = NewDefaultBitmapTex();
        if (!mat || !tex) {
            setReason(reason, L"无法创建棋盘格材质 / 位图贴图");
            return false;
        }
        matHandle_ = Animatable::GetHandleByAnim(mat);
        texHandle_ = Animatable::GetHandleByAnim(tex);
        mat->SetName(MSTR(kCheckerMaterialName));
        mat->SetAmbient(Color(0.85f, 0.85f, 0.85f), t);
        mat->SetDiffuse(Color(1.0f, 1.0f, 1.0f), t);
        mat->SetSubTexmap(ID_DI, tex);
        mat->SetTexmapAmt(ID_DI, 1.0f, t);
        mat->EnableMap(ID_DI, TRUE);
        mat->SetSelfIllum(0.2f, t); // 0..1 范围（20% 自发光），降低明暗对比便于观察 UV 拉伸
        tex->SetMapName(path.c_str());
        mapChanged = true;
    } else if (path != texPath_) {
        tex->SetMapName(path.c_str()); // 样式 / 密度变化：换贴图文件
        mapChanged = true;
    }

    if (StdUVGen* uv = tex->GetUVGen()) {
        uv->SetCoordMapping(UVMAP_EXPLICIT);
        uv->SetUVWSource(UVWSRC_EXPLICIT);
        uv->SetMapChannel(clampChannel(params.mapChannel));
        uv->SetUScl(clampTiling(params.tilingU), t);
        uv->SetVScl(clampTiling(params.tilingV), t);
        uv->SetTextureTiling(U_WRAP | V_WRAP);
    }

    if (mapChanged) {
        // 首次赋贴图或换图时强制同步加载位图到 Nitrous 缓存，避免首次显示全黑。
        tex->ReloadBitmapAndUpdate();
    }
    tex->LoadMapFiles(t);
    Interval valid = FOREVER;
    tex->Update(t, valid);
    mat->Update(t, valid);
    mat->SetMtlFlag(MTL_TEX_DISPLAY_ENABLED, TRUE);
    tex->SetMtlFlag(MTL_TEX_DISPLAY_ENABLED, TRUE);

    tex->NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
    mat->NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
    ip->ActivateTexture(tex, mat); // 视口显示贴图

    texPath_ = path;
    params_ = params;
    paramsValid_ = true;
    return true;
}

int CheckerMaterialManager::syncNodes(const std::vector<INode*>& nodes, const CheckerMaterialParams& params,
                                      std::wstring* reason)
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        setReason(reason, L"3ds Max 接口不可用");
        return 0;
    }

    // 1. 先还原已经不在当前会话中的旧节点原材质。
    std::vector<ULONG> current;
    current.reserve(nodes.size());
    for (INode* node : nodes) {
        if (node) {
            current.push_back(node->GetHandle());
        }
    }
    std::vector<ULONG> stale;
    for (const auto& entry : saved_) {
        if (std::find(current.begin(), current.end(), entry.first) == current.end()) {
            stale.push_back(entry.first);
        }
    }
    if (!stale.empty()) {
        restoreHandles(stale);
    }
    if (nodes.empty()) {
        return 0;
    }

    // 2. 创建 / 更新棋盘格材质。
    if (!ensureMaterial(params, reason)) {
        return 0;
    }
    StdMat2* mat = resolveMaterial();
    BitmapTex* tex = resolveTexture();
    if (!mat || !tex) {
        setReason(reason, L"棋盘格材质句柄无效");
        return 0;
    }

    // 3. 应用到当前节点（不写入撤销栈）。
    HoldSuspend holdSuspend;
    int applied = 0;
    for (INode* node : nodes) {
        if (!node) {
            continue;
        }
        const ULONG handle = node->GetHandle();
        Mtl* currentMtl = node->GetMtl();
        if (saved_.find(handle) == saved_.end()) {
            SavedMaterial saved;
            if (!isOurMaterial(currentMtl) && currentMtl) {
                saved.originalHandle = Animatable::GetHandleByAnim(currentMtl);
                // 必须在 node->SetMtl(mat) 之前持有强引用，防止无其它引用的原材质因引用计数归零被 Max 自动释放。
                saved.originalRef =
                    std::make_unique<SingleRefMaker>(currentMtl, SingleRefMaker::PrePluginShutdown);
            }
            saved_.emplace(handle, std::move(saved));
        }
        if (currentMtl != static_cast<Mtl*>(mat)) {
            node->SetMtl(mat);
        }
        ++applied;
    }
    if (applied > 0) {
        // 绑定节点材质后再激活一次贴图与更新，确保 Nitrous 首次赋材质立即上屏而非黑模。
        const TimeValue t = ip->GetTime();
        Interval valid = FOREVER;
        tex->Update(t, valid);
        mat->Update(t, valid);
        ip->ActivateTexture(tex, mat);
        mat->NotifyDependents(FOREVER, PART_ALL, REFMSG_CHANGE);
    }
    ip->RedrawViews(ip->GetTime());
    return applied;
}

bool CheckerMaterialManager::updateParams(const CheckerMaterialParams& params, std::wstring* reason)
{
    if (!resolveMaterial() || !resolveTexture()) {
        setReason(reason, L"尚未创建棋盘格材质");
        return false;
    }
    if (paramsValid_ && params_.styleIndex == params.styleIndex && params_.cells == params.cells
        && params_.mapChannel == params.mapChannel && std::fabs(params_.tilingU - params.tilingU) < 1e-4f
        && std::fabs(params_.tilingV - params.tilingV) < 1e-4f) {
        return true; // 参数未变，无需刷新
    }
    if (!ensureMaterial(params, reason)) {
        return false;
    }
    if (Interface* ip = GetCOREInterface()) {
        ip->RedrawViews(ip->GetTime());
    }
    return true;
}

int CheckerMaterialManager::restoreHandles(const std::vector<ULONG>& handles)
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        for (const ULONG handle : handles) {
            saved_.erase(handle);
        }
        return 0;
    }

    HoldSuspend holdSuspend;
    const TimeValue t = ip->GetTime();
    int restored = 0;
    for (const ULONG handle : handles) {
        const auto it = saved_.find(handle);
        if (it == saved_.end()) {
            continue;
        }
        SavedMaterial saved = std::move(it->second);
        saved_.erase(it);

        INode* node = ip->GetINodeByHandle(handle);
        if (!node) {
            continue; // 节点已删除（saved 析构时安全释放 originalRef）
        }
        if (!isOurMaterial(node->GetMtl())) {
            continue; // 用户已手动指定其它材质，不覆盖
        }
        Mtl* orig = nullptr;
        if (saved.originalRef) {
            RefTargetHandle rt = saved.originalRef->GetRef();
            if (rt && rt->SuperClassID() == MATERIAL_CLASS_ID) {
                orig = static_cast<Mtl*>(rt);
            }
        }
        if (!orig) {
            orig = resolveMtlHandle(saved.originalHandle);
        }
        // 先将原材质挂回节点（节点取得引用计数），再释放临时 SingleRefMaker 强引用
        node->SetMtl(orig);
        saved.originalRef.reset();
        if (orig) {
            refreshRestoredMaterial(ip, node, orig, t);
        }
        ++restored;
    }
    ip->RedrawViews(t);
    return restored;
}

int CheckerMaterialManager::restoreNodes(const std::vector<INode*>& nodes)
{
    std::vector<ULONG> handles;
    handles.reserve(nodes.size());
    for (INode* node : nodes) {
        if (node) {
            handles.push_back(node->GetHandle());
        }
    }
    return restoreHandles(handles);
}

int CheckerMaterialManager::sweepOrphanedMaterials()
{
    Interface* ip = GetCOREInterface();
    if (!ip) {
        return 0;
    }
    INode* root = ip->GetRootNode();
    if (!root) {
        return 0;
    }

    HoldSuspend holdSuspend;
    std::vector<INode*> stack;
    const int rootChildren = root->NumberOfChildren();
    stack.reserve(rootChildren > 0 ? rootChildren : 0);
    for (int i = 0; i < rootChildren; ++i) {
        if (INode* child = root->GetChildNode(i)) {
            stack.push_back(child);
        }
    }

    int cleared = 0;
    while (!stack.empty()) {
        INode* node = stack.back();
        stack.pop_back();
        if (!node) {
            continue;
        }
        if (saved_.find(node->GetHandle()) == saved_.end() && isOurMaterial(node->GetMtl())) {
            node->SetMtl(nullptr);
            ++cleared;
        }
        const int childCount = node->NumberOfChildren();
        for (int i = 0; i < childCount; ++i) {
            if (INode* child = node->GetChildNode(i)) {
                stack.push_back(child);
            }
        }
    }

    if (cleared > 0) {
        ip->RedrawViews(ip->GetTime());
    }
    return cleared;
}

int CheckerMaterialManager::restoreAll()
{
    std::vector<ULONG> handles;
    handles.reserve(saved_.size());
    for (const auto& entry : saved_) {
        handles.push_back(entry.first);
    }
    int restored = 0;
    if (!handles.empty()) {
        restored = restoreHandles(handles);
    }
    restored += sweepOrphanedMaterials();
    return restored;
}

} // namespace muvmax
