#pragma once

#include <max.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

class BitmapTex;
class INode;
class Mtl;
class SingleRefMaker;
class StdMat2;

namespace muvmax {

/// 3D 模型表面棋盘格参数（与 UV 面板 2D 棋盘格保持一致）。
struct CheckerMaterialParams {
    int styleIndex = 0;   ///< CheckerStyle 索引（0..4）
    int cells = 8;        ///< 基础密度（格 / 象限）
    float tilingU = 1.0f; ///< 平铺倍率
    float tilingV = 1.0f;
    int mapChannel = 1;   ///< 贴图使用的 UV 通道
};

/// 棋盘格材质映射管理器：把当前棋盘格样式 / Tiling / UV 通道贴到 3ds Max 模型表面，
/// 并保存节点原材质以便无损还原（对齐参考实现 max_bridge.py 的
/// _ensure_checker_material / _sync_checker_materials_for_current_nodes / restore_all）。
///
/// - 不写入撤销栈：材质替换包在 theHold.Suspend() 中，Ctrl+Z 不会撤销临时材质；
/// - 还原时仅当节点当前材质仍是本插件棋盘格材质才覆写，避免覆盖用户后来手动指定的材质；
/// - 节点按 handle 记录，节点被删除后还原阶段直接丢弃，不触碰悬空指针。
class CheckerMaterialManager {
public:
    CheckerMaterialManager() = default;
    ~CheckerMaterialManager();

    CheckerMaterialManager(const CheckerMaterialManager&) = delete;
    CheckerMaterialManager& operator=(const CheckerMaterialManager&) = delete;

    /// 同步当前会话节点：先还原已离开会话的旧节点原材质，再把棋盘格材质应用到 nodes。
    /// 返回成功应用棋盘格材质的节点数。
    int syncNodes(const std::vector<INode*>& nodes, const CheckerMaterialParams& params,
                  std::wstring* reason = nullptr);

    /// 仅更新已有棋盘格材质的参数（样式 / 密度 / Tiling / 通道），不改变节点绑定。
    bool updateParams(const CheckerMaterialParams& params, std::wstring* reason = nullptr);

    /// 还原指定节点的原始材质（仅当节点当前仍是本插件棋盘格材质）。返回还原数量。
    int restoreNodes(const std::vector<INode*>& nodes);

    /// 还原全部被映射节点的原材质（插件卸载 / 关闭棋盘格 / 菜单“还原原始材质”），
    /// 并扫描场景清理未登记的残留棋盘格材质。
    int restoreAll();

    /// 非递归遍历场景节点树，清理不在 saved_ 中但仍挂着本插件棋盘格材质的残留节点。
    int sweepOrphanedMaterials();

    /// 场景切换 / 重置 / 新建时清空缓存句柄与状态（不访问已销毁的旧节点或旧 Mtl*）。
    void invalidate();

    /// 是否仍有被映射的节点。
    bool hasOverride() const { return !saved_.empty(); }

    /// 材质是否为本次会话创建的棋盘格材质。
    bool isOurMaterial(Mtl* mtl) const;

    /// 获取节点的真实原始材质（若当前挂着本插件棋盘格材质，则返回已保存的原材质并判活）。
    Mtl* originalMaterialForNode(INode* node) const;

private:
    struct SavedMaterial {
        AnimHandle originalHandle = 0; ///< 原材质 AnimHandle（0 表示无原材质，还原前先判活）
        std::unique_ptr<SingleRefMaker> originalRef; ///< 强引用保护，防止切换至棋盘格期间原材质引用计数归零被 Max 释放
    };

    StdMat2* resolveMaterial() const;
    BitmapTex* resolveTexture() const;
    static Mtl* resolveMtlHandle(AnimHandle handle);

    bool ensureMaterial(const CheckerMaterialParams& params, std::wstring* reason);
    bool writeTextureFile(const CheckerMaterialParams& params, std::wstring* path, std::wstring* reason);
    int restoreHandles(const std::vector<ULONG>& handles);

    std::map<ULONG, SavedMaterial> saved_; ///< 节点 handle -> 原材质 AnimHandle
    AnimHandle matHandle_ = 0;
    AnimHandle texHandle_ = 0;
    std::wstring texPath_;
    CheckerMaterialParams params_;
    bool paramsValid_ = false;
};

} // namespace muvmax
