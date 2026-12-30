#pragma once

#include <max.h>

#include <string>
#include <vector>

#include "muv/Mesh.h"
#include "muv/UvEdit.h"

namespace muvmax {

/// 从 3ds Max 场景节点读取网格 + UV 通道后的元信息。
struct ReadMeshResult {
    muv::Mesh mesh;
    bool fromPoly = false;    ///< 数据源是 PolyObject（Editable Poly）
    bool fromTri = false;     ///< 数据源是 TriObject（Editable Mesh / 转换结果）
    bool converted = false;   ///< 通过 ConvertToType / 求值管线转换得到的只读结果
    bool hasUvChannel = false; ///< 目标映射通道有效（否则 mesh.uvs 仅含一个 (0,0) 占位）
    bool hasModifiers = false; ///< 节点带修改器堆栈
    bool writable = false;    ///< 基对象即 Editable Poly / Editable Mesh，可直接无损写回
};

/// 读取节点在指定时间、指定映射通道（默认 1 = 默认 UVW 通道）的网格与 UV。
/// - 基对象直接是 Editable Poly / Editable Mesh：直接读取（writable = true）；
/// - 带修改器或参数化几何体：通过 EvalWorldState / 转 TriObject 只读预览（writable = false）。
/// 没有可显示的几何体时返回 false，并通过 reason 给出原因。
bool readNodeMesh(INode* node, TimeValue t, int mapChannel, ReadMeshResult& out, std::wstring* reason = nullptr);

/// 节点当前是否可直接写回 UV（基对象即 Editable Poly / Editable Mesh，无修改器）。
bool isNodeDirectlyEditable(INode* node);

/// 检查只读节点是否允许自动转为 Editable Poly（不修改场景；带修改器堆栈时返回 false 并给出原因）。
bool canConvertNodeToEditablePoly(INode* node, std::wstring* reason = nullptr);

/// 将无修改器的参数化几何体（如 Box / Cylinder 等）转换为 Editable Poly，以便直接编辑 UV。
/// 已是可编辑对象时直接返回 true；对带修改器堆栈或无法转换的对象返回 false 并给出原因。
bool convertNodeToEditablePoly(INode* node, std::wstring* reason = nullptr);

/// 读取节点基对象的 UV 数组（通道级，撤销差量用），仅支持可直接编辑的节点。
bool readNodeUvArray(INode* node, int mapChannel, std::vector<muv::Vec2>& out, std::wstring* reason = nullptr);

/// 写入节点基对象的 UV 数组（长度必须等于当前通道 UV 数）。
/// 本函数不做撤销记录与通知，调用方负责 theHold / notifyUvChanged。
bool writeNodeUvArray(INode* node, int mapChannel, const std::vector<muv::Vec2>& uvs, std::wstring* reason = nullptr);

// ---- UV 通道管理（新建 / 复制 / 枚举 / 切换） ----

/// 列出节点基对象已启用且有数据的 UV 映射通道（通道号从 1 起，仅 Editable Poly / Editable Mesh）。
bool listNodeUvChannels(INode* node, std::vector<int>& channels, std::wstring* reason = nullptr);

/// 读取节点指定通道的完整 UV 状态（UV 顶点坐标 + 每角 UV 索引）；通道不存在 / 为空返回 false。
bool readNodeUvState(INode* node, int mapChannel, muv::UvState& out, std::wstring* reason = nullptr);

/// 确保节点基对象的指定映射通道存在（不存在则分配通道并按当前拓扑初始化）。
/// 返回是否新建了通道；仅 Editable Poly / Editable Mesh。
bool ensureNodeUvChannel(INode* node, int mapChannel, bool* created = nullptr, std::wstring* reason = nullptr);

/// 移除指定映射通道支持（用于撤销“新建通道”）；通道 1 不允许移除。
bool disableNodeUvChannel(INode* node, int mapChannel, std::wstring* reason = nullptr);

/// 按当前几何生成平面投影（XY 归一化到 0..1）的初始 UV 状态（新建空白通道用）。
bool makePlanarUvState(INode* node, muv::UvState& out, std::wstring* reason = nullptr);

/// Phase 5：写入 UV 拓扑级编辑状态（UV 顶点数可变化 + 每角 UV 索引）。
/// - Editable Poly：按状态扩容 MNMap 顶点数组，逐面写 MNMapFace::tv；
/// - Editable Mesh：setNumMapVerts 调整 UV 顶点数，写 TVFace::t；
/// 要求角数与对象当前面/角结构匹配（由面板编辑前后同网格派生，保证一致）。
/// 本函数不做撤销记录与通知，调用方负责 theHold / notifyUvChanged。
bool writeNodeUvState(INode* node, int mapChannel, const muv::UvState& state, std::wstring* reason = nullptr);

/// 将 UV 变更写回基对象后，通知依赖方（修改器 / 节点）并可选触发 3D 视口重绘。
void notifyUvChanged(INode* node, bool redraw = true);

// ---- UDIM 复制（新增 3D 面） ----

/// 节点基对象当前的几何面数（仅无修改器的 Editable Poly / Editable Mesh）。
bool nodeFaceCount(INode* node, int* faceCount, std::wstring* reason = nullptr);

/// 把 sourceFaces 克隆为新的几何面（连同其顶点 / 边），新面追加在尾部。
/// 仅支持无修改器的 Editable Poly；newFaces 返回新面索引。失败时对象保持不变。
bool duplicateNodeFaces(INode* node, const std::vector<int>& sourceFaces, std::vector<int>* newFaces,
                        std::wstring* reason = nullptr);

/// 删除面索引 >= keepFaceCount 的所有面（连同仅被它们使用的顶点 / 边）；用于撤销 UDIM 复制。
/// 仅支持无修改器的 Editable Poly。
bool deleteNodeFacesFrom(INode* node, int keepFaceCount, std::wstring* reason = nullptr);

/// 几何拓扑变化（面增删）后的通知：Poly 走 EPoly::LocalDataChanged(TOPO_CHANNEL)。
void notifyTopologyChanged(INode* node);

} // namespace muvmax
