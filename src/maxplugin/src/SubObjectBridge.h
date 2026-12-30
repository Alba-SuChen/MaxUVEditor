#pragma once

#include <max.h>

#include <string>

#include "muv/Mesh.h"
#include "muv/SubObjectMap.h"
#include "muv/Topology.h"

namespace muvmax {

/// 读取节点基对象当前的 3D 子对象原始选择（仅无修改器的 Editable Poly / Editable Mesh）。
/// - requireActiveViewportLevel=true 时，额外校验 Max 当前主视口是否正处于子对象编辑模式
///   （GetSubObjectLevel() > 0），避免对象层级下误读历史残留的子对象选择标志；
/// - 对象层级返回 true 且 out.level == 0；
/// - 不支持的对象 / 修改器堆栈 / 拓扑不匹配返回 false 并填写 reason。
bool readSubObjectSelection(INode* node, const muv::Mesh& mesh, muv::SubObjectSelection& out,
                            std::wstring* reason = nullptr,
                            bool requireActiveViewportLevel = false);

/// 读取节点基对象当前的 3D 子对象选择（仅无修改器的 Editable Poly / Editable Mesh），
/// 并通过 uvcore 的纯拓扑映射转换为 UV 选区（muv::SubSelection）。
/// - 对象层级（level 0）返回 true 且 out.valid = false（调用方保持 UV 选区不变）；
/// - 其他情况读取失败返回 false 并填写 reason（只读/带修改器对象不参与 3D 选择同步）。
bool readSubObjectAsUv(INode* node, const muv::Mesh& mesh, const muv::UvTopology& topo,
                       muv::SubSelection& out, std::wstring* reason = nullptr);

/// 把 UV 面板选区映射为 3D 子对象选择并写回节点基对象（自动切到对应子对象层级），
/// 通知依赖方并使 3D 视口重绘。仅支持无修改器的 Editable Poly / Editable Mesh。
bool writeUvSelectionToSubObject(INode* node, const muv::Mesh& mesh, const muv::UvTopology& topo,
                                 muv::SelMode mode, const muv::Selection& uvSel,
                                 std::wstring* reason = nullptr);

} // namespace muvmax
