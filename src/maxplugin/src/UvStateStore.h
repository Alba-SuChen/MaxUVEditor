#pragma once

#include <max.h>

#include <string>

namespace muvmax {

/// 节点用户属性键（3ds Max User Defined Properties）：存纯 ASCII 的 seam / 钉住标记串。
extern const TCHAR* const kUvMarkersPropKey;

/// 读取节点上持久化的 UV 标记（seam 3D 顶点对 + 钉住 UV 索引）；不存在返回空串。
std::string readNodeUvMarkers(INode* node);

/// 写入节点用户属性；payload 为空时写入空串（清除已有标记）。
bool writeNodeUvMarkers(INode* node, const std::string& payload);

} // namespace muvmax
