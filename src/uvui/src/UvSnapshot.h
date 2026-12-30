#pragma once

#include <QImage>
#include <QString>

#include "muv/Mesh.h"
#include "muv/Topology.h"

namespace uvui {

/// 参考 UV 线框快照参数（仿 Maya UV Snapshot）。
struct UvWireSnapshotOptions {
    int size = 2048;        ///< 输出正方形分辨率（16..8192）
    int tileU = 0;          ///< UDIM 象限 U 偏移（0 起）
    int tileV = 0;          ///< UDIM 象限 V 偏移（0 起）
    double lineWidth = 1.2; ///< 普通线框宽度（像素）；边界边宽度为其 1.6 倍
};

/// 渲染透明背景 UV 线框快照：普通 UV 边为白色半透明，边界边为绿色加粗；
/// 仅绘制映射到 (tileU, tileV) 象限范围内的边（与参考实现一致）。
QImage renderUvWireSnapshot(const muv::Mesh& mesh, const muv::UvTopology& topology,
                            const UvWireSnapshotOptions& options);

/// 渲染并保存为 PNG。
bool saveUvWireSnapshot(const QString& path, const muv::Mesh& mesh, const muv::UvTopology& topology,
                        const UvWireSnapshotOptions& options);

} // namespace uvui
