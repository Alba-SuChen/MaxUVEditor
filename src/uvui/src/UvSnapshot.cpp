#include "UvSnapshot.h"

#include <QColor>
#include <QPainter>
#include <QPen>
#include <QPointF>

#include <algorithm>

namespace uvui {

QImage renderUvWireSnapshot(const muv::Mesh& mesh, const muv::UvTopology& topology,
                            const UvWireSnapshotOptions& options)
{
    const int size = std::clamp(options.size, 16, 8192);
    QImage img(size, size, QImage::Format_ARGB32);
    img.fill(Qt::transparent);
    if (mesh.uvs.empty() || topology.edgeCount() == 0) {
        return img;
    }
    QPainter painter(&img);
    if (!painter.isActive()) {
        return img;
    }
    painter.setRenderHint(QPainter::Antialiasing, true);
    const double lw = std::clamp(options.lineWidth, 0.1, 10.0);
    QPen wire(QColor(255, 255, 255, 230));
    wire.setWidthF(lw);
    wire.setCapStyle(Qt::RoundCap);
    QPen border(QColor(110, 235, 110, 255));
    border.setWidthF(lw * 1.6);
    border.setCapStyle(Qt::RoundCap);

    const double offU = static_cast<double>(options.tileU);
    const double offV = static_cast<double>(options.tileV);
    const double s = static_cast<double>(size);
    const double pad = lw * 2.0 + 2.0;
    for (std::uint32_t e = 0; e < topology.edgeCount(); ++e) {
        const muv::UvEdge& edge = topology.edge(e);
        if (edge.a >= mesh.uvs.size() || edge.b >= mesh.uvs.size()) {
            continue;
        }
        const muv::Vec2& a = mesh.uvs[edge.a];
        const muv::Vec2& b = mesh.uvs[edge.b];
        const double x0 = (static_cast<double>(a.u) - offU) * s;
        const double y0 = (1.0 - (static_cast<double>(a.v) - offV)) * s;
        const double x1 = (static_cast<double>(b.u) - offU) * s;
        const double y1 = (1.0 - (static_cast<double>(b.v) - offV)) * s;
        // 完全落在输出图片外的边跳过，避免超大坐标影响绘制。
        if ((x0 < -pad && x1 < -pad) || (x0 > s + pad && x1 > s + pad)
            || (y0 < -pad && y1 < -pad) || (y0 > s + pad && y1 > s + pad)) {
            continue;
        }
        painter.setPen(edge.boundary() ? border : wire);
        painter.drawLine(QPointF(x0, y0), QPointF(x1, y1));
    }
    painter.end();
    return img;
}

bool saveUvWireSnapshot(const QString& path, const muv::Mesh& mesh, const muv::UvTopology& topology,
                        const UvWireSnapshotOptions& options)
{
    if (path.isEmpty()) {
        return false;
    }
    const QImage img = renderUvWireSnapshot(mesh, topology, options);
    return !img.isNull() && img.save(path, "PNG");
}

} // namespace uvui
