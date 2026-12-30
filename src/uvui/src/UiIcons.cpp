#include "UiIcons.h"

#include <QColor>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPixmap>
#include <QPolygonF>

#include <algorithm>
#include <cmath>

namespace {

QPen cpen(const char* color, qreal width = 1.5)
{
    QPen p(QColor(QString::fromLatin1(color)), width);
    p.setCapStyle(Qt::RoundCap);
    p.setJoinStyle(Qt::RoundJoin);
    return p;
}

QPen dashPen(const char* color, qreal width = 1.3)
{
    QPen p = cpen(color, width);
    p.setStyle(Qt::DashLine);
    return p;
}

} // namespace

void drawGlyph(QPainter& p, const QString& raw)
{
    const QString n = raw.toLower();
    if (n == QLatin1String("select")) {
        p.setPen(cpen("#FFFFFF", 1.3));
        p.setBrush(QColor("#E0E0E0"));
        QPolygonF poly;
        poly << QPointF(5.3, 3.4) << QPointF(5.3, 19.2) << QPointF(10.1, 14.9)
             << QPointF(14.9, 20.6) << QPointF(17.3, 18.7) << QPointF(13.0, 13.4)
             << QPointF(18.7, 13.4);
        p.drawPolygon(poly);
    } else if (n == QLatin1String("move")) {
        p.setPen(cpen("#66B8FF", 1.6));
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
        p.drawLine(QPointF(12.0, 4.0), QPointF(12.0, 20.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#66B8FF"));
        QPolygonF a; a << QPointF(2.6, 12.0) << QPointF(6.6, 9.0) << QPointF(6.6, 15.0);
        p.drawPolygon(a);
        a.clear(); a << QPointF(21.4, 12.0) << QPointF(17.4, 9.0) << QPointF(17.4, 15.0);
        p.drawPolygon(a);
        a.clear(); a << QPointF(12.0, 2.6) << QPointF(9.0, 6.6) << QPointF(15.0, 6.6);
        p.drawPolygon(a);
        a.clear(); a << QPointF(12.0, 21.4) << QPointF(9.0, 17.4) << QPointF(15.0, 17.4);
        p.drawPolygon(a);
    } else if (n == QLatin1String("gizmo")) {
        // 2D/3D 变换坐标轴：绿 Y 竖轴 + 红 X 横轴 + 中心黄色句柄
        p.setPen(cpen("#73D673", 1.8));
        p.drawLine(QPointF(6.5, 17.5), QPointF(6.5, 4.5));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#73D673"));
        QPolygonF ya; ya << QPointF(6.5, 2.6) << QPointF(3.8, 7.2) << QPointF(9.2, 7.2);
        p.drawPolygon(ya);

        p.setPen(cpen("#F06A6A", 1.8));
        p.drawLine(QPointF(6.5, 17.5), QPointF(19.5, 17.5));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#F06A6A"));
        QPolygonF xa; xa << QPointF(21.4, 17.5) << QPointF(16.8, 14.8) << QPointF(16.8, 20.2);
        p.drawPolygon(xa);

        p.setPen(cpen("#F5C85B", 1.3));
        p.setBrush(QColor(245, 200, 91, 95));
        p.drawRect(QRectF(6.5, 12.5, 5.0, 5.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#FFFFFF"));
        p.drawEllipse(QPointF(6.5, 17.5), 2.1, 2.1);
    } else if (n == QLatin1String("transform_box")) {
        // 多功能变换框：外框 + 4 角手柄 + 中心红绿轴
        p.setPen(cpen("#7EB8FF", 1.3));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(4.5, 4.5, 15.0, 15.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#F5C85B"));
        p.drawRect(QRectF(3.0, 3.0, 3.2, 3.2));
        p.drawRect(QRectF(17.8, 3.0, 3.2, 3.2));
        p.drawRect(QRectF(17.8, 17.8, 3.2, 3.2));
        p.drawRect(QRectF(3.0, 17.8, 3.2, 3.2));
        p.setPen(cpen("#F06A6A", 1.6));
        p.drawLine(QPointF(12.0, 12.0), QPointF(17.5, 12.0));
        p.setPen(cpen("#73D673", 1.6));
        p.drawLine(QPointF(12.0, 12.0), QPointF(12.0, 6.5));
    } else if (n == QLatin1String("rotate") || n == QLatin1String("rot_cw")) {
        p.setPen(cpen("#F5C85B", 1.7));
        p.drawArc(QRectF(4.3, 4.3, 15.4, 15.4), 30 * 16, 285 * 16);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#F5C85B"));
        QPolygonF a; a << QPointF(19.7, 5.8) << QPointF(14.4, 4.3) << QPointF(18.2, 10.1);
        p.drawPolygon(a);
    } else if (n == QLatin1String("rot_ccw")) {
        p.setPen(cpen("#F5C85B", 1.7));
        p.drawArc(QRectF(4.3, 4.3, 15.4, 15.4), -135 * 16, 285 * 16);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#F5C85B"));
        QPolygonF a; a << QPointF(4.3, 5.8) << QPointF(9.6, 4.3) << QPointF(5.8, 10.1);
        p.drawPolygon(a);
    } else if (n == QLatin1String("scale")) {
        p.setPen(cpen("#88E088", 1.4));
        p.drawRect(QRectF(4.3, 10.6, 9.1, 9.1));
        p.setPen(cpen("#88E088", 1.6));
        p.drawLine(QPointF(11.5, 12.5), QPointF(19.7, 4.3));
        p.drawLine(QPointF(14.9, 4.3), QPointF(19.7, 4.3));
        p.drawLine(QPointF(19.7, 4.3), QPointF(19.7, 9.1));
    } else if (n == QLatin1String("freeform")) {
        p.setPen(cpen("#F0C84B", 1.3));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(5.3, 5.3, 13.4, 13.4));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#F0C84B"));
        for (const QPointF& q : {QPointF(5.3, 5.3), QPointF(18.7, 5.3), QPointF(5.3, 18.7), QPointF(18.7, 18.7)}) {
            p.drawRect(QRectF(q.x() - 1.6, q.y() - 1.6, 3.2, 3.2));
        }
    } else if (n == QLatin1String("wireframe")) {
        p.setPen(cpen("#D8D8D8", 1.2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.8, 3.8, 16.4, 16.4));
        p.drawLine(QPointF(12.0, 3.8), QPointF(12.0, 20.2));
        p.drawLine(QPointF(3.8, 12.0), QPointF(20.2, 12.0));
    } else if (n == QLatin1String("shaded")) {
        p.setPen(cpen("#FFFFFF", 1.1));
        p.setBrush(QColor(80, 145, 225, 190));
        p.drawRect(QRectF(3.4, 4.3, 11.0, 11.0));
        p.setBrush(QColor(220, 75, 75, 190));
        p.drawRect(QRectF(10.1, 9.1, 10.6, 10.6));
    } else if (n == QLatin1String("distortion")) {
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#4A90E2")); p.drawRect(QRectF(4.0, 9.0, 4.2, 6.5));
        p.setBrush(QColor("#E6D24A")); p.drawRect(QRectF(9.9, 7.0, 4.2, 10.0));
        p.setBrush(QColor("#E25353")); p.drawRect(QRectF(15.8, 4.5, 4.2, 15.0));
    } else if (n == QLatin1String("td_heatmap")) {
        // 纹素密度偏差热力图：蓝(偏糊) / 绿(达标) / 红(偏密) 棋盘格块
        p.setPen(cpen("#222222", 0.9));
        p.setBrush(QColor("#4A90E2")); p.drawRect(QRectF(3.5, 4.0, 5.6, 16.0));
        p.setBrush(QColor("#5EC978")); p.drawRect(QRectF(9.2, 4.0, 5.6, 16.0));
        p.setBrush(QColor("#E25353")); p.drawRect(QRectF(14.9, 4.0, 5.6, 16.0));
        p.setPen(cpen("#FFFFFF", 1.0));
        p.drawLine(QPointF(3.5, 12.0), QPointF(20.5, 12.0));
    } else if (n == QLatin1String("checker")) {
        p.setPen(cpen("#BDBDBD", 1.0)); p.setBrush(QColor("#E6E6E6"));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#3A3A3A"));
        p.drawRect(QRectF(4.0, 4.0, 8.0, 8.0)); p.drawRect(QRectF(12.0, 12.0, 8.0, 8.0));
    } else if (n == QLatin1String("borders")) {
        p.setPen(cpen("#F0A030", 2.0)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
    } else if (n == QLatin1String("udim")) {
        // UDIM 象限网格：2x2 象限，左下 1001 象限高亮
        p.setPen(cpen("#88A8C4", 1.2));
        p.setBrush(QColor(72, 92, 112, 55));
        p.drawRect(QRectF(3.5, 3.5, 17.0, 17.0));
        p.setBrush(QColor(82, 152, 220, 175));
        p.setPen(cpen("#8CD0FF", 1.4));
        p.drawRect(QRectF(3.5, 12.0, 8.5, 8.5));
        p.setPen(cpen("#C8D8E6", 1.1));
        p.drawLine(QPointF(12.0, 3.5), QPointF(12.0, 20.5));
        p.drawLine(QPointF(3.5, 12.0), QPointF(20.5, 12.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#FFB04D"));
        p.drawRect(QRectF(14.0, 5.5, 4.5, 4.5));
        p.drawRect(QRectF(14.0, 14.0, 4.5, 4.5));
    } else if (n == QLatin1String("multi_tile")) {
        // 多象限背景贴图（Show Multi-Tile）：仅在有 UV 的格子显示填充贴图，空格子仅留边框
        p.setPen(cpen("#7A92A8", 1.2));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.5, 3.5, 8.5, 8.5));
        p.drawRect(QRectF(12.0, 12.0, 8.5, 8.5));
        p.setPen(cpen("#9ED4FF", 1.3));
        p.setBrush(QColor(82, 162, 224, 185));
        p.drawRect(QRectF(3.5, 12.0, 8.5, 8.5));
        p.setBrush(QColor(245, 190, 90, 175));
        p.drawRect(QRectF(12.0, 3.5, 8.5, 8.5));
    } else if (n == QLatin1String("isolate")) {
        p.setPen(cpen("#88C8FF", 1.4)); p.setBrush(QColor(136, 200, 255, 60));
        p.drawRect(QRectF(7.0, 7.0, 10.0, 10.0));
        p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(4.0, 4.0), QPointF(7.0, 7.0));
        p.drawLine(QPointF(20.0, 4.0), QPointF(17.0, 7.0));
        p.drawLine(QPointF(4.0, 20.0), QPointF(7.0, 17.0));
        p.drawLine(QPointF(20.0, 20.0), QPointF(17.0, 17.0));
    } else if (n == QLatin1String("face_3d")) {
        // 3D 视口面高亮：等轴测立方体，顶面高亮橙色填充
        p.setPen(cpen("#C8C8C8", 1.2)); p.setBrush(QColor(80, 90, 102, 110));
        QPolygonF cube;
        cube << QPointF(12.0, 3.5) << QPointF(20.0, 8.0) << QPointF(20.0, 16.5)
             << QPointF(12.0, 20.5) << QPointF(4.0, 16.5) << QPointF(4.0, 8.0);
        p.drawPolygon(cube);
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 165, 55, 205));
        QPolygonF topFace;
        topFace << QPointF(12.0, 3.5) << QPointF(20.0, 8.0) << QPointF(12.0, 12.2) << QPointF(4.0, 8.0);
        p.drawPolygon(topFace);
        p.setPen(cpen("#D0D0D0", 1.2));
        p.drawLine(QPointF(12.0, 12.2), QPointF(12.0, 20.5));
    } else if (n == QLatin1String("seams_3d")) {
        p.setPen(cpen("#D0D0D0", 1.2)); p.setBrush(Qt::NoBrush);
        QPolygonF a; a << QPointF(12.0, 3.5) << QPointF(20.0, 8.0) << QPointF(20.0, 16.5)
                       << QPointF(12.0, 20.5) << QPointF(4.0, 16.5) << QPointF(4.0, 8.0);
        p.drawPolygon(a);
        p.drawLine(QPointF(4.0, 8.0), QPointF(12.0, 12.0));
        p.drawLine(QPointF(20.0, 8.0), QPointF(12.0, 12.0));
        p.drawLine(QPointF(12.0, 12.0), QPointF(12.0, 20.5));
        p.setPen(cpen("#FFB04D", 2.0));
        p.drawLine(QPointF(12.0, 3.5), QPointF(12.0, 12.0));
    } else if (n == QLatin1String("similar_faces")) {
        // 相似面：两个同形高亮多边形 + 中间相似连接点线
        p.setPen(cpen("#FFB04D", 1.3)); p.setBrush(QColor(255, 176, 77, 155));
        QPolygonF f1; f1 << QPointF(3.5, 5.5) << QPointF(11.5, 5.5) << QPointF(10.0, 13.5) << QPointF(5.0, 13.5);
        p.drawPolygon(f1);
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 155));
        QPolygonF f2; f2 << QPointF(12.5, 10.5) << QPointF(20.5, 10.5) << QPointF(19.0, 18.5) << QPointF(14.0, 18.5);
        p.drawPolygon(f2);
        p.setPen(cpen("#FFFFFF", 1.3));
        p.drawLine(QPointF(13.5, 6.8), QPointF(17.5, 6.8));
        p.drawLine(QPointF(13.5, 8.8), QPointF(17.5, 8.8));
    } else if (n == QLatin1String("vert")) {
        p.setPen(cpen("#D8D8D8", 1.0)); p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(6.0, 12.0), 2.6, 2.6);
        p.drawEllipse(QPointF(12.0, 12.0), 2.6, 2.6);
        p.drawEllipse(QPointF(18.0, 12.0), 2.6, 2.6);
    } else if (n == QLatin1String("edge")) {
        p.setPen(cpen("#FFB04D", 2.2)); p.drawLine(QPointF(5.0, 17.0), QPointF(19.0, 7.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFE0B0"));
        p.drawEllipse(QPointF(5.0, 17.0), 2.4, 2.4);
        p.drawEllipse(QPointF(19.0, 7.0), 2.4, 2.4);
    } else if (n == QLatin1String("face")) {
        p.setPen(cpen("#FFB04D", 1.3)); p.setBrush(QColor(255, 176, 77, 150));
        QPolygonF a; a << QPointF(5.0, 6.0) << QPointF(19.0, 6.0) << QPointF(16.0, 18.0) << QPointF(8.0, 18.0);
        p.drawPolygon(a);
    } else if (n == QLatin1String("shell")) {
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(4.0, 5.0, 9.0, 9.0));
        p.drawRect(QRectF(11.0, 10.0, 9.0, 9.0));
    } else if (n == QLatin1String("frame")) {
        p.setPen(cpen("#E0E0E0", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(4.0, 8.0), QPointF(4.0, 4.0)); p.drawLine(QPointF(4.0, 4.0), QPointF(8.0, 4.0));
        p.drawLine(QPointF(16.0, 4.0), QPointF(20.0, 4.0)); p.drawLine(QPointF(20.0, 4.0), QPointF(20.0, 8.0));
        p.drawLine(QPointF(4.0, 16.0), QPointF(4.0, 20.0)); p.drawLine(QPointF(4.0, 20.0), QPointF(8.0, 20.0));
        p.drawLine(QPointF(16.0, 20.0), QPointF(20.0, 20.0)); p.drawLine(QPointF(20.0, 20.0), QPointF(20.0, 16.0));
    } else if (n == QLatin1String("reload")) {
        p.setPen(cpen("#88E088", 1.8));
        p.drawArc(QRectF(4.5, 4.5, 15.0, 15.0), 40 * 16, 290 * 16);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#88E088"));
        QPolygonF a; a << QPointF(19.5, 5.0) << QPointF(13.8, 4.5) << QPointF(17.5, 10.5);
        p.drawPolygon(a);
    } else if (n == QLatin1String("revert_uv")) {
        // 还原初始 UV：橙红逆向回溯弧箭 + 中心原点
        p.setPen(cpen("#F2994A", 1.8));
        p.drawArc(QRectF(4.5, 4.5, 15.0, 15.0), -140 * 16, 285 * 16);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#F2994A"));
        QPolygonF a; a << QPointF(4.2, 6.0) << QPointF(10.0, 4.6) << QPointF(6.2, 10.4);
        p.drawPolygon(a);
        p.setBrush(QColor("#FFE0B0"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.3, 2.3);
    } else if (n == QLatin1String("sync")) {
        p.setPen(cpen("#66B8FF", 1.8));
        p.drawLine(QPointF(4.0, 8.5), QPointF(19.0, 8.5));
        p.drawLine(QPointF(5.0, 15.5), QPointF(20.0, 15.5));
        p.drawLine(QPointF(16.0, 5.5), QPointF(19.0, 8.5)); p.drawLine(QPointF(16.0, 11.5), QPointF(19.0, 8.5));
        p.drawLine(QPointF(8.0, 12.5), QPointF(5.0, 15.5)); p.drawLine(QPointF(8.0, 18.5), QPointF(5.0, 15.5));
    } else if (n == QLatin1String("pull_max")) {
        // 从 Max 读取：向下导入托盘
        p.setPen(cpen("#88E088", 1.8));
        p.drawLine(QPointF(12.0, 3.8), QPointF(12.0, 14.5));
        p.drawLine(QPointF(8.0, 10.8), QPointF(12.0, 14.8));
        p.drawLine(QPointF(16.0, 10.8), QPointF(12.0, 14.8));
        p.setPen(cpen("#D8D8D8", 1.6));
        p.drawLine(QPointF(4.5, 16.0), QPointF(4.5, 19.5));
        p.drawLine(QPointF(4.5, 19.5), QPointF(19.5, 19.5));
        p.drawLine(QPointF(19.5, 19.5), QPointF(19.5, 16.0));
    } else if (n == QLatin1String("external_window")) {
        p.setPen(cpen("#D8D8D8", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(QRectF(4.0, 6.0, 14.0, 14.0), 1.8, 1.8);
        p.setPen(cpen("#66B8FF", 1.8));
        p.drawLine(QPointF(11.5, 12.5), QPointF(19.8, 4.2));
        p.drawLine(QPointF(14.8, 4.2), QPointF(19.8, 4.2));
        p.drawLine(QPointF(19.8, 4.2), QPointF(19.8, 9.2));
    } else if (n == QLatin1String("cut")) {
        p.setPen(cpen("#FFB04D", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(7.0, 18.0), 2.8, 2.8);
        p.drawEllipse(QPointF(17.0, 18.0), 2.8, 2.8);
        p.drawLine(QPointF(9.0, 15.8), QPointF(17.0, 4.0));
        p.drawLine(QPointF(15.0, 15.8), QPointF(7.0, 4.0));
    } else if (n == QLatin1String("sew")) {
        p.setPen(cpen("#FFB04D", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.5, 5.0, 7.0, 14.0));
        p.drawRect(QRectF(13.5, 5.0, 7.0, 14.0));
        p.setPen(cpen("#FFE0B0", 1.4));
        p.drawLine(QPointF(10.5, 8.0), QPointF(13.5, 8.0));
        p.drawLine(QPointF(10.5, 12.0), QPointF(13.5, 12.0));
        p.drawLine(QPointF(10.5, 16.0), QPointF(13.5, 16.0));
    } else if (n == QLatin1String("move_sew")) {
        p.setPen(cpen("#FFB04D", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.5, 4.0, 7.0, 7.0));
        p.drawRect(QRectF(13.5, 13.0, 7.0, 7.0));
        p.setPen(cpen("#66B8FF", 1.8));
        p.drawLine(QPointF(6.0, 12.0), QPointF(18.0, 12.0));
        p.drawLine(QPointF(15.0, 9.0), QPointF(18.0, 12.0)); p.drawLine(QPointF(15.0, 15.0), QPointF(18.0, 12.0));
    } else if (n == QLatin1String("multi_stitch")) {
        // 批量缝合：三块 UV 壳向中心同步贴合焊缝
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 50));
        p.drawRect(QRectF(3.2, 4.0, 6.2, 6.8));
        p.drawRect(QRectF(3.2, 13.2, 6.2, 6.8));
        p.drawRect(QRectF(14.6, 5.0, 6.2, 14.0));
        p.setPen(cpen("#66B8FF", 1.7));
        p.drawLine(QPointF(9.6, 7.4), QPointF(14.2, 9.0));
        p.drawLine(QPointF(9.6, 16.6), QPointF(14.2, 15.0));
        p.setPen(cpen("#FFE0B0", 1.5));
        p.drawLine(QPointF(13.2, 9.0), QPointF(15.2, 9.0));
        p.drawLine(QPointF(13.2, 12.0), QPointF(15.2, 12.0));
        p.drawLine(QPointF(13.2, 15.0), QPointF(15.2, 15.0));
    } else if (n == QLatin1String("split_uvs")) {
        // 拆分点：中心裂开，左右两顶点分离
        p.setPen(cpen("#66B8FF", 1.5));
        p.drawLine(QPointF(9.5, 12.0), QPointF(5.0, 12.0));
        p.drawLine(QPointF(14.5, 12.0), QPointF(19.0, 12.0));
        p.setPen(dashPen("#D8D8D8", 1.2));
        p.drawLine(QPointF(12.0, 4.5), QPointF(12.0, 19.5));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(5.5, 12.0), 2.7, 2.7);
        p.drawEllipse(QPointF(18.5, 12.0), 2.7, 2.7);
    } else if (n == QLatin1String("merge_uvs")) {
        // 焊接点：左右箭头向中心焊点汇聚
        p.setPen(cpen("#66B8FF", 1.5));
        p.drawLine(QPointF(3.5, 12.0), QPointF(9.0, 12.0));
        p.drawLine(QPointF(6.8, 9.6), QPointF(9.0, 12.0));
        p.drawLine(QPointF(6.8, 14.4), QPointF(9.0, 12.0));
        p.drawLine(QPointF(20.5, 12.0), QPointF(15.0, 12.0));
        p.drawLine(QPointF(17.2, 9.6), QPointF(15.0, 12.0));
        p.drawLine(QPointF(17.2, 14.4), QPointF(15.0, 12.0));
        p.setPen(cpen("#FFE0B0", 1.2)); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.8, 2.8);
    } else if (n == QLatin1String("merge_small")) {
        // 合并碎壳：小碎片向大壳靠拢合并
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 70));
        p.drawRect(QRectF(11.0, 5.0, 9.5, 14.0));
        p.setPen(cpen("#FFB04D", 1.3)); p.setBrush(QColor(255, 176, 77, 130));
        p.drawRect(QRectF(3.5, 5.5, 4.2, 4.2));
        p.drawRect(QRectF(3.5, 14.0, 4.2, 4.2));
        p.setPen(cpen("#88E088", 1.6));
        p.drawLine(QPointF(8.2, 12.0), QPointF(12.8, 12.0));
        p.drawLine(QPointF(10.6, 9.8), QPointF(12.8, 12.0));
        p.drawLine(QPointF(10.6, 14.2), QPointF(12.8, 12.0));
    } else if (n == QLatin1String("smart_seam")) {
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        QPolygonF z; z << QPointF(13.0, 2.5) << QPointF(6.0, 13.0) << QPointF(11.0, 13.0)
                        << QPointF(10.0, 21.5) << QPointF(18.0, 10.5) << QPointF(13.0, 10.5);
        p.drawPolygon(z);
    } else if (n == QLatin1String("cut_angle")) {
        // 按角度切：两条射线夹角 + 角度弧线
        p.setPen(cpen("#FFB04D", 1.8));
        p.drawLine(QPointF(5.0, 18.5), QPointF(19.5, 18.5));
        p.drawLine(QPointF(5.0, 18.5), QPointF(15.5, 5.0));
        p.setPen(cpen("#66B8FF", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(0.0, 12.5, 12.0, 12.0), 0, 55 * 16);
    } else if (n == QLatin1String("cut_sg")) {
        // 按平滑组切：左右两平滑曲面以橙色切线分隔
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 80));
        p.drawRoundedRect(QRectF(3.5, 5.5, 7.0, 13.0), 2.5, 2.5);
        p.setPen(cpen("#88E088", 1.3)); p.setBrush(QColor(136, 224, 136, 80));
        p.drawRoundedRect(QRectF(13.5, 5.5, 7.0, 13.0), 2.5, 2.5);
        p.setPen(cpen("#FFB04D", 1.8));
        p.drawLine(QPointF(12.0, 3.8), QPointF(12.0, 20.2));
    } else if (n == QLatin1String("cut_mat")) {
        // 按材质 ID 切：双色斜切色块
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#5294C8"));
        QPolygonF p1; p1 << QPointF(4.0, 4.5) << QPointF(18.0, 4.5) << QPointF(4.0, 18.5);
        p.drawPolygon(p1);
        p.setBrush(QColor("#D97757"));
        QPolygonF p2; p2 << QPointF(20.0, 5.5) << QPointF(20.0, 19.5) << QPointF(6.0, 19.5);
        p.drawPolygon(p2);
        p.setPen(cpen("#FFE0B0", 1.7));
        p.drawLine(QPointF(4.5, 19.5), QPointF(19.5, 4.5));
    } else if (n == QLatin1String("toggle_seam")) {
        // 切换接缝：实线+虚线接缝边 + 切换高亮节点
        p.setPen(cpen("#FFB04D", 2.0));
        p.drawLine(QPointF(4.0, 16.5), QPointF(12.0, 12.0));
        p.setPen(dashPen("#66B8FF", 1.8));
        p.drawLine(QPointF(12.0, 12.0), QPointF(20.0, 7.5));
        p.setPen(cpen("#FFFFFF", 1.2)); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.8, 2.8);
    } else if (n == QLatin1String("clear_seams")) {
        // 清除接缝：橙色接缝线 + 右下红色 X
        p.setPen(cpen("#FFB04D", 1.9));
        p.drawLine(QPointF(4.0, 16.0), QPointF(17.5, 5.0));
        p.setPen(cpen("#F06A6A", 2.0));
        p.drawLine(QPointF(13.5, 13.5), QPointF(19.8, 19.8));
        p.drawLine(QPointF(19.8, 13.5), QPointF(13.5, 19.8));
    } else if (n == QLatin1String("hard_edge")) {
        p.setPen(cpen("#FF7043", 2.2)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(5.0, 19.0), QPointF(12.0, 6.0)); p.drawLine(QPointF(12.0, 6.0), QPointF(20.0, 18.0));
    } else if (n == QLatin1String("edge_loop")) {
        p.setPen(cpen("#66B8FF", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(QRectF(4.0, 7.0, 16.0, 10.0), 4.0, 4.0);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(4.0, 12.0), 2.0, 2.0);
        p.drawEllipse(QPointF(20.0, 12.0), 2.0, 2.0);
    } else if (n == QLatin1String("shortest_path")) {
        p.setPen(cpen("#88E088", 1.5));
        p.drawLine(QPointF(4.0, 19.0), QPointF(9.0, 11.0));
        p.drawLine(QPointF(9.0, 11.0), QPointF(15.0, 13.0));
        p.drawLine(QPointF(15.0, 13.0), QPointF(20.0, 5.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(4.0, 19.0), 2.0, 2.0);
        p.drawEllipse(QPointF(20.0, 5.0), 2.0, 2.0);
    } else if (n == QLatin1String("unfold")) {
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 55));
        QPolygonF a; a << QPointF(4.0, 6.0) << QPointF(11.0, 4.0) << QPointF(20.0, 8.0)
                       << QPointF(13.0, 20.0) << QPointF(4.0, 17.0);
        p.drawPolygon(a);
        p.setPen(cpen("#FFFFFF", 1.2)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(4.0, 6.0), QPointF(13.0, 20.0));
        p.drawLine(QPointF(11.0, 4.0), QPointF(20.0, 8.0));
    } else if (n == QLatin1String("relax")) {
        p.setPen(cpen("#66B8FF", 1.8)); p.setBrush(Qt::NoBrush);
        QPainterPath path;
        path.moveTo(3.5, 9.0);
        path.cubicTo(7.0, 3.5, 10.0, 14.0, 13.0, 9.0);
        path.cubicTo(16.0, 4.0, 19.0, 14.0, 20.5, 10.0);
        p.drawPath(path);
        p.setPen(cpen("#88E088", 1.2));
        p.drawLine(QPointF(4.0, 17.5), QPointF(20.0, 17.5));
    } else if (n == QLatin1String("straighten")) {
        p.setPen(cpen("#FFFFFF", 1.4));
        p.drawLine(QPointF(4.0, 6.0), QPointF(19.0, 6.0));
        p.setPen(cpen("#66B8FF", 1.8)); p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
        p.setPen(cpen("#FFFFFF", 1.4)); p.drawLine(QPointF(4.0, 18.0), QPointF(16.0, 18.0));
    } else if (n == QLatin1String("straighten_shell")) {
        // 拉直 UV 壳：规整网格矩形框
        p.setPen(cpen("#66B8FF", 1.5)); p.setBrush(QColor(102, 184, 255, 55));
        p.drawRect(QRectF(4.0, 4.5, 16.0, 15.0));
        p.setPen(cpen("#E0E0E0", 1.1));
        p.drawLine(QPointF(9.3, 4.5), QPointF(9.3, 19.5));
        p.drawLine(QPointF(14.7, 4.5), QPointF(14.7, 19.5));
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
    } else if (n == QLatin1String("orient")) {
        p.setPen(cpen("#66B8FF", 1.5)); p.setBrush(Qt::NoBrush);
        p.save(); p.translate(12.0, 12.0); p.rotate(-25.0); p.drawRect(QRectF(-6.0, -6.0, 12.0, 12.0)); p.restore();
        p.setPen(cpen("#FFB04D", 1.6));
        p.drawLine(QPointF(3.0, 21.0), QPointF(21.0, 21.0));
    } else if (n == QLatin1String("orient_u")) {
        // 摆正水平：扁矩形沿水平基线对齐
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 70));
        p.drawRect(QRectF(4.0, 7.0, 16.0, 8.0));
        p.setPen(cpen("#FFB04D", 1.8));
        p.drawLine(QPointF(3.5, 18.5), QPointF(20.5, 18.5));
    } else if (n == QLatin1String("orient_v")) {
        // 摆正垂直：竖矩形沿垂直基线对齐
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 70));
        p.drawRect(QRectF(8.5, 4.0, 8.0, 16.0));
        p.setPen(cpen("#FFB04D", 1.8));
        p.drawLine(QPointF(5.0, 3.5), QPointF(5.0, 20.5));
    } else if (n == QLatin1String("orient_to_edge")) {
        // 按边摆正：高亮橙色选中斜边 + 旋转对齐到水平虚线
        p.setPen(dashPen("#88E088", 1.3));
        p.drawLine(QPointF(3.5, 18.5), QPointF(20.5, 18.5));
        p.setPen(cpen("#66B8FF", 1.2)); p.setBrush(QColor(102, 184, 255, 50));
        QPolygonF quad;
        quad << QPointF(5.0, 14.0) << QPointF(16.0, 7.5) << QPointF(19.0, 12.5) << QPointF(8.0, 19.0);
        p.drawPolygon(quad);
        p.setPen(cpen("#FFB04D", 2.2));
        p.drawLine(QPointF(5.0, 14.0), QPointF(16.0, 7.5));
        p.setPen(cpen("#88E088", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(12.5, 9.5, 8.5, 8.5), -10 * 16, 70 * 16);
    } else if (n == QLatin1String("unitize")) {
        // 单面归一化：满格 [0,1] 框 + 四角外扩箭头
        p.setPen(cpen("#66B8FF", 1.5)); p.setBrush(QColor(102, 184, 255, 55));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.setPen(cpen("#FFB04D", 1.6));
        p.drawLine(QPointF(7.0, 7.0), QPointF(17.0, 17.0));
        p.drawLine(QPointF(17.0, 7.0), QPointF(7.0, 17.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFE0B0"));
        for (const QPointF& q : {QPointF(4.0, 4.0), QPointF(20.0, 4.0), QPointF(4.0, 20.0), QPointF(20.0, 20.0)}) {
            p.drawRect(QRectF(q.x() - 1.5, q.y() - 1.5, 3.0, 3.0));
        }
    } else if (n == QLatin1String("pin")) {
        p.setPen(cpen("#F5C85B", 1.4)); p.setBrush(QColor(245, 200, 91, 180));
        QPolygonF a; a << QPointF(8.0, 4.0) << QPointF(16.0, 4.0) << QPointF(15.0, 11.0)
                       << QPointF(18.0, 14.0) << QPointF(6.0, 14.0) << QPointF(9.0, 11.0);
        p.drawPolygon(a);
        p.drawLine(QPointF(12.0, 14.0), QPointF(12.0, 21.0));
    } else if (n == QLatin1String("unpin")) {
        p.setPen(cpen("#B8B8B8", 1.3)); p.setBrush(QColor(180, 180, 180, 100));
        QPolygonF a; a << QPointF(8.5, 4.5) << QPointF(15.5, 4.5) << QPointF(14.5, 11.0)
                       << QPointF(17.0, 13.5) << QPointF(7.0, 13.5) << QPointF(9.5, 11.0);
        p.drawPolygon(a);
        p.drawLine(QPointF(12.0, 13.5), QPointF(12.0, 20.0));
        p.setPen(cpen("#F06A6A", 2.0));
        p.drawLine(QPointF(4.5, 4.5), QPointF(19.5, 19.5));
    } else if (n == QLatin1String("unpin_all")) {
        p.setPen(cpen("#B8B8B8", 1.3)); p.setBrush(QColor(180, 180, 180, 90));
        p.drawEllipse(QPointF(8.0, 8.0), 3.0, 3.0);
        p.drawLine(QPointF(8.0, 11.0), QPointF(8.0, 16.5));
        p.setPen(cpen("#F06A6A", 2.0));
        p.drawLine(QPointF(13.0, 12.0), QPointF(20.0, 19.0));
        p.drawLine(QPointF(20.0, 12.0), QPointF(13.0, 19.0));
    } else if (n == QLatin1String("invert_pin")) {
        // 反转固定：左实心金钉 + 右空心灰钉 + 互换箭头
        p.setPen(cpen("#F5C85B", 1.4)); p.setBrush(QColor(245, 200, 91, 180));
        p.drawEllipse(QPointF(7.0, 7.5), 2.8, 2.8);
        p.drawLine(QPointF(7.0, 10.3), QPointF(7.0, 16.0));
        p.setPen(cpen("#B8B8B8", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(17.0, 15.0), 2.8, 2.8);
        p.drawLine(QPointF(17.0, 17.8), QPointF(17.0, 21.0));
        p.setPen(cpen("#66B8FF", 1.6));
        p.drawLine(QPointF(11.0, 7.0), QPointF(17.5, 7.0));
        p.drawLine(QPointF(15.2, 4.8), QPointF(17.5, 7.0));
        p.drawLine(QPointF(15.2, 9.2), QPointF(17.5, 7.0));
    } else if (n == QLatin1String("constrain_h")) {
        // 水平约束 H：青色双端锁定横线（与视口青色 H 约束高亮一致）
        p.setPen(cpen("#4DD0E1", 2.2));
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
        p.setPen(cpen("#B2EBF2", 1.8));
        p.drawLine(QPointF(4.0, 7.5), QPointF(4.0, 16.5));
        p.drawLine(QPointF(20.0, 7.5), QPointF(20.0, 16.5));
    } else if (n == QLatin1String("constrain_v")) {
        // 垂直约束 V：蓝色双端锁定竖线（与视口蓝色 V 约束高亮一致）
        p.setPen(cpen("#5CA8FF", 2.2));
        p.drawLine(QPointF(12.0, 4.0), QPointF(12.0, 20.0));
        p.setPen(cpen("#B8DCFF", 1.8));
        p.drawLine(QPointF(7.5, 4.0), QPointF(16.5, 4.0));
        p.drawLine(QPointF(7.5, 20.0), QPointF(16.5, 20.0));
    } else if (n == QLatin1String("clear_constraints")) {
        // 清除边约束：淡化正交约束线 + 红色 X
        p.setPen(cpen("#4DD0E1", 1.5));
        p.drawLine(QPointF(4.0, 10.0), QPointF(16.0, 10.0));
        p.setPen(cpen("#5CA8FF", 1.5));
        p.drawLine(QPointF(10.0, 4.0), QPointF(10.0, 16.0));
        p.setPen(cpen("#F06A6A", 2.0));
        p.drawLine(QPointF(13.5, 13.5), QPointF(20.0, 20.0));
        p.drawLine(QPointF(20.0, 13.5), QPointF(13.5, 20.0));
    } else if (n.startsWith(QLatin1String("align_"))) {
        p.setPen(cpen("#FFB04D", 2.0)); p.setBrush(Qt::NoBrush);
        const bool isCu = (n == QLatin1String("align_cu") || n == QLatin1String("align_center_u"));
        const bool isCv = (n == QLatin1String("align_cv") || n == QLatin1String("align_center_v"));
        const bool cu = isCu || isCv;
        const bool top = (n == QLatin1String("align_top") || n == QLatin1String("align_bottom"));
        if (n == QLatin1String("align_left")) p.drawLine(QPointF(4.0, 3.0), QPointF(4.0, 21.0));
        else if (n == QLatin1String("align_right")) p.drawLine(QPointF(20.0, 3.0), QPointF(20.0, 21.0));
        else if (n == QLatin1String("align_top")) p.drawLine(QPointF(3.0, 4.0), QPointF(21.0, 4.0));
        else if (n == QLatin1String("align_bottom")) p.drawLine(QPointF(3.0, 20.0), QPointF(21.0, 20.0));
        else if (isCu) p.drawLine(QPointF(12.0, 3.0), QPointF(12.0, 21.0));
        else if (isCv) p.drawLine(QPointF(3.0, 12.0), QPointF(21.0, 12.0));
        p.setPen(cpen("#D8D8D8", 1.2)); p.setBrush(QColor(216, 216, 216, 70));
        p.drawRect(QRectF(cu ? 6.0 : (n == QLatin1String("align_right") ? 10.0 : 7.0),
                          top ? (n == QLatin1String("align_bottom") ? 10.0 : 7.0) : 7.0,
                          cu ? 12.0 : 9.0, top ? 9.0 : 10.0));
    } else if (n == QLatin1String("linear_align")) {
        // 拉直线：斜直线上均匀排列的三点
        p.setPen(cpen("#66B8FF", 1.7));
        p.drawLine(QPointF(4.5, 19.0), QPointF(19.5, 5.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(5.5, 18.0), 2.3, 2.3);
        p.drawEllipse(QPointF(12.0, 12.0), 2.3, 2.3);
        p.drawEllipse(QPointF(18.5, 6.0), 2.3, 2.3);
    } else if (n == QLatin1String("distribute_u")) {
        // 水平分布：三条竖块等距排布 + 底部水平等距线
        p.setPen(cpen("#66B8FF", 1.2)); p.setBrush(QColor(102, 184, 255, 110));
        p.drawRect(QRectF(3.5, 5.0, 3.6, 11.0));
        p.drawRect(QRectF(10.2, 5.0, 3.6, 11.0));
        p.drawRect(QRectF(16.9, 5.0, 3.6, 11.0));
        p.setPen(cpen("#FFB04D", 1.6));
        p.drawLine(QPointF(4.0, 19.2), QPointF(20.0, 19.2));
    } else if (n == QLatin1String("distribute_v")) {
        // 垂直分布：三条横块等距排布 + 左侧垂直等距线
        p.setPen(cpen("#66B8FF", 1.2)); p.setBrush(QColor(102, 184, 255, 110));
        p.drawRect(QRectF(8.0, 3.5, 11.5, 3.6));
        p.drawRect(QRectF(8.0, 10.2, 11.5, 3.6));
        p.drawRect(QRectF(8.0, 16.9, 11.5, 3.6));
        p.setPen(cpen("#FFB04D", 1.6));
        p.drawLine(QPointF(4.8, 4.0), QPointF(4.8, 20.0));
    } else if (n == QLatin1String("snap_vert")) {
        // 吸附点：青蓝准星环 + 橙色高亮吸附顶点
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 6.2, 6.2);
        p.drawLine(QPointF(12.0, 3.2), QPointF(12.0, 6.2));
        p.drawLine(QPointF(12.0, 17.8), QPointF(12.0, 20.8));
        p.drawLine(QPointF(3.2, 12.0), QPointF(6.2, 12.0));
        p.drawLine(QPointF(17.8, 12.0), QPointF(20.8, 12.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.8, 2.8);
    } else if (n == QLatin1String("snap_edge")) {
        // 吸附边：斜边 + 居中橙色吸附点与蓝色吸附弧
        p.setPen(cpen("#66B8FF", 2.0));
        p.drawLine(QPointF(4.5, 18.5), QPointF(19.5, 5.5));
        p.setPen(cpen("#FFFFFF", 1.1)); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.0), 3.0, 3.0);
        p.setPen(cpen("#88E088", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(6.5, 6.5, 11.0, 11.0), 100 * 16, 80 * 16);
    } else if (n == QLatin1String("snap_face")) {
        // 吸附面：淡蓝多边形面 + 中心高亮橙点
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 70));
        QPolygonF f; f << QPointF(4.5, 6.0) << QPointF(19.5, 6.0) << QPointF(17.0, 18.5) << QPointF(7.0, 18.5);
        p.drawPolygon(f);
        p.setPen(cpen("#FFFFFF", 1.0)); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.2), 2.8, 2.8);
    } else if (n == QLatin1String("grid")) {
        // 背景网格线开关：3x3 清晰网格线（浅灰+主轴微亮，不含吸附圆点）
        p.setPen(cpen("#8E8E8E", 1.1));
        for (int i = 4; i <= 20; i += 5) {
            p.drawLine(QPointF(i, 4.0), QPointF(i, 20.0));
            p.drawLine(QPointF(4.0, i), QPointF(20.0, i));
        }
        p.setPen(cpen("#D8D8D8", 1.4));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
    } else if (n == QLatin1String("grid_snap")) {
        p.setPen(cpen("#66B8FF", 1.1));
        for (int i = 4; i <= 20; i += 5) {
            p.drawLine(QPointF(i, 4.0), QPointF(i, 20.0)); p.drawLine(QPointF(4.0, i), QPointF(20.0, i));
        }
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(14.0, 14.0), 2.7, 2.7);
    } else if (n == QLatin1String("pixel_snap")) {
        p.setPen(cpen("#66B8FF", 1.1)); p.setBrush(QColor(102, 184, 255, 65));
        p.drawRect(QRectF(4.0, 4.0, 7.0, 7.0)); p.drawRect(QRectF(13.0, 4.0, 7.0, 7.0));
        p.drawRect(QRectF(4.0, 13.0, 7.0, 7.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(16.5, 16.5), 2.4, 2.4);
    } else if (n == QLatin1String("pick_target")) {
        // 拾取目标：狙击准星
        p.setPen(cpen("#FFB04D", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 6.0, 6.0);
        p.drawLine(QPointF(12.0, 3.0), QPointF(12.0, 8.0));
        p.drawLine(QPointF(12.0, 16.0), QPointF(12.0, 21.0));
        p.drawLine(QPointF(3.0, 12.0), QPointF(8.0, 12.0));
        p.drawLine(QPointF(16.0, 12.0), QPointF(21.0, 12.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFFFFF"));
        p.drawEllipse(QPointF(12.0, 12.0), 1.8, 1.8);
    } else if (n == QLatin1String("edge_align_tb")) {
        p.setPen(cpen("#FFB04D", 2.0));
        p.drawLine(QPointF(3.5, 4.5), QPointF(20.5, 4.5));
        p.drawLine(QPointF(3.5, 19.5), QPointF(20.5, 19.5));
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 65));
        p.drawRect(QRectF(6.5, 7.5, 11.0, 9.0));
    } else if (n == QLatin1String("edge_align_four")) {
        p.setPen(cpen("#FFB04D", 1.8)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.8, 3.8, 16.4, 16.4));
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 70));
        p.drawRect(QRectF(7.2, 7.2, 9.6, 9.6));
    } else if (n == QLatin1String("settings")) {
        // 齿轮设置图标
        p.setPen(cpen("#D8D8D8", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 4.6, 4.6);
        for (int k = 0; k < 8; ++k) {
            const double ang = k * 0.7853982;
            p.drawLine(QPointF(12.0 + std::cos(ang) * 6.0, 12.0 + std::sin(ang) * 6.0),
                       QPointF(12.0 + std::cos(ang) * 8.6, 12.0 + std::sin(ang) * 8.6));
        }
        p.setPen(Qt::NoPen); p.setBrush(QColor("#66B8FF"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.0, 2.0);
    } else if (n == QLatin1String("guide_overlay")) {
        // 参考线：青色虚线边框与十字线
        p.setPen(dashPen("#4DD0E1", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.drawLine(QPointF(12.0, 4.0), QPointF(12.0, 20.0));
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
    } else if (n == QLatin1String("flip_u")) {
        p.setPen(cpen("#D8D8D8", 1.2)); p.drawLine(QPointF(12.0, 3.0), QPointF(12.0, 21.0));
        p.setBrush(QColor(102, 184, 255, 160)); p.setPen(cpen("#66B8FF", 1.2));
        QPolygonF a; a << QPointF(9.5, 5.0) << QPointF(9.5, 19.0) << QPointF(3.5, 12.0);
        p.drawPolygon(a);
        p.setBrush(QColor(255, 176, 77, 140)); p.setPen(cpen("#FFB04D", 1.2));
        QPolygonF b; b << QPointF(14.5, 5.0) << QPointF(14.5, 19.0) << QPointF(20.5, 12.0);
        p.drawPolygon(b);
    } else if (n == QLatin1String("flip_v")) {
        p.setPen(cpen("#D8D8D8", 1.2)); p.drawLine(QPointF(3.0, 12.0), QPointF(21.0, 12.0));
        p.setBrush(QColor(102, 184, 255, 160)); p.setPen(cpen("#66B8FF", 1.2));
        QPolygonF a; a << QPointF(5.0, 9.5) << QPointF(19.0, 9.5) << QPointF(12.0, 3.5);
        p.drawPolygon(a);
        p.setBrush(QColor(255, 176, 77, 140)); p.setPen(cpen("#FFB04D", 1.2));
        QPolygonF b; b << QPointF(5.0, 14.5) << QPointF(19.0, 14.5) << QPointF(12.0, 20.5);
        p.drawPolygon(b);
    } else if (n == QLatin1String("udim_left") || n == QLatin1String("udim_right")
               || n == QLatin1String("udim_up") || n == QLatin1String("udim_down")) {
        p.setPen(Qt::NoPen); p.setBrush(QColor("#66B8FF"));
        QPolygonF a;
        if (n == QLatin1String("udim_left")) a << QPointF(16.5, 5.5) << QPointF(16.5, 18.5) << QPointF(6.5, 12.0);
        else if (n == QLatin1String("udim_right")) a << QPointF(7.5, 5.5) << QPointF(7.5, 18.5) << QPointF(17.5, 12.0);
        else if (n == QLatin1String("udim_up")) a << QPointF(5.5, 16.5) << QPointF(18.5, 16.5) << QPointF(12.0, 6.5);
        else a << QPointF(5.5, 7.5) << QPointF(18.5, 7.5) << QPointF(12.0, 17.5);
        p.drawPolygon(a);
    } else if (n == QLatin1String("td_get")) {
        // 获取密度：吸管采样图标
        p.setPen(cpen("#88E088", 1.7));
        p.drawLine(QPointF(5.5, 18.5), QPointF(14.5, 9.5));
        p.setPen(cpen("#D8D8D8", 1.5));
        p.drawLine(QPointF(12.0, 7.0), QPointF(17.0, 12.0));
        p.setPen(cpen("#FFB04D", 2.2));
        p.drawLine(QPointF(15.5, 8.5), QPointF(19.0, 5.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#66B8FF"));
        p.drawEllipse(QPointF(5.2, 18.8), 1.8, 1.8);
    } else if (n == QLatin1String("td_set")) {
        // 应用密度：标尺 + 绿色对勾/应用箭头
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 60));
        p.drawRect(QRectF(4.0, 4.5, 16.0, 7.5));
        p.setPen(cpen("#E0E0E0", 1.1));
        p.drawLine(QPointF(8.0, 4.5), QPointF(8.0, 8.5));
        p.drawLine(QPointF(12.0, 4.5), QPointF(12.0, 9.5));
        p.drawLine(QPointF(16.0, 4.5), QPointF(16.0, 8.5));
        p.setPen(cpen("#88E088", 2.0));
        p.drawLine(QPointF(6.5, 16.5), QPointF(10.5, 20.0));
        p.drawLine(QPointF(10.5, 20.0), QPointF(18.0, 13.5));
    } else if (n == QLatin1String("match_shell")) {
        p.setPen(cpen("#F5C85B", 1.4)); p.setBrush(QColor(245, 200, 91, 55));
        p.drawRect(QRectF(4.0, 5.0, 10.0, 10.0)); p.drawRect(QRectF(10.0, 9.0, 10.0, 10.0));
    } else if (n == QLatin1String("snap_shells")) {
        p.setPen(cpen("#F5C85B", 1.4)); p.setBrush(QColor(245, 200, 91, 55));
        p.drawRect(QRectF(3.0, 6.0, 8.0, 12.0)); p.drawRect(QRectF(12.0, 6.0, 8.0, 12.0));
        p.setPen(cpen("#FFFFFF", 1.2)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(3.0, 18.0), QPointF(21.0, 18.0));
    } else if (n == QLatin1String("layout")) {
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#66B8FF")); p.drawRect(QRectF(3.5, 4.0, 9.0, 8.0));
        p.setBrush(QColor("#88E088")); p.drawRect(QRectF(13.0, 4.0, 7.5, 8.0));
        p.setBrush(QColor("#FFB04D")); p.drawRect(QRectF(3.5, 12.5, 17.0, 7.5));
    } else if (n == QLatin1String("stack_shells")) {
        // 堆叠壳：三层等大矩形层叠
        p.setPen(cpen("#8E77D6", 1.3)); p.setBrush(QColor(142, 119, 214, 70));
        p.drawRect(QRectF(8.5, 3.8, 11.5, 10.5));
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 85));
        p.drawRect(QRectF(6.2, 6.8, 11.5, 10.5));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 110));
        p.drawRect(QRectF(4.0, 9.8, 11.5, 10.5));
    } else if (n == QLatin1String("stack_orient_shells")) {
        // 堆叠并定向壳：层叠矩形 + 朝向基准箭头
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 80));
        p.drawRect(QRectF(7.5, 4.5, 11.5, 10.5));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 110));
        p.drawRect(QRectF(4.5, 8.5, 11.5, 10.5));
        p.setPen(cpen("#88E088", 1.8));
        p.drawLine(QPointF(10.2, 17.0), QPointF(10.2, 10.5));
        p.drawLine(QPointF(7.8, 12.8), QPointF(10.2, 10.5));
        p.drawLine(QPointF(12.6, 12.8), QPointF(10.2, 10.5));
    } else if (n == QLatin1String("unstack_shells")) {
        // 取消堆叠壳：两块分离的矩形 + 双向摊开箭头
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 85));
        p.drawRect(QRectF(3.5, 6.5, 7.0, 11.0));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 100));
        p.drawRect(QRectF(13.5, 6.5, 7.0, 11.0));
        p.setPen(cpen("#88E088", 1.6));
        p.drawLine(QPointF(9.5, 12.0), QPointF(14.5, 12.0));
    } else if (n == QLatin1String("gather_shells")) {
        // 聚集壳：四角向中心收拢的箭头 + 中心块
        p.setPen(cpen("#88E088", 1.4)); p.setBrush(QColor(136, 224, 136, 95));
        p.drawRect(QRectF(8.5, 8.5, 7.0, 7.0));
        p.setPen(cpen("#66B8FF", 1.6));
        p.drawLine(QPointF(3.5, 3.5), QPointF(7.5, 7.5));
        p.drawLine(QPointF(20.5, 3.5), QPointF(16.5, 7.5));
        p.drawLine(QPointF(3.5, 20.5), QPointF(7.5, 16.5));
        p.drawLine(QPointF(20.5, 20.5), QPointF(16.5, 16.5));
    } else if (n == QLatin1String("randomize_shells")) {
        // 随机化壳：三个小幅错落微旋方块
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 90));
        p.drawRect(QRectF(4.0, 4.5, 6.5, 6.5));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 100));
        p.drawRect(QRectF(13.0, 6.0, 6.5, 6.5));
        p.setPen(cpen("#88E088", 1.4)); p.setBrush(QColor(136, 224, 136, 95));
        p.drawRect(QRectF(8.0, 13.5, 6.5, 6.5));
    } else if (n == QLatin1String("straighten_border")) {
        // 拉直边界：规整高亮外框 + 四角锚点 + 柔和内部网格
        p.setPen(cpen("#66B8FF", 1.0)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(9.5, 4.5), QPointF(9.5, 19.5));
        p.drawLine(QPointF(14.5, 4.5), QPointF(14.5, 19.5));
        p.drawLine(QPointF(4.5, 9.5), QPointF(19.5, 9.5));
        p.drawLine(QPointF(4.5, 14.5), QPointF(19.5, 14.5));
        p.setPen(cpen("#88E088", 1.8));
        p.drawRect(QRectF(4.5, 4.5, 15.0, 15.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        for (const QPointF& pt : {QPointF(4.5, 4.5), QPointF(19.5, 4.5), QPointF(4.5, 19.5), QPointF(19.5, 19.5)}) {
            p.drawEllipse(pt, 1.8, 1.8);
        }
    } else if (n == QLatin1String("stack_similar_shells")) {
        // 堆叠相似壳：两个完全一致的层叠多边形 + 等号标识
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 85));
        p.drawRect(QRectF(7.5, 4.0, 12.0, 11.0));
        p.setPen(cpen("#88E088", 1.5)); p.setBrush(QColor(136, 224, 136, 105));
        p.drawRect(QRectF(4.5, 8.5, 12.0, 11.0));
        p.setPen(cpen("#FFB04D", 1.7));
        p.drawLine(QPointF(8.0, 12.8), QPointF(13.0, 12.8));
        p.drawLine(QPointF(8.0, 15.5), QPointF(13.0, 15.5));
    } else if (n == QLatin1String("cycle_uvs")) {
        // 循环 UV：四边形外框 + 内部顺/逆时针循环弧箭头
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 45));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.setPen(cpen("#FFB04D", 1.8)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(7.2, 7.2, 9.6, 9.6), 30 * 16, 260 * 16);
        p.drawLine(QPointF(15.6, 8.8), QPointF(16.6, 11.4));
        p.drawLine(QPointF(15.6, 8.8), QPointF(13.2, 9.5));
    } else if (n == QLatin1String("measure_pixel_distance")) {
        // 测量像素距离：斜向标尺刻度 + 两端高亮测点
        p.setPen(cpen("#66B8FF", 1.7));
        p.drawLine(QPointF(5.0, 19.0), QPointF(19.0, 5.0));
        p.setPen(cpen("#B8D4EA", 1.2));
        p.drawLine(QPointF(8.5, 15.5), QPointF(10.3, 17.3));
        p.drawLine(QPointF(12.0, 12.0), QPointF(13.8, 13.8));
        p.drawLine(QPointF(15.5, 8.5), QPointF(17.3, 10.3));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(5.0, 19.0), 2.2, 2.2);
        p.drawEllipse(QPointF(19.0, 5.0), 2.2, 2.2);
    } else if (n == QLatin1String("match_uvs")) {
        // 匹配 UV：左右两点向中心锚点靠拢对齐
        p.setPen(cpen("#66B8FF", 1.5));
        p.drawLine(QPointF(4.0, 12.0), QPointF(9.2, 12.0));
        p.drawLine(QPointF(20.0, 12.0), QPointF(14.8, 12.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#88E088"));
        p.drawEllipse(QPointF(4.5, 12.0), 2.0, 2.0);
        p.drawEllipse(QPointF(19.5, 12.0), 2.0, 2.0);
        p.setBrush(QColor("#FFB04D"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.6, 2.6);
    } else if (n == QLatin1String("symmetrize_uvs")) {
        // 对称 UV：中心虚线镜像轴 + 左右对称梯形/点对
        p.setPen(dashPen("#FFB04D", 1.4));
        p.drawLine(QPointF(12.0, 3.5), QPointF(12.0, 20.5));
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 85));
        QPolygonF leftPoly;
        leftPoly << QPointF(4.2, 7.0) << QPointF(10.0, 5.2) << QPointF(10.0, 18.8) << QPointF(4.2, 17.0);
        p.drawPolygon(leftPoly);
        p.setPen(cpen("#88E088", 1.4)); p.setBrush(QColor(136, 224, 136, 85));
        QPolygonF rightPoly;
        rightPoly << QPointF(19.8, 7.0) << QPointF(14.0, 5.2) << QPointF(14.0, 18.8) << QPointF(19.8, 17.0);
        p.drawPolygon(rightPoly);
    } else if (n == QLatin1String("map_border")) {
        // 映射边界：标准 [0,1] 方形边框 + 内部菱形/弧形网格投影到四角
        p.setPen(cpen("#88E088", 1.8)); p.setBrush(QColor(136, 224, 136, 35));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.setPen(cpen("#66B8FF", 1.2)); p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
        p.drawLine(QPointF(12.0, 4.0), QPointF(12.0, 20.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        for (const QPointF& pt : {QPointF(4.0, 4.0), QPointF(20.0, 4.0), QPointF(4.0, 20.0), QPointF(20.0, 20.0)}) {
            p.drawEllipse(pt, 1.9, 1.9);
        }
    } else if (n == QLatin1String("normalize")) {
        // 归一化 0-1：虚线 0-1 外框 + 内部自适应壳
        p.setPen(dashPen("#B8B8B8", 1.2)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.5, 3.5, 17.0, 17.0));
        p.setPen(cpen("#88E088", 1.5)); p.setBrush(QColor(136, 224, 136, 75));
        p.drawRect(QRectF(6.2, 6.2, 11.6, 11.6));
    } else if (n == QLatin1String("distribute_udim")) {
        // 分发 UDIM：2x2 格子内分布四块彩色壳
        p.setPen(cpen("#888888", 1.0)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.5, 3.5, 17.0, 17.0));
        p.drawLine(QPointF(12.0, 3.5), QPointF(12.0, 20.5));
        p.drawLine(QPointF(3.5, 12.0), QPointF(20.5, 12.0));
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#66B8FF")); p.drawRect(QRectF(5.2, 5.2, 5.0, 5.0));
        p.setBrush(QColor("#88E088")); p.drawRect(QRectF(13.8, 5.2, 5.0, 5.0));
        p.setBrush(QColor("#FFB04D")); p.drawRect(QRectF(5.2, 13.8, 5.0, 5.0));
        p.setBrush(QColor("#B388FF")); p.drawRect(QRectF(13.8, 13.8, 5.0, 5.0));
    } else if (n == QLatin1String("sel_grow")) {
        // 扩大选区：中心高亮块 + 外框扩张
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.8, 3.8, 16.4, 16.4));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 150));
        p.drawRect(QRectF(8.5, 8.5, 7.0, 7.0));
        p.setPen(cpen("#88E088", 1.6));
        p.drawLine(QPointF(12.0, 8.2), QPointF(12.0, 4.8));
        p.drawLine(QPointF(12.0, 15.8), QPointF(12.0, 19.2));
        p.drawLine(QPointF(8.2, 12.0), QPointF(4.8, 12.0));
        p.drawLine(QPointF(15.8, 12.0), QPointF(19.2, 12.0));
    } else if (n == QLatin1String("sel_shrink")) {
        // 缩小选区：外框 + 四向向内收缩
        p.setPen(dashPen("#B8B8B8", 1.2)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(3.8, 3.8, 16.4, 16.4));
        p.setPen(cpen("#FFB04D", 1.4)); p.setBrush(QColor(255, 176, 77, 150));
        p.drawRect(QRectF(8.5, 8.5, 7.0, 7.0));
        p.setPen(cpen("#F06A6A", 1.6));
        p.drawLine(QPointF(4.5, 4.5), QPointF(8.0, 8.0));
        p.drawLine(QPointF(19.5, 4.5), QPointF(16.0, 8.0));
        p.drawLine(QPointF(4.5, 19.5), QPointF(8.0, 16.0));
        p.drawLine(QPointF(19.5, 19.5), QPointF(16.0, 16.0));
    } else if (n == QLatin1String("sel_invert")) {
        // 反选：对角反转双色格
        p.setPen(cpen("#D8D8D8", 1.2)); p.setBrush(QColor("#2E2E2E"));
        p.drawRect(QRectF(4.0, 4.0, 16.0, 16.0));
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFB04D"));
        p.drawRect(QRectF(4.6, 4.6, 7.4, 7.4));
        p.drawRect(QRectF(12.0, 12.0, 7.4, 7.4));
    } else if (n == QLatin1String("flipped_face")) {
        // 翻转面：红色背面多边形 + 翻转弧箭
        p.setPen(cpen("#F06A6A", 1.4)); p.setBrush(QColor(240, 106, 106, 135));
        QPolygonF f; f << QPointF(4.0, 6.0) << QPointF(16.0, 6.0) << QPointF(13.5, 17.5) << QPointF(5.5, 17.5);
        p.drawPolygon(f);
        p.setPen(cpen("#F5C85B", 1.7)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(11.0, 9.5, 9.5, 9.5), -30 * 16, 210 * 16);
    } else if (n == QLatin1String("overlap_face")) {
        // 重叠面：两个交叠面片，中间重叠区醒目红橙高亮
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 85));
        p.drawRect(QRectF(3.8, 4.2, 11.2, 11.2));
        p.setPen(cpen("#FFB04D", 1.3)); p.setBrush(QColor(255, 176, 77, 85));
        p.drawRect(QRectF(9.0, 8.6, 11.2, 11.2));
        p.setPen(cpen("#FFFFFF", 1.0)); p.setBrush(QColor(240, 84, 84, 210));
        p.drawRect(QRectF(9.0, 8.6, 6.0, 6.8));
    } else if (n == QLatin1String("planar")) {
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 60));
        QPolygonF a; a << QPointF(4.0, 8.0) << QPointF(20.0, 8.0) << QPointF(17.0, 18.0) << QPointF(7.0, 18.0);
        p.drawPolygon(a);
        p.setPen(cpen("#FFFFFF", 1.0));
        p.drawLine(QPointF(12.0, 8.0), QPointF(12.0, 18.0));
        p.drawLine(QPointF(5.5, 13.0), QPointF(18.5, 13.0));
    } else if (n == QLatin1String("planar_x") || n == QLatin1String("planar_y") || n == QLatin1String("planar_z")) {
        const char* col = (n == QLatin1String("planar_x")) ? "#F06A6A"
                        : (n == QLatin1String("planar_y")) ? "#73D673" : "#5CA8FF";
        p.setPen(cpen(col, 1.4)); p.setBrush(QColor(QString::fromLatin1(col)));
        p.setOpacity(0.28);
        QPolygonF a; a << QPointF(4.0, 10.0) << QPointF(20.0, 10.0) << QPointF(17.5, 19.0) << QPointF(6.5, 19.0);
        p.drawPolygon(a);
        p.setOpacity(1.0);
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(a);
        p.setPen(cpen(col, 2.0));
        p.drawLine(QPointF(12.0, 14.0), QPointF(12.0, 4.2));
        p.drawLine(QPointF(9.0, 7.2), QPointF(12.0, 4.2));
        p.drawLine(QPointF(15.0, 7.2), QPointF(12.0, 4.2));
    } else if (n == QLatin1String("cylindrical")) {
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 45));
        p.drawRect(QRectF(6.0, 4.0, 12.0, 16.0));
        p.setBrush(QColor("#3A3A3A"));
        p.drawEllipse(QRectF(6.0, 3.0, 12.0, 4.0));
        p.setBrush(QColor(102, 184, 255, 45));
        p.drawEllipse(QRectF(6.0, 17.0, 12.0, 4.0));
    } else if (n == QLatin1String("spherical")) {
        p.setPen(cpen("#66B8FF", 1.4)); p.setBrush(QColor(102, 184, 255, 50));
        p.drawEllipse(QPointF(12.0, 12.0), 8.0, 8.0);
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 3.4, 8.0);
        p.drawLine(QPointF(4.0, 12.0), QPointF(20.0, 12.0));
    } else if (n == QLatin1String("auto_proj")) {
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 55));
        QPolygonF a; a << QPointF(12.0, 3.5) << QPointF(20.0, 8.0) << QPointF(20.0, 16.5)
                       << QPointF(12.0, 20.5) << QPointF(4.0, 16.5) << QPointF(4.0, 8.0);
        p.drawPolygon(a);
        p.setBrush(Qt::NoBrush);
        p.drawLine(QPointF(4.0, 8.0), QPointF(12.0, 12.0));
        p.drawLine(QPointF(20.0, 8.0), QPointF(12.0, 12.0));
        p.drawLine(QPointF(12.0, 12.0), QPointF(12.0, 20.5));
    } else if (n == QLatin1String("uv_channel")) {
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 55));
        p.drawRect(QRectF(4.0, 6.5, 16.0, 5.0));
        p.setBrush(QColor("#3E3E3E")); p.drawRect(QRectF(4.0, 13.0, 16.0, 5.0));
    } else if (n == QLatin1String("channel_new")) {
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 55));
        p.drawRect(QRectF(3.8, 6.5, 13.0, 4.8));
        p.setBrush(QColor("#3E3E3E")); p.drawRect(QRectF(3.8, 12.8, 13.0, 4.8));
        p.setPen(cpen("#88E088", 2.0));
        p.drawLine(QPointF(17.5, 12.5), QPointF(17.5, 19.5));
        p.drawLine(QPointF(14.0, 16.0), QPointF(21.0, 16.0));
    } else if (n == QLatin1String("channel_copy")) {
        p.setPen(cpen("#66B8FF", 1.3)); p.setBrush(QColor(102, 184, 255, 50));
        p.drawRect(QRectF(3.5, 5.0, 11.0, 11.0)); p.drawRect(QRectF(9.5, 9.0, 11.0, 11.0));
    } else if (n == QLatin1String("channel_clear")) {
        p.setPen(cpen("#B8B8B8", 1.3)); p.setBrush(QColor(180, 180, 180, 40));
        p.drawRect(QRectF(3.8, 6.5, 13.0, 4.8));
        p.drawRect(QRectF(3.8, 12.8, 13.0, 4.8));
        p.setPen(cpen("#F06A6A", 2.0));
        p.drawLine(QPointF(14.0, 13.0), QPointF(20.2, 19.2));
        p.drawLine(QPointF(20.2, 13.0), QPointF(14.0, 19.2));
    } else if (n == QLatin1String("ch_prev") || n == QLatin1String("ch_next")) {
        p.setPen(Qt::NoPen); p.setBrush(QColor("#D8D8D8"));
        QPolygonF a;
        if (n == QLatin1String("ch_prev")) a << QPointF(15.0, 5.0) << QPointF(15.0, 19.0) << QPointF(6.0, 12.0);
        else a << QPointF(9.0, 5.0) << QPointF(9.0, 19.0) << QPointF(18.0, 12.0);
        p.drawPolygon(a);
    } else if (n == QLatin1String("chevron_down")) {
        p.setPen(cpen("#D8D8D8", 2.4)); p.setBrush(Qt::NoBrush);
        QPolygonF a; a << QPointF(5.5, 9.0) << QPointF(12.0, 15.5) << QPointF(18.5, 9.0);
        p.drawPolyline(a);
    } else if (n == QLatin1String("lock_uv")) {
        // 锁定 UV（激活闭锁态）：高对比亮白/金色闭锁锁头
        p.setPen(cpen("#FFFFFF", 1.8)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(7.5, 3.8, 9.0, 9.5), 0, 180 * 16);
        p.drawLine(QPointF(7.5, 8.5), QPointF(7.5, 11.2));
        p.drawLine(QPointF(16.5, 8.5), QPointF(16.5, 11.2));
        p.setPen(cpen("#FFF2CC", 1.3)); p.setBrush(QColor("#FFD06B"));
        p.drawRoundedRect(QRectF(5.2, 10.8, 13.6, 9.6), 2.0, 2.0);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#5C3A08"));
        p.drawEllipse(QPointF(12.0, 15.0), 1.6, 1.6);
        p.drawRect(QRectF(11.3, 15.8, 1.4, 2.5));
    } else if (n == QLatin1String("lock_uv_open")) {
        // 锁定 UV（未锁定开锁态）：浅灰蓝开锁锁头
        p.setPen(cpen("#C8D4DE", 1.7)); p.setBrush(Qt::NoBrush);
        p.drawArc(QRectF(7.5, 3.5, 9.0, 9.0), 25 * 16, 155 * 16);
        p.drawLine(QPointF(7.5, 8.0), QPointF(7.5, 11.2));
        p.setPen(cpen("#D8D8D8", 1.3)); p.setBrush(QColor(190, 200, 210, 70));
        p.drawRoundedRect(QRectF(5.2, 10.8, 13.6, 9.6), 2.0, 2.0);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#E0E0E0"));
        p.drawEllipse(QPointF(12.0, 15.4), 1.5, 1.5);
    } else if (n == QLatin1String("texture")) {
        // 拾取模型贴图：高对比度画框 + 太阳 + 双峰
        p.setPen(cpen("#EAEAEA", 1.6)); p.setBrush(QColor(36, 44, 54, 140));
        p.drawRoundedRect(QRectF(3.4, 4.2, 17.2, 15.6), 2.0, 2.0);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFD54F"));
        p.drawEllipse(QPointF(8.2, 8.8), 1.9, 1.9);
        p.setBrush(QColor("#6FCF97"));
        QPolygonF mt;
        mt << QPointF(4.8, 18.2) << QPointF(9.8, 12.2) << QPointF(13.0, 15.2)
           << QPointF(16.0, 11.2) << QPointF(19.2, 18.2);
        p.drawPolygon(mt);
    } else if (n == QLatin1String("hotbox")) {
        // 右键热盒（方案 1 原版）：单环 + 8 方向放射点
        p.setPen(cpen("#8CC4EA", 1.6)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 7.2, 7.2);
        p.setBrush(QColor(35, 38, 44, 235)); p.setPen(cpen("#B8DEFF", 1.4));
        p.drawEllipse(QPointF(12.0, 12.0), 2.6, 2.6);
        p.setPen(Qt::NoPen);
        for (int k = 0; k < 8; ++k) {
            const double ang = -1.5707963 + k * 0.7853982;
            const double x = 12.0 + std::cos(ang) * 9.3;
            const double y = 12.0 + std::sin(ang) * 9.3;
            p.setBrush((k % 2 == 0) ? QColor("#FFB04D") : QColor("#8CC4EA"));
            p.drawEllipse(QPointF(x, y), 1.6, 1.6);
        }
    } else if (n == QLatin1String("hotbox_maya")) {
        // 右键热盒（方案 2 Maya 2020 版）：双环径向菜单 + 高亮外扩子扇区
        p.setPen(cpen("#FFFFFF", 1.5)); p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.0, 12.0), 8.6, 8.6);
        p.setPen(cpen("#FFD06B", 1.4));
        p.drawEllipse(QPointF(12.0, 12.0), 4.8, 4.8);
        p.setPen(Qt::NoPen); p.setBrush(QColor("#FFD06B"));
        p.drawEllipse(QPointF(12.0, 12.0), 2.0, 2.0);
        for (int k = 0; k < 4; ++k) {
            const double ang = -1.5707963 + k * 1.5707963;
            const double x = 12.0 + std::cos(ang) * 8.6;
            const double y = 12.0 + std::sin(ang) * 8.6;
            p.setBrush(QColor("#FFB04D"));
            p.drawEllipse(QPointF(x, y), 1.9, 1.9);
        }
    } else {
        p.setPen(cpen("#CCCCCC", 1.4)); p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(4.8, 4.8, 14.4, 14.4));
    }
}

QIcon uvIcon(const QString& name, int size)
{
    const int s = std::max(8, size);
    QIcon icon;
    auto renderPixmap = [&](qreal dpr) {
        const int px = static_cast<int>(std::lround(s * dpr));
        QPixmap pm(px, px);
        pm.setDevicePixelRatio(dpr);
        pm.fill(Qt::transparent);
        QPainter p(&pm);
        p.setRenderHint(QPainter::Antialiasing, true);
        p.setRenderHint(QPainter::SmoothPixmapTransform, true);
        p.scale(static_cast<qreal>(s) / 24.0, static_cast<qreal>(s) / 24.0);
        drawGlyph(p, name);
        p.end();
        return pm;
    };
    icon.addPixmap(renderPixmap(1.0));
    icon.addPixmap(renderPixmap(2.0));
    return icon;
}
