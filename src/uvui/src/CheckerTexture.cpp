#include "CheckerTexture.h"

#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QRectF>

#include <algorithm>
#include <cmath>

namespace {

QColor hsvColor(double h, double s, double v)
{
    h = h - std::floor(h);
    return QColor::fromHsvF(static_cast<float>(h), static_cast<float>(s), static_cast<float>(v));
}

void drawCenterCrosshair(QPainter& painter, int size)
{
    QPen pen(QColor(235, 95, 75, 135));
    pen.setWidthF(std::max(1.5, size / 512.0 * 1.8));
    painter.setPen(pen);
    const double half = size * 0.5;
    painter.drawLine(QPointF(0.0, half), QPointF(static_cast<double>(size), half));
    painter.drawLine(QPointF(half, 0.0), QPointF(half, static_cast<double>(size)));
}

/// 样式 1：数字彩格 (01-64) + 2x2 精细子格 + 柔和色相分区。
void drawNumberedColor(QPainter& painter, int size, int cells)
{
    const double cell = size / static_cast<double>(cells);
    const double sub = cell * 0.5;

    QFont font(QStringLiteral("Consolas"));
    font.setPixelSize(std::max(11, static_cast<int>(cell * 0.42)));
    font.setBold(true);
    painter.setFont(font);

    QPen majorPen(QColor(24, 24, 24, 155));
    majorPen.setWidthF(std::max(1.0, size / 512.0));
    QPen subPen(QColor(255, 255, 255, 32));
    subPen.setWidthF(1.0);
    const double off = std::max(1.0, size / 512.0);

    for (int r = 0; r < cells; ++r) {
        for (int c = 0; c < cells; ++c) {
            const double x0 = c * cell;
            const double y0 = r * cell;
            const bool isLight = ((r + c) % 2 == 0);
            const double hue = std::fmod(c * 0.085 + r * 0.055 + 0.56, 1.0);
            QColor c1;
            QColor c2;
            if (isLight) {
                c1 = QColor(226, 226, 226);
                c2 = hsvColor(hue, 0.14, 0.78);
            } else {
                c1 = hsvColor(hue, 0.34, 0.36);
                c2 = hsvColor(hue, 0.30, 0.46);
            }
            for (int sr = 0; sr < 2; ++sr) {
                for (int sc = 0; sc < 2; ++sc) {
                    painter.fillRect(QRectF(x0 + sc * sub, y0 + sr * sub, sub + 0.6, sub + 0.6),
                                     ((sr + sc) % 2 == 0) ? c1 : c2);
                }
            }
            painter.setPen(subPen);
            painter.drawLine(QPointF(x0 + sub, y0), QPointF(x0 + sub, y0 + cell));
            painter.drawLine(QPointF(x0, y0 + sub), QPointF(x0 + cell, y0 + sub));
            painter.setPen(majorPen);
            painter.drawRect(QRectF(x0, y0, cell, cell));

            if (cell >= 20) {
                const QString label = QStringLiteral("%1").arg(r * cells + c + 1, 2, 10, QLatin1Char('0'));
                const QRectF rect(x0, y0, cell, cell);
                painter.setPen(isLight ? QColor(255, 255, 255, 190) : QColor(15, 15, 18, 200));
                painter.drawText(rect.translated(off, off), Qt::AlignCenter, label);
                painter.setPen(isLight ? QColor(34, 34, 38) : QColor(246, 246, 248));
                painter.drawText(rect, Qt::AlignCenter, label);
            }
        }
    }
    drawCenterCrosshair(painter, size);
}

/// 样式 2：经典黑白格（纯黑白/深灰高对比 + 淡边线）。
void drawClassicBw(QPainter& painter, int size, int cells)
{
    const double cell = size / static_cast<double>(cells);
    const QColor lightCol(232, 232, 232);
    const QColor darkCol(46, 46, 48);
    QPen borderPen(QColor(24, 24, 24, 90));
    borderPen.setWidthF(std::max(1.0, size / 512.0));

    for (int r = 0; r < cells; ++r) {
        for (int c = 0; c < cells; ++c) {
            const double x0 = c * cell;
            const double y0 = r * cell;
            painter.fillRect(QRectF(x0, y0, cell + 0.6, cell + 0.6),
                             ((r + c) % 2 == 0) ? lightCol : darkCol);
            painter.setPen(borderPen);
            painter.drawRect(QRectF(x0, y0, cell, cell));
        }
    }
}

/// 样式 3：字母坐标格 (A1-H8) + 方向小三角 + 四象限配色。
void drawUvGridAlpha(QPainter& painter, int size, int cells)
{
    const double cell = size / static_cast<double>(cells);
    const double halfCells = cells * 0.5;
    const QColor quadDark[4] = {
        QColor(52, 82, 112),
        QColor(48, 96, 88),
        QColor(102, 74, 54),
        QColor(86, 62, 102),
    };
    const QColor lightCol(222, 222, 222);
    const QColor subLight(186, 186, 186, 150);
    const QColor subDark(255, 255, 255, 42);
    QPen gridPen(QColor(28, 28, 28, 125));
    gridPen.setWidthF(std::max(1.0, size / 512.0));

    QFont font(QStringLiteral("Consolas"));
    font.setPixelSize(std::max(10, static_cast<int>(cell * 0.34)));
    font.setBold(true);
    painter.setFont(font);

    for (int r = 0; r < cells; ++r) {
        for (int c = 0; c < cells; ++c) {
            const double x0 = c * cell;
            const double y0 = r * cell;
            const bool isLight = ((r + c) % 2 == 0);
            QColor col = lightCol;
            if (!isLight) {
                const int q = ((r < halfCells) ? 0 : 2) + ((c < halfCells) ? 0 : 1);
                col = quadDark[q];
            }
            painter.fillRect(QRectF(x0, y0, cell + 0.6, cell + 0.6), col);

            QPen subPen(isLight ? subLight : subDark);
            subPen.setWidthF(1.0);
            painter.setPen(subPen);
            painter.drawLine(QPointF(x0 + cell * 0.5, y0), QPointF(x0 + cell * 0.5, y0 + cell));
            painter.drawLine(QPointF(x0, y0 + cell * 0.5), QPointF(x0 + cell, y0 + cell * 0.5));

            painter.setPen(gridPen);
            painter.drawRect(QRectF(x0, y0, cell, cell));

            if (cell >= 20) {
                const QString label = QStringLiteral("%1%2")
                                          .arg(QChar(static_cast<ushort>('A' + (c % 26))))
                                          .arg(cells - r);
                painter.setPen(isLight ? QColor(30, 30, 32) : QColor(240, 240, 242));
                painter.drawText(QRectF(x0, y0, cell, cell), Qt::AlignCenter, label);

                const double triSz = std::max(4.0, cell * 0.13);
                const QColor triCol = isLight ? QColor(215, 72, 58, 185) : QColor(246, 202, 78, 195);
                QPolygonF tri;
                tri << QPointF(x0 + cell - triSz - 2.0, y0 + 2.0) << QPointF(x0 + cell - 2.0, y0 + 2.0)
                    << QPointF(x0 + cell - 2.0, y0 + triSz + 2.0);
                painter.setPen(Qt::NoPen);
                painter.setBrush(triCol);
                painter.drawPolygon(tri);
                painter.setBrush(Qt::NoBrush);
            }
        }
    }
    drawCenterCrosshair(painter, size);
}

/// 样式 4：十字准星彩格（每格内嵌正圆环与精准十字）。
void drawColorCross(QPainter& painter, int size, int cells)
{
    const double cell = size / static_cast<double>(cells);
    const double lineW = std::max(1.2, size / 512.0 * 1.4);
    QPen borderPen(QColor(25, 25, 25, 150));
    borderPen.setWidthF(std::max(1.0, size / 512.0));

    for (int r = 0; r < cells; ++r) {
        for (int c = 0; c < cells; ++c) {
            const double x0 = c * cell;
            const double y0 = r * cell;
            const bool isLight = ((r + c) % 2 == 0);
            const double hue = std::fmod(c / static_cast<double>(cells) * 0.72
                                             + r / static_cast<double>(cells) * 0.28,
                                         1.0);
            QColor bg;
            QColor fg;
            QColor dot;
            if (isLight) {
                bg = hsvColor(hue, 0.28, 0.84);
                fg = QColor(36, 36, 40, 195);
                dot = QColor(215, 65, 55, 210);
            } else {
                bg = hsvColor(hue, 0.42, 0.36);
                fg = QColor(240, 240, 244, 195);
                dot = QColor(250, 210, 80, 220);
            }
            painter.fillRect(QRectF(x0, y0, cell + 0.6, cell + 0.6), bg);

            const double cx = x0 + cell * 0.5;
            const double cy = y0 + cell * 0.5;
            const double rad = cell * 0.32;

            painter.setBrush(Qt::NoBrush);
            QPen fgPen(fg);
            fgPen.setWidthF(lineW);
            painter.setPen(fgPen);
            painter.drawEllipse(QPointF(cx, cy), rad, rad);
            painter.drawLine(QPointF(x0 + cell * 0.14, cy), QPointF(x0 + cell * 0.86, cy));
            painter.drawLine(QPointF(cx, y0 + cell * 0.14), QPointF(cx, y0 + cell * 0.86));

            painter.setPen(Qt::NoPen);
            painter.setBrush(dot);
            const double dotR = std::max(2.0, cell * 0.055);
            painter.drawEllipse(QPointF(cx, cy), dotR, dotR);

            painter.setBrush(Qt::NoBrush);
            painter.setPen(borderPen);
            painter.drawRect(QRectF(x0, y0, cell, cell));
        }
    }
    drawCenterCrosshair(painter, size);
}

/// 样式 5：黑白数字格 (01-64) — 纯灰度高对比 + 2x2 细格 + 醒目数字。
void drawFineBwNum(QPainter& painter, int size, int cells)
{
    const double cell = size / static_cast<double>(cells);
    const double sub = cell * 0.5;

    QFont font(QStringLiteral("Consolas"));
    font.setPixelSize(std::max(11, static_cast<int>(cell * 0.42)));
    font.setBold(true);
    painter.setFont(font);

    QPen majorPen(QColor(20, 20, 20, 175));
    majorPen.setWidthF(std::max(1.0, size / 512.0));
    const double off = std::max(1.0, size / 512.0);

    for (int r = 0; r < cells; ++r) {
        for (int c = 0; c < cells; ++c) {
            const double x0 = c * cell;
            const double y0 = r * cell;
            const bool isLight = ((r + c) % 2 == 0);
            QColor c1 = isLight ? QColor(232, 232, 232) : QColor(60, 60, 62);
            QColor c2 = isLight ? QColor(204, 204, 204) : QColor(82, 82, 85);
            for (int sr = 0; sr < 2; ++sr) {
                for (int sc = 0; sc < 2; ++sc) {
                    painter.fillRect(QRectF(x0 + sc * sub, y0 + sr * sub, sub + 0.6, sub + 0.6),
                                     ((sr + sc) % 2 == 0) ? c1 : c2);
                }
            }
            painter.setPen(majorPen);
            painter.drawRect(QRectF(x0, y0, cell, cell));

            if (cell >= 20) {
                const QString label = QStringLiteral("%1").arg(r * cells + c + 1, 2, 10, QLatin1Char('0'));
                const QRectF rect(x0, y0, cell, cell);
                painter.setPen(isLight ? QColor(255, 255, 255, 190) : QColor(12, 12, 14, 210));
                painter.drawText(rect.translated(off, off), Qt::AlignCenter, label);
                painter.setPen(isLight ? QColor(28, 28, 30) : QColor(244, 244, 246));
                painter.drawText(rect, Qt::AlignCenter, label);
            }
        }
    }
}

} // namespace

CheckerStyle checkerStyleAt(int index)
{
    if (index < 0 || index >= kCheckerStyleCount) {
        return CheckerStyle::NumberedColor;
    }
    return static_cast<CheckerStyle>(index);
}

int checkerStyleIndex(CheckerStyle style)
{
    const int index = static_cast<int>(style);
    return (index >= 0 && index < kCheckerStyleCount) ? index : 0;
}

QString checkerStyleName(CheckerStyle style)
{
    switch (style) {
    case CheckerStyle::NumberedColor: return QString::fromUtf8("数字彩格 (01-64)");
    case CheckerStyle::ClassicBw: return QString::fromUtf8("经典黑白格");
    case CheckerStyle::UvGridAlpha: return QString::fromUtf8("字母坐标格 (A1-H8)");
    case CheckerStyle::ColorCross: return QString::fromUtf8("十字准星彩格");
    case CheckerStyle::FineBwNum: return QString::fromUtf8("黑白数字格 (01-64)");
    }
    return QString::fromUtf8("数字彩格 (01-64)");
}

QString checkerStyleDescription(CheckerStyle style)
{
    switch (style) {
    case CheckerStyle::NumberedColor:
        return QString::fromUtf8("8x8 数字编号 + 2x2 细格 + 柔和彩区");
    case CheckerStyle::ClassicBw:
        return QString::fromUtf8("纯黑白高对比度，专注检查拉伸与密度");
    case CheckerStyle::UvGridAlpha:
        return QString::fromUtf8("行列坐标 + 方向角标，定位 UV 朝向");
    case CheckerStyle::ColorCross:
        return QString::fromUtf8("圆环 + 十字准星，极易察觉斜向拉伸");
    case CheckerStyle::FineBwNum:
        return QString::fromUtf8("无彩色干扰的纯灰度高对比数字棋盘格");
    }
    return {};
}

QString checkerStyleId(CheckerStyle style)
{
    switch (style) {
    case CheckerStyle::NumberedColor: return QStringLiteral("numbered_color");
    case CheckerStyle::ClassicBw: return QStringLiteral("classic_bw");
    case CheckerStyle::UvGridAlpha: return QStringLiteral("uv_grid_alpha");
    case CheckerStyle::ColorCross: return QStringLiteral("color_cross");
    case CheckerStyle::FineBwNum: return QStringLiteral("fine_bw_num");
    }
    return QStringLiteral("numbered_color");
}

QImage renderCheckerTile(int cells, CheckerStyle style, int size)
{
    cells = std::clamp(cells, 1, 128);
    size = std::clamp(size, 64, 4096);
    QImage image(size, size, QImage::Format_RGB32);
    image.fill(QColor(34, 34, 38));
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);
    switch (style) {
    case CheckerStyle::NumberedColor: drawNumberedColor(painter, size, cells); break;
    case CheckerStyle::ClassicBw: drawClassicBw(painter, size, cells); break;
    case CheckerStyle::UvGridAlpha: drawUvGridAlpha(painter, size, cells); break;
    case CheckerStyle::ColorCross: drawColorCross(painter, size, cells); break;
    case CheckerStyle::FineBwNum: drawFineBwNum(painter, size, cells); break;
    }
    painter.end();
    return image;
}
