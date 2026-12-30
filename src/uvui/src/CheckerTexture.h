#pragma once

#include <QImage>
#include <QString>

/// 参考棋盘格测试图样式（对齐 max_maya_uv/core/checker_tex.py 的 5 种样式）。
enum class CheckerStyle {
    NumberedColor = 0, ///< 数字彩格 (01-64)：8x8 数字编号 + 2x2 细格 + 柔和彩区
    ClassicBw = 1,     ///< 经典黑白格：纯黑白高对比度
    UvGridAlpha = 2,   ///< 字母坐标格 (A1-H8)：行列坐标 + 方向角标 + 四象限配色
    ColorCross = 3,    ///< 十字准星彩格：圆环 + 十字准星
    FineBwNum = 4      ///< 黑白数字格 (01-64)：纯灰度高对比数字棋盘格
};

constexpr int kCheckerStyleCount = 5;

/// 校验并归一化样式索引。
CheckerStyle checkerStyleAt(int index);
int checkerStyleIndex(CheckerStyle style);
QString checkerStyleName(CheckerStyle style);
QString checkerStyleDescription(CheckerStyle style);
/// 参考实现中的样式 ID（用于持久化 / 命令行验收）。
QString checkerStyleId(CheckerStyle style);

/// 生成一张正方形棋盘格基础贴图：cells x cells 格铺满 0-1 象限（默认 8 格，与参考 01-64 一致）。
QImage renderCheckerTile(int cells, CheckerStyle style, int size = 1024);
