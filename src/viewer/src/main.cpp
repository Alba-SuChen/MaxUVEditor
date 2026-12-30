// MaxUVDock 独立预览宿主（不依赖 3ds Max，用于开发期验收 UV 编辑器 UI / 渲染 / 交互）。
// 正式交付形态是由 src/maxplugin 生成的 .gup 插件，把同一个 UVEditorPanel 放进 Max 的 QDockWidget。

#include <QApplication>
#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QDebug>
#include <QKeyEvent>
#include <QMainWindow>
#include <QMouseEvent>
#include <QPalette>
#include <QPixmap>
#include <QTextStream>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "UVEditorPanel.h"
#include "UVToolkit.h"
#include "UVViewport.h"
#include "muv/Selection.h"

namespace {

void applyDarkPalette(QApplication& app)
{
    app.setStyle(QStringLiteral("Fusion"));

    QPalette p;
    p.setColor(QPalette::Window, QColor(37, 39, 44));
    p.setColor(QPalette::WindowText, QColor(224, 228, 234));
    p.setColor(QPalette::Base, QColor(30, 32, 36));
    p.setColor(QPalette::AlternateBase, QColor(45, 48, 54));
    p.setColor(QPalette::ToolTipBase, QColor(45, 48, 54));
    p.setColor(QPalette::ToolTipText, QColor(224, 228, 234));
    p.setColor(QPalette::Text, QColor(224, 228, 234));
    p.setColor(QPalette::Button, QColor(50, 53, 60));
    p.setColor(QPalette::ButtonText, QColor(224, 228, 234));
    p.setColor(QPalette::BrightText, QColor(255, 255, 255));
    p.setColor(QPalette::Highlight, QColor(64, 128, 200));
    p.setColor(QPalette::HighlightedText, QColor(255, 255, 255));
    p.setColor(QPalette::Disabled, QPalette::Text, QColor(130, 135, 142));
    p.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(130, 135, 142));
    p.setColor(QPalette::Disabled, QPalette::WindowText, QColor(130, 135, 142));
    app.setPalette(p);
}

bool parseSize(const QString& text, int& w, int& h)
{
    const QStringList parts = text.toLower().split(QLatin1Char('x'));
    if (parts.size() != 2) {
        return false;
    }
    bool okW = false;
    bool okH = false;
    w = parts[0].toInt(&okW);
    h = parts[1].toInt(&okH);
    return okW && okH && w >= 320 && h >= 240;
}

bool parsePair(const QString& text, muv::Vec2& out)
{
    const QStringList parts = text.split(QLatin1Char(','));
    if (parts.size() != 2) {
        return false;
    }
    bool okU = false;
    bool okV = false;
    const float u = parts[0].trimmed().toFloat(&okU);
    const float v = parts[1].trimmed().toFloat(&okV);
    if (!okU || !okV) {
        return false;
    }
    out = muv::Vec2{u, v};
    return true;
}

bool parseRect(const QString& text, muv::Rect2& out)
{
    const QStringList parts = text.split(QLatin1Char(','));
    if (parts.size() != 4) {
        return false;
    }
    float values[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 4; ++i) {
        bool ok = false;
        values[i] = parts[i].trimmed().toFloat(&ok);
        if (!ok) {
            return false;
        }
    }
    muv::Rect2 r;
    r.expand(muv::Vec2{values[0], values[1]});
    r.expand(muv::Vec2{values[2], values[3]});
    out = r;
    return true;
}

std::size_t countMask(const std::vector<std::uint8_t>& mask)
{
    std::size_t n = 0;
    for (const std::uint8_t v : mask) {
        if (v) {
            ++n;
        }
    }
    return n;
}

const char* selModeKey(muv::SelMode mode)
{
    switch (mode) {
    case muv::SelMode::Vertex:
        return "vertex";
    case muv::SelMode::Edge:
        return "edge";
    case muv::SelMode::Face:
        return "face";
    case muv::SelMode::Island:
        return "island";
    }
    return "vertex";
}

} // namespace

int main(int argc, char** argv)
{
    // 需要 OpenGL 3.3 Core，强制使用桌面 OpenGL 而不是 ANGLE。
    QCoreApplication::setAttribute(Qt::AA_UseDesktopOpenGL);

    QApplication app(argc, argv);
    QCoreApplication::setApplicationName(QStringLiteral("MaxUVDockViewer"));
    QCoreApplication::setApplicationVersion(QStringLiteral("0.1.0"));
    QCoreApplication::setOrganizationName(QStringLiteral("MaxUVDock"));
    applyDarkPalette(app);

    QCommandLineParser parser;
    parser.setApplicationDescription(QString::fromUtf8("MaxUVDock 独立预览宿主（不依赖 3ds Max 的验收环境）"));
    parser.addHelpOption();
    parser.addVersionOption();

    QCommandLineOption demoOpt(QStringLiteral("demo"),
                               QString::fromUtf8("内置演示模型: grid | cube | welded | stretchbox | closed | sphere | dense | smartsphere | smarttube"),
                               QStringLiteral("name"), QStringLiteral("cube"));
    QCommandLineOption screenshotOpt(QStringLiteral("screenshot"),
                                     QString::fromUtf8("渲染完成后保存窗口截图到 <path> 并退出"),
                                     QStringLiteral("path"));
    QCommandLineOption sizeOpt(QStringLiteral("size"),
                               QString::fromUtf8("窗口尺寸 WxH"),
                               QStringLiteral("size"), QStringLiteral("1180x780"));
    QCommandLineOption noGridOpt(QStringLiteral("no-grid"), QString::fromUtf8("隐藏背景网格"));
    QCommandLineOption noCheckerOpt(QStringLiteral("no-checker"), QString::fromUtf8("隐藏 0-1 主象限棋盘格背景"));
    QCommandLineOption checkerCellsOpt(QStringLiteral("checker-cells"),
                                       QString::fromUtf8("棋盘格平铺密度（每 0-1 象限格数，默认 8）"),
                                       QStringLiteral("n"));
    QCommandLineOption checkerStyleOpt(
        QStringLiteral("checker-style"),
        QString::fromUtf8("棋盘格样式：numbered_color | classic_bw | uv_grid_alpha | color_cross | fine_bw_num（或 0..4）"),
        QStringLiteral("style"));
    QCommandLineOption checkerStrengthOpt(QStringLiteral("checker-strength"),
                                          QString::fromUtf8("棋盘格对比强度 0..1（默认 1）"),
                                          QStringLiteral("value"));
    QCommandLineOption checkerTilingOpt(QStringLiteral("checker-tiling"),
                                        QString::fromUtf8("棋盘格 Tiling U/V 倍率，格式 u,v（0.1..64，默认 1,1）"),
                                        QStringLiteral("u,v"));
    QCommandLineOption checkerLeftClickOpt(QStringLiteral("checker-left-click"),
                                           QString::fromUtf8("模拟棋盘格按钮左键：未开启时开启，已开启时循环切换到下一套样式"));
    QCommandLineOption checkerRightClickOpt(QStringLiteral("checker-right-click"),
                                            QString::fromUtf8("模拟棋盘格按钮右键：关闭棋盘格"));
    QCommandLineOption checkerOnMeshOpt(QStringLiteral("checker-on-mesh"),
                                        QString::fromUtf8("棋盘格映射到 3D 模型表面开关（0 / 1，独立宿主下仅记录状态）"),
                                        QStringLiteral("flag"));
    QCommandLineOption prefsOpt(QStringLiteral("prefs"),
                                QString::fromUtf8("偏好文件路径：先载入再应用其它命令行参数，并自动保存后续变更"),
                                QStringLiteral("path"));
    QCommandLineOption savePrefsOpt(QStringLiteral("save-prefs"),
                                    QString::fromUtf8("处理完命令行参数后立即写入偏好文件"));
    QCommandLineOption printPrefsPathOpt(QStringLiteral("print-prefs-path"),
                                         QString::fromUtf8("输出默认偏好文件路径后退出"));
    QCommandLineOption dimBackgroundOpt(QStringLiteral("dim-background"),
                                        QString::fromUtf8("暗化背景贴图 / 棋盘格"));
    QCommandLineOption wireSnapshotOpt(QStringLiteral("wire-snapshot"),
                                       QString::fromUtf8("导出透明背景 UV 线框快照 PNG（仿 Maya UV Snapshot）"),
                                       QStringLiteral("path"));
    QCommandLineOption wireSizeOpt(QStringLiteral("wire-size"),
                                   QString::fromUtf8("线框快照分辨率（16..8192，默认 2048）"), QStringLiteral("n"));
    QCommandLineOption wireTileOpt(QStringLiteral("wire-tile"),
                                   QString::fromUtf8("线框快照 UDIM 象限 u,v（默认 0,0）"), QStringLiteral("u,v"));
    QCommandLineOption wireWidthOpt(QStringLiteral("wire-width"),
                                    QString::fromUtf8("线框宽度 0.5..5.0（默认 1.2）"), QStringLiteral("value"));
    QCommandLineOption bgImageOpt(QStringLiteral("bg-image"),
                                  QString::fromUtf8("加载背景贴图（0-1 象限内平铺显示）"), QStringLiteral("path"));
    QCommandLineOption bgRepeatOpt(QStringLiteral("bg-repeat"),
                                   QString::fromUtf8("加载背景贴图并在所有 UDIM 象限重复显示"), QStringLiteral("path"));
    QCommandLineOption bgUdimOpt(QStringLiteral("bg-udim"),
                                 QString::fromUtf8("按 <名称>.<1001..>.<扩展名> 约定逐象限加载 UDIM 背景贴图"),
                                 QStringLiteral("path"));
    QCommandLineOption multiTileBgOpt(QStringLiteral("multi-tile-bg"),
                                      QString::fromUtf8("开启有 UV 象限背景贴图（Show Multi-Tile）"));
    QCommandLineOption viewOpt(QStringLiteral("view"),
                               QString::fromUtf8("验收用视图：中心 u,v 与缩放（像素 / UV 单位），格式 u,v,ppu"),
                               QStringLiteral("u,v,ppu"));
    QCommandLineOption snapshotOpt(QStringLiteral("snapshot"),
                                   QString::fromUtf8("导出视口快照 PNG（含网格 / 线框 / 覆盖层）"), QStringLiteral("path"));
    QCommandLineOption noFacesOpt(QStringLiteral("no-faces"), QString::fromUtf8("隐藏面填充"));
    QCommandLineOption noWireOpt(QStringLiteral("no-wire"), QString::fromUtf8("隐藏线框"));
    QCommandLineOption bordersOpt(QStringLiteral("borders"), QString::fromUtf8("加粗高亮 UV 壳边界线"));
    QCommandLineOption isolateOpt(QStringLiteral("isolate"), QString::fromUtf8("仅显示选中的 UV 孤岛"));
    QCommandLineOption shadeOpt(QStringLiteral("shade"),
                                QString::fromUtf8("面填充着色: flat | texture | heat-area | heat-angle"),
                                QStringLiteral("mode"), QStringLiteral("flat"));
    QCommandLineOption partialDragOpt(
        QStringLiteral("partial-drag"),
        QString::fromUtf8("演示拖拽局部更新：定时仅对部分 UV 顶点调用 updateUvVertices（glBufferSubData）"));

    // ---- Phase 4 交互 / 选择脚本参数 ----
    QCommandLineOption selModeOpt(QStringLiteral("sel-mode"),
                                  QString::fromUtf8("选择模式: vertex | edge | face | island"),
                                  QStringLiteral("mode"), QStringLiteral("vertex"));
    QCommandLineOption pickOpt(QStringLiteral("pick"),
                               QString::fromUtf8("在 UV 坐标 u,v 处单击选择（替换选区）"), QStringLiteral("uv"));
    QCommandLineOption pickAddOpt(QStringLiteral("pick-add"),
                                  QString::fromUtf8("在 UV 坐标 u,v 处 Shift+单击（累加）"), QStringLiteral("uv"));
    QCommandLineOption pickToggleOpt(QStringLiteral("pick-toggle"),
                                     QString::fromUtf8("在 UV 坐标 u,v 处 Ctrl+单击（切换）"), QStringLiteral("uv"));
    QCommandLineOption loopOpt(QStringLiteral("pick-loop"),
                               QString::fromUtf8("边模式：在 UV 坐标 u,v 处取最近边并 Loop 选择"), QStringLiteral("uv"));
    QCommandLineOption ringOpt(QStringLiteral("pick-ring"),
                               QString::fromUtf8("边模式：在 UV 坐标 u,v 处取最近边并 Ring 选择"), QStringLiteral("uv"));
    QCommandLineOption islandOpt(QStringLiteral("pick-island"),
                                 QString::fromUtf8("双击：选择包含 UV 坐标 u,v 处分量的整座 UV 孤岛"), QStringLiteral("uv"));
    QCommandLineOption boxOpt(QStringLiteral("box"),
                              QString::fromUtf8("框选矩形 u0,v0,u1,v1（替换选区）"), QStringLiteral("rect"));
    QCommandLineOption boxAddOpt(QStringLiteral("box-add"),
                                 QString::fromUtf8("框选矩形 u0,v0,u1,v1（累加）"), QStringLiteral("rect"));
    QCommandLineOption mouseClickOpt(QStringLiteral("mouse-click"),
                                     QString::fromUtf8("模拟左键单击（真实鼠标事件）：u,v"), QStringLiteral("uv"));
    QCommandLineOption mouseDragOpt(QStringLiteral("mouse-drag"),
                                    QString::fromUtf8("模拟左键拖拽拉框（真实鼠标事件）：u0,v0,u1,v1"),
                                    QStringLiteral("rect"));
    QCommandLineOption hotboxPressOpt(QStringLiteral("hotbox-press"),
                                      QString::fromUtf8("热盒：在 UV 视口局部像素坐标 X,Y 按下右键（截图 / 验收用）"),
                                      QStringLiteral("x,y"));
    QCommandLineOption hotboxMoveOpt(QStringLiteral("hotbox-move"),
                                     QString::fromUtf8("热盒：相对热盒中心移动偏移 DX,DY（模拟按住右键滑动）"),
                                     QStringLiteral("dx,dy"));
    QCommandLineOption hotboxReleaseOpt(QStringLiteral("hotbox-release"),
                                        QString::fromUtf8("热盒：松开右键并触发高亮项"));
    QCommandLineOption hotboxModsOpt(QStringLiteral("hotbox-mods"),
                                     QString::fromUtf8("热盒修饰键：shift | ctrl | alt（默认无）"),
                                     QStringLiteral("mod"), QStringLiteral("none"));
    QCommandLineOption hotboxSchemeOpt(QStringLiteral("hotbox-scheme"),
                                       QString::fromUtf8("热盒方案：original | maya"),
                                       QStringLiteral("scheme"), QString());
    QCommandLineOption noHotboxOpt(QStringLiteral("no-hotbox"), QString::fromUtf8("关闭右键热盒"));
    QCommandLineOption mouseModsOpt(QStringLiteral("mouse-mods"),
                                    QString::fromUtf8("--mouse-click / --mouse-drag 的修饰键：none | shift | ctrl"),
                                    QStringLiteral("mods"), QStringLiteral("none"));
    QCommandLineOption postBoxOpt(QStringLiteral("post-box"),
                                  QString::fromUtf8("Phase 5 算法动作之后再执行框选：u0,v0,u1,v1（校验拾取索引已重建）"),
                                  QStringLiteral("rect"));
    QCommandLineOption dumpUvsOpt(QStringLiteral("dump-uvs"), QString::fromUtf8("输出当前全部 UV 顶点坐标（校验用）"));
    QCommandLineOption selectAllOpt(QStringLiteral("select-all"), QString::fromUtf8("全选当前模式的 UV 分量"));
    QCommandLineOption invertOpt(QStringLiteral("invert"), QString::fromUtf8("反选当前模式的 UV 分量"));
    QCommandLineOption clearOpt(QStringLiteral("clear"), QString::fromUtf8("清空 UV 选区"));
    QCommandLineOption moveOpt(QStringLiteral("move"),
                               QString::fromUtf8("平移当前选区：du,dv（遵守吸附设置；走局部更新 + 编辑提交回调）"),
                               QStringLiteral("delta"));
    QCommandLineOption gizmoDragOpt(QStringLiteral("gizmo-drag"),
                                    QString::fromUtf8("经由操纵器中心手柄拖拽选区：du,dv（命中测试 → 拖拽 → 提交）"),
                                    QStringLiteral("delta"));
    QCommandLineOption gizmoAxisOpt(QStringLiteral("gizmo-axis"),
                                    QString::fromUtf8("--gizmo-drag 约束轴：u | v（在枢轴沿该轴 28px 处按下）"),
                                    QStringLiteral("axis"), QStringLiteral("free"));
    QCommandLineOption transformModeOpt(QStringLiteral("transform-mode"),
                                        QString::fromUtf8("变换操纵器模式：move | scale | rotate"),
                                        QStringLiteral("mode"), QStringLiteral("move"));
    QCommandLineOption rotateOpt(QStringLiteral("rotate"),
                                 QString::fromUtf8("绕选区枢轴旋转当前选区（度，逆时针为正）"),
                                 QStringLiteral("deg"));
    QCommandLineOption scaleOpt(QStringLiteral("scale"),
                                QString::fromUtf8("以选区枢轴缩放当前选区（倍率，默认等比）"),
                                QStringLiteral("factor"));
    QCommandLineOption scaleAxisOpt(QStringLiteral("scale-axis"),
                                    QString::fromUtf8("--scale 的缩放轴：uniform | u | v"),
                                    QStringLiteral("axis"), QStringLiteral("uniform"));
    QCommandLineOption snapOpt(QStringLiteral("snap"), QString::fromUtf8("开启拖拽吸附（默认关闭，需显式开启）"));
    QCommandLineOption noSnapOpt(QStringLiteral("no-snap"), QString::fromUtf8("关闭吸附（默认即关闭；保留以兼容旧脚本）"));
    QCommandLineOption snapStepOpt(QStringLiteral("snap-step"),
                                   QString::fromUtf8("吸附步长（默认 0.05）"),
                                   QStringLiteral("step"), QStringLiteral("0.05"));
    QCommandLineOption scriptOnlyOpt(QStringLiteral("script-only"),
                                     QString::fromUtf8("执行完交互脚本并输出结果后立即退出（不开窗口事件循环，便于自动化验收）"));
    QCommandLineOption toolOpt(QStringLiteral("tool"),
                               QString::fromUtf8("触发 UV 工具箱 / 菜单动作（可重复），如 auto_seams / unfold / pack / flip_u / proj_box"),
                               QStringLiteral("action"));
    QCommandLineOption pressKeysOpt(QStringLiteral("press-keys"),
                                    QString::fromUtf8("向面板发送键盘事件（Q/W/E/R/1/2/3/4，可重复或逗号分隔），验证快捷键"),
                                    QStringLiteral("keys"));
    QCommandLineOption softSelOpt(QStringLiteral("soft"),
                                  QString::fromUtf8("开启软选择并指定衰减半径（UV 单位）"),
                                  QStringLiteral("radius"), QStringLiteral("0.15"));

    // ---- Phase 5 算法工具脚本参数 ----
    QCommandLineOption seamSharpOpt(QStringLiteral("seam-sharp"),
                                    QString::fromUtf8("锐边标 seam：二面角阈值（度，默认 45）"),
                                    QStringLiteral("deg"), QStringLiteral("45"));
    QCommandLineOption seamBreaksOpt(QStringLiteral("seam-uvbreaks"), QString::fromUtf8("按现有 UV 断裂标 seam"));
    QCommandLineOption seamToggleOpt(QStringLiteral("seam-toggle"), QString::fromUtf8("切换当前选中 UV 边对应 3D 边的 seam"));
    QCommandLineOption seamClearOpt(QStringLiteral("seam-clear"), QString::fromUtf8("清除全部 seam 标记"));
    QCommandLineOption splitOpt(QStringLiteral("split"), QString::fromUtf8("切割：沿 seam（边模式选中边优先）Split UV 顶点"));
    QCommandLineOption weldOpt(QStringLiteral("weld"),
                               QString::fromUtf8("焊接选中 UV 顶点（无选区焊全部）；参数为容差，0 = 精确重合"),
                               QStringLiteral("tol"), QStringLiteral("0"));
    QCommandLineOption stitchOpt(QStringLiteral("stitch"),
                                 QString::fromUtf8("移动并缝合：源 UV 边索引,目标 UV 边索引"), QStringLiteral("edges"));
    QCommandLineOption unwrapOpt(QStringLiteral("unwrap"),
                                 QString::fromUtf8("一键展平: lscm | arap | slim"), QStringLiteral("method"),
                                 QStringLiteral("lscm"));
    QCommandLineOption unwrapItersOpt(QStringLiteral("unwrap-iters"),
                                      QString::fromUtf8("展平迭代次数（ARAP / SLIM）"), QStringLiteral("n"),
                                      QStringLiteral("30"));
    QCommandLineOption noPackOpt(QStringLiteral("no-pack"), QString::fromUtf8("展平后不自动打包"));
    QCommandLineOption relaxOpt(QStringLiteral("relax"),
                                QString::fromUtf8("松弛: arap | slim"), QStringLiteral("method"));
    QCommandLineOption relaxItersOpt(QStringLiteral("relax-iters"),
                                     QString::fromUtf8("松弛迭代次数"), QStringLiteral("n"), QStringLiteral("20"));
    QCommandLineOption packOpt(QStringLiteral("pack"), QString::fromUtf8("xatlas 自动打包现有 UV 孤岛"));
    QCommandLineOption packResOpt(QStringLiteral("pack-res"),
                                  QString::fromUtf8("打包参考分辨率（默认 1024）"), QStringLiteral("n"),
                                  QStringLiteral("1024"));
    QCommandLineOption packPadOpt(QStringLiteral("pack-pad"),
                                  QString::fromUtf8("打包边距 texel（默认 2）"), QStringLiteral("n"),
                                  QStringLiteral("2"));
    QCommandLineOption noRotateOpt(QStringLiteral("no-rotate"), QString::fromUtf8("打包禁止旋转 chart"));
    QCommandLineOption compactPackOpt(QStringLiteral("compact-pack"),
                                      QString::fromUtf8("关闭规整成组，使用单岛自由紧凑 + 空腔嵌填排布"));
    QCommandLineOption texSizeOpt(QStringLiteral("tex-size"),
                                  QString::fromUtf8("纹素密度参考贴图尺寸（默认 1024）"), QStringLiteral("n"),
                                  QStringLiteral("1024"));
    QCommandLineOption densityOpt(QStringLiteral("density"), QString::fromUtf8("吸取纹素密度（选中面 / 全局）"));
    QCommandLineOption densityTargetOpt(QStringLiteral("density-target"),
                                        QString::fromUtf8("统一纹素密度到指定值（px / 3D 单位）"),
                                        QStringLiteral("value"));
    QCommandLineOption expandToolkitOpt(QStringLiteral("expand-toolkit"),
                                        QString::fromUtf8("截图前展开右侧 UV 工具箱全部分组"));
    QCommandLineOption toolkitScrollOpt(QStringLiteral("toolkit-scroll"),
                                        QString::fromUtf8("右侧 UV 工具箱垂直滚动比例 0.0..1.0"),
                                        QStringLiteral("ratio"), QStringLiteral("0"));

    parser.addOption(demoOpt);
    parser.addOption(screenshotOpt);
    parser.addOption(sizeOpt);
    parser.addOption(noGridOpt);
    parser.addOption(noCheckerOpt);
    parser.addOption(checkerCellsOpt);
    parser.addOption(checkerStyleOpt);
    parser.addOption(checkerStrengthOpt);
    parser.addOption(checkerTilingOpt);
    parser.addOption(checkerLeftClickOpt);
    parser.addOption(checkerRightClickOpt);
    parser.addOption(checkerOnMeshOpt);
    parser.addOption(prefsOpt);
    parser.addOption(savePrefsOpt);
    parser.addOption(printPrefsPathOpt);
    parser.addOption(dimBackgroundOpt);
    parser.addOption(wireSnapshotOpt);
    parser.addOption(wireSizeOpt);
    parser.addOption(wireTileOpt);
    parser.addOption(wireWidthOpt);
    parser.addOption(bgImageOpt);
    parser.addOption(bgRepeatOpt);
    parser.addOption(bgUdimOpt);
    parser.addOption(viewOpt);
    parser.addOption(snapshotOpt);
    parser.addOption(noFacesOpt);
    parser.addOption(noWireOpt);
    parser.addOption(bordersOpt);
    parser.addOption(isolateOpt);
    parser.addOption(shadeOpt);
    parser.addOption(partialDragOpt);
    parser.addOption(selModeOpt);
    parser.addOption(pickOpt);
    parser.addOption(pickAddOpt);
    parser.addOption(pickToggleOpt);
    parser.addOption(loopOpt);
    parser.addOption(ringOpt);
    parser.addOption(islandOpt);
    parser.addOption(boxOpt);
    parser.addOption(boxAddOpt);
    parser.addOption(mouseClickOpt);
    parser.addOption(mouseDragOpt);
    parser.addOption(mouseModsOpt);
    parser.addOption(hotboxPressOpt);
    parser.addOption(hotboxMoveOpt);
    parser.addOption(hotboxReleaseOpt);
    parser.addOption(hotboxModsOpt);
    parser.addOption(hotboxSchemeOpt);
    parser.addOption(noHotboxOpt);
    parser.addOption(postBoxOpt);
    parser.addOption(dumpUvsOpt);
    parser.addOption(selectAllOpt);
    parser.addOption(invertOpt);
    parser.addOption(clearOpt);
    parser.addOption(moveOpt);
    parser.addOption(gizmoDragOpt);
    parser.addOption(gizmoAxisOpt);
    parser.addOption(transformModeOpt);
    parser.addOption(multiTileBgOpt);
    parser.addOption(rotateOpt);
    parser.addOption(scaleOpt);
    parser.addOption(scaleAxisOpt);
    parser.addOption(snapOpt);
    parser.addOption(noSnapOpt);
    parser.addOption(snapStepOpt);
    parser.addOption(scriptOnlyOpt);
    parser.addOption(toolOpt);
    parser.addOption(pressKeysOpt);
    parser.addOption(softSelOpt);
    parser.addOption(seamSharpOpt);
    parser.addOption(seamBreaksOpt);
    parser.addOption(seamToggleOpt);
    parser.addOption(seamClearOpt);
    parser.addOption(splitOpt);
    parser.addOption(weldOpt);
    parser.addOption(stitchOpt);
    parser.addOption(unwrapOpt);
    parser.addOption(unwrapItersOpt);
    parser.addOption(noPackOpt);
    parser.addOption(relaxOpt);
    parser.addOption(relaxItersOpt);
    parser.addOption(packOpt);
    parser.addOption(packResOpt);
    parser.addOption(packPadOpt);
    parser.addOption(noRotateOpt);
    parser.addOption(compactPackOpt);
    parser.addOption(texSizeOpt);
    parser.addOption(densityOpt);
    parser.addOption(densityTargetOpt);
    parser.addOption(expandToolkitOpt);
    parser.addOption(toolkitScrollOpt);
    parser.process(app);

    if (parser.isSet(printPrefsPathOpt)) {
        QTextStream out(stdout);
        out << "PREFS_DEFAULT_PATH " << uiprefs::defaultPath() << '\n';
        out.flush();
        return 0;
    }

    int winW = 1180;
    int winH = 780;
    if (!parseSize(parser.value(sizeOpt), winW, winH)) {
        qWarning().noquote() << "Invalid --size, fallback to 1180x780";
    }

    QMainWindow window;
    auto* panel = new UVEditorPanel(&window);
    window.setCentralWidget(panel);
    window.setWindowTitle(QString::fromUtf8("UV 编辑器 (3ds Max 专版) " MUV_APP_VERSION " 中文版"));
    window.resize(winW, winH);

    QObject::connect(panel, &UVEditorPanel::meshChanged, &window,
                     [&window](const QString& label, int faces) {
                         window.setWindowTitle(QString::fromUtf8("UV 编辑器 (3ds Max 专版) " MUV_APP_VERSION " 中文版 · %1（%2 面）")
                                                   .arg(label)
                                                   .arg(faces));
                     });

    window.show();

    // 偏好：先载入，再让下面的命令行参数覆盖（与 3ds Max 插件内“载入后由用户操作改写”一致）。
    if (parser.isSet(prefsOpt)) {
        const QString prefsPath = parser.value(prefsOpt);
        panel->setPrefsPath(prefsPath);
        QString prefsMsg;
        const bool prefsOk = panel->loadPrefs(&prefsMsg);
        QTextStream pOut(stdout);
        pOut << (prefsOk ? "PREFS_LOAD_OK " : "PREFS_LOAD_FAIL ") << prefsPath << '\n';
        pOut.flush();
    }

    const QString demoKey = parser.value(demoOpt);
    if (!panel->setDemoByKey(demoKey)) {
        qWarning().noquote() << "Unknown --demo value:" << demoKey << "(expected grid | cube | welded | closed | sphere | dense)";
    }
    if (parser.isSet(noGridOpt)) panel->setShowGrid(false);
    if (parser.isSet(noCheckerOpt)) panel->setShowChecker(false);
    if (parser.isSet(noHotboxOpt)) panel->setHotboxEnabled(false);
    if (parser.isSet(checkerCellsOpt)) {
        bool okCells = false;
        const int cells = parser.value(checkerCellsOpt).toInt(&okCells);
        if (okCells && cells >= 1 && cells <= 128) {
            panel->viewport()->setCheckerCells(cells);
        } else {
            qWarning().noquote() << "Invalid --checker-cells (expected 1..128), fallback to 8";
        }
    }
    if (parser.isSet(checkerStyleOpt)) {
        const QString rawStyle = parser.value(checkerStyleOpt).trimmed();
        bool found = false;
        CheckerStyle style = CheckerStyle::NumberedColor;
        bool okIndex = false;
        const int index = rawStyle.toInt(&okIndex);
        if (okIndex && index >= 0 && index < kCheckerStyleCount) {
            style = checkerStyleAt(index);
            found = true;
        } else {
            for (int i = 0; i < kCheckerStyleCount; ++i) {
                const CheckerStyle candidate = checkerStyleAt(i);
                if (rawStyle.compare(checkerStyleId(candidate), Qt::CaseInsensitive) == 0) {
                    style = candidate;
                    found = true;
                    break;
                }
            }
        }
        if (found) {
            panel->viewport()->setCheckerStyle(style);
            QTextStream sOut(stdout);
            sOut << "CHECKER_STYLE_OK index=" << checkerStyleIndex(style)
                 << " id=" << checkerStyleId(style) << '\n';
            sOut.flush();
        } else {
            qWarning().noquote() << "Invalid --checker-style (expected numbered_color/classic_bw/uv_grid_alpha/"
                                    "color_cross/fine_bw_num or 0..4)";
        }
    }
    if (parser.isSet(checkerStrengthOpt)) {
        bool okStrength = false;
        const float strength = parser.value(checkerStrengthOpt).toFloat(&okStrength);
        if (okStrength && strength >= 0.0f && strength <= 1.0f) {
            panel->viewport()->setCheckerStrength(strength);
        } else {
            qWarning().noquote() << "Invalid --checker-strength (expected 0..1), fallback to 1";
        }
    }
    if (parser.isSet(checkerTilingOpt)) {
        muv::Vec2 tiling;
        if (parsePair(parser.value(checkerTilingOpt), tiling) && tiling.u >= 0.1f && tiling.v >= 0.1f
            && tiling.u <= 64.0f && tiling.v <= 64.0f) {
            panel->setCheckerTiling(tiling.u, tiling.v);
            QTextStream tOut(stdout);
            tOut << "CHECKER_TILING_OK u=" << static_cast<double>(tiling.u)
                 << " v=" << static_cast<double>(tiling.v) << '\n';
            tOut.flush();
        } else {
            qWarning().noquote() << "Invalid --checker-tiling (expected u,v in 0.1..64), fallback to 1,1";
        }
    }
    if (parser.isSet(dimBackgroundOpt)) panel->setCheckerDim(true);
    if (parser.isSet(checkerOnMeshOpt)) {
        const QString raw = parser.value(checkerOnMeshOpt).trimmed();
        const bool on = raw == QStringLiteral("1") || raw.compare(QStringLiteral("true"), Qt::CaseInsensitive) == 0
                        || raw.compare(QStringLiteral("on"), Qt::CaseInsensitive) == 0;
        panel->setCheckerOnMesh(on);
    }
    if (parser.isSet(checkerLeftClickOpt) || parser.isSet(checkerRightClickOpt)) {
        const bool showBefore = panel->viewport()->showChecker();
        const CheckerStyle styleBefore = panel->viewport()->checkerStyle();
        if (parser.isSet(checkerLeftClickOpt)) {
            panel->checkerLeftClick();
        }
        if (parser.isSet(checkerRightClickOpt)) {
            panel->checkerRightClick();
        }
        const CheckerStyle styleAfter = panel->viewport()->checkerStyle();
        QTextStream cOut(stdout);
        cOut << "CHECKER_CLICK_OK show_before=" << (showBefore ? 1 : 0)
             << " style_before=" << checkerStyleId(styleBefore)
             << " show_after=" << (panel->viewport()->showChecker() ? 1 : 0)
             << " style_after=" << checkerStyleId(styleAfter)
             << " on_mesh=" << (panel->checkerOnMesh() ? 1 : 0) << '\n';
        cOut.flush();
    }
    if (parser.isSet(bgImageOpt)) {
        const QString bgPath = parser.value(bgImageOpt);
        const bool okBg = panel->viewport()->setBackgroundImage(bgPath);
        QTextStream bgOut(stdout);
        bgOut << (okBg ? "BG_IMAGE_OK " : "BG_IMAGE_FAIL ") << bgPath << '\n';
        bgOut.flush();
    }
    if (parser.isSet(bgRepeatOpt)) {
        const QString bgPath = parser.value(bgRepeatOpt);
        const bool okBg = panel->viewport()->setBackgroundRepeat(bgPath);
        QTextStream bgOut(stdout);
        bgOut << (okBg ? "BG_REPEAT_OK " : "BG_REPEAT_FAIL ") << bgPath << '\n';
        bgOut.flush();
    }
    if (parser.isSet(bgUdimOpt)) {
        const QString bgPath = parser.value(bgUdimOpt);
        int loaded = 0;
        const bool okBg = panel->viewport()->setBackgroundUdimFiles(bgPath, &loaded);
        QTextStream bgOut(stdout);
        bgOut << (okBg ? "BG_UDIM_OK " : "BG_UDIM_FAIL ") << bgPath
              << " tiles=" << loaded
              << " range=" << panel->viewport()->backgroundTilesU() << 'x'
              << panel->viewport()->backgroundTilesV() << '\n';
        bgOut.flush();
    }
    if (parser.isSet(noFacesOpt)) panel->setShowFaces(false);
    if (parser.isSet(noWireOpt)) panel->setShowWireframe(false);
    if (parser.isSet(bordersOpt)) panel->viewport()->setShowBorders(true);
    if (parser.isSet(isolateOpt)) panel->viewport()->setIsolateSelection(true);

    if (parser.isSet(shadeOpt)) {
        const QString mode = parser.value(shadeOpt).toLower();
        bool ok = true;
        int shadeIndex = 0;
        if (mode == QLatin1String("flat")) {
            shadeIndex = 0;
        } else if (mode == QLatin1String("texture")) {
            shadeIndex = 1;
        } else if (mode == QLatin1String("heat-area") || mode == QLatin1String("heatarea")) {
            shadeIndex = 2;
        } else if (mode == QLatin1String("heat-angle") || mode == QLatin1String("heatangle")) {
            shadeIndex = 3;
        } else {
            ok = false;
        }
        if (ok) {
            panel->setShadeModeIndex(shadeIndex);
        } else {
            qWarning().noquote() << "Unknown --shade value:" << mode
                                 << "(expected flat | texture | heat-area | heat-angle)";
        }
    }

    // ---- Phase 4：脚本化交互验收（与鼠标事件共用同一组公开交互入口）----
    UVViewport* vp = panel->viewport();
    QTextStream out(stdout);
    Qt::KeyboardModifiers lastHotboxMods = Qt::NoModifier;
    QPointF lastHotboxPos;
    int editCommits = 0;
    int lastEditChanged = 0;
    panel->setEditHandler([&editCommits, &lastEditChanged](const std::vector<muv::Vec2>& before,
                                                           const std::vector<muv::Vec2>& after) {
        ++editCommits;
        std::size_t changed = 0;
        const std::size_t n = std::min(before.size(), after.size());
        for (std::size_t i = 0; i < n; ++i) {
            if (before[i] != after[i]) {
                ++changed;
            }
        }
        lastEditChanged = static_cast<int>(changed);
    });

    int topoCommits = 0;
    int lastTopoUvDelta = 0;
    panel->setTopologyEditHandler([&topoCommits, &lastTopoUvDelta](const muv::UvTopologyEdit& edit) {
        ++topoCommits;
        lastTopoUvDelta = static_cast<int>(edit.uvDelta());
    });

    {
        bool snap = parser.isSet(snapOpt) && !parser.isSet(noSnapOpt);
        bool okStep = false;
        const float step = parser.value(snapStepOpt).toFloat(&okStep);
        if (okStep && step > 0.0f) {
            panel->setSnapStep(step);
        }
        panel->setSnapEnabled(snap);

        const QString selMode = parser.value(selModeOpt).toLower();
        int modeIndex = 0;
        bool modeOk = true;
        if (selMode == QLatin1String("vertex")) modeIndex = 0;
        else if (selMode == QLatin1String("edge")) modeIndex = 1;
        else if (selMode == QLatin1String("face")) modeIndex = 2;
        else if (selMode == QLatin1String("island")) modeIndex = 3;
        else modeOk = false;
        if (modeOk) {
            panel->setSelModeIndex(modeIndex);
        } else {
            qWarning().noquote() << "Unknown --sel-mode value:" << selMode << "(expected vertex | edge | face | island)";
        }

        if (parser.isSet(transformModeOpt)) {
            const QString tm = parser.value(transformModeOpt).toLower();
            if (tm == QLatin1String("scale")) {
                panel->setToolMode(3);
            } else if (tm == QLatin1String("rotate")) {
                panel->setToolMode(2);
            } else if (tm == QLatin1String("select")) {
                panel->setToolMode(0);
            } else if (tm == QLatin1String("unified") || tm == QLatin1String("box")) {
                panel->setToolMode(4);
            } else {
                panel->setToolMode(1);
            }
        }
        if (parser.isSet(multiTileBgOpt)) {
            panel->triggerToolkitAction(QStringLiteral("view_multi_tile"));
        }
        if (parser.isSet(softSelOpt)) {
            bool ok = false;
            const float r = parser.value(softSelOpt).toFloat(&ok);
            vp->setSoftSelection(true, ok && r > 0.0f ? r : 0.15f);
        }
        if (parser.isSet(clearOpt)) {
            vp->clearSelection();
        }

        auto warnBad = [](const char* opt) {
            qWarning().noquote() << "Invalid value for" << opt;
        };

        if (parser.isSet(boxOpt)) {
            muv::Rect2 r;
            if (parseRect(parser.value(boxOpt), r)) {
                vp->boxSelect(r, UVViewport::ModNone);
            } else {
                warnBad("--box");
            }
        }
        if (parser.isSet(boxAddOpt)) {
            muv::Rect2 r;
            if (parseRect(parser.value(boxAddOpt), r)) {
                vp->boxSelect(r, UVViewport::ModShift);
            } else {
                warnBad("--box-add");
            }
        }
        if (parser.isSet(toolOpt)) {
            const QStringList actions = parser.values(toolOpt);
            for (const QString& act : actions) {
                panel->triggerToolkitAction(act);
                const QByteArray actUtf8 = act.toUtf8();
                const QByteArray msgUtf8 = panel->lastToolMessage().toUtf8();
                fprintf(stdout, "TOOL_OK %s | %s\n", actUtf8.constData(), msgUtf8.constData());
                fflush(stdout);
            }
        }
        if (parser.isSet(pressKeysOpt)) {
            const QStringList keySpecs = parser.values(pressKeysOpt);
            for (const QString& spec : keySpecs) {
                for (const QString& raw : spec.split(QLatin1Char(','), QString::SkipEmptyParts)) {
                    const QString k = raw.trimmed().toUpper();
                    int qtKey = 0;
                    if (k == QLatin1String("Q")) qtKey = Qt::Key_Q;
                    else if (k == QLatin1String("W")) qtKey = Qt::Key_W;
                    else if (k == QLatin1String("E")) qtKey = Qt::Key_E;
                    else if (k == QLatin1String("R")) qtKey = Qt::Key_R;
                    else if (k == QLatin1String("1")) qtKey = Qt::Key_1;
                    else if (k == QLatin1String("2")) qtKey = Qt::Key_2;
                    else if (k == QLatin1String("3")) qtKey = Qt::Key_3;
                    else if (k == QLatin1String("4")) qtKey = Qt::Key_4;
                    if (qtKey == 0) {
                        warnBad("--press-keys");
                        continue;
                    }
                    QKeyEvent press(QEvent::KeyPress, qtKey, Qt::NoModifier);
                    QCoreApplication::sendEvent(panel, &press);
                    QCoreApplication::processEvents();
                    const QByteArray kUtf8 = raw.trimmed().toUtf8();
                    const QByteArray msgUtf8 = panel->lastToolMessage().toUtf8();
                    fprintf(stdout, "KEY_OK %s tool=%d sel=%d | %s\n", kUtf8.constData(), panel->toolMode(),
                            panel->selModeIndex(), msgUtf8.constData());
                    fflush(stdout);
                }
            }
        }
        if (parser.isSet(mouseClickOpt) || parser.isSet(mouseDragOpt)) {
            // 真实鼠标事件通道：验证“按下 → 拖动拉框 / 松开点选”的交互状态机。
            QCoreApplication::processEvents();
            const QString modKey = parser.value(mouseModsOpt).toLower();
            Qt::KeyboardModifiers qtMods = Qt::NoModifier;
            if (modKey == QLatin1String("shift")) {
                qtMods = Qt::ShiftModifier;
            } else if (modKey == QLatin1String("ctrl")) {
                qtMods = Qt::ControlModifier;
            }
            auto toPx = [vp](const muv::Vec2& w) {
                const muv::Vec2 s = vp->camera().worldToScreen(w, static_cast<float>(vp->width()),
                                                               static_cast<float>(vp->height()));
                return QPointF(s.u, s.v);
            };
            auto fire = [vp](QEvent::Type type, const QPointF& pos, Qt::MouseButton button,
                             Qt::MouseButtons buttons, Qt::KeyboardModifiers mods) {
                QMouseEvent ev(type, pos, button, buttons, mods);
                QCoreApplication::sendEvent(vp, &ev);
            };
            if (parser.isSet(mouseClickOpt)) {
                muv::Vec2 p;
                if (parsePair(parser.value(mouseClickOpt), p)) {
                    const QPointF px = toPx(p);
                    fire(QEvent::MouseButtonPress, px, Qt::LeftButton, Qt::LeftButton, qtMods);
                    fire(QEvent::MouseButtonRelease, px, Qt::LeftButton, Qt::NoButton, qtMods);
                } else {
                    warnBad("--mouse-click");
                }
            }
            if (parser.isSet(mouseDragOpt)) {
                muv::Rect2 r;
                if (parseRect(parser.value(mouseDragOpt), r)) {
                    const QPointF a = toPx(r.min);
                    const QPointF b = toPx(r.max);
                    fire(QEvent::MouseButtonPress, a, Qt::LeftButton, Qt::LeftButton, qtMods);
                    for (int i = 1; i <= 4; ++i) {
                        const float t = static_cast<float>(i) / 4.0f;
                        fire(QEvent::MouseMove, a + (b - a) * t, Qt::NoButton, Qt::LeftButton, qtMods);
                    }
                    fire(QEvent::MouseButtonRelease, b, Qt::LeftButton, Qt::NoButton, qtMods);
                    out << "MOUSE_DRAG_OK active=" << vp->selectionCount()
                        << " rubber=" << (vp->rubberBandActive() ? 1 : 0)
                        << " commits=" << editCommits << " movedUvs=" << lastEditChanged
                        << " dragging=" << (vp->draggingGizmo() ? 1 : 0) << '\n';
                } else {
                    warnBad("--mouse-drag");
                }
            }
        }
        if (parser.isSet(hotboxSchemeOpt)) {
            const QString s = parser.value(hotboxSchemeOpt).toLower();
            if (s == QLatin1String("maya")) {
                panel->setHotboxScheme(muv::HotboxScheme::Maya2020);
            } else if (s == QLatin1String("original")) {
                panel->setHotboxScheme(muv::HotboxScheme::Original);
            }
        }
        if (parser.isSet(hotboxPressOpt)) {
            // 右键热盒真实鼠标事件通道：按下右键打开热盒（方向 / 修饰键由 --hotbox-mods 决定）。
            QCoreApplication::processEvents();
            muv::Vec2 p;
            if (parsePair(parser.value(hotboxPressOpt), p)) {
                const QString modKey = parser.value(hotboxModsOpt).toLower();
                Qt::KeyboardModifiers mods = Qt::NoModifier;
                if (modKey == QLatin1String("shift")) {
                    mods = Qt::ShiftModifier;
                } else if (modKey == QLatin1String("ctrl")) {
                    mods = Qt::ControlModifier;
                } else if (modKey == QLatin1String("alt")) {
                    mods = Qt::AltModifier;
                }
                const QPointF pos(p.u, p.v);
                QMouseEvent press(QEvent::MouseButtonPress, pos, Qt::RightButton, Qt::RightButton, mods);
                QCoreApplication::sendEvent(vp, &press);
                QCoreApplication::processEvents();
                lastHotboxMods = mods;
                lastHotboxPos = pos;
                out << "HOTBOX_OPEN active=" << (vp->hotboxActive() ? 1 : 0)
                    << " items=" << vp->hotboxItemCount()
                    << " title=" << vp->hotboxTitle();
                if (vp->hotboxActive()) {
                    const QPointF c = vp->hotboxCenter();
                    out << " center=" << c.x() << ',' << c.y();
                }
                out << '\n';
                out.flush();
            } else {
                warnBad("--hotbox-press");
            }
        }
        if (parser.isSet(hotboxMoveOpt)) {
            muv::Vec2 d;
            if (parsePair(parser.value(hotboxMoveOpt), d)) {
                if (!vp->hotboxActive()) {
                    out << "HOTBOX_MOVE skipped=1 reason=not-active\n";
                } else {
                    const QPointF c = vp->hotboxCenter();
                    lastHotboxPos = QPointF(c.x() + d.u, c.y() + d.v);
                    QMouseEvent move(QEvent::MouseMove, lastHotboxPos, Qt::NoButton, Qt::RightButton, lastHotboxMods);
                    QCoreApplication::sendEvent(vp, &move);
                    QCoreApplication::processEvents();
                    out << "HOTBOX_MOVE hovered=" << vp->hotboxHoveredIndex()
                        << " action=" << vp->hotboxHoveredAction() << '\n';
                }
                out.flush();
            } else {
                warnBad("--hotbox-move");
            }
        }
        if (parser.isSet(hotboxReleaseOpt)) {
            if (!vp->hotboxActive()) {
                out << "HOTBOX_RELEASE active=0 action=\n";
            } else {
                const QString action = vp->hotboxHoveredAction();
                QMouseEvent rel(QEvent::MouseButtonRelease, lastHotboxPos, Qt::RightButton, Qt::NoButton, lastHotboxMods);
                QCoreApplication::sendEvent(vp, &rel);
                QCoreApplication::processEvents();
                out << "HOTBOX_RELEASE active=" << (vp->hotboxActive() ? 1 : 0)
                    << " action=" << action
                    << " selMode=" << panel->selModeIndex()
                    << " sel=" << vp->selectionCount()
                    << " toolMsg=" << panel->lastToolMessage() << '\n';
            }
            out.flush();
        }
        if (parser.isSet(pickOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(pickOpt), p)) {
                vp->selectAt(p, UVViewport::ModNone);
            } else {
                warnBad("--pick");
            }
        }
        if (parser.isSet(pickAddOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(pickAddOpt), p)) {
                vp->selectAt(p, UVViewport::ModShift);
            } else {
                warnBad("--pick-add");
            }
        }
        if (parser.isSet(pickToggleOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(pickToggleOpt), p)) {
                vp->selectAt(p, UVViewport::ModCtrl);
            } else {
                warnBad("--pick-toggle");
            }
        }
        if (parser.isSet(loopOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(loopOpt), p)) {
                if (!vp->loopOrRingAt(p, false, false)) {
                    qWarning().noquote() << "--pick-loop: no edge near given UV";
                }
            } else {
                warnBad("--pick-loop");
            }
        }
        if (parser.isSet(ringOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(ringOpt), p)) {
                if (!vp->loopOrRingAt(p, true, false)) {
                    qWarning().noquote() << "--pick-ring: no edge near given UV";
                }
            } else {
                warnBad("--pick-ring");
            }
        }
        if (parser.isSet(islandOpt)) {
            muv::Vec2 p;
            if (parsePair(parser.value(islandOpt), p)) {
                if (!vp->selectIslandAt(p, false)) {
                    qWarning().noquote() << "--pick-island: nothing near given UV";
                }
            } else {
                warnBad("--pick-island");
            }
        }
        if (parser.isSet(selectAllOpt)) {
            vp->selectAll();
        }
        if (parser.isSet(invertOpt)) {
            vp->invertSelection();
        }
        if (parser.isSet(moveOpt)) {
            muv::Vec2 d;
            if (parsePair(parser.value(moveOpt), d)) {
                const bool changed = vp->moveSelectionBy(d, snap);
                out << "MOVE_OK changed=" << (changed ? 1 : 0) << " commits=" << editCommits
                    << " movedUvs=" << lastEditChanged << '\n';
            } else {
                warnBad("--move");
            }
        }
        if (parser.isSet(rotateOpt)) {
            bool okDeg = false;
            const float deg = parser.value(rotateOpt).toFloat(&okDeg);
            if (okDeg) {
                const bool changed = vp->rotateSelectionBy(deg);
                out << "ROTATE_OK changed=" << (changed ? 1 : 0) << " commits=" << editCommits
                    << " movedUvs=" << lastEditChanged << '\n';
            } else {
                warnBad("--rotate");
            }
        }
        if (parser.isSet(scaleOpt)) {
            bool okF = false;
            const float factor = parser.value(scaleOpt).toFloat(&okF);
            if (okF && factor > 0.0f) {
                const QString axis = parser.value(scaleAxisOpt).toLower();
                const float fu = axis == QLatin1String("v") ? 1.0f : factor;
                const float fv = axis == QLatin1String("u") ? 1.0f : factor;
                const bool changed = vp->scaleSelectionBy(fu, fv);
                out << "SCALE_OK changed=" << (changed ? 1 : 0) << " commits=" << editCommits
                    << " movedUvs=" << lastEditChanged << '\n';
            } else {
                warnBad("--scale");
            }
        }
        if (parser.isSet(gizmoDragOpt)) {
            muv::Vec2 d;
            if (parsePair(parser.value(gizmoDragOpt), d)) {
                const muv::Vec2 pivot = vp->selectionPivot();
                const QString axis = parser.value(gizmoAxisOpt).toLower();
                const UVViewport::TransformMode tm = vp->transformMode();
                muv::Vec2 start = pivot;
                const float ppu = std::max(vp->camera().pixelsPerUnit(), 1e-6f);
                UVViewport::GizmoHandle expect = UVViewport::GizmoHandle::Center;
                if (tm == UVViewport::TransformMode::Scale) {
                    expect = UVViewport::GizmoHandle::ScaleUniform;
                    if (axis == QLatin1String("u")) {
                        start.u += 28.0f / ppu;
                        expect = UVViewport::GizmoHandle::ScaleU;
                    } else if (axis == QLatin1String("v")) {
                        start.v += 28.0f / ppu;
                        expect = UVViewport::GizmoHandle::ScaleV;
                    }
                } else if (tm == UVViewport::TransformMode::Rotate) {
                    start.u += 44.0f / ppu;
                    expect = UVViewport::GizmoHandle::Rotate;
                } else if (axis == QLatin1String("u")) {
                    start.u += 28.0f / ppu;
                    expect = UVViewport::GizmoHandle::AxisU;
                } else if (axis == QLatin1String("v")) {
                    start.v += 28.0f / ppu;
                    expect = UVViewport::GizmoHandle::AxisV;
                }
                const bool began = vp->beginGizmoDrag(start, UVViewport::ModNone);
                const bool handleOk = began && vp->activeGizmoHandle() == expect;
                bool changed = false;
                if (began) {
                    vp->dragGizmoTo(start + d, snap);
                    changed = vp->endGizmoDrag(start + d, snap);
                }
                out << (began ? "GIZMO_DRAG_OK" : "GIZMO_DRAG_MISS") << " handle=" << (handleOk ? "1" : "0")
                    << " changed=" << (changed ? 1 : 0) << " commits=" << editCommits
                    << " movedUvs=" << lastEditChanged << '\n';
            } else {
                warnBad("--gizmo-drag");
            }
        }

        // ---- Phase 5：Seam / Split / Weld / Stitch / 展平松弛 / 打包 / 纹素密度 ----
        const auto readInt = [&parser](const QCommandLineOption& opt, int fallback) {
            bool ok = false;
            const int v = parser.value(opt).toInt(&ok);
            return ok ? v : fallback;
        };
        float texSize = 1024.0f;
        {
            bool ok = false;
            const float v = parser.value(texSizeOpt).toFloat(&ok);
            if (ok && v > 0.0f) {
                texSize = v;
            }
        }
        muv::PackOptions packOptions;
        packOptions.resolution = static_cast<std::uint32_t>(std::max(16, readInt(packResOpt, 1024)));
        packOptions.padding = static_cast<std::uint32_t>(std::max(0, readInt(packPadOpt, 2)));
        packOptions.rotateCharts = !parser.isSet(noRotateOpt);
        packOptions.regularLayout = !parser.isSet(compactPackOpt);
        if (parser.isSet(compactPackOpt) && panel->toolkit()) {
            panel->toolkit()->setLayoutRegular(false);
        }
        const auto uvCountNow = [&panel]() -> std::size_t {
            const std::shared_ptr<const muv::Mesh> m = panel->currentMesh();
            return m ? m->uvs.size() : 0;
        };
        const auto parseMethod = [](const QString& s, muv::UnwrapMethod& outMethod, bool allowLscm) -> bool {
            if (s == QLatin1String("lscm")) {
                if (!allowLscm) {
                    return false;
                }
                outMethod = muv::UnwrapMethod::LSCM;
                return true;
            }
            if (s == QLatin1String("arap")) {
                outMethod = muv::UnwrapMethod::ARAP;
                return true;
            }
            if (s == QLatin1String("slim")) {
                outMethod = muv::UnwrapMethod::SLIM;
                return true;
            }
            return false;
        };

        if (parser.isSet(seamSharpOpt)) {
            bool okDeg = false;
            float deg = parser.value(seamSharpOpt).toFloat(&okDeg);
            if (!okDeg) {
                deg = 45.0f;
            }
            const std::size_t added = vp->markSharpSeams(deg);
            out << "SEAM_SHARP_OK added=" << added << " total=" << vp->seamCount() << '\n';
        }
        if (parser.isSet(seamBreaksOpt)) {
            const std::size_t added = vp->markSeamUvBreaks();
            out << "SEAM_UVBREAKS_OK added=" << added << " total=" << vp->seamCount() << '\n';
        }
        if (parser.isSet(seamToggleOpt)) {
            const std::size_t toggled = vp->toggleSeamAtSelectedEdges();
            out << "SEAM_TOGGLE_OK toggled=" << toggled << " total=" << vp->seamCount() << '\n';
        }
        if (parser.isSet(seamClearOpt)) {
            vp->clearSeams();
            out << "SEAM_CLEAR_OK total=" << vp->seamCount() << '\n';
        }
        if (parser.isSet(splitOpt)) {
            const muv::SplitResult r = vp->splitUvAlongSelectionOrSeams();
            out << "SPLIT_OK ok=" << (r.ok ? 1 : 0) << " edges=" << r.splitEdges
                << " newUv=" << r.newUvVertices << " affectedFaces=" << r.affectedFaces
                << " uvs=" << uvCountNow() << " islands=" << vp->topology().islandCount()
                << " seams=" << vp->seamCount() << " topoCommits=" << topoCommits
                << " uvDelta=" << lastTopoUvDelta << '\n';
        }
        if (parser.isSet(weldOpt)) {
            bool okTol = false;
            float tol = parser.value(weldOpt).toFloat(&okTol);
            if (!okTol) {
                tol = 0.0f;
            }
            const muv::WeldResult r = vp->weldSelectedUvs(tol);
            out << "WELD_OK ok=" << (r.ok ? 1 : 0) << " welded=" << r.weldedVertices
                << " removed=" << r.removedVertices << " affectedFaces=" << r.affectedFaces
                << " uvs=" << uvCountNow() << " islands=" << vp->topology().islandCount()
                << " seams=" << vp->seamCount() << " topoCommits=" << topoCommits
                << " uvDelta=" << lastTopoUvDelta << '\n';
        }
        if (parser.isSet(stitchOpt)) {
            const QStringList parts = parser.value(stitchOpt).split(',');
            bool okSrc = false;
            bool okTgt = false;
            std::uint32_t src = 0;
            std::uint32_t tgt = 0;
            if (parts.size() == 2) {
                src = parts[0].trimmed().toUInt(&okSrc);
                tgt = parts[1].trimmed().toUInt(&okTgt);
            }
            if (okSrc && okTgt) {
                const muv::StitchResult r = vp->stitchEdges(src, tgt);
                out << "STITCH_OK ok=" << (r.ok ? 1 : 0) << " rigidMoved=" << (r.rigidMoved ? 1 : 0)
                    << " angle=" << static_cast<double>(r.angleRadians) << " movedUvs=" << r.movedUvs
                    << " welded=" << r.weldedVertices << " uvs=" << uvCountNow()
                    << " islands=" << vp->topology().islandCount() << " seams=" << vp->seamCount()
                    << " topoCommits=" << topoCommits << " uvDelta=" << lastTopoUvDelta << '\n';
            } else {
                warnBad("--stitch");
            }
        }
        if (parser.isSet(unwrapOpt)) {
            muv::UnwrapMethod method = muv::UnwrapMethod::LSCM;
            if (!parseMethod(parser.value(unwrapOpt).toLower(), method, true)) {
                warnBad("--unwrap");
            } else {
                int iters = readInt(unwrapItersOpt, 30);
                if (iters <= 0) {
                    iters = 30;
                }
                const muv::UnwrapResult r =
                    vp->flattenSelected(method, iters, true, !parser.isSet(noPackOpt), packOptions);
                out << "UNWRAP_OK ok=" << (r.ok ? 1 : 0) << " charts=" << r.charts
                    << " skipped=" << r.skippedCharts << " faces=" << r.processedFaces
                    << " flipped=" << r.flippedTriangles << " mean=" << r.meanStretch
                    << " max=" << r.maxStretch << " uvs=" << uvCountNow()
                    << " islands=" << vp->topology().islandCount() << " seams=" << vp->seamCount()
                    << " topoCommits=" << topoCommits << " error=" << QString::fromStdString(r.error) << '\n';
            }
        }
        if (parser.isSet(relaxOpt)) {
            muv::UnwrapMethod method = muv::UnwrapMethod::ARAP;
            if (!parseMethod(parser.value(relaxOpt).toLower(), method, false)) {
                warnBad("--relax");
            } else {
                int iters = readInt(relaxItersOpt, 20);
                if (iters <= 0) {
                    iters = 20;
                }
                const muv::UnwrapResult r = vp->relaxSelected(method, iters);
                out << "RELAX_OK ok=" << (r.ok ? 1 : 0) << " charts=" << r.charts
                    << " faces=" << r.processedFaces << " flipped=" << r.flippedTriangles
                    << " mean=" << r.meanStretch << " max=" << r.maxStretch
                    << " uvs=" << uvCountNow() << " commits=" << editCommits
                    << " error=" << QString::fromStdString(r.error) << '\n';
            }
        }
        if (parser.isSet(packOpt)) {
            const muv::PackResult r = vp->packIslands(packOptions);
            out << "PACK_OK ok=" << (r.ok ? 1 : 0) << " charts=" << r.charts << " atlases=" << r.atlases
                << " triangles=" << r.triangles << " moved=" << r.movedUvs
                << " utilization=" << static_cast<double>(r.utilization)
                << " texelsPerUnit=" << static_cast<double>(r.texelsPerUnit) << " width=" << r.width
                << " height=" << r.height << " commits=" << editCommits
                << " error=" << QString::fromStdString(r.error) << '\n';
        }
        if (parser.isSet(densityOpt)) {
            const muv::TexelDensityStats s = vp->selectedDensity(texSize);
            out << "DENSITY_OK value=" << s.density << " uvArea=" << s.uvArea
                << " surfaceArea=" << s.surfaceArea << " faces=" << s.faces << " islands=" << s.islands
                << '\n';
        }
        if (parser.isSet(densityTargetOpt)) {
            bool okT = false;
            const double target = parser.value(densityTargetOpt).toDouble(&okT);
            if (okT && target > 0.0) {
                const muv::DensityScaleResult r = vp->unifySelectedDensity(target, texSize);
                out << "DENSITY_UNIFY_OK ok=" << (r.ok ? 1 : 0) << " target=" << r.targetDensity
                    << " islands=" << r.scaledIslands << " uvs=" << r.scaledUvs
                    << " minFactor=" << r.minFactor << " maxFactor=" << r.maxFactor
                    << " densityAfter=" << vp->selectedDensity(texSize).density
                    << " commits=" << editCommits << '\n';
            } else {
                warnBad("--density-target");
            }
        }

        if (parser.isSet(dumpUvsOpt)) {
            const auto& allUvs = vp->editableMesh()->uvs;
            for (std::size_t i = 0; i < allUvs.size(); ++i) {
                out << "UV " << i << ' ' << static_cast<double>(allUvs[i].u) << ' '
                    << static_cast<double>(allUvs[i].v) << '\n';
            }
        }
        if (parser.isSet(postBoxOpt)) {
            QCoreApplication::processEvents();
            muv::Rect2 r;
            if (parseRect(parser.value(postBoxOpt), r)) {
                const int picked = vp->boxSelect(r, UVViewport::ModNone);
                out << "POST_BOX_OK picked=" << picked << " mode=" << selModeKey(vp->selMode()) << '\n';
            } else {
                warnBad("--post-box");
            }
        }
        if (parser.isSet(snapshotOpt)) {
            QCoreApplication::processEvents();
            const QString snapPath = parser.value(snapshotOpt);
            const bool okSnap = vp->saveSnapshot(snapPath);
            out << (okSnap ? "SNAPSHOT_OK " : "SNAPSHOT_FAIL ") << snapPath << '\n';
            out.flush();
        }
        if (parser.isSet(wireSnapshotOpt)) {
            const QString wirePath = parser.value(wireSnapshotOpt);
            int wireSize = 2048;
            if (parser.isSet(wireSizeOpt)) {
                bool okSize = false;
                const int n = parser.value(wireSizeOpt).toInt(&okSize);
                if (okSize && n >= 16 && n <= 8192) {
                    wireSize = n;
                } else {
                    warnBad("--wire-size");
                }
            }
            int tileU = 0;
            int tileV = 0;
            if (parser.isSet(wireTileOpt)) {
                muv::Vec2 tile;
                if (parsePair(parser.value(wireTileOpt), tile)) {
                    tileU = static_cast<int>(std::lround(tile.u));
                    tileV = static_cast<int>(std::lround(tile.v));
                } else {
                    warnBad("--wire-tile");
                }
            }
            double lineWidth = 1.2;
            if (parser.isSet(wireWidthOpt)) {
                bool okW = false;
                const double w = parser.value(wireWidthOpt).toDouble(&okW);
                if (okW && w >= 0.1 && w <= 10.0) {
                    lineWidth = w;
                } else {
                    warnBad("--wire-width");
                }
            }
            const bool okWire = panel->exportWireSnapshot(wirePath, wireSize, tileU, tileV, lineWidth);
            out << (okWire ? "WIRE_SNAPSHOT_OK " : "WIRE_SNAPSHOT_FAIL ") << wirePath
                << " size=" << wireSize << " tile=" << tileU << "," << tileV << " width=" << lineWidth << '\n';
            out.flush();
        }

        const muv::Selection& sel = vp->selection();
        const bool phase5Ran =
            parser.isSet(seamSharpOpt) || parser.isSet(seamBreaksOpt) || parser.isSet(seamToggleOpt) ||
            parser.isSet(seamClearOpt) || parser.isSet(splitOpt) || parser.isSet(weldOpt) ||
            parser.isSet(stitchOpt) || parser.isSet(unwrapOpt) || parser.isSet(relaxOpt) ||
            parser.isSet(packOpt) || parser.isSet(densityOpt) || parser.isSet(densityTargetOpt);
        if (phase5Ran) {
            vp->frameAll();
        }
        out << "SELECTION mode=" << selModeKey(vp->selMode())
            << " verts=" << countMask(sel.verts) << " edges=" << countMask(sel.edges)
            << " faces=" << countMask(sel.faces) << " active=" << vp->selectionCount()
            << " uvverts=" << muv::selectedUvVertices(*vp->editableMesh(), vp->topology(), sel).size()
            << " pivot=" << static_cast<double>(vp->selectionPivot().u) << ","
            << static_cast<double>(vp->selectionPivot().v) << " commits=" << editCommits << '\n';
        out << "PHASE5 uvs=" << uvCountNow() << " islands=" << vp->topology().islandCount()
            << " seams=" << vp->seamCount() << " topoCommits=" << topoCommits
            << " lastUvDelta=" << lastTopoUvDelta << '\n';
        out.flush();
    }

    if (parser.isSet(scriptOnlyOpt)) {
        return 0;
    }

    if (parser.isSet(partialDragOpt)) {
        auto mesh = panel->viewport()->editableMesh();
        if (mesh && !mesh->uvs.empty()) {
            const std::vector<muv::Vec2> base = mesh->uvs;
            std::vector<std::uint32_t> moving;
            for (std::size_t i = 0; i < base.size(); ++i) {
                if (i % 3 == 0) {
                    moving.push_back(static_cast<std::uint32_t>(i));
                }
            }
            auto phase = std::make_shared<int>(0);
            auto* timer = new QTimer(&app);
            QObject::connect(timer, &QTimer::timeout, &app, [panel, mesh, base, moving, phase]() {
                // 演示 Phase 3 局部更新通道：只改部分 UV 顶点并调用 updateUvVertices（glBufferSubData 局部上传）。
                if (!mesh || mesh->uvs.size() != base.size()) {
                    return;
                }
                const float t = static_cast<float>(*phase) * 0.16f;
                for (const std::uint32_t idx : moving) {
                    mesh->uvs[idx].u = base[idx].u + 0.035f * std::sin(t + static_cast<float>(idx) * 0.7f);
                    mesh->uvs[idx].v = base[idx].v + 0.035f * std::cos(t * 0.8f + static_cast<float>(idx) * 0.45f);
                }
                panel->viewport()->updateUvVertices(moving);
                ++(*phase);
            });
            timer->start(33);
            out << "PARTIAL_DRAG_OK moving=" << moving.size() << '\n';
            out.flush();
        }
    }

    if (parser.isSet(viewOpt)) {
        const QStringList parts = parser.value(viewOpt).split(QLatin1Char(','), QString::SkipEmptyParts);
        bool okView = false;
        if (parts.size() == 3) {
            bool okU = false, okV = false, okS = false;
            const float cu = parts[0].toFloat(&okU);
            const float cv = parts[1].toFloat(&okV);
            const float ppu = parts[2].toFloat(&okS);
            if (okU && okV && okS && ppu > 0.0f) {
                okView = true;
                // 首次绘制会做自动适配，这里延后到首帧之后再覆盖视图。
                QTimer::singleShot(150, &app, [panel, cu, cv, ppu]() {
                    panel->viewport()->setViewForTest(cu, cv, ppu);
                });
            }
        }
        if (!okView) {
            qWarning().noquote() << "Invalid --view (expected u,v,ppu)";
        }
    }

    if (parser.isSet(expandToolkitOpt) && panel->toolkit()) {
        panel->toolkit()->setAllSectionsExpanded(true);
        QCoreApplication::processEvents();
    }
    if (parser.isSet(toolkitScrollOpt) && panel->toolkit()) {
        bool okRatio = false;
        const double ratio = parser.value(toolkitScrollOpt).toDouble(&okRatio);
        if (okRatio) {
            panel->toolkit()->scrollToRatio(ratio);
            QCoreApplication::processEvents();
        }
    }

    if (parser.isSet(screenshotOpt)) {
        const QString shotPath = parser.value(screenshotOpt);
        QTimer::singleShot(1000, &app, [&window, panel, shotPath]() {
            QTextStream out(stdout);
            const QPixmap windowShot = window.grab();
            const bool okWindow = windowShot.save(shotPath);

            // 单独保存视口帧缓冲：即使窗口合成截图不包含 OpenGL 内容，也能直接检验渲染结果。
            QString canvasPath = shotPath;
            if (canvasPath.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive)) {
                canvasPath.chop(4);
            }
            canvasPath += QStringLiteral("_canvas.png");
            const QImage canvas = panel->viewport()->grabFramebuffer();
            const bool okCanvas = canvas.save(canvasPath);

            out << (okWindow ? "SCREENSHOT_OK " : "SCREENSHOT_FAIL ") << shotPath << ' '
                << windowShot.width() << 'x' << windowShot.height() << '\n';
            out << (okCanvas ? "CANVAS_OK " : "CANVAS_FAIL ") << canvasPath << ' '
                << canvas.width() << 'x' << canvas.height() << '\n';
            out.flush();
            QCoreApplication::exit((okWindow && okCanvas) ? 0 : 2);
        });
    }

    if (parser.isSet(savePrefsOpt)) {
        QString saveMsg;
        const bool saved = panel->savePrefs(&saveMsg);
        QTextStream sOut2(stdout);
        sOut2 << (saved ? "PREFS_SAVE_OK " : "PREFS_SAVE_FAIL ") << panel->prefsPath() << '\n';
        sOut2.flush();
    }

    return app.exec();
}
