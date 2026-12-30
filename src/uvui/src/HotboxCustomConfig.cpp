#include "HotboxCustomConfig.h"
#include "UiPrefs.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <cmath>

namespace muvui {

namespace {

constexpr int kCustomHotboxVersion = 1;

QString groupKey(muv::HotboxGroup g)
{
    switch (g) {
        case muv::HotboxGroup::Default: return QStringLiteral("default");
        case muv::HotboxGroup::Ctrl:    return QStringLiteral("ctrl");
        case muv::HotboxGroup::Shift:   return QStringLiteral("shift");
        case muv::HotboxGroup::Alt:     return QStringLiteral("alt");
    }
    return QStringLiteral("default");
}

float snapAngleToStandard(double angleDeg)
{
    const auto& stdAngles = hotboxStandardAngles();
    float best = stdAngles[0];
    double bestDiff = 1e9;
    for (float a : stdAngles) {
        double d = std::fmod(angleDeg - static_cast<double>(a) + 180.0, 360.0);
        if (d < 0.0) {
            d += 360.0;
        }
        const double diff = std::fabs(d - 180.0);
        if (diff < bestDiff) {
            bestDiff = diff;
            best = a;
        }
    }
    return best;
}

} // namespace

const std::array<float, 8>& hotboxStandardAngles()
{
    static const std::array<float, 8> kAngles = {
        -90.0f, -45.0f, 0.0f, 45.0f, 90.0f, 135.0f, 180.0f, -135.0f
    };
    return kAngles;
}

QString hotboxDirectionName(float angleDeg)
{
    const float snapped = snapAngleToStandard(static_cast<double>(angleDeg));
    if (snapped == -90.0f) return QString::fromUtf8("上");
    if (snapped == -45.0f) return QString::fromUtf8("右上");
    if (snapped == 0.0f)   return QString::fromUtf8("右");
    if (snapped == 45.0f)  return QString::fromUtf8("右下");
    if (snapped == 90.0f)  return QString::fromUtf8("下");
    if (snapped == 135.0f) return QString::fromUtf8("左下");
    if (snapped == 180.0f) return QString::fromUtf8("左");
    return QString::fromUtf8("左上");
}

QString defaultCustomHotboxPath()
{
    const QFileInfo prefsInfo(uiprefs::defaultPath());
    return QDir(prefsInfo.absolutePath()).absoluteFilePath(QStringLiteral("hotbox_custom.json"));
}

CustomHotboxConfig defaultOriginalHotboxConfig()
{
    CustomHotboxConfig cfg;
    const auto& groups = muv::allHotboxGroups();
    for (std::size_t g = 0; g < groups.size() && g < cfg.groups.size(); ++g) {
        const muv::HotboxGroupSpec& src = groups[g];
        CustomHotboxGroup& dst = cfg.groups[g];
        dst.group = src.group;
        dst.title = QString::fromUtf8(src.titleUtf8);
        for (std::size_t i = 0; i < src.items.size() && i < dst.items.size(); ++i) {
            const muv::HotboxItemSpec& si = src.items[i];
            CustomHotboxItem& di = dst.items[i];
            di.angleDeg = si.angleDeg;
            di.label = QString::fromUtf8(si.labelUtf8);
            di.actionId = si.actionId ? QString::fromLatin1(si.actionId) : QString();
            di.subItems.clear();
            if (si.hasSubmenu()) {
                di.subItems.reserve(si.subItemCount);
                for (std::size_t j = 0; j < si.subItemCount; ++j) {
                    const muv::RadialLeafSpec& sl = si.subItems[j];
                    CustomHotboxLeaf dl;
                    dl.angleDeg = sl.angleDeg;
                    dl.label = QString::fromUtf8(sl.labelUtf8);
                    dl.actionId = sl.actionId ? QString::fromLatin1(sl.actionId) : QString();
                    di.subItems.push_back(std::move(dl));
                }
            }
        }
    }
    return cfg;
}

CustomHotboxConfig loadCustomHotboxConfig(const QString& path, bool* loaded)
{
    CustomHotboxConfig cfg = defaultOriginalHotboxConfig();
    if (loaded) {
        *loaded = false;
    }
    if (path.isEmpty()) {
        return cfg;
    }
    QFile file(path);
    if (!file.exists() || !file.open(QIODevice::ReadOnly)) {
        return cfg;
    }
    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &err);
    file.close();
    if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        return cfg;
    }
    const QJsonObject root = doc.object();
    const QJsonObject groupsObj = root.value(QStringLiteral("groups")).toObject();
    if (groupsObj.isEmpty()) {
        return cfg;
    }

    for (std::size_t g = 0; g < cfg.groups.size(); ++g) {
        CustomHotboxGroup& grp = cfg.groups[g];
        const QJsonValue gv = groupsObj.value(groupKey(grp.group));
        if (!gv.isObject()) {
            continue;
        }
        const QJsonObject gObj = gv.toObject();
        const QString title = gObj.value(QStringLiteral("title")).toString().trimmed();
        if (!title.isEmpty()) {
            grp.title = title;
        }
        const QJsonArray itemsArr = gObj.value(QStringLiteral("items")).toArray();
        if (itemsArr.size() != 8) {
            continue;
        }
        for (int i = 0; i < 8; ++i) {
            const QJsonObject io = itemsArr.at(i).toObject();
            CustomHotboxItem& dst = grp.items[static_cast<std::size_t>(i)];
            const QString act = io.value(QStringLiteral("action")).toString().trimmed();
            const QString lbl = io.value(QStringLiteral("label")).toString().trimmed();
            if (!act.isEmpty()) {
                dst.actionId = act;
            }
            if (!lbl.isEmpty()) {
                dst.label = lbl;
            }
            if (io.contains(QStringLiteral("sub_items")) && io.value(QStringLiteral("sub_items")).isArray()) {
                dst.subItems.clear();
                const QJsonArray subArr = io.value(QStringLiteral("sub_items")).toArray();
                for (const QJsonValue& sv : subArr) {
                    if (!sv.isObject()) {
                        continue;
                    }
                    const QJsonObject so = sv.toObject();
                    const QString subAct = so.value(QStringLiteral("action")).toString().trimmed();
                    const QString subLbl = so.value(QStringLiteral("label")).toString().trimmed();
                    if (subAct.isEmpty() || subLbl.isEmpty()) {
                        continue;
                    }
                    CustomHotboxLeaf leaf;
                    leaf.angleDeg = snapAngleToStandard(so.value(QStringLiteral("angle")).toDouble(0.0));
                    leaf.label = subLbl;
                    leaf.actionId = subAct;
                    dst.subItems.push_back(std::move(leaf));
                }
            }
        }
    }

    if (loaded) {
        *loaded = true;
    }
    return cfg;
}

bool saveCustomHotboxConfig(const QString& path, const CustomHotboxConfig& cfg, QString* error)
{
    if (path.isEmpty()) {
        if (error) {
            *error = QString::fromUtf8("未指定自定义热盒配置文件路径");
        }
        return false;
    }
    const QFileInfo info(path);
    QDir dir(info.absolutePath());
    if (!dir.exists() && !QDir().mkpath(dir.absolutePath())) {
        if (error) {
            *error = QString::fromUtf8("无法创建配置目录：%1").arg(dir.absolutePath());
        }
        return false;
    }

    QJsonObject groupsObj;
    for (const CustomHotboxGroup& grp : cfg.groups) {
        QJsonObject gObj;
        gObj.insert(QStringLiteral("title"), grp.title);
        QJsonArray itemsArr;
        for (const CustomHotboxItem& item : grp.items) {
            QJsonObject io;
            io.insert(QStringLiteral("angle"), static_cast<double>(item.angleDeg));
            io.insert(QStringLiteral("label"), item.label);
            io.insert(QStringLiteral("action"), item.actionId);
            QJsonArray subArr;
            for (const CustomHotboxLeaf& leaf : item.subItems) {
                QJsonObject so;
                so.insert(QStringLiteral("angle"), static_cast<double>(leaf.angleDeg));
                so.insert(QStringLiteral("label"), leaf.label);
                so.insert(QStringLiteral("action"), leaf.actionId);
                subArr.append(so);
            }
            io.insert(QStringLiteral("sub_items"), subArr);
            itemsArr.append(io);
        }
        gObj.insert(QStringLiteral("items"), itemsArr);
        groupsObj.insert(groupKey(grp.group), gObj);
    }

    QJsonObject root;
    root.insert(QStringLiteral("version"), kCustomHotboxVersion);
    root.insert(QStringLiteral("groups"), groupsObj);

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (error) {
            *error = QString::fromUtf8("无法写入自定义热盒文件：%1").arg(path);
        }
        return false;
    }
    file.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
    file.close();
    return true;
}

bool resetCustomHotboxConfig(const QString& path, QString* error)
{
    if (path.isEmpty()) {
        return true;
    }
    QFile file(path);
    if (!file.exists()) {
        return true;
    }
    if (!file.remove()) {
        if (error) {
            *error = QString::fromUtf8("无法删除自定义热盒文件：%1").arg(path);
        }
        return false;
    }
    return true;
}

const std::vector<HotboxActionOption>& hotboxActionCatalog()
{
    static const std::vector<HotboxActionOption> kCatalog = {
        // 对齐与分布
        {QStringLiteral("align_max_v"),        QString::fromUtf8("上对齐"),             QString::fromUtf8("对齐")},
        {QStringLiteral("align_min_v"),        QString::fromUtf8("下对齐"),             QString::fromUtf8("对齐")},
        {QStringLiteral("align_min_u"),        QString::fromUtf8("左对齐"),             QString::fromUtf8("对齐")},
        {QStringLiteral("align_max_u"),        QString::fromUtf8("右对齐"),             QString::fromUtf8("对齐")},
        {QStringLiteral("align_center_u"),     QString::fromUtf8("水平中间对齐"),       QString::fromUtf8("对齐")},
        {QStringLiteral("align_center_v"),     QString::fromUtf8("垂直中间对齐"),       QString::fromUtf8("对齐")},
        {QStringLiteral("linear_align"),       QString::fromUtf8("拉直线"),             QString::fromUtf8("对齐")},
        {QStringLiteral("distribute_u"),       QString::fromUtf8("水平分布"),           QString::fromUtf8("对齐")},
        {QStringLiteral("distribute_v"),       QString::fromUtf8("垂直分布"),           QString::fromUtf8("对齐")},
        {QStringLiteral("align_shells_to_shell"), QString::fromUtf8("壳对齐壳"),        QString::fromUtf8("对齐")},
        {QStringLiteral("snap_shells_adjacent"),  QString::fromUtf8("壳紧贴排"),        QString::fromUtf8("对齐")},
        {QStringLiteral("match_uvs"),          QString::fromUtf8("匹配 UV"),            QString::fromUtf8("对齐")},
        {QStringLiteral("snap_grid"),          QString::fromUtf8("吸附网格"),           QString::fromUtf8("对齐")},
        {QStringLiteral("snap_pixel"),         QString::fromUtf8("吸附像素"),           QString::fromUtf8("对齐")},
        // 展开、拉直与摆正
        {QStringLiteral("unfold"),             QString::fromUtf8("自动展开 (Unfold)"),  QString::fromUtf8("展开")},
        {QStringLiteral("optimize"),           QString::fromUtf8("优化松弛 (Relax)"),   QString::fromUtf8("展开")},
        {QStringLiteral("straighten_uvs"),     QString::fromUtf8("拉直 UV 边"),         QString::fromUtf8("展开")},
        {QStringLiteral("straighten_shell"),   QString::fromUtf8("拉直 UV 壳"),         QString::fromUtf8("展开")},
        {QStringLiteral("straighten_border"),  QString::fromUtf8("拉直边界"),           QString::fromUtf8("展开")},
        {QStringLiteral("orient_to_edge"),     QString::fromUtf8("按边摆正 UV 壳"),     QString::fromUtf8("摆正")},
        {QStringLiteral("orient_auto"),        QString::fromUtf8("一键摆正 (面/壳/线)"), QString::fromUtf8("摆正")},
        {QStringLiteral("orient_u"),           QString::fromUtf8("摆正水平 U"),         QString::fromUtf8("摆正")},
        {QStringLiteral("orient_v"),           QString::fromUtf8("摆正垂直 V"),         QString::fromUtf8("摆正")},
        {QStringLiteral("map_border"),         QString::fromUtf8("映射边界"),           QString::fromUtf8("展开")},
        {QStringLiteral("symmetrize_uvs"),     QString::fromUtf8("对称 UV"),            QString::fromUtf8("展开")},
        {QStringLiteral("unitize"),            QString::fromUtf8("单面归一化"),         QString::fromUtf8("展开")},
        // 变换与打包
        {QStringLiteral("flip_u"),             QString::fromUtf8("水平翻转 (Flip U)"),  QString::fromUtf8("变换")},
        {QStringLiteral("flip_v"),             QString::fromUtf8("垂直翻转 (Flip V)"),  QString::fromUtf8("变换")},
        {QStringLiteral("rot90"),              QString::fromUtf8("顺时针 +90°"),        QString::fromUtf8("变换")},
        {QStringLiteral("rot90_ccw"),          QString::fromUtf8("逆时针 -90°"),        QString::fromUtf8("变换")},
        {QStringLiteral("pack"),               QString::fromUtf8("自动打包 (Layout)"),  QString::fromUtf8("打包")},
        {QStringLiteral("normalize"),          QString::fromUtf8("归一化"),             QString::fromUtf8("打包")},
        {QStringLiteral("stack_shells"),       QString::fromUtf8("堆叠 UV 壳"),         QString::fromUtf8("打包")},
        {QStringLiteral("stack_similar_shells"), QString::fromUtf8("堆叠相似壳"),       QString::fromUtf8("打包")},
        // 切缝与缝合
        {QStringLiteral("cut"),                QString::fromUtf8("切开 (Cut)"),         QString::fromUtf8("缝合")},
        {QStringLiteral("sew"),                QString::fromUtf8("原地缝合 (Sew)"),     QString::fromUtf8("缝合")},
        {QStringLiteral("move_sew"),           QString::fromUtf8("移动并缝合"),         QString::fromUtf8("缝合")},
        {QStringLiteral("multi_stitch"),       QString::fromUtf8("批量缝合"),           QString::fromUtf8("缝合")},
        {QStringLiteral("stitch_together"),    QString::fromUtf8("焊接合并"),           QString::fromUtf8("缝合")},
        {QStringLiteral("auto_seams"),         QString::fromUtf8("一键智能切缝"),       QString::fromUtf8("缝合")},
        // 层级与选择
        {QStringLiteral("mode_vertex"),        QString::fromUtf8("顶点 [1]"),           QString::fromUtf8("层级")},
        {QStringLiteral("mode_edge"),          QString::fromUtf8("边 [2]"),             QString::fromUtf8("层级")},
        {QStringLiteral("mode_face"),          QString::fromUtf8("多边形 [3]"),         QString::fromUtf8("层级")},
        {QStringLiteral("mode_island"),        QString::fromUtf8("UV 壳 [4]"),          QString::fromUtf8("层级")},
        {QStringLiteral("grow"),               QString::fromUtf8("扩大选择 (Grow)"),    QString::fromUtf8("选择")},
        {QStringLiteral("shrink"),             QString::fromUtf8("缩小选择 (Shrink)"),  QString::fromUtf8("选择")},
        {QStringLiteral("select_boundary"),    QString::fromUtf8("选中边界边"),         QString::fromUtf8("选择")},
        {QStringLiteral("select_edge_loop"),   QString::fromUtf8("选中循环边"),         QString::fromUtf8("选择")},
        {QStringLiteral("select_flipped"),     QString::fromUtf8("选中翻转面"),         QString::fromUtf8("选择")},
        {QStringLiteral("select_overlap"),     QString::fromUtf8("选中重叠面"),         QString::fromUtf8("选择")},
        // 视图与固定
        {QStringLiteral("frame"),              QString::fromUtf8("聚焦选中 [Z]"),       QString::fromUtf8("视图")},
        {QStringLiteral("view_checker"),       QString::fromUtf8("切换棋盘格"),         QString::fromUtf8("视图")},
        {QStringLiteral("pin_uvs"),            QString::fromUtf8("钉住 UV"),            QString::fromUtf8("固定")},
        {QStringLiteral("unpin_uvs"),          QString::fromUtf8("取消钉住"),           QString::fromUtf8("固定")},
        {QStringLiteral("constrain_edge_h"),   QString::fromUtf8("水平约束 H"),         QString::fromUtf8("约束")},
        {QStringLiteral("constrain_edge_v"),   QString::fromUtf8("垂直约束 V"),         QString::fromUtf8("约束")},
    };
    return kCatalog;
}

} // namespace muvui
