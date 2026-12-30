#include "UiPrefs.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QStandardPaths>

#include <algorithm>
#include <cmath>

namespace uiprefs {

namespace {

constexpr int kPrefsVersion = 1;

double clampDouble(double value, double lo, double hi, double fallback)
{
    if (!std::isfinite(value)) {
        return fallback;
    }
    return std::min(hi, std::max(lo, value));
}

bool readBool(const QJsonObject& obj, const char* key, bool fallback)
{
    const QJsonValue value = obj.value(QLatin1String(key));
    return value.isBool() ? value.toBool() : fallback;
}

double readDouble(const QJsonObject& obj, const char* key, double fallback)
{
    const QJsonValue value = obj.value(QLatin1String(key));
    return value.isDouble() ? value.toDouble() : fallback;
}

int readInt(const QJsonObject& obj, const char* key, int fallback)
{
    const QJsonValue value = obj.value(QLatin1String(key));
    return value.isDouble() ? value.toInt(fallback) : fallback;
}

/// 校验 #RRGGBB 颜色字符串（不区分大小写），非法时回退默认。
QString normalizeHexColor(const QString& value, const QString& fallback)
{
    if (value.size() != 7 || value.at(0) != QLatin1Char('#')) {
        return fallback;
    }
    for (int i = 1; i < 7; ++i) {
        const QChar ch = value.at(i);
        const bool hex = (ch >= QLatin1Char('0') && ch <= QLatin1Char('9'))
                         || (ch >= QLatin1Char('a') && ch <= QLatin1Char('f'))
                         || (ch >= QLatin1Char('A') && ch <= QLatin1Char('F'));
        if (!hex) {
            return fallback;
        }
    }
    return value.toUpper();
}

/// 读取字符串字段（缺失或类型不符时回退默认）。
QString readString(const QJsonObject& obj, const char* key, const QString& fallback)
{
    const QJsonValue value = obj.value(QLatin1String(key));
    return value.isString() ? value.toString() : fallback;
}

} // namespace

QString defaultPath()
{
    // 固定使用 %APPDATA%/MaxUVDock/prefs.json：不依赖 QCoreApplication 的组织名 / 应用名
    // （3ds Max 内 Qt 集成会设置自己的 applicationName，AppDataLocation 会随之漂移）。
    QString base = qEnvironmentVariable("APPDATA");
    if (base.isEmpty()) {
        base = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
    }
    if (base.isEmpty()) {
        base = QDir::tempPath();
    }
    return QDir(base + QStringLiteral("/MaxUVDock")).absoluteFilePath(QStringLiteral("prefs.json"));
}

UiPrefs load(const QString& path, bool* ok)
{
    UiPrefs prefs;
    if (ok) {
        *ok = false;
    }
    if (path.isEmpty()) {
        return prefs;
    }
    QFile file(path);
    if (!file.exists() || !file.open(QIODevice::ReadOnly)) {
        return prefs;
    }
    QJsonParseError error{};
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &error);
    file.close();
    if (error.error != QJsonParseError::NoError || !doc.isObject()) {
        return prefs;
    }
    const QJsonObject obj = doc.object();

    prefs.showChecker = readBool(obj, "show_checker", prefs.showChecker);
    prefs.checkerStyleId = readString(obj, "checker_style", prefs.checkerStyleId);
    prefs.checkerCells = std::min(128, std::max(1, readInt(obj, "checker_cells", prefs.checkerCells)));
    prefs.checkerStrength = clampDouble(readDouble(obj, "checker_strength", prefs.checkerStrength), 0.0, 1.0, 1.0);
    prefs.checkerTilingU = clampDouble(readDouble(obj, "checker_tiling_u", prefs.checkerTilingU), 0.1, 64.0, 1.0);
    prefs.checkerTilingV = clampDouble(readDouble(obj, "checker_tiling_v", prefs.checkerTilingV), 0.1, 64.0, 1.0);
    prefs.checkerDim = readBool(obj, "dim_image", prefs.checkerDim);
    prefs.checkerOnMesh = readBool(obj, "checker_on_mesh", prefs.checkerOnMesh);
    prefs.showGrid = readBool(obj, "show_grid", prefs.showGrid);
    prefs.gridSubdivisions = std::min(1024, std::max(16, readInt(obj, "grid_subdivisions", prefs.gridSubdivisions)));
    const int rawSnapTargets = readInt(obj, "snap_targets", static_cast<int>(prefs.snapTargets));
    prefs.snapTargets = static_cast<unsigned int>(rawSnapTargets > 0 ? (rawSnapTargets & 0x1F) : 1);
    prefs.showUdim = readBool(obj, "show_udim", prefs.showUdim);
    prefs.showTransformBox = readBool(obj, "show_transform_box", prefs.showTransformBox);
    prefs.showGizmo = readBool(obj, "show_gizmo", prefs.showGizmo);
    prefs.gizmoScale = clampDouble(readDouble(obj, "gizmo_scale", prefs.gizmoScale), 0.5, 2.5, 1.0);
    prefs.showFaces = readBool(obj, "show_faces", prefs.showFaces);
    prefs.showWireframe = readBool(obj, "show_wireframe", prefs.showWireframe);
    prefs.showBorders = readBool(obj, "show_uv_borders", prefs.showBorders);
    prefs.isolateSelection = readBool(obj, "isolate_selection", prefs.isolateSelection);
    prefs.highlight3dFaceFill = readBool(obj, "highlight_3d_face_fill", prefs.highlight3dFaceFill);
    prefs.show3dSeams = readBool(obj, "show_3d_uv_seams", prefs.show3dSeams);
    prefs.hotboxEnabled = readBool(obj, "maya_hotkeys_enabled", prefs.hotboxEnabled);
    {
        const QJsonValue schemeVal = obj.value(QStringLiteral("hotbox_scheme"));
        if (schemeVal.isString()) {
            const QString s = schemeVal.toString().trimmed().toLower();
            prefs.hotboxScheme = (s == QStringLiteral("maya2020") || s == QStringLiteral("maya") || s == QStringLiteral("1")) ? 1 : 0;
        } else if (schemeVal.isDouble()) {
            prefs.hotboxScheme = schemeVal.toInt(0) == 1 ? 1 : 0;
        }
    }
    prefs.layoutRegular = readBool(obj, "layout_regular", prefs.layoutRegular);
    prefs.layoutPadding = std::min(128, std::max(0, readInt(obj, "layout_padding", prefs.layoutPadding)));
    prefs.layoutMargin = std::min(128, std::max(0, readInt(obj, "layout_margin", prefs.layoutMargin)));
    {
        const QJsonValue relaxVal = obj.value(QStringLiteral("relax_strength"));
        if (relaxVal.isString()) {
            const QString s = relaxVal.toString().trimmed().toLower();
            if (s == QStringLiteral("light") || s == QStringLiteral("0")) {
                prefs.relaxStrength = 0;
            } else if (s == QStringLiteral("medium") || s == QStringLiteral("1")) {
                prefs.relaxStrength = 1;
            } else {
                prefs.relaxStrength = 2;
            }
        } else if (relaxVal.isDouble()) {
            prefs.relaxStrength = std::min(2, std::max(0, relaxVal.toInt(2)));
        }
    }
    prefs.confirmConvertEditable = readBool(obj, "confirm_convert_editable", prefs.confirmConvertEditable);
    prefs.seamColor = normalizeHexColor(readString(obj, "seam_color", prefs.seamColor), prefs.seamColor);
    prefs.faceFillStrength = clampDouble(readDouble(obj, "face_fill_strength", prefs.faceFillStrength), 0.0, 1.0, 1.0);
    prefs.backgroundImage = readString(obj, "background_image", prefs.backgroundImage);
    prefs.backgroundMode = readString(obj, "background_mode", prefs.backgroundMode);
    if (prefs.backgroundMode != QStringLiteral("single") && prefs.backgroundMode != QStringLiteral("repeat")
        && prefs.backgroundMode != QStringLiteral("udim")) {
        prefs.backgroundMode = QStringLiteral("single");
    }

    const int loadedSizeVer = readInt(obj, "window_size_version", 0);
    const int loadedW = readInt(obj, "window_width", 0);
    const int loadedH = readInt(obj, "window_height", 0);
    if (loadedSizeVer >= muvui::kWindowSizeVersion
        && loadedW >= muvui::kMinWindowWidth && loadedH >= muvui::kMinWindowHeight) {
        prefs.windowSizeVersion = loadedSizeVer;
        prefs.windowWidth = loadedW;
        prefs.windowHeight = loadedH;
        prefs.windowSizeMigrated = false;
    } else {
        prefs.windowSizeVersion = muvui::kWindowSizeVersion;
        prefs.windowWidth = 0;
        prefs.windowHeight = 0;
        prefs.windowSizeMigrated = true;
    }

    if (ok) {
        *ok = true;
    }
    return prefs;
}

bool save(const QString& path, const UiPrefs& prefs, QString* error)
{
    if (path.isEmpty()) {
        if (error) {
            *error = QString::fromUtf8("未指定偏好文件路径");
        }
        return false;
    }
    const QFileInfo info(path);
    QDir dir(info.absolutePath());
    if (!dir.exists() && !QDir().mkpath(dir.absolutePath())) {
        if (error) {
            *error = QString::fromUtf8("无法创建偏好目录：%1").arg(dir.absolutePath());
        }
        return false;
    }

    QJsonObject obj;
    obj.insert(QStringLiteral("version"), kPrefsVersion);
    obj.insert(QStringLiteral("show_checker"), prefs.showChecker);
    obj.insert(QStringLiteral("checker_style"), prefs.checkerStyleId);
    obj.insert(QStringLiteral("checker_cells"), prefs.checkerCells);
    obj.insert(QStringLiteral("checker_strength"), prefs.checkerStrength);
    obj.insert(QStringLiteral("checker_tiling_u"), prefs.checkerTilingU);
    obj.insert(QStringLiteral("checker_tiling_v"), prefs.checkerTilingV);
    obj.insert(QStringLiteral("dim_image"), prefs.checkerDim);
    obj.insert(QStringLiteral("checker_on_mesh"), prefs.checkerOnMesh);
    obj.insert(QStringLiteral("show_grid"), prefs.showGrid);
    obj.insert(QStringLiteral("grid_subdivisions"), std::min(1024, std::max(16, prefs.gridSubdivisions)));
    obj.insert(QStringLiteral("snap_targets"), static_cast<int>(prefs.snapTargets & 0x1Fu));
    obj.insert(QStringLiteral("show_udim"), prefs.showUdim);
    obj.insert(QStringLiteral("show_transform_box"), prefs.showTransformBox);
    obj.insert(QStringLiteral("show_gizmo"), prefs.showGizmo);
    obj.insert(QStringLiteral("gizmo_scale"), clampDouble(prefs.gizmoScale, 0.5, 2.5, 1.0));
    obj.insert(QStringLiteral("show_faces"), prefs.showFaces);
    obj.insert(QStringLiteral("show_wireframe"), prefs.showWireframe);
    obj.insert(QStringLiteral("show_uv_borders"), prefs.showBorders);
    obj.insert(QStringLiteral("isolate_selection"), prefs.isolateSelection);
    obj.insert(QStringLiteral("highlight_3d_face_fill"), prefs.highlight3dFaceFill);
    obj.insert(QStringLiteral("show_3d_uv_seams"), prefs.show3dSeams);
    obj.insert(QStringLiteral("maya_hotkeys_enabled"), prefs.hotboxEnabled);
    obj.insert(QStringLiteral("hotbox_scheme"),
               prefs.hotboxScheme == 1 ? QStringLiteral("maya2020") : QStringLiteral("original"));
    obj.insert(QStringLiteral("layout_regular"), prefs.layoutRegular);
    obj.insert(QStringLiteral("layout_padding"), std::min(128, std::max(0, prefs.layoutPadding)));
    obj.insert(QStringLiteral("layout_margin"), std::min(128, std::max(0, prefs.layoutMargin)));
    obj.insert(QStringLiteral("relax_strength"),
               prefs.relaxStrength <= 0 ? QStringLiteral("light")
                                        : (prefs.relaxStrength == 1 ? QStringLiteral("medium")
                                                                    : QStringLiteral("strong")));
    obj.insert(QStringLiteral("confirm_convert_editable"), prefs.confirmConvertEditable);
    obj.insert(QStringLiteral("seam_color"), normalizeHexColor(prefs.seamColor, QStringLiteral("#28F55F")));
    obj.insert(QStringLiteral("face_fill_strength"), std::min(1.0, std::max(0.0, prefs.faceFillStrength)));
    obj.insert(QStringLiteral("background_image"), prefs.backgroundImage);
    obj.insert(QStringLiteral("background_mode"), prefs.backgroundMode);
    obj.insert(QStringLiteral("window_size_version"),
               prefs.windowSizeVersion > 0 ? prefs.windowSizeVersion : muvui::kWindowSizeVersion);
    obj.insert(QStringLiteral("window_width"), prefs.windowWidth);
    obj.insert(QStringLiteral("window_height"), prefs.windowHeight);

    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (error) {
            *error = QString::fromUtf8("无法写入偏好文件：%1").arg(path);
        }
        return false;
    }
    file.write(QJsonDocument(obj).toJson(QJsonDocument::Indented));
    file.close();
    return true;
}

} // namespace uiprefs
