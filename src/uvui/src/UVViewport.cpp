#include "UVViewport.h"
#include "EdgeConstraintOps.h"
#include "GizmoScalePolicy.h"
#include "HotboxPolicy.h"
#include "TransformBoxPolicy.h"
#include "ViewportDragPolicy.h"

#include <QColor>
#include <QContextMenuEvent>
#include <QDebug>
#include <QDir>
#include <QFileInfo>
#include <QFocusEvent>
#include <QFont>
#include <QFontMetrics>
#include <QHideEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLShaderProgram>
#include <QPainter>
#include <QRegularExpression>
#include <QSurfaceFormat>
#include <QTimer>
#include <QVector4D>
#include <QWheelEvent>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <memory>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include "muv/Distortion.h"
#include "muv/Texture.h"
#include "muv/UvPersist.h"

namespace {

// 覆盖层直接绘制的选中分量上限；超出后清点/边改由选区状态缓冲（线框高亮）近似显示，避免覆盖层过大。
constexpr std::size_t kOverlayElementLimit = 20000;
constexpr float kPickTolerancePx = 7.0f;
constexpr float kGizmoLengthPx = 56.0f;
constexpr float kGizmoRotateRadiusPx = 44.0f;
constexpr float kRotateSnapStepDeg = 15.0f;
constexpr float kScaleSnapStep = 0.05f;
constexpr float kRotateMinLeverPx = 14.0f;    ///< 直接拖拽旋转：按下点距枢轴不足该像素数时改用线性映射
constexpr float kRotateLinearDegPerPx = 0.5f; ///< 线性映射：每像素水平拖动旋转 0.5°

struct Rgba {
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};

const char* kGridVertexShader = R"GLSL(
#version 330 core
uniform vec4 uView; // cx, cy, halfW, halfH (world units)
out vec2 vWorld;
void main()
{
    // 全屏三角形，无需顶点缓冲：(-1,-1) (3,-1) (-1,3)
    vec2 corner = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
    vec2 p = corner * 2.0 - 1.0;
    vWorld = uView.xy + p * uView.zw;
    gl_Position = vec4(p, 0.0, 1.0);
}
)GLSL";

const char* kGridFragmentShader = R"GLSL(
#version 330 core
in vec2 vWorld;
out vec4 FragColor;
uniform float uMinor;
uniform float uMajor;
uniform float uGrid;
uniform float uChecker;
uniform float uCheckerCells;
uniform float uCheckerStrength;
uniform float uCheckerTilingU;
uniform float uCheckerTilingV;
uniform float uDim;
uniform float uBg;
uniform float uBgOpacity;
uniform float uBgRepeat;   // 1 = 所有 UDIM 象限重复同一张图
uniform float uBgTilesU;   // 图集覆盖的象限数（U）
uniform float uBgTilesV;   // 图集覆盖的象限数（V）
uniform float uBgInset;    // 象限内采样内缩（半个纹素）
uniform float uBgMultiTile; // 1 = 仅在有 UV 分布的整数象限绘制背景贴图
uniform vec4 uBgOccBounds;  // (occMinU, occMinV, occW, occH)
uniform sampler2D uBgTex;
uniform sampler2D uBgOccTex;
uniform sampler2D uCheckerTex;

float gridLine(vec2 w, float spacing, float widthPx)
{
    vec2 g = w / spacing;
    vec2 fwG = max(fwidth(g), vec2(1e-8));
    vec2 dPx = abs(fract(g + 0.5) - 0.5) / fwG;
    float d = min(dPx.x, dPx.y);
    float line = 1.0 - smoothstep(0.0, widthPx, d);
    // 高密度（512/1024）缩小时按像素间距淡出，避免线条重叠导致视口发黑。
    float cellPx = 1.0 / max(max(fwG.x, fwG.y), 1e-6);
    float fade = clamp((cellPx - 4.0) / 8.0, 0.0, 1.0);
    return line * fade;
}

void main()
{
    // Maya 暗色画布 #363636，0-1 主象限微亮 #3A3A3A
    vec3 col = vec3(0.212, 0.212, 0.212);
    vec2 fw = max(fwidth(vWorld), vec2(1e-8));

    // 0-1 主象限底色
    vec2 inLo = smoothstep(vec2(0.0) - fw, vec2(0.0) + fw, vWorld);
    vec2 inHi = 1.0 - smoothstep(vec2(1.0) - fw, vec2(1.0) + fw, vWorld);
    float tile = inLo.x * inLo.y * inHi.x * inHi.y;
    col = mix(col, vec3(0.227, 0.227, 0.227), tile);

    // 背景贴图：单象限（0-1）/ 所有象限重复 / 按 UDIM 编号文件逐象限（图集）。
    // 图集按象限索引取样，V 轴翻转使图片正立；采样内缩半个纹素避免相邻象限串色；
    // 图集 alpha 作为“该象限是否存在贴图”的遮罩（缺失象限保持透明，不覆盖底色）。
    float bgMask = 0.0;
    if (uBg > 0.5) {
        vec2 tileIdx = floor(vWorld);
        vec2 f = fract(vWorld);
        vec2 edge = smoothstep(vec2(0.0) - fw, vec2(0.0) + fw, f)
                  * (1.0 - smoothstep(vec2(1.0) - fw, vec2(1.0) + fw, f));
        float inside = edge.x * edge.y;
        vec2 fc = clamp(f, vec2(uBgInset), vec2(1.0 - uBgInset));
        vec2 texUv;
        if (uBgMultiTile > 0.5) {
            float inOcc = step(uBgOccBounds.x, tileIdx.x) * step(tileIdx.x, uBgOccBounds.x + uBgOccBounds.z - 1.0)
                        * step(uBgOccBounds.y, tileIdx.y) * step(tileIdx.y, uBgOccBounds.y + uBgOccBounds.w - 1.0);
            vec2 occUv = (tileIdx - uBgOccBounds.xy + vec2(0.5)) / max(uBgOccBounds.zw, vec2(1.0));
            float occ = inOcc * texture(uBgOccTex, occUv).r;
            inside *= step(0.5, occ);
            if (uBgRepeat > 0.5 || (uBgTilesU <= 1.5 && uBgTilesV <= 1.5)) {
                texUv = vec2(fc.x, 1.0 - fc.y);
            } else {
                inside *= step(0.0, tileIdx.x) * step(tileIdx.x, uBgTilesU - 1.0)
                        * step(0.0, tileIdx.y) * step(tileIdx.y, uBgTilesV - 1.0);
                texUv = vec2((tileIdx.x + fc.x) / uBgTilesU,
                             ((uBgTilesV - 1.0 - tileIdx.y) + (1.0 - fc.y)) / uBgTilesV);
            }
        } else if (uBgRepeat > 0.5) {
            texUv = vec2(fc.x, 1.0 - fc.y);
        } else {
            inside *= step(0.0, tileIdx.x) * step(tileIdx.x, uBgTilesU - 1.0)
                    * step(0.0, tileIdx.y) * step(tileIdx.y, uBgTilesV - 1.0);
            texUv = vec2((tileIdx.x + fc.x) / uBgTilesU,
                         ((uBgTilesV - 1.0 - tileIdx.y) + (1.0 - fc.y)) / uBgTilesV);
        }
        vec4 bgTex = texture(uBgTex, texUv);
        float bgAlpha = inside * bgTex.a;
        col = mix(col, bgTex.rgb * uBgOpacity, bgAlpha);
        bgMask = bgAlpha;
    }

    // 参考棋盘格测试图：基础贴图（cells×cells 格 + 样式绘制）按 Tiling U/V 重复平铺；
    // V 轴翻转保证数字 / 字母正立。单格小于约 3 像素时淡出避免摩尔纹。
    if (uChecker > 0.5) {
        vec2 ckUv = vec2(vWorld.x * uCheckerTilingU, 1.0 - vWorld.y * uCheckerTilingV);
        vec3 ck = texture(uCheckerTex, ckUv).rgb;
        float cellPx = 1.0 / max(max(fwidth(vWorld.x) * uCheckerCells * uCheckerTilingU,
                                     fwidth(vWorld.y) * uCheckerCells * uCheckerTilingV), 1e-6);
        float ckFade = clamp((cellPx - 2.5) / 4.0, 0.0, 1.0);
        col = mix(col, ck, tile * uCheckerStrength * ckFade);
    }

    // 暗化背景贴图 / 棋盘格（参考实现：rgba(25,25,25,135) 覆盖层）
    float bgShown = max(uChecker, uBg);
    float dimMask = max(tile, bgMask);
    col = mix(col, vec3(0.098, 0.098, 0.098), 0.529 * dimMask * uDim * bgShown);

    // 次/主网格线（Maya 风格 #424242 / #505050）
    if (uGrid > 0.5) {
        float minor = gridLine(vWorld, uMinor, 1.0);
        float major = gridLine(vWorld, uMajor, 1.2);
        col = mix(col, vec3(0.259, 0.259, 0.259), minor * 0.70);
        col = mix(col, vec3(0.314, 0.314, 0.314), major * 0.90);
    }

    // 0-1 主象限边框（#6A6A6A）与 U/V 零轴线（#181818）
    vec2 bd = abs(vWorld - 0.5) - 0.5;
    float dBorderPx = abs(max(bd.x, bd.y)) / max(fw.x, fw.y);
    float border = 1.0 - smoothstep(0.0, 1.6, dBorderPx);
    col = mix(col, vec3(0.416, 0.416, 0.416), border * 0.95);
    float dAxisPx = min(abs(vWorld.x) / fw.x, abs(vWorld.y) / fw.y);
    float axis = 1.0 - smoothstep(0.0, 1.4, dAxisPx);
    col = mix(col, vec3(0.094, 0.094, 0.094), axis * 0.85);

    FragColor = vec4(col, 1.0);
}
)GLSL";

// ---------------- 面填充着色器：纯色 / 材质贴图 / 拉伸热力图 / 选区高亮 ----------------

const char* kFillVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec2 aPos;
layout(location = 1) in float aState; // 选区状态：面/孤岛模式下选中面的 UV 顶点为 1
layout(location = 2) in vec2 aHeat;   // x = 面积拉伸 log2 或 TD 偏差 log2，y = 角度变形 [0,1]
uniform vec4 uView;
out vec2 vUv;
out vec2 vHeat;
out float vState;
void main()
{
    vUv = aPos;
    vHeat = aHeat;
    vState = aState;
    vec2 clip = (aPos - uView.xy) / uView.zw;
    gl_Position = vec4(clip, 0.0, 1.0);
}
)GLSL";

const char* kFillFragmentShader = R"GLSL(
#version 330 core
in vec2 vUv;
in vec2 vHeat;
in float vState;
uniform vec4 uColor;
uniform int uMode; // 0 = flat, 1 = texture, 2 = heat-area, 3 = heat-angle, 4 = heat-td
uniform sampler2D uTex;
uniform float uSelOverride; // < 0 使用逐顶点 vState；>= 0 使用批次统一选中权重（0 或 1）
out vec4 FragColor;

vec3 heatRamp(float t)
{
    vec3 blue = vec3(0.20, 0.48, 0.95);
    vec3 green = vec3(0.22, 0.80, 0.42);
    vec3 red = vec3(0.95, 0.27, 0.24);
    t = clamp(t, -1.0, 1.0);
    return t < 0.0 ? mix(green, blue, -t) : mix(green, red, t);
}

void main()
{
    vec3 rgb;
    float alpha = uColor.a;
    if (uMode == 1) {
        rgb = texture(uTex, vUv).rgb;
        alpha = 1.0;
    } else if (uMode == 2 || uMode == 3 || uMode == 4) {
        // 面积热力 / TD 偏差：log2 范围 [-2,2] 映射到 [-1,1]；角度热力：[0,1] 直接映射绿→红
        float t = (uMode == 3) ? clamp(vHeat.y, 0.0, 1.0) : clamp(vHeat.x * 0.5, -1.0, 1.0);
        rgb = heatRamp(t);
        alpha = 0.92;
    } else {
        // 正面半透明蓝 (70,125,200,75)，翻转面半透明红 (210,65,65,95)
        if (gl_FrontFacing) {
            rgb = uColor.rgb;
            alpha = uColor.a;
        } else {
            rgb = vec3(0.824, 0.255, 0.255);
            alpha = 0.40;
        }
    }
    // 选中面高亮混入橙红 #FF6633
    float sel = (uSelOverride >= 0.0) ? clamp(uSelOverride, 0.0, 1.0) : clamp(vState, 0.0, 1.0);
    rgb = mix(rgb, vec3(1.0, 0.40, 0.20), sel * 0.52);
    alpha = max(alpha, sel * 0.46);
    FragColor = vec4(rgb, alpha);
}
)GLSL";

// ---------------- 线框着色器：普通边 / 接缝边共用，按选区状态高亮 ----------------

const char* kWireVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec2 aPos;
layout(location = 1) in float aState;
uniform vec4 uView;
uniform vec4 uColor;
uniform vec4 uHighlight;
uniform float uSelOverride; // < 0 使用逐顶点 aState；>= 0 使用批次统一选中权重（0 或 1）
out vec4 vColor;
void main()
{
    vec2 clip = (aPos - uView.xy) / uView.zw;
    gl_Position = vec4(clip, 0.0, 1.0);
    float sel = (uSelOverride >= 0.0) ? clamp(uSelOverride, 0.0, 1.0) : clamp(aState, 0.0, 1.0);
    vColor = mix(uColor, uHighlight, sel);
}
)GLSL";

const char* kWireFragmentShader = R"GLSL(
#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main()
{
    FragColor = vColor;
}
)GLSL";

// ---------------- 覆盖层着色器：逐顶点 RGBA 的 2D 三角形（操纵器 / 拉框 / 选中高亮）----------------

const char* kOverlayVertexShader = R"GLSL(
#version 330 core
layout(location = 0) in vec2 aPos;
layout(location = 1) in vec4 aColor;
uniform vec4 uView;
out vec4 vColor;
void main()
{
    vec2 clip = (aPos - uView.xy) / uView.zw;
    gl_Position = vec4(clip, 0.0, 1.0);
    vColor = aColor;
}
)GLSL";

const char* kOverlayFragmentShader = R"GLSL(
#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main()
{
    FragColor = vColor;
}
)GLSL";

std::unique_ptr<QOpenGLShaderProgram> buildProgram(const char* vs, const char* fs, const char* debugName)
{
    auto program = std::make_unique<QOpenGLShaderProgram>();
    if (!program->addShaderFromSourceCode(QOpenGLShader::Vertex, vs)) {
        qWarning().noquote() << "[" << debugName << "] vertex shader error:" << program->log();
        return nullptr;
    }
    if (!program->addShaderFromSourceCode(QOpenGLShader::Fragment, fs)) {
        qWarning().noquote() << "[" << debugName << "] fragment shader error:" << program->log();
        return nullptr;
    }
    if (!program->link()) {
        qWarning().noquote() << "[" << debugName << "] link error:" << program->log();
        return nullptr;
    }
    return program;
}

float segmentDistance2D(float px, float py, float ax, float ay, float bx, float by)
{
    const float dx = bx - ax;
    const float dy = by - ay;
    const float len2 = dx * dx + dy * dy;
    float t = 0.0f;
    if (len2 > 1e-12f) {
        t = ((px - ax) * dx + (py - ay) * dy) / len2;
        t = std::clamp(t, 0.0f, 1.0f);
    }
    const float qx = ax + dx * t;
    const float qy = ay + dy * t;
    return std::sqrt((px - qx) * (px - qx) + (py - qy) * (py - qy));
}

} // namespace

UVViewport::UVViewport(QWidget* parent)
    : QOpenGLWidget(parent)
{
    QSurfaceFormat fmt = format();
    fmt.setRenderableType(QSurfaceFormat::OpenGL);
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(0);
    fmt.setStencilBufferSize(0);
    fmt.setSamples(0);
    setFormat(fmt);

    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(320, 240);

    hotboxSubmenuTimer_.setSingleShot(true);
    connect(&hotboxSubmenuTimer_, &QTimer::timeout, this, [this]() {
        if (hotboxActive_ && hotboxSubParent_ < 0 && hotboxPendingSubParent_ >= 0) {
            expandHotboxSubmenu(hotboxPendingSubParent_);
        }
    });

    livePreviewCoalesceTimer_.setSingleShot(true);
    connect(&livePreviewCoalesceTimer_, &QTimer::timeout, this, [this]() {
        flushLivePreviewNow();
    });
}

UVViewport::~UVViewport()
{
    if (glReady_) {
        makeCurrent();
        releaseGLResources();
        doneCurrent();
    }
}

// ---------------------------------------------------------------------------
// 网格 / 拓扑 / 视图
// ---------------------------------------------------------------------------

void UVViewport::setMesh(std::shared_ptr<muv::Mesh> mesh, bool preserveView)
{
    cancelInteraction();
    mesh_ = std::move(mesh);
    bumpMeshRevision();
    meshDirty_ = true;
    buffersBuilt_ = false;
    posVboDirty_ = false;
    selectionBatchesDirty_ = true;
    stateVboDirty_ = true;
    heatDirty_ = true;
    bgOccupiedDirty_ = true;
    if (!preserveView) {
        pinned_.clear();
        edgeConstraints_.clear();
    }
    pinned_.resize(mesh_ ? mesh_->uvs.size() : 0, 0);
    const muv::SelMode oldMode = selection_.mode;
    rebuildTopology();
    rebuildSeams();
    // Detach / 拓扑变更同对象刷新时，剔除已失效或孤立未引用（degree==0）的钉住点与边约束索引
    if (mesh_ && topology_.built() && !mesh_->faces.empty()) {
        for (std::size_t i = 0; i < pinned_.size(); ++i) {
            if (pinned_[i] && topology_.vertexIsland(static_cast<std::uint32_t>(i)) == muv::kInvalidIndex) {
                pinned_[i] = 0;
            }
        }
        for (auto it = edgeConstraints_.begin(); it != edgeConstraints_.end();) {
            const std::uint32_t a = static_cast<std::uint32_t>(it->first >> 32);
            const std::uint32_t b = static_cast<std::uint32_t>(it->first & 0xFFFFFFFFu);
            if (topology_.findEdge(a, b) == muv::kInvalidIndex) {
                it = edgeConstraints_.erase(it);
            } else {
                ++it;
            }
        }
    }
    selection_.mode = oldMode;
    if (!preserveView) {
        muv::clearSelection(selection_);
        selection_.mode = muv::SelMode::Vertex;
    }
    if (!preserveView) {
        needsInitialFrame_ = true;
        frameAll();
    } else {
        update();
    }
    resetHistory();
    emit historyChanged();
}

void UVViewport::resetHistory()
{
    history_.clear();
    historyPos_ = 0;
    lastCommittedSelection_ = selection_;
    if (historyEnabled_ && mesh_) {
        history_.push_back(captureHistoryState());
    }
}

UVViewport::HistoryState UVViewport::captureHistoryState() const
{
    HistoryState state;
    state.selectionOnly = false;
    if (mesh_) {
        state.mesh = *mesh_;
    }
    state.seams = seams_;
    state.pinned = pinned_;
    state.edgeConstraints = edgeConstraints_;
    state.selection = selection_;
    return state;
}

void UVViewport::compactHistoryIfFull()
{
    if (history_.size() < kMaxHistoryStates) {
        return;
    }
    const std::size_t drop = history_.size() - kMaxHistoryStates + 1;
    if (drop < history_.size() && history_[drop].selectionOnly) {
        // 确保裁剪后新的 history_[0] 始终保有完整网格快照。
        for (std::size_t k = drop; k > 0; --k) {
            if (!history_[k - 1].selectionOnly) {
                history_[drop].mesh = history_[k - 1].mesh;
                history_[drop].seams = history_[k - 1].seams;
                history_[drop].pinned = history_[k - 1].pinned;
                history_[drop].edgeConstraints = history_[k - 1].edgeConstraints;
                history_[drop].selectionOnly = false;
                break;
            }
        }
    }
    history_.erase(history_.begin(), history_.begin() + static_cast<std::ptrdiff_t>(drop));
    historyPos_ = history_.empty() ? 0 : (historyPos_ >= drop ? historyPos_ - drop : 0);
    if (!history_.empty() && historyPos_ >= history_.size()) {
        historyPos_ = history_.size() - 1;
    }
}

void UVViewport::pushHistoryState()
{
    lastCommittedSelection_ = selection_;
    if (!historyEnabled_) {
        return;
    }
    if (history_.empty()) {
        history_.push_back(captureHistoryState());
        historyPos_ = 0;
        emit historyChanged();
        return;
    }
    if (historyPos_ + 1 < history_.size()) {
        history_.erase(history_.begin() + static_cast<std::ptrdiff_t>(historyPos_ + 1), history_.end());
    }
    compactHistoryIfFull();
    history_.push_back(captureHistoryState());
    historyPos_ = history_.size() - 1;
    emit historyChanged();
}

void UVViewport::pushSelectionHistoryState()
{
    if (!historyEnabled_ || !mesh_) {
        return;
    }
    if (history_.empty()) {
        history_.push_back(captureHistoryState());
        historyPos_ = 0;
        emit historyChanged();
        return;
    }
    if (history_[historyPos_].selection == selection_) {
        return;
    }
    if (historyPos_ + 1 < history_.size()) {
        history_.erase(history_.begin() + static_cast<std::ptrdiff_t>(historyPos_ + 1), history_.end());
    }
    compactHistoryIfFull();
    HistoryState st;
    st.selectionOnly = true;
    st.selection = selection_;
    history_.push_back(std::move(st));
    historyPos_ = history_.size() - 1;
    emit historyChanged();
}

void UVViewport::syncCurrentHistoryState()
{
    if (!historyEnabled_ || history_.empty()) {
        return;
    }
    const bool hadRedo = historyPos_ + 1 < history_.size();
    if (hadRedo) {
        history_.erase(history_.begin() + static_cast<std::ptrdiff_t>(historyPos_ + 1), history_.end());
    }
    history_[historyPos_] = captureHistoryState();
    if (hadRedo) {
        emit historyChanged();
    }
}

void UVViewport::applySelectionFromHistory(const muv::Selection& selection)
{
    if (!mesh_) {
        return;
    }
    selection_.mode = selection.mode;
    selection_.verts = selection.verts;
    selection_.verts.resize(mesh_->uvs.size(), 0);
    selection_.edges = selection.edges;
    selection_.edges.resize(topology_.edgeCount(), 0);
    selection_.faces = selection.faces;
    selection_.faces.resize(mesh_->faces.size(), 0);
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    lastCommittedSelection_ = selection_;
    if (isolate_) {
        meshDirty_ = true;
    }
    refreshSelectionStates();
    emit selectionChanged();
    update();
}

void UVViewport::applyHistoryState(const HistoryState& state)
{
    if (!mesh_) {
        return;
    }
    *mesh_ = state.mesh;
    seams_ = state.seams;
    pinned_ = state.pinned;
    pinned_.resize(mesh_->uvs.size(), 0);
    edgeConstraints_ = state.edgeConstraints;
    selection_ = state.selection;
    lastCommittedSelection_ = selection_;
    refreshAfterMeshEdit(true);
    lastCommittedSelection_ = selection_;
}

void UVViewport::setHistoryEnabled(bool enabled)
{
    if (historyEnabled_ == enabled) {
        return;
    }
    historyEnabled_ = enabled;
    resetHistory();
    emit historyChanged();
}

void UVViewport::clearHistory()
{
    resetHistory();
    emit historyChanged();
}

bool UVViewport::undo()
{
    if (busyComputing_ || !canUndo()) {
        return false;
    }
    const std::size_t oldPos = historyPos_;
    --historyPos_;
    if (history_[oldPos].selectionOnly) {
        applySelectionFromHistory(history_[historyPos_].selection);
    } else {
        // 找到 <= historyPos_ 最近的完整网格快照，并与 history_[historyPos_] 的选区合成恢复。
        std::size_t baseIdx = historyPos_;
        while (baseIdx > 0 && history_[baseIdx].selectionOnly) {
            --baseIdx;
        }
        HistoryState merged = history_[baseIdx];
        merged.selection = history_[historyPos_].selection;
        applyHistoryState(merged);
    }
    emit historyChanged();
    return true;
}

bool UVViewport::redo()
{
    if (busyComputing_ || !canRedo()) {
        return false;
    }
    ++historyPos_;
    if (history_[historyPos_].selectionOnly) {
        applySelectionFromHistory(history_[historyPos_].selection);
    } else {
        applyHistoryState(history_[historyPos_]);
    }
    emit historyChanged();
    return true;
}

void UVViewport::rebuildTopology()
{
    topology_.clear();
    borderEdges_.clear();
    pickIndex_.clear();
    if (mesh_) {
        topology_.build(*mesh_);
        pickIndex_.build(*mesh_, topology_);
        const std::size_t ne = topology_.edgeCount();
        borderEdges_.reserve(ne / 4);
        for (std::size_t e = 0; e < ne; ++e) {
            if (topology_.edge(static_cast<std::uint32_t>(e)).boundary()) {
                borderEdges_.push_back(static_cast<std::uint32_t>(e));
            }
        }
    }
    pickDirty_ = false;
    const std::size_t nv = mesh_ ? mesh_->uvs.size() : 0;
    const std::size_t ne = topology_.edgeCount();
    const std::size_t nf = mesh_ ? mesh_->faces.size() : 0;
    const bool compatible = selection_.verts.size() == nv && selection_.edges.size() == ne
                            && selection_.faces.size() == nf;
    if (!mesh_) {
        selection_.verts.clear();
        selection_.edges.clear();
        selection_.faces.clear();
        return;
    }
    if (compatible) {
        muv::syncSelectionMasks(*mesh_, topology_, selection_);
    } else if ((selection_.mode == muv::SelMode::Face || selection_.mode == muv::SelMode::Island)
               && selection_.faces.size() == nf) {
        const std::vector<std::uint8_t> keptFaces = selection_.faces;
        muv::resetSelection(*mesh_, topology_, selection_);
        selection_.faces = keptFaces;
        muv::syncSelectionMasks(*mesh_, topology_, selection_);
    } else {
        muv::resetSelection(*mesh_, topology_, selection_);
    }
}

void UVViewport::cancelInteraction()
{
    const bool wasInteracting = isInteracting();
    livePreviewCoalesceTimer_.stop();
    livePreviewPending_ = false;
    dragHandle_ = GizmoHandle::None;
    hoverHandle_ = GizmoHandle::None;
    dragIndices_.clear();
    dragWeights_.clear();
    dragBaseSelectedUvs_.clear();
    dragSelectedUvs_.clear();
    dragCurBoxValid_ = false;
    dragWholeShell_ = false;
    suppressHeat_ = false;
    pressPending_ = false;
    pressHandle_ = GizmoHandle::None;
    pressImplicit_ = false;
    hoverImplicit_ = false;
    rubberPending_ = false;
    rubberActive_ = false;
    if (wasInteracting) {
        emit interactionEnded();
    }
}

void UVViewport::setShowGrid(bool on)
{
    showGrid_ = on;
    update();
}

void UVViewport::setGridSubdivisions(int subdivisions)
{
    const int clamped = std::min(1024, std::max(16, subdivisions));
    if (gridSubdivisions_ == clamped) {
        return;
    }
    gridSubdivisions_ = clamped;
    update();
}

void UVViewport::setShowUdim(bool on)
{
    if (showUdim_ == on) {
        return;
    }
    showUdim_ = on;
    update();
}

void UVViewport::setShowTransformBox(bool on)
{
    if (showTransformBox_ == on) {
        return;
    }
    showTransformBox_ = on;
    if (!showTransformBox_ && dragHandle_ == GizmoHandle::None) {
        hoverHandle_ = GizmoHandle::None;
    }
    update();
}

void UVViewport::setShowGizmo(bool on)
{
    if (showGizmo_ == on) {
        return;
    }
    showGizmo_ = on;
    if (!showGizmo_ && dragHandle_ == GizmoHandle::None) {
        hoverHandle_ = GizmoHandle::None;
    }
    update();
}

void UVViewport::setGizmoScale(float scale)
{
    const float clamped = muvui::clampGizmoScale(scale);
    if (std::fabs(gizmoScale_ - clamped) < 1e-4f) {
        return;
    }
    gizmoScale_ = clamped;
    update();
}

void UVViewport::stepGizmoScale(int direction)
{
    setGizmoScale(muvui::stepGizmoScale(gizmoScale_, direction));
}

void UVViewport::setShowMultiTileBg(bool on)
{
    if (showMultiTileBg_ == on) {
        return;
    }
    showMultiTileBg_ = on;
    if (showMultiTileBg_) {
        bgOccupiedDirty_ = true;
    }
    update();
}

void UVViewport::setShowChecker(bool on)
{
    showChecker_ = on;
    update();
}

void UVViewport::setCheckerCells(int cells)
{
    cells = std::clamp(cells, 1, 128);
    if (checkerCells_ == cells) {
        return;
    }
    checkerCells_ = cells;
    checkerImage_ = renderCheckerTile(checkerCells_, checkerStyle_);
    checkerUploadPending_ = true;
    update();
}

void UVViewport::setCheckerStyle(CheckerStyle style)
{
    if (checkerStyle_ == style) {
        return;
    }
    checkerStyle_ = style;
    checkerImage_ = renderCheckerTile(checkerCells_, checkerStyle_);
    checkerUploadPending_ = true;
    update();
}

void UVViewport::setCheckerStrength(float strength)
{
    strength = std::clamp(strength, 0.0f, 1.0f);
    if (checkerStrength_ == strength) {
        return;
    }
    checkerStrength_ = strength;
    update();
}

void UVViewport::setCheckerTiling(float u, float v)
{
    u = std::clamp(u, 0.1f, 64.0f);
    v = std::clamp(v, 0.1f, 64.0f);
    if (checkerTilingU_ == u && checkerTilingV_ == v) {
        return;
    }
    checkerTilingU_ = u;
    checkerTilingV_ = v;
    update();
}

void UVViewport::setCheckerDim(bool on)
{
    if (dimBackground_ == on) {
        return;
    }
    dimBackground_ = on;
    update();
}

bool UVViewport::setBackgroundImage(const QString& path)
{
    if (path.isEmpty()) {
        return false;
    }
    QImage img(path);
    if (img.isNull()) {
        return false;
    }
    img = img.convertToFormat(QImage::Format_RGBA8888);
    if (img.isNull()) {
        return false;
    }
    // 单象限：图集 1x1，采样仍走象限索引分支（与 UDIM 模式共用同一套着色器逻辑）。
    bgImage_ = img;
    bgMode_ = BackgroundMode::Single;
    bgTilesU_ = 1;
    bgTilesV_ = 1;
    bgInset_ = 0.5f / static_cast<float>(std::max(1, img.width()));
    bgPath_ = path;
    bgUploadPending_ = true;
    bgClearPending_ = false;
    bgEnabled_ = true;
    update();
    return true;
}

bool UVViewport::setBackgroundRepeat(const QString& path)
{
    if (path.isEmpty()) {
        return false;
    }
    QImage img(path);
    if (img.isNull()) {
        return false;
    }
    img = img.convertToFormat(QImage::Format_RGBA8888);
    if (img.isNull()) {
        return false;
    }
    bgImage_ = img;
    bgMode_ = BackgroundMode::RepeatAll;
    bgTilesU_ = 1;
    bgTilesV_ = 1;
    bgInset_ = 0.5f / static_cast<float>(std::max(1, img.width()));
    bgPath_ = path;
    bgUploadPending_ = true;
    bgClearPending_ = false;
    bgEnabled_ = true;
    update();
    return true;
}

bool UVViewport::setBackgroundUdimFiles(const QString& path, int* loadedTiles)
{
    if (loadedTiles) {
        *loadedTiles = 0;
    }
    if (path.isEmpty()) {
        return false;
    }
    const QFileInfo chosen(path);
    const QString dir = chosen.absolutePath();
    const QString fileName = chosen.fileName();
    // 从所选文件名推断 UDIM 基准：<base>.<1001..1999>.<ext>；没有 4 位编号时在扩展名前插入。
    QRegularExpression udimRe(QStringLiteral("^(.*)\\.(\\d{4})(\\.[^.]+)$"));
    QRegularExpressionMatch match = udimRe.match(fileName);
    QString base;
    QString ext;
    if (match.hasMatch()) {
        base = match.captured(1);
        ext = match.captured(3);
    } else {
        const int dot = fileName.lastIndexOf(QLatin1Char('.'));
        if (dot > 0) {
            base = fileName.left(dot);
            ext = fileName.mid(dot);
        } else {
            base = fileName;
            ext = QStringLiteral(".png");
        }
    }

    // 扫描 1001..1100（U 0..9 × V 0..9），取存在象限的包围盒。
    int minU = 99, maxU = -1, minV = 99, maxV = -1;
    std::vector<std::pair<int, int>> found;
    for (int iv = 0; iv < 10; ++iv) {
        for (int iu = 0; iu < 10; ++iu) {
            const QString udimPath = QDir(dir).absoluteFilePath(
                QStringLiteral("%1.%2%3").arg(base).arg(1001 + iu + iv * 10, 4, 10, QLatin1Char('0')).arg(ext));
            if (QFileInfo::exists(udimPath)) {
                found.emplace_back(iu, iv);
                minU = std::min(minU, iu);
                maxU = std::max(maxU, iu);
                minV = std::min(minV, iv);
                maxV = std::max(maxV, iv);
            }
        }
    }
    if (found.empty()) {
        return false;
    }

    const int tilesU = maxU - minU + 1;
    const int tilesV = maxV - minV + 1;
    // 单象限贴图分辨率：默认 512，图集过大时逐级减半（下限 128），避免显存爆炸。
    int tilePx = 512;
    while (tilePx > 128 && static_cast<long long>(tilesU) * tilesV * tilePx * tilePx > 32LL * 1024 * 1024) {
        tilePx /= 2;
    }

    QImage atlas(tilesU * tilePx, tilesV * tilePx, QImage::Format_RGBA8888);
    atlas.fill(Qt::transparent);
    QPainter painter(&atlas);
    int loaded = 0;
    for (const auto& tile : found) {
        const int iu = tile.first;
        const int iv = tile.second;
        const QString udimPath = QDir(dir).absoluteFilePath(
            QStringLiteral("%1.%2%3").arg(base).arg(1001 + iu + iv * 10, 4, 10, QLatin1Char('0')).arg(ext));
        QImage img(udimPath);
        if (img.isNull()) {
            continue;
        }
        img = img.convertToFormat(QImage::Format_RGBA8888);
        if (img.isNull()) {
            continue;
        }
        // 图集行 0 = 最高 V 象限；存在贴图的象限先铺不透明黑底，alpha 仅作“该象限是否存在”的遮罩。
        const QRect target((iu - minU) * tilePx, (maxV - iv) * tilePx, tilePx, tilePx);
        painter.fillRect(target, QColor(0, 0, 0, 255));
        painter.drawImage(target, img.scaled(tilePx, tilePx, Qt::IgnoreAspectRatio, Qt::SmoothTransformation));
        ++loaded;
    }
    painter.end();
    if (loaded == 0) {
        return false;
    }

    bgImage_ = atlas;
    bgMode_ = BackgroundMode::UdimFiles;
    bgTilesU_ = tilesU;
    bgTilesV_ = tilesV;
    bgInset_ = 0.5f / static_cast<float>(tilePx);
    bgPath_ = path;
    bgUploadPending_ = true;
    bgClearPending_ = false;
    bgEnabled_ = true;
    if (loadedTiles) {
        *loadedTiles = loaded;
    }
    update();
    return true;
}

void UVViewport::setBackgroundImageEnabled(bool on)
{
    if (!hasBackgroundImage()) {
        bgEnabled_ = false;
        return;
    }
    if (bgEnabled_ == on) {
        return;
    }
    bgEnabled_ = on;
    update();
}

void UVViewport::clearBackgroundImage()
{
    if (!bgEnabled_ && bgImage_.isNull() && bgTexture_ == 0) {
        return;
    }
    bgImage_ = QImage();
    bgMode_ = BackgroundMode::Single;
    bgTilesU_ = 1;
    bgTilesV_ = 1;
    bgInset_ = 0.0f;
    bgPath_.clear();
    bgUploadPending_ = false;
    bgClearPending_ = true;
    bgEnabled_ = false;
    update();
}

bool UVViewport::saveSnapshot(const QString& path)
{
    if (path.isEmpty()) {
        return false;
    }
    const QImage img = grabFramebuffer();
    if (img.isNull()) {
        return false;
    }
    return img.save(path, "PNG");
}

void UVViewport::setShowFaces(bool on)
{
    showFaces_ = on;
    update();
}

void UVViewport::setShowWireframe(bool on)
{
    showWire_ = on;
    update();
}

void UVViewport::setShowBorders(bool on)
{
    if (showBorders_ == on) {
        return;
    }
    showBorders_ = on;
    update();
}

void UVViewport::setIsolateSelection(bool on)
{
    if (isolate_ == on) {
        return;
    }
    isolate_ = on;
    // 隔离会过滤渲染索引：强制重建渲染数据。
    meshDirty_ = true;
    update();
}

void UVViewport::applyIsolateFilter()
{
    if (!isolate_ || !mesh_ || !topology_.built()) {
        return;
    }
    const std::vector<std::uint32_t> selected = muv::selectedUvVertices(*mesh_, topology_, selection_);
    if (selected.empty()) {
        return; // 无选区：显示全部
    }
    // 选中的 UV 顶点 → 所在孤岛 → 这些孤岛的全部面 → 可见 UV 顶点。
    std::vector<std::uint8_t> islandOn(topology_.islandCount(), 0);
    for (const std::uint32_t uv : selected) {
        const std::uint32_t isl = topology_.vertexIsland(uv);
        if (isl < islandOn.size()) {
            islandOn[isl] = 1;
        }
    }
    std::vector<std::uint8_t> vertOn(mesh_->uvs.size(), 0);
    for (std::uint32_t f = 0; f < mesh_->faces.size(); ++f) {
        const std::uint32_t isl = topology_.faceIsland(f);
        if (isl >= islandOn.size() || !islandOn[isl]) {
            continue;
        }
        const muv::Face& face = mesh_->faces[f];
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t ci = face.firstCorner + k;
            if (ci >= mesh_->corners.size()) {
                continue;
            }
            const std::uint32_t uv = mesh_->corners[ci].uv;
            if (uv < vertOn.size()) {
                vertOn[uv] = 1;
            }
        }
    }
    auto visible = [&vertOn](std::uint32_t uv) { return uv < vertOn.size() && vertOn[uv] != 0; };

    std::vector<std::uint32_t> fill;
    std::vector<std::uint32_t> fillFaces;
    fill.reserve(buffers_.fillIndices.size());
    fillFaces.reserve(buffers_.fillTriangleFaces.size());
    for (std::size_t i = 0; i + 2 < buffers_.fillIndices.size(); i += 3) {
        const std::size_t tri = i / 3;
        if (visible(buffers_.fillIndices[i]) && visible(buffers_.fillIndices[i + 1])
            && visible(buffers_.fillIndices[i + 2])) {
            fill.push_back(buffers_.fillIndices[i]);
            fill.push_back(buffers_.fillIndices[i + 1]);
            fill.push_back(buffers_.fillIndices[i + 2]);
            if (tri < buffers_.fillTriangleFaces.size()) {
                fillFaces.push_back(buffers_.fillTriangleFaces[tri]);
            }
        }
    }
    buffers_.fillIndices.swap(fill);
    buffers_.fillTriangleFaces.swap(fillFaces);

    auto filterPairs = [&visible](std::vector<std::uint32_t>& pairs) {
        std::vector<std::uint32_t> kept;
        kept.reserve(pairs.size());
        for (std::size_t i = 0; i + 1 < pairs.size(); i += 2) {
            if (visible(pairs[i]) && visible(pairs[i + 1])) {
                kept.push_back(pairs[i]);
                kept.push_back(pairs[i + 1]);
            }
        }
        pairs.swap(kept);
    };
    filterPairs(buffers_.edgeIndices);
    filterPairs(buffers_.seamIndices);
}

void UVViewport::setShadeMode(UVViewport::ShadeMode mode)
{
    if (shadeMode_ == mode) {
        return;
    }
    shadeMode_ = mode;
    if (isHeatMode()) {
        heatDirty_ = true;
    }
    update();
}

void UVViewport::setShadeModeIndex(int index)
{
    if (index < 0) {
        index = 0;
    }
    if (index > 4) {
        index = 4;
    }
    setShadeMode(static_cast<ShadeMode>(index));
}

void UVViewport::setTexelDensityHeatParams(double targetDensity, float textureSize)
{
    if (tdTargetDensity_ == targetDensity && tdTextureSize_ == textureSize) {
        return;
    }
    tdTargetDensity_ = targetDensity;
    tdTextureSize_ = textureSize;
    // 延迟上传铁律：这里只置脏并请求重绘，VBO 上传由 paintGL() 在当前 GL 上下文内完成。
    heatDirty_ = true;
    update();
}

void UVViewport::setViewForTest(float centerU, float centerV, float pixelsPerUnit)
{
    needsInitialFrame_ = false; // 显式指定视图后不再做首次自动适配
    camera_.setCenter(muv::Vec2{centerU, centerV});
    camera_.setPixelsPerUnit(pixelsPerUnit);
    emit viewChanged();
    update();
}

void UVViewport::frameAll()
{
    muv::Rect2 bounds;
    if (mesh_ && !mesh_->uvs.empty()) {
        bounds = mesh_->uvBounds();
    }
    if (bounds.empty()) {
        bounds.min = muv::Vec2{0.0f, 0.0f};
        bounds.max = muv::Vec2{1.0f, 1.0f};
    }
    // 仅在拿到有效视口尺寸后才认为“已完成首次适配”，否则留待第一次 resizeGL 补做。
    if (width() > 32 && height() > 32) {
        needsInitialFrame_ = false;
    }
    const float w = width() > 0 ? static_cast<float>(width()) : 800.0f;
    const float h = height() > 0 ? static_cast<float>(height()) : 600.0f;
    camera_.frameRect(bounds, w, h, 40.0f);
    emit viewChanged();
    update();
}

void UVViewport::frameSelectionOrAll()
{
    if (!mesh_ || mesh_->uvs.empty() || !hasSelection()) {
        frameAll();
        return;
    }
    muv::Rect2 bounds;
    const std::size_t n = std::min(selection_.verts.size(), mesh_->uvs.size());
    for (std::size_t i = 0; i < n; ++i) {
        if (!selection_.verts[i]) {
            continue;
        }
        const muv::Vec2& p = mesh_->uvs[i];
        if (std::isfinite(p.u) && std::isfinite(p.v) && std::fabs(p.u) <= 500.0f && std::fabs(p.v) <= 500.0f) {
            bounds.expand(p);
        }
    }
    if (bounds.empty()) {
        frameAll();
        return;
    }
    if (width() > 32 && height() > 32) {
        needsInitialFrame_ = false;
    }
    const float w = width() > 0 ? static_cast<float>(width()) : 800.0f;
    const float h = height() > 0 ? static_cast<float>(height()) : 600.0f;
    camera_.frameRect(bounds, w, h, 40.0f);
    emit viewChanged();
    update();
}

// ---------------------------------------------------------------------------
// 右键热盒（放射标记菜单，对齐参考实现：右键 / Shift+右键 / Ctrl+右键 / Alt+右键）
// ---------------------------------------------------------------------------

void UVViewport::setHotboxEnabled(bool on)
{
    if (hotboxEnabled_ == on) {
        return;
    }
    hotboxEnabled_ = on;
    if (!on) {
        cancelHotbox();
    }
    update();
}

void UVViewport::setHotboxScheme(muv::HotboxScheme scheme)
{
    if (hotboxScheme_ == scheme) {
        return;
    }
    hotboxScheme_ = scheme;
    if (hotboxActive_) {
        cancelHotbox();
    }
    update();
}

void UVViewport::setOriginalHotboxConfig(const muvui::CustomHotboxConfig& config)
{
    originalHotboxConfig_ = config;
    if (hotboxActive_ && hotboxScheme_ == muv::HotboxScheme::Original) {
        cancelHotbox();
    }
    update();
}

muv::MayaHotboxMode UVViewport::currentMayaHotboxMode() const
{
    switch (selection_.mode) {
    case muv::SelMode::Edge:
        return muv::MayaHotboxMode::Edge;
    case muv::SelMode::Face:
        return muv::MayaHotboxMode::Face;
    case muv::SelMode::Island:
        return muv::MayaHotboxMode::UvShell;
    case muv::SelMode::Vertex:
    default:
        return mayaPreferVertexContext_ ? muv::MayaHotboxMode::Vertex : muv::MayaHotboxMode::Uv;
    }
}

QString UVViewport::hotboxTitle() const
{
    return hotboxActive_ ? hotboxTitle_ : QString();
}

QString UVViewport::hotboxSubmenuTitle() const
{
    if (!hotboxSubmenuActive()
        || hotboxSubParent_ >= static_cast<int>(hotboxItems_.size())) {
        return QString();
    }
    return hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)].label;
}

muv::HotboxToggleState UVViewport::hotboxToggleState() const
{
    muv::HotboxToggleState st;
    st.textureBorders = showBorders_;
    st.displayImage = backgroundImageEnabled();
    st.checkerMap = showChecker_;
    st.distortionShader = (shadeMode_ == ShadeMode::HeatArea || shadeMode_ == ShadeMode::HeatAngle);
    return st;
}

QString UVViewport::hotboxHoveredAction() const
{
    if (!hotboxActive_) {
        return QString();
    }
    if (!hotboxLowerItems_.empty()
        && (hotboxLowerHovered_ >= 0 || hotboxLowerSubHovered_ >= 0)) {
        const char* act = muv::resolveListMenuReleaseAction(
            true,
            hotboxLowerItems_.data(),
            hotboxLowerItems_.size(),
            hotboxLowerHovered_,
            hotboxLowerSubParent_,
            hotboxLowerSubHovered_);
        return act ? QString::fromLatin1(act) : QString();
    }
    if (hotboxSubParent_ >= 0 && hotboxSubParent_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)];
        if (hotboxSubHovered_ < 0 || hotboxSubHovered_ >= static_cast<int>(parent.subItems.size())) {
            return QString();
        }
        const HotboxSubItem& leaf = parent.subItems[static_cast<std::size_t>(hotboxSubHovered_)];
        return leaf.enabled ? leaf.actionId : QString();
    }
    if (hotboxHovered_ < 0 || hotboxHovered_ >= static_cast<int>(hotboxItems_.size())) {
        return QString();
    }
    const HotboxItem& item = hotboxItems_[static_cast<std::size_t>(hotboxHovered_)];
    if (!item.enabled || item.actionId.isEmpty()) {
        return QString();
    }
    return item.actionId;
}

void UVViewport::cancelHotbox()
{
    hotboxSubmenuTimer_.stop();
    hotboxPendingSubParent_ = -1;
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    if (!hotboxActive_ && hotboxItems_.empty() && hotboxLowerItems_.empty()) {
        return;
    }
    hotboxActive_ = false;
    hotboxHovered_ = -1;
    hotboxSubParent_ = -1;
    hotboxSubHovered_ = -1;
    hotboxTitle_.clear();
    hotboxItems_.clear();
    hotboxLowerItems_.clear();
    hotboxLowerRect_ = {};
    hotboxLowerHovered_ = -1;
    hotboxLowerSubParent_ = -1;
    hotboxLowerSubHovered_ = -1;
    hotboxLowerSubRect_ = {};
    hotboxLowerScrollY_ = 0.0;
    update();
}

void UVViewport::collapseHotboxSubmenu()
{
    hotboxSubmenuTimer_.stop();
    hotboxPendingSubParent_ = -1;
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    hotboxSubParent_ = -1;
    hotboxSubHovered_ = -1;
}

void UVViewport::expandHotboxSubmenu(int parentIndex, const QPointF* customOrigin)
{
    hotboxSubmenuTimer_.stop();
    hotboxPendingSubParent_ = -1;
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    if (!hotboxActive_ || parentIndex < 0
        || parentIndex >= static_cast<int>(hotboxItems_.size())) {
        return;
    }
    const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(parentIndex)];
    if (!parent.enabled || parent.subItems.empty()) {
        return;
    }
    hotboxSubParent_ = parentIndex;
    hotboxHovered_ = parentIndex;
    hotboxSubHovered_ = -1;

    constexpr double kPi = 3.14159265358979323846;
    const double rad = static_cast<double>(parent.angleDeg) * kPi / 180.0;
    const double rawX = customOrigin ? customOrigin->x()
                                     : (hotboxCenter_.x() + std::cos(rad) * muv::kHotboxSubmenuOffsetPx);
    const double rawY = customOrigin ? customOrigin->y()
                                     : (hotboxCenter_.y() + std::sin(rad) * muv::kHotboxSubmenuOffsetPx);
    const double marginX = 140.0;
    const double marginY = 115.0;
    const double maxX = std::max(marginX, static_cast<double>(width()) - marginX);
    const double maxY = std::max(marginY, static_cast<double>(height()) - marginY);
    hotboxSubCenter_ = QPointF(std::max(marginX, std::min(maxX, rawX)),
                               std::max(marginY, std::min(maxY, rawY)));

    // 立即按当前光标位置刷新二级高亮（支持拐弯/外划手势一步到位）。
    std::vector<muv::RadialLeafSpec> leafSpecs;
    leafSpecs.reserve(parent.subItems.size());
    for (const HotboxSubItem& sub : parent.subItems) {
        muv::RadialLeafSpec s;
        s.angleDeg = sub.angleDeg;
        s.enabled = sub.enabled;
        leafSpecs.push_back(s);
    }
    hotboxSubHovered_ = muv::findRadialLeafHoveredIndex(
        hotboxCursor_.x() - hotboxSubCenter_.x(),
        hotboxCursor_.y() - hotboxSubCenter_.y(),
        leafSpecs.data(),
        leafSpecs.size());
    update();
}

void UVViewport::openHotbox(const QPointF& pos, Qt::KeyboardModifiers mods)
{
    if (!hotboxEnabled_) {
        return;
    }
    hotboxSubmenuTimer_.stop();
    hotboxActive_ = true;
    hotboxHovered_ = -1;
    hotboxSubParent_ = -1;
    hotboxSubHovered_ = -1;
    hotboxPendingSubParent_ = -1;
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    hotboxCursor_ = pos;
    hotboxLastMovePos_ = pos;
    hotboxMoveTimer_.restart();
    hotboxItems_.clear();
    hotboxLowerItems_.clear();
    hotboxLowerRect_ = {};
    hotboxLowerHovered_ = -1;
    hotboxLowerSubParent_ = -1;
    hotboxLowerSubHovered_ = -1;
    hotboxLowerSubRect_ = {};
    hotboxLowerScrollY_ = 0.0;

    if (hotboxScheme_ == muv::HotboxScheme::Original) {
        const muv::HotboxGroup group = muv::resolveHotboxGroup(
            (mods & Qt::AltModifier) != 0,
            (mods & Qt::ShiftModifier) != 0,
            (mods & Qt::ControlModifier) != 0);
        const std::size_t grpIdx = static_cast<std::size_t>(group);
        const muvui::CustomHotboxGroup& grp =
            originalHotboxConfig_.groups[grpIdx < originalHotboxConfig_.groups.size() ? grpIdx : 0];
        hotboxTitle_ = grp.title;
        hotboxItems_.reserve(grp.items.size());
        for (const muvui::CustomHotboxItem& s : grp.items) {
            HotboxItem item;
            item.angleDeg = s.angleDeg;
            item.label = s.label;
            item.actionId = s.actionId;
            item.enabled = true;
            if (!s.subItems.empty()) {
                item.subItems.reserve(s.subItems.size());
                for (const muvui::CustomHotboxLeaf& sl : s.subItems) {
                    HotboxSubItem sub;
                    sub.angleDeg = sl.angleDeg;
                    sub.label = sl.label;
                    sub.actionId = sl.actionId;
                    sub.enabled = !sl.actionId.isEmpty();
                    item.subItems.push_back(std::move(sub));
                }
            }
            hotboxItems_.push_back(std::move(item));
        }
    } else {
        const muv::RadialMenuSpec menu = muv::resolveMayaHotboxMenu(
            (mods & Qt::ShiftModifier) != 0,
            (mods & Qt::ControlModifier) != 0,
            currentMayaHotboxMode());
        hotboxTitle_ = QString::fromUtf8(menu.titleUtf8);
        hotboxItems_.reserve(menu.itemCount);
        for (std::size_t i = 0; i < menu.itemCount; ++i) {
            const muv::RadialItemSpec& s = menu.items[i];
            HotboxItem item;
            item.angleDeg = s.angleDeg;
            item.label = QString::fromUtf8(s.labelUtf8);
            item.actionId = s.actionId ? QString::fromLatin1(s.actionId) : QString();
            item.enabled = s.enabled;
            item.hint = s.hintUtf8 ? QString::fromUtf8(s.hintUtf8) : QString();
            if (s.hasSubmenu()) {
                item.subItems.reserve(s.subItemCount);
                for (std::size_t j = 0; j < s.subItemCount; ++j) {
                    const muv::RadialLeafSpec& ls = s.subItems[j];
                    HotboxSubItem sub;
                    sub.angleDeg = ls.angleDeg;
                    sub.label = QString::fromUtf8(ls.labelUtf8);
                    sub.actionId = ls.actionId ? QString::fromLatin1(ls.actionId) : QString();
                    sub.enabled = ls.enabled;
                    sub.hint = ls.hintUtf8 ? QString::fromUtf8(ls.hintUtf8) : QString();
                    item.subItems.push_back(sub);
                }
            }
            hotboxItems_.push_back(std::move(item));
        }
    }

    // 防止菜单贴近画布边缘被裁切（与参考实现相同的安全边距）。
    const double marginX = 155.0;
    const double marginY = 125.0;
    const double maxX = std::max(marginX, static_cast<double>(width()) - marginX);
    const double maxY = std::max(marginY, static_cast<double>(height()) - marginY);
    const double cx = std::max(marginX, std::min(maxX, pos.x()));
    const double cy = std::max(marginY, std::min(maxY, pos.y()));
    hotboxCenter_ = QPointF(cx, cy);
    if (hotboxScheme_ == muv::HotboxScheme::Maya2020 && (mods & Qt::ShiftModifier) != 0) {
        hotboxLowerItems_ = muv::mayaShiftLowerMenu(currentMayaHotboxMode());
        hotboxLowerRect_ = muv::computeListMenuRect(
            hotboxCenter_.x(), hotboxCenter_.y(),
            hotboxLowerItems_.data(), hotboxLowerItems_.size(),
            static_cast<double>(width()), static_cast<double>(height()));
    }
    update();
}

void UVViewport::updateHotboxHover(const QPointF& pos)
{
    const double stepDx = pos.x() - hotboxLastMovePos_.x();
    const double stepDy = pos.y() - hotboxLastMovePos_.y();
    const double elapsedMs = hotboxMoveTimer_.isValid()
                                 ? static_cast<double>(hotboxMoveTimer_.restart())
                                 : 0.0;
    hotboxLastMovePos_ = pos;
    hotboxCursor_ = pos;
    if (!hotboxActive_ || hotboxItems_.empty()) {
        hotboxHovered_ = -1;
        collapseHotboxSubmenu();
        return;
    }

    const double dx = pos.x() - hotboxCenter_.x();
    const double dy = pos.y() - hotboxCenter_.y();
    const double dist1 = std::sqrt(dx * dx + dy * dy);
    if (dist1 < muv::kHotboxCancelRadiusPx) {
        hotboxHovered_ = -1;
        collapseHotboxSubmenu();
        hotboxLowerHovered_ = -1;
        hotboxLowerSubParent_ = -1;
        hotboxLowerSubHovered_ = -1;
        hotboxLowerSubRect_ = {};
        return;
    }

    // 方案 2（Maya 2020）Shift+右键：检测固定列表菜单；若已展开二级径向菜单但光标离开其热区进入列表，则自动收起并切换。
    if (!hotboxLowerItems_.empty()) {
        const double vw = static_cast<double>(width());
        const double vh = static_cast<double>(height());
        hotboxLowerRect_ = muv::computeListMenuRect(
            hotboxCenter_.x(), hotboxCenter_.y(),
            hotboxLowerItems_.data(), hotboxLowerItems_.size(), vw, vh);
        const double fullH = muv::computeListMenuHeight(
            hotboxLowerItems_.data(), hotboxLowerItems_.size());
        hotboxLowerScrollY_ = muv::clampListMenuScrollY(
            hotboxLowerScrollY_, fullH, hotboxLowerRect_.h);

        const bool inLowerSub = (hotboxLowerSubParent_ >= 0
                                 && hotboxLowerSubParent_ < static_cast<int>(hotboxLowerItems_.size())
                                 && hotboxLowerSubRect_.contains(pos.x(), pos.y()));
        const bool inLowerMain = hotboxLowerRect_.contains(pos.x(), pos.y());
        if (inLowerSub || inLowerMain) {
            if (hotboxSubParent_ >= 0 && hotboxSubParent_ < static_cast<int>(hotboxItems_.size())) {
                const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)];
                std::vector<muv::RadialLeafSpec> leafSpecs;
                leafSpecs.reserve(parent.subItems.size());
                for (const HotboxSubItem& sub : parent.subItems) {
                    muv::RadialLeafSpec s;
                    s.angleDeg = sub.angleDeg;
                    s.enabled = sub.enabled;
                    leafSpecs.push_back(s);
                }
                const int subHit = muv::findRadialLeafHoveredIndex(
                    pos.x() - hotboxSubCenter_.x(),
                    pos.y() - hotboxSubCenter_.y(),
                    leafSpecs.data(),
                    leafSpecs.size());
                if (!muv::shouldKeepRadialSubmenuOnListHover(
                        hotboxSubCenter_.x(), hotboxSubCenter_.y(),
                        pos.x(), pos.y(), subHit)) {
                    collapseHotboxSubmenu();
                }
            }
            if (hotboxSubParent_ < 0) {
                if (inLowerSub) {
                    const muv::ListMenuItemSpec& parent =
                        hotboxLowerItems_[static_cast<std::size_t>(hotboxLowerSubParent_)];
                    hotboxLowerHovered_ = hotboxLowerSubParent_;
                    hotboxLowerSubHovered_ = muv::hitTestListMenu(
                        pos.x(), pos.y(), hotboxLowerSubRect_, parent.subItems, parent.subItemCount);
                } else {
                    double rowY = hotboxLowerRect_.y;
                    const int hit = muv::hitTestListMenu(
                        pos.x(), pos.y(), hotboxLowerRect_,
                        hotboxLowerItems_.data(), hotboxLowerItems_.size(), &rowY,
                        hotboxLowerScrollY_);
                    hotboxLowerHovered_ = hit;
                    if (hit >= 0 && hotboxLowerItems_[static_cast<std::size_t>(hit)].hasSubmenu()) {
                        const muv::ListMenuItemSpec& parent =
                            hotboxLowerItems_[static_cast<std::size_t>(hit)];
                        hotboxLowerSubParent_ = hit;
                        hotboxLowerSubHovered_ = -1;
                        hotboxLowerSubRect_ = muv::computeListSubmenuRect(
                            hotboxLowerRect_, rowY, parent.subItems, parent.subItemCount, vw, vh,
                            muv::kHotboxListSubWidthPx, hotboxCenter_.x(), hotboxCenter_.y());
                    } else {
                        hotboxLowerSubParent_ = -1;
                        hotboxLowerSubHovered_ = -1;
                        hotboxLowerSubRect_ = {};
                    }
                }
                hotboxHovered_ = -1;
                hotboxPendingSubParent_ = -1;
                hotboxSubmenuTimer_.stop();
                return;
            }
        }
    }
    hotboxLowerHovered_ = -1;
    hotboxLowerSubParent_ = -1;
    hotboxLowerSubHovered_ = -1;
    hotboxLowerSubRect_ = {};

    if (hotboxSubParent_ >= 0 && hotboxSubParent_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)];
        std::vector<muv::RadialLeafSpec> leafSpecs;
        leafSpecs.reserve(parent.subItems.size());
        for (const HotboxSubItem& sub : parent.subItems) {
            muv::RadialLeafSpec s;
            s.angleDeg = sub.angleDeg;
            s.enabled = sub.enabled;
            leafSpecs.push_back(s);
        }
        hotboxSubHovered_ = muv::findRadialLeafHoveredIndex(
            pos.x() - hotboxSubCenter_.x(),
            pos.y() - hotboxSubCenter_.y(),
            leafSpecs.data(),
            leafSpecs.size());
        return;
    }

    const bool headingToList = !hotboxLowerItems_.empty()
        && muv::isCursorHeadingTowardListMenu(
            hotboxCenter_.x(), hotboxCenter_.y(),
            pos.x(), pos.y(), hotboxLowerRect_);

    // Maya 风格 L 形/折线拐弯手势判定：
    // 若先前已沿某含子菜单的一级方向划出超过 kHotboxTurnArmDistPx，检测到明显拐弯即以拐点为原点立即展开二级菜单。
    if (!headingToList && hotboxTurnArmedParent_ >= 0
        && hotboxTurnArmedParent_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& armed = hotboxItems_[static_cast<std::size_t>(hotboxTurnArmedParent_)];
        if (armed.enabled && !armed.subItems.empty()) {
            const double peakDx = hotboxTurnPeak_.x() - hotboxCenter_.x();
            const double peakDy = hotboxTurnPeak_.y() - hotboxCenter_.y();
            if (muv::shouldExpandSubmenuByTurn(armed.angleDeg, peakDx, peakDy, dx, dy)) {
                const QPointF origin = hotboxTurnPeak_;
                expandHotboxSubmenu(hotboxTurnArmedParent_, &origin);
                return;
            }
        }
    }

    std::vector<muv::RadialItemSpec> specs;
    specs.reserve(hotboxItems_.size());
    static const muv::RadialLeafSpec kDummyLeaf{};
    for (const HotboxItem& item : hotboxItems_) {
        muv::RadialItemSpec s;
        s.angleDeg = item.angleDeg;
        s.enabled = item.enabled;
        if (!item.subItems.empty()) {
            s.subItems = &kDummyLeaf;
            s.subItemCount = item.subItems.size();
        }
        specs.push_back(s);
    }
    hotboxHovered_ = muv::findRadialHoveredIndex(dx, dy, specs.data(), specs.size());

    if (hotboxHovered_ >= 0 && hotboxHovered_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& hovered = hotboxItems_[static_cast<std::size_t>(hotboxHovered_)];
        if (hovered.enabled && !hovered.subItems.empty()) {
            constexpr double kPi = 3.14159265358979323846;
            const double rad = static_cast<double>(hovered.angleDeg) * kPi / 180.0;
            const double proj = dx * std::cos(rad) + dy * std::sin(rad);
            if (hotboxTurnArmedParent_ != hotboxHovered_) {
                if (proj >= muv::kHotboxTurnArmDistPx) {
                    hotboxTurnArmedParent_ = hotboxHovered_;
                    hotboxTurnPeak_ = pos;
                    hotboxTurnPeakProj_ = proj;
                } else {
                    hotboxTurnArmedParent_ = -1;
                    hotboxTurnPeakProj_ = 0.0;
                }
            } else if (proj > hotboxTurnPeakProj_) {
                hotboxTurnPeak_ = pos;
                hotboxTurnPeakProj_ = proj;
            }

            if (!headingToList
                && (muv::shouldExpandSubmenuByDistance(dx, dy, specs.data(), specs.size(), hotboxHovered_)
                    || muv::shouldExpandSubmenuByFlick(hovered.angleDeg, dx, dy, stepDx, stepDy, elapsedMs))) {
                expandHotboxSubmenu(hotboxHovered_, &pos);
            } else if (hotboxPendingSubParent_ != hotboxHovered_) {
                hotboxPendingSubParent_ = hotboxHovered_;
                hotboxSubmenuTimer_.start(muv::kHotboxSubmenuHoverMs);
            }
            return;
        }
    }
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    hotboxPendingSubParent_ = -1;
    hotboxSubmenuTimer_.stop();
}

void UVViewport::finishHotbox()
{
    hotboxSubmenuTimer_.stop();
    if (!hotboxActive_) {
        return;
    }
    QString action;
    if (!hotboxLowerItems_.empty()
        && (hotboxLowerHovered_ >= 0 || hotboxLowerSubHovered_ >= 0)) {
        const char* act = muv::resolveListMenuReleaseAction(
            true,
            hotboxLowerItems_.data(),
            hotboxLowerItems_.size(),
            hotboxLowerHovered_,
            hotboxLowerSubParent_,
            hotboxLowerSubHovered_);
        if (act && *act) {
            action = QString::fromLatin1(act);
        }
    } else if (hotboxSubParent_ >= 0 && hotboxSubParent_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)];
        if (hotboxSubHovered_ >= 0 && hotboxSubHovered_ < static_cast<int>(parent.subItems.size())) {
            const HotboxSubItem& leaf = parent.subItems[static_cast<std::size_t>(hotboxSubHovered_)];
            if (leaf.enabled && !leaf.actionId.isEmpty()) {
                action = leaf.actionId;
                if (hotboxScheme_ == muv::HotboxScheme::Maya2020 && action == QStringLiteral("mode_vertex")) {
                    if (leaf.label == QString::fromUtf8("到顶点")) {
                        mayaPreferVertexContext_ = true;
                    } else if (leaf.label == QString::fromUtf8("到 UV")) {
                        mayaPreferVertexContext_ = false;
                    }
                }
            }
        }
    } else if (hotboxHovered_ >= 0 && hotboxHovered_ < static_cast<int>(hotboxItems_.size())) {
        const HotboxItem& item = hotboxItems_[static_cast<std::size_t>(hotboxHovered_)];
        if (item.enabled && !item.actionId.isEmpty()) {
            action = item.actionId;
            if (hotboxScheme_ == muv::HotboxScheme::Maya2020 && action == QStringLiteral("mode_vertex")) {
                if (item.label == QString::fromUtf8("顶点")) {
                    mayaPreferVertexContext_ = true;
                } else if (item.label == QString::fromUtf8("UV")) {
                    mayaPreferVertexContext_ = false;
                }
            }
        }
    }
    hotboxActive_ = false;
    hotboxHovered_ = -1;
    hotboxSubParent_ = -1;
    hotboxSubHovered_ = -1;
    hotboxPendingSubParent_ = -1;
    hotboxTurnArmedParent_ = -1;
    hotboxTurnPeakProj_ = 0.0;
    hotboxTitle_.clear();
    hotboxItems_.clear();
    hotboxLowerItems_.clear();
    hotboxLowerRect_ = {};
    hotboxLowerHovered_ = -1;
    hotboxLowerSubParent_ = -1;
    hotboxLowerSubHovered_ = -1;
    hotboxLowerSubRect_ = {};
    hotboxLowerScrollY_ = 0.0;
    update();
    if (!action.isEmpty()) {
        emit hotboxActionRequested(action);
    }
}

void UVViewport::drawHotbox(QPainter& painter) const
{
    if (!hotboxActive_ || hotboxItems_.empty()) {
        return;
    }
    constexpr double kPi = 3.14159265358979323846;
    const QPointF center = hotboxCenter_;
    const double radius = 88.0;
    const bool subOpen = (hotboxSubParent_ >= 0 && hotboxSubParent_ < static_cast<int>(hotboxItems_.size()));

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    const QFont titleFont(QStringLiteral("Microsoft YaHei"), 8, QFont::Normal);
    const QFontMetricsF titleFm(titleFont);
    QFont itemFont(QStringLiteral("Microsoft YaHei"));
    itemFont.setPointSizeF(8.5);
    itemFont.setWeight(QFont::Normal);
    const QFontMetricsF fm(itemFont);
    QString activeHint;

    // 0) Maya 2020 Shift+右键 常规列表菜单（置于径向圆盘下方层级，确保极端小窗口不压住径向圆盘）
    const bool hasLowerMenu = !hotboxLowerItems_.empty() && !subOpen;
    if (hasLowerMenu) {
        painter.setOpacity(1.0);
        const muv::HotboxToggleState toggleState = hotboxToggleState();
        QFont listFont(QStringLiteral("Microsoft YaHei"));
        listFont.setPointSizeF(8.2);
        const QFontMetricsF listFm(listFont);

        auto drawListPanel = [&](const muv::HotboxRect& r,
                                 const muv::ListMenuItemSpec* items,
                                 std::size_t count,
                                 int hoveredIdx,
                                 int activeSubIdx,
                                 double scrollY) {
            if (!items || count == 0 || r.w <= 0.0 || r.h <= 0.0) {
                return;
            }
            const QRectF panelRect(r.x, r.y, r.w, r.h);
            // 极浅投影
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(0, 0, 0, 70));
            painter.drawRoundedRect(panelRect.translated(1.5, 2.0), 4.0, 4.0);
            // 统一 UVToolkit 暗色卡片底板与 1px 外框
            painter.setBrush(QColor(0x3A, 0x3A, 0x3A, 246));
            painter.setPen(QPen(QColor(0x26, 0x26, 0x26), 1.0));
            painter.drawRoundedRect(panelRect, 4.0, 4.0);

            const double fullH = muv::computeListMenuHeight(items, count);
            const bool clipped = (fullH > r.h + 0.5);

            painter.save();
            painter.setClipRect(panelRect.adjusted(1.0, 1.0, -1.0, -1.0));
            painter.setFont(listFont);
            double curY = r.y + muv::kHotboxListPadYPx - scrollY;
            for (std::size_t i = 0; i < count; ++i) {
                const muv::ListMenuItemSpec& it = items[i];
                if (it.isSeparator) {
                    const double lineY = std::floor(curY + muv::kHotboxListSepHeightPx * 0.5) + 0.5;
                    painter.setPen(QPen(QColor(0x4D, 0x4D, 0x4D), 1.0));
                    painter.drawLine(QPointF(r.x + 6.0, lineY), QPointF(r.x + r.w - 6.0, lineY));
                    curY += muv::kHotboxListSepHeightPx;
                    continue;
                }
                const QRectF rowRect(r.x + 1.0, curY, r.w - 2.0, muv::kHotboxListRowHeightPx);
                const bool hi = (static_cast<int>(i) == hoveredIdx || static_cast<int>(i) == activeSubIdx);
                if (hi) {
                    painter.setPen(Qt::NoPen);
                    painter.setBrush(it.enabled ? QColor(0x46, 0x7B, 0xA0) : QColor(0x42, 0x42, 0x42));
                    painter.drawRect(rowRect);
                    if (it.hintUtf8 && *it.hintUtf8) {
                        activeHint = QString::fromUtf8(it.hintUtf8);
                    }
                }
                // 左侧紧凑扁平勾选框（仅复选框条目绘制）
                if (it.isCheckable()) {
                    const bool checked = muv::resolveHotboxCheckState(it.checkKey, toggleState);
                    const QRectF boxRect(r.x + 7.0, curY + (muv::kHotboxListRowHeightPx - 10.0) * 0.5, 10.0, 10.0);
                    painter.setBrush(checked ? QColor(0x46, 0x7B, 0xA0) : QColor(0x2E, 0x2E, 0x2E));
                    painter.setPen(QPen(checked ? QColor(0x79, 0xA8, 0xC6) : QColor(0x5A, 0x5A, 0x5A), 1.0));
                    painter.drawRoundedRect(boxRect, 1.5, 1.5);
                    if (checked) {
                        painter.setPen(QPen(QColor(255, 255, 255), 1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                        const QPointF p1(boxRect.left() + 2.0, boxRect.center().y() + 0.2);
                        const QPointF p2(boxRect.left() + 4.2, boxRect.bottom() - 2.1);
                        const QPointF p3(boxRect.right() - 1.9, boxRect.top() + 2.2);
                        painter.drawLine(p1, p2);
                        painter.drawLine(p2, p3);
                    }
                }
                // 标签文字
                const QString label = QString::fromUtf8(it.labelUtf8);
                const double textLeft = r.x + 22.0;
                const double textRight = it.hasSubmenu() ? (r.x + r.w - 17.0) : (r.x + r.w - 7.0);
                const QRectF textRect(textLeft, curY, std::max(20.0, textRight - textLeft), muv::kHotboxListRowHeightPx);
                if (!it.enabled) {
                    painter.setPen(QColor(0x7A, 0x7A, 0x7A));
                } else if (hi) {
                    painter.setPen(QColor(0xFF, 0xFF, 0xFF));
                } else {
                    painter.setPen(QColor(0xE4, 0xE4, 0xE4));
                }
                painter.drawText(textRect, Qt::AlignVCenter | Qt::AlignLeft,
                                 listFm.elidedText(label, Qt::ElideRight, textRect.width()));
                // 二级子菜单右箭头
                if (it.hasSubmenu()) {
                    const QRectF arrowRect(r.x + r.w - 15.0, curY, 11.0, muv::kHotboxListRowHeightPx);
                    painter.setPen(hi ? QColor(0xFF, 0xFF, 0xFF) : QColor(0xB4, 0xB4, 0xB4));
                    painter.drawText(arrowRect, Qt::AlignCenter, QString::fromUtf8("▸"));
                }
                curY += muv::kHotboxListRowHeightPx;
            }
            painter.restore();

            if (clipped && fullH > 0.0) {
                const double trackX = r.x + r.w - 4.0;
                const double trackY = r.y + 4.0;
                const double trackH = std::max(8.0, r.h - 8.0);
                const double thumbH = std::max(14.0, trackH * (r.h / fullH));
                const double maxScroll = std::max(1.0, fullH - r.h);
                const double thumbY = trackY + (trackH - thumbH) * (scrollY / maxScroll);
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor(145, 160, 175, 165));
                painter.drawRect(QRectF(trackX, thumbY, 2.0, thumbH));
            }
        };

        drawListPanel(hotboxLowerRect_, hotboxLowerItems_.data(), hotboxLowerItems_.size(),
                      hotboxLowerHovered_, hotboxLowerSubParent_, hotboxLowerScrollY_);
        if (hotboxLowerSubParent_ >= 0
            && hotboxLowerSubParent_ < static_cast<int>(hotboxLowerItems_.size())) {
            const muv::ListMenuItemSpec& parent =
                hotboxLowerItems_[static_cast<std::size_t>(hotboxLowerSubParent_)];
            if (parent.hasSubmenu()) {
                drawListPanel(hotboxLowerSubRect_, parent.subItems, parent.subItemCount,
                              hotboxLowerSubHovered_, -1, 0.0);
            }
        }
    }

    if (subOpen) {
        painter.setOpacity(0.45);
    }

    // 1) 中心圆点：两套热盒统一极简小圆环（去掉大尺寸半透明底盘）
    painter.setPen(QPen(QColor(0x79, 0xA8, 0xC6), 1.5));
    painter.setBrush(QColor(0x27, 0x27, 0x27, 245));
    painter.drawEllipse(center, 7.0, 7.0);

    // 2) 一级放射引导线（1.2-1.5px 干净细线；二级展开时用细虚线连向二级圆心）
    if (!subOpen) {
        const bool hiEnabled = (hotboxHovered_ >= 0
                                && hotboxHovered_ < static_cast<int>(hotboxItems_.size())
                                && hotboxItems_[static_cast<std::size_t>(hotboxHovered_)].enabled);
        painter.setPen(hiEnabled ? QPen(QColor(0x79, 0xA8, 0xC6, 240), 1.5)
                                 : QPen(QColor(0x88, 0x88, 0x88, 200), 1.2));
        painter.drawLine(center, hotboxCursor_);
    } else {
        painter.setPen(QPen(QColor(0x88, 0x88, 0x88, 175), 1.2, Qt::DashLine));
        painter.drawLine(center, hotboxSubCenter_);
    }

    // 3) 一级顶部模式标签（极小号低对比度纯文字，去掉臃肿顶部大标题徽章）
    painter.setFont(titleFont);
    const double titleW = titleFm.horizontalAdvance(hotboxTitle_) + 12.0;
    const QRectF titleRect(center.x() - titleW * 0.5, center.y() - radius - 26.0, titleW, 16.0);
    painter.setPen(QColor(165, 168, 174, 185));
    painter.drawText(titleRect, Qt::AlignCenter, hotboxTitle_);

    auto isCutAction = [](const QString& actionId) -> bool {
        return actionId == QLatin1String("cut")
            || actionId == QLatin1String("cut_uvs")
            || actionId == QLatin1String("cut_by_angle")
            || actionId == QLatin1String("cut_by_sg")
            || actionId == QLatin1String("cut_by_mat")
            || actionId == QLatin1String("toggle_seam")
            || actionId == QLatin1String("auto_seams")
            || actionId == QLatin1String("smart_seam")
            || actionId == QLatin1String("split");
    };

    auto drawRadialButton = [&](double cx, double cy, const QString& text, const QString& actionId,
                                bool enabled, bool hi) {
        const double tw = fm.horizontalAdvance(text);
        const double bw = std::max(64.0, tw + 18.0);
        const double bh = 24.0;
        const double cornerR = 3.0;
        const QRectF rect(cx - bw * 0.5, cy - bh * 0.5, bw, bh);

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(0, 0, 0, 55));
        painter.drawRoundedRect(rect.translated(1.0, 1.0), cornerR, cornerR);

        if (!enabled) {
            painter.setBrush(QColor(0x36, 0x36, 0x36, 225));
            painter.setPen(QPen(QColor(0x2A, 0x2A, 0x2A), 1.0));
            painter.drawRoundedRect(rect, cornerR, cornerR);
            painter.setPen(QColor(0x7A, 0x7A, 0x7A));
            painter.drawText(rect, Qt::AlignCenter, text);
            return;
        }

        if (hi) {
            painter.setBrush(QColor(0x46, 0x7B, 0xA0));
            painter.setPen(QPen(QColor(0x79, 0xA8, 0xC6), 1.0));
        } else {
            painter.setBrush(QColor(0x4C, 0x4C, 0x4C, 240));
            painter.setPen(QPen(QColor(0x2A, 0x2A, 0x2A), 1.0));
        }
        painter.drawRoundedRect(rect, cornerR, cornerR);

        if (isCutAction(actionId)) {
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(0xD9, 0x77, 0x57));
            painter.drawRect(QRectF(rect.left() + 2.0, rect.top() + 1.0, rect.width() - 4.0, 2.0));
        }

        painter.setPen(hi ? QColor(0xFF, 0xFF, 0xFF) : QColor(0xE4, 0xE4, 0xE4));
        painter.drawText(rect, Qt::AlignCenter, text);
    };

    // 4) 一级方向菜单项（两套热盒统一紧凑扁平样式）
    painter.setFont(itemFont);
    for (int i = 0; i < static_cast<int>(hotboxItems_.size()); ++i) {
        const HotboxItem& item = hotboxItems_[static_cast<std::size_t>(i)];
        const double rad = static_cast<double>(item.angleDeg) * kPi / 180.0;
        const double ix = center.x() + std::cos(rad) * radius;
        const double iy = center.y() + std::sin(rad) * radius;
        const QString displayLabel = item.subItems.empty()
                                         ? item.label
                                         : (item.label + QString::fromUtf8(" ▸"));
        const bool hi = (i == hotboxHovered_);
        drawRadialButton(ix, iy, displayLabel, item.actionId, item.enabled, hi);
        if (hi && !subOpen && !item.hint.isEmpty()) {
            activeHint = item.hint;
        }
    }

    // 5) 二级径向子菜单（两套热盒统一风格）
    if (subOpen) {
        painter.setOpacity(1.0);
        const HotboxItem& parent = hotboxItems_[static_cast<std::size_t>(hotboxSubParent_)];
        const QPointF subCenter = hotboxSubCenter_;
        const double subRadius = 84.0;

        painter.setPen(QPen(QColor(0x79, 0xA8, 0xC6), 1.5));
        painter.setBrush(QColor(0x27, 0x27, 0x27, 245));
        painter.drawEllipse(subCenter, 6.0, 6.0);

        const bool subHiEnabled = (hotboxSubHovered_ >= 0
                                   && hotboxSubHovered_ < static_cast<int>(parent.subItems.size())
                                   && parent.subItems[static_cast<std::size_t>(hotboxSubHovered_)].enabled);
        painter.setPen(subHiEnabled ? QPen(QColor(0x79, 0xA8, 0xC6, 240), 1.5)
                                    : QPen(QColor(0x88, 0x88, 0x88, 200), 1.2));
        painter.drawLine(subCenter, hotboxCursor_);

        painter.setFont(itemFont);
        for (int j = 0; j < static_cast<int>(parent.subItems.size()); ++j) {
            const HotboxSubItem& leaf = parent.subItems[static_cast<std::size_t>(j)];
            const double rad = static_cast<double>(leaf.angleDeg) * kPi / 180.0;
            const double lx = subCenter.x() + std::cos(rad) * subRadius;
            const double ly = subCenter.y() + std::sin(rad) * subRadius;
            const bool hi = (j == hotboxSubHovered_);
            drawRadialButton(lx, ly, leaf.label, leaf.actionId, leaf.enabled, hi);
            if (hi && !leaf.hint.isEmpty()) {
                activeHint = leaf.hint;
            }
        }
    }

    // 6) 可选底部提示条（标注点/UV 合并或灰显未实现原因；有下方列表时置于标题上方避免遮挡）
    if (!activeHint.isEmpty()) {
        painter.setOpacity(1.0);
        painter.setFont(titleFont);
        const QPointF anchor = subOpen ? hotboxSubCenter_ : center;
        const double hintW = std::max(160.0, titleFm.horizontalAdvance(activeHint) + 22.0);
        const double hintY = hasLowerMenu ? std::max(6.0, titleRect.top() - 22.0)
                                          : (anchor.y() + radius + 22.0);
        const QRectF hintRect(anchor.x() - hintW * 0.5, hintY, hintW, 18.0);
        painter.setPen(QPen(QColor(0x26, 0x26, 0x26), 1.0));
        painter.setBrush(QColor(0x3A, 0x3A, 0x3A, 240));
        painter.drawRoundedRect(hintRect, 4.0, 4.0);
        painter.setPen(QColor(0xD8, 0xDC, 0xE2));
        painter.drawText(hintRect, Qt::AlignCenter, activeHint);
    }

    painter.restore();
}

// ---------------------------------------------------------------------------
// GL 初始化 / 资源
// ---------------------------------------------------------------------------

void UVViewport::initializeGL()
{
    if (!initializeOpenGLFunctions()) {
        glReady_ = false;
        qWarning() << "UVViewport: failed to initialize OpenGL 3.3 Core functions.";
        return;
    }
    glReady_ = true;

    gridProgram_ = buildProgram(kGridVertexShader, kGridFragmentShader, "grid");
    fillProgram_ = buildProgram(kFillVertexShader, kFillFragmentShader, "fill");
    wireProgram_ = buildProgram(kWireVertexShader, kWireFragmentShader, "wire");
    overlayProgram_ = buildProgram(kOverlayVertexShader, kOverlayFragmentShader, "overlay");

    glGenVertexArrays(1, &fillVao_);
    glGenVertexArrays(1, &edgeVao_);
    glGenVertexArrays(1, &seamVao_);
    glGenVertexArrays(1, &gridVao_);
    glGenVertexArrays(1, &overlayVao_);
    glGenBuffers(1, &posVbo_);
    glGenBuffers(1, &stateVbo_);
    glGenBuffers(1, &heatVbo_);
    glGenBuffers(1, &fillEbo_);
    glGenBuffers(1, &edgeEbo_);
    glGenBuffers(1, &seamEbo_);
    glGenBuffers(1, &overlayVbo_);

    setupVertexArrayObjects();

    // 覆盖层 VAO：vec2 位置 + vec4 颜色交错（6 floats / 顶点）
    glBindVertexArray(overlayVao_);
    glBindBuffer(GL_ARRAY_BUFFER, overlayVbo_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                          reinterpret_cast<const void*>(static_cast<std::uintptr_t>(2 * sizeof(float))));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    // 程序化棋盘格漫反射贴图（256×256，8×8 格）
    glGenTextures(1, &texture_);
    const muv::TextureImage img = muv::makeCheckerTexture(256, 8);
    if (texture_ != 0 && !img.empty()) {
        glBindTexture(GL_TEXTURE_2D, texture_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, img.width, img.height, 0, GL_RGBA, GL_UNSIGNED_BYTE,
                     img.rgba.data());
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    meshDirty_ = true;
    buffersBuilt_ = false;
    selectionBatchesDirty_ = true;
    stateVboDirty_ = false;
    heatDirty_ = true;
    if (!bgImage_.isNull()) {
        bgUploadPending_ = true;
    }
}

void UVViewport::setupVertexArrayObjects()
{
    // 三套 VAO 共享位置 VBO（location 0）与选区状态 VBO（location 1）；
    // 仅面填充 VAO 额外绑定热力 VBO（location 2）；各 VAO 绑定各自独立的 EBO。
    auto setup = [this](GLuint vao, GLuint ebo, bool withHeat) {
        glBindVertexArray(vao);
        glBindBuffer(GL_ARRAY_BUFFER, posVbo_);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
        glBindBuffer(GL_ARRAY_BUFFER, stateVbo_);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 1, GL_FLOAT, GL_FALSE, sizeof(float), nullptr);
        if (withHeat) {
            glBindBuffer(GL_ARRAY_BUFFER, heatVbo_);
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
        }
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
        glBindVertexArray(0);
    };
    setup(fillVao_, fillEbo_, true);
    setup(edgeVao_, edgeEbo_, false);
    setup(seamVao_, seamEbo_, false);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void UVViewport::releaseGLResources()
{
    if (texture_) glDeleteTextures(1, &texture_);
    if (bgTexture_) glDeleteTextures(1, &bgTexture_);
    if (bgOccupiedTex_) glDeleteTextures(1, &bgOccupiedTex_);
    bgTexture_ = 0;
    bgOccupiedTex_ = 0;
    bgOccupiedDirty_ = true;
    bgClearPending_ = false;
    if (!bgImage_.isNull()) {
        bgUploadPending_ = true;
    }
    if (checkerTexture_) glDeleteTextures(1, &checkerTexture_);
    checkerTexture_ = 0;
    checkerUploadPending_ = true;
    if (posVbo_) glDeleteBuffers(1, &posVbo_);
    if (stateVbo_) glDeleteBuffers(1, &stateVbo_);
    if (heatVbo_) glDeleteBuffers(1, &heatVbo_);
    if (fillEbo_) glDeleteBuffers(1, &fillEbo_);
    if (edgeEbo_) glDeleteBuffers(1, &edgeEbo_);
    if (seamEbo_) glDeleteBuffers(1, &seamEbo_);
    if (overlayVbo_) glDeleteBuffers(1, &overlayVbo_);
    if (fillVao_) glDeleteVertexArrays(1, &fillVao_);
    if (edgeVao_) glDeleteVertexArrays(1, &edgeVao_);
    if (seamVao_) glDeleteVertexArrays(1, &seamVao_);
    if (gridVao_) glDeleteVertexArrays(1, &gridVao_);
    if (overlayVao_) glDeleteVertexArrays(1, &overlayVao_);
    texture_ = 0;
    posVbo_ = stateVbo_ = heatVbo_ = 0;
    fillEbo_ = edgeEbo_ = seamEbo_ = 0;
    overlayVbo_ = 0;
    fillVao_ = edgeVao_ = seamVao_ = gridVao_ = overlayVao_ = 0;
    gridProgram_.reset();
    fillProgram_.reset();
    wireProgram_.reset();
    overlayProgram_.reset();
    buffers_ = muv::RenderBuffers{};
    vertexStates_.clear();
    heatData_.clear();
    overlayData_.clear();
    fillUnselectedCount_ = fillSelectedCount_ = 0;
    edgeUnselectedCount_ = edgeSelectedCount_ = 0;
    seamUnselectedCount_ = seamSelectedCount_ = 0;
    overlayVertexCount_ = 0;
    buffersBuilt_ = false;
    selectionBatchesDirty_ = true;
    stateVboDirty_ = false;
    glReady_ = false;
}

// ---------------------------------------------------------------------------
// 选区状态镜像 / 上传
// ---------------------------------------------------------------------------

std::vector<float> UVViewport::computeStateArray() const
{
    std::vector<float> states(mesh_ ? mesh_->uvs.size() : 0, 0.0f);
    if (!mesh_) {
        return states;
    }
    // 面 / 孤岛 / 边模式的选区高亮已改由分批 EBO + uSelOverride 统一着色，不再写入逐顶点状态 VBO，
    // 避免共用 UV 顶点的相邻未选中面 / 边出现插值渐变串色；仅顶点模式大选区回退保留原行为。
    const muv::Selection& sel = selection_;
    if (sel.mode == muv::SelMode::Vertex && sel.count() > kOverlayElementLimit) {
        const bool filterGhost = topology_.built() && !mesh_->faces.empty();
        for (std::size_t i = 0; i < std::min(sel.verts.size(), states.size()); ++i) {
            if (sel.verts[i]
                && (!filterGhost || topology_.vertexIsland(static_cast<std::uint32_t>(i)) != muv::kInvalidIndex)) {
                states[i] = 1.0f;
            }
        }
    }
    return states;
}

void UVViewport::rebuildSelectionBatches()
{
    selectionBatchesDirty_ = false;
    const muv::SelectionRenderBatches batches =
        muv::partitionRenderBuffersBySelection(buffers_, topology_, selection_);
    fillUnselectedCount_ = static_cast<int>(batches.fillUnselectedCount);
    fillSelectedCount_ = static_cast<int>(batches.fillSelectedCount);
    edgeUnselectedCount_ = static_cast<int>(batches.edgeUnselectedCount);
    edgeSelectedCount_ = static_cast<int>(batches.edgeSelectedCount);
    seamUnselectedCount_ = static_cast<int>(batches.seamUnselectedCount);
    seamSelectedCount_ = static_cast<int>(batches.seamSelectedCount);
    if (!glReady_) {
        return;
    }
    // 索引 EBO：必须在当前 GL 上下文（paintGL）下绑定对应 VAO 与 EBO 后上传
    auto uploadEbo = [this](GLuint vao, GLuint ebo, const std::vector<std::uint32_t>& indices) {
        glBindVertexArray(vao);
        glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
        glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(indices.size() * sizeof(std::uint32_t)),
                     indices.empty() ? nullptr : indices.data(),
                     GL_DYNAMIC_DRAW);
        glBindVertexArray(0);
    };
    uploadEbo(fillVao_, fillEbo_, batches.fillIndices);
    uploadEbo(edgeVao_, edgeEbo_, batches.edgeIndices);
    uploadEbo(seamVao_, seamEbo_, batches.seamIndices);
}

void UVViewport::uploadStateVbo()
{
    stateVboDirty_ = false;
    if (!glReady_) {
        return;
    }
    glBindBuffer(GL_ARRAY_BUFFER, stateVbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(vertexStates_.size() * sizeof(float)),
                 vertexStates_.empty() ? nullptr : vertexStates_.data(),
                 GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void UVViewport::refreshSelectionStates()
{
    // 选区变化通常发生在鼠标/场景事件回调（此时 QOpenGLWidget 未持有当前 GL 上下文）：
    // 仅更新 CPU 状态镜像并置脏，实际 EBO / stateVbo 上传推迟至下一帧 paintGL() 执行。
    selectionBatchesDirty_ = true;
    const std::vector<float> states = computeStateArray();
    if (!mesh_ || !buffersBuilt_ || buffers_.uvVertexCount() != states.size()) {
        vertexStates_ = states;
        return;
    }
    if (states != vertexStates_) {
        setVertexStates(states);
    } else {
        update();
    }
}

void UVViewport::notifySelectionChanged(bool fromUser)
{
    if (isolate_) {
        meshDirty_ = true; // 孤立模式下选区变化会改变可见孤岛，需重建渲染索引
    }
    refreshSelectionStates();
    if (fromUser && selection_ != lastCommittedSelection_) {
        const muv::Selection before = lastCommittedSelection_;
        lastCommittedSelection_ = selection_;
        if (historyEnabled_) {
            pushSelectionHistoryState();
        }
        if (selectionUndoHandler_) {
            selectionUndoHandler_(before, selection_);
        }
    }
    if (fromUser && selectionHandler_) {
        selectionHandler_(selection_.mode, selection_);
    }
    emit selectionChanged();
    update();
}

// ---------------------------------------------------------------------------
// 渲染数据重建与局部更新
// ---------------------------------------------------------------------------

void UVViewport::rebuildRenderData()
{
    meshDirty_ = false;
    posVboDirty_ = false;
    posDirtyFirst_ = (std::numeric_limits<std::uint32_t>::max)();
    posDirtyLast_ = 0;
    heatVboDirty_ = false;
    buffers_ = muv::RenderBuffers{};
    if (mesh_) {
        buffers_ = muv::buildRenderBuffers(*mesh_);
        appendMarkedSeamEdges();
    }
    applyIsolateFilter(); // 孤立模式：只保留选中孤岛的索引
    vertexStates_ = computeStateArray();
    buffersBuilt_ = true;
    // 热力缓冲始终分配并上传（即使当前不是热力模式）：面填充 VAO 的属性 2 始终启用，
    // 若 aHeat 对应的缓冲没有数据存储，部分驱动会在绘制时访问空缓冲并崩溃。
    heatData_.assign(buffers_.uvVertexCount() * 2, 0.0f);
    heatDirty_ = true;
    if (!glReady_) {
        rebuildSelectionBatches();
        return;
    }

    // 位置 VBO（GL_DYNAMIC_DRAW：拖拽期间走 glBufferSubData 局部更新）
    glBindBuffer(GL_ARRAY_BUFFER, posVbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(buffers_.vertexPositions.size() * sizeof(float)),
                 buffers_.vertexPositions.empty() ? nullptr : buffers_.vertexPositions.data(),
                 GL_DYNAMIC_DRAW);

    // 选区状态 VBO
    uploadStateVbo();

    rebuildSelectionBatches();

    uploadHeatData();
    if (isHeatMode()) {
        ensureHeatData();
    }
}

void UVViewport::ensureHeatData()
{
    const std::size_t uvN = buffers_.uvVertexCount();
    if (!heatDirty_ && heatData_.size() == uvN * 2) {
        return;
    }
    heatDirty_ = false;
    heatData_.assign(uvN * 2, 0.0f);
    if (mesh_ && uvN > 0) {
        if (shadeMode_ == ShadeMode::HeatTd) {
            // TD 偏差：x 通道写入 log2(孤岛密度 / 参考密度)，与面积拉伸同尺度 → 复用同一着色器分支。
            if (!topology_.built() || topology_.faceCount() != mesh_->faces.size()) {
                topology_.build(*mesh_);
            }
            const muv::TexelDensityHeat td =
                muv::computeTexelDensityHeat(*mesh_, topology_, tdTargetDensity_, tdTextureSize_);
            tdReferenceDensity_ = td.referenceDensity;
            tdUsedGlobalAverage_ = td.usedGlobalAverage;
            const std::size_t n = std::min(uvN, td.heat.size());
            for (std::size_t i = 0; i < n; ++i) {
                heatData_[i * 2] = td.heat[i];
            }
        } else {
            const muv::DistortionField field = muv::computeDistortion(*mesh_);
            const std::size_t n = std::min(uvN, std::min(field.areaHeat.size(), field.angleHeat.size()));
            for (std::size_t i = 0; i < n; ++i) {
                heatData_[i * 2] = field.areaHeat[i];
                heatData_[i * 2 + 1] = field.angleHeat[i];
            }
        }
    }
    if (glReady_) {
        if (QOpenGLContext::currentContext() != nullptr) {
            uploadHeatData();
            heatVboDirty_ = false;
        } else {
            heatVboDirty_ = true;
        }
    }
}

void UVViewport::uploadHeatData()
{
    glBindBuffer(GL_ARRAY_BUFFER, heatVbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(heatData_.size() * sizeof(float)),
                 heatData_.empty() ? nullptr : heatData_.data(),
                 GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

bool UVViewport::flushVertexRange(std::uint32_t first, std::uint32_t last)
{
    if (!glReady_ || buffers_.vertexPositions.empty() || first > last) {
        return false;
    }
    const std::uint32_t count = static_cast<std::uint32_t>(buffers_.uvVertexCount());
    if (first >= count) {
        return false;
    }
    if (last >= count) {
        last = count - 1;
    }
    if (QOpenGLContext::currentContext() == nullptr) {
        posDirtyFirst_ = std::min(posDirtyFirst_, first);
        posDirtyLast_ = std::max(posDirtyLast_, last);
        posVboDirty_ = true;
        return true;
    }
    const GLintptr offset = static_cast<GLintptr>(first) * static_cast<GLintptr>(2 * sizeof(float));
    const GLsizeiptr bytes = static_cast<GLsizeiptr>(last - first + 1) * static_cast<GLsizeiptr>(2 * sizeof(float));
    glBindBuffer(GL_ARRAY_BUFFER, posVbo_);
    glBufferSubData(GL_ARRAY_BUFFER, offset, bytes, &buffers_.vertexPositions[static_cast<std::size_t>(first) * 2]);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    return true;
}

void UVViewport::flushStateRange(std::uint32_t first, std::uint32_t last)
{
    if (!glReady_ || vertexStates_.empty() || first > last) {
        return;
    }
    const std::uint32_t count = static_cast<std::uint32_t>(vertexStates_.size());
    if (first >= count) {
        return;
    }
    if (last >= count) {
        last = count - 1;
    }
    const GLintptr offset = static_cast<GLintptr>(first) * static_cast<GLintptr>(sizeof(float));
    const GLsizeiptr bytes = static_cast<GLsizeiptr>(last - first + 1) * static_cast<GLsizeiptr>(sizeof(float));
    glBindBuffer(GL_ARRAY_BUFFER, stateVbo_);
    glBufferSubData(GL_ARRAY_BUFFER, offset, bytes, &vertexStates_[first]);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void UVViewport::updateUvVertices(const std::vector<std::uint32_t>& uvIndices)
{
    pickDirty_ = true;
    // 拖拽期间推迟多象限 UDIM 占用统计，松手提交时（endGizmoDrag）再统一刷新一次。
    if (showMultiTileBg_ && dragHandle_ == GizmoHandle::None) {
        bgOccupiedDirty_ = true;
    }
    if (!mesh_ || uvIndices.empty()) {
        return;
    }
    if (meshDirty_ || !buffersBuilt_ || buffers_.uvVertexCount() != mesh_->uvs.size()) {
        // 缓冲尚未建立或拓扑已变化：退回全量重建路径
        meshDirty_ = true;
        update();
        return;
    }
    const muv::VertexUpdate upd = muv::syncVertexPositions(buffers_, mesh_->uvs, uvIndices);
    if (!upd.changed) {
        return;
    }
    if (glReady_) {
        flushVertexRange(upd.first, upd.last);
        if (isHeatMode() && !suppressHeat_) {
            heatDirty_ = true;
            ensureHeatData(); // 热力场依赖全部相邻三角形，局部拖拽后整体重算并上传
        }
    } else {
        meshDirty_ = true;
    }
    update();
}

void UVViewport::setVertexStates(const std::vector<float>& states)
{
    const std::size_t n = buffers_.uvVertexCount();
    vertexStates_ = states;
    vertexStates_.resize(n, 0.0f);
    stateVboDirty_ = true;
    update();
}

void UVViewport::updateVertexStates(const std::vector<std::uint32_t>& uvIndices, const std::vector<float>& states)
{
    if (!glReady_ || vertexStates_.empty()) {
        return;
    }
    const std::size_t n = std::min(uvIndices.size(), states.size());
    bool any = false;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    for (std::size_t k = 0; k < n; ++k) {
        const std::uint32_t idx = uvIndices[k];
        if (idx >= vertexStates_.size() || vertexStates_[idx] == states[k]) {
            continue;
        }
        vertexStates_[idx] = states[k];
        if (!any) {
            any = true;
            first = last = idx;
        } else {
            first = std::min(first, idx);
            last = std::max(last, idx);
        }
    }
    if (!any) {
        return;
    }
    flushStateRange(first, last);
    update();
}

// ---------------------------------------------------------------------------
// 选择 / 交互 API
// ---------------------------------------------------------------------------

float UVViewport::pickToleranceWorld() const
{
    return kPickTolerancePx / std::max(camera_.pixelsPerUnit(), 1e-6f);
}

muv::Vec2 UVViewport::selectionPivot() const
{
    muv::Vec2 mn, mx;
    if (!selectionBounds(mn, mx)) {
        return muv::Vec2{0.0f, 0.0f};
    }
    const double minU = static_cast<double>(mn.u);
    const double maxU = static_cast<double>(mx.u);
    const double minV = static_cast<double>(mn.v);
    const double maxV = static_cast<double>(mx.v);
    return muv::Vec2{static_cast<float>(0.5 * (minU + maxU)),
                     static_cast<float>(0.5 * (minV + maxV))};
}

bool UVViewport::selectionBounds(muv::Vec2& outMin, muv::Vec2& outMax) const
{
    if (!mesh_ || mesh_->uvs.empty()) {
        return false;
    }
    // 拖拽热路径：直接返回维护好的当前选区包围盒，避免每帧分配 vector 与全选区扫描。
    if (dragHandle_ != GizmoHandle::None && dragCurBoxValid_) {
        outMin = dragCurBoxMin_;
        outMax = dragCurBoxMax_;
        return true;
    }
    const std::vector<std::uint32_t> verts = muv::selectedUvVertices(*mesh_, topology_, selection_);
    if (verts.empty()) {
        return false;
    }
    double minU = std::numeric_limits<double>::infinity();
    double maxU = -std::numeric_limits<double>::infinity();
    double minV = std::numeric_limits<double>::infinity();
    double maxV = -std::numeric_limits<double>::infinity();
    for (const std::uint32_t idx : verts) {
        if (idx < mesh_->uvs.size()) {
            const muv::Vec2& p = mesh_->uvs[idx];
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                continue;
            }
            minU = std::min(minU, static_cast<double>(p.u));
            maxU = std::max(maxU, static_cast<double>(p.u));
            minV = std::min(minV, static_cast<double>(p.v));
            maxV = std::max(maxV, static_cast<double>(p.v));
        }
    }
    if (!(maxU >= minU && maxV >= minV)) {
        return false;
    }
    outMin = muv::Vec2{static_cast<float>(minU), static_cast<float>(minV)};
    outMax = muv::Vec2{static_cast<float>(maxU), static_cast<float>(maxV)};
    return true;
}

bool UVViewport::unifiedBoxScreen(UnifiedBoxScreen& out) const
{
    muv::Vec2 mn, mx;
    if (!selectionBounds(mn, mx)) {
        return false;
    }
    const float wpx = static_cast<float>(width());
    const float hpx = static_cast<float>(height());
    const muv::Vec2 sMin = camera_.worldToScreen(mn, wpx, hpx);
    const muv::Vec2 sMax = camera_.worldToScreen(mx, wpx, hpx);
    const muv::Vec2 piv{0.5f * (mn.u + mx.u), 0.5f * (mn.v + mx.v)};
    const muv::Vec2 sPiv = camera_.worldToScreen(piv, wpx, hpx);
    const float pad = 6.0f;
    const float minHalf = 26.0f * gizmoScale_;
    out.cx = sPiv.u;
    out.cy = sPiv.v;
    out.left = std::min(sMin.u - pad, out.cx - minHalf);
    out.right = std::max(sMax.u + pad, out.cx + minHalf);
    out.top = std::min(sMax.v - pad, out.cy - minHalf);
    out.bottom = std::max(sMin.v + pad, out.cy + minHalf);
    return true;
}

void UVViewport::setEditable(bool editable)
{
    if (editable_ == editable) {
        return;
    }
    editable_ = editable;
    if (!editable_) {
        cancelInteraction();
        unsetCursor();
    }
    update();
}

void UVViewport::setSnapEnabled(bool on)
{
    snapEnabled_ = on;
    update();
}

void UVViewport::setSnapStep(float step)
{
    if (step > 0.0f) {
        snapStep_ = step;
        snapUseGridSubdiv_ = false;
    }
}

void UVViewport::setSnapUseGridSubdivisions(bool useGrid)
{
    snapUseGridSubdiv_ = useGrid;
}

float UVViewport::effectiveGridSnapStep() const
{
    if (snapUseGridSubdiv_ && gridSubdivisions_ > 0) {
        return 1.0f / static_cast<float>(gridSubdivisions_);
    }
    return snapStep_ > 0.0f ? snapStep_ : (gridSubdivisions_ > 0 ? 1.0f / static_cast<float>(gridSubdivisions_) : 0.05f);
}

void UVViewport::setSnapTargets(std::uint32_t mask)
{
    snapTargets_ = (mask & 0x1Fu);
}

void UVViewport::setSnapPixelResolution(int resolution)
{
    if (resolution > 0) {
        snapPixelRes_ = resolution;
    }
}

void UVViewport::setSelMode(muv::SelMode mode)
{
    if (selection_.mode == mode) {
        return;
    }
    if (mesh_ && !mesh_->uvs.empty()) {
        muv::convertSelection(*mesh_, topology_, selection_, mode);
    } else {
        selection_.mode = mode;
    }
    notifySelectionChanged(true);
}

void UVViewport::setSelModeIndex(int index)
{
    index = std::clamp(index, 0, 3);
    setSelMode(static_cast<muv::SelMode>(index));
}

void UVViewport::selectAll()
{
    if (!mesh_ || mesh_->uvs.empty()) {
        return;
    }
    muv::selectAll(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
}

void UVViewport::invertSelection()
{
    if (!mesh_ || mesh_->uvs.empty()) {
        return;
    }
    muv::invertSelection(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
}

void UVViewport::clearSelection()
{
    if (selection_.empty() && selection_.verts.empty()) {
        return;
    }
    muv::clearSelection(selection_);
    notifySelectionChanged(true);
}

bool UVViewport::selectAt(const muv::Vec2& world, int modifiers)
{
    if (!mesh_ || mesh_->uvs.empty() || topology_.faceCount() == 0) {
        return false;
    }
    ensurePickIndex();
    const bool ctrl = (modifiers & ModCtrl) != 0;
    const bool shift = (modifiers & ModShift) != 0;
    const float tol = pickToleranceWorld();
    muv::PickHit hit;
    switch (selection_.mode) {
    case muv::SelMode::Vertex:
        hit = pickIndex_.pickVertex(*mesh_, world, tol);
        break;
    case muv::SelMode::Edge:
        hit = pickIndex_.pickEdge(*mesh_, topology_, world, tol);
        break;
    case muv::SelMode::Face:
    case muv::SelMode::Island:
        hit = pickIndex_.pickFace(*mesh_, world);
        break;
    }
    if (!hit.hit) {
        if (!ctrl && !shift) {
            const bool had = !selection_.empty();
            muv::clearSelection(selection_);
            if (had) {
                notifySelectionChanged(true);
            }
        }
        return false;
    }

    auto toggleOrSet = [&](std::vector<std::uint8_t>& mask, std::uint32_t idx) {
        if (idx >= mask.size()) {
            return;
        }
        if (ctrl) {
            mask[idx] = mask[idx] ? 0 : 1;
        } else if (shift) {
            mask[idx] = 1;
        } else {
            std::fill(mask.begin(), mask.end(), static_cast<std::uint8_t>(0));
            mask[idx] = 1;
        }
    };

    switch (selection_.mode) {
    case muv::SelMode::Vertex:
        toggleOrSet(selection_.verts, hit.index);
        break;
    case muv::SelMode::Edge:
        toggleOrSet(selection_.edges, hit.index);
        break;
    case muv::SelMode::Face:
        toggleOrSet(selection_.faces, hit.index);
        break;
    case muv::SelMode::Island: {
        const std::vector<std::uint32_t> island = topology_.islandFaces(hit.index);
        if (island.empty()) {
            return false;
        }
        if (ctrl) {
            const bool on = selection_.faces.size() > hit.index ? (selection_.faces[hit.index] == 0) : true;
            for (const std::uint32_t f : island) {
                if (f < selection_.faces.size()) {
                    selection_.faces[f] = on ? 1 : 0;
                }
            }
        } else if (shift) {
            for (const std::uint32_t f : island) {
                if (f < selection_.faces.size()) {
                    selection_.faces[f] = 1;
                }
            }
        } else {
            std::fill(selection_.faces.begin(), selection_.faces.end(), static_cast<std::uint8_t>(0));
            for (const std::uint32_t f : island) {
                if (f < selection_.faces.size()) {
                    selection_.faces[f] = 1;
                }
            }
        }
        break;
    }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
    return true;
}

bool UVViewport::loopOrRingAt(const muv::Vec2& world, bool ring, bool add)
{
    if (!mesh_ || mesh_->uvs.empty() || topology_.edgeCount() == 0) {
        return false;
    }
    ensurePickIndex();
    if (selection_.mode != muv::SelMode::Edge) {
        muv::convertSelection(*mesh_, topology_, selection_, muv::SelMode::Edge);
    }
    const muv::PickHit hit = pickIndex_.pickEdge(*mesh_, topology_, world, pickToleranceWorld());
    if (!hit.hit) {
        return false;
    }
    const std::vector<std::uint32_t> ids = ring ? muv::edgeRing(topology_, hit.index) : muv::edgeLoop(topology_, hit.index);
    if (ids.empty()) {
        return false;
    }
    if (selection_.edges.size() != topology_.edgeCount()) {
        muv::resetSelection(*mesh_, topology_, selection_);
        selection_.mode = muv::SelMode::Edge;
    }
    if (!add) {
        std::fill(selection_.edges.begin(), selection_.edges.end(), static_cast<std::uint8_t>(0));
    }
    for (const std::uint32_t e : ids) {
        if (e < selection_.edges.size()) {
            selection_.edges[e] = 1;
        }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
    return true;
}

bool UVViewport::selectEdgeLoopAt(const muv::Vec2& world, int modifiers)
{
    if (!mesh_ || mesh_->uvs.empty() || topology_.edgeCount() == 0
        || selection_.mode != muv::SelMode::Edge) {
        return false;
    }
    ensurePickIndex();
    const muv::PickHit hit = pickIndex_.pickEdge(*mesh_, topology_, world, pickToleranceWorld());
    if (!hit.hit) {
        return false;
    }
    const std::vector<std::uint32_t> ids = muv::edgeLoop(topology_, hit.index);
    if (ids.empty()) {
        return false;
    }
    if (selection_.edges.size() != topology_.edgeCount()) {
        muv::resetSelection(*mesh_, topology_, selection_);
        selection_.mode = muv::SelMode::Edge;
    }
    const bool remove = (modifiers & ModCtrl) != 0;
    const bool add = !remove && (modifiers & ModShift) != 0;
    if (!add && !remove) {
        std::fill(selection_.edges.begin(), selection_.edges.end(), static_cast<std::uint8_t>(0));
    }
    const std::uint8_t val = remove ? 0 : 1;
    for (const std::uint32_t e : ids) {
        if (e < selection_.edges.size()) {
            selection_.edges[e] = val;
        }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
    return true;
}

bool UVViewport::selectIslandAt(const muv::Vec2& world, bool add)
{
    if (!mesh_ || mesh_->uvs.empty() || topology_.faceCount() == 0) {
        return false;
    }
    ensurePickIndex();
    std::uint32_t face = muv::kInvalidIndex;
    const float tol = pickToleranceWorld();
    if (selection_.mode == muv::SelMode::Vertex) {
        const muv::PickHit h = pickIndex_.pickVertex(*mesh_, world, tol);
        if (h.hit) {
            const std::vector<std::uint32_t> fs = topology_.vertexFaces(h.index);
            if (!fs.empty()) {
                face = fs.front();
            }
        }
    } else if (selection_.mode == muv::SelMode::Edge) {
        const muv::PickHit h = pickIndex_.pickEdge(*mesh_, topology_, world, tol);
        if (h.hit && !topology_.edge(h.index).faces.empty()) {
            face = topology_.edge(h.index).faces.front();
        }
    } else {
        const muv::PickHit h = pickIndex_.pickFace(*mesh_, world);
        if (h.hit) {
            face = h.index;
        }
    }
    if (face == muv::kInvalidIndex || face >= mesh_->faces.size()) {
        return false;
    }
    const std::vector<std::uint32_t> island = topology_.islandFaces(face);
    if (island.empty()) {
        return false;
    }

    // 先构造“整座孤岛”为面选区，再换算到当前模式
    muv::Selection src;
    src.mode = muv::SelMode::Face;
    muv::resetSelection(*mesh_, topology_, src);
    for (const std::uint32_t f : island) {
        if (f < src.faces.size()) {
            src.faces[f] = 1;
        }
    }
    muv::syncSelectionMasks(*mesh_, topology_, src);
    const muv::SelMode target =
        selection_.mode == muv::SelMode::Island ? muv::SelMode::Face : selection_.mode;
    if (target != muv::SelMode::Face) {
        muv::convertSelection(*mesh_, topology_, src, target);
    }

    // 按当前模式合并（add=false 先清空）
    if (!add) {
        muv::clearSelection(selection_);
    }
    const std::vector<std::uint8_t>* srcActive = nullptr;
    std::vector<std::uint8_t>* dstActive = nullptr;
    switch (selection_.mode) {
    case muv::SelMode::Vertex:
        srcActive = &src.verts;
        dstActive = &selection_.verts;
        break;
    case muv::SelMode::Edge:
        srcActive = &src.edges;
        dstActive = &selection_.edges;
        break;
    case muv::SelMode::Face:
    case muv::SelMode::Island:
        srcActive = &src.faces;
        dstActive = &selection_.faces;
        break;
    }
    if (srcActive && dstActive) {
        const std::size_t n = std::min(srcActive->size(), dstActive->size());
        for (std::size_t i = 0; i < n; ++i) {
            if ((*srcActive)[i]) {
                (*dstActive)[i] = 1;
            }
        }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
    return true;
}

int UVViewport::boxSelect(const muv::Rect2& region, int modifiers)
{
    if (!mesh_ || mesh_->uvs.empty()) {
        return 0;
    }
    ensurePickIndex();
    muv::Rect2 r;
    r.expand(region.min);
    r.expand(region.max);
    if (r.empty()) {
        return static_cast<int>(selection_.count());
    }
    const bool ctrl = (modifiers & ModCtrl) != 0;
    const bool shift = (modifiers & ModShift) != 0;

    auto applyIds = [&](std::vector<std::uint8_t>& mask, const std::vector<std::uint32_t>& ids) {
        if (!ctrl && !shift) {
            std::fill(mask.begin(), mask.end(), static_cast<std::uint8_t>(0));
        }
        for (const std::uint32_t id : ids) {
            if (id >= mask.size()) {
                continue;
            }
            if (ctrl) {
                mask[id] = mask[id] ? 0 : 1;
            } else {
                mask[id] = 1;
            }
        }
    };

    switch (selection_.mode) {
    case muv::SelMode::Vertex: {
        const std::vector<std::uint32_t> ids = pickIndex_.verticesInRect(*mesh_, r);
        applyIds(selection_.verts, ids);
        break;
    }
    case muv::SelMode::Edge: {
        const std::vector<std::uint32_t> ids = pickIndex_.edgesInRect(*mesh_, topology_, r);
        applyIds(selection_.edges, ids);
        break;
    }
    case muv::SelMode::Face: {
        const std::vector<std::uint32_t> ids = pickIndex_.facesInRect(*mesh_, r);
        applyIds(selection_.faces, ids);
        break;
    }
    case muv::SelMode::Island: {
        const std::vector<std::uint32_t> cand = pickIndex_.facesInRect(*mesh_, r);
        const std::size_t islandTotal = topology_.islandCount();
        std::vector<std::uint32_t> rep(islandTotal, muv::kInvalidIndex);
        for (const std::uint32_t f : cand) {
            const std::uint32_t isl = topology_.faceIsland(f);
            if (isl != muv::kInvalidIndex && isl < islandTotal && rep[isl] == muv::kInvalidIndex) {
                rep[isl] = f;
            }
        }
        if (!ctrl && !shift) {
            std::fill(selection_.faces.begin(), selection_.faces.end(), static_cast<std::uint8_t>(0));
        }
        for (std::size_t isl = 0; isl < rep.size(); ++isl) {
            if (rep[isl] == muv::kInvalidIndex) {
                continue;
            }
            const std::vector<std::uint32_t> faces = topology_.islandFaces(rep[isl]);
            if (ctrl) {
                bool allOn = true;
                for (const std::uint32_t f : faces) {
                    if (f >= selection_.faces.size() || !selection_.faces[f]) {
                        allOn = false;
                        break;
                    }
                }
                for (const std::uint32_t f : faces) {
                    if (f < selection_.faces.size()) {
                        selection_.faces[f] = allOn ? 0 : 1;
                    }
                }
            } else {
                for (const std::uint32_t f : faces) {
                    if (f < selection_.faces.size()) {
                        selection_.faces[f] = 1;
                    }
                }
            }
        }
        break;
    }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
    return static_cast<int>(selection_.count());
}

void UVViewport::applySceneSelection(muv::SelMode mode, const muv::Selection& selection)
{
    if (!mesh_) {
        return;
    }
    selection_.mode = mode;
    selection_.verts = selection.verts;
    selection_.verts.resize(mesh_->uvs.size(), 0);
    selection_.edges = selection.edges;
    selection_.edges.resize(topology_.edgeCount(), 0);
    selection_.faces = selection.faces;
    selection_.faces.resize(mesh_->faces.size(), 0);
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    lastCommittedSelection_ = selection_;
    refreshSelectionStates();
    emit selectionChanged();
    update();
}

void UVViewport::applyUndoSelection(const muv::Selection& selection)
{
    applySelectionFromHistory(selection);
}

int UVViewport::pinSelectedUvs()
{
    if (!mesh_ || busyComputing_) {
        return 0;
    }
    pinned_.resize(mesh_->uvs.size(), 0);
    const std::vector<std::uint32_t> uvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
    int n = 0;
    for (const std::uint32_t uv : uvs) {
        if (uv < pinned_.size() && !pinned_[uv]) {
            pinned_[uv] = 1;
            ++n;
        }
    }
    if (n > 0) {
        update();
        emit pinnedChanged();
        pushHistoryState();
    }
    return n;
}

int UVViewport::unpinSelectedUvs()
{
    if (!mesh_ || busyComputing_) {
        return 0;
    }
    pinned_.resize(mesh_->uvs.size(), 0);
    const std::vector<std::uint32_t> uvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
    int n = 0;
    for (const std::uint32_t uv : uvs) {
        if (uv < pinned_.size() && pinned_[uv]) {
            pinned_[uv] = 0;
            ++n;
        }
    }
    if (n > 0) {
        update();
        emit pinnedChanged();
        pushHistoryState();
    }
    return n;
}

int UVViewport::unpinAllUvs()
{
    if (busyComputing_) {
        return 0;
    }
    int n = 0;
    for (const std::uint8_t v : pinned_) {
        n += v ? 1 : 0;
    }
    if (n > 0) {
        std::fill(pinned_.begin(), pinned_.end(), 0);
        update();
        emit pinnedChanged();
        pushHistoryState();
    }
    return n;
}

int UVViewport::invertPinnedUvs()
{
    if (!mesh_ || busyComputing_) {
        return 0;
    }
    const muv::ToolResult r = muv::invertPinnedUvs(*mesh_, topology_, selection_, pinned_);
    if (r.ok && r.changed > 0) {
        update();
        emit pinnedChanged();
        pushHistoryState();
    }
    return r.ok ? r.changed : 0;
}

int UVViewport::pinnedCount() const
{
    int n = 0;
    for (const std::uint8_t v : pinned_) {
        n += v ? 1 : 0;
    }
    return n;
}

bool UVViewport::isPinned(std::uint32_t uv) const
{
    return uv < pinned_.size() && pinned_[uv] != 0;
}

int UVViewport::addPinnedUvs(const std::vector<std::uint32_t>& uvs)
{
    if (!mesh_) {
        return 0;
    }
    pinned_.resize(mesh_->uvs.size(), 0);
    int n = 0;
    for (const std::uint32_t uv : uvs) {
        if (uv < pinned_.size() && !pinned_[uv]) {
            pinned_[uv] = 1;
            ++n;
        }
    }
    if (n > 0) {
        update();
        emit pinnedChanged();
        syncCurrentHistoryState(); // keepPins 等工具提交后的追加钉住：并入刚提交的历史步，不单独计步
    }
    return n;
}

int UVViewport::setSelectedEdgeConstraint(muv::EdgeConstraintAxis axis)
{
    if (!mesh_ || busyComputing_ || axis == muv::EdgeConstraintAxis::None) {
        return 0;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const int changed = muvui::applySelectedEdgeConstraint(
        *mesh_, topology_, selection_, axis, edgeConstraints_);
    if (changed > 0) {
        update();
        pushHistoryState();
    }
    return changed;
}

int UVViewport::clearEdgeConstraints(bool* clearedAll)
{
    if (clearedAll) {
        *clearedAll = false;
    }
    if (!mesh_ || busyComputing_ || edgeConstraints_.empty()) {
        return 0;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const int removed = muvui::clearSelectedEdgeConstraints(
        *mesh_, topology_, selection_, edgeConstraints_, clearedAll);
    if (removed > 0) {
        update();
        pushHistoryState();
    }
    return removed;
}

muv::EdgeConstraintAxis UVViewport::edgeConstraintFor(std::uint32_t uvA, std::uint32_t uvB) const
{
    const std::uint64_t lo = uvA < uvB ? uvA : uvB;
    const std::uint64_t hi = uvA < uvB ? uvB : uvA;
    const auto it = edgeConstraints_.find((lo << 32) | hi);
    return it == edgeConstraints_.end() ? muv::EdgeConstraintAxis::None : it->second;
}

std::vector<muv::EdgeConstraint> UVViewport::collectEdgeConstraintsUv() const
{
    std::vector<muv::EdgeConstraint> out;
    if (!mesh_ || edgeConstraints_.empty()) {
        return out;
    }
    out.reserve(edgeConstraints_.size());
    for (const auto& kv : edgeConstraints_) {
        const std::uint32_t a = static_cast<std::uint32_t>(kv.first >> 32);
        const std::uint32_t b = static_cast<std::uint32_t>(kv.first & 0xFFFFFFFFu);
        if (a < mesh_->uvs.size() && b < mesh_->uvs.size() && a != b
            && kv.second != muv::EdgeConstraintAxis::None) {
            out.push_back(muv::EdgeConstraint{a, b, kv.second});
        }
    }
    return out;
}

std::vector<muv::EdgeConstraint> UVViewport::collectEdgeConstraints3d() const
{
    std::vector<muv::EdgeConstraint> out;
    if (!mesh_ || edgeConstraints_.empty()) {
        return out;
    }
    auto makeKey = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t {
        const std::uint64_t lo = a < b ? a : b;
        const std::uint64_t hi = a < b ? b : a;
        return (lo << 32) | hi;
    };
    std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis> map3d;
    for (const muv::Face& f : mesh_->faces) {
        if (f.cornerCount < 2 || f.firstCorner + f.cornerCount > mesh_->corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
            const muv::Corner& c0 = mesh_->corners[f.firstCorner + k];
            const muv::Corner& c1 = mesh_->corners[f.firstCorner + (k + 1) % f.cornerCount];
            const auto it = edgeConstraints_.find(makeKey(c0.uv, c1.uv));
            if (it != edgeConstraints_.end() && c0.vertex != c1.vertex) {
                map3d[makeKey(c0.vertex, c1.vertex)] = it->second;
            }
        }
    }
    out.reserve(map3d.size());
    for (const auto& kv : map3d) {
        out.push_back(muv::EdgeConstraint{
            static_cast<std::uint32_t>(kv.first >> 32),
            static_cast<std::uint32_t>(kv.first & 0xFFFFFFFFu),
            kv.second
        });
    }
    return out;
}

void UVViewport::restoreEdgeConstraintsFrom3d(const std::vector<muv::EdgeConstraint>& constraints3d)
{
    if (!mesh_ || constraints3d.empty()) {
        return;
    }
    auto makeKey = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t {
        const std::uint64_t lo = a < b ? a : b;
        const std::uint64_t hi = a < b ? b : a;
        return (lo << 32) | hi;
    };
    std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis> map3d;
    map3d.reserve(constraints3d.size() * 2);
    for (const muv::EdgeConstraint& c : constraints3d) {
        if (c.a != c.b && c.axis != muv::EdgeConstraintAxis::None) {
            map3d[makeKey(c.a, c.b)] = c.axis;
        }
    }
    edgeConstraints_.clear();
    for (const muv::Face& f : mesh_->faces) {
        if (f.cornerCount < 2 || f.firstCorner + f.cornerCount > mesh_->corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
            const muv::Corner& c0 = mesh_->corners[f.firstCorner + k];
            const muv::Corner& c1 = mesh_->corners[f.firstCorner + (k + 1) % f.cornerCount];
            if (c0.uv >= mesh_->uvs.size() || c1.uv >= mesh_->uvs.size() || c0.uv == c1.uv) {
                continue;
            }
            const auto it = map3d.find(makeKey(c0.vertex, c1.vertex));
            if (it != map3d.end()) {
                edgeConstraints_[makeKey(c0.uv, c1.uv)] = it->second;
            }
        }
    }
}

std::string UVViewport::exportUvMarkers() const
{
    if (!mesh_) {
        return std::string();
    }
    return muv::encodeUvMarkers(muv::collectUvMarkers(*mesh_, seams_, &pinned_));
}

void UVViewport::restoreUvMarkers(const std::string& encoded)
{
    if (!mesh_) {
        return;
    }
    muv::PersistedUvMarkers markers;
    if (!muv::decodeUvMarkers(encoded, markers) || markers.empty()) {
        return;
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    const std::size_t applied = muv::applyUvMarkers(*mesh_, seams_, markers, &pinned_);
    if (applied > 0) {
        meshDirty_ = true;
        update();
        emit seamChanged();
        emit pinnedChanged();
    }
}

void UVViewport::setTargetOverlay(const muv::TargetUvProfile& profile, bool visible)
{
    targetOverlay_ = profile;
    targetOverlayVisible_ = visible && !targetOverlay_.empty();
    update();
}

void UVViewport::clearTargetOverlay()
{
    targetOverlay_ = muv::TargetUvProfile{};
    targetOverlayVisible_ = false;
    update();
}

void UVViewport::setTargetOverlayVisible(bool on)
{
    if (targetOverlayVisible_ == on) {
        return;
    }
    targetOverlayVisible_ = on;
    update();
}

void UVViewport::setSoftSelection(bool on, float radius)
{
    softEnabled_ = on;
    softRadius_ = std::max(0.0f, radius);
    cancelInteraction();
    update();
}

std::pair<std::vector<std::uint32_t>, std::vector<float>> UVViewport::transformTargets() const
{
    std::pair<std::vector<std::uint32_t>, std::vector<float>> out;
    if (!mesh_) {
        return out;
    }
    const std::vector<std::uint32_t> base = muv::selectedUvVertices(*mesh_, topology_, selection_);
    const auto pinnedAt = [this](std::uint32_t i) { return i < pinned_.size() && pinned_[i] != 0; };
    const std::size_t nUv = mesh_->uvs.size();
    const bool softOk = softEnabled_ && softRadius_ > 0.0f && !base.empty()
                        && base.size() <= 2048 && nUv <= 200000 && base.size() * nUv <= 4000000;
    if (!softOk) {
        out.first.reserve(base.size());
        out.second.reserve(base.size());
        for (const std::uint32_t uv : base) {
            if (uv < nUv && !pinnedAt(uv)) {
                out.first.push_back(uv);
                out.second.push_back(1.0f);
            }
        }
        return out;
    }
    const float r2 = softRadius_ * softRadius_;
    for (std::uint32_t uv = 0; uv < nUv; ++uv) {
        if (pinnedAt(uv)) {
            continue;
        }
        float best = std::numeric_limits<float>::infinity();
        for (const std::uint32_t s : base) {
            if (s >= nUv) {
                continue;
            }
            const float du = mesh_->uvs[uv].u - mesh_->uvs[s].u;
            const float dv = mesh_->uvs[uv].v - mesh_->uvs[s].v;
            best = std::min(best, du * du + dv * dv);
            if (best <= 1e-12f) {
                break;
            }
        }
        if (best > r2) {
            continue;
        }
        const float t = std::sqrt(best) / softRadius_;
        const float w = (1.0f - t) * (1.0f - t);
        if (w > 0.001f) {
            out.first.push_back(uv);
            out.second.push_back(w);
        }
    }
    return out;
}

bool UVViewport::moveSelectionBy(const muv::Vec2& rawDelta, bool snap)
{
    if (!mesh_ || !editable_ || selection_.empty() || busyComputing_) {
        return false;
    }
    const auto targets = transformTargets();
    const std::vector<std::uint32_t>& indices = targets.first;
    if (indices.empty()) {
        return false;
    }
    const muv::Vec2 pivot = selectionPivot();
    const bool wholeShell = (selection_.mode == muv::SelMode::Island)
                            || muv::isWholeShellSelection(*mesh_, topology_, indices);
    muv::Vec2 delta = rawDelta;
    if (snap) {
        muv::SnapOptions opt;
        opt.targets = snapTargets_ != muv::SnapNone ? snapTargets_ : muv::SnapGrid;
        opt.gridStep = effectiveGridSnapStep();
        opt.pixelStep = 1.0f / static_cast<float>(std::max(1, snapPixelRes_));
        opt.maxDistance = std::max(pxToWorld(14.0f), 1e-4f);
        opt.selMode = selection_.mode;
        opt.rigidShellSnap = wholeShell;
        opt.baseUvs = &mesh_->uvs;
        delta = muv::computeSnapDelta(*mesh_, topology_, indices, pivot, rawDelta, opt).delta;
    }
    lastEditBefore_ = mesh_->uvs;
    for (std::size_t k = 0; k < indices.size(); ++k) {
        const std::uint32_t idx = indices[k];
        const float w = (snap && wholeShell) ? 1.0f : (k < targets.second.size() ? targets.second[k] : 1.0f);
        if (idx < mesh_->uvs.size()) {
            mesh_->uvs[idx] = lastEditBefore_[idx] + muv::Vec2{delta.u * w, delta.v * w};
        }
    }
    updateUvVertices(indices);
    bool changed = false;
    for (std::size_t i = 0; i < mesh_->uvs.size() && !changed; ++i) {
        if (mesh_->uvs[i] != lastEditBefore_[i]) {
            changed = true;
        }
    }
    if (changed) {
        bumpMeshRevision();
        lastEditAfter_ = mesh_->uvs;
        if (editHandler_) {
            editHandler_(lastEditBefore_, lastEditAfter_);
        }
        pushHistoryState();
    }
    emit editFinished(changed);
    update();
    return changed;
}

UVViewport::GizmoHandle UVViewport::gizmoHandleAtWorld(const muv::Vec2& world) const
{
    const muv::Vec2 sp = camera_.worldToScreen(world, static_cast<float>(width()), static_cast<float>(height()));
    const QPoint qp(static_cast<int>(std::lround(sp.u)), static_cast<int>(std::lround(sp.v)));
    return gizmoHandleAtScreen(qp);
}

UVViewport::GizmoHandle UVViewport::directTransformHandleAt(const muv::Vec2& world)
{
    if (busyComputing_ || !mesh_ || !editable_ || selection_.empty() || transformMode_ == TransformMode::Select) {
        return GizmoHandle::None;
    }
    ensurePickIndex();
    const float tol = pickToleranceWorld();
    const bool directUv = muv::canDirectTransformAt(*mesh_, topology_, pickIndex_, selection_, pinned_, world, tol);
    if (directUv) {
        return defaultTransformHandle();
    }
    // 统一变换框模式下，面/孤岛选区支持在变换框内部任意区域直接按下拖动平移（保留空白处框选与点/边模式空白框选）。
    if (transformMode_ == TransformMode::Unified && showTransformBox_
        && (selection_.mode == muv::SelMode::Face || selection_.mode == muv::SelMode::Island)) {
        bool anyMovable = pinned_.empty();
        if (!anyMovable) {
            for (std::size_t i = 0; i < selection_.verts.size(); ++i) {
                if (selection_.verts[i] && (i >= pinned_.size() || !pinned_[i])) {
                    anyMovable = true;
                    break;
                }
            }
        }
        UnifiedBoxScreen box;
        if (anyMovable && unifiedBoxScreen(box)) {
            const muv::Vec2 sp = camera_.worldToScreen(world, static_cast<float>(width()), static_cast<float>(height()));
            const muv::TransformBoxScreenRect rect{box.left, box.right, box.top, box.bottom, box.cx, box.cy};
            const muv::TransformBoxHandle resolved = muv::resolveUnifiedDragHandle(
                muv::TransformBoxHandle::None,
                false,
                muv::isPointInsideTransformBoxScreen(sp.u, sp.v, rect),
                selection_.mode,
                anyMovable);
            if (resolved != muv::TransformBoxHandle::None) {
                return static_cast<GizmoHandle>(static_cast<int>(resolved));
            }
        }
    }
    return GizmoHandle::None;
}

UVViewport::GizmoHandle UVViewport::defaultTransformHandle() const
{
    switch (transformMode_) {
    case TransformMode::Rotate: return GizmoHandle::Rotate;
    case TransformMode::Scale: return GizmoHandle::ScaleUniform;
    case TransformMode::Move:
    case TransformMode::Unified: return GizmoHandle::Center;
    default: return GizmoHandle::None;
    }
}

bool UVViewport::resolveImplicitTransformTarget(const muv::Vec2& world, muv::Selection* outTarget)
{
    if (busyComputing_ || !mesh_ || !editable_ || mesh_->uvs.empty()
        || transformMode_ == TransformMode::Select) {
        return false;
    }
    ensurePickIndex();
    const float tol = pickToleranceWorld();
    const muv::SelMode mode = selection_.mode;
    const bool rotateOrScale = transformMode_ == TransformMode::Rotate || transformMode_ == TransformMode::Scale;

    muv::ImplicitTransformTarget hit;
    if (!muv::findImplicitTransformTarget(*mesh_, topology_, pickIndex_, mode, pinned_, world, tol,
                                          rotateOrScale, outTarget ? &hit : nullptr)) {
        return false;
    }
    if (!outTarget) {
        return true;
    }

    muv::Selection target;
    muv::resetSelection(*mesh_, topology_, target);
    if (hit.kind == 'v') {
        target.mode = muv::SelMode::Vertex;
        target.verts[hit.index] = 1;
        muv::syncSelectionMasks(*mesh_, topology_, target);
    } else if (hit.kind == 'e') {
        target.mode = muv::SelMode::Edge;
        target.edges[hit.index] = 1;
        muv::syncSelectionMasks(*mesh_, topology_, target);
    } else {
        target.mode = (mode == muv::SelMode::Island) ? muv::SelMode::Island : muv::SelMode::Face;
        if (hit.kind == 'f') {
            target.faces[hit.index] = 1;
        } else {
            for (const std::uint32_t f : hit.islandFaces) {
                if (f < target.faces.size()) {
                    target.faces[f] = 1;
                }
            }
        }
        muv::syncSelectionMasks(*mesh_, topology_, target);
        if (target.mode != mode) {
            muv::convertSelection(*mesh_, topology_, target, mode);
        }
    }
    *outTarget = std::move(target);
    return true;
}

void UVViewport::applyImplicitTransformTarget(const muv::Selection& target, int modifiers)
{
    if (!mesh_ || target.mode != selection_.mode) {
        return;
    }
    if (selection_.verts.size() != mesh_->uvs.size() || selection_.edges.size() != topology_.edgeCount()
        || selection_.faces.size() != mesh_->faces.size()) {
        muv::resetSelection(*mesh_, topology_, selection_);
    }
    auto activeOf = [](muv::Selection& s) -> std::vector<std::uint8_t>& {
        switch (s.mode) {
        case muv::SelMode::Vertex: return s.verts;
        case muv::SelMode::Edge: return s.edges;
        case muv::SelMode::Face:
        case muv::SelMode::Island: return s.faces;
        }
        return s.verts;
    };
    muv::Selection targetCopy = target;
    std::vector<std::uint8_t>& dst = activeOf(selection_);
    const std::vector<std::uint8_t>& src = activeOf(targetCopy);
    const bool ctrl = (modifiers & ModCtrl) != 0;
    const bool shift = (modifiers & ModShift) != 0;
    if (!ctrl && !shift) {
        std::fill(dst.begin(), dst.end(), static_cast<std::uint8_t>(0));
    }
    const std::size_t n = std::min(dst.size(), src.size());
    if (ctrl) {
        bool allOn = true;
        for (std::size_t i = 0; i < n; ++i) {
            if (src[i] && !dst[i]) {
                allOn = false;
                break;
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (src[i]) {
                dst[i] = allOn ? 0 : 1;
            }
        }
    } else {
        for (std::size_t i = 0; i < n; ++i) {
            if (src[i]) {
                dst[i] = 1;
            }
        }
    }
    muv::syncSelectionMasks(*mesh_, topology_, selection_);
    notifySelectionChanged(true);
}

void UVViewport::setTransformMode(TransformMode mode)
{
    if (transformMode_ == mode) {
        return;
    }
    cancelInteraction();
    transformMode_ = mode;
    hoverHandle_ = GizmoHandle::None;
    unsetCursor();
    update();
}

void UVViewport::setTransformModeIndex(int index)
{
    setTransformMode(static_cast<TransformMode>(std::clamp(index, 0, 2)));
}

bool UVViewport::scaleSelectionBy(float factorU, float factorV)
{
    if (busyComputing_ || !mesh_ || !editable_ || selection_.empty() || !(factorU > 0.0f) || !(factorV > 0.0f)) {
        return false;
    }
    const auto targets = transformTargets();
    const std::vector<std::uint32_t>& indices = targets.first;
    if (indices.empty()) {
        return false;
    }
    const muv::Vec2 pivot = selectionPivot();
    const std::vector<muv::Vec2> before = mesh_->uvs;
    for (std::size_t k = 0; k < indices.size(); ++k) {
        const std::uint32_t idx = indices[k];
        const float w = k < targets.second.size() ? targets.second[k] : 1.0f;
        const float fu = 1.0f + (factorU - 1.0f) * w;
        const float fv = 1.0f + (factorV - 1.0f) * w;
        if (idx < before.size() && idx < mesh_->uvs.size()) {
            mesh_->uvs[idx] = muv::Vec2{pivot.u + (before[idx].u - pivot.u) * fu,
                                        pivot.v + (before[idx].v - pivot.v) * fv};
        }
    }
    updateUvVertices(indices);
    bool changed = false;
    for (std::size_t i = 0; i < before.size() && i < mesh_->uvs.size() && !changed; ++i) {
        if (before[i] != mesh_->uvs[i]) {
            changed = true;
        }
    }
    if (changed) {
        bumpMeshRevision();
        lastEditBefore_ = before;
        lastEditAfter_ = mesh_->uvs;
        if (editHandler_) {
            editHandler_(lastEditBefore_, lastEditAfter_);
        }
        pushHistoryState();
    }
    emit editFinished(changed);
    update();
    return changed;
}

bool UVViewport::rotateSelectionBy(float angleDeg)
{
    if (busyComputing_ || !mesh_ || !editable_ || mesh_->uvs.empty() || angleDeg == 0.0f) {
        return false;
    }
    std::vector<std::uint32_t> indices;
    std::vector<float> weights;
    muv::Vec2 pivot{0.5f, 0.5f};
    if (!selection_.empty()) {
        const auto targets = transformTargets();
        indices = targets.first;
        weights = targets.second;
        pivot = selectionPivot();
    } else {
        // 无选区时回退旋转全部未钉住 UV（与翻转 / 摆正工具行为一致）。
        indices.reserve(mesh_->uvs.size());
        weights.reserve(mesh_->uvs.size());
        double minU = std::numeric_limits<double>::infinity();
        double maxU = -std::numeric_limits<double>::infinity();
        double minV = std::numeric_limits<double>::infinity();
        double maxV = -std::numeric_limits<double>::infinity();
        for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(mesh_->uvs.size()); ++i) {
            if (i < pinned_.size() && pinned_[i]) {
                continue;
            }
            const muv::Vec2& p = mesh_->uvs[i];
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                continue;
            }
            indices.push_back(i);
            weights.push_back(1.0f);
            minU = std::min(minU, static_cast<double>(p.u));
            maxU = std::max(maxU, static_cast<double>(p.u));
            minV = std::min(minV, static_cast<double>(p.v));
            maxV = std::max(maxV, static_cast<double>(p.v));
        }
        if (maxU >= minU && maxV >= minV) {
            pivot = muv::Vec2{static_cast<float>(0.5 * (minU + maxU)),
                              static_cast<float>(0.5 * (minV + maxV))};
        }
    }
    if (indices.empty()) {
        return false;
    }
    auto trigDeg = [](double deg, double& c, double& s) {
        double norm = std::fmod(deg, 360.0);
        if (norm < 0.0) norm += 360.0;
        if (std::fabs(norm) < 1e-7 || std::fabs(norm - 360.0) < 1e-7) {
            c = 1.0; s = 0.0; return;
        }
        if (std::fabs(norm - 90.0) < 1e-7) {
            c = 0.0; s = 1.0; return;
        }
        if (std::fabs(norm - 180.0) < 1e-7) {
            c = -1.0; s = 0.0; return;
        }
        if (std::fabs(norm - 270.0) < 1e-7) {
            c = 0.0; s = -1.0; return;
        }
        const double rad = deg * 3.14159265358979323846 / 180.0;
        c = std::cos(rad);
        s = std::sin(rad);
    };
    const std::vector<muv::Vec2> before = mesh_->uvs;
    const double pivU = static_cast<double>(pivot.u);
    const double pivV = static_cast<double>(pivot.v);
    for (std::size_t k = 0; k < indices.size(); ++k) {
        const std::uint32_t idx = indices[k];
        const double w = static_cast<double>(k < weights.size() ? weights[k] : 1.0f);
        double c = 1.0;
        double s = 0.0;
        trigDeg(static_cast<double>(angleDeg) * w, c, s);
        if (idx < before.size() && idx < mesh_->uvs.size()) {
            const double du = static_cast<double>(before[idx].u) - pivU;
            const double dv = static_cast<double>(before[idx].v) - pivV;
            mesh_->uvs[idx] = muv::Vec2{static_cast<float>(pivU + du * c - dv * s),
                                        static_cast<float>(pivV + du * s + dv * c)};
        }
    }
    updateUvVertices(indices);
    bool changed = false;
    for (std::size_t i = 0; i < before.size() && i < mesh_->uvs.size() && !changed; ++i) {
        if (before[i] != mesh_->uvs[i]) {
            changed = true;
        }
    }
    if (changed) {
        bumpMeshRevision();
        lastEditBefore_ = before;
        lastEditAfter_ = mesh_->uvs;
        if (editHandler_) {
            editHandler_(lastEditBefore_, lastEditAfter_);
        }
        pushHistoryState();
    }
    emit editFinished(changed);
    update();
    return changed;
}

bool UVViewport::beginGizmoDrag(const muv::Vec2& world, int modifiers)
{
    (void)modifiers;
    if (busyComputing_ || !mesh_ || !editable_ || selection_.empty() || dragHandle_ != GizmoHandle::None
        || transformMode_ == TransformMode::Select) {
        return false;
    }
    GizmoHandle h = gizmoHandleAtWorld(world);
    if (h == GizmoHandle::None) {
        // 未点到操纵器手柄：按在选区内 / 变换框内部则直接使用当前模式的默认手柄（免点轴拖拽）。
        h = directTransformHandleAt(world);
    }
    if (h == GizmoHandle::None) {
        return false;
    }
    const auto targets = transformTargets();
    if (targets.first.empty()) {
        return false; // 选区全部被钉住
    }
    muv::Vec2 bmin{0.0f, 0.0f};
    muv::Vec2 bmax{0.0f, 0.0f};
    const bool hasBounds = selectionBounds(bmin, bmax);
    dragHandle_ = h;
    hoverHandle_ = h;
    dragStartWorld_ = world;
    dragBoxMin_ = bmin;
    dragBoxMax_ = bmax;
    dragCurBoxMin_ = bmin;
    dragCurBoxMax_ = bmax;
    dragCurBoxValid_ = hasBounds;
    dragPivot_ = hasBounds ? muv::Vec2{0.5f * (bmin.u + bmax.u), 0.5f * (bmin.v + bmax.v)}
                           : muv::Vec2{0.0f, 0.0f};
    // 单份全量基准快照（供撤销与吸附共用）+ 紧凑被拖顶点数组（拖拽循环顺序读取）
    lastEditBefore_ = mesh_->uvs;
    dragIndices_ = targets.first;
    dragWeights_ = targets.second;
    dragBaseSelectedUvs_.resize(dragIndices_.size());
    for (std::size_t k = 0; k < dragIndices_.size(); ++k) {
        const std::uint32_t idx = dragIndices_[k];
        dragBaseSelectedUvs_[k] = idx < lastEditBefore_.size() ? lastEditBefore_[idx] : muv::Vec2{0.0f, 0.0f};
    }
    dragSelectedUvs_ = muv::selectedUvVertices(*mesh_, topology_, selection_);
    dragWholeShell_ = (selection_.mode == muv::SelMode::Island)
                      || muv::isWholeShellSelection(*mesh_, topology_, dragIndices_);
    suppressHeat_ = true; // 拖拽期间延迟热力重算，结束时统一刷新
    livePreviewCoalesceTimer_.stop();
    livePreviewPending_ = false;
    livePreviewTimer_.invalidate();
    lastLivePreviewCostMs_ = 0;
    dragLivePreviewSent_ = false;
    update();
    return true;
}

void UVViewport::refreshDragCurrentBounds()
{
    if (!mesh_ || dragSelectedUvs_.empty()) {
        dragCurBoxValid_ = false;
        return;
    }
    double minU = std::numeric_limits<double>::infinity();
    double maxU = -std::numeric_limits<double>::infinity();
    double minV = std::numeric_limits<double>::infinity();
    double maxV = -std::numeric_limits<double>::infinity();
    const std::size_t n = mesh_->uvs.size();
    for (const std::uint32_t idx : dragSelectedUvs_) {
        if (idx < n) {
            const muv::Vec2& p = mesh_->uvs[idx];
            if (!std::isfinite(p.u) || !std::isfinite(p.v)) {
                continue;
            }
            minU = std::min(minU, static_cast<double>(p.u));
            maxU = std::max(maxU, static_cast<double>(p.u));
            minV = std::min(minV, static_cast<double>(p.v));
            maxV = std::max(maxV, static_cast<double>(p.v));
        }
    }
    if (maxU >= minU && maxV >= minV) {
        dragCurBoxMin_ = muv::Vec2{static_cast<float>(minU), static_cast<float>(minV)};
        dragCurBoxMax_ = muv::Vec2{static_cast<float>(maxU), static_cast<float>(maxV)};
        dragCurBoxValid_ = true;
    } else {
        dragCurBoxValid_ = false;
    }
}

void UVViewport::flushLivePreviewNow()
{
    if (!livePreviewPending_ || dragHandle_ == GizmoHandle::None || !livePreviewHandler_ || !mesh_ || !editable_) {
        livePreviewPending_ = false;
        return;
    }
    livePreviewPending_ = false;
    QElapsedTimer costTimer;
    costTimer.start();
    livePreviewHandler_(mesh_->uvs);
    lastLivePreviewCostMs_ = costTimer.elapsed();
    livePreviewTimer_.restart();
    dragLivePreviewSent_ = true;
}

void UVViewport::emitLivePreviewIfDue()
{
    if (!livePreviewHandler_ || !mesh_ || !editable_) {
        return;
    }
    livePreviewPending_ = true;
    if (livePreviewCoalesceTimer_.isActive()) {
        return;
    }
    // 基础节流 40ms；高面数下若 3D RedrawViews 耗时长则自适应退避（最高 250ms），并通过单次定时器合并到事件循环，
    // 确保 2D UV 视口 paintGL 不被同步 3D 视口重绘阻塞掉帧。
    const qint64 adaptiveIntervalMs = std::clamp<qint64>(lastLivePreviewCostMs_ * 2, 40, 250);
    const qint64 waitMs = livePreviewTimer_.isValid()
                              ? std::max<qint64>(0, adaptiveIntervalMs - livePreviewTimer_.elapsed())
                              : 0;
    livePreviewCoalesceTimer_.start(static_cast<int>(waitMs));
}

bool UVViewport::dragGizmoTo(const muv::Vec2& world, bool snap, bool constrain, bool emitLivePreview, bool ctrlUniform)
{
    if (dragHandle_ == GizmoHandle::None || !mesh_ || dragIndices_.empty()) {
        return false;
    }
    const muv::Vec2 pivot = dragPivot_;
    if (dragHandle_ == GizmoHandle::Rotate) {
        const float pxWorld = std::max(pxToWorld(1.0f), 1e-6f);
        const float startDxPx = (dragStartWorld_.u - pivot.u) / pxWorld;
        const float startDyPx = (dragStartWorld_.v - pivot.v) / pxWorld;
        float deg = 0.0f;
        if (std::sqrt(startDxPx * startDxPx + startDyPx * startDyPx) < kRotateMinLeverPx) {
            // 免点环直接拖选区内 / 贴近枢轴按下：力臂过短时改用水平位移线性旋转，避免角度抖动跳变。
            const float dxPx = (world.u - dragStartWorld_.u) / pxWorld;
            deg = dxPx * kRotateLinearDegPerPx;
        } else {
            const float a0 = std::atan2(dragStartWorld_.v - pivot.v, dragStartWorld_.u - pivot.u);
            const float a1 = std::atan2(world.v - pivot.v, world.u - pivot.u);
            deg = (a1 - a0) * 180.0f / 3.14159265358979323846f;
            if (deg > 180.0f) {
                deg -= 360.0f;
            } else if (deg < -180.0f) {
                deg += 360.0f;
            }
        }
        if (snap || constrain) {
            deg = std::round(deg / kRotateSnapStepDeg) * kRotateSnapStepDeg;
        }
        const double pivU = static_cast<double>(pivot.u);
        const double pivV = static_cast<double>(pivot.v);
        const bool uniformWeight = !softEnabled_;
        double cUniform = 1.0;
        double sUniform = 0.0;
        if (uniformWeight) {
            const double rad = static_cast<double>(deg) * 3.14159265358979323846 / 180.0;
            cUniform = std::cos(rad);
            sUniform = std::sin(rad);
        }
        for (std::size_t k = 0; k < dragIndices_.size(); ++k) {
            const std::uint32_t idx = dragIndices_[k];
            if (idx < mesh_->uvs.size() && k < dragBaseSelectedUvs_.size()) {
                double c = cUniform;
                double s = sUniform;
                if (!uniformWeight) {
                    const double w = static_cast<double>(k < dragWeights_.size() ? dragWeights_[k] : 1.0f);
                    const double rad = static_cast<double>(deg) * w * 3.14159265358979323846 / 180.0;
                    c = std::cos(rad);
                    s = std::sin(rad);
                }
                const double du = static_cast<double>(dragBaseSelectedUvs_[k].u) - pivU;
                const double dv = static_cast<double>(dragBaseSelectedUvs_[k].v) - pivV;
                mesh_->uvs[idx] = muv::Vec2{static_cast<float>(pivU + du * c - dv * s),
                                            static_cast<float>(pivV + du * s + dv * c)};
            }
        }
        refreshDragCurrentBounds();
        updateUvVertices(dragIndices_);
        if (emitLivePreview) {
            emitLivePreviewIfDue();
        }
        return true;
    }
    const auto policyHandle = static_cast<muv::TransformBoxHandle>(static_cast<int>(dragHandle_));
    if (muv::isAnyScaleHandle(policyHandle)) {
        const float armWorld = std::max(kGizmoLengthPx * gizmoScale_ * pxToWorld(1.0f), 1e-6f);
        const bool uniformScale = muv::isTransformBoxScaleHandle(policyHandle) ? (ctrlUniform || constrain) : constrain;
        const muv::TransformBoxScaleResult sc = muv::computeTransformBoxScale(
            policyHandle, dragBoxMin_, dragBoxMax_, dragStartWorld_, world, armWorld,
            uniformScale, snap, kScaleSnapStep, 0.01f);
        for (std::size_t k = 0; k < dragIndices_.size(); ++k) {
            const std::uint32_t idx = dragIndices_[k];
            const float w = k < dragWeights_.size() ? dragWeights_[k] : 1.0f;
            if (idx < mesh_->uvs.size() && k < dragBaseSelectedUvs_.size()) {
                mesh_->uvs[idx] = muv::applyTransformBoxScalePoint(dragBaseSelectedUvs_[k], sc, w);
            }
        }
        refreshDragCurrentBounds();
        updateUvVertices(dragIndices_);
        if (emitLivePreview) {
            emitLivePreviewIfDue();
        }
        return true;
    }
    muv::Vec2 raw = world - dragStartWorld_;
    bool lockU = (dragHandle_ == GizmoHandle::AxisU);
    bool lockV = (dragHandle_ == GizmoHandle::AxisV);
    if (!lockU && !lockV && constrain) {
        // Shift + 左键拖拽移动：锁定水平（U）或垂直（V）单一方向。
        if (std::fabs(raw.u) >= std::fabs(raw.v)) {
            lockU = true;
        } else {
            lockV = true;
        }
    }
    if (lockU) {
        raw.v = 0.0f;
    } else if (lockV) {
        raw.u = 0.0f;
    }
    const bool wholeShell = dragWholeShell_;
    muv::Vec2 delta = raw;
    if (snap) {
        muv::SnapOptions opt;
        opt.targets = snapTargets_ != muv::SnapNone ? snapTargets_ : muv::SnapGrid;
        opt.gridStep = effectiveGridSnapStep();
        opt.pixelStep = 1.0f / static_cast<float>(std::max(1, snapPixelRes_));
        opt.maxDistance = std::max(pxToWorld(14.0f), 1e-4f);
        opt.lockU = lockU;
        opt.lockV = lockV;
        opt.selMode = selection_.mode;
        opt.rigidShellSnap = wholeShell;
        opt.baseUvs = &lastEditBefore_;
        opt.hasReferencePoint = true;
        opt.referencePoint = dragStartWorld_;
        delta = muv::computeSnapDelta(*mesh_, topology_, dragIndices_, dragPivot_, raw, opt).delta;
    }
    for (std::size_t k = 0; k < dragIndices_.size(); ++k) {
        const std::uint32_t idx = dragIndices_[k];
        const float w = (snap && wholeShell) ? 1.0f : (k < dragWeights_.size() ? dragWeights_[k] : 1.0f);
        if (idx < mesh_->uvs.size() && k < dragBaseSelectedUvs_.size()) {
            mesh_->uvs[idx] = dragBaseSelectedUvs_[k] + muv::Vec2{delta.u * w, delta.v * w};
        }
    }
    if (!softEnabled_ && dragSelectedUvs_.size() == dragIndices_.size()) {
        dragCurBoxMin_ = dragBoxMin_ + delta;
        dragCurBoxMax_ = dragBoxMax_ + delta;
        dragCurBoxValid_ = true;
    } else {
        refreshDragCurrentBounds();
    }
    updateUvVertices(dragIndices_);
    if (emitLivePreview) {
        emitLivePreviewIfDue();
    }
    return true;
}

bool UVViewport::endGizmoDrag(const muv::Vec2& world, bool snap, bool constrain, bool ctrlUniform)
{
    if (dragHandle_ == GizmoHandle::None) {
        return false;
    }
    livePreviewCoalesceTimer_.stop();
    livePreviewPending_ = false;
    dragGizmoTo(world, snap, constrain, false, ctrlUniform);
    bool changed = mesh_ && mesh_->uvs.size() == lastEditBefore_.size();
    if (changed && mesh_) {
        changed = false;
        for (std::size_t i = 0; i < mesh_->uvs.size(); ++i) {
            if (mesh_->uvs[i] != lastEditBefore_[i]) {
                changed = true;
                break;
            }
        }
    }
    dragHandle_ = GizmoHandle::None;
    dragIndices_.clear();
    dragWeights_.clear();
    dragBaseSelectedUvs_.clear();
    dragSelectedUvs_.clear();
    dragCurBoxValid_ = false;
    dragWholeShell_ = false;
    suppressHeat_ = false;
    if (isHeatMode()) {
        heatDirty_ = true;
        ensureHeatData();
    }
    const bool hadLivePreview = dragLivePreviewSent_;
    dragLivePreviewSent_ = false;
    livePreviewTimer_.invalidate();
    lastLivePreviewCostMs_ = 0;
    if (changed && mesh_) {
        pickDirty_ = true;
        if (showMultiTileBg_) {
            bgOccupiedDirty_ = true;
        }
        bumpMeshRevision();
        lastEditAfter_ = mesh_->uvs;
        if (editHandler_) {
            editHandler_(lastEditBefore_, lastEditAfter_);
        }
        pushHistoryState();
    } else if (hadLivePreview && livePreviewHandler_ && !lastEditBefore_.empty()) {
        livePreviewHandler_(lastEditBefore_);
    }
    emit editFinished(changed);
    emit interactionEnded();
    update();
    return changed;
}

// ---------------------------------------------------------------------------
// 鼠标 / 键盘交互
// ---------------------------------------------------------------------------

int UVViewport::modifiersFromQt(Qt::KeyboardModifiers m) const
{
    int bits = ModNone;
    if (m & Qt::ControlModifier) bits |= ModCtrl;
    if (m & Qt::ShiftModifier) bits |= ModShift;
    if (m & Qt::AltModifier) bits |= ModAlt;
    return bits;
}

bool UVViewport::effectiveSnap(Qt::KeyboardModifiers m) const
{
    const bool ctrl = (m & Qt::ControlModifier) != 0;
    return snapEnabled_ ? !ctrl : ctrl;
}

bool UVViewport::effectiveDragSnap(Qt::KeyboardModifiers m, GizmoHandle handle) const
{
    // 统一变换框边中点 / 角点拖动时，Ctrl 专用于等比缩放，不再反转吸附开关。
    if (muv::isTransformBoxScaleHandle(static_cast<muv::TransformBoxHandle>(static_cast<int>(handle)))) {
        return snapEnabled_;
    }
    return effectiveSnap(m);
}

float UVViewport::pxToWorld(float px) const
{
    return px / std::max(camera_.pixelsPerUnit(), 1e-6f);
}

muv::Vec2 UVViewport::screenToWorld(const QPoint& pos) const
{
    return camera_.screenToWorld(muv::Vec2{static_cast<float>(pos.x()), static_cast<float>(pos.y())},
                                 static_cast<float>(width()), static_cast<float>(height()));
}

UVViewport::GizmoHandle UVViewport::gizmoHandleAtScreen(const QPoint& pos) const
{
    if (!mesh_ || !editable_ || selection_.empty() || transformMode_ == TransformMode::Select) {
        return GizmoHandle::None;
    }
    const bool unified = (transformMode_ == TransformMode::Unified);
    if (unified ? (!showTransformBox_ && !showGizmo_) : !showGizmo_) {
        return GizmoHandle::None;
    }
    const muv::Vec2 pivot = selectionPivot();
    const muv::Vec2 ps = camera_.worldToScreen(pivot, static_cast<float>(width()), static_cast<float>(height()));
    const float sx = static_cast<float>(pos.x());
    const float sy = static_cast<float>(pos.y());
    const float dx = sx - ps.u;
    const float dy = sy - ps.v;
    const float axisLen = kGizmoLengthPx * gizmoScale_;
    const float rotRadius = kGizmoRotateRadiusPx * gizmoScale_;

    if (unified) {
        UnifiedBoxScreen box;
        const bool hasBox = showTransformBox_ && unifiedBoxScreen(box);
        const muv::TransformBoxScreenRect rect{box.left, box.right, box.top, box.bottom, box.cx, box.cy};
        const muv::TransformBoxHandle hit = muv::hitTestUnifiedGizmoScreen(
            sx, sy, ps.u, ps.v, hasBox ? &rect : nullptr, gizmoScale_, axisLen, rotRadius, showGizmo_);
        return static_cast<GizmoHandle>(static_cast<int>(hit));
    }

    if (transformMode_ == TransformMode::Scale) {
        if (std::fabs(dx) <= 10.0f && std::fabs(dy) <= 10.0f) {
            return GizmoHandle::ScaleUniform;
        }
        const float len = axisLen + 10.0f;
        if (segmentDistance2D(sx, sy, ps.u + 8.0f, ps.v, ps.u + len, ps.v) <= 8.0f) {
            return GizmoHandle::ScaleU;
        }
        if (segmentDistance2D(sx, sy, ps.u, ps.v - 8.0f, ps.u, ps.v - len) <= 8.0f) {
            return GizmoHandle::ScaleV;
        }
        return GizmoHandle::None;
    }
    if (transformMode_ == TransformMode::Rotate) {
        const float r = std::sqrt(dx * dx + dy * dy);
        if (std::fabs(r - rotRadius) <= 9.0f) {
            return GizmoHandle::Rotate;
        }
        return GizmoHandle::None;
    }
    if (std::fabs(dx) <= 10.0f && std::fabs(dy) <= 10.0f) {
        return GizmoHandle::Center;
    }
    const float len = axisLen + 14.0f;
    if (segmentDistance2D(sx, sy, ps.u + 8.0f, ps.v, ps.u + len, ps.v) <= 6.5f) {
        return GizmoHandle::AxisU;
    }
    if (segmentDistance2D(sx, sy, ps.u, ps.v - 8.0f, ps.u, ps.v - len) <= 6.5f) {
        return GizmoHandle::AxisV;
    }
    return GizmoHandle::None;
}

void UVViewport::updateHover(const QPoint& pos)
{
    GizmoHandle h = gizmoHandleAtScreen(pos);
    bool implicit = false;
    if (h == GizmoHandle::None) {
        // 悬停在选区内：高亮当前模式默认手柄；悬停在未选中的 UV 上：仅切换光标提示可直接拖拽。
        const muv::Vec2 world = screenToWorld(pos);
        h = directTransformHandleAt(world);
        if (h == GizmoHandle::None) {
            implicit = resolveImplicitTransformTarget(world, nullptr);
        }
    }
    if (h == hoverHandle_ && implicit == hoverImplicit_) {
        return;
    }
    hoverHandle_ = h;
    hoverImplicit_ = implicit;
    const GizmoHandle cur = (h != GizmoHandle::None)
                                ? h
                                : (implicit ? defaultTransformHandle() : GizmoHandle::None);
    switch (cur) {
    case GizmoHandle::Center:
    case GizmoHandle::ScaleUniform:
        setCursor(Qt::SizeAllCursor);
        break;
    case GizmoHandle::AxisU:
    case GizmoHandle::ScaleU:
    case GizmoHandle::ScaleLeft:
    case GizmoHandle::ScaleRight:
        setCursor(Qt::SizeHorCursor);
        break;
    case GizmoHandle::AxisV:
    case GizmoHandle::ScaleV:
    case GizmoHandle::ScaleTop:
    case GizmoHandle::ScaleBottom:
        setCursor(Qt::SizeVerCursor);
        break;
    case GizmoHandle::ScaleCornerTL:
    case GizmoHandle::ScaleCornerBR:
        setCursor(Qt::SizeFDiagCursor);
        break;
    case GizmoHandle::ScaleCornerTR:
    case GizmoHandle::ScaleCornerBL:
        setCursor(Qt::SizeBDiagCursor);
        break;
    case GizmoHandle::Rotate:
        setCursor(Qt::CrossCursor);
        break;
    case GizmoHandle::None:
    default:
        unsetCursor();
        break;
    }
    update();
}

void UVViewport::mousePressEvent(QMouseEvent* e)
{
    // 热盒打开期间若收到非右键按下，先取消热盒避免菜单残留，再按常规处理本次点击。
    if (hotboxActive_ && e->button() != Qt::RightButton) {
        cancelHotbox();
    }
    if (e->button() == Qt::RightButton) {
        // 左键交互进行中（框选 / 操纵器拖拽）：忽略右键，避免热盒打断正在进行的编辑。
        if (pressPending_ || rubberActive_ || dragHandle_ != GizmoHandle::None) {
            e->accept();
            return;
        }
        if (hotboxActive_) {
            cancelHotbox();
        } else if (hotboxEnabled_) {
            openHotbox(e->pos(), e->modifiers());
        }
        e->accept();
        return;
    }
    if (e->button() == Qt::MiddleButton) {
        panning_ = true;
        lastMouse_ = e->pos();
        setCursor(Qt::ClosedHandCursor);
        e->accept();
        return;
    }
    if (e->button() == Qt::LeftButton) {
        const muv::Vec2 world = screenToWorld(e->pos());
        const int mods = modifiersFromQt(e->modifiers());
        if (selection_.mode == muv::SelMode::Edge && (mods & ModAlt) != 0 && editable_) {
            const bool ring = (mods & ModCtrl) != 0;
            const bool add = (mods & ModShift) != 0;
            loopOrRingAt(world, ring, add);
            e->accept();
            return;
        }
        // 按下时先不提交选择 / 操纵器拖拽：在任意位置（包括已有点/边/面上）拖动超过阈值后
        // 命中操纵器手柄则拖拽操纵器，否则拉框；松开时若未拖动才执行点选（可被 Ctrl/Shift 切换或累加）。
        pressPending_ = true;
        pressHandle_ = gizmoHandleAtWorld(world);
        if (pressHandle_ == GizmoHandle::None) {
            pressHandle_ = directTransformHandleAt(world); // 选区内免点轴拖拽（移动超阈值后才进入拖拽）
        }
        pressImplicit_ = pressHandle_ == GizmoHandle::None
                         && resolveImplicitTransformTarget(world, nullptr);
        pressMods_ = mods;
        pressWorld_ = world;
        rubberPending_ = false;
        rubberActive_ = false;
        pressPos_ = e->pos();
        rubberStartWorld_ = world;
        rubberCurrentWorld_ = world;
        e->accept();
        return;
    }
    emitCursorAt(e->pos());
    QOpenGLWidget::mousePressEvent(e);
}

void UVViewport::mouseMoveEvent(QMouseEvent* e)
{
    if (hotboxActive_) {
        updateHotboxHover(e->pos());
        emitCursorAt(e->pos());
        update();
        e->accept();
        return;
    }
    if (panning_ && (e->buttons() & Qt::MiddleButton)) {
        const QPoint delta = e->pos() - lastMouse_;
        lastMouse_ = e->pos();
        camera_.panByPixels(muv::Vec2{static_cast<float>(delta.x()), static_cast<float>(delta.y())});
        emit viewChanged();
        update();
    } else if (dragHandle_ != GizmoHandle::None) {
        const muv::Vec2 world = screenToWorld(e->pos());
        const bool ctrlUniform = (e->modifiers() & Qt::ControlModifier) != 0;
        dragGizmoTo(world, effectiveDragSnap(e->modifiers(), dragHandle_),
                    (e->modifiers() & Qt::ShiftModifier) != 0, true, ctrlUniform);
        e->accept();
    } else if (pressPending_ && (e->buttons() & Qt::LeftButton)) {
        if (!rubberActive_ && dragHandle_ == GizmoHandle::None
            && (e->pos() - pressPos_).manhattanLength() >= 4) {
            const bool shiftConstrain = (e->modifiers() & Qt::ShiftModifier) != 0;
            const bool ctrlUniform = (e->modifiers() & Qt::ControlModifier) != 0;
            if (pressHandle_ != GizmoHandle::None) {
                // 移动超过阈值才真正进入操纵器拖拽（原地松开仍按点选处理，避免吞掉 Ctrl 点击已选元素）
                pressHandle_ = GizmoHandle::None;
                pressImplicit_ = false;
                if (beginGizmoDrag(pressWorld_, pressMods_)) {
                    dragGizmoTo(screenToWorld(e->pos()), effectiveDragSnap(e->modifiers(), dragHandle_),
                                shiftConstrain, true, ctrlUniform);
                }
            } else if (pressImplicit_) {
                // 悬停 UV 直接拖拽：未点选也可用——先把光标下的目标并入当前选区，再按模式默认手柄拖拽。
                pressImplicit_ = false;
                muv::Selection target;
                bool started = false;
                if (resolveImplicitTransformTarget(pressWorld_, &target)) {
                    applyImplicitTransformTarget(target, pressMods_);
                    if (beginGizmoDrag(pressWorld_, pressMods_)) {
                        dragGizmoTo(screenToWorld(e->pos()), effectiveDragSnap(e->modifiers(), dragHandle_),
                                    shiftConstrain, true, ctrlUniform);
                        started = true;
                    }
                }
                if (!started) {
                    rubberActive_ = true;
                    rubberPending_ = true;
                }
            } else {
                rubberActive_ = true;
                rubberPending_ = true;
            }
        }
        if (rubberActive_) {
            rubberCurrentWorld_ = screenToWorld(e->pos());
            update();
        }
    } else if (e->buttons() == Qt::NoButton) {
        updateHover(e->pos());
    }
    emitCursorAt(e->pos());
    QOpenGLWidget::mouseMoveEvent(e);
}

void UVViewport::mouseReleaseEvent(QMouseEvent* e)
{
    if (e->button() == Qt::RightButton) {
        if (hotboxActive_) {
            updateHotboxHover(e->pos());
            finishHotbox();
            if (!hasFocus()) {
                setFocus(Qt::MouseFocusReason);
            }
        }
        e->accept();
        return;
    }
    if (e->button() == Qt::MiddleButton && panning_) {
        panning_ = false;
        unsetCursor();
        updateHover(e->pos());
        e->accept();
        return;
    }
    if (e->button() == Qt::LeftButton) {
        if (dragHandle_ != GizmoHandle::None) {
            const muv::Vec2 world = screenToWorld(e->pos());
            const bool ctrlUniform = (e->modifiers() & Qt::ControlModifier) != 0;
            pressPending_ = false;
            pressHandle_ = GizmoHandle::None;
            pressImplicit_ = false;
            endGizmoDrag(world, effectiveDragSnap(e->modifiers(), dragHandle_),
                         (e->modifiers() & Qt::ShiftModifier) != 0, ctrlUniform);
            updateHover(e->pos());
            e->accept();
            return;
        }
        if (pressPending_) {
            const muv::Vec2 world = screenToWorld(e->pos());
            pressPending_ = false;
            pressHandle_ = GizmoHandle::None;
            pressImplicit_ = false;
            rubberPending_ = false;
            if (rubberActive_) {
                rubberCurrentWorld_ = world;
                muv::Rect2 r;
                r.expand(rubberStartWorld_);
                r.expand(rubberCurrentWorld_);
                boxSelect(r, pressMods_);
            } else {
                selectAt(pressWorld_, pressMods_);
            }
            rubberActive_ = false;
            emit interactionEnded();
            update();
            e->accept();
            return;
        }
    }
    QOpenGLWidget::mouseReleaseEvent(e);
}

void UVViewport::mouseDoubleClickEvent(QMouseEvent* e)
{
    if (e->button() == Qt::RightButton) {
        if (!hotboxActive_ && hotboxEnabled_ && !pressPending_ && !rubberActive_
            && dragHandle_ == GizmoHandle::None) {
            openHotbox(e->pos(), e->modifiers());
        }
        e->accept();
        return;
    }
    if (e->button() == Qt::LeftButton && mesh_) {
        // 确保双击不残留按下/框选态，防止后续 mouseMove/mouseRelease 触发拖拽或覆盖刚选中的循环边。
        pressPending_ = false;
        pressHandle_ = GizmoHandle::None;
        pressImplicit_ = false;
        rubberPending_ = false;
        rubberActive_ = false;
        const int mods = modifiersFromQt(e->modifiers());
        const muv::Vec2 world = screenToWorld(e->pos());
        if (selection_.mode == muv::SelMode::Edge) {
            selectEdgeLoopAt(world, mods);
        } else {
            selectIslandAt(world, (mods & (ModShift | ModCtrl)) != 0);
        }
        e->accept();
        return;
    }
    QOpenGLWidget::mouseDoubleClickEvent(e);
}

void UVViewport::wheelEvent(QWheelEvent* e)
{
    const int delta = e->angleDelta().y();
    if (delta == 0) {
        QOpenGLWidget::wheelEvent(e);
        return;
    }
    if (hotboxActive_ && !hotboxLowerItems_.empty() && hotboxSubParent_ < 0) {
        const double fullH = muv::computeListMenuHeight(
            hotboxLowerItems_.data(), hotboxLowerItems_.size());
        if (fullH > hotboxLowerRect_.h + 0.5) {
            const double step = -static_cast<double>(delta) / 120.0
                                * (muv::kHotboxListRowHeightPx * 2.0);
            hotboxLowerScrollY_ = muv::clampListMenuScrollY(
                hotboxLowerScrollY_ + step, fullH, hotboxLowerRect_.h);
            updateHotboxHover(hotboxCursor_);
            update();
            e->accept();
            return;
        }
    }
    const float steps = static_cast<float>(delta) / 120.0f;
    const float factor = std::pow(1.15f, steps);
    const QPoint p = e->pos();
    camera_.zoomAtScreen(muv::Vec2{static_cast<float>(p.x()), static_cast<float>(p.y())},
                         factor, static_cast<float>(width()), static_cast<float>(height()));
    emit viewChanged();
    update();
    emitCursorAt(p);
    e->accept();
}

void UVViewport::keyPressEvent(QKeyEvent* e)
{
    // 热盒打开时 Esc 只取消热盒，不清空选区。
    if (hotboxActive_ && e->key() == Qt::Key_Escape) {
        cancelHotbox();
        e->accept();
        return;
    }
    const bool ctrl = (e->modifiers() & Qt::ControlModifier) != 0;
    switch (e->key()) {
    case Qt::Key_F:
        frameAll();
        e->accept();
        return;
    case Qt::Key_1:
        setSelModeIndex(0);
        e->accept();
        return;
    case Qt::Key_2:
        setSelModeIndex(1);
        e->accept();
        return;
    case Qt::Key_3:
        setSelModeIndex(2);
        e->accept();
        return;
    case Qt::Key_4:
        setSelModeIndex(3);
        e->accept();
        return;
    case Qt::Key_A:
        if (ctrl) {
            selectAll();
            e->accept();
            return;
        }
        break;
    case Qt::Key_I:
        if (ctrl) {
            invertSelection();
            e->accept();
            return;
        }
        break;
    case Qt::Key_Z:
        if (ctrl) {
            if (e->modifiers() & Qt::ShiftModifier) {
                emit redoRequested();
            } else {
                emit undoRequested();
            }
            e->accept();
            return;
        }
        if (!(e->modifiers() & (Qt::ShiftModifier | Qt::AltModifier | Qt::MetaModifier))) {
            frameSelectionOrAll();
            e->accept();
            return;
        }
        break;
    case Qt::Key_Y:
        if (ctrl) {
            emit redoRequested();
            e->accept();
            return;
        }
        break;
    case Qt::Key_Escape:
        clearSelection();
        e->accept();
        return;
    default:
        break;
    }
    QOpenGLWidget::keyPressEvent(e);
}

void UVViewport::keyReleaseEvent(QKeyEvent* e)
{
    // 热盒激活期间吞掉 Alt 释放事件，防止 QMenuBar 把「Alt+右键」误判为单独按 Alt
    // 而抢走焦点并取消热盒（导致先松 Alt 再松右键时动作不执行）。
    if (hotboxActive_ && (e->key() == Qt::Key_Alt || e->key() == Qt::Key_AltGr)) {
        e->accept();
        return;
    }
    QOpenGLWidget::keyReleaseEvent(e);
}

void UVViewport::leaveEvent(QEvent* e)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    emit cursorUvChanged(nan, nan);
    QOpenGLWidget::leaveEvent(e);
}

void UVViewport::contextMenuEvent(QContextMenuEvent* e)
{
    // 热盒开启时吞掉系统右键菜单，保证右键只触发径向热盒；关闭后恢复默认行为。
    if (hotboxEnabled_) {
        e->accept();
        return;
    }
    QOpenGLWidget::contextMenuEvent(e);
}

void UVViewport::focusOutEvent(QFocusEvent* e)
{
    if (hotboxActive_ && muv::shouldCancelHotboxOnFocusOut(e->reason() == Qt::MenuBarFocusReason)) {
        cancelHotbox();
    }
    QOpenGLWidget::focusOutEvent(e);
}

void UVViewport::hideEvent(QHideEvent* e)
{
    if (hotboxActive_) {
        cancelHotbox();
    }
    QOpenGLWidget::hideEvent(e);
}

// ---------------------------------------------------------------------------
// 绘制
// ---------------------------------------------------------------------------

float UVViewport::minorGridSpacing() const
{
    const float pxPerUnit = camera_.pixelsPerUnit();
    const float raw = 14.0f / std::max(pxPerUnit, 1e-6f); // 期望约 14 像素一格
    const float e = std::floor(std::log10(raw));
    const float base = raw / std::pow(10.0f, e);
    float m = 10.0f;
    if (base < 1.5f) m = 1.0f;
    else if (base < 3.5f) m = 2.0f;
    else if (base < 7.5f) m = 5.0f;
    return m * std::pow(10.0f, e);
}

void UVViewport::uploadBackgroundTexture()
{
    if (!glReady_) {
        return;
    }
    if (bgClearPending_) {
        if (bgTexture_) {
            glDeleteTextures(1, &bgTexture_);
            bgTexture_ = 0;
        }
        bgClearPending_ = false;
    }
    if (!bgUploadPending_ || bgImage_.isNull()) {
        return;
    }
    if (bgTexture_ == 0) {
        glGenTextures(1, &bgTexture_);
    }
    if (bgTexture_ == 0) {
        bgUploadPending_ = false;
        return;
    }
    glBindTexture(GL_TEXTURE_2D, bgTexture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, bgImage_.width(), bgImage_.height(), 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, bgImage_.constBits());
    // 图集按象限索引取样：不使用 mipmap（避免相邻象限在高层级串色），并钳制到边缘。
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    bgUploadPending_ = false;
}

void UVViewport::uploadBackgroundOccupancyTexture()
{
    if (!glReady_ || !showMultiTileBg_ || !bgOccupiedDirty_ || dragHandle_ != GizmoHandle::None) {
        return;
    }
    bgOccupiedDirty_ = false;
    std::vector<muv::UdimTileCoord> tiles;
    if (mesh_) {
        tiles = muv::collectOccupiedUdimTiles(*mesh_);
    }
    if (tiles.empty()) {
        bgOccMinU_ = 0;
        bgOccMinV_ = 0;
        bgOccW_ = 1;
        bgOccH_ = 1;
        std::uint8_t zero = 0;
        if (bgOccupiedTex_ == 0) {
            glGenTextures(1, &bgOccupiedTex_);
        }
        if (bgOccupiedTex_ != 0) {
            glBindTexture(GL_TEXTURE_2D, bgOccupiedTex_);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, 1, 1, 0, GL_RED, GL_UNSIGNED_BYTE, &zero);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glBindTexture(GL_TEXTURE_2D, 0);
        }
        return;
    }
    int minU = tiles.front().iu;
    int maxU = tiles.front().iu;
    int minV = tiles.front().iv;
    int maxV = tiles.front().iv;
    for (const auto& t : tiles) {
        minU = std::min(minU, t.iu);
        maxU = std::max(maxU, t.iu);
        minV = std::min(minV, t.iv);
        maxV = std::max(maxV, t.iv);
    }
    // 限制遮罩纹理最大跨度为 128x128，防止极端越界 UV 分配过大纹理。
    if (maxU - minU >= 128) {
        minU = -64;
        maxU = 63;
    }
    if (maxV - minV >= 128) {
        minV = -64;
        maxV = 63;
    }
    bgOccMinU_ = minU;
    bgOccMinV_ = minV;
    bgOccW_ = std::max(1, maxU - minU + 1);
    bgOccH_ = std::max(1, maxV - minV + 1);
    std::vector<std::uint8_t> mask(static_cast<std::size_t>(bgOccW_) * static_cast<std::size_t>(bgOccH_), 0);
    for (const auto& t : tiles) {
        if (t.iu >= minU && t.iu <= maxU && t.iv >= minV && t.iv <= maxV) {
            const std::size_t idx = static_cast<std::size_t>(t.iv - minV) * static_cast<std::size_t>(bgOccW_)
                                  + static_cast<std::size_t>(t.iu - minU);
            mask[idx] = 255;
        }
    }
    if (bgOccupiedTex_ == 0) {
        glGenTextures(1, &bgOccupiedTex_);
    }
    if (bgOccupiedTex_ != 0) {
        glBindTexture(GL_TEXTURE_2D, bgOccupiedTex_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, bgOccW_, bgOccH_, 0, GL_RED, GL_UNSIGNED_BYTE, mask.data());
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
    }
}

void UVViewport::uploadCheckerTexture()
{
    if (!glReady_) {
        return;
    }
    if (!checkerUploadPending_ && checkerTexture_ != 0) {
        return;
    }
    if (checkerImage_.isNull()) {
        checkerImage_ = renderCheckerTile(checkerCells_, checkerStyle_);
    }
    if (checkerImage_.isNull()) {
        checkerUploadPending_ = false;
        return;
    }
    const QImage rgba = checkerImage_.convertToFormat(QImage::Format_RGBA8888);
    if (rgba.isNull()) {
        checkerUploadPending_ = false;
        return;
    }
    if (checkerTexture_ == 0) {
        glGenTextures(1, &checkerTexture_);
    }
    if (checkerTexture_ == 0) {
        checkerUploadPending_ = false;
        return;
    }
    glBindTexture(GL_TEXTURE_2D, checkerTexture_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, rgba.width(), rgba.height(), 0, GL_RGBA, GL_UNSIGNED_BYTE,
                 rgba.constBits());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glBindTexture(GL_TEXTURE_2D, 0);
    checkerUploadPending_ = false;
}

void UVViewport::drawGrid(const QVector4D& view)
{
    if (!gridProgram_) {
        return;
    }
    // 背景贴图 / 棋盘格贴图可能在未持有 GL 上下文时生成：绘制前（上下文已 current）补上传 / 清理。
    uploadBackgroundTexture();
    uploadBackgroundOccupancyTexture();
    uploadCheckerTexture();
    const bool useBg = bgEnabled_ && bgTexture_ != 0;
    const bool useChecker = showChecker_ && checkerTexture_ != 0;
    const bool useMultiTile = useBg && showMultiTileBg_ && bgOccupiedTex_ != 0;
    gridProgram_->bind();
    gridProgram_->setUniformValue("uView", view);
    const int subdiv = std::min(1024, std::max(16, gridSubdivisions_));
    const float minor = 1.0f / static_cast<float>(subdiv);
    const float major = minor * (subdiv >= 64 ? 8.0f : 4.0f);
    gridProgram_->setUniformValue("uMinor", minor);
    gridProgram_->setUniformValue("uMajor", major);
    gridProgram_->setUniformValue("uGrid", showGrid_ ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uChecker", useChecker ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uCheckerCells", static_cast<float>(checkerCells_));
    gridProgram_->setUniformValue("uCheckerStrength", checkerStrength_);
    gridProgram_->setUniformValue("uCheckerTilingU", checkerTilingU_);
    gridProgram_->setUniformValue("uCheckerTilingV", checkerTilingV_);
    gridProgram_->setUniformValue("uDim", dimBackground_ ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uBg", useBg ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uBgOpacity", 0.72f);
    gridProgram_->setUniformValue("uBgRepeat",
                                  useBg && bgMode_ == BackgroundMode::RepeatAll ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uBgTilesU", static_cast<float>(std::max(1, bgTilesU_)));
    gridProgram_->setUniformValue("uBgTilesV", static_cast<float>(std::max(1, bgTilesV_)));
    gridProgram_->setUniformValue("uBgInset", bgInset_);
    gridProgram_->setUniformValue("uBgMultiTile", useMultiTile ? 1.0f : 0.0f);
    gridProgram_->setUniformValue("uBgOccBounds",
                                  QVector4D(static_cast<float>(bgOccMinU_), static_cast<float>(bgOccMinV_),
                                            static_cast<float>(std::max(1, bgOccW_)),
                                            static_cast<float>(std::max(1, bgOccH_))));
    // 即使不启用背景贴图也绑定一张有效纹理，避免采样器未绑定导致渲染异常。
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, useMultiTile ? bgOccupiedTex_ : texture_);
    gridProgram_->setUniformValue("uBgOccTex", 2);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, useChecker ? checkerTexture_ : texture_);
    gridProgram_->setUniformValue("uCheckerTex", 1);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, useBg ? bgTexture_ : texture_);
    gridProgram_->setUniformValue("uBgTex", 0);
    // 全屏三角形由 gl_VertexID 生成，不读取任何顶点属性，绑定空 VAO 即可满足 Core Profile 要求
    glBindVertexArray(gridVao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glBindVertexArray(0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, 0);
    glActiveTexture(GL_TEXTURE0);
    gridProgram_->release();
}

void UVViewport::drawFaces(const QVector4D& view)
{
    const int total = fillUnselectedCount_ + fillSelectedCount_;
    if (!fillProgram_ || !showFaces_ || total <= 0) {
        return;
    }
    fillProgram_->bind();
    fillProgram_->setUniformValue("uView", view);
    fillProgram_->setUniformValue("uMode", static_cast<int>(shadeMode_));
    // 正面半透明蓝 (70, 125, 200, 75)
    fillProgram_->setUniformValue("uColor", QVector4D(0.275f, 0.490f, 0.784f, 0.30f));

    if (shadeMode_ == ShadeMode::Texture) {
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, texture_);
        fillProgram_->setUniformValue("uTex", 0);
    } else if (isHeatMode() && !suppressHeat_) {
        ensureHeatData();
    }

    glDisable(GL_CULL_FACE);
    glBindVertexArray(fillVao_);
    if (selection_.mode == muv::SelMode::Vertex) {
        // 顶点模式沿用 stateVbo_（>kOverlayElementLimit 回退路径），保持既有行为不变
        fillProgram_->setUniformValue("uSelOverride", -1.0f);
        glDrawElements(GL_TRIANGLES, total, GL_UNSIGNED_INT, nullptr);
    } else {
        if (fillUnselectedCount_ > 0) {
            fillProgram_->setUniformValue("uSelOverride", 0.0f);
            glDrawElements(GL_TRIANGLES, fillUnselectedCount_, GL_UNSIGNED_INT, nullptr);
        }
        if (fillSelectedCount_ > 0) {
            fillProgram_->setUniformValue("uSelOverride", 1.0f);
            const auto offset = reinterpret_cast<const void*>(
                static_cast<std::uintptr_t>(fillUnselectedCount_) * sizeof(std::uint32_t));
            glDrawElements(GL_TRIANGLES, fillSelectedCount_, GL_UNSIGNED_INT, offset);
        }
    }
    glBindVertexArray(0);

    if (shadeMode_ == ShadeMode::Texture) {
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    fillProgram_->release();
}

void UVViewport::drawWire(const QVector4D& view)
{
    if (!wireProgram_ || !showWire_) {
        return;
    }
    const int edgeTotal = edgeUnselectedCount_ + edgeSelectedCount_;
    const int seamTotal = seamUnselectedCount_ + seamSelectedCount_;
    if (edgeTotal <= 0 && seamTotal <= 0) {
        return;
    }
    wireProgram_->bind();
    wireProgram_->setUniformValue("uView", view);
    // 选中高亮橙红 #FF6633
    wireProgram_->setUniformValue("uHighlight", QVector4D(1.0f, 0.40f, 0.20f, 1.0f));

    auto drawEdgeBatches = [this](GLuint vao, int unselCount, int selCount, const QVector4D& baseColor) {
        const int total = unselCount + selCount;
        if (total <= 0) {
            return;
        }
        wireProgram_->setUniformValue("uColor", baseColor);
        glBindVertexArray(vao);
        if (selection_.mode == muv::SelMode::Vertex) {
            wireProgram_->setUniformValue("uSelOverride", -1.0f);
            glDrawElements(GL_LINES, total, GL_UNSIGNED_INT, nullptr);
        } else {
            if (unselCount > 0) {
                wireProgram_->setUniformValue("uSelOverride", 0.0f);
                glDrawElements(GL_LINES, unselCount, GL_UNSIGNED_INT, nullptr);
            }
            if (selCount > 0) {
                wireProgram_->setUniformValue("uSelOverride", 1.0f);
                const auto offset = reinterpret_cast<const void*>(
                    static_cast<std::uintptr_t>(unselCount) * sizeof(std::uint32_t));
                glDrawElements(GL_LINES, selCount, GL_UNSIGNED_INT, offset);
            }
        }
        glBindVertexArray(0);
    };

    // 普通 UV 线框 #CCCCCC
    drawEdgeBatches(edgeVao_, edgeUnselectedCount_, edgeSelectedCount_,
                    QVector4D(0.80f, 0.80f, 0.80f, 0.92f));
    // 接缝边亮绿色 #66FF66
    drawEdgeBatches(seamVao_, seamUnselectedCount_, seamSelectedCount_,
                    QVector4D(0.40f, 1.0f, 0.40f, 1.0f));
    wireProgram_->release();
}

void UVViewport::buildOverlay()
{
    overlayData_.clear();
    overlayVertexCount_ = 0;
    if (!mesh_ || mesh_->uvs.empty()) {
        return;
    }
    const float pxW = pxToWorld(1.0f); // 1 逻辑像素对应的世界长度
    overlayData_.reserve(1024 * 6);

    auto pushVertex = [&](const muv::Vec2& p, const Rgba& c) {
        overlayData_.push_back(p.u);
        overlayData_.push_back(p.v);
        overlayData_.push_back(c.r);
        overlayData_.push_back(c.g);
        overlayData_.push_back(c.b);
        overlayData_.push_back(c.a);
    };
    auto pushTri = [&](const muv::Vec2& a, const muv::Vec2& b, const muv::Vec2& c, const Rgba& col) {
        pushVertex(a, col);
        pushVertex(b, col);
        pushVertex(c, col);
    };
    auto pushQuad = [&](const muv::Vec2& a, const muv::Vec2& b, const muv::Vec2& c, const muv::Vec2& d,
                        const Rgba& col) {
        pushTri(a, b, c, col);
        pushTri(a, c, d, col);
    };
    auto pushSeg = [&](const muv::Vec2& a, const muv::Vec2& b, float widthPx, const Rgba& col) {
        const float dx = b.u - a.u;
        const float dy = b.v - a.v;
        const float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-12f) {
            return;
        }
        const float hw = widthPx * 0.5f * pxW;
        const float nx = -dy / len * hw;
        const float ny = dx / len * hw;
        pushQuad(muv::Vec2{a.u + nx, a.v + ny}, muv::Vec2{b.u + nx, b.v + ny},
                 muv::Vec2{b.u - nx, b.v - ny}, muv::Vec2{a.u - nx, a.v - ny}, col);
    };
    auto squareAt = [&](const muv::Vec2& c, float halfPx, const Rgba& col) {
        const float h = halfPx * pxW;
        pushQuad(muv::Vec2{c.u - h, c.v - h}, muv::Vec2{c.u + h, c.v - h},
                 muv::Vec2{c.u + h, c.v + h}, muv::Vec2{c.u - h, c.v + h}, col);
    };
    // 以 origin 为原点、按屏幕像素偏移（x 向右、y 向下）换算世界坐标
    auto px = [&](const muv::Vec2& origin, float dxPx, float dyPx) {
        return muv::Vec2{origin.u + dxPx * pxW, origin.v - dyPx * pxW};
    };

    const Rgba dark{0.03f, 0.04f, 0.05f, 0.85f};
    // 选中元素橙红高亮 #FF6633
    const Rgba orange{1.0f, 0.40f, 0.20f, 0.98f};

    // 1) 拉框
    if (rubberActive_) {
        muv::Rect2 r;
        r.expand(rubberStartWorld_);
        r.expand(rubberCurrentWorld_);
        if (!r.empty()) {
            pushQuad(muv::Vec2{r.min.u, r.min.v}, muv::Vec2{r.max.u, r.min.v},
                     muv::Vec2{r.max.u, r.max.v}, muv::Vec2{r.min.u, r.max.v},
                     Rgba{0.36f, 0.58f, 0.98f, 0.16f});
            const muv::Vec2 c[4] = {{r.min.u, r.min.v}, {r.max.u, r.min.v}, {r.max.u, r.max.v}, {r.min.u, r.max.v}};
            for (int i = 0; i < 4; ++i) {
                pushSeg(c[i], c[(i + 1) % 4], 3.2f, dark);
            }
            for (int i = 0; i < 4; ++i) {
                pushSeg(c[i], c[(i + 1) % 4], 1.5f, Rgba{0.55f, 0.75f, 1.0f, 0.95f});
            }
        }
    }

    // 1.5) UV 壳边界加粗高亮（UV 空间只被一个面使用的边）；孤立模式下只画选中孤岛的边界
    if (showBorders_ && topology_.built() && topology_.edgeCount() <= kOverlayElementLimit) {
        std::vector<std::uint8_t> islandOn;
        bool filterByIsland = false;
        if (isolate_) {
            const std::vector<std::uint32_t> selected = muv::selectedUvVertices(*mesh_, topology_, selection_);
            if (!selected.empty()) {
                islandOn.assign(topology_.islandCount(), 0);
                for (const std::uint32_t uv : selected) {
                    const std::uint32_t isl = topology_.vertexIsland(uv);
                    if (isl < islandOn.size()) {
                        islandOn[isl] = 1;
                    }
                }
                filterByIsland = true;
            }
        }
        auto edgeVisible = [&](const muv::UvEdge& edge) {
            if (!filterByIsland) {
                return true;
            }
            const std::uint32_t ia = topology_.vertexIsland(edge.a);
            const std::uint32_t ib = topology_.vertexIsland(edge.b);
            return ia < islandOn.size() && ib < islandOn.size() && islandOn[ia] && islandOn[ib];
        };
        const Rgba borderDark{0.03f, 0.04f, 0.05f, 0.85f};
        const Rgba borderLight{1.0f, 1.0f, 1.0f, 0.96f};
        for (const std::uint32_t e : borderEdges_) {
            const muv::UvEdge& edge = topology_.edge(e);
            if (!edgeVisible(edge)) {
                continue;
            }
            if (edge.a >= mesh_->uvs.size() || edge.b >= mesh_->uvs.size()) {
                continue;
            }
            pushSeg(mesh_->uvs[edge.a], mesh_->uvs[edge.b], 4.8f, borderDark);
            pushSeg(mesh_->uvs[edge.a], mesh_->uvs[edge.b], 2.4f, borderLight);
        }
    }

    // 1.6) 边线对齐目标参考轮廓：上 / 下 / 左 / 右折线 + 目标包围盒角点标记
    if (targetOverlayVisible_ && !targetOverlay_.empty()) {
        const Rgba refDark{0.02f, 0.06f, 0.08f, 0.85f};
        const auto drawRef = [&](const std::vector<muv::AlignSegment>& segs, const Rgba& col) {
            for (const muv::AlignSegment& s : segs) {
                pushSeg(s.a, s.b, 4.6f, refDark);
                pushSeg(s.a, s.b, 2.2f, col);
            }
        };
        drawRef(targetOverlay_.topSegments, Rgba{0.22f, 0.88f, 0.98f, 0.95f});
        drawRef(targetOverlay_.bottomSegments, Rgba{0.28f, 0.62f, 1.0f, 0.95f});
        drawRef(targetOverlay_.leftSegments, Rgba{0.36f, 0.94f, 0.64f, 0.95f});
        drawRef(targetOverlay_.rightSegments, Rgba{0.78f, 0.95f, 0.40f, 0.95f});
        const muv::Rect2& tb = targetOverlay_.bbox;
        if (!tb.empty()) {
            const muv::Vec2 corners[4] = {{tb.min.u, tb.min.v}, {tb.max.u, tb.min.v},
                                          {tb.max.u, tb.max.v}, {tb.min.u, tb.max.v}};
            for (const muv::Vec2& p : corners) {
                squareAt(p, 5.0f, refDark);
                squareAt(p, 3.2f, Rgba{0.85f, 0.97f, 1.0f, 0.98f});
            }
        }
    }

    // 1.7) RizomUV 风格边约束：水平约束（青色 #00E5FF）/ 垂直约束（亮蓝 #408CFF）
    if (!edgeConstraints_.empty()) {
        const Rgba cDark{0.02f, 0.05f, 0.09f, 0.88f};
        const Rgba hCol{0.0f, 0.90f, 1.0f, 0.98f};
        const Rgba vCol{0.25f, 0.55f, 1.0f, 0.98f};
        for (const auto& kv : edgeConstraints_) {
            const std::uint32_t a = static_cast<std::uint32_t>(kv.first >> 32);
            const std::uint32_t b = static_cast<std::uint32_t>(kv.first & 0xFFFFFFFFu);
            if (a >= mesh_->uvs.size() || b >= mesh_->uvs.size() || a == b) {
                continue;
            }
            const Rgba& col = (kv.second == muv::EdgeConstraintAxis::Horizontal) ? hCol : vCol;
            pushSeg(mesh_->uvs[a], mesh_->uvs[b], 5.2f, cDark);
            pushSeg(mesh_->uvs[a], mesh_->uvs[b], 3.0f, col);
        }
    }

    // 2) 选中边加粗（边模式且数量不超上限）
    if (selection_.mode == muv::SelMode::Edge && selection_.count() <= kOverlayElementLimit) {
        const std::size_t ne = std::min(selection_.edges.size(), topology_.edgeCount());
        for (std::size_t e = 0; e < ne; ++e) {
            if (!selection_.edges[e]) {
                continue;
            }
            const muv::UvEdge& edge = topology_.edge(static_cast<std::uint32_t>(e));
            if (edge.a >= mesh_->uvs.size() || edge.b >= mesh_->uvs.size()) {
                continue;
            }
            const muv::Vec2& a = mesh_->uvs[edge.a];
            const muv::Vec2& b = mesh_->uvs[edge.b];
            pushSeg(a, b, 5.2f, dark);
            pushSeg(a, b, 2.8f, orange);
        }
    }

    // 3) 选中顶点圆点（顶点模式且数量不超上限；过滤 degree==0 孤立未引用幽灵 UV 点）
    if (selection_.mode == muv::SelMode::Vertex && selection_.count() <= kOverlayElementLimit) {
        const std::size_t nv = std::min(selection_.verts.size(), mesh_->uvs.size());
        const bool filterGhost = topology_.built() && !mesh_->faces.empty();
        for (std::size_t i = 0; i < nv; ++i) {
            if (!selection_.verts[i]) {
                continue;
            }
            if (filterGhost && topology_.vertexIsland(static_cast<std::uint32_t>(i)) == muv::kInvalidIndex) {
                continue;
            }
            squareAt(mesh_->uvs[i], 5.2f, dark);
            squareAt(mesh_->uvs[i], 3.2f, orange);
        }
    }

    // 4) 2D 变换操纵器（选区枢轴处；支持统一多功能变换框与独立移动 / 缩放 / 旋转手柄；支持 +/- 动态调轴长）
    const bool drawAnyGizmo = selection_.count() > 0 && transformMode_ != TransformMode::Select
        && (transformMode_ == TransformMode::Unified ? (showTransformBox_ || showGizmo_) : showGizmo_);
    if (drawAnyGizmo) {
        const float axisLen = kGizmoLengthPx * gizmoScale_;
        const float rotRadius = kGizmoRotateRadiusPx * gizmoScale_;
        const muv::Vec2 piv = selectionPivot();
        const bool dim = !editable_;
        const Rgba dimCol{0.55f, 0.58f, 0.63f, 0.55f};
        auto hotOf = [&](GizmoHandle h) {
            return !dim && (dragHandle_ == h || (dragHandle_ == GizmoHandle::None && hoverHandle_ == h));
        };
        auto colOf = [&](bool hot, const Rgba& base) {
            if (dim) {
                return dimCol;
            }
            if (hot) {
                return Rgba{std::min(1.0f, base.r + 0.14f), std::min(1.0f, base.g + 0.28f),
                            std::min(1.0f, base.b + 0.25f), 1.0f};
            }
            return base;
        };
        auto drawMoveAxes = [&]() {
            const bool hotCenter = hotOf(GizmoHandle::Center);
            const Rgba centerCol = colOf(hotCenter, Rgba{0.98f, 0.88f, 0.55f, 0.96f});
            squareAt(piv, 7.6f, dark);
            squareAt(piv, 5.4f, centerCol);

            auto drawAxis = [&](bool uAxis, bool hot, const Rgba& base) {
                const Rgba c = colOf(hot, base);
                if (uAxis) {
                    const muv::Vec2 a = px(piv, 9.0f, 0.0f);
                    const muv::Vec2 b = px(piv, axisLen, 0.0f);
                    pushSeg(a, b, hot ? 5.6f : 4.2f, dark);
                    pushSeg(a, b, hot ? 3.0f : 2.2f, c);
                    pushTri(px(piv, axisLen + 15.0f, 0.0f), px(piv, axisLen - 5.0f, -9.5f),
                            px(piv, axisLen - 5.0f, 9.5f), dark);
                    pushTri(px(piv, axisLen + 12.0f, 0.0f), px(piv, axisLen - 3.0f, -7.6f),
                            px(piv, axisLen - 3.0f, 7.6f), c);
                } else {
                    const muv::Vec2 a = px(piv, 0.0f, -9.0f);
                    const muv::Vec2 b = px(piv, 0.0f, -axisLen);
                    pushSeg(a, b, hot ? 5.6f : 4.2f, dark);
                    pushSeg(a, b, hot ? 3.0f : 2.2f, c);
                    pushTri(px(piv, 0.0f, -axisLen - 15.0f), px(piv, -9.5f, -axisLen + 5.0f),
                            px(piv, 9.5f, -axisLen + 5.0f), dark);
                    pushTri(px(piv, 0.0f, -axisLen - 12.0f), px(piv, -7.6f, -axisLen + 3.0f),
                            px(piv, 7.6f, -axisLen + 3.0f), c);
                }
            };
            drawAxis(true, hotOf(GizmoHandle::AxisU), Rgba{0.96f, 0.36f, 0.34f, 0.96f});
            drawAxis(false, hotOf(GizmoHandle::AxisV), Rgba{0.40f, 0.85f, 0.46f, 0.96f});
        };

        if (transformMode_ == TransformMode::Unified) {
            if (showTransformBox_) {
                const float wpx = static_cast<float>(width());
                const float hpx = static_cast<float>(height());
                auto scr = [&](float sx, float sy) {
                    return camera_.screenToWorld(muv::Vec2{sx, sy}, wpx, hpx);
                };
                UnifiedBoxScreen box;
                if (unifiedBoxScreen(box)) {
                    const muv::Vec2 tl = scr(box.left, box.top);
                    const muv::Vec2 tr = scr(box.right, box.top);
                    const muv::Vec2 br = scr(box.right, box.bottom);
                    const muv::Vec2 bl = scr(box.left, box.bottom);
                    const Rgba boxCol = dim ? dimCol : Rgba{0.72f, 0.84f, 0.98f, 0.82f};
                    pushSeg(tl, tr, 3.0f, dark);
                    pushSeg(tr, br, 3.0f, dark);
                    pushSeg(br, bl, 3.0f, dark);
                    pushSeg(bl, tl, 3.0f, dark);
                    pushSeg(tl, tr, 1.3f, boxCol);
                    pushSeg(tr, br, 1.3f, boxCol);
                    pushSeg(br, bl, 1.3f, boxCol);
                    pushSeg(bl, tl, 1.3f, boxCol);

                    // 4 个外侧旋转角柄
                    const bool hotRot = hotOf(GizmoHandle::Rotate);
                    const Rgba rotCol = colOf(hotRot, Rgba{0.45f, 0.78f, 1.0f, 0.96f});
                    const float ear = 12.0f * gizmoScale_;
                    const float rotPts[4][2] = {
                        {box.left - ear, box.top - ear},
                        {box.right + ear, box.top - ear},
                        {box.right + ear, box.bottom + ear},
                        {box.left - ear, box.bottom + ear},
                    };
                    for (int i = 0; i < 4; ++i) {
                        const muv::Vec2 rp = scr(rotPts[i][0], rotPts[i][1]);
                        squareAt(rp, hotRot ? 7.2f : 6.0f, dark);
                        squareAt(rp, hotRot ? 4.8f : 3.8f, rotCol);
                    }

                    // 4 角点 + 4 边中点缩放手柄
                    const struct {
                        GizmoHandle handle;
                        float sx;
                        float sy;
                    } scaleHandles[8] = {
                        {GizmoHandle::ScaleCornerTL, box.left, box.top},
                        {GizmoHandle::ScaleCornerTR, box.right, box.top},
                        {GizmoHandle::ScaleCornerBR, box.right, box.bottom},
                        {GizmoHandle::ScaleCornerBL, box.left, box.bottom},
                        {GizmoHandle::ScaleLeft, box.left, 0.5f * (box.top + box.bottom)},
                        {GizmoHandle::ScaleRight, box.right, 0.5f * (box.top + box.bottom)},
                        {GizmoHandle::ScaleTop, 0.5f * (box.left + box.right), box.top},
                        {GizmoHandle::ScaleBottom, 0.5f * (box.left + box.right), box.bottom},
                    };
                    for (const auto& sh : scaleHandles) {
                        const bool hot = hotOf(sh.handle);
                        const Rgba sc = colOf(hot, Rgba{0.96f, 0.88f, 0.45f, 0.98f});
                        const muv::Vec2 wp = scr(sh.sx, sh.sy);
                        squareAt(wp, hot ? 9.0f : 7.6f, dark);
                        squareAt(wp, hot ? 6.4f : 5.2f, sc);
                    }
                }
            }
            if (showGizmo_) {
                // 中心旋转环
                const bool hotRot = hotOf(GizmoHandle::Rotate);
                const Rgba rotRingCol = colOf(hotRot, Rgba{0.45f, 0.78f, 1.0f, 0.72f});
                const int segs = 48;
                for (int i = 0; i < segs; ++i) {
                    const float a0 = 6.2831853f * static_cast<float>(i) / static_cast<float>(segs);
                    const float a1 = 6.2831853f * static_cast<float>(i + 1) / static_cast<float>(segs);
                    const muv::Vec2 p0 = px(piv, std::cos(a0) * rotRadius, std::sin(a0) * rotRadius);
                    const muv::Vec2 p1 = px(piv, std::cos(a1) * rotRadius, std::sin(a1) * rotRadius);
                    pushSeg(p0, p1, hotRot ? 4.4f : 3.0f, dark);
                    pushSeg(p0, p1, hotRot ? 2.4f : 1.4f, rotRingCol);
                }
                // 中心移动自由区 + U/V 单轴箭头
                drawMoveAxes();
            }
        } else if (transformMode_ == TransformMode::Move) {
            drawMoveAxes();
        } else if (transformMode_ == TransformMode::Scale) {
            auto drawScaleAxis = [&](bool uAxis, bool hot, const Rgba& base) {
                const Rgba c = colOf(hot, base);
                const muv::Vec2 a = uAxis ? px(piv, 9.0f, 0.0f) : px(piv, 0.0f, -9.0f);
                const muv::Vec2 b = uAxis ? px(piv, axisLen, 0.0f) : px(piv, 0.0f, -axisLen);
                pushSeg(a, b, hot ? 5.6f : 4.2f, dark);
                pushSeg(a, b, hot ? 3.0f : 2.2f, c);
                const muv::Vec2 h = uAxis ? px(piv, axisLen, 0.0f) : px(piv, 0.0f, -axisLen);
                squareAt(h, 8.4f, dark);
                squareAt(h, 5.8f, c);
            };
            drawScaleAxis(true, hotOf(GizmoHandle::ScaleU), Rgba{0.96f, 0.36f, 0.34f, 0.96f});
            drawScaleAxis(false, hotOf(GizmoHandle::ScaleV), Rgba{0.40f, 0.85f, 0.46f, 0.96f});
            squareAt(piv, 8.4f, dark);
            squareAt(piv, 5.8f, colOf(hotOf(GizmoHandle::ScaleUniform), Rgba{0.98f, 0.88f, 0.55f, 0.96f}));
        } else {
            const bool hot = hotOf(GizmoHandle::Rotate);
            const Rgba base = hot ? Rgba{0.72f, 0.92f, 1.0f, 1.0f} : Rgba{0.45f, 0.78f, 1.0f, 0.96f};
            const Rgba c = dim ? Rgba{0.55f, 0.58f, 0.63f, 0.55f} : base;
            const int segs = 48;
            for (int i = 0; i < segs; ++i) {
                const float a0 = 6.2831853f * static_cast<float>(i) / static_cast<float>(segs);
                const float a1 = 6.2831853f * static_cast<float>(i + 1) / static_cast<float>(segs);
                const muv::Vec2 p0 = px(piv, std::cos(a0) * rotRadius, std::sin(a0) * rotRadius);
                const muv::Vec2 p1 = px(piv, std::cos(a1) * rotRadius, std::sin(a1) * rotRadius);
                pushSeg(p0, p1, hot ? 5.2f : 3.8f, dark);
                pushSeg(p0, p1, hot ? 2.8f : 2.0f, c);
            }
            squareAt(piv, 5.0f, dark);
            squareAt(piv, 3.2f, dim ? c : Rgba{0.98f, 0.88f, 0.55f, 0.96f});
        }
    }

    // 8) UDIM 象限边界：整数 U/V 处的蓝色粗线与 1001+ 编号（可独立开启 / 关闭）
    if (showUdim_ && camera_.pixelsPerUnit() > 8.0f) {
        const muv::Vec2 c = camera_.center();
        const float halfW = 0.5f * static_cast<float>(width()) / camera_.pixelsPerUnit();
        const float halfH = 0.5f * static_cast<float>(height()) / camera_.pixelsPerUnit();
        const int u0 = static_cast<int>(std::floor(c.u - halfW));
        const int u1 = static_cast<int>(std::ceil(c.u + halfW));
        const int v0 = static_cast<int>(std::floor(c.v - halfH));
        const int v1 = static_cast<int>(std::ceil(c.v + halfH));
        const Rgba udimLine{0.36f, 0.62f, 0.92f, 0.55f};
        for (int u = u0; u <= u1 && u - u0 < 32; ++u) {
            pushSeg(muv::Vec2{static_cast<float>(u), c.v - halfH}, muv::Vec2{static_cast<float>(u), c.v + halfH},
                    1.6f, udimLine);
        }
        for (int v = v0; v <= v1 && v - v0 < 32; ++v) {
            pushSeg(muv::Vec2{c.u - halfW, static_cast<float>(v)}, muv::Vec2{c.u + halfW, static_cast<float>(v)},
                    1.6f, udimLine);
        }
        // 象限编号（1001 起点：U 每格 +1，V 每格 +10），7 段矢量数字，尺寸固定为屏幕像素。
        static const int kDigitSegments[10] = {63, 6, 91, 79, 102, 109, 125, 7, 127, 111};
        const float wpx = static_cast<float>(width());
        const float hpx = static_cast<float>(height());
        auto seg = [&](float x0, float y0, float x1, float y1) {
            const muv::Vec2 a = camera_.screenToWorld(muv::Vec2{x0, y0}, wpx, hpx);
            const muv::Vec2 b = camera_.screenToWorld(muv::Vec2{x1, y1}, wpx, hpx);
            pushSeg(a, b, 1.5f, Rgba{0.66f, 0.84f, 1.0f, 0.92f});
        };
        for (int u = u0; u < u1 && u - u0 < 12; ++u) {
            for (int v = v0; v < v1 && v - v0 < 12; ++v) {
                const muv::Vec2 s = camera_.worldToScreen(
                    muv::Vec2{static_cast<float>(u), static_cast<float>(v) + 1.0f}, wpx, hpx);
                if (s.u < -40.0f || s.u > wpx || s.v < -20.0f || s.v > hpx) {
                    continue;
                }
                const int number = 1001 + u + 10 * v;
                const int digits[4] = {number / 1000, (number / 100) % 10, (number / 10) % 10, number % 10};
                for (int k = 0; k < 4; ++k) {
                    const int mask = kDigitSegments[digits[k]];
                    const float ox = s.u + 6.0f + 8.0f * static_cast<float>(k);
                    const float oy = s.v + 6.0f;
                    if (mask & 1) seg(ox, oy, ox + 5.0f, oy);
                    if (mask & 2) seg(ox + 5.0f, oy, ox + 5.0f, oy + 4.5f);
                    if (mask & 4) seg(ox + 5.0f, oy + 4.5f, ox + 5.0f, oy + 9.0f);
                    if (mask & 8) seg(ox, oy + 9.0f, ox + 5.0f, oy + 9.0f);
                    if (mask & 16) seg(ox, oy + 4.5f, ox, oy + 9.0f);
                    if (mask & 32) seg(ox, oy, ox, oy + 4.5f);
                    if (mask & 64) seg(ox, oy + 4.5f, ox + 5.0f, oy + 4.5f);
                }
            }
        }
    }

    // 9) 软选择半径圈 + 钉住标记
    if (softEnabled_ && softRadius_ > 0.0f && hasSelection()) {
        const muv::Vec2 piv = selectionPivot();
        const int segs = 48;
        for (int i = 0; i < segs; ++i) {
            const float a0 = 6.2831853f * static_cast<float>(i) / static_cast<float>(segs);
            const float a1 = 6.2831853f * static_cast<float>(i + 1) / static_cast<float>(segs);
            pushSeg(muv::Vec2{piv.u + std::cos(a0) * softRadius_, piv.v + std::sin(a0) * softRadius_},
                    muv::Vec2{piv.u + std::cos(a1) * softRadius_, piv.v + std::sin(a1) * softRadius_},
                    1.2f, Rgba{0.55f, 0.85f, 0.95f, 0.55f});
        }
    }
    if (!pinned_.empty()) {
        const std::size_t n = std::min(pinned_.size(), mesh_->uvs.size());
        const bool filterGhost = topology_.built() && !mesh_->faces.empty();
        for (std::size_t i = 0; i < n && i < 4096; ++i) {
            if (!pinned_[i]) {
                continue;
            }
            if (filterGhost && topology_.vertexIsland(static_cast<std::uint32_t>(i)) == muv::kInvalidIndex) {
                continue;
            }
            const muv::Vec2& p = mesh_->uvs[i];
            squareAt(p, 5.0f, dark);
            squareAt(p, 3.4f, Rgba{1.0f, 0.72f, 0.20f, 1.0f});
        }
    }
    overlayVertexCount_ = static_cast<int>(overlayData_.size() / 6);
}

void UVViewport::drawOverlay(const QVector4D& view)
{
    if (!overlayProgram_ || overlayData_.empty() || overlayVertexCount_ <= 0) {
        return;
    }
    glBindBuffer(GL_ARRAY_BUFFER, overlayVbo_);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(overlayData_.size() * sizeof(float)),
                 overlayData_.data(), GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    overlayProgram_->bind();
    overlayProgram_->setUniformValue("uView", view);
    glBindVertexArray(overlayVao_);
    glDrawArrays(GL_TRIANGLES, 0, overlayVertexCount_);
    glBindVertexArray(0);
    overlayProgram_->release();
}

// ---------------------------------------------------------------------------
// Phase 5：Seam / Split / Weld / Stitch / 展平松弛 / 打包 / 纹素密度
// ---------------------------------------------------------------------------

namespace {

std::uint64_t uvPairKey(std::uint32_t a, std::uint32_t b)
{
    const std::uint32_t lo = a < b ? a : b;
    const std::uint32_t hi = a < b ? b : a;
    return (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
}

/// 由 UV 边在其相邻面中的角引用解析出 3D 顶点对（用于接缝边映射）。
bool uvEdgeTo3dVertices(const muv::Mesh& mesh, const muv::UvTopology& topo, std::uint32_t uvEdge,
                        std::uint32_t& v0, std::uint32_t& v1)
{
    if (uvEdge >= topo.edgeCount()) {
        return false;
    }
    const muv::UvEdge& edge = topo.edge(uvEdge);
    for (const std::uint32_t f : edge.faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const muv::Face& face = mesh.faces[f];
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const muv::Corner& c0 = mesh.corners[face.firstCorner + k];
            const muv::Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % face.cornerCount];
            if (c0.uv == edge.a && c1.uv == edge.b) {
                v0 = c0.vertex;
                v1 = c1.vertex;
                return true;
            }
            if (c0.uv == edge.b && c1.uv == edge.a) {
                v0 = c1.vertex;
                v1 = c0.vertex;
                return true;
            }
        }
    }
    return false;
}

} // namespace

void UVViewport::rebuildSeams()
{
    seams_.clear();
    if (mesh_ && !mesh_->faces.empty()) {
        seams_.build(*mesh_);
        seams_.markFromUvBreaks(*mesh_);
    }
}

void UVViewport::appendMarkedSeamEdges()
{
    if (!mesh_ || !seams_.built() || seams_.seamCount() == 0) {
        return;
    }
    std::unordered_set<std::uint64_t> seen;
    seen.reserve(buffers_.seamIndices.size() + seams_.seamCount() * 2 + 4);
    for (std::size_t i = 0; i + 1 < buffers_.seamIndices.size(); i += 2) {
        seen.insert(uvPairKey(buffers_.seamIndices[i], buffers_.seamIndices[i + 1]));
    }
    const muv::MeshTopology& st = seams_.surface();
    const std::size_t uvCount = mesh_->uvs.size();
    for (const std::uint32_t e : seams_.seamEdges()) {
        if (e >= st.edgeCount()) {
            continue;
        }
        const muv::MeshEdge& edge = st.edge(e);
        for (const std::uint32_t f : edge.faces) {
            std::uint32_t uvA = 0;
            std::uint32_t uvB = 0;
            if (!muv::faceEdgeUvPair(*mesh_, f, edge.a, edge.b, uvA, uvB)) {
                continue;
            }
            if (uvA >= uvCount || uvB >= uvCount || uvA == uvB) {
                continue;
            }
            const std::uint64_t key = uvPairKey(uvA, uvB);
            if (seen.insert(key).second) {
                buffers_.seamIndices.push_back(uvA);
                buffers_.seamIndices.push_back(uvB);
            }
        }
    }
}

std::vector<std::uint32_t> UVViewport::selectedFaceIndices() const
{
    std::vector<std::uint32_t> faces;
    if (!mesh_ || selection_.faces.size() != mesh_->faces.size()) {
        return faces;
    }
    for (std::uint32_t f = 0; f < selection_.faces.size(); ++f) {
        if (selection_.faces[f]) {
            faces.push_back(f);
        }
    }
    return faces;
}

std::vector<std::uint32_t> UVViewport::selectedPackFaces() const
{
    std::vector<std::uint32_t> faces;
    if (!mesh_ || selection_.empty()) {
        return faces;
    }
    const std::vector<std::uint32_t> selUvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
    if (selUvs.empty()) {
        return faces;
    }
    std::vector<std::uint8_t> uvMark(mesh_->uvs.size(), 0);
    for (const std::uint32_t u : selUvs) {
        if (u < uvMark.size()) {
            uvMark[u] = 1;
        }
    }
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh_->faces.size()); ++f) {
        const muv::Face& face = mesh_->faces[f];
        if (face.firstCorner + face.cornerCount > mesh_->corners.size()) {
            continue;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t uv = mesh_->corners[face.firstCorner + k].uv;
            if (uv < uvMark.size() && uvMark[uv]) {
                faces.push_back(f);
                break;
            }
        }
    }
    return faces;
}

void UVViewport::ensurePickIndex()
{
    if (mesh_ && pickDirty_) {
        pickIndex_.build(*mesh_, topology_);
        pickDirty_ = false;
    }
}

void UVViewport::refreshAfterMeshEdit(bool topologyChanged)
{
    bumpMeshRevision();
    cancelInteraction();
    if (topologyChanged) {
        rebuildTopology();
    } else {
        pickDirty_ = true;
    }
    meshDirty_ = true;
    buffersBuilt_ = false;
    selectionBatchesDirty_ = true;
    stateVboDirty_ = false;
    heatDirty_ = true;
    update();
    emit selectionChanged();
    emit meshEdited(topologyChanged);
}

void UVViewport::commitCoordinateChange(const std::vector<muv::Vec2>& before)
{
    if (!mesh_) {
        return;
    }
    lastEditBefore_ = before;
    lastEditAfter_ = mesh_->uvs;
    bool changed = before.size() != lastEditAfter_.size();
    const std::size_t n = std::min(before.size(), lastEditAfter_.size());
    for (std::size_t i = 0; !changed && i < n; ++i) {
        if (before[i] != lastEditAfter_[i]) {
            changed = true;
        }
    }
    if (changed && editHandler_) {
        editHandler_(lastEditBefore_, lastEditAfter_);
    }
    if (changed) {
        pushHistoryState();
    }
    emit editFinished(changed);
}

void UVViewport::commitTopologyChange(const muv::UvState& before,
                                     const std::vector<std::uint32_t>& appendedFaceSources)
{
    if (!mesh_) {
        return;
    }
    muv::UvTopologyEdit edit = muv::UvTopologyEdit::capture(before, *mesh_, 1);
    edit.appendedFaceSources = appendedFaceSources;
    if (edit.empty()) {
        return;
    }
    if (topologyEditHandler_) {
        topologyEditHandler_(edit);
    }
    pushHistoryState();
}

std::size_t UVViewport::markSharpSeams(float angleDeg)
{
    if (busyComputing_ || !mesh_) {
        return 0;
    }
    if (!seams_.built()) {
        rebuildSeams();
    }
    const std::size_t added = seams_.markSharpEdges(*mesh_, angleDeg);
    if (added > 0) {
        meshDirty_ = true;
        update();
        emit seamChanged();
    }
    return added;
}

std::size_t UVViewport::markMaterialSeams()
{
    if (busyComputing_ || !mesh_) {
        return 0;
    }
    if (!seams_.built()) {
        rebuildSeams();
    }
    if (!seams_.built()) {
        return 0;
    }
    const muv::MeshTopology& st = seams_.surface();
    std::size_t added = 0;
    for (std::uint32_t e = 0; e < st.edgeCount(); ++e) {
        if (seams_.isSeam(e)) {
            continue;
        }
        const muv::MeshEdge& edge = st.edge(e);
        if (edge.faces.size() < 2) {
            continue;
        }
        const std::uint32_t f0 = edge.faces[0];
        const std::uint32_t f1 = edge.faces[1];
        if (f0 >= mesh_->faces.size() || f1 >= mesh_->faces.size()) {
            continue;
        }
        if (mesh_->faces[f0].material != mesh_->faces[f1].material) {
            seams_.setSeam(e, true);
            ++added;
        }
    }
    if (added > 0) {
        meshDirty_ = true;
        update();
        emit seamChanged();
    }
    return added;
}

std::size_t UVViewport::markSeamUvBreaks()
{
    if (busyComputing_ || !mesh_) {
        return 0;
    }
    if (!seams_.built()) {
        rebuildSeams();
        return 0; // 建表时已按 UV 断裂初始化
    }
    const std::size_t added = seams_.markFromUvBreaks(*mesh_);
    if (added > 0) {
        meshDirty_ = true;
        update();
        emit seamChanged();
    }
    return added;
}

void UVViewport::clearSeams()
{
    if (busyComputing_ || !seams_.built()) {
        return;
    }
    seams_.clearSeams();
    meshDirty_ = true;
    update();
    emit seamChanged();
}

std::size_t UVViewport::toggleSeamAtSelectedEdges()
{
    if (busyComputing_ || !mesh_ || !seams_.built() || selection_.edges.size() != topology_.edgeCount()) {
        return 0;
    }
    std::size_t toggled = 0;
    for (std::uint32_t e = 0; e < selection_.edges.size(); ++e) {
        if (!selection_.edges[e]) {
            continue;
        }
        std::uint32_t v0 = 0;
        std::uint32_t v1 = 0;
        if (!uvEdgeTo3dVertices(*mesh_, topology_, e, v0, v1)) {
            continue;
        }
        const std::uint32_t e3 = seams_.findEdge(v0, v1);
        if (e3 != muv::kInvalidIndex) {
            seams_.toggleSeam(e3);
            ++toggled;
        }
    }
    if (toggled > 0) {
        meshDirty_ = true;
        update();
        emit seamChanged();
    }
    return toggled;
}

std::vector<std::uint32_t> UVViewport::seamAsUvEdges() const
{
    std::vector<std::uint32_t> out;
    if (!mesh_ || !seams_.built() || !topology_.built() || topology_.edgeCount() == 0) {
        return out;
    }
    std::vector<std::uint8_t> seen(topology_.edgeCount(), 0);
    const muv::MeshTopology& st = seams_.surface();
    for (const std::uint32_t e : seams_.seamEdges()) {
        if (e >= st.edgeCount()) {
            continue;
        }
        const muv::MeshEdge& edge = st.edge(e);
        for (const std::uint32_t f : edge.faces) {
            std::uint32_t uvA = 0;
            std::uint32_t uvB = 0;
            if (!muv::faceEdgeUvPair(*mesh_, f, edge.a, edge.b, uvA, uvB)) {
                continue;
            }
            const std::uint32_t ue = topology_.findEdge(uvA, uvB);
            if (ue != muv::kInvalidIndex && ue < seen.size() && !seen[ue]) {
                seen[ue] = 1;
                out.push_back(ue);
            }
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

muv::SplitResult UVViewport::splitUvAlongUvEdges(const std::vector<std::uint32_t>& cuts)
{
    muv::SplitResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty() || cuts.empty()) {
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    const std::size_t seamBefore = seams_.seamCount();
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::splitAlongUvEdges(*mesh_, topology_, cuts, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    if (seams_.seamCount() != seamBefore) {
        emit seamChanged();
    }
    return res;
}

muv::SplitResult UVViewport::splitUvAlongSubObject(const muv::SubObjectSelection& sub, bool* matchedAny)
{
    if (matchedAny) {
        *matchedAny = false;
    }
    muv::SplitResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const std::vector<std::uint32_t> cuts = muv::collectSubObjectCutUvEdges(*mesh_, topology_, sub, matchedAny);
    if (cuts.empty()) {
        return res;
    }
    return splitUvAlongUvEdges(cuts);
}

muv::SplitResult UVViewport::splitUvAlongSelectionOrSeams()
{
    muv::SplitResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built()) {
        rebuildTopology();
    }
    std::vector<std::uint32_t> cuts;
    bool hasFaceSelection = false;
    if (selection_.mode == muv::SelMode::Edge && selection_.edges.size() == topology_.edgeCount()) {
        for (std::uint32_t e = 0; e < selection_.edges.size(); ++e) {
            if (selection_.edges[e]) {
                cuts.push_back(e);
            }
        }
    } else if (selection_.mode == muv::SelMode::Face && selection_.faces.size() == mesh_->faces.size()) {
        for (const std::uint8_t f : selection_.faces) {
            if (f) {
                hasFaceSelection = true;
                break;
            }
        }
        if (hasFaceSelection) {
            cuts = muv::collectFaceSelectionBoundaryUvEdges(*mesh_, topology_, selection_.faces);
            if (cuts.empty()) {
                return res;
            }
        }
    }
    if (cuts.empty() && !hasFaceSelection) {
        cuts = seamAsUvEdges();
    }
    if (cuts.empty()) {
        return res;
    }
    return splitUvAlongUvEdges(cuts);
}

muv::SplitResult UVViewport::createUvShellFromSelection()
{
    muv::SplitResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty() || selection_.empty()) {
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    const std::size_t seamBefore = seams_.seamCount();
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::createUvShellFromSelection(*mesh_, topology_, selection_, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    if (seams_.seamCount() != seamBefore) {
        emit seamChanged();
    }
    return res;
}

muv::SplitResult UVViewport::splitUvAlongSeams()
{
    muv::SplitResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built()) {
        rebuildTopology();
    }
    const std::vector<std::uint32_t> cuts = seamAsUvEdges();
    if (cuts.empty()) {
        return res;
    }
    return splitUvAlongUvEdges(cuts);
}

muv::SmartSeamOpenStats UVViewport::openClosedTubularShellSeams(int maxPasses)
{
    muv::SmartSeamOpenStats stats;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        stats.error = "busy or empty mesh";
        return stats;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    stats = muv::openClosedTubularShellSeams(*mesh_, topology_, seams_, maxPasses);
    if (!stats.ok || stats.splitEdges == 0) {
        // 未产生实际改动：不改历史，仅确保拓扑与网格同步。
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return stats;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    if (stats.seamEdgesAdded > 0) {
        emit seamChanged();
    }
    return stats;
}

muv::WeldResult UVViewport::weldSelectedUvs(float tolerance)
{
    muv::WeldResult res;
    if (busyComputing_ || !mesh_ || mesh_->uvs.empty()) {
        return res;
    }
    if (!topology_.built()) {
        rebuildTopology();
    }
    std::vector<std::uint32_t> uvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
    if (uvs.empty()) {
        uvs.resize(mesh_->uvs.size());
        for (std::uint32_t i = 0; i < mesh_->uvs.size(); ++i) {
            uvs[i] = i;
        }
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::weldUvVertices(*mesh_, topology_, uvs, tolerance, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    return res;
}

muv::SewResult UVViewport::sewSelectedUvs(float fallbackTolerance)
{
    muv::SewResult res;
    if (busyComputing_ || !mesh_ || mesh_->uvs.empty()) {
        return res;
    }
    if (!topology_.built()) {
        rebuildTopology();
    }
    if (!seams_.built()) {
        rebuildSeams();
    }
    std::vector<std::uint32_t> selEdges;
    if (selection_.mode == muv::SelMode::Edge && selection_.edges.size() == topology_.edgeCount()) {
        for (std::uint32_t e = 0; e < topology_.edgeCount(); ++e) {
            if (selection_.edges[e]) {
                selEdges.push_back(e);
            }
        }
    }
    const std::vector<std::uint32_t> selVerts = muv::selectedUvVertices(*mesh_, topology_, selection_);
    if (selEdges.empty() && selVerts.empty()) {
        return res;
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::sewUv(*mesh_, topology_, selEdges, selVerts, fallbackTolerance, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    if (res.clearedSeams > 0) {
        emit seamChanged();
    }
    return res;
}

bool UVViewport::restoreUvState(const muv::UvState& target)
{
    if (busyComputing_ || !mesh_ || !target.matches(*mesh_)) {
        return false;
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    if (before == target) {
        return false;
    }
    if (!target.applyTo(*mesh_)) {
        return false;
    }
    pinned_.assign(mesh_->uvs.size(), 0);
    if (seams_.built()) {
        seams_.syncAllFromUv(*mesh_);
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    emit seamChanged();
    return true;
}

muv::StitchResult UVViewport::stitchEdges(std::uint32_t sourceEdge, std::uint32_t targetEdge)
{
    muv::StitchResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::moveAndStitchUv(*mesh_, topology_, sourceEdge, targetEdge, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    emit seamChanged();
    return res;
}

muv::StitchResult UVViewport::stitchSelectedEdges()
{
    muv::StitchResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        res.error = u8"当前网格为空或后台计算中";
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    if (selection_.edges.size() != topology_.edgeCount()) {
        res.error = u8"请先在边模式选中 1 条或多条 UV 边界边";
        return res;
    }
    std::vector<std::uint32_t> sel;
    for (std::uint32_t e = 0; e < selection_.edges.size(); ++e) {
        if (selection_.edges[e]) {
            sel.push_back(e);
        }
    }
    if (sel.empty()) {
        res.error = u8"请先在边模式选中 1 条或多条 UV 边界边";
        return res;
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::moveAndStitchSelectedEdges(*mesh_, topology_, sel, &seams_);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    emit seamChanged();
    return res;
}

muv::MultiStitchResult UVViewport::multiStitchSelectedEdges()
{
    muv::MultiStitchResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (!seams_.built() || seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    }
    if (selection_.edges.size() != topology_.edgeCount()) {
        return res;
    }
    std::vector<std::uint32_t> sel;
    for (std::uint32_t e = 0; e < selection_.edges.size(); ++e) {
        if (selection_.edges[e]) {
            sel.push_back(e);
        }
    }
    if (sel.empty()) {
        return res;
    }
    const muv::UvState before = muv::UvState::capture(*mesh_);
    muv::MultiStitchOptions opt;
    opt.scaleToMatch = true;
    opt.minScale = 0.1;
    opt.maxScale = 10.0;
    res = muv::multiStitchUv(*mesh_, topology_, sel, &seams_, opt);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            topology_.build(*mesh_);
        }
        return res;
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    emit seamChanged();
    return res;
}

muv::UnwrapResult UVViewport::flattenSelected(muv::UnwrapMethod method, int iterations, bool normalizeDensity,
                                              bool packCharts, const muv::PackOptions& pack)
{
    muv::UnwrapResult res;
    if (busyComputing_) {
        res.error = "后台计算进行中，请稍候";
        return res;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        res.error = "空网格";
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (seams_.built() && seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    } else if (!seams_.built()) {
        rebuildSeams();
    }
    muv::UnwrapOptions opt;
    opt.method = method;
    opt.iterations = iterations;
    opt.normalizeDensity = normalizeDensity;
    opt.packCharts = packCharts;
    opt.preservePlacement = !packCharts;
    opt.autoOrientCharts = true;
    opt.autoCutClosedShells = true;
    opt.pack = pack;
    opt.edgeConstraints = collectEdgeConstraints3d();
    if (!opt.edgeConstraints.empty() && opt.packCharts) {
        opt.pack.rotateCharts = false;
    }
    const std::vector<std::uint32_t> selFaces = selectedFaceIndices();
    const muv::UvState before = muv::UvState::capture(*mesh_);
    res = muv::unwrapUv(*mesh_, topology_, &seams_, selFaces, opt);
    if (!res.ok) {
        if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
            rebuildTopology();
        }
        return res;
    }
    if (!opt.edgeConstraints.empty()) {
        restoreEdgeConstraintsFrom3d(opt.edgeConstraints);
    }
    // 展平后以最终 UV 断裂同步 3D seam（打包不改变连通性）。
    if (seams_.built() && seams_.surface().faceCount() == mesh_->faces.size()) {
        seams_.syncAllFromUv(*mesh_);
    }
    refreshAfterMeshEdit(true);
    commitTopologyChange(before);
    return res;
}

muv::UnwrapResult UVViewport::relaxSelected(muv::UnwrapMethod method, int iterations, float strength)
{
    muv::UnwrapResult res;
    if (busyComputing_) {
        res.error = "后台计算进行中，请稍候";
        return res;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        res.error = "空网格";
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const std::vector<muv::Vec2> before = mesh_->uvs;
    const std::vector<std::uint32_t> selFaces = selectedFaceIndices();
    if (method == muv::UnwrapMethod::ARAP) {
        // 优化松弛：Local-Global 阻尼 ARAP，支持整岛含边界松弛、面积/中心守恒与钉住顶点。
        // 以当前选区涉及的全部 UV 顶点为目标（点 / 边 / 面 / 壳各层级），无选区时松弛全部。
        const std::vector<std::uint32_t> selUvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
        const std::vector<std::uint32_t>* targets = selUvs.empty() ? nullptr : &selUvs;
        const std::vector<muv::EdgeConstraint> uvCons = collectEdgeConstraintsUv();
        res = muv::optimizeRelaxUv(*mesh_, topology_, selFaces, iterations, strength, &pinned_, targets,
                                   uvCons.empty() ? nullptr : &uvCons);
    } else {
        res = muv::relaxUv(*mesh_, topology_, selFaces, method, iterations);
    }
    if (!res.ok) {
        return res;
    }
    refreshAfterMeshEdit(false);
    commitCoordinateChange(before);
    return res;
}

muv::PackResult UVViewport::packIslands(const muv::PackOptions& options)
{
    muv::PackResult res;
    if (busyComputing_) {
        res.error = "后台计算进行中，请稍候";
        return res;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        res.error = "空网格";
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const std::vector<muv::Vec2> before = mesh_->uvs;
    const std::vector<std::uint32_t> selFaces = selectedPackFaces();
    res = muv::packUvIslands(*mesh_, topology_, options, selFaces);
    if (!res.ok) {
        return res;
    }
    refreshAfterMeshEdit(false);
    commitCoordinateChange(before);
    return res;
}

// ---------------------------------------------------------------------------
// 后台执行：自动展开 / 自动打包（核心算法在工作线程跑数据副本，结果回 UI 线程提交）
// ---------------------------------------------------------------------------

std::uint64_t UVViewport::seamFingerprint() const
{
    std::uint64_t h = 1469598103934665603ull;
    auto mixU32 = [&h](std::uint32_t v) {
        for (int i = 0; i < 4; ++i) {
            h ^= static_cast<unsigned char>((v >> (i * 8)) & 0xffu);
            h *= 1099511628211ull;
        }
    };
    mixU32(seams_.built() ? 1u : 0u);
    if (seams_.built()) {
        const std::vector<std::uint32_t> edges = seams_.seamEdges();
        mixU32(static_cast<std::uint32_t>(edges.size()));
        for (const std::uint32_t e : edges) {
            mixU32(e);
        }
    }
    return h;
}

bool UVViewport::startAsyncPack(const muv::PackOptions& options)
{
    if (busyComputing_) {
        return false;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        return false;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }

    struct AsyncPackState {
        muv::Mesh mesh;
        muv::UvTopology topo;
        muv::PackOptions options;
        std::vector<std::uint32_t> selFaces;
        muv::PackResult result;
        std::vector<muv::Vec2> before;
        std::uint64_t revision = 0;
        std::uint64_t meshHash = 0;
        std::atomic<bool> done{false};
    };
    const auto state = std::make_shared<AsyncPackState>();
    state->mesh = *mesh_;
    state->topo = topology_;
    state->options = options;
    state->selFaces = selectedPackFaces();
    state->before = mesh_->uvs;
    state->revision = meshRevision_;
    state->meshHash = muv::meshContentHash(*mesh_);

    busyComputing_ = true;
    setCursor(Qt::WaitCursor);
    emit asyncOpStarted(QString::fromUtf8("自动打包"));

    // 批次 49：宿主嵌入 Qt（3ds Max 插件）下，QFutureWatcher / QtConcurrent 的完成投递（posted event）
    // 存在收不到的情况：状态栏停在“后台计算进行中”，busy 卡死且结果永不提交。
    // 改为标准 std::thread 跑计算 + QTimer 轮询完成标志（定时器走宿主消息泵 WM_TIMER，
    // 与 SceneSync 心跳同机制），完成回调仍在 UI 线程执行。
    auto* poll = new QTimer(this);
    poll->setInterval(20);
    auto finish = [this, state, poll]() {
        poll->stop();
        poll->deleteLater();
        unsetCursor();
        busyComputing_ = false;
        const muv::PackResult& res = state->result;
        if (!res.ok) {
            emit asyncOpFinished(QString::fromUtf8("自动打包"), false, QString::fromStdString(res.error));
            return;
        }
        // 完成校验：版本号 + 整个网格内容指纹；期间任何编辑 / 撤回 / 切换对象都会使结果过期。
        if (state->revision != meshRevision_ || !mesh_ || state->meshHash != muv::meshContentHash(*mesh_)) {
            emit asyncOpFinished(QString::fromUtf8("自动打包"), false,
                                 QString::fromUtf8("后台计算期间网格已变化，结果已丢弃，请重试"));
            return;
        }
        mesh_->uvs = state->mesh.uvs;
        refreshAfterMeshEdit(false);
        commitCoordinateChange(state->before);
        QString msg;
        const QString prefix = state->selFaces.empty() ? QString::fromUtf8("打包") : QString::fromUtf8("局部打包");
        if (res.movedUvs == 0) {
            msg = QString::fromUtf8("%1：UV 已处于最优布局，无需移动（%2 chart · 利用率 %3%）")
                      .arg(prefix)
                      .arg(res.charts)
                      .arg(static_cast<double>(res.utilization) * 100.0, 0, 'f', 1);
        } else {
            msg = QString::fromUtf8("%1完成 · %2 chart · 移动 %3 UV · 利用率 %4%%5")
                      .arg(prefix)
                      .arg(res.charts)
                      .arg(static_cast<qulonglong>(res.movedUvs))
                      .arg(static_cast<double>(res.utilization) * 100.0, 0, 'f', 1)
                      .arg(state->options.preserve3DRatio ? QString::fromUtf8(" · 已统一密度") : QString());
        }
        emit asyncOpFinished(QString::fromUtf8("自动打包"), true, msg);
    };
    connect(poll, &QTimer::timeout, this, [state, finish]() {
        if (state->done.load(std::memory_order_acquire)) {
            finish();
        }
    });
    std::thread([state]() {
        state->result = muv::packUvIslands(state->mesh, state->topo, state->options, state->selFaces);
        state->done.store(true, std::memory_order_release);
    }).detach();
    poll->start();
    return true;
}

bool UVViewport::startAsyncUnwrap(muv::UnwrapMethod method, int iterations, bool normalizeDensity,
                                  bool packCharts, const muv::PackOptions& pack)
{
    if (busyComputing_) {
        return false;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        return false;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    if (seams_.built() && seams_.surface().faceCount() != mesh_->faces.size()) {
        rebuildSeams();
    } else if (!seams_.built()) {
        rebuildSeams();
    }

    struct AsyncUnwrapState {
        muv::Mesh mesh;
        muv::UvTopology topo;
        muv::SeamSet seams;
        muv::UnwrapOptions options;
        std::vector<std::uint32_t> selFaces;
        muv::UvState before;
        muv::UnwrapResult result;
        std::uint64_t revision = 0;
        std::uint64_t meshHash = 0;
        std::uint64_t seamHash = 0;
        std::atomic<bool> done{false};
    };
    const auto state = std::make_shared<AsyncUnwrapState>();
    state->mesh = *mesh_;
    state->topo = topology_;
    state->seams = seams_;
    state->revision = meshRevision_;
    state->meshHash = muv::meshContentHash(*mesh_);
    state->seamHash = seamFingerprint();
    state->options.method = method;
    state->options.iterations = iterations;
    state->options.normalizeDensity = normalizeDensity;
    state->options.packCharts = packCharts;
    state->options.preservePlacement = !packCharts;
    state->options.autoOrientCharts = true;
    state->options.autoCutClosedShells = true;
    state->options.pack = pack;
    state->options.edgeConstraints = collectEdgeConstraints3d();
    if (!state->options.edgeConstraints.empty() && state->options.packCharts) {
        state->options.pack.rotateCharts = false;
    }
    state->selFaces = selectedFaceIndices();
    state->before = muv::UvState::capture(*mesh_);

    busyComputing_ = true;
    setCursor(Qt::WaitCursor);
    emit asyncOpStarted(QString::fromUtf8("自动展开"));

    // 同 startAsyncPack（批次 49）：std::thread + QTimer 轮询完成标志，摆脱 QFutureWatcher 投递依赖。
    auto* poll = new QTimer(this);
    poll->setInterval(20);
    auto finish = [this, state, poll]() {
        poll->stop();
        poll->deleteLater();
        unsetCursor();
        busyComputing_ = false;
        const muv::UnwrapResult& res = state->result;
        if (!res.ok) {
            if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
                rebuildTopology();
            }
            emit asyncOpFinished(QString::fromUtf8("自动展开"), false, QString::fromStdString(res.error));
            return;
        }
        // 完成校验：版本号 + 网格内容指纹 + 接缝指纹；期间任何编辑 / 撤回 / 切对象都会使结果过期。
        if (state->revision != meshRevision_ || !mesh_ || state->meshHash != muv::meshContentHash(*mesh_)
            || state->seamHash != seamFingerprint()) {
            emit asyncOpFinished(QString::fromUtf8("自动展开"), false,
                                 QString::fromUtf8("后台计算期间网格已变化，结果已丢弃，请重试"));
            return;
        }
        *mesh_ = state->mesh;
        topology_ = state->topo;
        if (!state->options.edgeConstraints.empty()) {
            restoreEdgeConstraintsFrom3d(state->options.edgeConstraints);
        }
        // 展平后以最终 UV 断裂同步 3D seam（打包不改变连通性）。
        if (seams_.built() && seams_.surface().faceCount() == mesh_->faces.size()) {
            seams_.syncAllFromUv(*mesh_);
        }
        refreshAfterMeshEdit(true);
        commitTopologyChange(state->before);
        emit asyncOpFinished(QString::fromUtf8("自动展开"), true,
                             QString::fromUtf8("展平 %1 chart · 最大拉伸 %2").arg(res.charts).arg(res.maxStretch, 0, 'f', 3));
    };
    connect(poll, &QTimer::timeout, this, [state, finish]() {
        if (state->done.load(std::memory_order_acquire)) {
            finish();
        }
    });
    std::thread([state]() {
        state->result = muv::unwrapUv(state->mesh, state->topo, &state->seams, state->selFaces, state->options);
        state->done.store(true, std::memory_order_release);
    }).detach();
    poll->start();
    return true;
}

bool UVViewport::startAsyncRelax(muv::UnwrapMethod method, int iterations, float strength)
{
    if (busyComputing_) {
        return false;
    }
    if (!mesh_ || mesh_->faces.empty()) {
        return false;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }

    struct AsyncRelaxState {
        muv::Mesh mesh;
        muv::UvTopology topo;
        muv::UnwrapMethod method = muv::UnwrapMethod::ARAP;
        int iterations = 150;
        float strength = 0.85f;
        std::vector<std::uint32_t> selFaces;
        std::vector<std::uint32_t> selUvs;
        std::vector<std::uint8_t> pinned;
        std::vector<muv::EdgeConstraint> uvCons;
        std::vector<muv::Vec2> before;
        muv::UnwrapResult result;
        std::uint64_t revision = 0;
        std::uint64_t meshHash = 0;
        std::uint64_t seamHash = 0;
        std::atomic<bool> done{false};
    };
    const auto state = std::make_shared<AsyncRelaxState>();
    state->mesh = *mesh_;
    state->topo = topology_;
    state->method = method;
    state->iterations = iterations;
    state->strength = strength;
    state->selFaces = selectedFaceIndices();
    if (method == muv::UnwrapMethod::ARAP) {
        state->selUvs = muv::selectedUvVertices(*mesh_, topology_, selection_);
        state->pinned = pinned_;
        state->uvCons = collectEdgeConstraintsUv();
    }
    state->before = mesh_->uvs;
    state->revision = meshRevision_;
    state->meshHash = muv::meshContentHash(*mesh_);
    state->seamHash = seamFingerprint();

    busyComputing_ = true;
    setCursor(Qt::WaitCursor);
    emit asyncOpStarted(QString::fromUtf8("优化松弛"));

    auto* poll = new QTimer(this);
    poll->setInterval(20);
    auto finish = [this, state, poll]() {
        poll->stop();
        poll->deleteLater();
        unsetCursor();
        busyComputing_ = false;
        const muv::UnwrapResult& res = state->result;
        if (!res.ok) {
            emit asyncOpFinished(QString::fromUtf8("优化松弛"), false, QString::fromStdString(res.error));
            return;
        }
        if (state->revision != meshRevision_ || !mesh_ || state->meshHash != muv::meshContentHash(*mesh_)
            || state->seamHash != seamFingerprint()) {
            emit asyncOpFinished(QString::fromUtf8("优化松弛"), false,
                                 QString::fromUtf8("后台计算期间网格已变化，结果已丢弃，请重试"));
            return;
        }
        mesh_->uvs = state->mesh.uvs;
        refreshAfterMeshEdit(false);
        commitCoordinateChange(state->before);
        const QString msg = (lastEditBefore_ == lastEditAfter_)
                                ? QString::fromUtf8("当前 UV 已符合 3D 比例，无需调整（%1 个孤岛）").arg(res.charts)
                                : QString::fromUtf8("处理 %1 个孤岛").arg(res.charts);
        emit asyncOpFinished(QString::fromUtf8("优化松弛"), true, msg);
    };
    connect(poll, &QTimer::timeout, this, [state, finish]() {
        if (state->done.load(std::memory_order_acquire)) {
            finish();
        }
    });
    std::thread([state]() {
        if (state->method == muv::UnwrapMethod::ARAP) {
            const std::vector<std::uint32_t>* targets = state->selUvs.empty() ? nullptr : &state->selUvs;
            const std::vector<muv::EdgeConstraint>* cons = state->uvCons.empty() ? nullptr : &state->uvCons;
            state->result = muv::optimizeRelaxUv(state->mesh, state->topo, state->selFaces, state->iterations,
                                                 state->strength, &state->pinned, targets, cons);
        } else {
            state->result = muv::relaxUv(state->mesh, state->topo, state->selFaces, state->method, state->iterations);
        }
        state->done.store(true, std::memory_order_release);
    }).detach();
    poll->start();
    return true;
}

muv::TexelDensityStats UVViewport::selectedDensity(float textureSize) const
{
    muv::TexelDensityStats stats;
    if (!mesh_ || mesh_->faces.empty()) {
        return stats;
    }
    const std::vector<std::uint32_t> faces = selectedFaceIndices();
    stats = muv::measureTexelDensity(*mesh_, faces, textureSize);
    if (topology_.built() && topology_.faceCount() == mesh_->faces.size() && topology_.islandCount() > 0) {
        std::vector<std::uint8_t> seen(topology_.islandCount(), 0);
        if (faces.empty()) {
            for (std::uint32_t f = 0; f < mesh_->faces.size(); ++f) {
                const std::uint32_t isl = topology_.faceIsland(f);
                if (isl < seen.size() && !seen[isl]) {
                    seen[isl] = 1;
                    ++stats.islands;
                }
            }
        } else {
            for (const std::uint32_t f : faces) {
                if (f >= mesh_->faces.size()) {
                    continue;
                }
                const std::uint32_t isl = topology_.faceIsland(f);
                if (isl < seen.size() && !seen[isl]) {
                    seen[isl] = 1;
                    ++stats.islands;
                }
            }
        }
    }
    return stats;
}

muv::DensityScaleResult UVViewport::unifySelectedDensity(double targetDensity, float textureSize)
{
    muv::DensityScaleResult res;
    if (busyComputing_ || !mesh_ || mesh_->faces.empty()) {
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const std::vector<muv::Vec2> before = mesh_->uvs;
    const std::vector<std::uint32_t> selFaces = selectedFaceIndices();
    res = muv::uniformTexelDensity(*mesh_, topology_, selFaces, targetDensity, textureSize);
    if (!res.ok) {
        return res;
    }
    refreshAfterMeshEdit(false);
    commitCoordinateChange(before);
    return res;
}

muv::ToolResult UVViewport::runUvTool(const UvToolFn& fn)
{
    muv::ToolResult res;
    if (busyComputing_) {
        res.error = "后台计算进行中，请稍候";
        return res;
    }
    if (!mesh_ || !editable_ || !fn) {
        res.error = "readonly or empty mesh";
        return res;
    }
    if (!topology_.built() || topology_.vertexCount() != mesh_->uvs.size()) {
        rebuildTopology();
    }
    const muv::UvState beforeState = muv::UvState::capture(*mesh_);
    const std::vector<muv::Vec2> beforeUvs = mesh_->uvs;
    muv::Mesh work = *mesh_;
    res = fn(work, topology_, selection_);
    if (!res.ok) {
        return res;
    }
    bool topoChanged = work.uvs.size() != mesh_->uvs.size();
    if (!topoChanged && work.corners.size() == mesh_->corners.size()) {
        for (std::size_t i = 0; i < work.corners.size(); ++i) {
            if (work.corners[i].uv != mesh_->corners[i].uv) {
                topoChanged = true;
                break;
            }
        }
    }
    // 面结构变化（如 UDIM 复制追加面）同样属于拓扑变化，且必须整体写回 faces。
    const bool faceChanged = work.faces.size() != mesh_->faces.size();
    if (faceChanged) {
        topoChanged = true;
    }
    bool changed = topoChanged;
    if (!changed && work.uvs.size() == beforeUvs.size()) {
        for (std::size_t i = 0; i < work.uvs.size(); ++i) {
            if (work.uvs[i] != beforeUvs[i]) {
                changed = true;
                break;
            }
        }
    }
    if (!changed) {
        res.changed = 0;
        return res;
    }
    mesh_->uvs = std::move(work.uvs);
    mesh_->corners = std::move(work.corners);
    if (faceChanged) {
        mesh_->faces = std::move(work.faces);
    }
    if (topoChanged) {
        refreshAfterMeshEdit(true);
        rebuildSeams();
        commitTopologyChange(beforeState, res.appendedFaceSources);
    } else {
        refreshAfterMeshEdit(false);
        commitCoordinateChange(beforeUvs);
    }
    return res;
}

muv::ToolResult UVViewport::runSelectionTool(const SelectionToolFn& fn)
{
    muv::ToolResult res;
    if (!mesh_ || !topology_.built()) {
        res.error = "no mesh";
        return res;
    }
    res = fn(*mesh_, topology_, selection_);
    if (res.ok) {
        notifySelectionChanged(true);
        update();
    }
    return res;
}

void UVViewport::paintGL()
{
    if (!glReady_) {
        return;
    }
    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0, static_cast<GLsizei>(width() * dpr), static_cast<GLsizei>(height() * dpr));
    if (meshDirty_ || !buffersBuilt_) {
        rebuildRenderData();
    } else {
        if (posVboDirty_) {
            posVboDirty_ = false;
            const std::uint32_t first = posDirtyFirst_;
            const std::uint32_t last = posDirtyLast_;
            posDirtyFirst_ = (std::numeric_limits<std::uint32_t>::max)();
            posDirtyLast_ = 0;
            flushVertexRange(first, last);
        }
        if (selectionBatchesDirty_) {
            rebuildSelectionBatches();
        }
        if (stateVboDirty_) {
            uploadStateVbo();
        }
        if (heatVboDirty_) {
            heatVboDirty_ = false;
            uploadHeatData();
        }
    }

    glClearColor(0.098f, 0.104f, 0.118f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);

    const float vpW = static_cast<float>(width());
    const float vpH = static_cast<float>(height());
    const float pxPerUnit = camera_.pixelsPerUnit();
    const muv::Vec2 c = camera_.center();
    const QVector4D view(c.u, c.v, vpW * 0.5f / pxPerUnit, vpH * 0.5f / pxPerUnit);

    drawGrid(view);

    buildOverlay();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    drawFaces(view);
    drawWire(view);
    drawOverlay(view);
    glDisable(GL_BLEND);

    // 右键热盒覆盖层：半透明暗盘 / 放射引导线 / 8 方向胶囊按钮（QPainter 绘制文字）。
    if (hotboxActive_) {
        // 复位 GL 纹理单元 / VAO / 程序状态：避免前面网格绘制留在 TEXTURE1 的状态污染 QPainter 字形图集。
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, 0);
        glBindVertexArray(0);
        glUseProgram(0);
        // 纹理上传曾把 UNPACK_ALIGNMENT 设为 1（背景 / 棋盘格）：QPainter 字形图集上传按默认 4 对齐，
        // 不还原会把部分字形纹理行错位，表现为随机缺笔划 / 乱码。
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        drawHotbox(painter);
        painter.end();
    }
}

void UVViewport::resizeGL(int w, int h)
{
    // 控件首次拿到真实尺寸后补一次适配视图（构造阶段尺寸尚未确定）。
    if (needsInitialFrame_ && w > 32 && h > 32) {
        frameAll();
    }
}

void UVViewport::emitCursorAt(const QPoint& pos)
{
    const muv::Vec2 world = camera_.screenToWorld(
        muv::Vec2{static_cast<float>(pos.x()), static_cast<float>(pos.y())},
        static_cast<float>(width()), static_cast<float>(height()));
    emit cursorUvChanged(world.u, world.v);
}
