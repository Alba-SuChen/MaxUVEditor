#pragma once

#include "muv/Mesh.h"
#include "muv/Seams.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"

#include <cstdint>
#include <string>
#include <vector>

namespace muv {

/// 对齐方式（6 向包围盒对齐）。
enum class AlignEdge {
    MinU = 0,
    MaxU = 1,
    MinV = 2,
    MaxV = 3,
    CenterU = 4,
    CenterV = 5
};

/// 摆正参考轴。
enum class OrientAxis {
    Auto = 0, ///< 优先取接近水平的较长边界边，否则取最长边界边，摆到水平
    U = 1,    ///< 最长边界边摆到水平（U 轴）
    V = 2     ///< 最长边界边摆到竖直（V 轴）
};

/// 创建投影类型。
enum class ProjectionKind {
    Planar = 0,      ///< 平面投影（axis 0=X 1=Y 2=Z 法向）
    Cylindrical = 1, ///< 柱面投影（axis 为柱轴）
    Spherical = 2,   ///< 球面投影（axis 仅作兼容参数，忽略）
    Box = 3          ///< 自动 6 向盒式投影（按面法线主轴分组，UV 拆成 6 区）
};

/// 通用工具结果。
struct ToolResult {
    bool ok = false;
    int changed = 0; ///< 被改动的 UV 顶点数（孤岛类操作为移动的孤岛数 / 面类为面数，见各函数注释）
    int islands = 0; ///< 参与的孤岛数
    std::string error;
    /// 本次工具向网格**追加**的面（按追加顺序）各自对应的源面索引；仅复制类工具（如 copyUdim）填写。
    /// 3ds Max 侧据此克隆几何面，使新 UV 面在场景中有对应的 3D 面。
    std::vector<std::uint32_t> appendedFaceSources;
    /// 附加说明（成功时可选）：例如“无平滑组数据，已回退按角度近似”；面板会在完成消息后追加。
    std::string note;
};

// 说明：各工具的“参与范围”均取 selection 的活动掩码；
// selection.empty() 时视为全部 UV。所有函数只修改 mesh.uvs 坐标，不改变拓扑。

/// 翻转（镜像）：horizontal=true 沿 U 轴镜像，否则沿 V 轴镜像。changed = 修改的 UV 顶点数。
ToolResult flipUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel, bool horizontal);

/// 对齐：把所选孤岛（无选区时为全部孤岛）的包围盒对齐到它们的整体包围盒。
/// 至少 2 个孤岛才有效。changed = 移动的孤岛数。
ToolResult alignIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, AlignEdge edge);

/// 分布：≥2 个孤岛沿 U/V 均分排布（≥3 且空间充足时保持首尾均分；空间不足/重叠或 2 个重叠孤岛时按安全间距排开）。
/// horizontal=true 沿 U，否则沿 V。changed = 移动的孤岛数。
ToolResult distributeIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, bool horizontal);

/// 拉直 UV 边：边模式取选中的 UV 边（其他模式取两端均在选区内的 UV 边），按连通分量分类为
/// 水平 / 垂直边链（无分支链按主方向 45° 分界；带分支边网逐边按 |du|>=|dv| 归类），
/// 水平链对齐到同一 V、垂直链对齐到同一 U；pin 顶点保持不动并作为所在链的基准；
/// 带面翻转 / 塌缩二分回退保护。changed = 修改的 UV 顶点数，islands = 涉及孤岛数。
ToolResult straightenEdges(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           const std::vector<std::uint8_t>* pinned = nullptr);

/// 摆正：按参考轴旋转所选孤岛（无选区时为全部孤岛），使其边界主方向与坐标轴对齐：
/// - Auto（一键摆正）：优先将最底部线条沿水平方向摆正；
/// - U（水平摆正）：优先选取最长的直角线（若无则选最长边）作为水平参考，且摆正后保证该最长边位于下方；
/// - V（垂直摆正）：优先选取最长的直角线（若无则选最长边）作为垂直参考。
/// changed = 旋转的孤岛数。
ToolResult orientIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel, OrientAxis axis);

/// 按选中边对齐孤岛：在「边」选择模式下取选中的 UV 边，将每条边所属 UV 孤岛绕孤岛中心
/// 做刚体旋转（只旋转不缩放、不拉直、不变形），使该边对齐到坐标轴。
/// - axis == Auto 时对齐到旋转角度最小的最近轴（水平 U 或垂直 V，即 0°/90°/180°/270°）；
/// - axis == U / V 时分别对齐到最近的水平 / 垂直方向；
/// - 多条边属不同孤岛时各自对齐；同一孤岛多选时取首条有效参考边并在 ToolResult::note 提示；
/// - 未选中有效边、非边模式、或参考边长度为 0（退化边）时安全返回且不改动 UV。
/// changed = 旋转的孤岛数，islands = 涉及的有效孤岛数。
ToolResult alignIslandsToSelectedEdge(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                                      OrientAxis axis = OrientAxis::Auto);

/// 单面归一化：每个选中面（无选区时为全部面）的 UV 包围盒独立铺满 [0,1]²。changed = 处理的面数。
ToolResult unitizeFaces(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 归一化：把所选孤岛（无选区时为全部）的 UV 整体等比适配到 [0,1]² 并居中。changed = 修改的 UV 顶点数。
ToolResult normalizeUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 堆叠：把所选孤岛（无选区时为全部）的包围盒各自映射到 [0,1]²（所有孤岛重叠）。changed = 处理的孤岛数。
ToolResult stackIslands(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 吸附到网格：把所选 UV 顶点（无选区时为全部）坐标吸附到 step 网格。changed = 修改的 UV 顶点数。
ToolResult snapUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel, float step);

/// 按网格细分数吸附：把所选 UV 顶点（无选区时为全部）坐标对齐到 1.0 / subdivisions 网格线
/// （使用双精度 round(x * N) / N，与视口网格细分 16/32/64/128/256/512/1024 严格一致）。
/// changed = 修改的 UV 顶点数。
ToolResult snapUvsToGrid(Mesh& mesh, const UvTopology& topo, const Selection& sel, int subdivisions);

/// UDIM 移动：把所选孤岛（无选区时为全部）平移 (du,dv) 个 UV 象限。changed = 移动的孤岛数。
ToolResult moveUdim(Mesh& mesh, const UvTopology& topo, const Selection& sel, int du, int dv);

/// UDIM 分发：按孤岛当前中心 (u,v) 排序，依次放入 10×10 象限（从 startUdim 起编号，如 1001）。
/// 每个孤岛的左下角对齐到目标象限原点并保留原尺寸（超出 1 格时按需外溢）。
/// changed = 移动的孤岛数，islands = 孤岛总数。
ToolResult distributeUdim(Mesh& mesh, const UvTopology& topo, int startUdim = 1001);

/// 创建投影（有显式选区时仅作用于选中面或选中子元素关联面，未选中面 UV 坐标逐位不变；
/// 无选区或 sel == nullptr 时作用于全部面）。
/// axis: 平面/柱面为轴向 0=X 1=Y 2=Z，或 -1 = 自动选轴：
///   - Planar 自动：按目标面面积加权面法线绝对值最大的主轴作投影法向（法线退化时取目标面包围盒最长跨度轴）；
///   - Cylindrical 自动：取目标面包围盒最长跨度轴作柱轴（跨度并列取较大轴号）。
/// Spherical 忽略 axis；changed = 改写的角数。
ToolResult projectUvs(Mesh& mesh, const UvTopology& topo, ProjectionKind kind, int axis = 2,
                      const Selection* sel = nullptr);


// ---- 选区工具（修改 Selection，不修改网格坐标） ----

/// 扩大选区：顶点扩到邻接点；边扩到邻接边；面/孤岛扩到共享 UV 顶点的相邻面。changed = 新增选中数。
ToolResult growSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 缩小选区：移除选区边界一圈。changed = 移除选中数。
ToolResult shrinkSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 选中全部 UV 边界边（切换到边模式）。changed = 选中的边数。
ToolResult selectBoundaryEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 选中 UV 面积为负的翻转面（切换到面模式）。changed = 翻转面数。
ToolResult selectFlippedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 选中 UV 空间中存在严格 2D 重叠的面（切换到面模式，清空旧选区）。
/// 仅共享边界边或共享顶点的正常相邻面不算重叠；退化零面积面安全跳过。changed = 参与重叠的面数。
ToolResult selectOverlappingFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 选中对应 3D 二面角大于 angleDeg 的锐边的 UV 边（切换到边模式，含接缝两侧副本）。
ToolResult selectHardEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel, float angleDeg = 45.0f);

/// 相似面：以当前选中面（或选中顶点/边邻接的面）为模板按形状、边长、内角匹配全部面。changed = 匹配面数。
ToolResult selectSimilarFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel, float tolerance = 0.10f);

// ---- 批次 3：循环边 / 最短路径 / 组切缝 / 碎壳 / 对齐排布 ----

/// 循环边：从当前选中的每条 UV 边出发取直行边链并合并（切换到边模式）。changed = 选中边数。
ToolResult selectEdgeLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel);

/// 最短路径：以当前选中顶点（或边端点）中相距最远的两点为端点，沿 UV 边做 Dijkstra 最短路径。
/// 切换到边模式并选中路径上的边。changed = 路径边数。
ToolResult selectShortestPath(const Mesh& mesh, const UvTopology& topo, Selection& sel);

/// 组边界切缝（拓扑级，重建 UV 角引用）：
///  byMaterial=true 按 3D 边两侧面的材质 ID 差异切开；
///  byMaterial=false（按平滑组）：读取面平滑组位掩码 Face::smoothing（3ds Max 平滑组），
///    相邻两面无公共平滑组位（sg1==0 || sg2==0 || (sg1 & sg2)==0）时切开共享边；
///    若整网格没有任何平滑组数据（Max 未指定 / 非 Max 来源网格），回退按二面角 > angleDeg 近似，
///    并在 ToolResult::note 中注明“已回退按角度近似”。
/// changed = 实际切割的 UV 边数，islands = 新增 UV 顶点数。
ToolResult cutByGroups(Mesh& mesh, const UvTopology& topo, bool byMaterial, float angleDeg = 45.0f);

/// 合并碎壳：按 3D 共享边关系 + 可配置的面积阈值（areaRatio）与面数阈值（maxFaceCount）合并碎壳：
/// - 取消配对边严格等长限制，允许不等边比例下通过无翻转相似变换（旋转 + 等比缩放 + 平移）对齐并焊接共享边；
/// - 若某碎壳无 3D 共享边邻居（纯断开几何），回退平移贴合到最近的大孤岛边界。
/// changed = 合并/移动的孤岛数。
ToolResult mergeSmallShells(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                            float areaRatio = 0.35f, int maxFaceCount = 0);

/// 拉直线：选中的 UV 顶点投影到其最小二乘拟合直线（保持沿线位置）。changed = 修改的 UV 顶点数。
ToolResult linearAlign(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 壳对齐壳：以第一个选中孤岛为参考，其余孤岛按 0/90/180/270 最佳旋转与包围盒对齐重叠。
/// changed = 对齐的孤岛数。
ToolResult alignShellsToShell(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 壳紧贴排：选中孤岛按当前 U 位置依次紧贴排列（无间隙、V 保持）。changed = 移动的孤岛数。
ToolResult snapShellsAdjacent(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 反转固定：对选中 UV 顶点（无选区时对全部 UV）将钉住状态取反（0 <-> 1）。changed = 翻转的 UV 顶点数。
ToolResult invertPinnedUvs(const Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           std::vector<std::uint8_t>& pinned);

/// 聚集壳：将选中的多个 UV 壳（无选区时对全部壳）纯平移靠拢到整体包围盒中心附近（保留各自旋转与比例，不缩放不翻转）。
/// changed = 移动的孤岛数，islands = 参与的孤岛数。
ToolResult gatherShells(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 堆叠并定向壳：先对选中壳执行自动朝向摆正（OrientAxis::Auto），再堆叠对齐到 [0,1]² 中心与边界。
/// changed = 处理的孤岛数，islands = 参与的孤岛数。
ToolResult stackAndOrientShells(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 取消堆叠壳：将彼此中心重叠或包围盒高度重合的选中 UV 壳按小间距水平/网格摊开（纯平移，不改变壳内形状与比例）。
/// changed = 移动的孤岛数，islands = 参与的孤岛数。
ToolResult unstackShells(Mesh& mesh, const UvTopology& topo, const Selection& sel, float gap = 0.02f);

/// 随机化壳：对选中 UV 壳（无选区时对全部壳）施加确定性/可复现的小幅度随机平移偏移与可选微旋转（控制幅度避免飞出视野）。
/// seed == 0 时按当前坐标状态派生确定性种子；seed != 0 时严格按给定种子复现。
/// changed = 变换的孤岛数，islands = 参与的孤岛数。
ToolResult randomizeShells(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           float maxOffset = 0.08f, float maxRotDeg = 12.0f, std::uint32_t seed = 0);

/// 拉直边界：在选中 UV 壳（无选区时对全部壳）上识别外边界边环，将外边界按主方向（水平 / 垂直）
/// 边链拉直并保持角点顺序不翻转、不产生 NaN，内部点必要时轻微松弛过渡。
/// changed = 修改的 UV 顶点数，islands = 参与的孤岛数。
ToolResult straightenBorder(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                            const std::vector<std::uint8_t>* pinned = nullptr);

/// 堆叠相似壳：对选中 UV 壳（无选区时对全部壳）按拓扑相似度（面数、边数、UV/几何顶点数）
/// 及归一化 3D 面积 / 旋转不变包围盒长宽比容差分组；同组内 ≥2 个相似壳以最大/首个壳为基准，
/// 其余壳刚体对齐（旋转 + 平移，不翻转不缩放）叠放上去；不相似的壳保持原位不动。
/// changed = 移动对齐的孤岛数，islands = 参与相似组的孤岛数。
ToolResult stackSimilarShells(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                              float tolerance = 0.10f);

/// 循环 UV：仅在面模式下生效，将每个选中多边形面的 UV 顶点索引（保持几何顶点顺序不变）
/// 整体轮转一格（[u0,u1,u2,u3] → [u1,u2,u3,u0]），连续点击 N 次（N 为面边数）完整还原。
/// changed = 轮转的面数，islands = 涉及的孤岛数。
ToolResult cycleUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 测量像素距离结果（只读查询，不修改 UV 数据、不压撤销栈）。
struct PixelDistanceResult {
    bool ok = false;
    std::uint32_t uvA = kInvalidIndex;
    std::uint32_t uvB = kInvalidIndex;
    int textureWidth = 2048;
    int textureHeight = 2048;
    double du = 0.0;        ///< |uB - uA|（UV 空间）
    double dv = 0.0;        ///< |vB - vA|（UV 空间）
    double uvDist = 0.0;    ///< sqrt(du^2 + dv^2)
    double deltaUPx = 0.0;  ///< du * textureWidth
    double deltaVPx = 0.0;  ///< dv * textureHeight
    double totalPx = 0.0;   ///< sqrt(deltaUPx^2 + deltaVPx^2)
    std::string error;
};

/// 测量像素距离：点模式下选中恰好 2 个 UV 顶点，或边模式下选中恰好 1 条 UV 边，
/// 按给定贴图分辨率（默认 2048×2048）计算 ΔU px / ΔV px / 总欧氏像素距离。
PixelDistanceResult measurePixelDistance(const Mesh& mesh, const UvTopology& topo,
                                         const Selection& sel,
                                         int textureWidth = 2048,
                                         int textureHeight = 0);

/// 匹配 UV（参考 Maya Match UVs）：在选中 UV 点（或选中面/壳包含的 UV 顶点）中，
/// 将距离在容差内的 UV 顶点成对对齐到同一平均坐标（若其中一点固定/钉住则对齐到该参考点）。
/// tolerance <= 0 时按选区包围盒与内部边长自适应计算容差；选区为空或无匹配对时返回 ok=false 且不改 UV。
/// 连续执行 2 次第 2 次改动为 0（幂等）。
/// changed = 移动的 UV 顶点数，islands = 涉及的孤岛数。
ToolResult matchUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                    float tolerance = 0.0f,
                    const std::vector<std::uint8_t>* pinned = nullptr);

/// 对称 UV（参考 Maya Symmetrize UV）：基于当前选中 UV（或其所在壳）的中心 U 轴进行镜像对称化；
/// 选中一侧时以选中侧为源镜像对齐另一侧，选中两侧/全部时将对称配对点对称平均到中心 U 轴两侧；
/// 优先结合 3D X 对称与 UV 镜像最近邻配对，保留共享顶点拓扑，防翻转与 NaN。
/// 选区为空或无明显对称对时返回 ok=false 且不改 UV。
/// changed = 移动的 UV 顶点数，islands = 涉及的孤岛数。
ToolResult symmetrizeUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                         const std::vector<std::uint8_t>* pinned = nullptr);

/// 映射边界（参考 Maya Map UV Border）：对选中 UV 壳（无选区时对全部 UV 壳）的外边界环，
/// 按弧长比例映射到 [0, 1]×[0, 1] 方形边界（保留角点顺序与手性，防止翻转与退化），
/// 并固定边界点对壳内部点做轻量保形/拉普拉斯松弛过渡。
/// 若所选壳无外边界（如封闭球面）或无有效选区，返回 ok=false 且不改 UV；支持幂等。
/// changed = 移动的 UV 顶点数，islands = 处理的孤岛数。
ToolResult mapBorder(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                     const std::vector<std::uint8_t>* pinned = nullptr);

/// 复制 UDIM：把选中孤岛（无选区为全部）连同面复制到 (du,dv) 个象限之外，新增 UV 顶点与面。
/// 拓扑级操作。changed = 复制的面数，islands = 参与的孤岛数。
ToolResult copyUdim(Mesh& mesh, const UvTopology& topo, const Selection& sel, int du = 1, int dv = 0);

/// 一键智能切缝阶段 2（拓扑开缝）结果统计。
struct SmartSeamOpenStats {
    bool ok = false;
    int seamEdgesAdded = 0; ///< 新增 seam 标记的 3D 边数
    int splitEdges = 0;     ///< 实际切开的 UV 边数（多轮累计）
    int newUvVertices = 0;  ///< 新增 UV 顶点数（多轮累计）
    int closedShells = 0;   ///< 已开极点缝的封闭 UV 壳数（0 边界环）
    int tubularShells = 0;  ///< 已开最短纵向缝的筒状 UV 壳数（>=2 边界环）
    int passes = 0;         ///< 实际产生切割的轮数
    std::string error;
};

/// 一键智能切缝阶段 2：在已按硬边 / 材质切开的 UV 网格上自动开隐蔽拓扑缝（对应参考实现 auto_smart_seams 阶段 2）。
/// - 逐个 UV 壳收集 UV 边界环：0 个边界环（封闭壳）沿壳 3D 最长跨度轴取两极，在壳内部 3D 边加权图上求极点隐蔽缝；
/// - >=2 个边界环（筒状 / 环状壳）求首环到其余环的最短加权路径作为纵向缝；
/// - 边权 = 3D 边长 × 锐边偏好（折角越大越低，下限 0.18）× 隐蔽偏好（高于壳质心 Y ×0.88 / 低于壳质心 Z ×0.92）；
/// - 每轮汇总各壳路径并沿对应内部 UV 边调用 splitAlongUvEdges（同步 3D seam），最多 maxPasses 轮（默认 4）。
/// seams 必须已按当前网格主拓扑构建（未构建时自动 build）；topo 失配时自动重建。
SmartSeamOpenStats openClosedTubularShellSeams(Mesh& mesh, UvTopology& topo, SeamSet& seams,
                                               int maxPasses = 4);

// ---- 批次 99：Maya 热盒零散实用项补齐 ----

/// 捕捉和堆叠壳（Snap and Stack Shells）：
/// 按共享 UV 顶点连通分量识别选区中的 UV 壳（空选区或单壳返回 ok=false 且不改 UV），
/// 以最大面积壳的包围盒中心为锚点，将其余选中壳纯刚体平移叠合到参考壳中心（不缩放不翻转，幂等）。
/// changed = 移动的壳数，islands = 参与的壳数。
ToolResult snapAndStackShells(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 捕捉到一起（Snap Together）：
/// 按共享 UV 顶点连通分量识别选区中的 UV 壳（空选区或单壳返回 ok=false 且不改 UV），
/// 固定最大面积壳，将其余选中壳按最近顶点对依次纯刚体平移捕捉贴合到目标壳（不缩放不翻转，幂等）。
/// changed = 移动的壳数，islands = 参与的壳数。
ToolResult snapShellsTogether(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 删除 UV（Delete UVs）：
/// 在 UV 点/面（含孤岛）模式下安全执行 UV 删除/分离清理，不破坏 3D 几何拓扑、不产生悬空索引或 NaN：
/// - 点模式：清理未被引用的孤立选中 UV 顶点，并将被多面共享的选中 UV 顶点按面分离拆开；
///   若选中点仅被单面独占且无法继续删除/分离，返回 ok=false 并给出清晰中文提示；
/// - 面/孤岛模式：将选中面与未选中面共享的 UV 顶点分离，并将选中面 UV 重置为独立零坐标后压缩悬空 UV 顶点；
/// - 空选区或边模式返回 ok=false 并给出清晰中文提示且不改 UV。
ToolResult deleteUvs(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 朝向目标（Orient to Target）：
/// - 边模式下有选中边时：复用 alignIslandsToSelectedEdge 按选中参考边对齐所属 UV 壳；
/// - 点/面/孤岛模式下：选中 >=2 个壳时以最大面积参考壳的主方向角为目标，将其余选中壳绕中心刚体旋转对齐到相同方向；
///   选中 1 个壳时复用 orientIslands(..., OrientAxis::Auto) 对齐到主坐标轴；空选区返回 ok=false。幂等、不翻转。
ToolResult orientShellsToTarget(Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 单轴排布（沿 U 方向排布 / 沿 V 方向排布）：
/// 按共享 UV 顶点连通分量识别作用域内 UV 壳（至少 2 个壳），沿指定单轴紧致排列（间隔 paddingUv），
/// 另一轴坐标逐位保持完全不变。纯平移、不翻转、幂等。
ToolResult layoutShellsAlongAxis(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                                 bool alongU, float paddingUv = 0.004f);

/// 单轴约束展开（沿 U 方向展开 / 沿 V 方向展开）：
/// 仅更新 U 坐标（alongU=true，严格锁定 V 不变）或仅更新 V 坐标（alongU=false，严格锁定 U 不变），
/// 保留 pinned 顶点不动与 edgeConstraints 边约束保护，带防翻转二分回退与 NaN 保护。
ToolResult unfoldAlongAxis(Mesh& mesh, const UvTopology& topo, const Selection& sel,
                           bool alongU,
                           const std::vector<std::uint8_t>* pinned = nullptr,
                           const std::vector<EdgeConstraint>* edgeConstraints = nullptr);

/// 基于法线的映射（Normal-Based Mapping）：
/// 按选中面（无选区时全部面）的面积加权平均 3D 法线建立正交基底做平面投影（自动规避退化零法线），
/// 保持作用域内 3D 顶点共享连续 UV，不污染未选中面，无 NaN。
ToolResult projectNormalBased(Mesh& mesh, const UvTopology& topo, const Selection& sel);

// ---- 批次 99：选择转换与扩缩细分（只修改 Selection，零网格副作用） ----

/// 到包含的边：切换为边模式，仅选中被当前选区完全包含的边（面模式下优先内部边，无内部边则回退全含边）。
ToolResult selectContainedEdges(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到环形边：切换为边模式，沿当前选区关联边扩展平行边环（edgeRing）。
ToolResult selectEdgeRing(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到边周长：切换为边模式，选中当前选区外周长边界边。
ToolResult selectEdgePerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 沿循环方向扩大：沿 edgeLoop 方向单步向外扩展选区（支持点/边/面模式）。
ToolResult growSelectionAlongLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 沿循环方向收缩：沿选区链/带两端单步向内收缩选区（支持点/边/面模式）。
ToolResult shrinkSelectionAlongLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到 UV 周长：切换为点模式，选中当前选区外周长上的 UV 顶点。
ToolResult selectUvPerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到 UV 循环边：切换为点模式，选中当前选区所在循环边（edgeLoop）的全部 UV 顶点。
ToolResult selectUvEdgeLoop(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到面路径：切换为面模式，在当前选区关联面中取最远两面并沿共享 UV 边最短路径选中面带。
ToolResult selectFacePath(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到包含的面：切换为面模式，仅选中全部角点/边均在当前选区内的面。
ToolResult selectContainedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到连接面：切换为面模式，选中与当前选区至少共享 1 个 UV 顶点的全部面。
ToolResult selectConnectedFaces(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到面周长：切换为面模式，选中当前选区覆盖面集中位于外围一圈的面。
ToolResult selectFacePerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel);
/// 到顶点周长：切换为点模式，选中当前选区外周长上的顶点（与 UV 共用点层级）。
ToolResult selectVertexPerimeter(const Mesh& mesh, const UvTopology& topo, Selection& sel);

/// 整数 UDIM 象限坐标（iu = floor(u), iv = floor(v)，标准 UDIM 编号为 1001 + iu + 10 * iv）。
struct UdimTileCoord {
    int iu = 0;
    int iv = 0;
    bool operator==(const UdimTileCoord& o) const { return iu == o.iu && iv == o.iv; }
    bool operator<(const UdimTileCoord& o) const { return iv != o.iv ? iv < o.iv : iu < o.iu; }
};

/// 统计当前网格实际有 UV 分布的整数象限集合（过滤未引用的幽灵 UV 顶点；对落在整数边界的面内缩容差，避免 [0,1]^2 误判到相邻象限）。
std::vector<UdimTileCoord> collectOccupiedUdimTiles(const Mesh& mesh);

} // namespace muv
