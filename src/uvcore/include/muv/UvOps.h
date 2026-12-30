#pragma once

#include "muv/Mesh.h"
#include "muv/Seams.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace muv {

/// 沿选中的 UV 边切割（Split UV Verts / Break）的结果。
struct SplitResult {
    bool ok = false;
    std::size_t splitEdges = 0;     ///< 实际处理的切割边数（2 面及以上共享的内部 UV 边）
    std::size_t newUvVertices = 0;  ///< 新增 UV 顶点数
    std::size_t affectedFaces = 0;  ///< UV 引用发生变化的面数
};

/// 割缝切割：沿选中 UV 边把两侧面在端点处分离（UV 坐标保持不变，复制 UV 顶点索引）。
/// 同时把对应 3D 边标记为 seam（若提供 seams）。拓扑重建后通过 topo 返回。
SplitResult splitAlongUvEdges(Mesh& mesh,
                              UvTopology& topo,
                              const std::vector<std::uint32_t>& uvEdges,
                              SeamSet* seams = nullptr);

/// 提取选中面集合的外边界内部 UV 边（一侧在选中面内、一侧在选中面外的 UV 内部连续边）。
std::vector<std::uint32_t> collectFaceSelectionBoundaryUvEdges(const Mesh& mesh,
                                                               const UvTopology& topo,
                                                               const std::vector<std::uint8_t>& selectedFaces);

/// 按选中面集合的外边界切开并分离出独立 UV 壳。
SplitResult splitAlongSelectedFaceBoundary(Mesh& mesh,
                                           UvTopology& topo,
                                           const std::vector<std::uint8_t>& selectedFaces,
                                           SeamSet* seams = nullptr);

/// 按当前选区（顶点 / 边 / 面）切开并创建独立 UV 壳：
/// - 顶点模式：优先取所有角点均被选中的面，若无完整面则取所有包含选中顶点的关联面，沿其外边界内部 UV 边切开；
/// - 面/孤岛模式：沿选中面集合外边界内部 UV 边切开；
/// - 边模式：直接沿选中内部 UV 边切开。
SplitResult createUvShellFromSelection(Mesh& mesh,
                                       UvTopology& topo,
                                       const Selection& sel,
                                       SeamSet* seams = nullptr);

/// 焊合选中 UV 顶点的结果。
struct WeldResult {
    bool ok = false;
    std::size_t weldedVertices = 0;  ///< 被合并掉的 UV 顶点数
    std::size_t removedVertices = 0; ///< 压缩时删除的未引用 UV 顶点总数
    std::size_t affectedFaces = 0;   ///< UV 引用发生变化的面数
};

/// 焊合（Weld）：把候选 UV 顶点中坐标距离 ≤ tolerance 的顶点合并到代表顶点（组内最小索引，
/// 坐标取代表原值），并压缩删除未引用 UV 顶点；tolerance ≤ 0 时仅合并坐标完全相同的顶点。
/// 受影响 3D 边的 seam 标记按新的 UV 连续性重新同步（若提供 seams）。
WeldResult weldUvVertices(Mesh& mesh,
                          UvTopology& topo,
                          const std::vector<std::uint32_t>& uvIndices,
                          float tolerance = 0.0f,
                          SeamSet* seams = nullptr);

/// 原地拓扑缝合（Sew）的结果。
struct SewResult {
    bool ok = false;
    bool usedFallbackWeld = false;   ///< true 表示无 3D 共享顶点配对，回退到了容差焊接
    std::size_t weldedVertices = 0;  ///< 被合并掉的 UV 顶点数
    std::size_t removedVertices = 0; ///< 压缩时删除的未引用 UV 顶点总数
    std::size_t affectedFaces = 0;   ///< UV 引用发生变化的面数
    std::size_t clearedSeams = 0;    ///< 因缝合清除的 seam 边数（若提供 seams）
};

/// 原地拓扑缝合（Sew）：
/// 1. 优先按「共享同一 3D 顶点索引」进行拓扑缝合：
///    - 若传入 selectedEdges（边模式选中的 UV 边），查找每条选中 UV 边界边对应的 3D 共享边对侧 UV 边，
///      将对应端点（共享同一 3D 顶点索引）配对并在原地合并到组内中点；
///    - 若未传入 selectedEdges（点/面/孤岛模式），优先合并同属 selectedVertices 且共享同一 3D 顶点的 UV 顶点；
///      若仅选中单侧 UV 顶点，则自动匹配共享同一 3D 顶点的对侧 UV 顶点，在原地合并到组内中点；
///    - 合并后压缩未引用 UV 顶点、重建拓扑，并同步清除已连续 3D 边的 seam 标记。
/// 2. 若无 3D 共享顶点配对可缝合，则回退到 weldUvVertices(..., fallbackTolerance, seams)（默认容差 1e-4f）。
SewResult sewUv(Mesh& mesh,
                UvTopology& topo,
                const std::vector<std::uint32_t>& selectedEdges,
                const std::vector<std::uint32_t>& selectedVertices,
                float fallbackTolerance = 1e-4f,
                SeamSet* seams = nullptr);

/// 移动并缝合（Move & Stitch）的结果。
struct StitchResult {
    bool ok = false;
    bool rigidMoved = false;  ///< 是否对源孤岛做了刚体/相似变换（不同孤岛时为 true）
    float angleRadians = 0.0f;
    float scaleFactor = 1.0f; ///< 等比缩放匹配系数（lenT / lenS，用于对齐目标岛像素密度）
    Vec2 offset{};
    std::size_t movedUvs = 0;
    std::size_t weldedVertices = 0;
    std::size_t stitchedEdges = 0; ///< 实际缝合的边对数
    std::uint32_t sourceIsland = kInvalidIndex;
    std::uint32_t targetIsland = kInvalidIndex;
    std::string error;             ///< 失败原因（UTF-8）
};

/// 移动并缝合：sourceEdge 与 targetEdge 均为 UV 边界边（仅一侧有面，两侧岛的边缘）。
/// - 不同孤岛：把源边所在的整个 UV 孤岛按目标边长比例（Texel Density）等比缩放 + 旋转 + 平移，
///   使源边两端点对齐到目标边两端点（在两种端点对应中选旋转角绝对值较小者），再把两条边的端点焊成同一对 UV 顶点；
/// - 同一孤岛（已通过先前焊缝连通）：不移动，仅把源边端点焊合到目标边端点。
/// 完成后重建 topo，并同步受影响 3D 边的 seam 标记（缝合处清除 seam）。
StitchResult moveAndStitchUv(Mesh& mesh,
                             UvTopology& topo,
                             std::uint32_t sourceEdge,
                             std::uint32_t targetEdge,
                             SeamSet* seams = nullptr);

/// 批量移动并缝合（Multi-Stitch）配置。
struct MultiStitchOptions {
    bool rotate = true;        ///< 是否允许旋转对齐（false 时只做平移 + 可选缩放）
    bool scaleToMatch = false; ///< 是否等比缩放匹配边长（默认关闭，保持保守不产生剧烈畸变）
    bool clearSeams = true;    ///< 缝合后按 UV 连续性同步并清除已缝合 3D 边上的 seam 标记
    double minScale = 0.25;    ///< scaleToMatch 时允许的最小等比缩放系数（防止塌缩）
    double maxScale = 4.0;     ///< scaleToMatch 时允许的最大等比缩放系数（防止剧烈拉伸）
    double weldTolerance = 1e-4; ///< 允许焊接的端点绝对距离（UV 单位）
    double weldRelative = 0.05;  ///< 允许焊接的端点距离相对边长上限（超出则视为冲突边，安全跳过）
};

/// 批量移动并缝合（Multi-Stitch）结果统计。
struct MultiStitchResult {
    bool ok = false;
    std::size_t candidatePairs = 0;  ///< 识别出的有效缝合边对数（3D 共享边两侧 UV 断开）
    std::size_t stitchedEdges = 0;   ///< 实际完成焊接的缝合边对数
    std::size_t mergedIslands = 0;   ///< 被刚体移动并成功并入的孤岛数
    std::size_t scaledIslands = 0;   ///< 移动时执行了不等长等比缩放匹配的孤岛数
    std::size_t skippedEdges = 0;    ///< 被安全跳过的选中边 / 冲突边对数
    std::size_t selfStitched = 0;    ///< 同一孤岛内部自缝合（原地焊接）边对数
    std::size_t groups = 0;          ///< 处理的孤岛连接分量组数
    std::size_t movedUvs = 0;        ///< 参与刚体变换的 UV 顶点数（每个孤岛至多移动一次）
    std::size_t weldedVertices = 0;  ///< 被合并掉的 UV 顶点数
};

/// 批量移动并缝合：一次处理多条（可互不相连的）选中接缝边，把对应 UV 孤岛批量对齐并缝合。
/// - 只处理“3D 边恰有 2 个相邻面、且两侧 UV 边处于断开处”的有效缝合边；3D 边界边、非流形边、
///   已焊接的内部 UV 边一律安全跳过；
/// - 孤岛按「共享 UV 顶点连通分量」划分（不按面边连通），避免 bowtie 共享顶点被撕裂；
/// - 跨孤岛缝合边按连接分量分组，每组选 UV 面积最大的孤岛作稳定锚点（不动），按 BFS 顺序把相邻孤岛
///   通过刚体变换（平移 + 旋转；同一孤岛对多条选中缝合边时按最小二乘 / 质心对齐）贴合后合并 UV 顶点索引；
/// - 变换为纯旋转 + 平移（可选正等比缩放），不引入镜像，因此不会产生翻面；
/// - 同一孤岛内部的自缝合边退化为安全原地焊接（仅当两端点已对齐时合并），不破坏整岛刚体位置；
/// - 环状 / 多路冲突边只允许每个孤岛刚体移动一次，残差超出容差的边对安全跳过，避免死循环或拉飞顶点。
/// 完成后重建 topo，并按 UV 连续性同步受影响 3D 边的 seam 标记（缝合处清除 seam）。
MultiStitchResult multiStitchUv(Mesh& mesh,
                                UvTopology& topo,
                                const std::vector<std::uint32_t>& selectedEdges,
                                SeamSet* seams = nullptr,
                                const MultiStitchOptions& options = MultiStitchOptions{});

/// 自动配对移动并缝合（Move & Sew）：
/// - 选中 1 条或多条 UV 边时，优先通过 3D 拓扑共享边自动查找对侧 UV 边：
///   - 仅选中 1 条边且形成 1 对有效拓扑配对 → 固定当前选中边所在的 UV 壳不动，把对侧 UV 壳等比缩放并移动缝合过来；
///   - 同时选中配对双边形成 1 对有效拓扑配对 → 较小 UV 面积孤岛移向较大孤岛并等比缩放匹配密度；
///   - ≥2 对有效拓扑配对 → 调用 multiStitchUv（开启 scaleToMatch 匹配像素密度）；
/// - 仅当选中刚好 2 条有效 UV 边界边且均未形成拓扑配对时，回退到显式双边 moveAndStitchUv；
/// - 失败时在 StitchResult::error 中给出明确原因（如 3D 边界边无对侧共享面、边已缝合等）。
StitchResult moveAndStitchSelectedEdges(Mesh& mesh,
                                        UvTopology& topo,
                                        const std::vector<std::uint32_t>& selectedEdges,
                                        SeamSet* seams = nullptr);

} // namespace muv
