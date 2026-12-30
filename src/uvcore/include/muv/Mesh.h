#pragma once

#include "muv/Types.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// 多边形面：引用 corners 数组中的一段连续区间。
struct Face {
    std::uint32_t firstCorner = 0;
    std::uint32_t cornerCount = 0;
    std::uint32_t material = 0;
    /// 3ds Max 平滑组位掩码（bit0 = 第 1 组 … bit31 = 第 32 组；0 = 未指定平滑组）。
    /// 由 Max 桥接层从 MNMesh/Mesh 的 smGroup 直接读取；“按平滑组切缝”依此判定边界。
    std::uint32_t smoothing = 0;
};

/// 面角（loop / face-corner）：把“顶点位置”和“UV 坐标”解耦，天然表达接缝（Seam）。
/// 与 3ds Max 的映射关系：
///   - Editable Poly : MNMesh 的 L（MNMeshFace 角）/ MNMap 的 uv 索引（MNMapFace）
///   - Editable Mesh : Mesh::faces 的 TVFace（a/b/c/...）+ Mesh::map[ch].tv
struct Corner {
    std::uint32_t vertex = 0; ///< positions 索引
    std::uint32_t uv = 0;     ///< uvs 索引
};

/// CPU 端 UV 网格快照。Phase 1 只做数据容器与基础查询，
/// Phase 2 的 Max 桥接层（MNMesh / Mesh -> Mesh）和 Phase 5 的算法都以此结构为唯一输入输出。
class Mesh {
public:
    std::vector<Vec3> positions;
    std::vector<Vec2> uvs;
    std::vector<Face> faces;
    std::vector<Corner> corners;

    void clear();
    bool empty() const { return faces.empty(); }

    std::uint32_t addPosition(const Vec3& p);
    std::uint32_t addUv(const Vec2& t);

    /// 追加一个面；indices 必须已经存在于 positions / uvs 中。smoothing 为 3ds Max 平滑组位掩码。
    std::uint32_t addFace(const std::uint32_t* faceVertices,
                          const std::uint32_t* faceUvs,
                          std::uint32_t count,
                          std::uint32_t material = 0,
                          std::uint32_t smoothing = 0);

    /// 便捷重载：为单个面同时追加独立的顶点和 UV（不共享索引）。
    std::uint32_t addPolygon(const std::vector<Vec3>& pts,
                             const std::vector<Vec2>& faceUvs,
                             std::uint32_t material = 0,
                             std::uint32_t smoothing = 0);

    Rect2 uvBounds() const;
    Rect2 positionBounds() const;

    std::size_t vertexCount() const { return positions.size(); }
    std::size_t uvCount() const { return uvs.size(); }
    std::size_t faceCount() const { return faces.size(); }
    std::size_t cornerCount() const { return corners.size(); }

    /// 以扇形三角化估算的三角形数（sum(cornerCount - 2)），用于统计与后续 GPU 索引构建。
    std::size_t triangleCount() const;
};

/// 网格内容指纹（FNV-1a 64）：覆盖 positions / uvs / faces / corners 的尺寸与全部字段字节。
/// 用于后台异步任务完成时判断结果是否仍对应当前网格（任何坐标 / 拓扑 / 材质改动都会改变指纹）。
std::uint64_t meshContentHash(const Mesh& mesh);

} // namespace muv
