#include "muv/MultiMesh.h"

#include <algorithm>
#include <limits>
#include <unordered_map>

namespace muv {

namespace {

bool fitsU32(std::size_t value)
{
    return value <= static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
}

void setError(std::string* error, const char* text)
{
    if (error) {
        *error = text;
    }
}

} // namespace

bool mergeMeshes(const std::vector<const Mesh*>& meshes, MergedMesh& out)
{
    out = MergedMesh{};
    MergedMesh merged;
    merged.parts.reserve(meshes.size());

    std::size_t vBase = 0;
    std::size_t uBase = 0;
    std::size_t cBase = 0;
    std::size_t fBase = 0;
    bool anyFaces = false;

    for (const Mesh* src : meshes) {
        MeshPart part;
        if (!src) {
            merged.parts.push_back(part);
            continue;
        }
        const std::size_t vCount = src->positions.size();
        const std::size_t uCount = src->uvs.size();
        const std::size_t cCount = src->corners.size();
        const std::size_t fCount = src->faces.size();
        if (!fitsU32(vBase + vCount) || !fitsU32(uBase + uCount) || !fitsU32(cBase + cCount)
            || !fitsU32(fBase + fCount)) {
            out = MergedMesh{};
            return false;
        }

        part.vertexStart = static_cast<std::uint32_t>(vBase);
        part.vertexCount = static_cast<std::uint32_t>(vCount);
        part.uvStart = static_cast<std::uint32_t>(uBase);
        part.uvCount = static_cast<std::uint32_t>(uCount);
        part.cornerStart = static_cast<std::uint32_t>(cBase);
        part.cornerCount = static_cast<std::uint32_t>(cCount);
        part.faceStart = static_cast<std::uint32_t>(fBase);
        part.faceCount = static_cast<std::uint32_t>(fCount);

        merged.mesh.positions.insert(merged.mesh.positions.end(), src->positions.begin(), src->positions.end());
        merged.mesh.uvs.insert(merged.mesh.uvs.end(), src->uvs.begin(), src->uvs.end());

        for (const Corner& c : src->corners) {
            Corner nc;
            nc.vertex = c.vertex < vCount ? static_cast<std::uint32_t>(vBase) + c.vertex : kInvalidIndex;
            nc.uv = c.uv < uCount ? static_cast<std::uint32_t>(uBase) + c.uv : kInvalidIndex;
            merged.mesh.corners.push_back(nc);
        }
        for (const Face& f : src->faces) {
            Face nf;
            nf.material = f.material;
            nf.smoothing = f.smoothing;
            const bool rangeOk = f.cornerCount > 0 && f.firstCorner < cCount
                                 && static_cast<std::uint64_t>(f.firstCorner) + f.cornerCount <= cCount;
            if (rangeOk) {
                nf.firstCorner = static_cast<std::uint32_t>(cBase) + f.firstCorner;
                nf.cornerCount = f.cornerCount;
                anyFaces = true;
            } else {
                // 损坏的面角区间：改写为空面（cornerCount = 0），避免把越界引用带入合并网格。
                nf.firstCorner = static_cast<std::uint32_t>(cBase);
                nf.cornerCount = 0;
            }
            merged.mesh.faces.push_back(nf);
        }

        vBase += vCount;
        uBase += uCount;
        cBase += cCount;
        fBase += fCount;
        merged.parts.push_back(part);
    }

    out = std::move(merged);
    return anyFaces;
}

bool splitUvSlices(const std::vector<MeshPart>& parts, std::size_t uvTotal, const std::vector<Vec2>& uvs,
                   std::vector<std::vector<Vec2>>& out, std::string* error)
{
    out.clear();
    if (uvs.size() != uvTotal) {
        setError(error, "UV 数组长度与合并网格不一致");
        return false;
    }
    std::vector<std::vector<Vec2>> slices;
    slices.reserve(parts.size());
    std::size_t cursor = 0;
    for (const MeshPart& part : parts) {
        if (part.uvStart != cursor) {
            setError(error, "分片 UV 区间不连续");
            return false;
        }
        if (static_cast<std::uint64_t>(cursor) + part.uvCount > uvTotal) {
            setError(error, "分片 UV 区间越界");
            return false;
        }
        slices.emplace_back(uvs.begin() + static_cast<std::ptrdiff_t>(cursor),
                            uvs.begin() + static_cast<std::ptrdiff_t>(cursor + part.uvCount));
        cursor += part.uvCount;
    }
    if (cursor != uvTotal) {
        setError(error, "分片 UV 区间未覆盖完整 UV 数组");
        return false;
    }
    out = std::move(slices);
    return true;
}

bool splitTopologyEdit(const std::vector<MeshPart>& parts, std::size_t cornerTotal, const UvTopologyEdit& edit,
                       std::vector<PartTopologyEdit>& out, std::string* error)
{
    out.clear();
    if (edit.before.cornerUvs.size() != cornerTotal || edit.after.cornerUvs.size() != cornerTotal) {
        setError(error, "拓扑编辑的角数量与合并网格不一致");
        return false;
    }
    auto buildLocal = [](const std::vector<Vec2>& uvs, const std::vector<std::uint32_t>& cornerUvs,
                         const MeshPart& part, UvState& dst) -> bool {
        dst = UvState{};
        dst.cornerUvs.reserve(part.cornerCount);
        std::unordered_map<std::uint32_t, std::uint32_t> remap;
        remap.reserve(part.cornerCount);
        for (std::uint32_t k = 0; k < part.cornerCount; ++k) {
            const std::uint32_t g = cornerUvs[static_cast<std::size_t>(part.cornerStart) + k];
            if (g >= uvs.size()) {
                return false;
            }
            const auto it = remap.find(g);
            if (it == remap.end()) {
                const std::uint32_t local = static_cast<std::uint32_t>(dst.uvs.size());
                dst.uvs.push_back(uvs[g]);
                remap.emplace(g, local);
                dst.cornerUvs.push_back(local);
            } else {
                dst.cornerUvs.push_back(it->second);
            }
        }
        return true;
    };

    std::vector<PartTopologyEdit> result(parts.size());
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const MeshPart& part = parts[i];
        if (static_cast<std::uint64_t>(part.cornerStart) + part.cornerCount > cornerTotal) {
            setError(error, "分片角区间越界");
            return false;
        }
        if (!buildLocal(edit.before.uvs, edit.before.cornerUvs, part, result[i].before)) {
            setError(error, "编辑前 UV 索引越界");
            return false;
        }
        if (!buildLocal(edit.after.uvs, edit.after.cornerUvs, part, result[i].after)) {
            setError(error, "编辑后 UV 索引越界");
            return false;
        }
    }
    out = std::move(result);
    return true;
}

bool splitFaceCopyEdit(const std::vector<MeshPart>& parts, const Mesh& mergedBase, const UvTopologyEdit& edit,
                       std::vector<PartTopologyEdit>& out, std::string* error)
{
    out.clear();
    if (edit.appendedFaceSources.empty()) {
        setError(error, "编辑记录中没有新增面信息");
        return false;
    }
    if (parts.empty()) {
        setError(error, "没有分片");
        return false;
    }

    // 原始角总数：各分片角区间必须从 0 起连续覆盖。
    std::size_t cornerTotal = 0;
    std::size_t faceCursor = 0;
    for (const MeshPart& part : parts) {
        if (part.cornerStart != cornerTotal) {
            setError(error, "分片角区间不连续");
            return false;
        }
        cornerTotal += part.cornerCount;
        if (!fitsU32(cornerTotal)) {
            setError(error, "分片角区间溢出");
            return false;
        }
        if (part.faceStart != faceCursor) {
            setError(error, "分片面区间不连续");
            return false;
        }
        faceCursor += part.faceCount;
        if (part.faceCount > 0 && static_cast<std::uint64_t>(part.faceStart) + part.faceCount > mergedBase.faces.size()) {
            setError(error, "分片面区间越界");
            return false;
        }
    }
    if (edit.before.cornerUvs.size() != cornerTotal) {
        setError(error, "编辑前角数量与合并网格不一致");
        return false;
    }
    if (edit.after.cornerUvs.size() < cornerTotal) {
        setError(error, "编辑后角数量不足");
        return false;
    }

    struct AppendedFace {
        std::size_t partIndex = 0;
        std::uint32_t localSource = 0;
        std::uint32_t cornerBegin = 0;
        std::uint32_t cornerCount = 0;
    };
    std::vector<AppendedFace> appended;
    appended.reserve(edit.appendedFaceSources.size());
    std::size_t cornerCursor = cornerTotal;
    for (const std::uint32_t src : edit.appendedFaceSources) {
        if (src >= mergedBase.faces.size()) {
            setError(error, "新增面源面索引越界");
            return false;
        }
        std::size_t partIdx = parts.size();
        for (std::size_t i = 0; i < parts.size(); ++i) {
            const MeshPart& part = parts[i];
            if (src >= part.faceStart && static_cast<std::uint64_t>(src) < static_cast<std::uint64_t>(part.faceStart) + part.faceCount) {
                partIdx = i;
                break;
            }
        }
        if (partIdx >= parts.size()) {
            setError(error, "新增面源面不属于任何分片");
            return false;
        }
        const std::uint32_t deg = mergedBase.faces[src].cornerCount;
        if (deg == 0) {
            setError(error, "新增面源面无效（无角）");
            return false;
        }
        if (cornerCursor + deg > edit.after.cornerUvs.size()) {
            setError(error, "追加面角数量与编辑后状态不一致");
            return false;
        }
        AppendedFace af;
        af.partIndex = partIdx;
        af.localSource = static_cast<std::uint32_t>(src - parts[partIdx].faceStart);
        af.cornerBegin = static_cast<std::uint32_t>(cornerCursor);
        af.cornerCount = deg;
        appended.push_back(af);
        cornerCursor += deg;
    }
    if (cornerCursor != edit.after.cornerUvs.size()) {
        setError(error, "追加面角数量与编辑后状态不一致");
        return false;
    }

    auto buildOriginal = [](const std::vector<Vec2>& uvs, const std::vector<std::uint32_t>& cornerUvs,
                            const MeshPart& part, UvState& dst) -> bool {
        dst = UvState{};
        dst.cornerUvs.reserve(part.cornerCount);
        std::unordered_map<std::uint32_t, std::uint32_t> remap;
        remap.reserve(part.cornerCount);
        for (std::uint32_t k = 0; k < part.cornerCount; ++k) {
            const std::uint32_t g = cornerUvs[static_cast<std::size_t>(part.cornerStart) + k];
            if (g >= uvs.size()) {
                return false;
            }
            const auto it = remap.find(g);
            if (it == remap.end()) {
                const std::uint32_t local = static_cast<std::uint32_t>(dst.uvs.size());
                dst.uvs.push_back(uvs[g]);
                remap.emplace(g, local);
                dst.cornerUvs.push_back(local);
            } else {
                dst.cornerUvs.push_back(it->second);
            }
        }
        return true;
    };

    std::vector<PartTopologyEdit> result(parts.size());
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const MeshPart& part = parts[i];
        if (!buildOriginal(edit.before.uvs, edit.before.cornerUvs, part, result[i].before)) {
            setError(error, "编辑前 UV 索引越界");
            return false;
        }

        // after：原角（局部压缩）+ 本对象的追加面角（按全局追加顺序）。
        UvState after;
        after.uvs.reserve(part.uvCount);
        after.cornerUvs.reserve(part.cornerCount);
        std::unordered_map<std::uint32_t, std::uint32_t> remap;
        remap.reserve(part.cornerCount + 8);
        auto mapCorner = [&](std::uint32_t g) -> bool {
            if (g >= edit.after.uvs.size()) {
                return false;
            }
            const auto it = remap.find(g);
            if (it == remap.end()) {
                const std::uint32_t local = static_cast<std::uint32_t>(after.uvs.size());
                after.uvs.push_back(edit.after.uvs[g]);
                remap.emplace(g, local);
                after.cornerUvs.push_back(local);
            } else {
                after.cornerUvs.push_back(it->second);
            }
            return true;
        };
        for (std::uint32_t k = 0; k < part.cornerCount; ++k) {
            if (!mapCorner(edit.after.cornerUvs[static_cast<std::size_t>(part.cornerStart) + k])) {
                setError(error, "编辑后 UV 索引越界");
                return false;
            }
        }
        for (const AppendedFace& af : appended) {
            if (af.partIndex != i) {
                continue;
            }
            for (std::uint32_t q = 0; q < af.cornerCount; ++q) {
                if (!mapCorner(edit.after.cornerUvs[static_cast<std::size_t>(af.cornerBegin) + q])) {
                    setError(error, "追加面 UV 索引越界");
                    return false;
                }
            }
            result[i].appendedFaceSources.push_back(af.localSource);
        }
        result[i].after = std::move(after);
    }
    out = std::move(result);
    return true;
}

MergeCheck checkMergedMesh(const MergedMesh& merged)
{
    MergeCheck result;
    if (merged.parts.empty()) {
        result.error = "没有分片";
        return result;
    }
    std::size_t faceCursor = 0;
    std::size_t cornerCursor = 0;
    std::size_t uvCursor = 0;
    std::size_t vertexCursor = 0;
    const std::size_t faceTotal = merged.mesh.faces.size();
    const std::size_t cornerTotal = merged.mesh.corners.size();
    const std::size_t uvTotal = merged.mesh.uvs.size();
    const std::size_t vertexTotal = merged.mesh.positions.size();

    for (const MeshPart& part : merged.parts) {
        if (part.faceStart != faceCursor || part.cornerStart != cornerCursor || part.uvStart != uvCursor
            || part.vertexStart != vertexCursor) {
            result.error = "分片区间不连续或顺序错乱";
            return result;
        }
        if (static_cast<std::uint64_t>(part.faceStart) + part.faceCount > faceTotal
            || static_cast<std::uint64_t>(part.cornerStart) + part.cornerCount > cornerTotal
            || static_cast<std::uint64_t>(part.uvStart) + part.uvCount > uvTotal
            || static_cast<std::uint64_t>(part.vertexStart) + part.vertexCount > vertexTotal) {
            result.error = "分片区间越界";
            return result;
        }
        for (std::uint32_t k = 0; k < part.faceCount; ++k) {
            const Face& face = merged.mesh.faces[static_cast<std::size_t>(part.faceStart) + k];
            if (face.cornerCount < 3 || face.firstCorner < part.cornerStart
                || static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount
                       > static_cast<std::uint64_t>(part.cornerStart) + part.cornerCount) {
                result.error = "面角区间非法或损坏面未清理";
                return result;
            }
            for (std::uint32_t j = 0; j < face.cornerCount; ++j) {
                const Corner& c = merged.mesh.corners[static_cast<std::size_t>(face.firstCorner) + j];
                if (c.vertex < part.vertexStart
                    || static_cast<std::uint64_t>(part.vertexStart) + part.vertexCount <= c.vertex) {
                    result.error = "角引用跨对象顶点";
                    return result;
                }
                if (c.uv < part.uvStart || static_cast<std::uint64_t>(part.uvStart) + part.uvCount <= c.uv) {
                    result.error = "角引用跨对象 UV";
                    return result;
                }
            }
        }
        faceCursor += part.faceCount;
        cornerCursor += part.cornerCount;
        uvCursor += part.uvCount;
        vertexCursor += part.vertexCount;
    }
    if (faceCursor != faceTotal || cornerCursor != cornerTotal || uvCursor != uvTotal || vertexCursor != vertexTotal) {
        result.error = "分片未覆盖完整合并网格";
        return result;
    }
    result.ok = true;
    return result;
}

} // namespace muv
