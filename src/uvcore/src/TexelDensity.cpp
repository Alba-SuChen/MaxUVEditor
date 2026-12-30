#include "muv/TexelDensity.h"

#include "muv/MeshGuard.h"

#include <algorithm>
#include <cmath>

namespace muv {

namespace {

double triangleUvArea(const Vec2& a, const Vec2& b, const Vec2& c)
{
    const double x0 = static_cast<double>(b.u) - a.u;
    const double y0 = static_cast<double>(b.v) - a.v;
    const double x1 = static_cast<double>(c.u) - a.u;
    const double y1 = static_cast<double>(c.v) - a.v;
    return std::fabs(x0 * y1 - x1 * y0) * 0.5;
}

double triangleSurfaceArea(const Vec3& a, const Vec3& b, const Vec3& c)
{
    const double ux = static_cast<double>(b.x) - a.x;
    const double uy = static_cast<double>(b.y) - a.y;
    const double uz = static_cast<double>(b.z) - a.z;
    const double vx = static_cast<double>(c.x) - a.x;
    const double vy = static_cast<double>(c.y) - a.y;
    const double vz = static_cast<double>(c.z) - a.z;
    const double cx = uy * vz - uz * vy;
    const double cy = uz * vx - ux * vz;
    const double cz = ux * vy - uy * vx;
    return std::sqrt(cx * cx + cy * cy + cz * cz) * 0.5;
}

double densityFromAreas(double uvArea, double surfaceArea, float textureSize)
{
    if (!(uvArea > 0.0) || !(surfaceArea > 0.0) || !(textureSize > 0.0f)) {
        return 0.0;
    }
    return std::sqrt(uvArea / surfaceArea) * static_cast<double>(textureSize);
}

} // namespace

double faceUvArea(const Mesh& mesh, std::uint32_t face)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return 0.0;
    }
    const Corner& c0 = mesh.corners[first];
    if (c0.uv >= mesh.uvs.size() || !finiteVec2(mesh.uvs[c0.uv])) {
        return 0.0;
    }
    const Vec2& p0 = mesh.uvs[c0.uv];
    double area = 0.0;
    for (std::uint32_t i = 1; i + 1 < deg; ++i) {
        const Corner& c1 = mesh.corners[first + i];
        const Corner& c2 = mesh.corners[first + i + 1];
        if (c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
            continue;
        }
        if (!finiteVec2(mesh.uvs[c1.uv]) || !finiteVec2(mesh.uvs[c2.uv])) {
            continue;
        }
        area += triangleUvArea(p0, mesh.uvs[c1.uv], mesh.uvs[c2.uv]);
    }
    return area;
}

double faceSurfaceArea(const Mesh& mesh, std::uint32_t face)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return 0.0;
    }
    const Corner& c0 = mesh.corners[first];
    if (c0.vertex >= mesh.positions.size() || !finiteVec3(mesh.positions[c0.vertex])) {
        return 0.0;
    }
    const Vec3& p0 = mesh.positions[c0.vertex];
    double area = 0.0;
    for (std::uint32_t i = 1; i + 1 < deg; ++i) {
        const Corner& c1 = mesh.corners[first + i];
        const Corner& c2 = mesh.corners[first + i + 1];
        if (c1.vertex >= mesh.positions.size() || c2.vertex >= mesh.positions.size()) {
            continue;
        }
        if (!finiteVec3(mesh.positions[c1.vertex]) || !finiteVec3(mesh.positions[c2.vertex])) {
            continue;
        }
        area += triangleSurfaceArea(p0, mesh.positions[c1.vertex], mesh.positions[c2.vertex]);
    }
    return area;
}

TexelDensityStats measureTexelDensity(const Mesh& mesh, const std::vector<std::uint32_t>& faces, float textureSize)
{
    TexelDensityStats stats;
    if (faces.empty()) {
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const double uv = faceUvArea(mesh, f);
            const double surf = faceSurfaceArea(mesh, f);
            if (uv > 0.0 || surf > 0.0) {
                stats.uvArea += uv;
                stats.surfaceArea += surf;
                ++stats.faces;
            }
        }
    } else {
        std::vector<std::uint8_t> seen(mesh.faces.size(), 0);
        for (const std::uint32_t f : faces) {
            if (f >= mesh.faces.size() || seen[f]) {
                continue;
            }
            seen[f] = 1;
            const double uv = faceUvArea(mesh, f);
            const double surf = faceSurfaceArea(mesh, f);
            if (uv > 0.0 || surf > 0.0) {
                stats.uvArea += uv;
                stats.surfaceArea += surf;
                ++stats.faces;
            }
        }
    }
    stats.density = densityFromAreas(stats.uvArea, stats.surfaceArea, textureSize);
    return stats;
}

std::vector<IslandDensity> islandTexelDensities(const Mesh& mesh, const UvTopology& topo,
                                                const std::vector<std::uint32_t>& facesFilter, float textureSize)
{
    std::vector<IslandDensity> out;
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.islandCount() == 0) {
        return out;
    }
    const std::size_t iconst = topo.islandCount();
    std::vector<std::uint8_t> hasFilter(iconst, facesFilter.empty() ? 1 : 0);
    if (!facesFilter.empty()) {
        for (const std::uint32_t f : facesFilter) {
            if (f < mesh.faces.size()) {
                const std::uint32_t isl = topo.faceIsland(f);
                if (isl < iconst) {
                    hasFilter[isl] = 1;
                }
            }
        }
    }

    std::vector<IslandDensity> accum(iconst);
    std::vector<double> minU(iconst, 0.0), maxU(iconst, 0.0), minV(iconst, 0.0), maxV(iconst, 0.0);
    std::vector<std::uint8_t> hasUv(iconst, 0);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= iconst) {
            continue;
        }
        const double uv = faceUvArea(mesh, f);
        const double surf = faceSurfaceArea(mesh, f);
        if (uv > 0.0 || surf > 0.0) {
            accum[isl].uvArea += uv;
            accum[isl].surfaceArea += surf;
            ++accum[isl].faces;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (faceCornerRange(mesh, f, first, deg)) {
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uvIdx = mesh.corners[first + k].uv;
                if (uvIdx >= mesh.uvs.size() || !finiteVec2(mesh.uvs[uvIdx])) {
                    continue;
                }
                const Vec2& t = mesh.uvs[uvIdx];
                if (!hasUv[isl]) {
                    minU[isl] = maxU[isl] = t.u;
                    minV[isl] = maxV[isl] = t.v;
                    hasUv[isl] = 1;
                } else {
                    minU[isl] = std::min<double>(minU[isl], t.u);
                    maxU[isl] = std::max<double>(maxU[isl], t.u);
                    minV[isl] = std::min<double>(minV[isl], t.v);
                    maxV[isl] = std::max<double>(maxV[isl], t.v);
                }
            }
        }
    }
    for (std::size_t isl = 0; isl < iconst; ++isl) {
        if (!hasFilter[isl]) {
            continue;
        }
        IslandDensity d = accum[isl];
        d.island = static_cast<std::uint32_t>(isl);
        d.density = densityFromAreas(d.uvArea, d.surfaceArea, textureSize);
        if (hasUv[isl]) {
            d.center = Vec2{static_cast<float>((minU[isl] + maxU[isl]) * 0.5),
                            static_cast<float>((minV[isl] + maxV[isl]) * 0.5)};
        }
        out.push_back(d);
    }
    return out;
}

double sampleTexelDensity(const Mesh& mesh, const std::vector<std::uint32_t>& faces, float textureSize)
{
    return measureTexelDensity(mesh, faces, textureSize).density;
}

DensityScaleResult uniformTexelDensity(Mesh& mesh, const UvTopology& topo, const std::vector<std::uint32_t>& facesFilter,
                                       double targetDensity, float textureSize)
{
    DensityScaleResult res;
    res.targetDensity = targetDensity;
    if (!(targetDensity > 0.0) || !std::isfinite(targetDensity)) {
        return res;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size()) {
        return res;
    }
    const std::vector<IslandDensity> islands = islandTexelDensities(mesh, topo, facesFilter, textureSize);
    if (islands.empty()) {
        return res;
    }

    // 将共享同一 UV 顶点的边连通孤岛合并为同一缩放组，避免跨孤岛共享 UV 顶点被重复缩放而撕裂。
    const std::size_t iconst = topo.islandCount();
    std::vector<std::uint32_t> parent(iconst);
    for (std::size_t i = 0; i < iconst; ++i) {
        parent[i] = static_cast<std::uint32_t>(i);
    }
    auto findRoot = [&parent](std::uint32_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    auto unite = [&parent, &findRoot](std::uint32_t a, std::uint32_t b) {
        a = findRoot(a);
        b = findRoot(b);
        if (a != b) {
            parent[b] = a;
        }
    };

    std::vector<std::uint32_t> uvFirstIsland(mesh.uvs.size(), kInvalidIndex);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= iconst) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uvIdx = mesh.corners[first + k].uv;
            if (uvIdx >= mesh.uvs.size()) {
                continue;
            }
            if (uvFirstIsland[uvIdx] == kInvalidIndex) {
                uvFirstIsland[uvIdx] = isl;
            } else {
                unite(uvFirstIsland[uvIdx], isl);
            }
        }
    }

    std::vector<std::uint8_t> rootSelected(iconst, 0);
    for (const IslandDensity& island : islands) {
        if (island.island < iconst) {
            rootSelected[findRoot(island.island)] = 1;
        }
    }

    struct GroupAccum {
        double uvArea = 0.0;
        double surfArea = 0.0;
        double minU = 1e300, maxU = -1e300;
        double minV = 1e300, maxV = -1e300;
        bool hasUv = false;
        std::vector<std::uint32_t> uvs;
    };
    std::vector<GroupAccum> groups(iconst);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= iconst) {
            continue;
        }
        const std::uint32_t root = findRoot(isl);
        if (!rootSelected[root]) {
            continue;
        }
        GroupAccum& g = groups[root];
        g.uvArea += faceUvArea(mesh, f);
        g.surfArea += faceSurfaceArea(mesh, f);
    }
    for (std::uint32_t uvIdx = 0; uvIdx < mesh.uvs.size(); ++uvIdx) {
        const std::uint32_t isl = uvFirstIsland[uvIdx];
        if (isl == kInvalidIndex || isl >= iconst) {
            continue;
        }
        const std::uint32_t root = findRoot(isl);
        if (!rootSelected[root]) {
            continue;
        }
        GroupAccum& g = groups[root];
        g.uvs.push_back(uvIdx);
        const Vec2& t = mesh.uvs[uvIdx];
        if (finiteVec2(t)) {
            g.minU = std::min(g.minU, static_cast<double>(t.u));
            g.maxU = std::max(g.maxU, static_cast<double>(t.u));
            g.minV = std::min(g.minV, static_cast<double>(t.v));
            g.maxV = std::max(g.maxV, static_cast<double>(t.v));
            g.hasUv = true;
        }
    }

    double minFactor = 0.0;
    double maxFactor = 0.0;
    bool anyFactor = false;
    for (std::size_t r = 0; r < iconst; ++r) {
        if (!rootSelected[r]) {
            continue;
        }
        const GroupAccum& g = groups[r];
        const double density = densityFromAreas(g.uvArea, g.surfArea, textureSize);
        if (!(density > 0.0) || !(g.surfArea > 0.0) || !(g.uvArea > 0.0) || !g.hasUv) {
            continue;
        }
        const double factor = targetDensity / density;
        if (!(factor > 0.0) || !std::isfinite(factor)) {
            continue;
        }
        if (!anyFactor) {
            minFactor = maxFactor = factor;
            anyFactor = true;
        } else {
            minFactor = std::min(minFactor, factor);
            maxFactor = std::max(maxFactor, factor);
        }
        const double cx = 0.5 * (g.minU + g.maxU);
        const double cy = 0.5 * (g.minV + g.maxV);
        for (const std::uint32_t uvIdx : g.uvs) {
            Vec2& t = mesh.uvs[uvIdx];
            if (!finiteVec2(t)) {
                continue; // 非有限 UV 不参与缩放，避免把 NaN 扩散到整岛
            }
            t.u = static_cast<float>(cx + (static_cast<double>(t.u) - cx) * factor);
            t.v = static_cast<float>(cy + (static_cast<double>(t.v) - cy) * factor);
            ++res.scaledUvs;
        }
        ++res.scaledIslands;
    }
    res.minFactor = anyFactor ? minFactor : 1.0;
    res.maxFactor = anyFactor ? maxFactor : 1.0;
    res.ok = res.scaledIslands > 0;
    return res;
}

TexelDensityHeat computeTexelDensityHeat(const Mesh& mesh, const UvTopology& topo, double targetDensity,
                                         float textureSize)
{
    TexelDensityHeat out;
    out.referenceDensity = (std::isfinite(targetDensity) && targetDensity > 0.0) ? targetDensity : 0.0;
    const std::size_t uvTotal = mesh.uvs.size();
    if (uvTotal == 0 || mesh.faces.empty()) {
        return out;
    }
    if (!topo.built() || topo.faceCount() != mesh.faces.size() || topo.islandCount() == 0) {
        return out;
    }

    const std::size_t iconst = topo.islandCount();
    // 按「共享 UV 顶点连通分量」归并孤岛：同一 UV 顶点被多座孤岛共享时必须视为同一组，
    // 否则 bowtie 处会出现两套互相矛盾的热力。
    std::vector<std::uint32_t> parent(iconst);
    for (std::size_t i = 0; i < iconst; ++i) {
        parent[i] = static_cast<std::uint32_t>(i);
    }
    const auto findRoot = [&parent](std::uint32_t x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    };
    const auto unite = [&parent, &findRoot](std::uint32_t a, std::uint32_t b) {
        const std::uint32_t ra = findRoot(a);
        const std::uint32_t rb = findRoot(b);
        if (ra != rb) {
            parent[rb] = ra;
        }
    };

    std::vector<std::uint32_t> uvFirstIsland(uvTotal, kInvalidIndex);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= iconst) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uvIdx = mesh.corners[first + k].uv;
            if (uvIdx >= uvTotal) {
                continue;
            }
            if (uvFirstIsland[uvIdx] == kInvalidIndex) {
                uvFirstIsland[uvIdx] = isl;
            } else {
                unite(uvFirstIsland[uvIdx], isl);
            }
        }
    }

    std::vector<double> groupUv(iconst, 0.0);
    std::vector<double> groupSurf(iconst, 0.0);
    std::vector<std::uint8_t> groupHas(iconst, 0);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl >= iconst) {
            continue;
        }
        const std::uint32_t root = findRoot(isl);
        groupUv[root] += faceUvArea(mesh, f);
        groupSurf[root] += faceSurfaceArea(mesh, f);
        groupHas[root] = 1;
    }

    std::vector<double> groupDensity(iconst, 0.0);
    double totalUv = 0.0;
    double totalSurf = 0.0;
    for (std::size_t r = 0; r < iconst; ++r) {
        if (!groupHas[r]) {
            continue;
        }
        ++out.islands;
        totalUv += groupUv[r];
        totalSurf += groupSurf[r];
        const double d = densityFromAreas(groupUv[r], groupSurf[r], textureSize);
        if (d > 0.0 && std::isfinite(d)) {
            groupDensity[r] = d;
        } else {
            ++out.degenerateIslands;
        }
    }

    double ref = out.referenceDensity;
    if (!(ref > 0.0) || !std::isfinite(ref)) {
        ref = densityFromAreas(totalUv, totalSurf, textureSize);
        out.usedGlobalAverage = true;
    }
    if (!(ref > 0.0) || !std::isfinite(ref)) {
        ref = 0.0;
    }
    out.referenceDensity = ref;

    out.heat.assign(uvTotal, 0.0f);
    if (!(ref > 0.0)) {
        // 仍无有效参考密度（例如整模型退化）：热力全 0，绝不产生 NaN / Inf。
        return out;
    }
    for (std::size_t uvIdx = 0; uvIdx < uvTotal; ++uvIdx) {
        const std::uint32_t isl = uvFirstIsland[uvIdx];
        if (isl == kInvalidIndex || isl >= iconst) {
            continue; // 未被任何面引用的 UV 顶点：保持 0
        }
        const double d = groupDensity[findRoot(isl)];
        if (!(d > 0.0) || !std::isfinite(d)) {
            continue; // 退化孤岛：保持 0
        }
        double h = std::log2(d / ref);
        if (!std::isfinite(h)) {
            continue;
        }
        out.heat[uvIdx] = static_cast<float>(std::clamp(h, -2.0, 2.0));
    }
    return out;
}

} // namespace muv
