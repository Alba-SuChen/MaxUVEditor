#include "muv/Packing.h"

#include "muv/MeshGuard.h"
#include "muv/TexelDensity.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace muv {

namespace {

struct LocalSample {
    std::uint32_t uv = 0;
    double x = 0.0;
    double y = 0.0;
};

/// 按共享 UV 顶点索引（而非仅共享 UV 边）划分连通分量。
/// 自动打包仅修改 UV 坐标、不拆分拓扑（mesh.corners 不变），因此共用同一 UV 顶点的面
/// 必须作为一个整体刚性变换；若按边连通孤岛分别平移/缩放，跨孤岛共享顶点（如 bowtie 接点）
/// 会被强行撕裂，造成巨型飞线与利用率崩塌。
struct UvVertexComponents {
    std::size_t count = 0;
    std::vector<std::uint32_t> faceComp;
    std::vector<std::uint32_t> uvComp;
    std::vector<std::vector<std::uint32_t>> compFaces;
    std::vector<std::vector<std::uint32_t>> compUvs;
};

UvVertexComponents buildUvVertexComponents(const Mesh& mesh)
{
    UvVertexComponents cd;
    const std::size_t nFaces = mesh.faces.size();
    const std::size_t nUvs = mesh.uvs.size();
    if (nFaces == 0 || nUvs == 0) {
        return cd;
    }

    std::vector<std::uint32_t> parent(nFaces);
    for (std::uint32_t f = 0; f < nFaces; ++f) {
        parent[f] = f;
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

    std::vector<std::uint32_t> firstFaceOfUv(nUvs, kInvalidIndex);
    for (std::uint32_t f = 0; f < nFaces; ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[first + k].uv;
            if (uv >= nUvs) {
                continue;
            }
            if (firstFaceOfUv[uv] == kInvalidIndex) {
                firstFaceOfUv[uv] = f;
            } else {
                unite(firstFaceOfUv[uv], f);
            }
        }
    }

    std::vector<std::uint32_t> rootId(nFaces, kInvalidIndex);
    cd.faceComp.assign(nFaces, kInvalidIndex);
    std::uint32_t nextId = 0;
    for (std::uint32_t f = 0; f < nFaces; ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        const std::uint32_t r = findRoot(f);
        if (rootId[r] == kInvalidIndex) {
            rootId[r] = nextId++;
        }
        cd.faceComp[f] = rootId[r];
    }

    cd.count = nextId;
    cd.uvComp.assign(nUvs, kInvalidIndex);
    cd.compFaces.resize(cd.count);
    cd.compUvs.resize(cd.count);
    for (std::uint32_t f = 0; f < nFaces; ++f) {
        if (cd.faceComp[f] < cd.count) {
            cd.compFaces[cd.faceComp[f]].push_back(f);
        }
    }
    for (std::uint32_t u = 0; u < nUvs; ++u) {
        if (firstFaceOfUv[u] != kInvalidIndex) {
            const std::uint32_t c = cd.faceComp[firstFaceOfUv[u]];
            if (c < cd.count) {
                cd.uvComp[u] = c;
                cd.compUvs[c].push_back(u);
            }
        }
    }
    return cd;
}

/// 将近似平面的 UV 顶点连通分量按 3D 平面局部坐标做相似变换矫正（去除非均匀拉伸）。
std::size_t rectifyPlanarComponents(Mesh& mesh, const UvVertexComponents& comps)
{
    if (comps.count == 0) {
        return 0;
    }

    std::vector<LocalSample> samples;
    std::vector<std::int32_t> seen(mesh.uvs.size(), -1);
    std::size_t rectified = 0;

    for (std::size_t comp = 0; comp < comps.count; ++comp) {
        const std::vector<std::uint32_t>& faces = comps.compFaces[comp];
        if (faces.empty()) {
            continue;
        }
        double nxAcc = 0.0, nyAcc = 0.0, nzAcc = 0.0;
        double cxAcc = 0.0, cyAcc = 0.0, czAcc = 0.0;
        std::size_t cornerTotal = 0;
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            const std::uint32_t v0 = mesh.corners[first].vertex;
            if (v0 >= mesh.positions.size()) {
                continue;
            }
            const Vec3& p0 = mesh.positions[v0];
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t vk = mesh.corners[first + k].vertex;
                if (vk >= mesh.positions.size()) {
                    continue;
                }
                const Vec3& pk = mesh.positions[vk];
                cxAcc += pk.x;
                cyAcc += pk.y;
                czAcc += pk.z;
                ++cornerTotal;
                if (k >= 1 && k + 1 < deg) {
                    const std::uint32_t v2 = mesh.corners[first + k + 1].vertex;
                    if (v2 >= mesh.positions.size()) {
                        continue;
                    }
                    const Vec3& p1 = pk;
                    const Vec3& p2 = mesh.positions[v2];
                    const double ax = static_cast<double>(p1.x) - p0.x;
                    const double ay = static_cast<double>(p1.y) - p0.y;
                    const double az = static_cast<double>(p1.z) - p0.z;
                    const double bx = static_cast<double>(p2.x) - p0.x;
                    const double by = static_cast<double>(p2.y) - p0.y;
                    const double bz = static_cast<double>(p2.z) - p0.z;
                    nxAcc += ay * bz - az * by;
                    nyAcc += az * bx - ax * bz;
                    nzAcc += ax * by - ay * bx;
                }
            }
        }
        if (cornerTotal == 0) {
            continue;
        }
        const double nlen = std::sqrt(nxAcc * nxAcc + nyAcc * nyAcc + nzAcc * nzAcc);
        if (nlen < 1e-12) {
            continue;
        }
        const double nx = nxAcc / nlen;
        const double ny = nyAcc / nlen;
        const double nz = nzAcc / nlen;
        const double cx = cxAcc / static_cast<double>(cornerTotal);
        const double cy = cyAcc / static_cast<double>(cornerTotal);
        const double cz = czAcc / static_cast<double>(cornerTotal);

        double e1x = 0.0, e1y = 0.0, e1z = 0.0;
        bool haveBasis = false;
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            const std::uint32_t v0 = mesh.corners[first].vertex;
            if (v0 >= mesh.positions.size()) {
                continue;
            }
            const Vec3& p0 = mesh.positions[v0];
            for (std::uint32_t k = 1; k < deg && !haveBasis; ++k) {
                const std::uint32_t vk = mesh.corners[first + k].vertex;
                if (vk >= mesh.positions.size()) {
                    continue;
                }
                const Vec3& pk = mesh.positions[vk];
                double tx = static_cast<double>(pk.x) - p0.x;
                double ty = static_cast<double>(pk.y) - p0.y;
                double tz = static_cast<double>(pk.z) - p0.z;
                const double d = tx * nx + ty * ny + tz * nz;
                tx -= d * nx;
                ty -= d * ny;
                tz -= d * nz;
                const double tl = std::sqrt(tx * tx + ty * ty + tz * tz);
                if (tl > 1e-9) {
                    e1x = tx / tl;
                    e1y = ty / tl;
                    e1z = tz / tl;
                    haveBasis = true;
                }
            }
            if (haveBasis) {
                break;
            }
        }
        if (!haveBasis) {
            continue;
        }
        const double e2x = ny * e1z - nz * e1y;
        const double e2y = nz * e1x - nx * e1z;
        const double e2z = nx * e1y - ny * e1x;

        samples.clear();
        double maxPlaneDist = 0.0;
        double minX = 1e300, maxX = -1e300, minY = 1e300, maxY = -1e300;
        bool invalidSample = false;
        for (const std::uint32_t f : faces) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const Corner& c = mesh.corners[first + k];
                if (c.uv >= mesh.uvs.size() || c.vertex >= mesh.positions.size()) {
                    continue;
                }
                if (!finiteVec2(mesh.uvs[c.uv]) || !finiteVec3(mesh.positions[c.vertex])) {
                    invalidSample = true;
                    break;
                }
                const Vec3& p = mesh.positions[c.vertex];
                const double rx = static_cast<double>(p.x) - cx;
                const double ry = static_cast<double>(p.y) - cy;
                const double rz = static_cast<double>(p.z) - cz;
                const double planeDist = std::fabs(rx * nx + ry * ny + rz * nz);
                maxPlaneDist = std::max(maxPlaneDist, planeDist);
                if (seen[c.uv] == static_cast<std::int32_t>(comp)) {
                    continue;
                }
                seen[c.uv] = static_cast<std::int32_t>(comp);
                LocalSample s;
                s.uv = c.uv;
                s.x = rx * e1x + ry * e1y + rz * e1z;
                s.y = rx * e2x + ry * e2y + rz * e2z;
                minX = std::min(minX, s.x);
                maxX = std::max(maxX, s.x);
                minY = std::min(minY, s.y);
                maxY = std::max(maxY, s.y);
                samples.push_back(s);
            }
            if (invalidSample) {
                break;
            }
        }
        if (invalidSample || samples.size() < 3) {
            continue;
        }
        const double diag = std::sqrt((maxX - minX) * (maxX - minX) + (maxY - minY) * (maxY - minY));
        if (diag < 1e-9 || maxPlaneDist > diag * 0.005) {
            continue;
        }
        {
            std::vector<LocalSample> sorted = samples;
            std::sort(sorted.begin(), sorted.end(), [](const LocalSample& a, const LocalSample& b) {
                return a.x != b.x ? a.x < b.x : a.y < b.y;
            });
            const double eps = diag * 1e-4;
            bool collapsed = false;
            for (std::size_t i = 1; i < sorted.size(); ++i) {
                if (std::fabs(sorted[i].x - sorted[i - 1].x) <= eps
                    && std::fabs(sorted[i].y - sorted[i - 1].y) <= eps) {
                    collapsed = true;
                    break;
                }
            }
            if (collapsed) {
                continue;
            }
        }

        double zxMean = 0.0, zyMean = 0.0, wxMean = 0.0, wyMean = 0.0;
        for (const LocalSample& s : samples) {
            zxMean += s.x;
            zyMean += s.y;
            wxMean += mesh.uvs[s.uv].u;
            wyMean += mesh.uvs[s.uv].v;
        }
        const double invN = 1.0 / static_cast<double>(samples.size());
        zxMean *= invN;
        zyMean *= invN;
        wxMean *= invN;
        wyMean *= invN;
        double sumZ2 = 0.0;
        double ar = 0.0, ai = 0.0, br = 0.0, bi = 0.0;
        for (const LocalSample& s : samples) {
            const double zx = s.x - zxMean;
            const double zy = s.y - zyMean;
            const double wx = static_cast<double>(mesh.uvs[s.uv].u) - wxMean;
            const double wy = static_cast<double>(mesh.uvs[s.uv].v) - wyMean;
            sumZ2 += zx * zx + zy * zy;
            ar += wx * zx + wy * zy;
            ai += wy * zx - wx * zy;
            br += wx * zx - wy * zy;
            bi += wx * zy + wy * zx;
        }
        if (sumZ2 < 1e-12) {
            continue;
        }
        ar /= sumZ2;
        ai /= sumZ2;
        br /= sumZ2;
        bi /= sumZ2;
        double errKeep = 0.0;
        double errMirror = 0.0;
        for (const LocalSample& s : samples) {
            const double zx = s.x - zxMean;
            const double zy = s.y - zyMean;
            const double wx = static_cast<double>(mesh.uvs[s.uv].u) - wxMean;
            const double wy = static_cast<double>(mesh.uvs[s.uv].v) - wyMean;
            const double kx = ar * zx - ai * zy;
            const double ky = ar * zy + ai * zx;
            const double mx = br * zx + bi * zy;
            const double my = bi * zx - br * zy;
            errKeep += (wx - kx) * (wx - kx) + (wy - ky) * (wy - ky);
            errMirror += (wx - mx) * (wx - mx) + (wy - my) * (wy - my);
        }
        const bool mirror = errMirror < errKeep;
        const double p0 = mirror ? br : ar;
        const double p1 = mirror ? bi : ai;
        if (p0 * p0 + p1 * p1 < 1e-18) {
            continue;
        }
        for (const LocalSample& s : samples) {
            const double zx = s.x - zxMean;
            const double zy = s.y - zyMean;
            double du = 0.0, dv = 0.0;
            if (mirror) {
                du = p0 * zx + p1 * zy;
                dv = p1 * zx - p0 * zy;
            } else {
                du = p0 * zx - p1 * zy;
                dv = p0 * zy + p1 * zx;
            }
            mesh.uvs[s.uv].u = static_cast<float>(wxMean + du);
            mesh.uvs[s.uv].v = static_cast<float>(wyMean + dv);
        }
        ++rectified;
    }
    return rectified;
}

/// 按顶点连通分量统一纹素密度（避免共享 UV 顶点被不同边连通孤岛重复缩放而撕裂）。
void uniformComponentDensity(Mesh& mesh, const UvVertexComponents& comps, float textureSize)
{
    const double targetDensity = sampleTexelDensity(mesh, {}, textureSize);
    if (!(targetDensity > 1e-9) || !std::isfinite(targetDensity)) {
        return;
    }
    for (std::size_t comp = 0; comp < comps.count; ++comp) {
        double uvArea = 0.0;
        double surfArea = 0.0;
        for (const std::uint32_t f : comps.compFaces[comp]) {
            uvArea += faceUvArea(mesh, f);
            surfArea += faceSurfaceArea(mesh, f);
        }
        if (!(uvArea > 0.0) || !(surfArea > 0.0)) {
            continue;
        }
        const double density = std::sqrt(uvArea / surfArea) * static_cast<double>(textureSize);
        if (!(density > 0.0) || !std::isfinite(density)) {
            continue;
        }
        const double factor = targetDensity / density;
        if (!(factor > 0.0) || !std::isfinite(factor)) {
            continue;
        }
        double minU = 1e300, maxU = -1e300, minV = 1e300, maxV = -1e300;
        bool hasBox = false;
        for (const std::uint32_t uvIdx : comps.compUvs[comp]) {
            const Vec2& t = mesh.uvs[uvIdx];
            if (!finiteVec2(t)) {
                continue;
            }
            minU = std::min(minU, static_cast<double>(t.u));
            maxU = std::max(maxU, static_cast<double>(t.u));
            minV = std::min(minV, static_cast<double>(t.v));
            maxV = std::max(maxV, static_cast<double>(t.v));
            hasBox = true;
        }
        if (!hasBox) {
            continue;
        }
        const double cx = 0.5 * (minU + maxU);
        const double cy = 0.5 * (minV + maxV);
        for (const std::uint32_t uvIdx : comps.compUvs[comp]) {
            Vec2& t = mesh.uvs[uvIdx];
            if (!finiteVec2(t)) {
                continue;
            }
            t.u = static_cast<float>(cx + (static_cast<double>(t.u) - cx) * factor);
            t.v = static_cast<float>(cy + (static_cast<double>(t.v) - cy) * factor);
        }
    }
}

/// 统计 UV 在 [0,1]² 上的实际覆盖率（512×512 栅格，像素中心采样；重叠只计一次，退化三角不计）。
/// activeFaces 非空时仅统计活跃（被打包）面。
double coverageFraction(const Mesh& mesh, const std::vector<Vec2>& uvs,
                        const std::vector<std::uint8_t>* activeFaces = nullptr)
{
    constexpr int R = 512;
    std::vector<std::uint8_t> cover(static_cast<std::size_t>(R) * R, 0);
    auto fillTri = [&](const Vec2& a, const Vec2& b, const Vec2& c) {
        const double area = (static_cast<double>(b.u) - a.u) * (static_cast<double>(c.v) - a.v)
                            - (static_cast<double>(c.u) - a.u) * (static_cast<double>(b.v) - a.v);
        if (!std::isfinite(area) || std::fabs(area) < 1e-12) {
            return;
        }
        const double minU = std::min({static_cast<double>(a.u), static_cast<double>(b.u), static_cast<double>(c.u)});
        const double maxU = std::max({static_cast<double>(a.u), static_cast<double>(b.u), static_cast<double>(c.u)});
        const double minV = std::min({static_cast<double>(a.v), static_cast<double>(b.v), static_cast<double>(c.v)});
        const double maxV = std::max({static_cast<double>(a.v), static_cast<double>(b.v), static_cast<double>(c.v)});
        const int x0 = std::max(0, std::min(R - 1, static_cast<int>(std::floor(minU * R))));
        const int x1 = std::max(0, std::min(R - 1, static_cast<int>(std::ceil(maxU * R))));
        const int y0 = std::max(0, std::min(R - 1, static_cast<int>(std::floor(minV * R))));
        const int y1 = std::max(0, std::min(R - 1, static_cast<int>(std::ceil(maxV * R))));
        const double inv = 1.0 / area;
        for (int y = y0; y <= y1; ++y) {
            const double py = (static_cast<double>(y) + 0.5) / R;
            for (int x = x0; x <= x1; ++x) {
                const double px = (static_cast<double>(x) + 0.5) / R;
                const double w0 = ((static_cast<double>(b.u) - px) * (static_cast<double>(c.v) - py)
                                   - (static_cast<double>(c.u) - px) * (static_cast<double>(b.v) - py)) * inv;
                const double w1 = ((static_cast<double>(c.u) - px) * (static_cast<double>(a.v) - py)
                                   - (static_cast<double>(a.u) - px) * (static_cast<double>(c.v) - py)) * inv;
                const double w2 = 1.0 - w0 - w1;
                if (w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9) {
                    cover[static_cast<std::size_t>(y) * R + x] = 1;
                }
            }
        }
    };
    for (std::uint32_t fi = 0; fi < mesh.faces.size(); ++fi) {
        if (activeFaces && fi < activeFaces->size() && (*activeFaces)[fi] == 0) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, fi, first, deg) || deg < 3) {
            continue;
        }
        const Corner& c0 = mesh.corners[first];
        if (c0.uv >= uvs.size()) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < deg; ++k) {
            const std::uint32_t u1 = mesh.corners[first + k].uv;
            const std::uint32_t u2 = mesh.corners[first + k + 1].uv;
            if (u1 >= uvs.size() || u2 >= uvs.size()) {
                continue;
            }
            fillTri(uvs[c0.uv], uvs[u1], uvs[u2]);
        }
    }
    std::size_t count = 0;
    for (const std::uint8_t v : cover) {
        count += v;
    }
    return static_cast<double>(count) / static_cast<double>(static_cast<std::size_t>(R) * R);
}

/// 退化未放置 UV 顶点折叠兜底：把退化零面积面的未放置顶点折叠到同面已放置角或 (0,0)，
/// 避免保留打包前的旧坐标产生跨图集飞线。activeFaces 非空时仅处理活跃（被打包）面。
void foldUnplacedUvs(const Mesh& mesh, std::vector<Vec2>& newUvs, std::vector<std::uint8_t>& placed,
                     const std::vector<std::uint8_t>& referenced,
                     const std::vector<std::uint8_t>* activeFaces = nullptr)
{
    bool progress = true;
    while (progress) {
        progress = false;
        for (std::uint32_t fi = 0; fi < mesh.faces.size(); ++fi) {
            if (activeFaces && fi < activeFaces->size() && (*activeFaces)[fi] == 0) {
                continue;
            }
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, fi, first, deg) || deg < 2) {
                continue;
            }
            std::uint32_t anchor = kInvalidIndex;
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < placed.size() && placed[uv]) {
                    anchor = uv;
                    break;
                }
            }
            if (anchor == kInvalidIndex) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv >= placed.size() || placed[uv]) {
                    continue;
                }
                newUvs[uv] = newUvs[anchor];
                placed[uv] = 1;
                progress = true;
            }
        }
    }
    for (std::size_t i = 0; i < placed.size(); ++i) {
        if (placed[i] || !referenced[i]) {
            continue;
        }
        newUvs[i] = Vec2{0.0f, 0.0f};
        placed[i] = 1;
    }
}

// ---------------------------------------------------------------------------
// Skyline + Guillotine WasteMap 二维紧凑装箱器（全尺度自适应容差，O(N) 空间无矩形爆炸）
// ---------------------------------------------------------------------------

struct FreeRect {
    double x = 0.0;
    double y = 0.0;
    double w = 0.0;
    double h = 0.0;
};

struct SkyNode {
    double x = 0.0;
    double y = 0.0;
    double w = 0.0;
};

class SkylinePacker {
public:
    void init(double w, double h)
    {
        binW_ = w;
        binH_ = h;
        eps_ = std::max(1e-18, std::max(w, h) * 1e-11);
        sky_.clear();
        sky_.push_back(SkyNode{0.0, 0.0, w});
        waste_.clear();
    }

    void addDisjointFreeRect(double x, double y, double w, double h)
    {
        if (w > eps_ * 10.0 && h > eps_ * 10.0) {
            waste_.push_back(FreeRect{x, y, w, h});
        }
    }

    bool insert2(double w0, double h0, bool allow0,
                 double w1, double h1, bool allow1,
                 int mode, double& outX, double& outY, bool& outUse1)
    {
        // 1) 优先回填 Guillotine 空闲腔体（天际线下方的死角空隙 + 大凹壳内部空腔，最佳面积匹配）
        int bestWIdx = -1;
        bool bestW1 = false;
        double bestWScore = 1e300;
        auto tryWaste = [&](double w, double h, bool use1) {
            for (int i = 0; i < static_cast<int>(waste_.size()); ++i) {
                const FreeRect& r = waste_[static_cast<std::size_t>(i)];
                if (w <= r.w + eps_ && h <= r.h + eps_) {
                    const double sc = r.w * r.h - w * h;
                    if (sc < bestWScore - eps_) {
                        bestWScore = sc;
                        bestWIdx = i;
                        bestW1 = use1;
                    }
                }
            }
        };
        if (allow0) {
            tryWaste(w0, h0, false);
        }
        if (allow1) {
            tryWaste(w1, h1, true);
        }
        if (bestWIdx >= 0) {
            const FreeRect r = waste_[static_cast<std::size_t>(bestWIdx)];
            waste_[static_cast<std::size_t>(bestWIdx)] = waste_.back();
            waste_.pop_back();
            outX = r.x;
            outY = r.y;
            outUse1 = bestW1;
            const double pw = bestW1 ? w1 : w0;
            const double ph = bestW1 ? h1 : h0;
            const double remW = r.w - pw;
            const double remH = r.h - ph;
            // 短剩余轴 Guillotine 切割：保留尽可能大的完整空闲子矩形，且各子矩形严格互不相交
            if (remW > eps_ * 10.0 || remH > eps_ * 10.0) {
                if (remW < remH) {
                    if (remW > eps_ * 10.0) {
                        waste_.push_back(FreeRect{r.x + pw, r.y, remW, ph});
                    }
                    if (remH > eps_ * 10.0) {
                        waste_.push_back(FreeRect{r.x, r.y + ph, r.w, remH});
                    }
                } else {
                    if (remH > eps_ * 10.0) {
                        waste_.push_back(FreeRect{r.x, r.y + ph, pw, remH});
                    }
                    if (remW > eps_ * 10.0) {
                        waste_.push_back(FreeRect{r.x + pw, r.y, remW, r.h});
                    }
                }
            }
            return true;
        }

        // 2) 天际线放置（无累积浮点漂移）
        int bestSIdx = -1;
        bool bestS1 = false;
        double best1 = 1e300;
        double best2 = 1e300;

        auto evalSky = [&](int i, double w, double h, bool use1) {
            const double startX = sky_[static_cast<std::size_t>(i)].x;
            const double endX = startX + w;
            if (endX > binW_ + eps_) {
                return;
            }
            double maxY = sky_[static_cast<std::size_t>(i)].y;
            int j = i;
            while (j < static_cast<int>(sky_.size()) && sky_[static_cast<std::size_t>(j)].x < endX - eps_) {
                maxY = std::max(maxY, sky_[static_cast<std::size_t>(j)].y);
                if (maxY + h > binH_ + eps_) {
                    return;
                }
                ++j;
            }
            if (j <= i) {
                return;
            }
            const SkyNode& last = sky_[static_cast<std::size_t>(j - 1)];
            if (last.x + last.w < endX - eps_ * 10.0) {
                return;
            }

            double wasted = 0.0;
            for (int k = i; k < j; ++k) {
                const SkyNode& seg = sky_[static_cast<std::size_t>(k)];
                const double segL = std::max(startX, seg.x);
                const double segR = std::min(endX, seg.x + seg.w);
                if (segR > segL) {
                    wasted += (segR - segL) * (maxY - seg.y);
                }
            }

            double s1 = 0.0;
            double s2 = 0.0;
            if (mode == 0) {
                // 最小顶高 + 低浪费优先（整齐平铺成行）
                s1 = maxY + h;
                s2 = wasted * 8.0 + startX * binW_;
            } else {
                // 动态正方形扩展：最小化当前最大包络边 max(endX, maxY + h)
                s1 = std::max(endX, maxY + h);
                s2 = (maxY + h) * binW_ + wasted;
            }
            if (s1 < best1 - eps_ || (std::fabs(s1 - best1) <= eps_ && s2 < best2 - eps_)) {
                best1 = s1;
                best2 = s2;
                bestSIdx = i;
                bestS1 = use1;
            }
        };

        for (int i = 0; i < static_cast<int>(sky_.size()); ++i) {
            if (allow0) {
                evalSky(i, w0, h0, false);
            }
            if (allow1) {
                evalSky(i, w1, h1, true);
            }
        }
        if (bestSIdx < 0) {
            return false;
        }

        const double pw = bestS1 ? w1 : w0;
        const double ph = bestS1 ? h1 : h0;
        const double startX = sky_[static_cast<std::size_t>(bestSIdx)].x;
        const double endX = startX + pw;
        double maxY = sky_[static_cast<std::size_t>(bestSIdx)].y;
        for (int j = bestSIdx; j < static_cast<int>(sky_.size()) && sky_[static_cast<std::size_t>(j)].x < endX - eps_;
             ++j) {
            maxY = std::max(maxY, sky_[static_cast<std::size_t>(j)].y);
        }

        outX = startX;
        outY = maxY;
        outUse1 = bestS1;

        // 回收天际线下方的封闭空隙到 Guillotine WasteMap
        for (int j = bestSIdx; j < static_cast<int>(sky_.size()) && sky_[static_cast<std::size_t>(j)].x < endX - eps_;
             ++j) {
            const SkyNode& seg = sky_[static_cast<std::size_t>(j)];
            const double segL = std::max(startX, seg.x);
            const double segR = std::min(endX, seg.x + seg.w);
            const double gapH = maxY - seg.y;
            if (segR - segL > eps_ * 10.0 && gapH > eps_ * 10.0) {
                waste_.push_back(FreeRect{segL, seg.y, segR - segL, gapH});
            }
        }

        // 精确更新天际线区间 [startX, endX]
        sky_.insert(sky_.begin() + bestSIdx, SkyNode{startX, maxY + ph, pw});
        for (int j = bestSIdx + 1; j < static_cast<int>(sky_.size());) {
            SkyNode& cur = sky_[static_cast<std::size_t>(j)];
            const double oldRight = cur.x + cur.w;
            if (cur.x < endX - eps_) {
                if (oldRight <= endX + eps_) {
                    sky_.erase(sky_.begin() + j);
                    continue;
                }
                cur.x = endX;
                cur.w = oldRight - endX;
            }
            break;
        }
        for (int j = 0; j + 1 < static_cast<int>(sky_.size());) {
            if (std::fabs(sky_[static_cast<std::size_t>(j)].y - sky_[static_cast<std::size_t>(j + 1)].y) <= eps_) {
                sky_[static_cast<std::size_t>(j)].w += sky_[static_cast<std::size_t>(j + 1)].w;
                sky_.erase(sky_.begin() + j + 1);
            } else {
                ++j;
            }
        }
        return true;
    }

private:
    double binW_ = 0.0;
    double binH_ = 0.0;
    double eps_ = 1e-12;
    std::vector<SkyNode> sky_;
    std::vector<FreeRect> waste_;
};

/// 对低填充率的大孤岛（如空心窗框、L 形板、三角斜板）用精确 2D SAT（含全部多边形边与扇形三角，外扩 padUv）
/// 提取最多 3 个互不相交的内部安全空闲矩形，供紧凑模式将小孤岛无重叠嵌入空腔。
std::vector<FreeRect> extractChartCavities(const Mesh& work, const std::vector<std::uint32_t>& faces,
                                           double minU, double minV, double w, double h, bool rot90, double padUv)
{
    std::vector<FreeRect> out;
    const double cw = rot90 ? h : w;
    const double ch = rot90 ? w : h;
    if (cw <= 4.0 * padUv || ch <= 4.0 * padUv) {
        return out;
    }

    constexpr int G = 40;
    std::uint8_t occ[G * G] = {};
    auto toLocal = [&](const Vec2& p, double& lu, double& lv) {
        const double ru = static_cast<double>(p.u) - minU;
        const double rv = static_cast<double>(p.v) - minV;
        lu = rot90 ? rv : ru;
        lv = rot90 ? (w - ru) : rv;
    };

    // 1) 标记与多边形边界线段（外扩 padUv）相交的网格单元（兜底凹多边形边界）
    for (const std::uint32_t f : faces) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(work, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            double x1 = 0.0, y1 = 0.0, x2 = 0.0, y2 = 0.0;
            toLocal(work.uvs[work.corners[first + k].uv], x1, y1);
            toLocal(work.uvs[work.corners[first + (k + 1) % deg].uv], x2, y2);
            const double sx0 = std::min(x1, x2) - padUv;
            const double sx1 = std::max(x1, x2) + padUv;
            const double sy0 = std::min(y1, y2) - padUv;
            const double sy1 = std::max(y1, y2) + padUv;
            const int gx0 = std::max(0, static_cast<int>(std::floor(sx0 / cw * G)));
            const int gx1 = std::min(G - 1, static_cast<int>(std::floor(sx1 / cw * G)));
            const int gy0 = std::max(0, static_cast<int>(std::floor(sy0 / ch * G)));
            const int gy1 = std::min(G - 1, static_cast<int>(std::floor(sy1 / ch * G)));
            const double nx = -(y2 - y1);
            const double ny = x2 - x1;
            for (int gy = gy0; gy <= gy1; ++gy) {
                const double ry0 = static_cast<double>(gy) / G * ch - padUv;
                const double ry1 = static_cast<double>(gy + 1) / G * ch + padUv;
                for (int gx = gx0; gx <= gx1; ++gx) {
                    if (occ[gy * G + gx]) {
                        continue;
                    }
                    const double rx0 = static_cast<double>(gx) / G * cw - padUv;
                    const double rx1 = static_cast<double>(gx + 1) / G * cw + padUv;
                    const double dMin = nx * ((nx >= 0.0 ? rx0 : rx1) - x1) + ny * ((ny >= 0.0 ? ry0 : ry1) - y1);
                    const double dMax = nx * ((nx >= 0.0 ? rx1 : rx0) - x1) + ny * ((ny >= 0.0 ? ry1 : ry0) - y1);
                    if (dMin <= 1e-12 && dMax >= -1e-12) {
                        occ[gy * G + gx] = 1;
                    }
                }
            }
        }

        // 2) 标记与扇形三角形内部（外扩 padUv）相交的网格单元（完整 5 轴 2D SAT）
        double ax = 0.0, ay = 0.0;
        toLocal(work.uvs[work.corners[first].uv], ax, ay);
        for (std::uint32_t k = 1; k + 1 < deg; ++k) {
            double bx = 0.0, by = 0.0, cx = 0.0, cy = 0.0;
            toLocal(work.uvs[work.corners[first + k].uv], bx, by);
            toLocal(work.uvs[work.corners[first + k + 1].uv], cx, cy);
            const double tx0 = std::min({ax, bx, cx}) - padUv;
            const double tx1 = std::max({ax, bx, cx}) + padUv;
            const double ty0 = std::min({ay, by, cy}) - padUv;
            const double ty1 = std::max({ay, by, cy}) + padUv;
            const int gx0 = std::max(0, static_cast<int>(std::floor(tx0 / cw * G)));
            const int gx1 = std::min(G - 1, static_cast<int>(std::floor(tx1 / cw * G)));
            const int gy0 = std::max(0, static_cast<int>(std::floor(ty0 / ch * G)));
            const int gy1 = std::min(G - 1, static_cast<int>(std::floor(ty1 / ch * G)));
            for (int gy = gy0; gy <= gy1; ++gy) {
                const double ry0 = static_cast<double>(gy) / G * ch - padUv;
                const double ry1 = static_cast<double>(gy + 1) / G * ch + padUv;
                for (int gx = gx0; gx <= gx1; ++gx) {
                    if (occ[gy * G + gx]) {
                        continue;
                    }
                    const double rx0 = static_cast<double>(gx) / G * cw - padUv;
                    const double rx1 = static_cast<double>(gx + 1) / G * cw + padUv;
                    auto sepEdge = [&](double x1, double y1, double x2, double y2, double x3, double y3) {
                        double nx = -(y2 - y1);
                        double ny = x2 - x1;
                        const double dTri = nx * (x3 - x1) + ny * (y3 - y1);
                        if (std::fabs(dTri) <= 1e-18) {
                            return false;
                        }
                        if (dTri < 0.0) {
                            nx = -nx;
                            ny = -ny;
                        }
                        const double bxBest = (nx >= 0.0 ? rx1 : rx0) - x1;
                        const double byBest = (ny >= 0.0 ? ry1 : ry0) - y1;
                        return (nx * bxBest + ny * byBest) < -1e-12;
                    };
                    if (!sepEdge(ax, ay, bx, by, cx, cy) && !sepEdge(bx, by, cx, cy, ax, ay)
                        && !sepEdge(cx, cy, ax, ay, bx, by)) {
                        occ[gy * G + gx] = 1;
                    }
                }
            }
        }
    }

    // 直方图最大空矩形提取（最多 3 个互不相交腔体）
    for (int pass = 0; pass < 3; ++pass) {
        int hist[G] = {};
        int bestArea = 0;
        int bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
        for (int y = 0; y < G; ++y) {
            for (int x = 0; x < G; ++x) {
                hist[x] = occ[y * G + x] ? 0 : (hist[x] + 1);
            }
            for (int x = 0; x < G; ++x) {
                if (hist[x] == 0) {
                    continue;
                }
                int minH = hist[x];
                for (int x2 = x; x2 < G && hist[x2] > 0; ++x2) {
                    minH = std::min(minH, hist[x2]);
                    const int area = (x2 - x + 1) * minH;
                    if (area > bestArea) {
                        bestArea = area;
                        bx0 = x;
                        bx1 = x2 + 1;
                        by0 = y - minH + 1;
                        by1 = y + 1;
                    }
                }
            }
        }
        if (bestArea < 20) {
            break;
        }
        const double rx = static_cast<double>(bx0) / G * cw;
        const double ry = static_cast<double>(by0) / G * ch;
        const double rw = static_cast<double>(bx1 - bx0) / G * cw;
        const double rh = static_cast<double>(by1 - by0) / G * ch;
        if (rw > 2.0 * padUv && rh > 2.0 * padUv) {
            out.push_back(FreeRect{rx, ry, rw, rh});
        }
        for (int y = by0; y < by1; ++y) {
            for (int x = bx0; x < bx1; ++x) {
                occ[y * G + x] = 1;
            }
        }
    }
    return out;
}

/// 统一智能双精度二维打包核心：
/// - regularLayout == true：同尺寸孤岛（0.2% 容差）组成自适应网格块（支持整组保向 +90° 旋转），
///                          经 Skyline + Guillotine 二维装箱寻优，包围盒严格不重叠且同尺寸行列对齐；
/// - regularLayout == false：单孤岛独立保向 +90° 旋转装箱 + 大凹壳内部空腔嵌填，最大化贴图覆盖率。
bool packSmartComponents(const Mesh& work, const UvVertexComponents& comps, const PackOptions& options,
                         std::size_t triCount, std::vector<Vec2>& newUvs, std::vector<std::uint8_t>& placed,
                         PackResult& res)
{
    struct ChartItem {
        std::size_t comp = 0;
        double minU = 0.0;
        double minV = 0.0;
        double w = 0.0;
        double h = 0.0;
        double uvArea = 0.0;
        bool baseRot = false; // 规范横向朝向（cw >= ch）
        double cw = 0.0;
        double ch = 0.0;
        double fill = 1.0;
        std::vector<FreeRect> cav0;
        std::vector<FreeRect> cav1;
    };

    std::vector<ChartItem> charts;
    charts.reserve(comps.count);
    double totalContentArea = 0.0;
    for (std::size_t c = 0; c < comps.count; ++c) {
        if (comps.compUvs[c].empty()) {
            continue;
        }
        double uvArea = 0.0;
        for (const std::uint32_t f : comps.compFaces[c]) {
            uvArea += faceUvArea(work, f);
        }
        double minU = 1e300, maxU = -1e300, minV = 1e300, maxV = -1e300;
        bool hasFinite = false;
        for (const std::uint32_t u : comps.compUvs[c]) {
            const Vec2& t = work.uvs[u];
            if (!finiteVec2(t)) {
                continue;
            }
            minU = std::min(minU, static_cast<double>(t.u));
            maxU = std::max(maxU, static_cast<double>(t.u));
            minV = std::min(minV, static_cast<double>(t.v));
            maxV = std::max(maxV, static_cast<double>(t.v));
            hasFinite = true;
        }
        if (!hasFinite) {
            continue;
        }
        const double w = maxU - minU;
        const double h = maxV - minV;
        if (!(w > 1e-12) || !(h > 1e-12) || !(uvArea > 1e-20)) {
            continue;
        }
        ChartItem ci;
        ci.comp = c;
        ci.minU = minU;
        ci.minV = minV;
        ci.w = w;
        ci.h = h;
        ci.uvArea = uvArea;
        ci.baseRot = options.rotateCharts && (h > w + 1e-12);
        ci.cw = ci.baseRot ? h : w;
        ci.ch = ci.baseRot ? w : h;
        ci.fill = uvArea / (ci.cw * ci.ch);
        totalContentArea += ci.cw * ci.ch;
        charts.push_back(std::move(ci));
    }

    const std::size_t n = charts.size();
    if (n == 0) {
        res.error = "没有可打包的有效 UV 孤岛（UV 全部退化为零面积）";
        return false;
    }

    const bool groupIdentical = options.regularLayout;
    const bool nestCavities = !options.regularLayout;

    std::vector<std::size_t> bySize(n);
    for (std::size_t i = 0; i < n; ++i) {
        bySize[i] = i;
    }
    std::sort(bySize.begin(), bySize.end(), [&charts](std::size_t a, std::size_t b) {
        if (charts[a].ch != charts[b].ch) return charts[a].ch > charts[b].ch;
        if (charts[a].cw != charts[b].cw) return charts[a].cw > charts[b].cw;
        return a < b;
    });

    struct SizeGroup {
        double refW = 0.0;
        double refH = 0.0;
        double maxW = 0.0;
        double maxH = 0.0;
        std::vector<std::size_t> items;
    };
    std::vector<SizeGroup> groups;
    groups.reserve(n);
    for (const std::size_t idx : bySize) {
        const ChartItem& ci = charts[idx];
        bool join = false;
        if (groupIdentical && !groups.empty()) {
            SizeGroup& g = groups.back();
            const double tolH = std::max(1e-12, 2e-3 * std::max(ci.ch, g.refH));
            const double tolW = std::max(1e-12, 2e-3 * std::max(ci.cw, g.refW));
            if (std::fabs(ci.ch - g.refH) <= tolH && std::fabs(ci.cw - g.refW) <= tolW) {
                g.items.push_back(idx);
                g.maxW = std::max(g.maxW, ci.cw);
                g.maxH = std::max(g.maxH, ci.ch);
                join = true;
            }
        }
        if (!join) {
            SizeGroup g;
            g.refW = g.maxW = ci.cw;
            g.refH = g.maxH = ci.ch;
            g.items.push_back(idx);
            groups.push_back(std::move(g));
        }
    }

    const std::uint32_t effRes = options.resolution > 0 ? options.resolution : 2048u;
    const double padFrac =
        std::min(0.25, std::max(0.0, static_cast<double>(options.padding)) / static_cast<double>(effRes));
    const double marginFrac =
        std::min(0.25, std::max(0.0, static_cast<double>(options.margin)) / static_cast<double>(effRes));
    const double marginDenomFactor = std::max(0.5, 1.0 - 2.0 * marginFrac);
    double padUv = std::sqrt(std::max(1e-24, totalContentArea / 0.78)) * padFrac / marginDenomFactor;

    struct BlockPlacement {
        std::size_t groupIdx = 0;
        std::size_t cols = 1;
        double stepX = 0.0;
        double stepY = 0.0;
        double x = 0.0;
        double y = 0.0;
        bool useAltRot = false;
    };

    struct BlockSpec {
        std::size_t groupIdx = 0;
        std::size_t cols0 = 1, rows0 = 1;
        double sx0 = 0.0, sy0 = 0.0, bw0 = 0.0, bh0 = 0.0;
        bool allow0 = false;
        std::size_t cols1 = 1, rows1 = 1;
        double sx1 = 0.0, sy1 = 0.0, bw1 = 0.0, bh1 = 0.0;
        bool allow1 = false;
        double area = 0.0;
        double maxSide = 0.0;
        double height = 0.0;
    };

    std::vector<BlockPlacement> bestPlacements;
    double bestExtent = 1e300;
    double bestAspect = 1e300;
    double bestShapeMode = 0.0;
    int bestMode = 0;
    int bestSortMode = 0;

    SkylinePacker packer;
    std::vector<BlockSpec> specs;
    std::vector<std::size_t> ord;
    std::vector<BlockPlacement> curP;

    for (int iter = 0; iter < 2; ++iter) {
        if (nestCavities) {
            for (ChartItem& ch : charts) {
                ch.cav0.clear();
                ch.cav1.clear();
                if (ch.fill < 0.72 && (ch.cw * ch.ch) > totalContentArea * 0.0015) {
                    ch.cav0 = extractChartCavities(work, comps.compFaces[ch.comp], ch.minU, ch.minV, ch.w, ch.h,
                                                   ch.baseRot, padUv);
                    if (options.rotateCharts) {
                        ch.cav1 = extractChartCavities(work, comps.compFaces[ch.comp], ch.minU, ch.minV, ch.w, ch.h,
                                                       !ch.baseRot, padUv);
                    }
                }
            }
        }

        bestExtent = 1e300;
        bestAspect = 1e300;
        bestPlacements.clear();

        double totalCellArea = 0.0;
        double minValidSide = 0.0;
        for (const SizeGroup& g : groups) {
            const double cw = g.maxW + padUv;
            const double ch = g.maxH + padUv;
            totalCellArea += static_cast<double>(g.items.size()) * cw * ch;
            minValidSide = std::max(minValidSide, std::max(cw, ch));
        }
        const double lowerBoundSide =
            std::max(minValidSide, std::sqrt(std::max(1e-24, totalCellArea * (nestCavities ? 0.84 : 0.98))));
        const double epsCmp = std::max(1e-18, lowerBoundSide * 1e-10);

        auto runAttempt = [&](double binSide, double sm, int mode, int sortMode,
                              std::vector<BlockPlacement>& outP, double& outSX, double& outSY) -> bool {
            specs.clear();
            specs.reserve(groups.size());
            const double binEps = std::max(1e-18, binSide * 1e-11);
            for (std::size_t gi = 0; gi < groups.size(); ++gi) {
                const SizeGroup& g = groups[gi];
                const std::size_t m = g.items.size();
                const double sx0 = g.maxW + padUv;
                const double sy0 = g.maxH + padUv;
                auto chooseCols = [&](double sx, double sy) -> std::size_t {
                    if (m <= 1) {
                        return 1;
                    }
                    std::size_t maxFit =
                        sx > 0.0 ? std::max<std::size_t>(1, static_cast<std::size_t>(std::floor((binSide + binEps) / sx)))
                                 : m;
                    maxFit = std::min(maxFit, m);
                    std::size_t targetCols = maxFit;
                    if (sm <= 0.0) {
                        const double cIdeal = std::sqrt(static_cast<double>(m) * sy / std::max(1e-24, sx));
                        targetCols = std::max<std::size_t>(
                            1, std::min(maxFit, static_cast<std::size_t>(std::round(cIdeal))));
                    } else {
                        const std::size_t lim =
                            sx > 0.0 ? std::max<std::size_t>(
                                           1, static_cast<std::size_t>(std::floor((binSide * sm + binEps) / sx)))
                                     : m;
                        targetCols = std::min(maxFit, lim);
                    }
                    const std::size_t r = (m + targetCols - 1) / targetCols;
                    return (m + r - 1) / r;
                };

                BlockSpec sp;
                sp.groupIdx = gi;
                sp.sx0 = sx0;
                sp.sy0 = sy0;
                sp.cols0 = chooseCols(sx0, sy0);
                sp.rows0 = (m + sp.cols0 - 1) / sp.cols0;
                sp.bw0 = static_cast<double>(sp.cols0) * sx0;
                sp.bh0 = static_cast<double>(sp.rows0) * sy0;
                sp.allow0 = (sp.bw0 <= binSide + binEps && sp.bh0 <= binSide + binEps);

                if (options.rotateCharts) {
                    const double sx1 = sy0;
                    const double sy1 = sx0;
                    sp.sx1 = sx1;
                    sp.sy1 = sy1;
                    std::size_t c1 = std::max<std::size_t>(1, sp.rows0);
                    if (static_cast<double>(c1) * sx1 > binSide + binEps) {
                        c1 = chooseCols(sx1, sy1);
                    }
                    std::size_t r1 = (m + c1 - 1) / c1;
                    c1 = (m + r1 - 1) / r1;
                    r1 = (m + c1 - 1) / c1;
                    sp.cols1 = c1;
                    sp.rows1 = r1;
                    sp.bw1 = static_cast<double>(c1) * sx1;
                    sp.bh1 = static_cast<double>(r1) * sy1;
                    sp.allow1 = (sp.bw1 <= binSide + binEps && sp.bh1 <= binSide + binEps)
                                && (std::fabs(sp.bw1 - sp.bw0) > binEps || std::fabs(sp.bh1 - sp.bh0) > binEps);
                }
                if (!sp.allow0 && !sp.allow1) {
                    return false;
                }
                sp.area = sp.allow0 ? sp.bw0 * sp.bh0 : sp.bw1 * sp.bh1;
                sp.maxSide = sp.allow0 ? std::max(sp.bw0, sp.bh0) : std::max(sp.bw1, sp.bh1);
                sp.height = sp.allow0 ? sp.bh0 : sp.bh1;
                specs.push_back(sp);
            }

            ord.resize(specs.size());
            for (std::size_t i = 0; i < ord.size(); ++i) {
                ord[i] = i;
            }
            std::sort(ord.begin(), ord.end(), [&](std::size_t a, std::size_t b) {
                const BlockSpec& sa = specs[a];
                const BlockSpec& sb = specs[b];
                if (sortMode == 0) {
                    if (std::fabs(sa.area - sb.area) > binEps) return sa.area > sb.area;
                    if (std::fabs(sa.maxSide - sb.maxSide) > binEps) return sa.maxSide > sb.maxSide;
                } else if (sortMode == 1) {
                    if (std::fabs(sa.maxSide - sb.maxSide) > binEps) return sa.maxSide > sb.maxSide;
                    if (std::fabs(sa.area - sb.area) > binEps) return sa.area > sb.area;
                } else {
                    if (std::fabs(sa.height - sb.height) > binEps) return sa.height > sb.height;
                    if (std::fabs(sa.area - sb.area) > binEps) return sa.area > sb.area;
                }
                return a < b;
            });

            packer.init(binSide, binSide);
            outP.clear();
            outP.reserve(specs.size());
            outSX = 0.0;
            outSY = 0.0;
            for (const std::size_t idx : ord) {
                const BlockSpec& sp = specs[idx];
                double px = 0.0;
                double py = 0.0;
                bool use1 = false;
                if (!packer.insert2(sp.bw0, sp.bh0, sp.allow0, sp.bw1, sp.bh1, sp.allow1, mode, px, py, use1)) {
                    return false;
                }
                BlockPlacement bp;
                bp.groupIdx = sp.groupIdx;
                bp.cols = use1 ? sp.cols1 : sp.cols0;
                bp.stepX = use1 ? sp.sx1 : sp.sx0;
                bp.stepY = use1 ? sp.sy1 : sp.sy0;
                bp.x = px;
                bp.y = py;
                bp.useAltRot = use1;
                outP.push_back(bp);
                outSX = std::max(outSX, px + (use1 ? sp.bw1 : sp.bw0));
                outSY = std::max(outSY, py + (use1 ? sp.bh1 : sp.bh0));

                if (nestCavities) {
                    const SizeGroup& g = groups[sp.groupIdx];
                    for (std::size_t k = 0; k < g.items.size(); ++k) {
                        const ChartItem& ch = charts[g.items[k]];
                        const std::vector<FreeRect>& cavs = use1 ? ch.cav1 : ch.cav0;
                        if (cavs.empty()) {
                            continue;
                        }
                        const double cx = px + static_cast<double>(k % bp.cols) * bp.stepX;
                        const double cy = py + static_cast<double>(k / bp.cols) * bp.stepY;
                        for (const FreeRect& cv : cavs) {
                            packer.addDisjointFreeRect(cx + cv.x, cy + cv.y, cv.w, cv.h);
                        }
                    }
                }
            }
            return true;
        };

        auto evalStrategy = [&](double sm, int mode, int sortMode, int bsSteps) {
            double hi = lowerBoundSide * 1.02;
            double sx = 0.0, sy = 0.0;
            int expand = 0;
            while (!runAttempt(hi, sm, mode, sortMode, curP, sx, sy) && expand < 12) {
                hi *= 1.15;
                ++expand;
            }
            if (expand >= 12) {
                return;
            }
            auto consider = [&](const std::vector<BlockPlacement>& p, double spx, double spy) {
                const double ext = std::max(spx, spy);
                const double asp = ext > 0.0 ? std::fabs(spx - spy) / ext : 0.0;
                if (ext < bestExtent - epsCmp || (std::fabs(ext - bestExtent) <= epsCmp && asp < bestAspect)) {
                    bestExtent = ext;
                    bestAspect = asp;
                    bestPlacements = p;
                    bestShapeMode = sm;
                    bestMode = mode;
                    bestSortMode = sortMode;
                }
            };
            consider(curP, sx, sy);

            double lo = lowerBoundSide * 0.96;
            for (int bs = 0; bs < bsSteps; ++bs) {
                const double mid = 0.5 * (lo + hi);
                if (mid >= bestExtent) {
                    hi = mid;
                    continue;
                }
                if (runAttempt(mid, sm, mode, sortMode, curP, sx, sy)) {
                    consider(curP, sx, sy);
                    hi = std::min(mid, std::max(sx, sy));
                } else {
                    lo = mid;
                }
            }
        };

        if (iter == 0) {
            // 第 0 轮：在多分块策略 × 天际线策略 × 排序策略中全面择优
            const double shapeModes[4] = {0.0, 0.35, 0.60, 1.0};
            for (const double sm : shapeModes) {
                if (!groupIdentical && sm > 0.0) {
                    continue;
                }
                for (int mode = 0; mode < 2; ++mode) {
                    const int sortLimit = groupIdentical ? 3 : 2;
                    for (int sortMode = 0; sortMode < sortLimit; ++sortMode) {
                        evalStrategy(sm, mode, sortMode, groupIdentical ? 5 : 4);
                    }
                }
            }
        } else {
            // 第 1 轮（微调 padUv 后的精修）：复用首轮胜出策略组合并辅以紧凑块对照，极速收敛
            evalStrategy(bestShapeMode, bestMode, bestSortMode, 5);
            if (groupIdentical && bestShapeMode != 0.0) {
                evalStrategy(0.0, bestMode, bestSortMode, 4);
            }
        }

        if (bestPlacements.empty()) {
            break;
        }
        const double actualContentSpan = std::max(1e-20, bestExtent - padUv);
        padUv = actualContentSpan * padFrac / marginDenomFactor;
    }

    if (bestPlacements.empty()) {
        res.error = "打包布局求解失败";
        return false;
    }

    std::vector<double> outU(work.uvs.size(), 0.0);
    std::vector<double> outV(work.uvs.size(), 0.0);
    double minU = 1e300, maxU = -1e300, minV = 1e300, maxV = -1e300;
    bool hasPlaced = false;

    for (const BlockPlacement& bp : bestPlacements) {
        const SizeGroup& g = groups[bp.groupIdx];
        for (std::size_t k = 0; k < g.items.size(); ++k) {
            const double px = bp.x + static_cast<double>(k % bp.cols) * bp.stepX;
            const double py = bp.y + static_cast<double>(k / bp.cols) * bp.stepY;
            const ChartItem& ci = charts[g.items[k]];
            const bool rot = bp.useAltRot ? (!ci.baseRot) : ci.baseRot;
            for (const std::uint32_t u : comps.compUvs[ci.comp]) {
                const Vec2& t = work.uvs[u];
                if (!finiteVec2(t)) {
                    continue;
                }
                const double relU = static_cast<double>(t.u) - ci.minU;
                const double relV = static_cast<double>(t.v) - ci.minV;
                // 保向 +90° 正交旋转（行列式 +1，绝不镜像翻转面绕向）
                const double nu = rot ? (px + relV) : (px + relU);
                const double nv = rot ? (py + (ci.w - relU)) : (py + relV);
                outU[u] = nu;
                outV[u] = nv;
                placed[u] = 1;
                minU = std::min(minU, nu);
                maxU = std::max(maxU, nu);
                minV = std::min(minV, nv);
                maxV = std::max(maxV, nv);
                hasPlaced = true;
            }
        }
    }

    if (!hasPlaced) {
        res.error = "打包未放置任何有效 UV";
        return false;
    }

    const double spanU = std::max(0.0, maxU - minU);
    const double spanV = std::max(0.0, maxV - minV);
    const double extent = std::max(spanU, spanV);
    const double marginUv = extent * marginFrac / marginDenomFactor;
    const double denom = extent + 2.0 * marginUv;
    if (!(denom > 0.0) || !std::isfinite(denom)) {
        res.error = "打包结果范围无效";
        return false;
    }
    // 靠左下角紧贴 margin 边界（保留四周边距，不居中悬空；长边同时贴紧右/上 margin 边界，剩余空位集中到顶部/右侧）。
    const double offsetU = marginUv - minU;
    const double offsetV = marginUv - minV;

    for (std::size_t u = 0; u < work.uvs.size(); ++u) {
        if (!placed[u]) {
            continue;
        }
        double nu = (outU[u] + offsetU) / denom;
        double nv = (outV[u] + offsetV) / denom;
        if (!std::isfinite(nu) || !std::isfinite(nv)) {
            placed[u] = 0;
            continue;
        }
        nu = std::max(0.0, std::min(1.0, nu));
        nv = std::max(0.0, std::min(1.0, nv));
        newUvs[u] = Vec2{static_cast<float>(nu), static_cast<float>(nv)};
    }

    res.charts = n;
    res.atlases = 1;
    res.triangles = triCount;
    res.texelsPerUnit = static_cast<float>(static_cast<double>(effRes) / denom);
    res.width = effRes;
    res.height = effRes;
    res.ok = true;
    return true;
}

/// 按选中面列表过滤顶点连通分量：分量内任一面被选中即整座刚体分量参与打包，
/// 未选中分量的 UV 坐标不进入后续矫正 / 统一密度 / 装箱与折叠流程。
UvVertexComponents filterSelectedComponents(const UvVertexComponents& full,
                                            const std::vector<std::uint32_t>& selectedFaces,
                                            std::vector<std::uint8_t>& outActiveFaces)
{
    outActiveFaces.clear();
    if (selectedFaces.empty() || full.count == 0) {
        return full;
    }
    std::vector<std::uint8_t> keepComp(full.count, 0);
    for (const std::uint32_t f : selectedFaces) {
        if (f < full.faceComp.size()) {
            const std::uint32_t c = full.faceComp[f];
            if (c < full.count) {
                keepComp[c] = 1;
            }
        }
    }
    UvVertexComponents sub;
    sub.faceComp.assign(full.faceComp.size(), kInvalidIndex);
    sub.uvComp.assign(full.uvComp.size(), kInvalidIndex);
    outActiveFaces.assign(full.faceComp.size(), 0);
    for (std::size_t c = 0; c < full.count; ++c) {
        if (!keepComp[c]) {
            continue;
        }
        const std::uint32_t newId = static_cast<std::uint32_t>(sub.count++);
        sub.compFaces.push_back(full.compFaces[c]);
        sub.compUvs.push_back(full.compUvs[c]);
        for (const std::uint32_t f : full.compFaces[c]) {
            if (f < sub.faceComp.size()) {
                sub.faceComp[f] = newId;
                outActiveFaces[f] = 1;
            }
        }
        for (const std::uint32_t u : full.compUvs[c]) {
            if (u < sub.uvComp.size()) {
                sub.uvComp[u] = newId;
            }
        }
    }
    return sub;
}

} // namespace

PackResult packUvIslands(Mesh& mesh, const UvTopology& topo, const PackOptions& options,
                         const std::vector<std::uint32_t>& selectedFaces)
{
    (void)topo;
    PackResult res;
    if (mesh.uvs.empty() || mesh.faces.empty() || mesh.corners.empty()) {
        res.error = "空网格";
        return res;
    }

    const UvVertexComponents fullComps = buildUvVertexComponents(mesh);
    if (fullComps.count == 0) {
        res.error = "没有可打包的 UV 面";
        return res;
    }
    std::vector<std::uint8_t> activeFaces;
    const UvVertexComponents comps = filterSelectedComponents(fullComps, selectedFaces, activeFaces);
    if (comps.count == 0) {
        res.error = "选区内没有可打包的 UV 面";
        return res;
    }
    const bool partial = !activeFaces.empty();

    Mesh work = mesh;
    if (options.preserve3DRatio) {
        rectifyPlanarComponents(work, comps);
        const float texSize = static_cast<float>(options.resolution > 0 ? options.resolution : 2048u);
        uniformComponentDensity(work, comps, texSize);
    }

    std::vector<std::uint8_t> referenced(mesh.uvs.size(), 0);
    std::size_t triCount = 0;
    for (std::uint32_t fi = 0; fi < mesh.faces.size(); ++fi) {
        if (partial && activeFaces[fi] == 0) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, fi, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[first + k].uv;
            if (uv < referenced.size()) {
                referenced[uv] = 1;
            }
        }
        const std::uint32_t a = mesh.corners[first].uv;
        if (a >= mesh.uvs.size() || !finiteVec2(work.uvs[a])) {
            continue;
        }
        for (std::uint32_t i = 1; i + 1 < deg; ++i) {
            const std::uint32_t b = mesh.corners[first + i].uv;
            const std::uint32_t c = mesh.corners[first + i + 1].uv;
            if (b >= mesh.uvs.size() || c >= mesh.uvs.size()) {
                continue;
            }
            if (a == b || b == c || a == c) {
                continue;
            }
            if (!finiteVec2(work.uvs[b]) || !finiteVec2(work.uvs[c])) {
                continue;
            }
            ++triCount;
        }
    }
    if (triCount == 0) {
        res.error = "没有可打包的 UV 三角形";
        return res;
    }

    std::vector<Vec2> newUvs = mesh.uvs;
    std::vector<std::uint8_t> placed(newUvs.size(), 0);
    if (!packSmartComponents(work, comps, options, triCount, newUvs, placed, res)) {
        return res;
    }

    foldUnplacedUvs(mesh, newUvs, placed, referenced, partial ? &activeFaces : nullptr);

    std::size_t moved = 0;
    for (std::size_t i = 0; i < newUvs.size(); ++i) {
        if (newUvs[i] != mesh.uvs[i]) {
            ++moved;
        }
    }
    res.movedUvs = moved;
    res.utilization = static_cast<float>(
        std::max(0.0, std::min(1.0, coverageFraction(mesh, newUvs, partial ? &activeFaces : nullptr))));
    mesh.uvs.swap(newUvs);
    return res;
}

} // namespace muv
