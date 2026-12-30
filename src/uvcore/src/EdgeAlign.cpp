#include "muv/EdgeAlign.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numeric>
#include <vector>

namespace muv {

namespace {

bool finite2(const Vec2& p)
{
    return std::isfinite(p.u) && std::isfinite(p.v);
}

bool finite3(const Vec3& p)
{
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

double clampD(double v, double lo, double hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

bool faceRangeOk(const Mesh& mesh, const Face& face)
{
    if (face.cornerCount == 0 || face.firstCorner >= mesh.corners.size()) {
        return false;
    }
    return static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount
           <= static_cast<std::uint64_t>(mesh.corners.size());
}

/// 收集壳（UV 孤岛）的全部 UV 顶点与面索引。
void gatherShell(const Mesh& mesh, const UvTopology& topo, std::uint32_t shellId,
                 std::vector<std::uint32_t>& uvList, std::vector<std::uint32_t>& faces)
{
    uvList.clear();
    faces.clear();
    if (!topo.built() || shellId >= topo.islandCount()) {
        return;
    }
    std::vector<std::uint8_t> seen(mesh.uvs.size(), 0);
    for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
        if (topo.faceIsland(f) != shellId) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face)) {
            continue;
        }
        faces.push_back(f);
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
            if (uv < mesh.uvs.size() && !seen[uv]) {
                seen[uv] = 1;
                uvList.push_back(uv);
            }
        }
    }
    std::sort(uvList.begin(), uvList.end());
}

/// 面 UV 重心（用于边界外法线朝向判定）。
bool faceUvCentroid(const Mesh& mesh, std::uint32_t f, double& cx, double& cy)
{
    if (f >= mesh.faces.size()) {
        return false;
    }
    const Face& face = mesh.faces[f];
    if (!faceRangeOk(mesh, face)) {
        return false;
    }
    double su = 0.0;
    double sv = 0.0;
    int n = 0;
    for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
        const Corner& c = mesh.corners[face.firstCorner + k];
        if (c.uv >= mesh.uvs.size()) {
            continue;
        }
        const Vec2& t = mesh.uvs[c.uv];
        if (!finite2(t)) {
            continue;
        }
        su += t.u;
        sv += t.v;
        ++n;
    }
    if (n == 0) {
        return false;
    }
    cx = su / n;
    cy = sv / n;
    return true;
}

std::vector<std::uint8_t> maskOf(std::size_t n, const std::vector<std::uint32_t>& verts)
{
    std::vector<std::uint8_t> m(n, 0);
    for (const std::uint32_t v : verts) {
        if (v < n) {
            m[v] = 1;
        }
    }
    return m;
}

void sortSegments(std::vector<AlignSegment>& segs, bool byU)
{
    std::sort(segs.begin(), segs.end(), [byU](const AlignSegment& x, const AlignSegment& y) {
        const float x0 = byU ? x.a.u : x.a.v;
        const float x1 = byU ? x.b.u : x.b.v;
        const float y0 = byU ? y.a.u : y.a.v;
        const float y1 = byU ? y.b.u : y.b.v;
        if (x0 != y0) {
            return x0 < y0;
        }
        return x1 < y1;
    });
}

// ---------------------------------------------------------------------------
// ARAP 局部模板与面积 / 比例估计
// ---------------------------------------------------------------------------

struct ArapTri {
    std::uint32_t uv[3] = {0, 0, 0};
    double lx[3] = {0.0, 0.0, 0.0};
    double ly[3] = {0.0, 0.0, 0.0};
    double weight = 1.0;
};

/// 3D 三角形等距映射到 2D 局部坐标系：(0,0)、(l1,0)、(x2,y2)。
bool triLocal2D(const Vec3& p0, const Vec3& p1, const Vec3& p2, double out[3][2])
{
    if (!finite3(p0) || !finite3(p1) || !finite3(p2)) {
        return false;
    }
    const double e1x = static_cast<double>(p1.x) - p0.x;
    const double e1y = static_cast<double>(p1.y) - p0.y;
    const double e1z = static_cast<double>(p1.z) - p0.z;
    const double e2x = static_cast<double>(p2.x) - p0.x;
    const double e2y = static_cast<double>(p2.y) - p0.y;
    const double e2z = static_cast<double>(p2.z) - p0.z;
    const double l1 = std::sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
    if (l1 < 1e-8) {
        return false;
    }
    const double ux = e1x / l1;
    const double uy = e1y / l1;
    const double uz = e1z / l1;
    const double x2 = e2x * ux + e2y * uy + e2z * uz;
    const double px = e2x - x2 * ux;
    const double py = e2y - x2 * uy;
    const double pz = e2z - x2 * uz;
    const double y2 = std::sqrt(px * px + py * py + pz * pz);
    if (y2 < 1e-8) {
        return false;
    }
    out[0][0] = 0.0;
    out[0][1] = 0.0;
    out[1][0] = l1;
    out[1][1] = 0.0;
    out[2][0] = x2;
    out[2][1] = y2;
    return true;
}

bool buildArapTris(const Mesh& mesh, const std::vector<std::uint32_t>& faces, double scale,
                   std::vector<ArapTri>& out)
{
    out.clear();
    // 先按整壳有向 UV 面积判定统一手性（镜像壳为负），避免个别被拉平/瞬时折叠的三角形
    // 在逐面判定时被丢弃或反向锁定，导致镜像带孔壳局部扭曲。
    double shellSignedArea2 = 0.0;
    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const Corner& c0 = mesh.corners[face.firstCorner];
            const Corner& c1 = mesh.corners[face.firstCorner + k];
            const Corner& c2 = mesh.corners[face.firstCorner + k + 1];
            if (c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec2& t0 = mesh.uvs[c0.uv];
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            if (!finite2(t0) || !finite2(t1) || !finite2(t2)) {
                continue;
            }
            shellSignedArea2 += (static_cast<double>(t1.u) - t0.u) * (static_cast<double>(t2.v) - t0.v)
                                - (static_cast<double>(t2.u) - t0.u) * (static_cast<double>(t1.v) - t0.v);
        }
    }
    const double shellYSign = (shellSignedArea2 < -1e-14) ? -1.0 : ((shellSignedArea2 > 1e-14) ? 1.0 : 0.0);

    const auto emitTri = [&](const Corner& c0, const Corner& c1, const Corner& c2, double splitWeight) {
        if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()
            || c2.vertex >= mesh.positions.size()) {
            return;
        }
        if (c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
            return;
        }
        if (!finite2(mesh.uvs[c0.uv]) || !finite2(mesh.uvs[c1.uv]) || !finite2(mesh.uvs[c2.uv])) {
            return;
        }
        double loc[3][2];
        if (!triLocal2D(mesh.positions[c0.vertex], mesh.positions[c1.vertex], mesh.positions[c2.vertex], loc)) {
            return;
        }
        double ySign = shellYSign;
        if (ySign == 0.0) {
            const double cross = (static_cast<double>(mesh.uvs[c1.uv].u) - mesh.uvs[c0.uv].u)
                                     * (static_cast<double>(mesh.uvs[c2.uv].v) - mesh.uvs[c0.uv].v)
                                 - (static_cast<double>(mesh.uvs[c2.uv].u) - mesh.uvs[c0.uv].u)
                                       * (static_cast<double>(mesh.uvs[c1.uv].v) - mesh.uvs[c0.uv].v);
            if (std::fabs(cross) < 1e-14) {
                return;
            }
            ySign = cross < 0.0 ? -1.0 : 1.0;
        }
        const double area3d = 0.5 * loc[1][0] * loc[2][1];
        if (!std::isfinite(area3d) || area3d < 1e-14) {
            return;
        }
        ArapTri t;
        t.uv[0] = c0.uv;
        t.uv[1] = c1.uv;
        t.uv[2] = c2.uv;
        t.weight = splitWeight * area3d;
        for (int i = 0; i < 3; ++i) {
            t.lx[i] = loc[i][0] * scale;
            t.ly[i] = loc[i][1] * scale * ySign;
        }
        out.push_back(t);
    };

    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        if (face.cornerCount == 4) {
            // 四边形同时使用两条对角线剖分（各占 0.5 权重），消除单对角线扇形剖分
            // 带来的角点权重不均与手性斜向偏置（4 四边形带孔环壳尤为敏感）。
            const Corner& c0 = mesh.corners[face.firstCorner];
            const Corner& c1 = mesh.corners[face.firstCorner + 1];
            const Corner& c2 = mesh.corners[face.firstCorner + 2];
            const Corner& c3 = mesh.corners[face.firstCorner + 3];
            emitTri(c0, c1, c2, 0.5);
            emitTri(c0, c2, c3, 0.5);
            emitTri(c1, c2, c3, 0.5);
            emitTri(c1, c3, c0, 0.5);
        } else {
            for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
                const Corner& c0 = mesh.corners[face.firstCorner];
                const Corner& c1 = mesh.corners[face.firstCorner + k];
                const Corner& c2 = mesh.corners[face.firstCorner + k + 1];
                emitTri(c0, c1, c2, 1.0);
            }
        }
    }
    return !out.empty();
}

/// 把局部模板刚性旋转对齐到当前 UV：返回 (cos, sin) 与源 / 目标重心。
void fitRigidRotation(const ArapTri& t, const Mesh& mesh, double& cosA, double& sinA, double& cxs, double& cys,
                      double& cxd, double& cyd)
{
    cxs = (t.lx[0] + t.lx[1] + t.lx[2]) / 3.0;
    cys = (t.ly[0] + t.ly[1] + t.ly[2]) / 3.0;
    double dx[3];
    double dy[3];
    cxd = 0.0;
    cyd = 0.0;
    for (int i = 0; i < 3; ++i) {
        dx[i] = mesh.uvs[t.uv[i]].u;
        dy[i] = mesh.uvs[t.uv[i]].v;
        cxd += dx[i];
        cyd += dy[i];
    }
    cxd /= 3.0;
    cyd /= 3.0;
    double a = 0.0;
    double b = 0.0;
    for (int i = 0; i < 3; ++i) {
        const double rx = t.lx[i] - cxs;
        const double ry = t.ly[i] - cys;
        const double tx = dx[i] - cxd;
        const double ty = dy[i] - cyd;
        a += rx * tx + ry * ty;
        b += rx * ty - ry * tx;
    }
    const double norm = std::sqrt(a * a + b * b);
    if (norm < 1e-10) {
        cosA = 1.0;
        sinA = 0.0;
        return;
    }
    cosA = a / norm;
    sinA = b / norm;
}

struct ShellArea {
    double geoArea = 0.0;
    double uvArea = 0.0;
};

ShellArea computeShellAreas(const Mesh& mesh, const std::vector<std::uint32_t>& faces)
{
    ShellArea out;
    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        const Corner& c0 = mesh.corners[face.firstCorner];
        if (c0.vertex >= mesh.positions.size() || c0.uv >= mesh.uvs.size()) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const Corner& c1 = mesh.corners[face.firstCorner + k];
            const Corner& c2 = mesh.corners[face.firstCorner + k + 1];
            if (c1.vertex >= mesh.positions.size() || c2.vertex >= mesh.positions.size()
                || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec3& p0 = mesh.positions[c0.vertex];
            const Vec3& p1 = mesh.positions[c1.vertex];
            const Vec3& p2 = mesh.positions[c2.vertex];
            if (finite3(p0) && finite3(p1) && finite3(p2)) {
                const double ax = static_cast<double>(p1.x) - p0.x;
                const double ay = static_cast<double>(p1.y) - p0.y;
                const double az = static_cast<double>(p1.z) - p0.z;
                const double bx = static_cast<double>(p2.x) - p0.x;
                const double by = static_cast<double>(p2.y) - p0.y;
                const double bz = static_cast<double>(p2.z) - p0.z;
                const double cx = ay * bz - az * by;
                const double cy = az * bx - ax * bz;
                const double cz = ax * by - ay * bx;
                const double a3 = 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
                if (std::isfinite(a3)) {
                    out.geoArea += a3;
                }
            }
            const Vec2& t0 = mesh.uvs[c0.uv];
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            if (finite2(t0) && finite2(t1) && finite2(t2)) {
                const double a2 = 0.5 * std::fabs((static_cast<double>(t1.u) - t0.u)
                                                      * (static_cast<double>(t2.v) - t0.v)
                                                  - (static_cast<double>(t2.u) - t0.u)
                                                        * (static_cast<double>(t1.v) - t0.v));
                if (std::isfinite(a2)) {
                    out.uvArea += a2;
                }
            }
        }
    }
    return out;
}

/// 遍历壳内面的每条 3D 边，回调 (du, dv, len3d)；索引非法 / 非有限 / 退化边跳过。
template <typename Fn>
void forEachShellEdge(const Mesh& mesh, const std::vector<std::uint32_t>& faces, Fn&& fn)
{
    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        const std::uint32_t n = face.cornerCount;
        for (std::uint32_t k = 0; k < n; ++k) {
            const Corner& c0 = mesh.corners[face.firstCorner + k];
            const Corner& c1 = mesh.corners[face.firstCorner + (k + 1) % n];
            if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()
                || c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec3& g0 = mesh.positions[c0.vertex];
            const Vec3& g1 = mesh.positions[c1.vertex];
            if (!finite3(g0) || !finite3(g1)) {
                continue;
            }
            const double ex = static_cast<double>(g1.x) - g0.x;
            const double ey = static_cast<double>(g1.y) - g0.y;
            const double ez = static_cast<double>(g1.z) - g0.z;
            const double len3d = std::sqrt(ex * ex + ey * ey + ez * ez);
            if (len3d < 1e-8) {
                continue;
            }
            const Vec2& p0 = mesh.uvs[c0.uv];
            const Vec2& p1 = mesh.uvs[c1.uv];
            if (!finite2(p0) || !finite2(p1)) {
                continue;
            }
            const double du = std::fabs(static_cast<double>(p1.u) - p0.u);
            const double dv = std::fabs(static_cast<double>(p1.v) - p0.v);
            fn(du, dv, len3d);
        }
    }
}

double fallbackAreaScale(const Mesh& mesh, const std::vector<std::uint32_t>& faces)
{
    const ShellArea area = computeShellAreas(mesh, faces);
    if (area.geoArea > 1e-8 && area.uvArea > 1e-10) {
        return std::sqrt(area.uvArea / area.geoArea);
    }
    return 0.01;
}

/// 基于 3D 表面梯度范数（||∇_3D v|| 或 ||∇_3D u||）的面积加权均值估计 UV/3D 比例尺。
/// 相比逐边统计 dv/len3d，梯度范数对斜接角边（如带内孔方环的 45° 内接边）、三角剖分对角线、
/// 镜像绕序以及另一轴的梯形拉伸 / 错切完全不变，避免比例尺被斜边系统性低估而把整体压窄。
double estimateAxisAlignedScale(const Mesh& mesh, const std::vector<std::uint32_t>& faces, bool useV)
{
    double gradSum = 0.0;
    double areaSum = 0.0;
    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const Corner& c0 = mesh.corners[face.firstCorner];
            const Corner& c1 = mesh.corners[face.firstCorner + k];
            const Corner& c2 = mesh.corners[face.firstCorner + k + 1];
            if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()
                || c2.vertex >= mesh.positions.size()) {
                continue;
            }
            if (c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec2& t0 = mesh.uvs[c0.uv];
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            if (!finite2(t0) || !finite2(t1) || !finite2(t2)) {
                continue;
            }
            double loc[3][2];
            if (!triLocal2D(mesh.positions[c0.vertex], mesh.positions[c1.vertex], mesh.positions[c2.vertex], loc)) {
                continue;
            }
            const double l1 = loc[1][0];
            const double x2 = loc[2][0];
            const double y2 = loc[2][1];
            const double s0 = useV ? static_cast<double>(t0.v) : static_cast<double>(t0.u);
            const double s1 = useV ? static_cast<double>(t1.v) : static_cast<double>(t1.u);
            const double s2 = useV ? static_cast<double>(t2.v) : static_cast<double>(t2.u);
            const double gx = (s1 - s0) / l1;
            const double gy = ((s2 - s0) - gx * x2) / y2;
            const double gradNorm = std::sqrt(gx * gx + gy * gy);
            const double area3d = 0.5 * l1 * y2;
            if (std::isfinite(gradNorm) && gradNorm > 1e-8 && std::isfinite(area3d) && area3d > 1e-14) {
                gradSum += gradNorm * area3d;
                areaSum += area3d;
            }
        }
    }
    if (areaSum > 1e-10 && gradSum > 1e-10) {
        return gradSum / areaSum;
    }
    return fallbackAreaScale(mesh, faces);
}

/// 估计单轴锁定时自由轴相对锁定轴的全局错切系数：
/// lockV=true 返回 (∇u·∇v)/||∇v||^2（仅 U 松弛时消除 u += k*v 错切，对刚性旋转壳恒为 0）；
/// lockV=false 返回 (∇u·∇v)/||∇u||^2（仅 V 松弛时消除 v += k*u 错切）。
double estimateGlobalAxisShear(const Mesh& mesh, const std::vector<std::uint32_t>& faces, bool lockV)
{
    double dotSum = 0.0;
    double denomSum = 0.0;
    for (const std::uint32_t f : faces) {
        if (f >= mesh.faces.size()) {
            continue;
        }
        const Face& face = mesh.faces[f];
        if (!faceRangeOk(mesh, face) || face.cornerCount < 3) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            const Corner& c0 = mesh.corners[face.firstCorner];
            const Corner& c1 = mesh.corners[face.firstCorner + k];
            const Corner& c2 = mesh.corners[face.firstCorner + k + 1];
            if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()
                || c2.vertex >= mesh.positions.size()) {
                continue;
            }
            if (c0.uv >= mesh.uvs.size() || c1.uv >= mesh.uvs.size() || c2.uv >= mesh.uvs.size()) {
                continue;
            }
            const Vec2& t0 = mesh.uvs[c0.uv];
            const Vec2& t1 = mesh.uvs[c1.uv];
            const Vec2& t2 = mesh.uvs[c2.uv];
            if (!finite2(t0) || !finite2(t1) || !finite2(t2)) {
                continue;
            }
            double loc[3][2];
            if (!triLocal2D(mesh.positions[c0.vertex], mesh.positions[c1.vertex], mesh.positions[c2.vertex], loc)) {
                continue;
            }
            const double l1 = loc[1][0];
            const double x2 = loc[2][0];
            const double y2 = loc[2][1];
            const double area3d = 0.5 * l1 * y2;
            const double gux = (static_cast<double>(t1.u) - t0.u) / l1;
            const double guy = ((static_cast<double>(t2.u) - t0.u) - gux * x2) / y2;
            const double gvx = (static_cast<double>(t1.v) - t0.v) / l1;
            const double gvy = ((static_cast<double>(t2.v) - t0.v) - gvx * x2) / y2;
            const double denom = lockV ? (gvx * gvx + gvy * gvy) : (gux * gux + guy * guy);
            if (std::isfinite(denom) && denom > 1e-14 && std::isfinite(area3d) && area3d > 1e-14) {
                dotSum += (gux * gvx + guy * gvy) * area3d;
                denomSum += denom * area3d;
            }
        }
    }
    if (denomSum > 1e-12 && std::isfinite(dotSum)) {
        return clampD(dotSum / denomSum, -2.0, 2.0);
    }
    return 0.0;
}

/// V 向对齐后的 UV/3D 比例估计。
double estimateVAlignedScale(const Mesh& mesh, const std::vector<std::uint32_t>& faces)
{
    return estimateAxisAlignedScale(mesh, faces, true);
}

/// U 向对齐后的 UV/3D 比例估计。
double estimateUAlignedScale(const Mesh& mesh, const std::vector<std::uint32_t>& faces)
{
    return estimateAxisAlignedScale(mesh, faces, false);
}

/// 基于 V 向比例尺估算当前横向 (U) 预缩放比例，加速 U 向松弛收敛。
/// 优先使用面积比（对斜接边与错切不变），退化零面积时回退到边长估算。
double estimateUStretchRatio(const Mesh& mesh, const std::vector<std::uint32_t>& faces, double scale,
                             const ShellArea& area)
{
    if (area.geoArea > 1e-8 && area.uvArea > 1e-10) {
        const double targetArea = area.geoArea * scale * scale;
        return targetArea / std::max(area.uvArea, 1e-10);
    }
    double targetUSum = 0.0;
    double curUSum = 0.0;
    forEachShellEdge(mesh, faces, [&](double du, double dv, double len3d) {
        if (du > 1e-7 && du >= dv * 0.4) {
            const double idealUvLen = len3d * scale;
            const double idealDuSq = idealUvLen * idealUvLen - dv * dv;
            if (idealDuSq > 1e-12) {
                targetUSum += std::sqrt(idealDuSq);
                curUSum += du;
            }
        }
    });
    if (curUSum > 1e-8 && targetUSum > 1e-8) {
        return targetUSum / curUSum;
    }
    return 1.0;
}

/// 基于 U 向比例尺估算当前纵向 (V) 预缩放比例。
double estimateVStretchRatio(const Mesh& mesh, const std::vector<std::uint32_t>& faces, double scale,
                             const ShellArea& area)
{
    if (area.geoArea > 1e-8 && area.uvArea > 1e-10) {
        const double targetArea = area.geoArea * scale * scale;
        return targetArea / std::max(area.uvArea, 1e-10);
    }
    double targetVSum = 0.0;
    double curVSum = 0.0;
    forEachShellEdge(mesh, faces, [&](double du, double dv, double len3d) {
        if (dv > 1e-7 && dv >= du * 0.4) {
            const double idealUvLen = len3d * scale;
            const double idealDvSq = idealUvLen * idealUvLen - du * du;
            if (idealDvSq > 1e-12) {
                targetVSum += std::sqrt(idealDvSq);
                curVSum += dv;
            }
        }
    });
    if (curVSum > 1e-8 && targetVSum > 1e-8) {
        return targetVSum / curVSum;
    }
    return 1.0;
}

bool hasPinnedIn(const std::vector<std::uint32_t>& uvList, const std::vector<std::uint8_t>& pinned)
{
    for (const std::uint32_t uid : uvList) {
        if (uid < pinned.size() && pinned[uid] != 0) {
            return true;
        }
    }
    return false;
}

struct UvRange {
    double lo = 0.0;
    double hi = 0.0;
};

UvRange rangeOfU(const std::vector<std::uint32_t>& uvList, const Mesh& mesh)
{
    UvRange r{std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()};
    for (const std::uint32_t uid : uvList) {
        if (uid < mesh.uvs.size()) {
            r.lo = std::min(r.lo, static_cast<double>(mesh.uvs[uid].u));
            r.hi = std::max(r.hi, static_cast<double>(mesh.uvs[uid].u));
        }
    }
    return r;
}

UvRange rangeOfV(const std::vector<std::uint32_t>& uvList, const Mesh& mesh)
{
    UvRange r{std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()};
    for (const std::uint32_t uid : uvList) {
        if (uid < mesh.uvs.size()) {
            r.lo = std::min(r.lo, static_cast<double>(mesh.uvs[uid].v));
            r.hi = std::max(r.hi, static_cast<double>(mesh.uvs[uid].v));
        }
    }
    return r;
}

// ---------------------------------------------------------------------------
// 松弛器（对齐参考实现的三套 Local-Global ARAP 约束迭代）
// ---------------------------------------------------------------------------

/// 上下边线对齐后的松弛：锁定上下边线的 V（u_only 时全壳锁定 V，仅沿 U 松弛）。
void relaxWithVConstraints(Mesh& mesh, const std::vector<std::uint32_t>& uvList,
                           const std::vector<std::uint32_t>& faces, const std::vector<std::uint8_t>& topMask,
                           const std::vector<std::uint8_t>& botMask, bool lockTop, bool lockBottom,
                           const std::function<double(std::uint32_t, double)>& topVFn,
                           const std::function<double(std::uint32_t, double)>& botVFn, bool uOnly,
                           bool lockUvBothAxes, int iterations, double strength, bool preserveUCenter,
                           bool reprojectCurveV, const std::vector<std::uint8_t>& pinned)
{
    if (mesh.uvs.empty() || uvList.empty() || faces.empty()) {
        return;
    }
    const std::size_t uvCount = mesh.uvs.size();
    const auto isPinned = [&](std::uint32_t uid) { return uid < pinned.size() && pinned[uid] != 0; };
    const auto inTop = [&](std::uint32_t uid) { return lockTop && uid < topMask.size() && topMask[uid] != 0; };
    const auto inBot = [&](std::uint32_t uid) { return lockBottom && uid < botMask.size() && botMask[uid] != 0; };

    double scale = estimateVAlignedScale(mesh, faces);
    if (scale < 1e-8) {
        scale = 0.01;
    }
    const UvRange curU = rangeOfU(uvList, mesh);
    const double origCu = 0.5 * (curU.lo + curU.hi);
    if (!std::isfinite(origCu)) {
        return;
    }

    std::vector<double> frozenU(uvCount, 0.0);
    std::vector<double> frozenV(uvCount, 0.0);
    std::vector<std::uint8_t> frozen(uvCount, 0);
    if (lockUvBothAxes) {
        for (const std::uint32_t uid : uvList) {
            if (inTop(uid) || inBot(uid)) {
                frozenU[uid] = mesh.uvs[uid].u;
                frozenV[uid] = mesh.uvs[uid].v;
                frozen[uid] = 1;
            }
        }
    } else {
        if (uOnly && !hasPinnedIn(uvList, pinned)) {
            const double shearK = estimateGlobalAxisShear(mesh, faces, true);
            if (std::fabs(shearK) > 1e-4) {
                const UvRange curV = rangeOfV(uvList, mesh);
                const double origCv = 0.5 * (curV.lo + curV.hi);
                if (std::isfinite(origCv)) {
                    for (const std::uint32_t uid : uvList) {
                        mesh.uvs[uid].u = static_cast<float>(
                            static_cast<double>(mesh.uvs[uid].u) - shearK * (static_cast<double>(mesh.uvs[uid].v) - origCv));
                    }
                    const UvRange postU = rangeOfU(uvList, mesh);
                    const double duShift = origCu - 0.5 * (postU.lo + postU.hi);
                    if (std::isfinite(duShift) && std::fabs(duShift) > 1e-7) {
                        for (const std::uint32_t uid : uvList) {
                            mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + duShift);
                        }
                    }
                    if (reprojectCurveV) {
                        for (const std::uint32_t uid : uvList) {
                            if (inTop(uid)) {
                                mesh.uvs[uid].v = static_cast<float>(topVFn(uid, mesh.uvs[uid].u));
                            } else if (inBot(uid)) {
                                mesh.uvs[uid].v = static_cast<float>(botVFn(uid, mesh.uvs[uid].u));
                            }
                        }
                    }
                }
            }
        }
        const ShellArea area = computeShellAreas(mesh, faces);
        double ratio = estimateUStretchRatio(mesh, faces, scale, area);
        ratio = clampD(ratio, 0.05, 20.0);
        if (std::fabs(ratio - 1.0) > 0.03) {
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                mesh.uvs[uid].u = static_cast<float>(origCu + (static_cast<double>(mesh.uvs[uid].u) - origCu) * ratio);
            }
            if (reprojectCurveV) {
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    if (inTop(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(topVFn(uid, mesh.uvs[uid].u));
                    } else if (inBot(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(botVFn(uid, mesh.uvs[uid].u));
                    }
                }
            }
        }
    }

    std::vector<ArapTri> tris;
    if (!buildArapTris(mesh, faces, scale, tris)) {
        return;
    }

    const int nIters = std::max(1, iterations);
    const double blend = clampD(strength, 0.1, 1.0);
    std::vector<double> accumU(uvCount, 0.0);
    std::vector<double> accumV(uvCount, 0.0);
    std::vector<double> accumW(uvCount, 0.0);
    std::vector<std::uint32_t> touched;
    touched.reserve(uvList.size());
    for (int it = 0; it < nIters; ++it) {
        touched.clear();
        for (const ArapTri& t : tris) {
            double cosA = 1.0;
            double sinA = 0.0;
            double cxs = 0.0;
            double cys = 0.0;
            double cxd = 0.0;
            double cyd = 0.0;
            fitRigidRotation(t, mesh, cosA, sinA, cxs, cys, cxd, cyd);
            for (int i = 0; i < 3; ++i) {
                const std::uint32_t uid = t.uv[i];
                if (uid >= uvCount) {
                    continue;
                }
                const double rx = t.lx[i] - cxs;
                const double ry = t.ly[i] - cys;
                const double tx = cxd + rx * cosA - ry * sinA;
                const double ty = cyd + rx * sinA + ry * cosA;
                const double tw = t.weight;
                if (accumW[uid] == 0.0) {
                    touched.push_back(uid);
                }
                accumU[uid] += tx * tw;
                accumV[uid] += ty * tw;
                accumW[uid] += tw;
            }
        }
        for (const std::uint32_t uid : touched) {
            const double w = accumW[uid];
            const double au = accumU[uid];
            const double av = accumV[uid];
            accumU[uid] = 0.0;
            accumV[uid] = 0.0;
            accumW[uid] = 0.0;
            if (w <= 0.0 || isPinned(uid)) {
                continue;
            }
            if (lockUvBothAxes && frozen[uid]) {
                mesh.uvs[uid].u = static_cast<float>(frozenU[uid]);
                mesh.uvs[uid].v = static_cast<float>(frozenV[uid]);
                continue;
            }
            const double oldU = mesh.uvs[uid].u;
            const double oldV = mesh.uvs[uid].v;
            const double newU = oldU + (au / w - oldU) * blend;
            if (uOnly) {
                mesh.uvs[uid].u = static_cast<float>(newU);
                if (reprojectCurveV) {
                    if (inTop(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(topVFn(uid, newU));
                    } else if (inBot(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(botVFn(uid, newU));
                    }
                }
            } else {
                const double newV = oldV + (av / w - oldV) * blend;
                if (inTop(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(newU);
                    mesh.uvs[uid].v = static_cast<float>(topVFn(uid, newU));
                } else if (inBot(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(newU);
                    mesh.uvs[uid].v = static_cast<float>(botVFn(uid, newU));
                } else {
                    mesh.uvs[uid].u = static_cast<float>(newU);
                    mesh.uvs[uid].v = static_cast<float>(newV);
                }
            }
        }
        if (preserveUCenter && !lockUvBothAxes && !hasPinnedIn(uvList, pinned)) {
            const UvRange cur = rangeOfU(uvList, mesh);
            const double curCu = 0.5 * (cur.lo + cur.hi);
            const double duShift = origCu - curCu;
            if (std::isfinite(duShift) && std::fabs(duShift) > 1e-7) {
                for (const std::uint32_t uid : uvList) {
                    mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + duShift);
                }
                if (reprojectCurveV) {
                    for (const std::uint32_t uid : uvList) {
                        if (inTop(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(topVFn(uid, mesh.uvs[uid].u));
                        } else if (inBot(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(botVFn(uid, mesh.uvs[uid].u));
                        }
                    }
                }
            }
        }
    }
}

/// 左右边线对齐后的松弛：默认锁定左右 (U)，仅沿 V 松弛（消除纵向拉伸）。
void relaxWithUConstraints(Mesh& mesh, const std::vector<std::uint32_t>& uvList,
                           const std::vector<std::uint32_t>& faces, const std::vector<std::uint8_t>& leftMask,
                           const std::vector<std::uint8_t>& rightMask, bool lockLeft, bool lockRight,
                           const std::function<double(std::uint32_t, double)>& leftUFn,
                           const std::function<double(std::uint32_t, double)>& rightUFn, bool vOnly,
                           int iterations, double strength, bool preserveVCenter, bool reprojectCurveU,
                           const std::vector<std::uint8_t>& pinned)
{
    if (mesh.uvs.empty() || uvList.empty() || faces.empty()) {
        return;
    }
    const std::size_t uvCount = mesh.uvs.size();
    const auto isPinned = [&](std::uint32_t uid) { return uid < pinned.size() && pinned[uid] != 0; };
    const auto inLeft = [&](std::uint32_t uid) { return lockLeft && uid < leftMask.size() && leftMask[uid] != 0; };
    const auto inRight = [&](std::uint32_t uid) { return lockRight && uid < rightMask.size() && rightMask[uid] != 0; };

    double scale = estimateUAlignedScale(mesh, faces);
    if (scale < 1e-8) {
        scale = 0.01;
    }
    const UvRange curV = rangeOfV(uvList, mesh);
    const double origCv = 0.5 * (curV.lo + curV.hi);
    if (!std::isfinite(origCv)) {
        return;
    }

    if (vOnly && !hasPinnedIn(uvList, pinned)) {
        const double shearK = estimateGlobalAxisShear(mesh, faces, false);
        if (std::fabs(shearK) > 1e-4) {
            const UvRange curU = rangeOfU(uvList, mesh);
            const double origCu = 0.5 * (curU.lo + curU.hi);
            if (std::isfinite(origCu)) {
                for (const std::uint32_t uid : uvList) {
                    mesh.uvs[uid].v = static_cast<float>(
                        static_cast<double>(mesh.uvs[uid].v) - shearK * (static_cast<double>(mesh.uvs[uid].u) - origCu));
                }
                const UvRange postV = rangeOfV(uvList, mesh);
                const double dvShift = origCv - 0.5 * (postV.lo + postV.hi);
                if (std::isfinite(dvShift) && std::fabs(dvShift) > 1e-7) {
                    for (const std::uint32_t uid : uvList) {
                        mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dvShift);
                    }
                }
                if (reprojectCurveU) {
                    for (const std::uint32_t uid : uvList) {
                        if (inLeft(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(leftUFn(uid, mesh.uvs[uid].v));
                        } else if (inRight(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(rightUFn(uid, mesh.uvs[uid].v));
                        }
                    }
                }
            }
        }
    }

    const ShellArea area = computeShellAreas(mesh, faces);
    double ratio = estimateVStretchRatio(mesh, faces, scale, area);
    ratio = clampD(ratio, 0.05, 20.0);
    if (std::fabs(ratio - 1.0) > 0.03) {
        for (const std::uint32_t uid : uvList) {
            if (isPinned(uid)) {
                continue;
            }
            mesh.uvs[uid].v = static_cast<float>(origCv + (static_cast<double>(mesh.uvs[uid].v) - origCv) * ratio);
        }
        if (reprojectCurveU) {
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                if (inLeft(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(leftUFn(uid, mesh.uvs[uid].v));
                } else if (inRight(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(rightUFn(uid, mesh.uvs[uid].v));
                }
            }
        }
    }

    std::vector<ArapTri> tris;
    if (!buildArapTris(mesh, faces, scale, tris)) {
        return;
    }

    const int nIters = std::max(1, iterations);
    const double blend = clampD(strength, 0.1, 1.0);
    std::vector<double> accumU(uvCount, 0.0);
    std::vector<double> accumV(uvCount, 0.0);
    std::vector<double> accumW(uvCount, 0.0);
    std::vector<std::uint32_t> touched;
    touched.reserve(uvList.size());
    for (int it = 0; it < nIters; ++it) {
        touched.clear();
        for (const ArapTri& t : tris) {
            double cosA = 1.0;
            double sinA = 0.0;
            double cxs = 0.0;
            double cys = 0.0;
            double cxd = 0.0;
            double cyd = 0.0;
            fitRigidRotation(t, mesh, cosA, sinA, cxs, cys, cxd, cyd);
            for (int i = 0; i < 3; ++i) {
                const std::uint32_t uid = t.uv[i];
                if (uid >= uvCount) {
                    continue;
                }
                const double rx = t.lx[i] - cxs;
                const double ry = t.ly[i] - cys;
                const double tx = cxd + rx * cosA - ry * sinA;
                const double ty = cyd + rx * sinA + ry * cosA;
                const double tw = t.weight;
                if (accumW[uid] == 0.0) {
                    touched.push_back(uid);
                }
                accumU[uid] += tx * tw;
                accumV[uid] += ty * tw;
                accumW[uid] += tw;
            }
        }
        for (const std::uint32_t uid : touched) {
            const double w = accumW[uid];
            const double au = accumU[uid];
            const double av = accumV[uid];
            accumU[uid] = 0.0;
            accumV[uid] = 0.0;
            accumW[uid] = 0.0;
            if (w <= 0.0 || isPinned(uid)) {
                continue;
            }
            const double oldU = mesh.uvs[uid].u;
            const double oldV = mesh.uvs[uid].v;
            const double newV = oldV + (av / w - oldV) * blend;
            if (vOnly) {
                mesh.uvs[uid].v = static_cast<float>(newV);
                if (reprojectCurveU) {
                    if (inLeft(uid)) {
                        mesh.uvs[uid].u = static_cast<float>(leftUFn(uid, newV));
                    } else if (inRight(uid)) {
                        mesh.uvs[uid].u = static_cast<float>(rightUFn(uid, newV));
                    }
                }
            } else {
                const double newU = oldU + (au / w - oldU) * blend;
                if (inLeft(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(leftUFn(uid, newV));
                    mesh.uvs[uid].v = static_cast<float>(newV);
                } else if (inRight(uid)) {
                    mesh.uvs[uid].u = static_cast<float>(rightUFn(uid, newV));
                    mesh.uvs[uid].v = static_cast<float>(newV);
                } else {
                    mesh.uvs[uid].u = static_cast<float>(newU);
                    mesh.uvs[uid].v = static_cast<float>(newV);
                }
            }
        }
        if (preserveVCenter && !hasPinnedIn(uvList, pinned)) {
            const UvRange cur = rangeOfV(uvList, mesh);
            const double curCv = 0.5 * (cur.lo + cur.hi);
            const double dvShift = origCv - curCv;
            if (std::isfinite(dvShift) && std::fabs(dvShift) > 1e-7) {
                for (const std::uint32_t uid : uvList) {
                    mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dvShift);
                }
                if (reprojectCurveU) {
                    for (const std::uint32_t uid : uvList) {
                        if (inLeft(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(leftUFn(uid, mesh.uvs[uid].v));
                        } else if (inRight(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(rightUFn(uid, mesh.uvs[uid].v));
                        }
                    }
                }
            }
        }
    }
}

/// 四边全对齐后的内部松弛：四边全部顶点锁定不动，仅对内部顶点做 3D 比例 ARAP 松弛。
void relaxInteriorLockedFourEdges(Mesh& mesh, const std::vector<std::uint32_t>& uvList,
                                  const std::vector<std::uint32_t>& faces,
                                  const std::vector<std::uint8_t>& lockedMask, int iterations, double strength,
                                  const std::vector<std::uint8_t>& pinned)
{
    if (mesh.uvs.empty() || uvList.empty() || faces.empty()) {
        return;
    }
    const std::size_t uvCount = mesh.uvs.size();
    const ShellArea area = computeShellAreas(mesh, faces);
    double scale = 0.01;
    if (area.geoArea > 1e-8 && area.uvArea > 1e-10) {
        scale = std::sqrt(area.uvArea / area.geoArea);
    }
    if (scale < 1e-8) {
        scale = 0.01;
    }
    std::vector<ArapTri> tris;
    if (!buildArapTris(mesh, faces, scale, tris)) {
        return;
    }
    const auto isFixed = [&](std::uint32_t uid) {
        return (uid < lockedMask.size() && lockedMask[uid] != 0)
               || (uid < pinned.size() && pinned[uid] != 0);
    };
    const int nIters = std::max(1, iterations);
    const double blend = clampD(strength, 0.1, 1.0);
    std::vector<double> accumU(uvCount, 0.0);
    std::vector<double> accumV(uvCount, 0.0);
    std::vector<double> accumW(uvCount, 0.0);
    std::vector<std::uint32_t> touched;
    touched.reserve(uvList.size());
    for (int it = 0; it < nIters; ++it) {
        touched.clear();
        for (const ArapTri& t : tris) {
            double cosA = 1.0;
            double sinA = 0.0;
            double cxs = 0.0;
            double cys = 0.0;
            double cxd = 0.0;
            double cyd = 0.0;
            fitRigidRotation(t, mesh, cosA, sinA, cxs, cys, cxd, cyd);
            for (int i = 0; i < 3; ++i) {
                const std::uint32_t uid = t.uv[i];
                if (uid >= uvCount) {
                    continue;
                }
                const double rx = t.lx[i] - cxs;
                const double ry = t.ly[i] - cys;
                const double tx = cxd + rx * cosA - ry * sinA;
                const double ty = cyd + rx * sinA + ry * cosA;
                const double tw = t.weight;
                if (accumW[uid] == 0.0) {
                    touched.push_back(uid);
                }
                accumU[uid] += tx * tw;
                accumV[uid] += ty * tw;
                accumW[uid] += tw;
            }
        }
        for (const std::uint32_t uid : touched) {
            const double w = accumW[uid];
            const double au = accumU[uid];
            const double av = accumV[uid];
            accumU[uid] = 0.0;
            accumV[uid] = 0.0;
            accumW[uid] = 0.0;
            if (w <= 0.0 || isFixed(uid)) {
                continue;
            }
            const double oldU = mesh.uvs[uid].u;
            const double oldV = mesh.uvs[uid].v;
            mesh.uvs[uid].u = static_cast<float>(oldU + (au / w - oldU) * blend);
            mesh.uvs[uid].v = static_cast<float>(oldV + (av / w - oldV) * blend);
        }
    }
}

std::vector<std::uint32_t> scopeEdgeAlignShells(const Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    std::vector<std::uint32_t> out;
    if (!topo.built()) {
        return out;
    }
    const std::vector<std::uint32_t> uvs = selectedUvVertices(mesh, topo, sel);
    if (uvs.empty()) {
        out.resize(topo.islandCount());
        std::iota(out.begin(), out.end(), 0u);
        return out;
    }
    for (const std::uint32_t uv : uvs) {
        if (uv >= topo.vertexCount()) {
            continue;
        }
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl != kInvalidIndex && isl < topo.islandCount()) {
            out.push_back(isl);
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    if (out.empty()) {
        out.resize(topo.islandCount());
        std::iota(out.begin(), out.end(), 0u);
    }
    return out;
}

} // namespace

// ---------------------------------------------------------------------------
// 壳边界分类
// ---------------------------------------------------------------------------

ShellBoundaryInfo classifyShellBoundaries(const Mesh& mesh, const UvTopology& topo, std::uint32_t shellId)
{
    ShellBoundaryInfo result;
    if (!topo.built() || shellId >= topo.islandCount() || mesh.uvs.empty()) {
        return result;
    }
    std::vector<std::uint32_t> uvList;
    std::vector<std::uint32_t> faces;
    gatherShell(mesh, topo, shellId, uvList, faces);
    if (uvList.empty()) {
        return result;
    }
    const std::size_t uvCount = mesh.uvs.size();

    Rect2 bbox;
    for (const std::uint32_t uid : uvList) {
        if (finite2(mesh.uvs[uid])) {
            bbox.expand(mesh.uvs[uid]);
        }
    }
    if (bbox.empty()) {
        return result;
    }
    const double uMin = bbox.min.u;
    const double uMax = bbox.max.u;
    const double vMin = bbox.min.v;
    const double vMax = bbox.max.v;
    const double vMid = 0.5 * (vMin + vMax);
    const double uMid = 0.5 * (uMin + uMax);
    const double vSpan = std::max(vMax - vMin, 1e-8);
    const double uSpan = std::max(uMax - uMin, 1e-8);

    // 收集壳内边界边（两端点均属于该壳且只被一个面使用）
    std::vector<std::uint32_t> borderEdgeIdx;
    const std::size_t ne = topo.edgeCount();
    for (std::size_t e = 0; e < ne; ++e) {
        const UvEdge& ed = topo.edge(static_cast<std::uint32_t>(e));
        if (!ed.boundary()) {
            continue;
        }
        if (ed.a >= uvCount || ed.b >= uvCount) {
            continue;
        }
        if (topo.vertexIsland(ed.a) != shellId || topo.vertexIsland(ed.b) != shellId) {
            continue;
        }
        borderEdgeIdx.push_back(static_cast<std::uint32_t>(e));
    }

    if (borderEdgeIdx.empty()) {
        // 闭合壳无边界边：按包围盒极值退化识别（容差 2%）
        const double epsV = vSpan * 0.02;
        const double epsU = uSpan * 0.02;
        for (const std::uint32_t uid : uvList) {
            const Vec2& t = mesh.uvs[uid];
            if (!finite2(t)) {
                continue;
            }
            bool any = false;
            if (t.v >= vMax - epsV) {
                result.topVerts.push_back(uid);
                any = true;
            }
            if (t.v <= vMin + epsV) {
                result.bottomVerts.push_back(uid);
                any = true;
            }
            if (t.u <= uMin + epsU) {
                result.leftVerts.push_back(uid);
                any = true;
            }
            if (t.u >= uMax - epsU) {
                result.rightVerts.push_back(uid);
                any = true;
            }
            if (any) {
                result.borderVerts.push_back(uid);
            }
        }
        result.bbox = bbox;
        return result;
    }

    // 边界环分解：含内孔的 UV 壳同时存在外轮廓环与孔边界环。只有面积最大的外轮廓环参与
    // 上下左右四向分类；孔边界顶点按内部顶点处理（Bounds 时随包围盒缩放、CurveMatch 时按
    // 内部比例插值、松弛时自由移动），避免孔边被当成外沿拉平 / 钉住而导致孔洞变形。
    std::vector<std::uint8_t> outerEdge(borderEdgeIdx.size(), 0);
    {
        const std::size_t be = borderEdgeIdx.size();
        std::vector<std::uint32_t> edgeStart(uvCount + 1, 0);
        for (const std::uint32_t eIdx : borderEdgeIdx) {
            const UvEdge& ed = topo.edge(eIdx);
            if (ed.a < uvCount) {
                ++edgeStart[ed.a + 1];
            }
            if (ed.b < uvCount) {
                ++edgeStart[ed.b + 1];
            }
        }
        for (std::uint32_t v = 0; v < uvCount; ++v) {
            edgeStart[v + 1] += edgeStart[v];
        }
        std::vector<std::uint32_t> edgeAdj(edgeStart[uvCount]);
        std::vector<std::uint32_t> cursor(edgeStart.begin(), edgeStart.end() - 1);
        for (std::size_t k = 0; k < be; ++k) {
            const UvEdge& ed = topo.edge(borderEdgeIdx[k]);
            if (ed.a < uvCount) {
                edgeAdj[cursor[ed.a]++] = static_cast<std::uint32_t>(k);
            }
            if (ed.b < uvCount) {
                edgeAdj[cursor[ed.b]++] = static_cast<std::uint32_t>(k);
            }
        }
        const auto cross2 = [&](std::uint32_t a, std::uint32_t b) -> double {
            if (a >= uvCount || b >= uvCount) {
                return 0.0;
            }
            const Vec2& pa = mesh.uvs[a];
            const Vec2& pb = mesh.uvs[b];
            if (!finite2(pa) || !finite2(pb)) {
                return 0.0;
            }
            return static_cast<double>(pa.u) * pb.v - static_cast<double>(pb.u) * pa.v;
        };
        std::vector<std::uint8_t> used(be, 0);
        double bestArea = -1.0;
        std::size_t bestCount = 0;
        std::vector<std::uint32_t> bestEdges;
        for (std::size_t s = 0; s < be; ++s) {
            if (used[s]) {
                continue;
            }
            std::vector<std::uint32_t> loopEdges;
            const UvEdge& se = topo.edge(borderEdgeIdx[s]);
            const std::uint32_t startV = se.a;
            std::uint32_t curV = se.b;
            used[s] = 1;
            loopEdges.push_back(static_cast<std::uint32_t>(s));
            double area2 = cross2(se.a, se.b);
            for (std::size_t guard = 0; guard < be && curV != startV; ++guard) {
                std::uint32_t next = kInvalidIndex;
                if (curV < uvCount) {
                    for (std::uint32_t p = edgeStart[curV]; p < edgeStart[curV + 1]; ++p) {
                        const std::uint32_t cand = edgeAdj[p];
                        if (!used[cand]) {
                            next = cand;
                            break;
                        }
                    }
                }
                if (next == kInvalidIndex) {
                    break;
                }
                used[next] = 1;
                loopEdges.push_back(next);
                const UvEdge& nextEdge = topo.edge(borderEdgeIdx[next]);
                const std::uint32_t nxtV = (nextEdge.a == curV) ? nextEdge.b : nextEdge.a;
                area2 += cross2(curV, nxtV);
                curV = nxtV;
            }
            const double absArea = std::fabs(0.5 * area2);
            if (absArea > bestArea + 1e-12
                || (std::fabs(absArea - bestArea) <= 1e-12 && loopEdges.size() > bestCount)) {
                bestArea = absArea;
                bestCount = loopEdges.size();
                bestEdges = loopEdges;
            }
        }
        for (const std::uint32_t k : bestEdges) {
            if (k < outerEdge.size()) {
                outerEdge[k] = 1;
            }
        }
    }

    std::vector<std::uint8_t> topM(uvCount, 0);
    std::vector<std::uint8_t> botM(uvCount, 0);
    std::vector<std::uint8_t> leftM(uvCount, 0);
    std::vector<std::uint8_t> rightM(uvCount, 0);
    std::vector<std::uint8_t> holeM(uvCount, 0);
    std::vector<std::uint8_t> allBorderM(uvCount, 0);
    const auto mark = [](std::vector<std::uint8_t>& m, std::uint32_t uid) {
        if (uid < m.size()) {
            m[uid] = 1;
        }
    };

    for (std::size_t bi = 0; bi < borderEdgeIdx.size(); ++bi) {
        if (!outerEdge[bi]) {
            // 内孔边界：不参与四向分类，仅记录孔边界顶点（四边松弛时锁定孔轮廓）。
            const UvEdge& hd = topo.edge(borderEdgeIdx[bi]);
            mark(holeM, hd.a);
            mark(holeM, hd.b);
            continue;
        }
        const std::uint32_t eIdx = borderEdgeIdx[bi];
        const UvEdge& ed = topo.edge(eIdx);
        const std::uint32_t u0 = ed.a;
        const std::uint32_t u1 = ed.b;
        mark(allBorderM, u0);
        mark(allBorderM, u1);
        const Vec2& p0 = mesh.uvs[u0];
        const Vec2& p1 = mesh.uvs[u1];
        if (!finite2(p0) || !finite2(p1)) {
            continue;
        }
        double dx = static_cast<double>(p1.u) - p0.u;
        double dy = static_cast<double>(p1.v) - p0.v;
        const double elen = std::sqrt(dx * dx + dy * dy);
        if (elen < 1e-10) {
            continue;
        }
        double nx = -dy / elen;
        double ny = dx / elen;
        // 外法线：若指向相邻面重心则取反
        if (!ed.faces.empty()) {
            double cx = 0.0;
            double cy = 0.0;
            if (faceUvCentroid(mesh, ed.faces[0], cx, cy)) {
                const double mx = 0.5 * (static_cast<double>(p0.u) + p1.u);
                const double my = 0.5 * (static_cast<double>(p0.v) + p1.v);
                if ((cx - mx) * nx + (cy - my) * ny > 0.0) {
                    nx = -nx;
                    ny = -ny;
                }
            }
        }
        const bool horizontalSeg = p0.u <= p1.u;
        const bool verticalSeg = p0.v <= p1.v;
        if (std::fabs(ny) >= std::fabs(nx)) {
            const AlignSegment seg = horizontalSeg ? AlignSegment{p0, p1} : AlignSegment{p1, p0};
            if (ny >= 0.0) {
                result.topEdges.push_back(seg);
                mark(topM, u0);
                mark(topM, u1);
            } else {
                result.bottomEdges.push_back(seg);
                mark(botM, u0);
                mark(botM, u1);
            }
        } else {
            const AlignSegment seg = verticalSeg ? AlignSegment{p0, p1} : AlignSegment{p1, p0};
            if (nx <= 0.0) {
                result.leftEdges.push_back(seg);
                mark(leftM, u0);
                mark(leftM, u1);
            } else {
                result.rightEdges.push_back(seg);
                mark(rightM, u0);
                mark(rightM, u1);
            }
        }
    }

    const auto anyMarked = [](const std::vector<std::uint8_t>& m) {
        return std::any_of(m.begin(), m.end(), [](std::uint8_t v) { return v != 0; });
    };

    // 容错回退：按包围盒极值补充缺失的分组
    if (!anyMarked(topM)) {
        const double epsV = vSpan * 0.05;
        for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
            if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].v >= vMax - epsV) {
                mark(topM, uid);
            }
        }
        if (!anyMarked(topM)) {
            std::uint32_t best = kInvalidIndex;
            double bestV = -std::numeric_limits<double>::max();
            for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
                if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].v > bestV) {
                    bestV = mesh.uvs[uid].v;
                    best = uid;
                }
            }
            if (best != kInvalidIndex) {
                mark(topM, best);
            }
        }
    }
    if (!anyMarked(botM)) {
        const double epsV = vSpan * 0.05;
        for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
            if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].v <= vMin + epsV) {
                mark(botM, uid);
            }
        }
        if (!anyMarked(botM)) {
            std::uint32_t best = kInvalidIndex;
            double bestV = std::numeric_limits<double>::max();
            for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
                if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].v < bestV) {
                    bestV = mesh.uvs[uid].v;
                    best = uid;
                }
            }
            if (best != kInvalidIndex) {
                mark(botM, best);
            }
        }
    }
    if (!anyMarked(leftM)) {
        for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
            if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].u <= uMid) {
                mark(leftM, uid);
            }
        }
    }
    if (!anyMarked(rightM)) {
        for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
            if (allBorderM[uid] && finite2(mesh.uvs[uid]) && mesh.uvs[uid].u >= uMid) {
                mark(rightM, uid);
            }
        }
    }

    // 同时落在 top 与 bottom（极窄退化壳）：按 V 中线消歧
    for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
        if (topM[uid] && botM[uid]) {
            if (mesh.uvs[uid].v >= vMid) {
                botM[uid] = 0;
            } else {
                topM[uid] = 0;
            }
        }
    }

    for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
        if (topM[uid]) {
            result.topVerts.push_back(uid);
        }
        if (botM[uid]) {
            result.bottomVerts.push_back(uid);
        }
        if (leftM[uid]) {
            result.leftVerts.push_back(uid);
        }
        if (rightM[uid]) {
            result.rightVerts.push_back(uid);
        }
        if (topM[uid] || botM[uid] || leftM[uid] || rightM[uid]) {
            result.borderVerts.push_back(uid);
        }
        if (holeM[uid]) {
            result.holeVerts.push_back(uid);
        }
    }
    result.bbox = bbox;
    return result;
}

// ---------------------------------------------------------------------------
// 目标轮廓提取
// ---------------------------------------------------------------------------

TargetUvProfile extractTargetUvProfile(const Mesh& mesh, const UvTopology& topo,
                                       const std::vector<std::uint32_t>& shellIds)
{
    TargetUvProfile out;
    if (!topo.built() || mesh.uvs.empty() || mesh.faces.empty() || topo.islandCount() == 0) {
        return out;
    }
    std::vector<std::uint32_t> sids = shellIds;
    if (sids.empty()) {
        sids.resize(topo.islandCount());
        std::iota(sids.begin(), sids.end(), 0u);
    }

    const std::size_t uvCount = mesh.uvs.size();
    std::vector<std::uint8_t> topSet(uvCount, 0);
    std::vector<std::uint8_t> botSet(uvCount, 0);
    std::vector<std::uint8_t> leftSet(uvCount, 0);
    std::vector<std::uint8_t> rightSet(uvCount, 0);
    Rect2 bbox;
    bool anyShell = false;

    for (const std::uint32_t sid : sids) {
        if (sid >= topo.islandCount()) {
            continue;
        }
        const ShellBoundaryInfo info = classifyShellBoundaries(mesh, topo, sid);
        if (info.bbox.empty()) {
            continue;
        }
        anyShell = true;
        bbox.expand(info.bbox);
        out.topSegments.insert(out.topSegments.end(), info.topEdges.begin(), info.topEdges.end());
        out.bottomSegments.insert(out.bottomSegments.end(), info.bottomEdges.begin(), info.bottomEdges.end());
        out.leftSegments.insert(out.leftSegments.end(), info.leftEdges.begin(), info.leftEdges.end());
        out.rightSegments.insert(out.rightSegments.end(), info.rightEdges.begin(), info.rightEdges.end());
        for (const std::uint32_t uid : info.topVerts) {
            if (uid < uvCount) {
                topSet[uid] = 1;
            }
        }
        for (const std::uint32_t uid : info.bottomVerts) {
            if (uid < uvCount) {
                botSet[uid] = 1;
            }
        }
        for (const std::uint32_t uid : info.leftVerts) {
            if (uid < uvCount) {
                leftSet[uid] = 1;
            }
        }
        for (const std::uint32_t uid : info.rightVerts) {
            if (uid < uvCount) {
                rightSet[uid] = 1;
            }
        }
    }
    if (!anyShell || bbox.empty()) {
        return TargetUvProfile{};
    }
    out.bbox = bbox;
    sortSegments(out.topSegments, true);
    sortSegments(out.bottomSegments, true);
    sortSegments(out.leftSegments, false);
    sortSegments(out.rightSegments, false);

    const float uMin = bbox.min.u;
    const float uMax = bbox.max.u;
    const float vMin = bbox.min.v;
    const float vMax = bbox.max.v;
    // 折线段为空时用包围盒边线兜底
    if (out.topSegments.empty()) {
        out.topSegments.push_back(AlignSegment{Vec2{uMin, vMax}, Vec2{uMax, vMax}});
    }
    if (out.bottomSegments.empty()) {
        out.bottomSegments.push_back(AlignSegment{Vec2{uMin, vMin}, Vec2{uMax, vMin}});
    }
    if (out.leftSegments.empty()) {
        out.leftSegments.push_back(AlignSegment{Vec2{uMin, vMin}, Vec2{uMin, vMax}});
    }
    if (out.rightSegments.empty()) {
        out.rightSegments.push_back(AlignSegment{Vec2{uMax, vMin}, Vec2{uMax, vMax}});
    }

    const auto rangeHU = [](const std::vector<AlignSegment>& segs) {
        double lo = std::numeric_limits<double>::max();
        double hi = -std::numeric_limits<double>::max();
        for (const AlignSegment& s : segs) {
            lo = std::min({lo, static_cast<double>(s.a.u), static_cast<double>(s.b.u)});
            hi = std::max({hi, static_cast<double>(s.a.u), static_cast<double>(s.b.u)});
        }
        return Vec2{static_cast<float>(lo), static_cast<float>(hi)};
    };
    const auto rangeHV = [](const std::vector<AlignSegment>& segs) {
        double lo = std::numeric_limits<double>::max();
        double hi = -std::numeric_limits<double>::max();
        for (const AlignSegment& s : segs) {
            lo = std::min({lo, static_cast<double>(s.a.v), static_cast<double>(s.b.v)});
            hi = std::max({hi, static_cast<double>(s.a.v), static_cast<double>(s.b.v)});
        }
        return Vec2{static_cast<float>(lo), static_cast<float>(hi)};
    };
    out.topURange = rangeHU(out.topSegments);
    out.bottomURange = rangeHU(out.bottomSegments);
    out.leftVRange = rangeHV(out.leftSegments);
    out.rightVRange = rangeHV(out.rightSegments);

    // UV 顶点 → 3D 顶点映射
    std::vector<std::uint32_t> uvToVertex(uvCount, kInvalidIndex);
    for (const Face& face : mesh.faces) {
        if (!faceRangeOk(mesh, face)) {
            continue;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& c = mesh.corners[face.firstCorner + k];
            if (c.uv < uvCount && c.vertex < mesh.positions.size() && uvToVertex[c.uv] == kInvalidIndex) {
                uvToVertex[c.uv] = c.vertex;
            }
        }
    }
    const auto collect3d = [&](const std::vector<std::uint8_t>& set, std::vector<UvPoint3D>& pts) {
        for (std::uint32_t uid = 0; uid < uvCount; ++uid) {
            if (!set[uid]) {
                continue;
            }
            const std::uint32_t gv = uvToVertex[uid];
            if (gv == kInvalidIndex || gv >= mesh.positions.size()) {
                continue;
            }
            if (!finite3(mesh.positions[gv]) || !finite2(mesh.uvs[uid])) {
                continue;
            }
            pts.push_back(UvPoint3D{mesh.positions[gv], mesh.uvs[uid]});
        }
    };
    collect3d(topSet, out.topPoints3d);
    collect3d(botSet, out.bottomPoints3d);
    collect3d(leftSet, out.leftPoints3d);
    collect3d(rightSet, out.rightPoints3d);
    return out;
}

// ---------------------------------------------------------------------------
// 折线采样
// ---------------------------------------------------------------------------

float sampleCurveVAtU(const std::vector<AlignSegment>& segments, float u, bool preferMax)
{
    if (segments.empty()) {
        return 0.0f;
    }
    const double q = u;
    bool any = false;
    double best = 0.0;
    for (const AlignSegment& seg : segments) {
        if (!finite2(seg.a) || !finite2(seg.b)) {
            continue;
        }
        const double u0 = seg.a.u;
        const double u1 = seg.b.u;
        const double v0 = seg.a.v;
        const double v1 = seg.b.v;
        if (u0 - 1e-8 <= q && q <= u1 + 1e-8) {
            const double du = u1 - u0;
            double cand = 0.0;
            if (std::fabs(du) < 1e-10) {
                cand = preferMax ? std::max(v0, v1) : std::min(v0, v1);
            } else {
                const double t = clampD((q - u0) / du, 0.0, 1.0);
                cand = v0 + t * (v1 - v0);
            }
            if (!any || (preferMax ? (cand > best) : (cand < best))) {
                best = cand;
                any = true;
            }
        }
    }
    if (any) {
        return static_cast<float>(best);
    }
    // 未落入任何线段区间：取水平距离最近端点的 V
    double bestDist = std::numeric_limits<double>::max();
    double bestV = 0.0;
    bool found = false;
    for (const AlignSegment& seg : segments) {
        if (!finite2(seg.a) || !finite2(seg.b)) {
            continue;
        }
        const double d0 = std::fabs(q - seg.a.u);
        if (!found || d0 < bestDist) {
            bestDist = d0;
            bestV = seg.a.v;
            found = true;
        }
        const double d1 = std::fabs(q - seg.b.u);
        if (!found || d1 < bestDist) {
            bestDist = d1;
            bestV = seg.b.v;
            found = true;
        }
    }
    return found ? static_cast<float>(bestV) : 0.0f;
}

float sampleCurveUAtV(const std::vector<AlignSegment>& segments, float v, bool preferMin)
{
    if (segments.empty()) {
        return 0.0f;
    }
    const double q = v;
    bool any = false;
    double best = 0.0;
    for (const AlignSegment& seg : segments) {
        if (!finite2(seg.a) || !finite2(seg.b)) {
            continue;
        }
        const double u0 = seg.a.u;
        const double u1 = seg.b.u;
        const double v0 = seg.a.v;
        const double v1 = seg.b.v;
        if (v0 - 1e-8 <= q && q <= v1 + 1e-8) {
            const double dv = v1 - v0;
            double cand = 0.0;
            if (std::fabs(dv) < 1e-10) {
                cand = preferMin ? std::min(u0, u1) : std::max(u0, u1);
            } else {
                const double t = clampD((q - v0) / dv, 0.0, 1.0);
                cand = u0 + t * (u1 - u0);
            }
            if (!any || (preferMin ? (cand < best) : (cand > best))) {
                best = cand;
                any = true;
            }
        }
    }
    if (any) {
        return static_cast<float>(best);
    }
    // 未落入任何线段区间：取竖直距离最近端点的 U
    double bestDist = std::numeric_limits<double>::max();
    double bestU = 0.0;
    bool found = false;
    for (const AlignSegment& seg : segments) {
        if (!finite2(seg.a) || !finite2(seg.b)) {
            continue;
        }
        const double d0 = std::fabs(q - seg.a.v);
        if (!found || d0 < bestDist) {
            bestDist = d0;
            bestU = seg.a.u;
            found = true;
        }
        const double d1 = std::fabs(q - seg.b.v);
        if (!found || d1 < bestDist) {
            bestDist = d1;
            bestU = seg.b.u;
            found = true;
        }
    }
    return found ? static_cast<float>(bestU) : 0.0f;
}

// ---------------------------------------------------------------------------
// 主入口：对齐 + 松弛
// ---------------------------------------------------------------------------

ToolResult alignUvEdgesToTarget(Mesh& mesh, const UvTopology& topo, const TargetUvProfile& target,
                                const Selection& sel, const EdgeAlignOptions& options,
                                const std::vector<std::uint8_t>* pinned,
                                std::vector<std::uint32_t>* newlyPinned)
{
    ToolResult res;
    if (newlyPinned) {
        newlyPinned->clear();
    }
    if (!topo.built() || mesh.uvs.empty() || mesh.faces.empty()) {
        res.error = "edge align: empty mesh or topology not built";
        return res;
    }
    if (target.empty() || !finite2(target.bbox.min) || !finite2(target.bbox.max)) {
        res.error = "edge align: target profile is empty";
        return res;
    }
    const std::vector<std::uint32_t> shells = scopeEdgeAlignShells(mesh, topo, sel);
    if (shells.empty()) {
        res.error = "edge align: no UV shell in scope";
        return res;
    }

    const std::size_t uvCount = mesh.uvs.size();
    const std::vector<std::uint8_t> noPins;
    const std::vector<std::uint8_t>& pinRef = pinned ? *pinned : noPins;
    const auto isPinned = [&](std::uint32_t uid) { return uid < pinRef.size() && pinRef[uid] != 0; };

    // UV 顶点 → 3D 顶点映射（3D 最近点匹配用）
    std::vector<std::uint32_t> uvToVertex(uvCount, kInvalidIndex);
    for (const Face& face : mesh.faces) {
        if (!faceRangeOk(mesh, face)) {
            continue;
        }
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& c = mesh.corners[face.firstCorner + k];
            if (c.uv < uvCount && c.vertex < mesh.positions.size() && uvToVertex[c.uv] == kInvalidIndex) {
                uvToVertex[c.uv] = c.vertex;
            }
        }
    }

    const double tgtUMin = target.bbox.min.u;
    const double tgtUMax = target.bbox.max.u;
    const double tgtVMin = target.bbox.min.v;
    const double tgtVMax = target.bbox.max.v;
    const EdgeAlignMode mode = options.mode;
    const bool isAllFour = (mode == EdgeAlignMode::AllFour);
    const bool isLrMode = (mode == EdgeAlignMode::LeftAndRight || mode == EdgeAlignMode::LeftToLeft
                           || mode == EdgeAlignMode::RightToRight || mode == EdgeAlignMode::LeftToRight
                           || mode == EdgeAlignMode::RightToLeft);
    const bool lockTop = (mode == EdgeAlignMode::TopAndBottom || mode == EdgeAlignMode::TopToTop
                          || mode == EdgeAlignMode::TopToBottom || mode == EdgeAlignMode::AllFour);
    const bool lockBottom = (mode == EdgeAlignMode::TopAndBottom || mode == EdgeAlignMode::BottomToBottom
                             || mode == EdgeAlignMode::BottomToTop || mode == EdgeAlignMode::AllFour);
    const bool lockLeft = (mode == EdgeAlignMode::AllFour || mode == EdgeAlignMode::LeftAndRight
                           || mode == EdgeAlignMode::LeftToLeft || mode == EdgeAlignMode::LeftToRight);
    const bool lockRight = (mode == EdgeAlignMode::AllFour || mode == EdgeAlignMode::LeftAndRight
                            || mode == EdgeAlignMode::RightToRight || mode == EdgeAlignMode::RightToLeft);

    const std::vector<Vec2> before = mesh.uvs;
    std::vector<std::uint8_t> pinAccum(uvCount, 0);
    int processed = 0;

    std::vector<std::uint32_t> uvList;
    std::vector<std::uint32_t> faces;
    for (const std::uint32_t sid : shells) {
        if (sid >= topo.islandCount()) {
            continue;
        }
        gatherShell(mesh, topo, sid, uvList, faces);
        if (uvList.empty() || faces.empty()) {
            continue;
        }
        const ShellBoundaryInfo info = classifyShellBoundaries(mesh, topo, sid);
        if (info.empty()) {
            continue;
        }
        ++processed;

        const double srcUMin = info.bbox.min.u;
        const double srcUMax = info.bbox.max.u;
        const double srcVMin = info.bbox.min.v;
        const double srcVMax = info.bbox.max.v;
        const double srcUSpan = std::max(srcUMax - srcUMin, 1e-8);
        const double srcVSpan = std::max(srcVMax - srcVMin, 1e-8);
        const std::vector<std::uint8_t> topMask = maskOf(uvCount, info.topVerts);
        const std::vector<std::uint8_t> botMask = maskOf(uvCount, info.bottomVerts);
        const std::vector<std::uint8_t> leftMask = maskOf(uvCount, info.leftVerts);
        const std::vector<std::uint8_t> rightMask = maskOf(uvCount, info.rightVerts);

        // 对齐前的归一化坐标（曲线模式按比例映射用；松弛期间保持不变）
        std::vector<double> origUNorm(uvCount, 0.5);
        std::vector<double> origVNorm(uvCount, 0.5);
        for (const std::uint32_t uid : uvList) {
            origUNorm[uid] = clampD((static_cast<double>(mesh.uvs[uid].u) - srcUMin) / srcUSpan, 0.0, 1.0);
            origVNorm[uid] = clampD((static_cast<double>(mesh.uvs[uid].v) - srcVMin) / srcVSpan, 0.0, 1.0);
        }

        // 3D 最近点匹配：在目标边界点集中找与源 3D 顶点最近者，返回其 UV
        const auto nearestUv = [&](std::uint32_t uid, const std::vector<UvPoint3D>& pts, Vec2& out) -> bool {
            if (pts.empty()) {
                return false;
            }
            const std::uint32_t gv = uid < uvToVertex.size() ? uvToVertex[uid] : kInvalidIndex;
            if (gv == kInvalidIndex || gv >= mesh.positions.size()) {
                return false;
            }
            const Vec3& g = mesh.positions[gv];
            if (!finite3(g)) {
                return false;
            }
            double best = 1e30;
            bool found = false;
            for (const UvPoint3D& p : pts) {
                const double dx = static_cast<double>(g.x) - p.pos.x;
                const double dy = static_cast<double>(g.y) - p.pos.y;
                const double dz = static_cast<double>(g.z) - p.pos.z;
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best) {
                    best = d2;
                    out = p.uv;
                    found = true;
                }
            }
            return found;
        };
        const auto evalLr = [&](std::uint32_t uid, double vVal, const std::vector<AlignSegment>& segs,
                                const Vec2& range, const std::vector<UvPoint3D>& pts, bool preferMin) -> double {
            if (options.curveMatchBy == CurveMatchBy::Nearest3D && !pts.empty()) {
                Vec2 nuv;
                if (nearestUv(uid, pts, nuv)) {
                    return nuv.u;
                }
            }
            const double vq = (options.curveMatchBy == CurveMatchBy::Absolute)
                                  ? vVal
                                  : (static_cast<double>(range.u)
                                     + origVNorm[uid] * (static_cast<double>(range.v) - static_cast<double>(range.u)));
            return sampleCurveUAtV(segs, static_cast<float>(vq), preferMin);
        };
        const auto evalTb = [&](std::uint32_t uid, double uVal, const std::vector<AlignSegment>& segs,
                                const Vec2& range, const std::vector<UvPoint3D>& pts, bool preferMax) -> double {
            if (options.curveMatchBy == CurveMatchBy::Nearest3D && !pts.empty()) {
                Vec2 nuv;
                if (nearestUv(uid, pts, nuv)) {
                    return nuv.v;
                }
            }
            const double uq = (options.curveMatchBy == CurveMatchBy::Absolute)
                                  ? uVal
                                  : (static_cast<double>(range.u)
                                     + origUNorm[uid] * (static_cast<double>(range.v) - static_cast<double>(range.u)));
            return sampleCurveVAtU(segs, static_cast<float>(uq), preferMax);
        };

        // ---- 分支 A：四边全对齐 / 左右边线对齐系列 ----
        if (isAllFour || isLrMode) {
            if (isAllFour) {
                if (options.method == EdgeAlignMethod::Bounds) {
                    const double scaleU = (tgtUMax - tgtUMin) / srcUSpan;
                    const double scaleV = (tgtVMax - tgtVMin) / srcVSpan;
                    for (const std::uint32_t uid : uvList) {
                        if (isPinned(uid)) {
                            continue;
                        }
                        const double u0 = mesh.uvs[uid].u;
                        const double v0 = mesh.uvs[uid].v;
                        mesh.uvs[uid].u = static_cast<float>(tgtUMin + (u0 - srcUMin) * scaleU);
                        mesh.uvs[uid].v = static_cast<float>(tgtVMin + (v0 - srcVMin) * scaleV);
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.topVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].v = static_cast<float>(tgtVMax);
                            }
                        }
                        for (const std::uint32_t uid : info.bottomVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].v = static_cast<float>(tgtVMin);
                            }
                        }
                        for (const std::uint32_t uid : info.leftVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMin);
                            }
                        }
                        for (const std::uint32_t uid : info.rightVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMax);
                            }
                        }
                    }
                } else {
                    // 曲线模式：四条边界逐点贴合 + 内部双线性平滑过渡
                    for (const std::uint32_t uid : uvList) {
                        if (isPinned(uid)) {
                            continue;
                        }
                        const double u0 = mesh.uvs[uid].u;
                        const double v0 = mesh.uvs[uid].v;
                        const double ul = evalLr(uid, v0, target.leftSegments, target.leftVRange,
                                                 target.leftPoints3d, true);
                        const double ur = evalLr(uid, v0, target.rightSegments, target.rightVRange,
                                                 target.rightPoints3d, false);
                        const double vt = evalTb(uid, u0, target.topSegments, target.topURange,
                                                 target.topPoints3d, true);
                        const double vb = evalTb(uid, u0, target.bottomSegments, target.bottomURange,
                                                 target.bottomPoints3d, false);
                        const double tu = origUNorm[uid];
                        const double tv = origVNorm[uid];
                        const double newU = leftMask[uid] ? ul : (rightMask[uid] ? ur : ul + tu * (ur - ul));
                        const double newV = topMask[uid] ? vt : (botMask[uid] ? vb : vb + tv * (vt - vb));
                        mesh.uvs[uid].u = static_cast<float>(newU);
                        mesh.uvs[uid].v = static_cast<float>(newV);
                    }
                }
                if (options.relaxSides) {
                    std::vector<std::uint8_t> borderMask(uvCount, 0);
                    for (const std::uint32_t uid : uvList) {
                        if (topMask[uid] || botMask[uid] || leftMask[uid] || rightMask[uid]) {
                            borderMask[uid] = 1;
                        }
                    }
                    // 内孔边界属于壳边界：不参与拉平，但四边锁定松弛时必须与外围一样固定，
                    // 否则 ARAP 会把孔轮廓一起揉动导致孔洞变形。
                    for (const std::uint32_t uid : info.holeVerts) {
                        if (uid < uvCount) {
                            borderMask[uid] = 1;
                        }
                    }
                    relaxInteriorLockedFourEdges(mesh, uvList, faces, borderMask, options.relaxIterations,
                                                 options.relaxStrength, pinRef);
                }
                if (options.keepPins) {
                    for (const std::uint32_t uid : uvList) {
                        if (topMask[uid] || botMask[uid] || leftMask[uid] || rightMask[uid]) {
                            pinAccum[uid] = 1;
                        }
                    }
                }
                continue;
            }

            // ---- 左右边线对齐系列 ----
            std::function<double(std::uint32_t, double)> leftUFn;
            std::function<double(std::uint32_t, double)> rightUFn;
            if (options.method == EdgeAlignMethod::Bounds) {
                if (mode == EdgeAlignMode::LeftAndRight) {
                    const double scaleU = (tgtUMax - tgtUMin) / srcUSpan;
                    for (const std::uint32_t uid : uvList) {
                        if (isPinned(uid)) {
                            continue;
                        }
                        mesh.uvs[uid].u = static_cast<float>(tgtUMin + (mesh.uvs[uid].u - srcUMin) * scaleU);
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.leftVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMin);
                            }
                        }
                        for (const std::uint32_t uid : info.rightVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMax);
                            }
                        }
                    }
                } else if (mode == EdgeAlignMode::LeftToLeft) {
                    const double du = tgtUMin - srcUMin;
                    for (const std::uint32_t uid : uvList) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + du);
                        }
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.leftVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMin);
                            }
                        }
                    }
                } else if (mode == EdgeAlignMode::RightToRight) {
                    const double du = tgtUMax - srcUMax;
                    for (const std::uint32_t uid : uvList) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + du);
                        }
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.rightVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMax);
                            }
                        }
                    }
                } else if (mode == EdgeAlignMode::LeftToRight) {
                    const double du = tgtUMax - srcUMin;
                    for (const std::uint32_t uid : uvList) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + du);
                        }
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.leftVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMax);
                            }
                        }
                    }
                } else { // RightToLeft
                    const double du = tgtUMin - srcUMax;
                    for (const std::uint32_t uid : uvList) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].u = static_cast<float>(mesh.uvs[uid].u + du);
                        }
                    }
                    if (options.flattenAlignedEdges) {
                        for (const std::uint32_t uid : info.rightVerts) {
                            if (!isPinned(uid)) {
                                mesh.uvs[uid].u = static_cast<float>(tgtUMin);
                            }
                        }
                    }
                }
                leftUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMin;
                };
                rightUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMax;
                };
            } else if (mode == EdgeAlignMode::LeftAndRight) {
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double u0 = mesh.uvs[uid].u;
                    const double v0 = mesh.uvs[uid].v;
                    const double ul = evalLr(uid, v0, target.leftSegments, target.leftVRange,
                                             target.leftPoints3d, true);
                    const double ur = evalLr(uid, v0, target.rightSegments, target.rightVRange,
                                             target.rightPoints3d, false);
                    if (leftMask[uid]) {
                        mesh.uvs[uid].u = static_cast<float>(ul);
                    } else if (rightMask[uid]) {
                        mesh.uvs[uid].u = static_cast<float>(ur);
                    } else {
                        mesh.uvs[uid].u = static_cast<float>(ul + origUNorm[uid] * (ur - ul));
                    }
                }
                leftUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.leftSegments, target.leftVRange, target.leftPoints3d, true);
                };
                rightUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.rightSegments, target.rightVRange, target.rightPoints3d, false);
                };
            } else if (mode == EdgeAlignMode::LeftToLeft) {
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double u0 = mesh.uvs[uid].u;
                    const double v0 = mesh.uvs[uid].v;
                    const double ul = evalLr(uid, v0, target.leftSegments, target.leftVRange,
                                             target.leftPoints3d, true);
                    mesh.uvs[uid].u = static_cast<float>(ul + (u0 - srcUMin));
                }
                leftUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.leftSegments, target.leftVRange, target.leftPoints3d, true);
                };
                rightUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMax;
                };
            } else if (mode == EdgeAlignMode::RightToRight) {
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double u0 = mesh.uvs[uid].u;
                    const double v0 = mesh.uvs[uid].v;
                    const double ur = evalLr(uid, v0, target.rightSegments, target.rightVRange,
                                             target.rightPoints3d, false);
                    mesh.uvs[uid].u = static_cast<float>(ur - (srcUMax - u0));
                }
                leftUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMin;
                };
                rightUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.rightSegments, target.rightVRange, target.rightPoints3d, false);
                };
            } else if (mode == EdgeAlignMode::LeftToRight) {
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double u0 = mesh.uvs[uid].u;
                    const double v0 = mesh.uvs[uid].v;
                    const double ur = evalLr(uid, v0, target.rightSegments, target.rightVRange,
                                             target.rightPoints3d, false);
                    mesh.uvs[uid].u = static_cast<float>(ur + (u0 - srcUMin));
                }
                leftUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.rightSegments, target.rightVRange, target.rightPoints3d, false);
                };
                rightUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMax;
                };
            } else { // RightToLeft
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double u0 = mesh.uvs[uid].u;
                    const double v0 = mesh.uvs[uid].v;
                    const double ul = evalLr(uid, v0, target.leftSegments, target.leftVRange,
                                             target.leftPoints3d, true);
                    mesh.uvs[uid].u = static_cast<float>(ul - (srcUMax - u0));
                }
                leftUFn = [&](std::uint32_t uid, double) {
                    return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].u) : tgtUMin;
                };
                rightUFn = [&](std::uint32_t uid, double v) {
                    return evalLr(uid, v, target.leftSegments, target.leftVRange, target.leftPoints3d, true);
                };
            }

            if (options.relaxSides) {
                const bool reprojectU = (options.method == EdgeAlignMethod::CurveMatch
                                         && options.curveMatchBy == CurveMatchBy::Absolute);
                relaxWithUConstraints(mesh, uvList, faces, leftMask, rightMask, lockLeft, lockRight, leftUFn,
                                      rightUFn, options.relaxAxis != RelaxAxis::UV, options.relaxIterations,
                                      options.relaxStrength, true, reprojectU, pinRef);
            }
            if (options.keepPins) {
                if (lockLeft) {
                    for (const std::uint32_t uid : info.leftVerts) {
                        if (uid < pinAccum.size()) {
                            pinAccum[uid] = 1;
                        }
                    }
                }
                if (lockRight) {
                    for (const std::uint32_t uid : info.rightVerts) {
                        if (uid < pinAccum.size()) {
                            pinAccum[uid] = 1;
                        }
                    }
                }
            }
            continue;
        }

        // ---- 分支 B：上下边线对齐系列 ----
        std::function<double(std::uint32_t, double)> topVFn;
        std::function<double(std::uint32_t, double)> botVFn;
        if (options.method == EdgeAlignMethod::Bounds) {
            if (mode == EdgeAlignMode::TopAndBottom) {
                const double scaleV = (tgtVMax - tgtVMin) / srcVSpan;
                for (const std::uint32_t uid : uvList) {
                    if (isPinned(uid)) {
                        continue;
                    }
                    const double v = mesh.uvs[uid].v;
                    mesh.uvs[uid].v = static_cast<float>(tgtVMin + (v - srcVMin) * scaleV);
                }
                if (options.flattenAlignedEdges) {
                    for (const std::uint32_t uid : info.topVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMax);
                        }
                    }
                    for (const std::uint32_t uid : info.bottomVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMin);
                        }
                    }
                }
            } else if (mode == EdgeAlignMode::TopToTop) {
                const double dv = tgtVMax - srcVMax;
                for (const std::uint32_t uid : uvList) {
                    if (!isPinned(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dv);
                    }
                }
                if (options.flattenAlignedEdges) {
                    for (const std::uint32_t uid : info.topVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMax);
                        }
                    }
                }
            } else if (mode == EdgeAlignMode::BottomToBottom) {
                const double dv = tgtVMin - srcVMin;
                for (const std::uint32_t uid : uvList) {
                    if (!isPinned(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dv);
                    }
                }
                if (options.flattenAlignedEdges) {
                    for (const std::uint32_t uid : info.bottomVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMin);
                        }
                    }
                }
            } else if (mode == EdgeAlignMode::TopToBottom) {
                // 源顶边紧贴目标底边
                const double dv = tgtVMin - srcVMax;
                for (const std::uint32_t uid : uvList) {
                    if (!isPinned(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dv);
                    }
                }
                if (options.flattenAlignedEdges) {
                    for (const std::uint32_t uid : info.topVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMin);
                        }
                    }
                }
            } else { // BottomToTop：源底边紧贴目标顶边
                const double dv = tgtVMax - srcVMin;
                for (const std::uint32_t uid : uvList) {
                    if (!isPinned(uid)) {
                        mesh.uvs[uid].v = static_cast<float>(mesh.uvs[uid].v + dv);
                    }
                }
                if (options.flattenAlignedEdges) {
                    for (const std::uint32_t uid : info.bottomVerts) {
                        if (!isPinned(uid)) {
                            mesh.uvs[uid].v = static_cast<float>(tgtVMax);
                        }
                    }
                }
            }
            topVFn = [&](std::uint32_t uid, double) {
                if (uid < uvCount && topMask[uid]) {
                    return static_cast<double>(mesh.uvs[uid].v);
                }
                return tgtVMax;
            };
            botVFn = [&](std::uint32_t uid, double) {
                if (uid < uvCount && botMask[uid]) {
                    return static_cast<double>(mesh.uvs[uid].v);
                }
                return tgtVMin;
            };
        } else if (mode == EdgeAlignMode::TopAndBottom) {
            // 逐点匹配目标曲线边线：上下全对齐
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                const double uVal = mesh.uvs[uid].u;
                const double vVal = mesh.uvs[uid].v;
                const double vt = evalTb(uid, uVal, target.topSegments, target.topURange,
                                         target.topPoints3d, true);
                const double vb = evalTb(uid, uVal, target.bottomSegments, target.bottomURange,
                                         target.bottomPoints3d, false);
                if (topMask[uid]) {
                    mesh.uvs[uid].v = static_cast<float>(vt);
                } else if (botMask[uid]) {
                    mesh.uvs[uid].v = static_cast<float>(vb);
                } else {
                    const double tv = clampD((vVal - srcVMin) / srcVSpan, 0.0, 1.0);
                    mesh.uvs[uid].v = static_cast<float>(vb + tv * (vt - vb));
                }
            }
            topVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.topSegments, target.topURange, target.topPoints3d, true);
            };
            botVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.bottomSegments, target.bottomURange, target.bottomPoints3d, false);
            };
        } else if (mode == EdgeAlignMode::TopToTop) {
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                const double uVal = mesh.uvs[uid].u;
                const double vVal = mesh.uvs[uid].v;
                const double vt = evalTb(uid, uVal, target.topSegments, target.topURange,
                                         target.topPoints3d, true);
                mesh.uvs[uid].v = static_cast<float>(vt - (srcVMax - vVal));
            }
            topVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.topSegments, target.topURange, target.topPoints3d, true);
            };
            botVFn = [&](std::uint32_t uid, double) {
                return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].v) : tgtVMin;
            };
        } else if (mode == EdgeAlignMode::BottomToBottom) {
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                const double uVal = mesh.uvs[uid].u;
                const double vVal = mesh.uvs[uid].v;
                const double vb = evalTb(uid, uVal, target.bottomSegments, target.bottomURange,
                                         target.bottomPoints3d, false);
                mesh.uvs[uid].v = static_cast<float>(vb + (vVal - srcVMin));
            }
            topVFn = [&](std::uint32_t uid, double) {
                return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].v) : tgtVMax;
            };
            botVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.bottomSegments, target.bottomURange, target.bottomPoints3d, false);
            };
        } else if (mode == EdgeAlignMode::TopToBottom) {
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                const double uVal = mesh.uvs[uid].u;
                const double vVal = mesh.uvs[uid].v;
                const double vb = evalTb(uid, uVal, target.bottomSegments, target.bottomURange,
                                         target.bottomPoints3d, false);
                mesh.uvs[uid].v = static_cast<float>(vb - (srcVMax - vVal));
            }
            topVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.bottomSegments, target.bottomURange, target.bottomPoints3d, false);
            };
            botVFn = [&](std::uint32_t uid, double) {
                return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].v) : tgtVMin;
            };
        } else { // BottomToTop
            for (const std::uint32_t uid : uvList) {
                if (isPinned(uid)) {
                    continue;
                }
                const double uVal = mesh.uvs[uid].u;
                const double vVal = mesh.uvs[uid].v;
                const double vt = evalTb(uid, uVal, target.topSegments, target.topURange,
                                         target.topPoints3d, true);
                mesh.uvs[uid].v = static_cast<float>(vt + (vVal - srcVMin));
            }
            topVFn = [&](std::uint32_t uid, double) {
                return (uid < uvCount) ? static_cast<double>(mesh.uvs[uid].v) : tgtVMax;
            };
            botVFn = [&](std::uint32_t uid, double u) {
                return evalTb(uid, u, target.topSegments, target.topURange, target.topPoints3d, true);
            };
        }

        // 锁定上下，按 3D 真实比例松弛左右 (U) / 内部 UV
        if (options.relaxSides) {
            const bool reprojectCurve = (options.method == EdgeAlignMethod::CurveMatch
                                         && options.curveMatchBy == CurveMatchBy::Absolute);
            relaxWithVConstraints(mesh, uvList, faces, topMask, botMask, lockTop, lockBottom, topVFn, botVFn,
                                  options.relaxAxis == RelaxAxis::UOnly, options.lockUvBothAxes,
                                  options.relaxIterations, options.relaxStrength, true, reprojectCurve, pinRef);
        }
        if (options.keepPins) {
            if (lockTop) {
                for (const std::uint32_t uid : info.topVerts) {
                    if (uid < pinAccum.size()) {
                        pinAccum[uid] = 1;
                    }
                }
            }
            if (lockBottom) {
                for (const std::uint32_t uid : info.bottomVerts) {
                    if (uid < pinAccum.size()) {
                        pinAccum[uid] = 1;
                    }
                }
            }
        }
    }

    res.ok = true;
    res.islands = processed;
    res.changed = 0;
    if (mesh.uvs.size() == before.size()) {
        for (std::size_t i = 0; i < mesh.uvs.size(); ++i) {
            if (mesh.uvs[i] != before[i]) {
                ++res.changed;
            }
        }
    } else {
        res.changed = static_cast<int>(mesh.uvs.size());
    }
    if (options.keepPins && newlyPinned) {
        for (std::uint32_t i = 0; i < pinAccum.size(); ++i) {
            if (pinAccum[i]) {
                newlyPinned->push_back(i);
            }
        }
    }
    return res;
}

} // namespace muv
