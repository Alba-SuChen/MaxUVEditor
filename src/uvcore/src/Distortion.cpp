#include "muv/Distortion.h"

#include <algorithm>
#include <cmath>

namespace muv {
namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kAreaEps = 1e-12f;
constexpr float kMaxLog2 = 2.0f;

inline float area2D(const Vec2& a, const Vec2& b, const Vec2& c)
{
    return 0.5f * std::fabs((b.u - a.u) * (c.v - a.v) - (c.u - a.u) * (b.v - a.v));
}

inline float area3D(const Vec3& a, const Vec3& b, const Vec3& c)
{
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 cr{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};
    return 0.5f * std::sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
}

inline float dot3(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline float angle3D(const Vec3& o, const Vec3& a, const Vec3& b)
{
    const Vec3 va = a - o;
    const Vec3 vb = b - o;
    const float len = std::sqrt(dot3(va, va) * dot3(vb, vb));
    if (len <= 1e-20f) {
        return 0.0f;
    }
    return std::acos(std::clamp(dot3(va, vb) / len, -1.0f, 1.0f));
}

inline float angle2D(const Vec2& o, const Vec2& a, const Vec2& b)
{
    const float ax = a.u - o.u;
    const float ay = a.v - o.v;
    const float bx = b.u - o.u;
    const float by = b.v - o.v;
    const float len = std::sqrt((ax * ax + ay * ay) * (bx * bx + by * by));
    if (len <= 1e-20f) {
        return 0.0f;
    }
    const float c = (ax * bx + ay * by) / len;
    return std::acos(std::clamp(c, -1.0f, 1.0f));
}

struct TriCorners {
    std::uint32_t uv[3] = {0, 0, 0};
    std::uint32_t pos[3] = {0, 0, 0};
    bool valid = false;
};

/// 枚举所有扇形三角形；回调返回 false 可提前终止。
template <typename Fn>
void forEachTriangle(const Mesh& mesh, Fn&& fn)
{
    const std::size_t cornerTotal = mesh.corners.size();
    const std::size_t uvTotal = mesh.uvs.size();
    const std::size_t posTotal = mesh.positions.size();
    if (uvTotal == 0 || posTotal == 0 || cornerTotal == 0) {
        return;
    }
    for (const Face& face : mesh.faces) {
        if (face.cornerCount < 3) {
            continue;
        }
        if (static_cast<std::size_t>(face.firstCorner) + static_cast<std::size_t>(face.cornerCount) > cornerTotal) {
            continue;
        }
        auto getCorner = [&](std::uint32_t k, std::uint32_t& uvIdx, std::uint32_t& posIdx) -> bool {
            const Corner& c = mesh.corners[static_cast<std::size_t>(face.firstCorner) + k];
            if (c.uv >= uvTotal || c.vertex >= posTotal) {
                return false;
            }
            uvIdx = c.uv;
            posIdx = c.vertex;
            return true;
        };
        std::uint32_t baseUv = 0, basePos = 0;
        if (!getCorner(0, baseUv, basePos)) {
            continue;
        }
        for (std::uint32_t k = 1; k + 1 < face.cornerCount; ++k) {
            std::uint32_t au = 0, ap = 0, bu = 0, bp = 0;
            if (!getCorner(k, au, ap) || !getCorner(k + 1, bu, bp)) {
                continue;
            }
            TriCorners t;
            t.uv[0] = baseUv;
            t.uv[1] = au;
            t.uv[2] = bu;
            t.pos[0] = basePos;
            t.pos[1] = ap;
            t.pos[2] = bp;
            t.valid = true;
            if (!fn(t)) {
                return;
            }
        }
    }
}

} // namespace

DistortionField computeDistortion(const Mesh& mesh)
{
    DistortionField field;
    const std::size_t uvTotal = mesh.uvs.size();
    if (uvTotal == 0 || mesh.faces.empty()) {
        return field;
    }

    // 第一遍：统计全局面积比
    double totalArea3D = 0.0;
    double totalAreaUV = 0.0;
    std::size_t validTris = 0;
    std::size_t degenerateTris = 0;
    forEachTriangle(mesh, [&](const TriCorners& t) -> bool {
        const Vec3& p0 = mesh.positions[t.pos[0]];
        const Vec3& p1 = mesh.positions[t.pos[1]];
        const Vec3& p2 = mesh.positions[t.pos[2]];
        const float a3 = area3D(p0, p1, p2);
        if (a3 <= kAreaEps) {
            ++degenerateTris;
            return true;
        }
        const float auv = area2D(mesh.uvs[t.uv[0]], mesh.uvs[t.uv[1]], mesh.uvs[t.uv[2]]);
        totalArea3D += static_cast<double>(a3);
        totalAreaUV += static_cast<double>(auv);
        ++validTris;
        return true;
    });

    field.triangles = validTris;
    field.degenerateTriangles = degenerateTris;
    float globalScale = 1.0f;
    if (totalArea3D > static_cast<double>(kAreaEps) && totalAreaUV > static_cast<double>(kAreaEps)) {
        globalScale = static_cast<float>(totalAreaUV / totalArea3D);
    }
    if (!(globalScale > 0.0f) || !std::isfinite(globalScale)) {
        globalScale = 1.0f;
    }
    field.globalScale = globalScale;

    field.areaHeat.assign(uvTotal, 0.0f);
    field.angleHeat.assign(uvTotal, 0.0f);
    if (validTris == 0 && degenerateTris == 0) {
        return field;
    }
    std::vector<float> areaSum(uvTotal, 0.0f);
    std::vector<float> angleSum(uvTotal, 0.0f);
    std::vector<std::uint32_t> areaCnt(uvTotal, 0);
    std::vector<std::uint32_t> angleCnt(uvTotal, 0);

    // 第二遍：逐三角形计算面积 / 角度变形并累加到 UV 顶点
    forEachTriangle(mesh, [&](const TriCorners& t) -> bool {
        const Vec3& p0 = mesh.positions[t.pos[0]];
        const Vec3& p1 = mesh.positions[t.pos[1]];
        const Vec3& p2 = mesh.positions[t.pos[2]];
        const float a3 = area3D(p0, p1, p2);
        const Vec2& q0 = mesh.uvs[t.uv[0]];
        const Vec2& q1 = mesh.uvs[t.uv[1]];
        const Vec2& q2 = mesh.uvs[t.uv[2]];
        const float aUV = area2D(q0, q1, q2);
        if (a3 <= kAreaEps) {
            if (aUV > kAreaEps) {
                // 3D 面积坍缩为 0 但 UV 仍有面积（如球体极点扇形）：视为无穷拉伸 / 最大角度失真
                for (int c = 0; c < 3; ++c) {
                    const std::uint32_t uvIdx = t.uv[c];
                    areaSum[uvIdx] += kMaxLog2;
                    ++areaCnt[uvIdx];
                    angleSum[uvIdx] += 1.0f;
                    ++angleCnt[uvIdx];
                }
            }
            return true;
        }

        float heat = 0.0f;
        float dev[3] = {0.0f, 0.0f, 0.0f};
        if (aUV <= kAreaEps) {
            // UV 面积坍缩为 0：最严重压缩，角度失真记为最大。
            heat = -kMaxLog2;
            dev[0] = dev[1] = dev[2] = 1.0f;
        } else {
            const float ratio = (aUV / a3) / globalScale;
            heat = std::clamp(std::log2(ratio), -kMaxLog2, kMaxLog2);
            const float a3d[3] = {angle3D(p0, p1, p2), angle3D(p1, p2, p0), angle3D(p2, p0, p1)};
            const float auv[3] = {angle2D(q0, q1, q2), angle2D(q1, q2, q0), angle2D(q2, q0, q1)};
            const float norm = kPi * 0.5f;
            for (int c = 0; c < 3; ++c) {
                dev[c] = std::clamp(std::fabs(auv[c] - a3d[c]) / norm, 0.0f, 1.0f);
            }
        }

        for (int c = 0; c < 3; ++c) {
            const std::uint32_t uvIdx = t.uv[c];
            areaSum[uvIdx] += heat;
            ++areaCnt[uvIdx];
            angleSum[uvIdx] += dev[c];
            ++angleCnt[uvIdx];
        }
        return true;
    });

    for (std::size_t i = 0; i < uvTotal; ++i) {
        if (areaCnt[i] > 0) {
            field.areaHeat[i] = areaSum[i] / static_cast<float>(areaCnt[i]);
        }
        if (angleCnt[i] > 0) {
            field.angleHeat[i] = std::clamp(angleSum[i] / static_cast<float>(angleCnt[i]), 0.0f, 1.0f);
        }
        if (!std::isfinite(field.areaHeat[i])) {
            field.areaHeat[i] = 0.0f;
        }
        if (!std::isfinite(field.angleHeat[i])) {
            field.angleHeat[i] = 0.0f;
        }
    }
    return field;
}

Rgb distortionRamp(float t)
{
    t = std::clamp(t, -1.0f, 1.0f);
    const Rgb blue{0.20f, 0.48f, 0.95f};
    const Rgb green{0.22f, 0.80f, 0.42f};
    const Rgb red{0.95f, 0.27f, 0.24f};
    if (t < 0.0f) {
        const float k = -t;
        return Rgb{green.r + (blue.r - green.r) * k,
                   green.g + (blue.g - green.g) * k,
                   green.b + (blue.b - green.b) * k};
    }
    return Rgb{green.r + (red.r - green.r) * t,
               green.g + (red.g - green.g) * t,
               green.b + (red.b - green.b) * t};
}

} // namespace muv
