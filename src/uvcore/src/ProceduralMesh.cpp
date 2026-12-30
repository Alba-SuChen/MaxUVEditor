#include "muv/ProceduralMesh.h"

#include <algorithm>
#include <cmath>

namespace muv {
namespace procedural {

namespace {
constexpr float kPi = 3.14159265358979323846f;

void addQuadFace(Mesh& mesh,
                 const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3,
                 const Vec2& t0, const Vec2& t1, const Vec2& t2, const Vec2& t3)
{
    mesh.addPolygon({p0, p1, p2, p3}, {t0, t1, t2, t3});
}
} // namespace

Mesh makeGrid(int cellsU, int cellsV)
{
    cellsU = std::max(1, cellsU);
    cellsV = std::max(1, cellsV);

    Mesh mesh;
    const int stride = cellsU + 1;
    mesh.positions.reserve(static_cast<std::size_t>(stride) * static_cast<std::size_t>(cellsV + 1));
    mesh.uvs.reserve(mesh.positions.capacity());

    for (int j = 0; j <= cellsV; ++j) {
        for (int i = 0; i <= cellsU; ++i) {
            const float u = static_cast<float>(i) / static_cast<float>(cellsU);
            const float v = static_cast<float>(j) / static_cast<float>(cellsV);
            mesh.addPosition(Vec3{u, v, 0.0f});
            mesh.addUv(Vec2{u, v});
        }
    }

    mesh.faces.reserve(static_cast<std::size_t>(cellsU) * static_cast<std::size_t>(cellsV));
    mesh.corners.reserve(mesh.faces.capacity() * 4);

    for (int j = 0; j < cellsV; ++j) {
        for (int i = 0; i < cellsU; ++i) {
            const std::uint32_t v00 = static_cast<std::uint32_t>(j * stride + i);
            const std::uint32_t v10 = v00 + 1;
            const std::uint32_t v11 = v00 + static_cast<std::uint32_t>(stride) + 1;
            const std::uint32_t v01 = v00 + static_cast<std::uint32_t>(stride);
            // 平面网格顶点与 UV 一一对应，可直接共用索引。
            const std::uint32_t verts[4] = {v00, v10, v11, v01};
            mesh.addFace(verts, verts, 4);
        }
    }
    return mesh;
}

Mesh makeWeldedCube()
{
    Mesh mesh;
    const float h = 0.5f;
    const Vec3 p[8] = {{-h, -h, -h}, {h, -h, -h}, {h, h, -h}, {-h, h, -h},
                       {-h, -h, h},  {h, -h, h},  {h, h, h},  {-h, h, h}};
    for (const Vec3& v : p) {
        mesh.addPosition(v);
    }
    struct FaceDef {
        int v[4];
        float u0;
        float v0;
    };
    const FaceDef defs[6] = {
        {{4, 5, 6, 7}, 0.25f, 0.25f}, // +Z
        {{5, 1, 2, 6}, 0.50f, 0.25f}, // +X
        {{1, 0, 3, 2}, 0.75f, 0.25f}, // -Z
        {{0, 4, 7, 3}, 0.00f, 0.25f}, // -X
        {{7, 6, 2, 3}, 0.25f, 0.50f}, // +Y
        {{0, 1, 5, 4}, 0.25f, 0.00f}, // -Y
    };
    for (const FaceDef& d : defs) {
        const std::uint32_t base = static_cast<std::uint32_t>(mesh.uvs.size());
        mesh.addUv(Vec2{d.u0, d.v0});
        mesh.addUv(Vec2{d.u0 + 0.25f, d.v0});
        mesh.addUv(Vec2{d.u0 + 0.25f, d.v0 + 0.25f});
        mesh.addUv(Vec2{d.u0, d.v0 + 0.25f});
        const std::uint32_t uvIdx[4] = {base, base + 1, base + 2, base + 3};
        std::uint32_t vIdx[4];
        for (int k = 0; k < 4; ++k) {
            vIdx[k] = static_cast<std::uint32_t>(d.v[k]);
        }
        mesh.addFace(vIdx, uvIdx, 4);
    }
    return mesh;
}

Mesh makeStretchedBox()
{
    // 模拟 3ds Max Box 映射：正方体 6 面 UV 等面积、不同长宽比（数据特征来自用户实测模型）。
    Mesh mesh = makeWeldedCube();
    mesh.uvs.clear();
    // 面顺序与 makeWeldedCube 的 defs 一致：+Z +X -Z -X +Y -Y。
    const float aspects[6] = {0.34f, 1.46f, 0.88f, 1.25f, 0.57f, 0.58f};
    const float area = 0.06f;
    // 2 行 × 3 列摆位，单元格 0.5×0.5，避免初始重叠。
    const float centers[6][2] = {
        {0.25f, 0.75f}, {0.50f, 0.75f}, {0.75f, 0.75f},
        {0.25f, 0.25f}, {0.50f, 0.25f}, {0.75f, 0.25f},
    };
    std::vector<std::uint32_t> faceUvOrder;
    faceUvOrder.reserve(24);
    for (int f = 0; f < 6; ++f) {
        const float a = aspects[f];
        const float w = std::sqrt(area * a);
        const float hgt = std::sqrt(area / a);
        const float cx = centers[f][0];
        const float cy = centers[f][1];
        const std::uint32_t base = static_cast<std::uint32_t>(mesh.uvs.size());
        mesh.addUv(Vec2{cx - w * 0.5f, cy - hgt * 0.5f});
        mesh.addUv(Vec2{cx + w * 0.5f, cy - hgt * 0.5f});
        mesh.addUv(Vec2{cx + w * 0.5f, cy + hgt * 0.5f});
        mesh.addUv(Vec2{cx - w * 0.5f, cy + hgt * 0.5f});
        for (int k = 0; k < 4; ++k) {
            faceUvOrder.push_back(base + static_cast<std::uint32_t>(k));
        }
    }
    // makeWeldedCube 的面角顺序：每面 4 角 (v0..v3)，与上面 base..base+3 对应。
    for (Corner& c : mesh.corners) {
        c.uv = faceUvOrder[static_cast<std::size_t>(0)];
    }
    // 逐面重写角引用：mesh.faces 顺序与 makeWeldedCube defs 相同。
    std::size_t cornerIt = 0;
    for (Face& f : mesh.faces) {
        for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
            mesh.corners[cornerIt].uv = faceUvOrder[cornerIt];
            ++cornerIt;
        }
    }
    return mesh;
}

Mesh makeClosedCube()
{
    Mesh mesh = makeWeldedCube();
    mesh.uvs.clear();
    for (const Vec3& p : mesh.positions) {
        mesh.addUv(Vec2{p.x + 0.5f, p.y + 0.5f});
    }
    for (Corner& c : mesh.corners) {
        c.uv = c.vertex;
    }
    // Give each cube face its own material id so that material-boundary tools
    // (cut by material id) can be exercised without a live 3ds Max scene.
    for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
        mesh.faces[f].material = static_cast<std::uint32_t>(f);
        // 每个面独立平滑组（bit f），模拟 Max 中硬边分组的对象，供“按平滑组切缝”验收。
        mesh.faces[f].smoothing = 1u << static_cast<unsigned>(f % 32);
    }
    return mesh;
}

Mesh makeCube()
{    // 4×3 十字展开：每个格子 0.25 单位。
    struct FaceDef {
        Vec3 p[4];
        int col;
        int row;
    };
    const float h = 0.5f;
    const FaceDef defs[6] = {
        // +Z 前
        {{{-h, -h, h}, {h, -h, h}, {h, h, h}, {-h, h, h}}, 1, 1},
        // +X 右
        {{{h, -h, h}, {h, -h, -h}, {h, h, -h}, {h, h, h}}, 2, 1},
        // -Z 后
        {{{h, -h, -h}, {-h, -h, -h}, {-h, h, -h}, {h, h, -h}}, 3, 1},
        // -X 左
        {{{-h, -h, -h}, {-h, -h, h}, {-h, h, h}, {-h, h, -h}}, 0, 1},
        // +Y 顶
        {{{-h, h, h}, {h, h, h}, {h, h, -h}, {-h, h, -h}}, 1, 2},
        // -Y 底
        {{{-h, -h, -h}, {h, -h, -h}, {h, -h, h}, {-h, -h, h}}, 1, 0},
    };

    Mesh mesh;
    for (const FaceDef& d : defs) {
        const float u0 = static_cast<float>(d.col) * 0.25f;
        const float v0 = static_cast<float>(d.row) * 0.25f;
        const float u1 = u0 + 0.25f;
        const float v1 = v0 + 0.25f;
        addQuadFace(mesh, d.p[0], d.p[1], d.p[2], d.p[3],
                    Vec2{u0, v0}, Vec2{u1, v0}, Vec2{u1, v1}, Vec2{u0, v1});
    }
    return mesh;
}

Mesh makeUVSphere(int segments, int rings)
{
    segments = std::max(3, segments);
    rings = std::max(2, rings);

    Mesh mesh;
    const int stride = segments + 1;
    const std::size_t vertexCount = static_cast<std::size_t>(stride) * static_cast<std::size_t>(rings + 1);
    mesh.positions.reserve(vertexCount);

    for (int j = 0; j <= rings; ++j) {
        const float theta = kPi * static_cast<float>(j) / static_cast<float>(rings); // 0 = 顶极
        const float y = std::cos(theta);
        const float r = std::sin(theta);
        for (int i = 0; i <= segments; ++i) {
            const float phi = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segments);
            mesh.addPosition(Vec3{r * std::cos(phi), y, r * std::sin(phi)});
        }
    }

    mesh.faces.reserve(static_cast<std::size_t>(segments) * static_cast<std::size_t>(rings));
    mesh.corners.reserve(mesh.faces.capacity() * 4);
    mesh.uvs.reserve(mesh.corners.capacity());

    for (int j = 0; j < rings; ++j) {
        for (int i = 0; i < segments; ++i) {
            const float u0 = static_cast<float>(i) / static_cast<float>(segments);
            const float u1 = static_cast<float>(i + 1) / static_cast<float>(segments);
            const float v1 = 1.0f - static_cast<float>(j) / static_cast<float>(rings);
            const float v0 = 1.0f - static_cast<float>(j + 1) / static_cast<float>(rings);

            const std::uint32_t p00 = static_cast<std::uint32_t>(j * stride + i);
            const std::uint32_t p10 = p00 + 1;
            const std::uint32_t p11 = p00 + static_cast<std::uint32_t>(stride) + 1;
            const std::uint32_t p01 = p00 + static_cast<std::uint32_t>(stride);

            // 每个面角独立的 UV：接缝处 u=0 / u=1 不共享，自然形成接缝。
            const std::uint32_t verts[4] = {p00, p10, p11, p01};
            const std::uint32_t tv[4] = {
                mesh.addUv(Vec2{u0, v1}),
                mesh.addUv(Vec2{u1, v1}),
                mesh.addUv(Vec2{u1, v0}),
                mesh.addUv(Vec2{u0, v0}),
            };
            mesh.addFace(verts, tv, 4);
        }
    }
    return mesh;
}

Mesh makeSmartClosedSphere(int segments, int rings)
{
    segments = std::max(3, segments);
    rings = std::max(2, rings);
    Mesh mesh;
    // 3D 顶点：北极 1 个 + 中间 rings-1 圈（每圈 segments 个）+ 南极 1 个；UV 索引与 3D 顶点一一对应。
    mesh.addPosition(Vec3{0.0f, 1.0f, 0.0f});
    for (int j = 1; j < rings; ++j) {
        const float theta = kPi * static_cast<float>(j) / static_cast<float>(rings);
        const float y = std::cos(theta);
        const float r = std::sin(theta);
        for (int i = 0; i < segments; ++i) {
            const float phi = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segments);
            mesh.addPosition(Vec3{r * std::cos(phi), y, r * std::sin(phi)});
        }
    }
    mesh.addPosition(Vec3{0.0f, -1.0f, 0.0f});
    mesh.uvs.reserve(mesh.positions.size());
    for (const Vec3& p : mesh.positions) {
        mesh.addUv(Vec2{p.x * 0.5f + 0.5f, p.y * 0.5f + 0.5f});
    }
    const std::uint32_t north = 0;
    const std::uint32_t south = static_cast<std::uint32_t>(mesh.positions.size() - 1);
    auto ringVert = [segments](int j, int i) -> std::uint32_t {
        const int wrapped = ((i % segments) + segments) % segments;
        return static_cast<std::uint32_t>(1 + (j - 1) * segments + wrapped);
    };
    for (int j = 0; j < rings; ++j) {
        for (int i = 0; i < segments; ++i) {
            std::uint32_t verts[4];
            std::uint32_t count = 0;
            if (j == 0) {
                verts[0] = north;
                verts[1] = ringVert(1, i + 1);
                verts[2] = ringVert(1, i);
                count = 3;
            } else if (j == rings - 1) {
                verts[0] = ringVert(j, i);
                verts[1] = ringVert(j, i + 1);
                verts[2] = south;
                count = 3;
            } else {
                verts[0] = ringVert(j, i);
                verts[1] = ringVert(j, i + 1);
                verts[2] = ringVert(j + 1, i + 1);
                verts[3] = ringVert(j + 1, i);
                count = 4;
            }
            mesh.addFace(verts, verts, count, 0); // UV 索引 = 3D 顶点索引（共享 UV，无接缝）
        }
    }
    return mesh;
}

Mesh makeSmartOpenTube(int segments, float height)
{
    segments = std::max(3, segments);
    height = std::max(0.1f, height);
    Mesh mesh;
    const float r = 0.7f;
    for (int i = 0; i < segments; ++i) {
        const float a = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segments);
        mesh.addPosition(Vec3{r * std::cos(a), r * std::sin(a), 0.0f});
    }
    for (int i = 0; i < segments; ++i) {
        const float a = 2.0f * kPi * static_cast<float>(i) / static_cast<float>(segments);
        mesh.addPosition(Vec3{r * std::cos(a), r * std::sin(a), height});
    }
    mesh.uvs.reserve(mesh.positions.size());
    for (const Vec3& p : mesh.positions) {
        mesh.addUv(Vec2{p.x * 0.4f + 0.5f, p.z / height});
    }
    for (int i = 0; i < segments; ++i) {
        const std::uint32_t j = static_cast<std::uint32_t>((i + 1) % segments);
        const std::uint32_t verts[4] = {static_cast<std::uint32_t>(i), j,
                                        static_cast<std::uint32_t>(segments) + j,
                                        static_cast<std::uint32_t>(segments) + i};
        mesh.addFace(verts, verts, 4, 0); // UV 索引 = 3D 顶点索引（共享 UV，无纵向接缝）
    }
    return mesh;
}

} // namespace procedural
} // namespace muv
