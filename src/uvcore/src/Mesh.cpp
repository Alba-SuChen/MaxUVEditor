#include "muv/Mesh.h"

#include <cstring>

namespace muv {

void Mesh::clear()
{
    positions.clear();
    uvs.clear();
    faces.clear();
    corners.clear();
}

std::uint32_t Mesh::addPosition(const Vec3& p)
{
    positions.push_back(p);
    return static_cast<std::uint32_t>(positions.size() - 1);
}

std::uint32_t Mesh::addUv(const Vec2& t)
{
    uvs.push_back(t);
    return static_cast<std::uint32_t>(uvs.size() - 1);
}

std::uint32_t Mesh::addFace(const std::uint32_t* faceVertices,
                            const std::uint32_t* faceUvs,
                            std::uint32_t count,
                            std::uint32_t material,
                            std::uint32_t smoothing)
{
    Face f;
    f.firstCorner = static_cast<std::uint32_t>(corners.size());
    f.cornerCount = count;
    f.material = material;
    f.smoothing = smoothing;
    for (std::uint32_t i = 0; i < count; ++i) {
        Corner c;
        c.vertex = faceVertices[i];
        c.uv = faceUvs[i];
        corners.push_back(c);
    }
    faces.push_back(f);
    return static_cast<std::uint32_t>(faces.size() - 1);
}

std::uint32_t Mesh::addPolygon(const std::vector<Vec3>& pts,
                               const std::vector<Vec2>& faceUvs,
                               std::uint32_t material,
                               std::uint32_t smoothing)
{
    // 调用方保证 pts.size() == faceUvs.size()；不等长时取较短长度，避免越界。
    const std::size_t n = pts.size() < faceUvs.size() ? pts.size() : faceUvs.size();
    std::vector<std::uint32_t> vi;
    std::vector<std::uint32_t> ti;
    vi.reserve(n);
    ti.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        vi.push_back(addPosition(pts[i]));
        ti.push_back(addUv(faceUvs[i]));
    }
    return addFace(vi.data(), ti.data(), static_cast<std::uint32_t>(n), material, smoothing);
}

Rect2 Mesh::uvBounds() const
{
    Rect2 r;
    if (!faces.empty() && !corners.empty()) {
        for (const Face& f : faces) {
            if (f.cornerCount < 3 || static_cast<std::size_t>(f.firstCorner) + f.cornerCount > corners.size()) {
                continue;
            }
            for (std::uint32_t k = 0; k < f.cornerCount; ++k) {
                const std::uint32_t uvIdx = corners[static_cast<std::size_t>(f.firstCorner) + k].uv;
                if (uvIdx < uvs.size()) {
                    r.expand(uvs[uvIdx]);
                }
            }
        }
        if (!r.empty()) {
            return r;
        }
    }
    for (const Vec2& t : uvs) {
        r.expand(t);
    }
    return r;
}

Rect2 Mesh::positionBounds() const
{
    Rect2 r;
    for (const Vec3& p : positions) {
        r.expand(Vec2{p.x, p.y});
    }
    return r;
}

std::size_t Mesh::triangleCount() const
{
    std::size_t tris = 0;
    for (const Face& f : faces) {
        if (f.cornerCount >= 3) {
            tris += static_cast<std::size_t>(f.cornerCount - 2);
        }
    }
    return tris;
}

std::uint64_t meshContentHash(const Mesh& mesh)
{
    std::uint64_t h = 1469598103934665603ull;
    auto mixByte = [&h](unsigned char b) {
        h ^= b;
        h *= 1099511628211ull;
    };
    auto mixU32 = [&mixByte](std::uint32_t v) {
        for (int i = 0; i < 4; ++i) {
            mixByte(static_cast<unsigned char>((v >> (i * 8)) & 0xffu));
        }
    };
    auto mixFloat = [&mixU32](float f) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &f, sizeof(bits));
        mixU32(bits);
    };
    mixU32(static_cast<std::uint32_t>(mesh.positions.size()));
    for (const Vec3& p : mesh.positions) {
        mixFloat(p.x);
        mixFloat(p.y);
        mixFloat(p.z);
    }
    mixU32(static_cast<std::uint32_t>(mesh.uvs.size()));
    for (const Vec2& t : mesh.uvs) {
        mixFloat(t.u);
        mixFloat(t.v);
    }
    mixU32(static_cast<std::uint32_t>(mesh.faces.size()));
    for (const Face& f : mesh.faces) {
        mixU32(f.firstCorner);
        mixU32(f.cornerCount);
        mixU32(f.material);
        mixU32(f.smoothing);
    }
    mixU32(static_cast<std::uint32_t>(mesh.corners.size()));
    for (const Corner& c : mesh.corners) {
        mixU32(c.vertex);
        mixU32(c.uv);
    }
    return h;
}

} // namespace muv
