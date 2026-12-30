#include "muv/MeshGuard.h"

#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace muv {

namespace {

std::uint64_t packEdge(std::uint32_t a, std::uint32_t b)
{
    const std::uint32_t lo = std::min(a, b);
    const std::uint32_t hi = std::max(a, b);
    return (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
}

struct EdgeFaces {
    std::uint32_t count = 0;
    std::uint32_t lastFace = kInvalidIndex;
};

void noteEdge(std::unordered_map<std::uint64_t, EdgeFaces>& edges, std::uint64_t key, std::uint32_t face)
{
    EdgeFaces& entry = edges[key];
    if (entry.lastFace != face) {
        entry.lastFace = face;
        ++entry.count;
    }
}

} // namespace

MeshSanity inspectMesh(const Mesh& mesh)
{
    MeshSanity sanity;
    const std::size_t cornerTotal = mesh.corners.size();
    const std::size_t posTotal = mesh.positions.size();
    const std::size_t uvTotal = mesh.uvs.size();

    std::unordered_map<std::uint64_t, EdgeFaces> edges3d;
    std::unordered_map<std::uint64_t, EdgeFaces> edgesUv;
    edges3d.reserve(cornerTotal);
    edgesUv.reserve(cornerTotal);

    std::vector<std::uint32_t> faceVerts;
    for (std::size_t fi = 0; fi < mesh.faces.size(); ++fi) {
        const Face& face = mesh.faces[fi];
        const std::uint64_t begin = face.firstCorner;
        const std::uint64_t end = begin + face.cornerCount;
        if (begin > cornerTotal || end > cornerTotal) {
            ++sanity.invalidFaces;
            continue;
        }
        if (face.cornerCount < 3) {
            ++sanity.degenerateFaces;
            continue;
        }

        const std::uint32_t faceId = static_cast<std::uint32_t>(fi);
        faceVerts.clear();
        bool faceHasInvalid = false;
        bool faceHasNonFinite = false;
        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& c = mesh.corners[static_cast<std::size_t>(begin) + k];
            if (c.vertex >= posTotal || c.uv >= uvTotal) {
                ++sanity.invalidCorners;
                faceHasInvalid = true;
                continue;
            }
            const Vec3& p = mesh.positions[c.vertex];
            const Vec2& t = mesh.uvs[c.uv];
            if (!finiteVec3(p) || !finiteVec2(t)) {
                ++sanity.nonFiniteCorners;
                faceHasNonFinite = true;
                continue;
            }
            if (std::find(faceVerts.begin(), faceVerts.end(), c.vertex) != faceVerts.end()) {
                ++sanity.degenerateFaces;
                faceHasInvalid = true; // 该面退化：不参与流形统计
                break;
            }
            faceVerts.push_back(c.vertex);
        }
        if (faceHasInvalid || faceHasNonFinite) {
            continue;
        }

        for (std::uint32_t k = 0; k < face.cornerCount; ++k) {
            const Corner& c0 = mesh.corners[static_cast<std::size_t>(begin) + k];
            const Corner& c1 = mesh.corners[static_cast<std::size_t>(begin) + ((k + 1) % face.cornerCount)];
            if (c0.vertex != c1.vertex) {
                noteEdge(edges3d, packEdge(c0.vertex, c1.vertex), faceId);
            }
            if (c0.uv != c1.uv) {
                noteEdge(edgesUv, packEdge(c0.uv, c1.uv), faceId);
            }
        }
    }

    for (const auto& kv : edges3d) {
        if (kv.second.count > 2) {
            ++sanity.nonManifoldEdges;
        }
    }
    for (const auto& kv : edgesUv) {
        if (kv.second.count > 2) {
            ++sanity.nonManifoldUvEdges;
        }
    }
    return sanity;
}

} // namespace muv
