#include "muv/SubObjectMap.h"

#include "muv/MeshGuard.h"
#include "muv/UvOps.h"

#include <algorithm>

namespace muv {

namespace {

inline std::pair<std::uint32_t, std::uint32_t> sortedPair(std::uint32_t a, std::uint32_t b)
{
    return a <= b ? std::make_pair(a, b) : std::make_pair(b, a);
}

void sortUniquePairs(std::vector<std::pair<std::uint32_t, std::uint32_t>>& pairs)
{
    std::sort(pairs.begin(), pairs.end());
    pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
}

} // namespace

SubObjectSelection uvSelectionToSubObject(const Mesh& mesh, const UvTopology& topo,
                                          SelMode mode, const Selection& uvSel)
{
    SubObjectSelection out;
    out.verts.assign(mesh.positions.size(), 0);
    out.faces.assign(mesh.faces.size(), 0);

    switch (mode) {
    case SelMode::Vertex:
        out.level = 1;
        for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, static_cast<std::uint32_t>(f), first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const Corner& c = mesh.corners[first + k];
                if (c.uv < uvSel.verts.size() && uvSel.verts[c.uv] && c.vertex < out.verts.size()) {
                    out.verts[c.vertex] = 1;
                }
            }
        }
        break;

    case SelMode::Edge:
        out.level = 2;
        for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, static_cast<std::uint32_t>(f), first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t e = topo.faceEdge(static_cast<std::uint32_t>(f), k);
                if (e == kInvalidIndex || e >= uvSel.edges.size() || !uvSel.edges[e]) {
                    continue;
                }
                const std::uint32_t k1 = (k + 1) % deg;
                const Corner& c0 = mesh.corners[first + k];
                const Corner& c1 = mesh.corners[first + k1];
                if (c0.vertex == c1.vertex) {
                    continue;
                }
                out.edgePairs.push_back(sortedPair(c0.vertex, c1.vertex));
            }
        }
        sortUniquePairs(out.edgePairs);
        break;

    case SelMode::Face:
    case SelMode::Island:
        out.level = 3;
        for (std::size_t f = 0; f < mesh.faces.size() && f < uvSel.faces.size(); ++f) {
            out.faces[f] = uvSel.faces[f] ? 1 : 0;
        }
        break;
    }
    return out;
}

SubSelection subObjectToUvSelection(const Mesh& mesh, const UvTopology& topo,
                                    const SubObjectSelection& sub)
{
    SubSelection out;
    if (sub.level < 1 || sub.level > 3) {
        return out; // 对象层级：不改变 UV 选区
    }

    switch (sub.level) {
    case 1:
        out.mode = SelMode::Vertex;
        break;
    case 2:
        out.mode = SelMode::Edge;
        break;
    default:
        out.mode = SelMode::Face;
        break;
    }
    resetSelection(mesh, topo, out.selection);
    out.selection.mode = out.mode;

    if (sub.level == 1) {
        for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, static_cast<std::uint32_t>(f), first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const Corner& c = mesh.corners[first + k];
                if (c.vertex < sub.verts.size() && sub.verts[c.vertex] && c.uv < out.selection.verts.size()) {
                    out.selection.verts[c.uv] = 1;
                }
            }
        }
    } else if (sub.level == 2) {
        std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs = sub.edgePairs;
        sortUniquePairs(pairs);
        if (!pairs.empty()) {
            for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCornerRange(mesh, static_cast<std::uint32_t>(f), first, deg)) {
                    continue;
                }
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t k1 = (k + 1) % deg;
                    const Corner& c0 = mesh.corners[first + k];
                    const Corner& c1 = mesh.corners[first + k1];
                    if (c0.vertex == c1.vertex) {
                        continue;
                    }
                    const auto key = sortedPair(c0.vertex, c1.vertex);
                    if (!std::binary_search(pairs.begin(), pairs.end(), key)) {
                        continue;
                    }
                    const std::uint32_t e = topo.faceEdge(static_cast<std::uint32_t>(f), k);
                    if (e != kInvalidIndex && e < out.selection.edges.size()) {
                        out.selection.edges[e] = 1;
                    }
                }
            }
        }
    } else {
        for (std::size_t f = 0; f < mesh.faces.size() && f < sub.faces.size(); ++f) {
            out.selection.faces[f] = sub.faces[f] ? 1 : 0;
        }
    }

    syncSelectionMasks(mesh, topo, out.selection);
    out.valid = true;
    return out;
}

std::vector<std::uint32_t> collectSubObjectCutUvEdges(const Mesh& mesh,
                                                      const UvTopology& topo,
                                                      const SubObjectSelection& sub,
                                                      bool* matchedAny)
{
    if (matchedAny) {
        *matchedAny = false;
    }
    std::vector<std::uint32_t> out;
    if (!topo.built() || mesh.faces.empty() || topo.edgeCount() == 0) {
        return out;
    }

    if (sub.level == 2) {
        std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
        pairs.reserve(sub.edgePairs.size());
        for (const auto& p : sub.edgePairs) {
            if (p.first == p.second) {
                continue;
            }
            pairs.push_back(sortedPair(p.first, p.second));
        }
        sortUniquePairs(pairs);
        if (pairs.empty()) {
            return out;
        }

        std::vector<std::uint8_t> seen(topo.edgeCount(), 0);
        for (std::size_t f = 0; f < mesh.faces.size(); ++f) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCornerRange(mesh, static_cast<std::uint32_t>(f), first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t k1 = (k + 1) % deg;
                const Corner& c0 = mesh.corners[first + k];
                const Corner& c1 = mesh.corners[first + k1];
                if (c0.vertex == c1.vertex) {
                    continue;
                }
                const auto key = sortedPair(c0.vertex, c1.vertex);
                if (!std::binary_search(pairs.begin(), pairs.end(), key)) {
                    continue;
                }
                const std::uint32_t e = topo.faceEdge(static_cast<std::uint32_t>(f), k);
                if (e == kInvalidIndex || e >= topo.edgeCount()) {
                    continue;
                }
                if (matchedAny) {
                    *matchedAny = true;
                }
                if (topo.edge(e).faces.size() >= 2 && !seen[e]) {
                    seen[e] = 1;
                    out.push_back(e);
                }
            }
        }
        std::sort(out.begin(), out.end());
        return out;
    }

    if (sub.level == 3) {
        if (sub.faces.size() != mesh.faces.size()) {
            return out;
        }
        bool anyFace = false;
        for (const std::uint8_t v : sub.faces) {
            if (v) {
                anyFace = true;
                break;
            }
        }
        if (!anyFace) {
            return out;
        }
        if (matchedAny) {
            *matchedAny = true;
        }
        return collectFaceSelectionBoundaryUvEdges(mesh, topo, sub.faces);
    }

    return out;
}

} // namespace muv
