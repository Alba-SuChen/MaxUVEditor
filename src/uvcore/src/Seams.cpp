#include "muv/Seams.h"

#include "muv/MeshGuard.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace muv {

namespace {

std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b)
{
    const std::uint32_t lo = std::min(a, b);
    const std::uint32_t hi = std::max(a, b);
    return (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
}

void flattenCsr(const std::vector<std::vector<std::uint32_t>>& lists,
                std::vector<std::uint32_t>& start,
                std::vector<std::uint32_t>& data)
{
    start.assign(lists.size() + 1, 0);
    for (std::size_t i = 0; i < lists.size(); ++i) {
        start[i + 1] = start[i] + static_cast<std::uint32_t>(lists[i].size());
    }
    data.clear();
    data.reserve(start.back());
    for (const auto& list : lists) {
        data.insert(data.end(), list.begin(), list.end());
    }
}

Vec3 polygonNormal(const Mesh& mesh, std::uint32_t face)
{
    Vec3 n{};
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return n;
    }
    // Newell 法线（对非平面多边形稳健）。
    for (std::uint32_t k = 0; k < deg; ++k) {
        const Corner& c0 = mesh.corners[first + k];
        const Corner& c1 = mesh.corners[first + (k + 1) % deg];
        if (c0.vertex >= mesh.positions.size() || c1.vertex >= mesh.positions.size()) {
            continue;
        }
        const Vec3& p = mesh.positions[c0.vertex];
        const Vec3& q = mesh.positions[c1.vertex];
        n.x += (p.y - q.y) * (p.z + q.z);
        n.y += (p.z - q.z) * (p.x + q.x);
        n.z += (p.x - q.x) * (p.y + q.y);
    }
    return n;
}

} // namespace

bool faceEdgeUvPair(const Mesh& mesh, std::uint32_t face, std::uint32_t vA, std::uint32_t vB,
                    std::uint32_t& uvA, std::uint32_t& uvB)
{
    if (face >= mesh.faces.size()) {
        return false;
    }
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, face, first, deg)) {
        return false;
    }
    for (std::uint32_t k = 0; k < deg; ++k) {
        const Corner& c0 = mesh.corners[first + k];
        const Corner& c1 = mesh.corners[first + (k + 1) % deg];
        if (c0.vertex == vA && c1.vertex == vB) {
            uvA = c0.uv;
            uvB = c1.uv;
            return true;
        }
        if (c0.vertex == vB && c1.vertex == vA) {
            uvA = c1.uv;
            uvB = c0.uv;
            return true;
        }
    }
    return false;
}

void MeshTopology::clear()
{
    built_ = false;
    vertexCount_ = 0;
    faceCount_ = 0;
    edges_.clear();
    lookup_.clear();
    faceDeg_.clear();
    faceEdgeStart_.clear();
    faceEdgeData_.clear();
    vertexEdgeStart_.clear();
    vertexEdgeData_.clear();
    vertexFaceStart_.clear();
    vertexFaceData_.clear();
}

void MeshTopology::build(const Mesh& mesh)
{
    clear();
    built_ = true;
    vertexCount_ = static_cast<std::uint32_t>(mesh.positions.size());
    faceCount_ = static_cast<std::uint32_t>(mesh.faces.size());
    if (faceCount_ == 0) {
        faceEdgeStart_.assign(1, 0);
        flattenCsr(std::vector<std::vector<std::uint32_t>>(vertexCount_), vertexEdgeStart_, vertexEdgeData_);
        flattenCsr(std::vector<std::vector<std::uint32_t>>(vertexCount_), vertexFaceStart_, vertexFaceData_);
        return;
    }

    faceDeg_.resize(faceCount_);
    faceEdgeStart_.resize(faceCount_ + 1, 0);
    faceEdgeData_.reserve(mesh.corners.size());
    std::unordered_map<std::uint64_t, std::uint32_t> lookup;
    lookup.reserve(mesh.corners.size());

    for (std::uint32_t f = 0; f < faceCount_; ++f) {
        faceEdgeStart_[f] = static_cast<std::uint32_t>(faceEdgeData_.size());
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg) || deg < 3) {
            faceDeg_[f] = 0; // 损坏 / 退化面：不参与 3D 拓扑建边
            continue;
        }
        faceDeg_[f] = deg;
        for (std::uint32_t k = 0; k < deg; ++k) {
            const Corner& c0 = mesh.corners[first + k];
            const Corner& c1 = mesh.corners[first + (k + 1) % deg];
            if (c0.vertex >= vertexCount_ || c1.vertex >= vertexCount_ || c0.vertex == c1.vertex) {
                faceEdgeData_.push_back(kInvalidIndex);
                continue;
            }
            const std::uint64_t key = edgeKey(c0.vertex, c1.vertex);
            auto it = lookup.find(key);
            std::uint32_t e = kInvalidIndex;
            if (it == lookup.end()) {
                e = static_cast<std::uint32_t>(edges_.size());
                MeshEdge edge;
                edge.a = std::min(c0.vertex, c1.vertex);
                edge.b = std::max(c0.vertex, c1.vertex);
                edge.faces.push_back(f);
                edges_.push_back(std::move(edge));
                lookup.emplace(key, e);
            } else {
                e = it->second;
                auto& faces = edges_[e].faces;
                if (std::find(faces.begin(), faces.end(), f) == faces.end()) {
                    faces.push_back(f);
                }
            }
            faceEdgeData_.push_back(e);
        }
    }
    faceEdgeStart_[faceCount_] = static_cast<std::uint32_t>(faceEdgeData_.size());

    lookup_.reserve(lookup.size());
    for (const auto& kv : lookup) {
        lookup_.emplace_back(kv.first, kv.second);
    }
    std::sort(lookup_.begin(), lookup_.end(),
              [](const auto& lhs, const auto& rhs) { return lhs.first < rhs.first; });

    // 顶点邻接 CSR：边按索引升序遍历即已排序；面按升序遍历同样有序（同面重复顶点去重）。
    std::vector<std::vector<std::uint32_t>> vEdges(vertexCount_);
    for (std::uint32_t e = 0; e < edges_.size(); ++e) {
        vEdges[edges_[e].a].push_back(e);
        vEdges[edges_[e].b].push_back(e);
    }
    flattenCsr(vEdges, vertexEdgeStart_, vertexEdgeData_);

    std::vector<std::vector<std::uint32_t>> vFaces(vertexCount_);
    for (std::uint32_t f = 0; f < faceCount_; ++f) {
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCornerRange(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t v = mesh.corners[first + k].vertex;
            if (v >= vertexCount_) {
                continue;
            }
            auto& list = vFaces[v];
            if (list.empty() || list.back() != f) {
                list.push_back(f);
            }
        }
    }
    flattenCsr(vFaces, vertexFaceStart_, vertexFaceData_);
}

std::uint32_t MeshTopology::findEdge(std::uint32_t v0, std::uint32_t v1) const
{
    if (v0 >= vertexCount_ || v1 >= vertexCount_ || v0 == v1) {
        return kInvalidIndex;
    }
    const std::uint64_t key = edgeKey(v0, v1);
    auto it = std::lower_bound(lookup_.begin(), lookup_.end(), key,
                               [](const std::pair<std::uint64_t, std::uint32_t>& item, std::uint64_t k) {
                                   return item.first < k;
                               });
    if (it == lookup_.end() || it->first != key) {
        return kInvalidIndex;
    }
    return it->second;
}

std::uint32_t MeshTopology::faceDegree(std::uint32_t face) const
{
    return face < faceCount_ ? faceDeg_[face] : 0;
}

std::uint32_t MeshTopology::faceEdge(std::uint32_t face, std::uint32_t k) const
{
    if (face >= faceCount_ || k >= faceDeg_[face]) {
        return kInvalidIndex;
    }
    return faceEdgeData_[faceEdgeStart_[face] + k];
}

std::vector<std::uint32_t> MeshTopology::faceEdges(std::uint32_t face) const
{
    std::vector<std::uint32_t> out;
    if (face >= faceCount_) {
        return out;
    }
    out.reserve(faceDeg_[face]);
    for (std::uint32_t k = 0; k < faceDeg_[face]; ++k) {
        const std::uint32_t e = faceEdgeData_[faceEdgeStart_[face] + k];
        if (e != kInvalidIndex) {
            out.push_back(e);
        }
    }
    return out;
}

std::vector<std::uint32_t> MeshTopology::vertexEdges(std::uint32_t v) const
{
    if (v >= vertexCount_) {
        return {};
    }
    return std::vector<std::uint32_t>(vertexEdgeData_.begin() + vertexEdgeStart_[v],
                                      vertexEdgeData_.begin() + vertexEdgeStart_[v + 1]);
}

std::vector<std::uint32_t> MeshTopology::vertexFaces(std::uint32_t v) const
{
    if (v >= vertexCount_) {
        return {};
    }
    return std::vector<std::uint32_t>(vertexFaceData_.begin() + vertexFaceStart_[v],
                                      vertexFaceData_.begin() + vertexFaceStart_[v + 1]);
}

// ---------------------------------------------------------------------------
// SeamSet
// ---------------------------------------------------------------------------

void SeamSet::clear()
{
    surface_.clear();
    seam_.clear();
}

void SeamSet::build(const Mesh& mesh)
{
    surface_.build(mesh);
    seam_.assign(surface_.edgeCount(), 0);
}

void SeamSet::clearSeams()
{
    std::fill(seam_.begin(), seam_.end(), static_cast<std::uint8_t>(0));
}

std::size_t SeamSet::seamCount() const
{
    std::size_t n = 0;
    for (const std::uint8_t v : seam_) {
        n += v ? 1 : 0;
    }
    return n;
}

bool SeamSet::isSeam(std::uint32_t e) const
{
    return e < seam_.size() && seam_[e] != 0;
}

void SeamSet::setSeam(std::uint32_t e, bool on)
{
    if (e < seam_.size()) {
        seam_[e] = on ? 1 : 0;
    }
}

bool SeamSet::toggleSeam(std::uint32_t e)
{
    if (e >= seam_.size()) {
        return false;
    }
    seam_[e] = seam_[e] ? 0 : 1;
    return seam_[e] != 0;
}

std::uint32_t SeamSet::findEdge(std::uint32_t v0, std::uint32_t v1) const
{
    return surface_.findEdge(v0, v1);
}

bool SeamSet::isSeamBetween(std::uint32_t v0, std::uint32_t v1) const
{
    const std::uint32_t e = surface_.findEdge(v0, v1);
    return e != kInvalidIndex && isSeam(e);
}

std::vector<std::uint32_t> SeamSet::seamEdges() const
{
    std::vector<std::uint32_t> out;
    for (std::uint32_t e = 0; e < seam_.size(); ++e) {
        if (seam_[e]) {
            out.push_back(e);
        }
    }
    return out;
}

std::size_t SeamSet::markFromUvBreaks(const Mesh& mesh)
{
    if (!surface_.built()) {
        return 0;
    }
    std::size_t added = 0;
    for (std::uint32_t e = 0; e < surface_.edgeCount(); ++e) {
        const MeshEdge& edge = surface_.edge(e);
        if (edge.faces.size() < 2) {
            continue; // 3D 边界 / 退化边天然是 UV 边界，无需 seam 标记
        }
        std::uint32_t refUvA = kInvalidIndex;
        std::uint32_t refUvB = kInvalidIndex;
        bool broken = false;
        for (const std::uint32_t f : edge.faces) {
            std::uint32_t uvA = kInvalidIndex;
            std::uint32_t uvB = kInvalidIndex;
            if (!faceEdgeUvPair(mesh, f, edge.a, edge.b, uvA, uvB)) {
                broken = true;
                break;
            }
            if (refUvA == kInvalidIndex) {
                refUvA = uvA;
                refUvB = uvB;
            } else if (uvA != refUvA || uvB != refUvB) {
                broken = true;
                break;
            }
        }
        if (broken && e < seam_.size() && !seam_[e]) {
            seam_[e] = 1;
            ++added;
        }
    }
    return added;
}

std::size_t SeamSet::markSharpEdges(const Mesh& mesh, float angleDeg)
{
    if (!surface_.built()) {
        return 0;
    }
    const float clamped = std::max(0.0f, std::min(179.0f, angleDeg));
    const double threshold = std::cos(static_cast<double>(clamped) * 3.14159265358979323846 / 180.0);
    std::size_t added = 0;
    for (std::uint32_t e = 0; e < surface_.edgeCount(); ++e) {
        const MeshEdge& edge = surface_.edge(e);
        if (edge.faces.size() != 2) {
            continue; // 只对常规两面边按二面角判定
        }
        Vec3 n0 = polygonNormal(mesh, edge.faces[0]);
        Vec3 n1 = polygonNormal(mesh, edge.faces[1]);
        const double l0 = std::sqrt(static_cast<double>(n0.x) * n0.x + static_cast<double>(n0.y) * n0.y +
                                    static_cast<double>(n0.z) * n0.z);
        const double l1 = std::sqrt(static_cast<double>(n1.x) * n1.x + static_cast<double>(n1.y) * n1.y +
                                    static_cast<double>(n1.z) * n1.z);
        if (l0 <= 1e-12 || l1 <= 1e-12) {
            continue;
        }
        const double dot = (static_cast<double>(n0.x) * n1.x + static_cast<double>(n0.y) * n1.y +
                            static_cast<double>(n0.z) * n1.z) /
                           (l0 * l1);
        if (dot < threshold && e < seam_.size() && !seam_[e]) {
            seam_[e] = 1;
            ++added;
        }
    }
    return added;
}

std::size_t SeamSet::syncFromUv(const Mesh& mesh, const std::vector<std::uint32_t>& edges)
{
    if (!surface_.built()) {
        return 0;
    }
    std::size_t changed = 0;
    for (const std::uint32_t e : edges) {
        if (e >= surface_.edgeCount() || e >= seam_.size()) {
            continue;
        }
        const MeshEdge& edge = surface_.edge(e);
        bool wantSeam = false;
        if (edge.faces.size() >= 2) {
            std::uint32_t refUvA = kInvalidIndex;
            std::uint32_t refUvB = kInvalidIndex;
            for (const std::uint32_t f : edge.faces) {
                std::uint32_t uvA = kInvalidIndex;
                std::uint32_t uvB = kInvalidIndex;
                if (!faceEdgeUvPair(mesh, f, edge.a, edge.b, uvA, uvB)) {
                    wantSeam = true;
                    break;
                }
                if (refUvA == kInvalidIndex) {
                    refUvA = uvA;
                    refUvB = uvB;
                } else if (uvA != refUvA || uvB != refUvB) {
                    wantSeam = true;
                    break;
                }
            }
        }
        const std::uint8_t want = wantSeam ? 1 : 0;
        if (seam_[e] != want) {
            seam_[e] = want;
            ++changed;
        }
    }
    return changed;
}

std::size_t SeamSet::syncAllFromUv(const Mesh& mesh)
{
    std::vector<std::uint32_t> all(surface_.edgeCount());
    for (std::uint32_t e = 0; e < all.size(); ++e) {
        all[e] = e;
    }
    return syncFromUv(mesh, all);
}

} // namespace muv
