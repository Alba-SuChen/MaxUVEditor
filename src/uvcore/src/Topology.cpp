#include "muv/Topology.h"

#include <algorithm>
#include <unordered_map>

namespace muv {

namespace {

std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b)
{
    const std::uint32_t lo = a < b ? a : b;
    const std::uint32_t hi = a < b ? b : a;
    return (static_cast<std::uint64_t>(lo) << 32) | static_cast<std::uint64_t>(hi);
}

std::uint32_t findRoot(std::vector<std::uint32_t>& parent, std::uint32_t x)
{
    while (parent[x] != x) {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    return x;
}

void unite(std::vector<std::uint32_t>& parent, std::uint32_t a, std::uint32_t b)
{
    const std::uint32_t ra = findRoot(parent, a);
    const std::uint32_t rb = findRoot(parent, b);
    if (ra != rb) {
        parent[rb] = ra;
    }
}

void buildCsr(const std::vector<std::vector<std::uint32_t>>& lists,
              std::vector<std::uint32_t>& start,
              std::vector<std::uint32_t>& data)
{
    start.assign(lists.size() + 1, 0);
    std::size_t total = 0;
    for (const auto& l : lists) {
        total += l.size();
    }
    data.clear();
    data.reserve(total);
    for (std::size_t i = 0; i < lists.size(); ++i) {
        start[i] = static_cast<std::uint32_t>(data.size());
        data.insert(data.end(), lists[i].begin(), lists[i].end());
    }
    start[lists.size()] = static_cast<std::uint32_t>(data.size());
}

} // namespace

void UvTopology::clear()
{
    built_ = false;
    vertexCount_ = 0;
    faceCount_ = 0;
    islandCount_ = 0;
    edgeList_.clear();
    faceDeg_.clear();
    faceEdgeStart_.clear();
    faceEdgeData_.clear();
    faceIsland_.clear();
    vertexIsland_.clear();
    vertexEdgeStart_.clear();
    vertexEdgeData_.clear();
    vertexFaceStart_.clear();
    vertexFaceData_.clear();
}

void UvTopology::build(const Mesh& mesh)
{
    clear();
    built_ = true;
    vertexCount_ = static_cast<std::uint32_t>(mesh.uvs.size());
    faceCount_ = static_cast<std::uint32_t>(mesh.faces.size());
    vertexIsland_.assign(vertexCount_, kInvalidIndex);
    faceIsland_.assign(faceCount_, kInvalidIndex);

    std::vector<std::vector<std::uint32_t>> vFaces(vertexCount_);
    std::vector<std::vector<std::uint32_t>> vEdges(vertexCount_);

    std::unordered_map<std::uint64_t, std::uint32_t> edgeMap;
    edgeMap.reserve(mesh.corners.size());
    faceDeg_.resize(faceCount_, 0);
    faceEdgeStart_.resize(faceCount_ + 1, 0);
    faceEdgeData_.reserve(mesh.corners.size());

    for (std::uint32_t f = 0; f < faceCount_; ++f) {
        faceEdgeStart_[f] = static_cast<std::uint32_t>(faceEdgeData_.size());
        const Face& face = mesh.faces[f];
        const std::uint32_t deg = face.cornerCount;
        const bool cornersOk = deg >= 3 && face.firstCorner < mesh.corners.size()
                               && static_cast<std::uint64_t>(face.firstCorner) + deg <=
                                      static_cast<std::uint64_t>(mesh.corners.size());
        if (!cornersOk) {
            // 损坏面（角区间越界 / deg 异常）：不分配边表项，faceDegree=0，所有访问安全返回无效索引。
            faceDeg_[f] = 0;
            continue;
        }
        faceDeg_[f] = deg;

        // 顶点 → 相邻面（每个角一次；同一面内重复 UV 角只记一次）
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[face.firstCorner + k].uv;
            if (uv >= vertexCount_) {
                continue;
            }
            auto& list = vFaces[uv];
            if (list.empty() || list.back() != f) {
                list.push_back(f);
            }
        }

        // 面边：角 k → 角 (k+1)%deg
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t u0 = mesh.corners[face.firstCorner + k].uv;
            const std::uint32_t u1 = mesh.corners[face.firstCorner + (k + 1) % deg].uv;
            if (deg < 3 || u0 >= vertexCount_ || u1 >= vertexCount_ || u0 == u1) {
                faceEdgeData_.push_back(kInvalidIndex);
                continue;
            }
            const std::uint64_t key = edgeKey(u0, u1);
            auto it = edgeMap.find(key);
            std::uint32_t eid = kInvalidIndex;
            if (it == edgeMap.end()) {
                eid = static_cast<std::uint32_t>(edgeList_.size());
                edgeMap.emplace(key, eid);
                UvEdge e;
                e.a = std::min(u0, u1);
                e.b = std::max(u0, u1);
                edgeList_.push_back(std::move(e));
                vEdges[e.a].push_back(eid);
                vEdges[e.b].push_back(eid);
            } else {
                eid = it->second;
            }
            auto& faces = edgeList_[eid].faces;
            if (faces.empty() || faces.back() != f) {
                faces.push_back(f);
            }
            faceEdgeData_.push_back(eid);
        }
    }
    faceEdgeStart_[faceCount_] = static_cast<std::uint32_t>(faceEdgeData_.size());

    // UV 孤岛：通过共享 UV 边的面做并查集
    if (faceCount_ > 0) {
        std::vector<std::uint32_t> parent(faceCount_);
        for (std::uint32_t i = 0; i < faceCount_; ++i) {
            parent[i] = i;
        }
        for (const UvEdge& e : edgeList_) {
            for (std::size_t i = 1; i < e.faces.size(); ++i) {
                unite(parent, e.faces[0], e.faces[i]);
            }
        }
        std::vector<std::uint32_t> rootId(faceCount_, kInvalidIndex);
        std::uint32_t nextId = 0;
        for (std::uint32_t f = 0; f < faceCount_; ++f) {
            const std::uint32_t r = findRoot(parent, f);
            if (rootId[r] == kInvalidIndex) {
                rootId[r] = nextId++;
            }
            faceIsland_[f] = rootId[r];
        }
        islandCount_ = nextId;
    }

    for (std::uint32_t uv = 0; uv < vertexCount_; ++uv) {
        if (!vFaces[uv].empty()) {
            vertexIsland_[uv] = faceIsland_[vFaces[uv].front()];
        }
    }

    buildCsr(vFaces, vertexFaceStart_, vertexFaceData_);
    buildCsr(vEdges, vertexEdgeStart_, vertexEdgeData_);
}

std::uint32_t UvTopology::findEdge(std::uint32_t uvA, std::uint32_t uvB) const
{
    if (uvA == uvB || uvA >= vertexCount_ || uvB >= vertexCount_) {
        return kInvalidIndex;
    }
    const std::uint32_t lo = std::min(uvA, uvB);
    const std::uint32_t hi = std::max(uvA, uvB);
    auto it = vertexEdgeData_.begin() + vertexEdgeStart_[lo];
    const auto end = vertexEdgeData_.begin() + vertexEdgeStart_[lo + 1];
    for (; it != end; ++it) {
        const std::uint32_t e = *it;
        if (e < edgeList_.size() && edgeList_[e].b == hi) {
            return e;
        }
    }
    return kInvalidIndex;
}

std::uint32_t UvTopology::faceDegree(std::uint32_t face) const
{
    return face < faceDeg_.size() ? faceDeg_[face] : 0;
}

std::uint32_t UvTopology::faceEdge(std::uint32_t face, std::uint32_t k) const
{
    if (face >= faceDeg_.size() || k >= faceDeg_[face]) {
        return kInvalidIndex;
    }
    const std::uint32_t idx = faceEdgeStart_[face] + k;
    return idx < faceEdgeData_.size() ? faceEdgeData_[idx] : kInvalidIndex;
}

std::uint32_t UvTopology::faceIsland(std::uint32_t face) const
{
    return face < faceIsland_.size() ? faceIsland_[face] : kInvalidIndex;
}

std::uint32_t UvTopology::vertexIsland(std::uint32_t uv) const
{
    return uv < vertexIsland_.size() ? vertexIsland_[uv] : kInvalidIndex;
}

std::vector<std::uint32_t> UvTopology::vertexEdges(std::uint32_t uv) const
{
    if (vertexEdgeStart_.empty() || uv >= vertexCount_ ||
        static_cast<std::size_t>(uv) + 1 >= vertexEdgeStart_.size()) {
        return {};
    }
    return std::vector<std::uint32_t>(vertexEdgeData_.begin() + vertexEdgeStart_[uv],
                                      vertexEdgeData_.begin() + vertexEdgeStart_[uv + 1]);
}

std::vector<std::uint32_t> UvTopology::vertexFaces(std::uint32_t uv) const
{
    if (vertexFaceStart_.empty() || uv >= vertexCount_ ||
        static_cast<std::size_t>(uv) + 1 >= vertexFaceStart_.size()) {
        return {};
    }
    return std::vector<std::uint32_t>(vertexFaceData_.begin() + vertexFaceStart_[uv],
                                      vertexFaceData_.begin() + vertexFaceStart_[uv + 1]);
}

std::vector<std::uint32_t> UvTopology::islandFaces(std::uint32_t seedFace) const
{
    std::vector<std::uint32_t> out;
    if (seedFace >= faceIsland_.size()) {
        return out;
    }
    const std::uint32_t island = faceIsland_[seedFace];
    for (std::uint32_t f = 0; f < faceCount_; ++f) {
        if (faceIsland_[f] == island) {
            out.push_back(f);
        }
    }
    return out;
}

namespace {

int faceEdgePosition(const UvTopology& topo, std::uint32_t face, std::uint32_t edge)
{
    const std::uint32_t deg = topo.faceDegree(face);
    for (std::uint32_t k = 0; k < deg; ++k) {
        if (topo.faceEdge(face, k) == edge) {
            return static_cast<int>(k);
        }
    }
    return -1;
}

std::uint32_t otherFace(const UvTopology& topo, std::uint32_t edge, std::uint32_t notFace)
{
    if (edge >= topo.edgeCount()) {
        return kInvalidIndex;
    }
    for (const std::uint32_t f : topo.edge(edge).faces) {
        if (f != notFace) {
            return f;
        }
    }
    return kInvalidIndex;
}

bool edgeHasFace(const UvTopology& topo, std::uint32_t edge, std::uint32_t face)
{
    if (edge >= topo.edgeCount()) {
        return false;
    }
    const auto& faces = topo.edge(edge).faces;
    return std::find(faces.begin(), faces.end(), face) != faces.end();
}

/// 沿当前边 curEdge 经由端点 viaVertex 向下一条循环边推进；遇边界/接缝、非四边形、极点或拓扑歧义返回 kInvalidIndex。
std::uint32_t advanceEdgeLoop(const UvTopology& topo, std::uint32_t curEdge, std::uint32_t viaVertex)
{
    if (curEdge >= topo.edgeCount()) {
        return kInvalidIndex;
    }
    const UvEdge& cur = topo.edge(curEdge);
    if (cur.a != viaVertex && cur.b != viaVertex) {
        return kInvalidIndex;
    }

    const std::vector<std::uint32_t> vEdges = topo.vertexEdges(viaVertex);
    const std::vector<std::uint32_t> vFaces = topo.vertexFaces(viaVertex);

    if (cur.faces.size() == 2) {
        // 内部边：要求 viaVertex 为规则 4 度内部四边形顶点（4 边、4 四边形、全部为 2 面流形内部边）。
        if (vEdges.size() != 4 || vFaces.size() != 4) {
            return kInvalidIndex;
        }
        for (const std::uint32_t f : vFaces) {
            if (topo.faceDegree(f) != 4) {
                return kInvalidIndex;
            }
        }
        for (const std::uint32_t e : vEdges) {
            if (e >= topo.edgeCount() || topo.edge(e).faces.size() != 2) {
                return kInvalidIndex;
            }
        }
        const std::uint32_t f0 = cur.faces[0];
        const std::uint32_t f1 = cur.faces[1];
        std::uint32_t candidate = kInvalidIndex;
        int count = 0;
        for (const std::uint32_t e : vEdges) {
            if (e == curEdge) {
                continue;
            }
            if (!edgeHasFace(topo, e, f0) && !edgeHasFace(topo, e, f1)) {
                candidate = e;
                ++count;
            }
        }
        return count == 1 ? candidate : kInvalidIndex;
    }

    if (cur.faces.size() == 1) {
        // 边界边：沿同侧开放边界经由“3 边 2 四边形”直线边界顶点继续；遇角点（2 边 1 面）、非四边形或边界极点自然停止。
        if (vEdges.size() != 3 || vFaces.size() != 2) {
            return kInvalidIndex;
        }
        for (const std::uint32_t f : vFaces) {
            if (topo.faceDegree(f) != 4) {
                return kInvalidIndex;
            }
        }
        const std::uint32_t f0 = cur.faces[0];
        std::uint32_t boundaryNext = kInvalidIndex;
        int boundaryCount = 0;
        int interiorCount = 0;
        for (const std::uint32_t e : vEdges) {
            if (e == curEdge || e >= topo.edgeCount()) {
                continue;
            }
            const std::size_t fc = topo.edge(e).faces.size();
            if (fc == 1 && !edgeHasFace(topo, e, f0)) {
                boundaryNext = e;
                ++boundaryCount;
            } else if (fc == 2 && edgeHasFace(topo, e, f0)) {
                ++interiorCount;
            }
        }
        return (boundaryCount == 1 && interiorCount == 1) ? boundaryNext : kInvalidIndex;
    }

    return kInvalidIndex;
}

} // namespace

std::vector<std::uint32_t> edgeLoop(const UvTopology& topo, std::uint32_t seedEdge)
{
    std::vector<std::uint32_t> out;
    if (seedEdge >= topo.edgeCount()) {
        return out;
    }
    std::vector<std::uint8_t> seen(topo.edgeCount(), 0);
    seen[seedEdge] = 1;
    out.push_back(seedEdge);

    const std::size_t seedFaces = topo.edge(seedEdge).faces.size();
    if (seedFaces != 1 && seedFaces != 2) {
        return out;
    }

    // 从种子边的两个 UV 端点分别沿四边形直行方向双向延伸，遇边界/接缝、非四边形、极点或已访问边（闭合环）自然停止。
    const std::uint32_t endpoints[2] = {topo.edge(seedEdge).a, topo.edge(seedEdge).b};
    for (const std::uint32_t startVert : endpoints) {
        std::uint32_t cur = seedEdge;
        std::uint32_t vert = startVert;
        for (std::size_t guard = 0; guard < topo.edgeCount(); ++guard) {
            const std::uint32_t next = advanceEdgeLoop(topo, cur, vert);
            if (next == kInvalidIndex || seen[next]) {
                break;
            }
            seen[next] = 1;
            out.push_back(next);
            const UvEdge& ne = topo.edge(next);
            vert = (ne.a == vert) ? ne.b : ne.a;
            cur = next;
        }
    }
    return out;
}

std::vector<std::uint32_t> edgeRing(const UvTopology& topo, std::uint32_t seedEdge)
{
    std::vector<std::uint32_t> out;
    if (seedEdge >= topo.edgeCount()) {
        return out;
    }
    std::vector<std::uint8_t> seen(topo.edgeCount(), 0);
    seen[seedEdge] = 1;
    out.push_back(seedEdge);

    // 平行边环（Max 的 Ring）：在面内取种子边的“对边”（偶数边数面中相隔 deg/2 的边），
    // 跨到对边的另一侧面重复，得到一串相互平行、跨面相邻的边。
    // 例：平面网格上的水平边 → 该列向下/向上堆叠的水平边；立方体竖边 → 4 条竖直边。
    const std::vector<std::uint32_t> startFaces = topo.edge(seedEdge).faces;
    for (const std::uint32_t startFace : startFaces) {
        std::uint32_t cur = seedEdge;
        std::uint32_t face = startFace;
        for (int guard = 0; guard < static_cast<int>(topo.edgeCount()) + 1; ++guard) {
            const std::uint32_t deg = topo.faceDegree(face);
            if (deg < 4 || (deg % 2) != 0) {
                break;
            }
            const int pos = faceEdgePosition(topo, face, cur);
            if (pos < 0) {
                break;
            }
            const std::uint32_t next = topo.faceEdge(face, (static_cast<std::uint32_t>(pos) + deg / 2) % deg);
            if (next == kInvalidIndex || next == cur || seen[next]) {
                break;
            }
            seen[next] = 1;
            out.push_back(next);
            const std::uint32_t nextFace = otherFace(topo, next, face);
            if (nextFace == kInvalidIndex) {
                break;
            }
            cur = next;
            face = nextFace;
        }
    }
    return out;
}

} // namespace muv
