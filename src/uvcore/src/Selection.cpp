#include "muv/Selection.h"

#include <algorithm>
#include <cmath>

namespace muv {

namespace {

std::size_t countOn(const std::vector<std::uint8_t>& mask)
{
    std::size_t n = 0;
    for (const std::uint8_t v : mask) {
        if (v) {
            ++n;
        }
    }
    return n;
}

const std::vector<std::uint8_t>& activeMask(const Selection& sel)
{
    switch (sel.mode) {
    case SelMode::Vertex:
        return sel.verts;
    case SelMode::Edge:
        return sel.edges;
    case SelMode::Face:
    case SelMode::Island:
        return sel.faces;
    }
    return sel.verts;
}

bool faceCorners(const Mesh& mesh, std::uint32_t f, std::uint32_t& first, std::uint32_t& deg)
{
    if (f >= mesh.faces.size()) {
        return false;
    }
    const Face& face = mesh.faces[f];
    if (face.cornerCount < 3 || face.firstCorner >= mesh.corners.size()
        || static_cast<std::uint64_t>(face.firstCorner) + face.cornerCount > mesh.corners.size()) {
        return false;
    }
    first = face.firstCorner;
    deg = face.cornerCount;
    return true;
}

} // namespace

bool Selection::empty() const
{
    return count() == 0;
}

std::size_t Selection::count() const
{
    return countOn(activeMask(*this));
}

void resetSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    sel.verts.assign(mesh.uvs.size(), 0);
    sel.edges.assign(topo.edgeCount(), 0);
    sel.faces.assign(mesh.faces.size(), 0);
}

void clearSelection(Selection& sel)
{
    std::fill(sel.verts.begin(), sel.verts.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.edges.begin(), sel.edges.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(0));
}

void syncSelectionMasks(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    if (sel.verts.size() != mesh.uvs.size() || sel.edges.size() != topo.edgeCount()
        || sel.faces.size() != mesh.faces.size()) {
        resetSelection(mesh, topo, sel);
    }
    const SelMode mode = sel.mode;
    const std::vector<std::uint8_t> active = activeMask(sel);
    std::fill(sel.verts.begin(), sel.verts.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.edges.begin(), sel.edges.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(0));

    switch (mode) {
    case SelMode::Vertex: {
        sel.verts = active;
        if (!mesh.faces.empty() && topo.built() && topo.vertexCount() == sel.verts.size()) {
            for (std::uint32_t i = 0; i < sel.verts.size(); ++i) {
                if (sel.verts[i] && topo.vertexIsland(i) == kInvalidIndex) {
                    sel.verts[i] = 0;
                }
            }
        }
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            const UvEdge& edge = topo.edge(e);
            if (edge.a < sel.verts.size() && edge.b < sel.verts.size() && sel.verts[edge.a] && sel.verts[edge.b]) {
                sel.edges[e] = 1;
            }
        }
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCorners(mesh, f, first, deg)) {
                continue;
            }
            bool all = true;
            for (std::uint32_t k = 0; k < deg && all; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv >= sel.verts.size() || !sel.verts[uv]) {
                    all = false;
                }
            }
            if (all) {
                sel.faces[f] = 1;
            }
        }
        break;
    }
    case SelMode::Edge: {
        sel.edges = active;
        for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
            if (!sel.edges[e]) {
                continue;
            }
            const UvEdge& edge = topo.edge(e);
            if (edge.a < sel.verts.size()) {
                sel.verts[edge.a] = 1;
            }
            if (edge.b < sel.verts.size()) {
                sel.verts[edge.b] = 1;
            }
        }
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            const std::uint32_t deg = topo.faceDegree(f);
            if (deg < 3) {
                continue;
            }
            bool all = true;
            for (std::uint32_t k = 0; k < deg && all; ++k) {
                const std::uint32_t e = topo.faceEdge(f, k);
                if (e == kInvalidIndex || e >= sel.edges.size() || !sel.edges[e]) {
                    all = false;
                }
            }
            if (all) {
                sel.faces[f] = 1;
            }
        }
        break;
    }
    case SelMode::Face:
    case SelMode::Island: {
        sel.faces = active;
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            if (!sel.faces[f]) {
                continue;
            }
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCorners(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < sel.verts.size()) {
                    sel.verts[uv] = 1;
                }
                const std::uint32_t e = topo.faceEdge(f, k);
                if (e != kInvalidIndex && e < sel.edges.size()) {
                    sel.edges[e] = 1;
                }
            }
        }
        break;
    }
    }
}

void convertSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel, SelMode newMode)
{
    if (sel.verts.size() != mesh.uvs.size() || sel.edges.size() != topo.edgeCount()
        || sel.faces.size() != mesh.faces.size()) {
        sel.mode = newMode;
        resetSelection(mesh, topo, sel);
        return;
    }
    if (sel.mode == newMode) {
        syncSelectionMasks(mesh, topo, sel);
        return;
    }

    const SelMode oldMode = sel.mode;
    const std::vector<std::uint8_t> old = activeMask(sel);

    sel.mode = newMode;
    std::fill(sel.verts.begin(), sel.verts.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.edges.begin(), sel.edges.end(), static_cast<std::uint8_t>(0));
    std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(0));

    auto oldVertex = [&](std::uint32_t uv) -> bool {
        return uv < old.size() && old[uv] != 0;
    };
    auto oldEdge = [&](std::uint32_t e) -> bool {
        return e < old.size() && old[e] != 0;
    };
    auto oldFace = [&](std::uint32_t f) -> bool {
        return f < old.size() && old[f] != 0;
    };

    switch (newMode) {
    case SelMode::Vertex: {
        if (oldMode == SelMode::Edge) {
            for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                if (!oldEdge(e)) {
                    continue;
                }
                const UvEdge& edge = topo.edge(e);
                if (edge.a < sel.verts.size()) {
                    sel.verts[edge.a] = 1;
                }
                if (edge.b < sel.verts.size()) {
                    sel.verts[edge.b] = 1;
                }
            }
        } else { // Face / Island → 所选面的全部角
            for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                if (!oldFace(f)) {
                    continue;
                }
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCorners(mesh, f, first, deg)) {
                    continue;
                }
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t uv = mesh.corners[first + k].uv;
                    if (uv < sel.verts.size()) {
                        sel.verts[uv] = 1;
                    }
                }
            }
        }
        break;
    }
    case SelMode::Edge: {
        if (oldMode == SelMode::Vertex) {
            for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                const UvEdge& edge = topo.edge(e);
                if (oldVertex(edge.a) && oldVertex(edge.b)) {
                    sel.edges[e] = 1;
                }
            }
        } else { // Face / Island → 所选面的全部边
            for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                if (!oldFace(f)) {
                    continue;
                }
                const std::uint32_t deg = topo.faceDegree(f);
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t e = topo.faceEdge(f, k);
                    if (e != kInvalidIndex && e < sel.edges.size()) {
                        sel.edges[e] = 1;
                    }
                }
            }
        }
        break;
    }
    case SelMode::Face:
    case SelMode::Island: {
        if (oldMode == SelMode::Vertex) {
            for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                std::uint32_t first = 0;
                std::uint32_t deg = 0;
                if (!faceCorners(mesh, f, first, deg)) {
                    continue;
                }
                bool all = true;
                for (std::uint32_t k = 0; k < deg && all; ++k) {
                    if (!oldVertex(mesh.corners[first + k].uv)) {
                        all = false;
                    }
                }
                if (all) {
                    sel.faces[f] = 1;
                }
            }
        } else { // Edge → 面：面的所有边都选中
            for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                const std::uint32_t deg = topo.faceDegree(f);
                if (deg < 3) {
                    continue;
                }
                bool all = true;
                for (std::uint32_t k = 0; k < deg && all; ++k) {
                    const std::uint32_t e = topo.faceEdge(f, k);
                    if (e == kInvalidIndex || !oldEdge(e)) {
                        all = false;
                    }
                }
                if (all) {
                    sel.faces[f] = 1;
                }
            }
        }
        break;
    }
    }

    syncSelectionMasks(mesh, topo, sel);
}

void selectAll(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    resetSelection(mesh, topo, sel);
    switch (sel.mode) {
    case SelMode::Vertex:
        if (!mesh.faces.empty() && topo.built() && topo.vertexCount() == sel.verts.size()) {
            for (std::uint32_t i = 0; i < sel.verts.size(); ++i) {
                if (topo.vertexIsland(i) != kInvalidIndex) {
                    sel.verts[i] = 1;
                }
            }
        } else {
            std::fill(sel.verts.begin(), sel.verts.end(), static_cast<std::uint8_t>(1));
        }
        break;
    case SelMode::Edge:
        std::fill(sel.edges.begin(), sel.edges.end(), static_cast<std::uint8_t>(1));
        break;
    case SelMode::Face:
    case SelMode::Island:
        std::fill(sel.faces.begin(), sel.faces.end(), static_cast<std::uint8_t>(1));
        break;
    }
    syncSelectionMasks(mesh, topo, sel);
}

void invertSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel)
{
    if (sel.verts.size() != mesh.uvs.size() || sel.edges.size() != topo.edgeCount()
        || sel.faces.size() != mesh.faces.size()) {
        resetSelection(mesh, topo, sel);
        return;
    }
    std::vector<std::uint8_t> active = activeMask(sel);
    for (std::uint8_t& v : active) {
        v = v ? 0 : 1;
    }
    switch (sel.mode) {
    case SelMode::Vertex:
        if (!mesh.faces.empty() && topo.built() && topo.vertexCount() == active.size()) {
            for (std::uint32_t i = 0; i < active.size(); ++i) {
                if (topo.vertexIsland(i) == kInvalidIndex) {
                    active[i] = 0;
                }
            }
        }
        sel.verts = std::move(active);
        break;
    case SelMode::Edge:
        sel.edges = std::move(active);
        break;
    case SelMode::Face:
    case SelMode::Island:
        sel.faces = std::move(active);
        break;
    }
    syncSelectionMasks(mesh, topo, sel);
}

std::vector<std::uint32_t> selectedUvVertices(const Mesh& mesh, const UvTopology& topo, const Selection& sel)
{
    std::vector<std::uint32_t> out;
    if (sel.verts.size() == mesh.uvs.size()) {
        out.reserve(sel.verts.size() / 8 + 1);
        for (std::uint32_t i = 0; i < sel.verts.size(); ++i) {
            if (sel.verts[i]) {
                out.push_back(i);
            }
        }
        if (!out.empty()) {
            return out;
        }
    }
    // 兜底：若调用方直接修改了 edges/faces 掩码而未先调用 syncSelectionMasks，按当前活动模式派生 UV 顶点。
    std::vector<std::uint8_t> mark(mesh.uvs.size(), 0);
    if (sel.mode == SelMode::Edge && topo.built() && sel.edges.size() == topo.edgeCount()) {
        for (std::uint32_t e = 0; e < sel.edges.size(); ++e) {
            if (!sel.edges[e]) {
                continue;
            }
            const UvEdge& edge = topo.edge(e);
            if (edge.a < mark.size()) mark[edge.a] = 1;
            if (edge.b < mark.size()) mark[edge.b] = 1;
        }
    } else if ((sel.mode == SelMode::Face || sel.mode == SelMode::Island)
               && sel.faces.size() == mesh.faces.size()) {
        for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
            if (!sel.faces[f]) {
                continue;
            }
            std::uint32_t first = 0;
            std::uint32_t deg = 0;
            if (!faceCorners(mesh, f, first, deg)) {
                continue;
            }
            for (std::uint32_t k = 0; k < deg; ++k) {
                const std::uint32_t uv = mesh.corners[first + k].uv;
                if (uv < mark.size()) {
                    mark[uv] = 1;
                }
            }
        }
    }
    for (std::uint32_t i = 0; i < mark.size(); ++i) {
        if (mark[i]) {
            out.push_back(i);
        }
    }
    return out;
}

float snapScalar(float value, float step)
{
    if (!(step > 0.0f)) {
        return value;
    }
    return std::round(value / step) * step;
}

Vec2 snappedDelta(const Vec2& pivot, const Vec2& rawDelta, float step)
{
    if (!(step > 0.0f)) {
        return rawDelta;
    }
    Vec2 target{pivot.u + rawDelta.u, pivot.v + rawDelta.v};
    target.u = snapScalar(target.u, step);
    target.v = snapScalar(target.v, step);
    return Vec2{target.u - pivot.u, target.v - pivot.v};
}

bool isWholeShellSelection(const Mesh& mesh,
                           const UvTopology& topo,
                           const std::vector<std::uint32_t>& movingUvs)
{
    if (mesh.uvs.empty() || movingUvs.empty() || !topo.built() || topo.islandCount() == 0) {
        return false;
    }
    std::vector<std::uint8_t> isMoving(mesh.uvs.size(), 0);
    std::size_t movingCount = 0;
    for (const std::uint32_t uv : movingUvs) {
        if (uv < isMoving.size() && !isMoving[uv]) {
            isMoving[uv] = 1;
            ++movingCount;
        }
    }
    if (movingCount == 0) {
        return false;
    }

    const std::size_t islCount = topo.islandCount();
    std::vector<std::uint8_t> islHasMoving(islCount, 0);
    std::vector<std::uint8_t> islHasUnselected(islCount, 0);
    std::vector<std::uint8_t> coveredByWholeShell(mesh.uvs.size(), 0);

    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl == kInvalidIndex || isl >= islCount) {
            continue;
        }
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCorners(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[first + k].uv;
            if (uv >= isMoving.size()) {
                continue;
            }
            if (isMoving[uv]) {
                islHasMoving[isl] = 1;
            } else {
                islHasUnselected[isl] = 1;
            }
        }
    }

    bool anyWhole = false;
    for (std::uint32_t f = 0; f < static_cast<std::uint32_t>(mesh.faces.size()); ++f) {
        const std::uint32_t isl = topo.faceIsland(f);
        if (isl == kInvalidIndex || isl >= islCount) {
            continue;
        }
        if (!islHasMoving[isl] || islHasUnselected[isl]) {
            continue;
        }
        anyWhole = true;
        std::uint32_t first = 0;
        std::uint32_t deg = 0;
        if (!faceCorners(mesh, f, first, deg)) {
            continue;
        }
        for (std::uint32_t k = 0; k < deg; ++k) {
            const std::uint32_t uv = mesh.corners[first + k].uv;
            if (uv < coveredByWholeShell.size()) {
                coveredByWholeShell[uv] = 1;
            }
        }
    }
    if (!anyWhole) {
        return false;
    }
    for (const std::uint32_t uv : movingUvs) {
        if (uv < coveredByWholeShell.size() && !coveredByWholeShell[uv]) {
            return false;
        }
    }
    return true;
}

SnapResult computeSnapDelta(const Mesh& mesh,
                            const UvTopology& topo,
                            const std::vector<std::uint32_t>& movingUvs,
                            const Vec2& pivot,
                            const Vec2& rawDelta,
                            const SnapOptions& options)
{
    SnapResult res;
    Vec2 raw = rawDelta;
    if (options.lockU) {
        raw.v = 0.0f;
    } else if (options.lockV) {
        raw.u = 0.0f;
    }
    res.delta = raw;
    res.snappedPoint = Vec2{pivot.u + raw.u, pivot.v + raw.v};
    if (options.targets == SnapNone) {
        return res;
    }

    const std::vector<Vec2>& srcUvs =
        (options.baseUvs && options.baseUvs->size() == mesh.uvs.size()) ? *options.baseUvs : mesh.uvs;

    // 面模式下启用吸附时，自动同时比较候选顶点与候选边，谁更近就吸附到谁。
    std::uint32_t geomMask = options.targets & (SnapVertex | SnapEdge | SnapFace);
    if (options.selMode == SelMode::Face) {
        geomMask |= (SnapVertex | SnapEdge);
    }

    if (geomMask != 0 && !mesh.uvs.empty()) {
        std::vector<std::uint8_t> isMoving(mesh.uvs.size(), 0);
        for (const std::uint32_t uv : movingUvs) {
            if (uv < isMoving.size()) {
                isMoving[uv] = 1;
            }
        }

        // 收集待探测的基准锚点（anchor）：
        // - 常规模式：使用参考点（若提供）或 pivot；
        // - 整壳刚体吸附（rigidShellSnap）：额外探测壳内顶点（大壳抽样边界/近光标点，上限 256），
        //   找出全局最近匹配后统一返回单一平移增量 delta = bestTarget - matchedAnchor，保证整壳刚体不形变。
        std::vector<Vec2> anchors;
        const Vec2 primaryAnchor = options.hasReferencePoint ? options.referencePoint : pivot;
        anchors.push_back(primaryAnchor);
        if (options.hasReferencePoint
            && (std::fabs(pivot.u - primaryAnchor.u) > 1e-6f || std::fabs(pivot.v - primaryAnchor.v) > 1e-6f)) {
            anchors.push_back(pivot);
        }
        if (options.rigidShellSnap && !movingUvs.empty()) {
            constexpr std::size_t kMaxShellAnchors = 256;
            if (movingUvs.size() <= kMaxShellAnchors) {
                anchors.reserve(anchors.size() + movingUvs.size());
                for (const std::uint32_t uv : movingUvs) {
                    if (uv < srcUvs.size() && std::isfinite(srcUvs[uv].u) && std::isfinite(srcUvs[uv].v)) {
                        anchors.push_back(srcUvs[uv]);
                    }
                }
            } else {
                // 大壳优先收集边界点（按到主参考点距离排序取前 kMaxShellAnchors 个）。
                std::vector<std::uint32_t> candVerts;
                if (topo.built()) {
                    std::vector<std::uint8_t> added(mesh.uvs.size(), 0);
                    for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                        const UvEdge& edge = topo.edge(e);
                        if (!edge.boundary()) {
                            continue;
                        }
                        if (edge.a < isMoving.size() && isMoving[edge.a] && !added[edge.a]) {
                            added[edge.a] = 1;
                            candVerts.push_back(edge.a);
                        }
                        if (edge.b < isMoving.size() && isMoving[edge.b] && !added[edge.b]) {
                            added[edge.b] = 1;
                            candVerts.push_back(edge.b);
                        }
                    }
                }
                if (candVerts.empty()) {
                    candVerts = movingUvs;
                }
                if (candVerts.size() > kMaxShellAnchors) {
                    std::nth_element(candVerts.begin(),
                                     candVerts.begin() + static_cast<std::ptrdiff_t>(kMaxShellAnchors),
                                     candVerts.end(),
                                     [&](std::uint32_t a, std::uint32_t b) {
                                         const float daU = srcUvs[a].u - primaryAnchor.u;
                                         const float daV = srcUvs[a].v - primaryAnchor.v;
                                         const float dbU = srcUvs[b].u - primaryAnchor.u;
                                         const float dbV = srcUvs[b].v - primaryAnchor.v;
                                         return daU * daU + daV * daV < dbU * dbU + dbV * dbV;
                                     });
                    candVerts.resize(kMaxShellAnchors);
                }
                anchors.reserve(anchors.size() + candVerts.size());
                for (const std::uint32_t uv : candVerts) {
                    if (uv < srcUvs.size() && std::isfinite(srcUvs[uv].u) && std::isfinite(srcUvs[uv].v)) {
                        anchors.push_back(srcUvs[uv]);
                    }
                }
            }
        }

        const float maxDist = std::max(options.maxDistance, 1e-6f);
        const float maxDistSq = maxDist * maxDist;
        float bestDistSq = maxDistSq;
        bool found = false;
        Vec2 bestAnchor = primaryAnchor;
        Vec2 bestPt = Vec2{primaryAnchor.u + raw.u, primaryAnchor.v + raw.v};
        std::uint32_t bestTarget = SnapNone;

        auto considerForAnchor = [&](const Vec2& anchor, const Vec2& probe, const Vec2& cand,
                                     std::uint32_t targetKind, float bias) {
            if (!std::isfinite(cand.u) || !std::isfinite(cand.v)) {
                return;
            }
            const float du = cand.u - probe.u;
            const float dv = cand.v - probe.v;
            const float dSq = du * du + dv * dv;
            if (dSq <= maxDistSq && (!found || dSq + bias < bestDistSq)) {
                found = true;
                bestDistSq = dSq;
                bestAnchor = anchor;
                bestPt = cand;
                bestTarget = targetKind;
            }
        };

        for (const Vec2& anchor : anchors) {
            const Vec2 probe{anchor.u + raw.u, anchor.v + raw.v};

            if (geomMask & SnapVertex) {
                for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
                    if (isMoving[i]) {
                        continue;
                    }
                    considerForAnchor(anchor, probe, mesh.uvs[i], SnapVertex, 0.0f);
                }
            }

            if ((geomMask & SnapEdge) && topo.built()) {
                for (std::uint32_t e = 0; e < topo.edgeCount(); ++e) {
                    const UvEdge& edge = topo.edge(e);
                    if (edge.a >= mesh.uvs.size() || edge.b >= mesh.uvs.size()) {
                        continue;
                    }
                    if (isMoving[edge.a] || isMoving[edge.b]) {
                        continue;
                    }
                    const Vec2& a = mesh.uvs[edge.a];
                    const Vec2& b = mesh.uvs[edge.b];
                    const float abU = b.u - a.u;
                    const float abV = b.v - a.v;
                    const float lenSq = abU * abU + abV * abV;
                    float t = 0.0f;
                    if (lenSq > 1e-12f) {
                        t = ((probe.u - a.u) * abU + (probe.v - a.v) * abV) / lenSq;
                        t = std::max(0.0f, std::min(1.0f, t));
                    }
                    const Vec2 proj{a.u + abU * t, a.v + abV * t};
                    considerForAnchor(anchor, probe, proj, SnapEdge, 1e-9f);
                }
            }

            if (geomMask & SnapFace) {
                for (std::uint32_t f = 0; f < mesh.faces.size(); ++f) {
                    std::uint32_t first = 0;
                    std::uint32_t deg = 0;
                    if (!faceCorners(mesh, f, first, deg)) {
                        continue;
                    }
                    bool touchesMoving = false;
                    double sumU = 0.0;
                    double sumV = 0.0;
                    for (std::uint32_t k = 0; k < deg; ++k) {
                        const std::uint32_t uv = mesh.corners[first + k].uv;
                        if (uv >= mesh.uvs.size() || isMoving[uv]) {
                            touchesMoving = true;
                            break;
                        }
                        sumU += mesh.uvs[uv].u;
                        sumV += mesh.uvs[uv].v;
                    }
                    if (touchesMoving) {
                        continue;
                    }
                    const Vec2 center{static_cast<float>(sumU / deg), static_cast<float>(sumV / deg)};
                    considerForAnchor(anchor, probe, center, SnapFace, 2e-9f);
                }
            }
        }

        if (found) {
            Vec2 d{bestPt.u - bestAnchor.u, bestPt.v - bestAnchor.v};
            if (options.lockU) {
                d.v = 0.0f;
            } else if (options.lockV) {
                d.u = 0.0f;
            }
            res.delta = d;
            res.snappedPoint = Vec2{bestAnchor.u + d.u, bestAnchor.v + d.v};
            res.hitTarget = bestTarget;
            res.snapped = true;
            return res;
        }
    }

    // 未命中几何目标时，回退到像素或网格离散步长吸附。
    float step = 0.0f;
    std::uint32_t targetKind = SnapNone;
    if ((options.targets & SnapPixel) && options.pixelStep > 0.0f) {
        step = options.pixelStep;
        targetKind = SnapPixel;
    } else if ((options.targets & SnapGrid) && options.gridStep > 0.0f) {
        step = options.gridStep;
        targetKind = SnapGrid;
    }
    if (step > 0.0f) {
        Vec2 d = raw;
        if (options.lockU) {
            d.u = snapScalar(pivot.u + raw.u, step) - pivot.u;
            d.v = 0.0f;
        } else if (options.lockV) {
            d.u = 0.0f;
            d.v = snapScalar(pivot.v + raw.v, step) - pivot.v;
        } else {
            d = snappedDelta(pivot, raw, step);
        }
        res.delta = d;
        res.snappedPoint = Vec2{pivot.u + d.u, pivot.v + d.v};
        res.hitTarget = targetKind;
        res.snapped = true;
    }
    return res;
}

} // namespace muv
