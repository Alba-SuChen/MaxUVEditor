#include "muv/Picking.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace muv {

namespace {

constexpr float kEps = 1e-9f;

bool faceCornerRange(const Mesh& mesh, std::uint32_t f, std::uint32_t& first, std::uint32_t& deg)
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

bool uvOf(const Mesh& mesh, std::uint32_t uvIndex, Vec2& out)
{
    if (uvIndex >= mesh.uvs.size()) {
        return false;
    }
    out = mesh.uvs[uvIndex];
    return true;
}

Rect2 faceBounds(const Mesh& mesh, std::uint32_t f)
{
    Rect2 r;
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, f, first, deg)) {
        return r;
    }
    for (std::uint32_t k = 0; k < deg; ++k) {
        Vec2 t;
        if (uvOf(mesh, mesh.corners[first + k].uv, t)) {
            r.expand(t);
        }
    }
    return r;
}

bool pointInTriangle(const Vec2& p, const Vec2& a, const Vec2& b, const Vec2& c)
{
    auto cross = [](const Vec2& o, const Vec2& x, const Vec2& y) {
        return (x.u - o.u) * (y.v - o.v) - (x.v - o.v) * (y.u - o.u);
    };
    const float d1 = cross(a, b, p);
    const float d2 = cross(b, c, p);
    const float d3 = cross(c, a, p);
    const bool hasNeg = (d1 < -kEps) || (d2 < -kEps) || (d3 < -kEps);
    const bool hasPos = (d1 > kEps) || (d2 > kEps) || (d3 > kEps);
    return !(hasNeg && hasPos);
}

bool pointInRect(const Rect2& r, const Vec2& p)
{
    return p.u >= r.min.u && p.u <= r.max.u && p.v >= r.min.v && p.v <= r.max.v;
}

/// 线段与矩形是否相交（含端点落在矩形内、穿过矩形、退化线段在矩形内）：Liang–Barsky 裁剪。
bool segmentIntersectsRect(const Vec2& a, const Vec2& b, const Rect2& r)
{
    if (pointInRect(r, a) || pointInRect(r, b)) {
        return true;
    }
    const float dx = b.u - a.u;
    const float dy = b.v - a.v;
    // 线段 AABB 与矩形不相交快速剔除
    if (std::max(a.u, b.u) < r.min.u || std::min(a.u, b.u) > r.max.u || std::max(a.v, b.v) < r.min.v
        || std::min(a.v, b.v) > r.max.v) {
        return false;
    }
    float t0 = 0.0f;
    float t1 = 1.0f;
    const float p[4] = {-dx, dx, -dy, dy};
    const float q[4] = {a.u - r.min.u, r.max.u - a.u, a.v - r.min.v, r.max.v - a.v};
    for (int i = 0; i < 4; ++i) {
        if (std::fabs(p[i]) < 1e-12f) {
            if (q[i] < 0.0f) {
                return false;
            }
            continue;
        }
        const float t = q[i] / p[i];
        if (p[i] < 0.0f) {
            if (t > t1) {
                return false;
            }
            if (t > t0) {
                t0 = t;
            }
        } else {
            if (t < t0) {
                return false;
            }
            if (t < t1) {
                t1 = t;
            }
        }
    }
    return t0 <= t1;
}

/// 面（按扇形三角化后的 UV 多边形）与矩形是否部分重叠：
/// 任一顶点在矩形内、任一边与矩形相交、或矩形任一角落在面内。
bool faceIntersectsRect(const Mesh& mesh, std::uint32_t f, const Rect2& r)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, f, first, deg)) {
        return false;
    }
    std::vector<Vec2> poly;
    poly.reserve(deg);
    for (std::uint32_t k = 0; k < deg; ++k) {
        Vec2 t;
        if (!uvOf(mesh, mesh.corners[first + k].uv, t)) {
            continue;
        }
        poly.push_back(t);
    }
    if (poly.empty()) {
        return false;
    }
    Rect2 fb;
    for (const Vec2& t : poly) {
        fb.expand(t);
        if (pointInRect(r, t)) {
            return true;
        }
    }
    if (fb.max.u < r.min.u || fb.min.u > r.max.u || fb.max.v < r.min.v || fb.min.v > r.max.v) {
        return false;
    }
    for (std::size_t i = 0; i < poly.size(); ++i) {
        const Vec2& a = poly[i];
        const Vec2& b = poly[(i + 1) % poly.size()];
        if (segmentIntersectsRect(a, b, r)) {
            return true;
        }
    }
    // 矩形完全落在面内部（无顶点 / 边相交）：任取矩形中心与角点判断多边形覆盖
    const Vec2 probe[5] = {{(r.min.u + r.max.u) * 0.5f, (r.min.v + r.max.v) * 0.5f},
                           r.min,
                           Vec2{r.max.u, r.min.v},
                           r.max,
                           Vec2{r.min.u, r.max.v}};
    for (const Vec2& p : probe) {
        for (std::size_t k = 1; k + 1 < poly.size(); ++k) {
            if (pointInTriangle(p, poly[0], poly[k], poly[k + 1])) {
                return true;
            }
        }
    }
    return false;
}

} // namespace

float pointSegmentDistance(const Vec2& p, const Vec2& a, const Vec2& b, float* tOut)
{
    const float dx = b.u - a.u;
    const float dy = b.v - a.v;
    const float len2 = dx * dx + dy * dy;
    float t = 0.0f;
    if (len2 > 1e-24f) {
        t = ((p.u - a.u) * dx + (p.v - a.v) * dy) / len2;
        t = std::clamp(t, 0.0f, 1.0f);
    }
    if (tOut) {
        *tOut = t;
    }
    const float qx = a.u + dx * t;
    const float qy = a.v + dy * t;
    return std::sqrt((p.u - qx) * (p.u - qx) + (p.v - qy) * (p.v - qy));
}

bool pointInPolygonFan(const Mesh& mesh, std::uint32_t faceIndex, const Vec2& p)
{
    std::uint32_t first = 0;
    std::uint32_t deg = 0;
    if (!faceCornerRange(mesh, faceIndex, first, deg)) {
        return false;
    }
    Vec2 p0;
    if (!uvOf(mesh, mesh.corners[first].uv, p0)) {
        return false;
    }
    for (std::uint32_t k = 1; k + 1 < deg; ++k) {
        Vec2 b;
        Vec2 c;
        if (!uvOf(mesh, mesh.corners[first + k].uv, b) || !uvOf(mesh, mesh.corners[first + k + 1].uv, c)) {
            continue;
        }
        if (pointInTriangle(p, p0, b, c)) {
            return true;
        }
    }
    return false;
}

void PickIndex::clear()
{
    built_ = false;
    res_ = 0;
    bounds_ = Rect2{};
    cellW_ = 1.0f;
    cellH_ = 1.0f;
    cellFaceStart_.clear();
    cellFaceData_.clear();
    cellVertStart_.clear();
    cellVertData_.clear();
}

void PickIndex::build(const Mesh& mesh, const UvTopology& topo)
{
    (void)topo;
    clear();
    built_ = true;
    if (mesh.uvs.empty()) {
        return;
    }
    bounds_ = mesh.uvBounds();
    if (bounds_.empty()) {
        return;
    }
    // 退化（全点共线 / 单点）时给包围盒一个极小宽度，避免除零
    if (bounds_.width() < 1e-6f) {
        bounds_.min.u -= 0.5e-6f;
        bounds_.max.u += 0.5e-6f;
    }
    if (bounds_.height() < 1e-6f) {
        bounds_.min.v -= 0.5e-6f;
        bounds_.max.v += 0.5e-6f;
    }

    const std::size_t faceCount = mesh.faces.size();
    const double side = std::ceil(std::sqrt(static_cast<double>(std::max<std::size_t>(faceCount, 1))));
    res_ = static_cast<std::uint32_t>(std::clamp(side, 1.0, 256.0));
    cellW_ = bounds_.width() / static_cast<float>(res_);
    cellH_ = bounds_.height() / static_cast<float>(res_);
    const std::size_t cellCount = static_cast<std::size_t>(res_) * static_cast<std::size_t>(res_);

    // ---- 面 → 格（按面 UV AABB 覆盖的所有格）----
    std::vector<std::uint32_t> faceCellStart(cellCount + 1, 0);
    std::vector<std::uint32_t> faceCounts(cellCount, 0);
    auto faceCellSpan = [&](std::uint32_t f, std::uint32_t& cx0, std::uint32_t& cy0, std::uint32_t& cx1,
                            std::uint32_t& cy1) -> bool {
        const Rect2 fb = faceBounds(mesh, f);
        if (fb.empty()) {
            return false;
        }
        cellRange(fb, cx0, cy0, cx1, cy1);
        return cx0 <= cx1 && cy0 <= cy1;
    };
    for (std::uint32_t f = 0; f < faceCount; ++f) {
        std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        if (!faceCellSpan(f, x0, y0, x1, y1)) {
            continue;
        }
        for (std::uint32_t y = y0; y <= y1; ++y) {
            for (std::uint32_t x = x0; x <= x1; ++x) {
                ++faceCounts[static_cast<std::size_t>(y) * res_ + x];
            }
        }
    }
    for (std::size_t i = 0; i < cellCount; ++i) {
        faceCellStart[i + 1] = faceCellStart[i] + faceCounts[i];
    }
    cellFaceStart_ = faceCellStart;
    cellFaceData_.assign(faceCellStart[cellCount], 0);
    std::vector<std::uint32_t> cursor = faceCellStart;
    for (std::uint32_t f = 0; f < faceCount; ++f) {
        std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        if (!faceCellSpan(f, x0, y0, x1, y1)) {
            continue;
        }
        for (std::uint32_t y = y0; y <= y1; ++y) {
            for (std::uint32_t x = x0; x <= x1; ++x) {
                const std::size_t c = static_cast<std::size_t>(y) * res_ + x;
                cellFaceData_[cursor[c]++] = f;
            }
        }
    }

    // ---- 顶点 → 格（仅索引被活跃面实际引用的 UV 顶点，过滤 Detach 等操作残留的孤立幽灵 UV 点）----
    std::vector<std::uint8_t> uvReferenced(mesh.uvs.size(), 0);
    bool hasActiveFaceCorners = false;
    if (!mesh.faces.empty() && !mesh.corners.empty()) {
        if (topo.built() && topo.vertexCount() == mesh.uvs.size()) {
            for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
                if (topo.vertexIsland(i) != kInvalidIndex) {
                    uvReferenced[i] = 1;
                    hasActiveFaceCorners = true;
                }
            }
        } else {
            for (const Face& fc : mesh.faces) {
                if (fc.cornerCount < 3
                    || static_cast<std::size_t>(fc.firstCorner) + fc.cornerCount > mesh.corners.size()) {
                    continue;
                }
                for (std::uint32_t k = 0; k < fc.cornerCount; ++k) {
                    const std::uint32_t uvIdx = mesh.corners[static_cast<std::size_t>(fc.firstCorner) + k].uv;
                    if (uvIdx < uvReferenced.size()) {
                        uvReferenced[uvIdx] = 1;
                        hasActiveFaceCorners = true;
                    }
                }
            }
        }
    }
    std::vector<std::uint32_t> vertCounts(cellCount, 0);
    for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
        if (hasActiveFaceCorners && !uvReferenced[i]) {
            continue;
        }
        const Vec2& t = mesh.uvs[i];
        ++vertCounts[static_cast<std::size_t>(cellY(t.v)) * res_ + cellX(t.u)];
    }
    cellVertStart_.assign(cellCount + 1, 0);
    for (std::size_t i = 0; i < cellCount; ++i) {
        cellVertStart_[i + 1] = cellVertStart_[i] + vertCounts[i];
    }
    cellVertData_.assign(cellVertStart_[cellCount], 0);
    std::vector<std::uint32_t> vCursor = cellVertStart_;
    for (std::uint32_t i = 0; i < mesh.uvs.size(); ++i) {
        if (hasActiveFaceCorners && !uvReferenced[i]) {
            continue;
        }
        const Vec2& t = mesh.uvs[i];
        const std::size_t c = static_cast<std::size_t>(cellY(t.v)) * res_ + cellX(t.u);
        cellVertData_[vCursor[c]++] = i;
    }
}

std::uint32_t PickIndex::cellX(float u) const
{
    if (res_ == 0) {
        return 0;
    }
    const float x = (u - bounds_.min.u) / cellW_;
    if (!(x > 0.0f)) {
        return 0;
    }
    const long ix = static_cast<long>(std::floor(x));
    return static_cast<std::uint32_t>(std::clamp<long>(ix, 0, static_cast<long>(res_) - 1));
}

std::uint32_t PickIndex::cellY(float v) const
{
    if (res_ == 0) {
        return 0;
    }
    const float y = (v - bounds_.min.v) / cellH_;
    if (!(y > 0.0f)) {
        return 0;
    }
    const long iy = static_cast<long>(std::floor(y));
    return static_cast<std::uint32_t>(std::clamp<long>(iy, 0, static_cast<long>(res_) - 1));
}

void PickIndex::cellRange(const Rect2& r, std::uint32_t& x0, std::uint32_t& y0, std::uint32_t& x1,
                          std::uint32_t& y1) const
{
    x0 = cellX(r.min.u);
    y0 = cellY(r.min.v);
    x1 = cellX(r.max.u);
    y1 = cellY(r.max.v);
}

PickHit PickIndex::pickVertex(const Mesh& mesh, const Vec2& p, float tolerance) const
{
    PickHit best;
    if (!built_ || res_ == 0 || mesh.uvs.empty() || tolerance < 0.0f) {
        return best;
    }
    const int32_t w = static_cast<int32_t>(res_);
    const int32_t cx = static_cast<int32_t>(cellX(p.u - tolerance));
    const int32_t cy = static_cast<int32_t>(cellY(p.v - tolerance));
    const int32_t cx1 = static_cast<int32_t>(cellX(p.u + tolerance));
    const int32_t cy1 = static_cast<int32_t>(cellY(p.v + tolerance));
    float bestDist = std::numeric_limits<float>::max();
    for (int32_t y = cy; y <= cy1 && y < w; ++y) {
        for (int32_t x = cx; x <= cx1 && x < w; ++x) {
            const std::size_t c = static_cast<std::size_t>(y) * res_ + static_cast<std::size_t>(x);
            for (std::uint32_t i = cellVertStart_[c]; i < cellVertStart_[c + 1]; ++i) {
                const std::uint32_t vi = cellVertData_[i];
                if (vi >= mesh.uvs.size()) {
                    continue;
                }
                const Vec2& t = mesh.uvs[vi];
                const float du = t.u - p.u;
                const float dv = t.v - p.v;
                const float dist = std::sqrt(du * du + dv * dv);
                if (dist <= tolerance
                    && (dist < bestDist - 1e-12f || (std::fabs(dist - bestDist) <= 1e-12f && vi < best.index))) {
                    bestDist = dist;
                    best.hit = true;
                    best.index = vi;
                    best.distance = dist;
                }
            }
        }
    }
    return best;
}

PickHit PickIndex::pickEdge(const Mesh& mesh, const UvTopology& topo, const Vec2& p, float tolerance) const
{
    PickHit best;
    if (!built_ || res_ == 0 || mesh.uvs.empty() || topo.edgeCount() == 0 || tolerance < 0.0f) {
        return best;
    }
    std::vector<std::uint8_t> seen(topo.edgeCount(), 0);
    const int32_t w = static_cast<int32_t>(res_);
    const int32_t cx = static_cast<int32_t>(cellX(p.u - tolerance));
    const int32_t cy = static_cast<int32_t>(cellY(p.v - tolerance));
    const int32_t cx1 = static_cast<int32_t>(cellX(p.u + tolerance));
    const int32_t cy1 = static_cast<int32_t>(cellY(p.v + tolerance));
    float bestDist = std::numeric_limits<float>::max();

    for (int32_t y = cy; y <= cy1 && y < w; ++y) {
        for (int32_t x = cx; x <= cx1 && x < w; ++x) {
            const std::size_t c = static_cast<std::size_t>(y) * res_ + static_cast<std::size_t>(x);
            for (std::uint32_t i = cellFaceStart_[c]; i < cellFaceStart_[c + 1]; ++i) {
                const std::uint32_t f = cellFaceData_[i];
                if (f >= mesh.faces.size()) {
                    continue;
                }
                const std::uint32_t deg = topo.faceDegree(f);
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t e = topo.faceEdge(f, k);
                    if (e == kInvalidIndex || e >= seen.size() || seen[e]) {
                        continue;
                    }
                    seen[e] = 1;
                    const UvEdge& edge = topo.edge(e);
                    if (edge.a >= mesh.uvs.size() || edge.b >= mesh.uvs.size()) {
                        continue;
                    }
                    const float dist = pointSegmentDistance(p, mesh.uvs[edge.a], mesh.uvs[edge.b]);
                    if (dist <= tolerance
                        && (dist < bestDist - 1e-12f || (std::fabs(dist - bestDist) <= 1e-12f && e < best.index))) {
                        bestDist = dist;
                        best.hit = true;
                        best.index = e;
                        best.distance = dist;
                    }
                }
            }
        }
    }
    return best;
}

PickHit PickIndex::pickFace(const Mesh& mesh, const Vec2& p) const
{
    PickHit best;
    if (!built_ || res_ == 0 || mesh.faces.empty()) {
        return best;
    }
    const std::size_t c = static_cast<std::size_t>(cellY(p.v)) * res_ + cellX(p.u);
    for (std::uint32_t i = cellFaceStart_[c]; i < cellFaceStart_[c + 1]; ++i) {
        const std::uint32_t f = cellFaceData_[i];
        if (f >= mesh.faces.size()) {
            continue;
        }
        if (pointInPolygonFan(mesh, f, p)) {
            if (!best.hit || f < best.index) {
                best.hit = true;
                best.index = f;
                best.distance = 0.0f;
            }
        }
    }
    return best;
}

std::vector<std::uint32_t> PickIndex::verticesInRect(const Mesh& mesh, const Rect2& rect) const
{
    std::vector<std::uint32_t> out;
    if (!built_ || res_ == 0 || rect.empty() || mesh.uvs.empty()) {
        return out;
    }
    std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    cellRange(rect, x0, y0, x1, y1);
    for (std::uint32_t y = y0; y <= y1; ++y) {
        for (std::uint32_t x = x0; x <= x1; ++x) {
            const std::size_t c = static_cast<std::size_t>(y) * res_ + x;
            for (std::uint32_t i = cellVertStart_[c]; i < cellVertStart_[c + 1]; ++i) {
                const std::uint32_t vi = cellVertData_[i];
                if (vi >= mesh.uvs.size()) {
                    continue;
                }
                const Vec2& t = mesh.uvs[vi];
                if (t.u >= rect.min.u && t.u <= rect.max.u && t.v >= rect.min.v && t.v <= rect.max.v) {
                    out.push_back(vi);
                }
            }
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<std::uint32_t> PickIndex::edgesInRect(const Mesh& mesh, const UvTopology& topo,
                                                  const Rect2& rect) const
{
    std::vector<std::uint32_t> out;
    if (!built_ || res_ == 0 || rect.empty() || topo.edgeCount() == 0) {
        return out;
    }
    std::vector<std::uint8_t> seen(topo.edgeCount(), 0);
    std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    cellRange(rect, x0, y0, x1, y1);
    for (std::uint32_t y = y0; y <= y1; ++y) {
        for (std::uint32_t x = x0; x <= x1; ++x) {
            const std::size_t c = static_cast<std::size_t>(y) * res_ + x;
            for (std::uint32_t i = cellFaceStart_[c]; i < cellFaceStart_[c + 1]; ++i) {
                const std::uint32_t f = cellFaceData_[i];
                if (f >= mesh.faces.size()) {
                    continue;
                }
                const std::uint32_t deg = topo.faceDegree(f);
                for (std::uint32_t k = 0; k < deg; ++k) {
                    const std::uint32_t e = topo.faceEdge(f, k);
                    if (e == kInvalidIndex || e >= seen.size() || seen[e]) {
                        continue;
                    }
                    seen[e] = 1;
                    const UvEdge& edge = topo.edge(e);
                    if (edge.a >= mesh.uvs.size() || edge.b >= mesh.uvs.size()) {
                        continue;
                    }
                    const Vec2& a = mesh.uvs[edge.a];
                    const Vec2& b = mesh.uvs[edge.b];
                    // 部分框选：只要线段与矩形有交集（端点在框内 / 穿过框）即选中
                    if (segmentIntersectsRect(a, b, rect)) {
                        out.push_back(e);
                    }
                }
            }
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

std::vector<std::uint32_t> PickIndex::facesInRect(const Mesh& mesh, const Rect2& rect) const
{
    std::vector<std::uint32_t> out;
    if (!built_ || res_ == 0 || rect.empty() || mesh.faces.empty()) {
        return out;
    }
    std::vector<std::uint8_t> seen(mesh.faces.size(), 0);
    std::uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    cellRange(rect, x0, y0, x1, y1);
    for (std::uint32_t y = y0; y <= y1; ++y) {
        for (std::uint32_t x = x0; x <= x1; ++x) {
            const std::size_t c = static_cast<std::size_t>(y) * res_ + x;
            for (std::uint32_t i = cellFaceStart_[c]; i < cellFaceStart_[c + 1]; ++i) {
                const std::uint32_t f = cellFaceData_[i];
                if (f >= mesh.faces.size() || seen[f]) {
                    continue;
                }
                seen[f] = 1;
                // 部分框选：面与矩形有任意重叠即选中（顶点在内 / 边穿过 / 框落在面内）
                if (faceIntersectsRect(mesh, f, rect)) {
                    out.push_back(f);
                }
            }
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

} // namespace muv
