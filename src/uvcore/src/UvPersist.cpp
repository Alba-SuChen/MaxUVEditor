#include "muv/UvPersist.h"

#include <algorithm>
#include <limits>

namespace muv {

namespace {

constexpr const char* kPrefix = "muvmark1";
constexpr std::size_t kMaxEntries = 2000000; // 防止损坏属性撑爆解析

bool parseU32(const std::string& s, std::size_t& pos, std::uint32_t& out)
{
    if (pos >= s.size() || s[pos] < '0' || s[pos] > '9') {
        return false;
    }
    std::uint64_t v = 0;
    while (pos < s.size() && s[pos] >= '0' && s[pos] <= '9') {
        v = v * 10 + static_cast<std::uint64_t>(s[pos] - '0');
        if (v > std::numeric_limits<std::uint32_t>::max()) {
            return false;
        }
        ++pos;
    }
    out = static_cast<std::uint32_t>(v);
    return true;
}

std::string encodeSeamPairs(const std::vector<std::pair<std::uint32_t, std::uint32_t>>& pairs)
{
    std::vector<std::pair<std::uint32_t, std::uint32_t>> sorted;
    sorted.reserve(pairs.size());
    for (const auto& p : pairs) {
        sorted.emplace_back(std::min(p.first, p.second), std::max(p.first, p.second));
    }
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    std::string out;
    for (std::size_t i = 0; i < sorted.size(); ++i) {
        if (i > 0) {
            out += ',';
        }
        out += std::to_string(sorted[i].first);
        out += '-';
        out += std::to_string(sorted[i].second);
    }
    return out;
}

std::string encodePinList(const std::vector<std::uint32_t>& pins)
{
    std::vector<std::uint32_t> sorted = pins;
    std::sort(sorted.begin(), sorted.end());
    sorted.erase(std::unique(sorted.begin(), sorted.end()), sorted.end());
    std::string out;
    for (std::size_t i = 0; i < sorted.size(); ++i) {
        if (i > 0) {
            out += ',';
        }
        out += std::to_string(sorted[i]);
    }
    return out;
}

} // namespace

std::string encodeUvMarkers(const PersistedUvMarkers& markers)
{
    std::string out = kPrefix;
    out += "|S";
    out += encodeSeamPairs(markers.seamEdges);
    out += "|P";
    out += encodePinList(markers.pinnedUvs);
    return out;
}

bool decodeUvMarkers(const std::string& text, PersistedUvMarkers& out)
{
    if (text.empty()) {
        out = PersistedUvMarkers{};
        return true;
    }
    const std::string prefix = std::string(kPrefix) + "|S";
    if (text.size() < prefix.size() || text.compare(0, prefix.size(), prefix) != 0) {
        return false;
    }
    std::size_t pos = prefix.size();
    PersistedUvMarkers parsed;

    // seam 段：若干 `a-b`，逗号分隔。
    if (pos < text.size() && text[pos] != '|') {
        while (true) {
            std::uint32_t a = 0;
            std::uint32_t b = 0;
            if (!parseU32(text, pos, a)) {
                return false;
            }
            if (pos >= text.size() || text[pos] != '-') {
                return false;
            }
            ++pos;
            if (!parseU32(text, pos, b)) {
                return false;
            }
            if (a != b) {
                parsed.seamEdges.emplace_back(std::min(a, b), std::max(a, b));
            }
            if (parsed.seamEdges.size() > kMaxEntries) {
                return false;
            }
            if (pos >= text.size()) {
                return false;
            }
            if (text[pos] == ',') {
                ++pos;
                continue;
            }
            if (text[pos] == '|') {
                break;
            }
            return false;
        }
    }
    if (pos >= text.size() || text[pos] != '|' || pos + 1 >= text.size() || text[pos + 1] != 'P') {
        return false;
    }
    pos += 2;
    // pinned 段：若干 `u`，逗号分隔。
    if (pos < text.size()) {
        while (true) {
            std::uint32_t u = 0;
            if (!parseU32(text, pos, u)) {
                return false;
            }
            parsed.pinnedUvs.push_back(u);
            if (parsed.pinnedUvs.size() > kMaxEntries) {
                return false;
            }
            if (pos >= text.size()) {
                break;
            }
            if (text[pos] != ',') {
                return false;
            }
            ++pos;
            if (pos >= text.size()) {
                return false;
            }
        }
    }
    std::sort(parsed.seamEdges.begin(), parsed.seamEdges.end());
    parsed.seamEdges.erase(std::unique(parsed.seamEdges.begin(), parsed.seamEdges.end()), parsed.seamEdges.end());
    std::sort(parsed.pinnedUvs.begin(), parsed.pinnedUvs.end());
    parsed.pinnedUvs.erase(std::unique(parsed.pinnedUvs.begin(), parsed.pinnedUvs.end()), parsed.pinnedUvs.end());
    out = std::move(parsed);
    return true;
}

PersistedUvMarkers collectUvMarkers(const Mesh& mesh, const SeamSet& seams,
                                    const std::vector<std::uint8_t>* pinned)
{
    PersistedUvMarkers markers;
    if (seams.built() && seams.surface().faceCount() == mesh.faces.size()) {
        const MeshTopology& st = seams.surface();
        for (const std::uint32_t e : seams.seamEdges()) {
            if (e >= st.edgeCount()) {
                continue;
            }
            const MeshEdge& edge = st.edge(e);
            if (edge.a == edge.b || edge.a >= mesh.positions.size() || edge.b >= mesh.positions.size()) {
                continue;
            }
            markers.seamEdges.emplace_back(std::min(edge.a, edge.b), std::max(edge.a, edge.b));
        }
    }
    if (pinned != nullptr) {
        const std::size_t n = std::min(pinned->size(), mesh.uvs.size());
        for (std::size_t i = 0; i < n; ++i) {
            if ((*pinned)[i] != 0) {
                markers.pinnedUvs.push_back(static_cast<std::uint32_t>(i));
            }
        }
    }
    // 复用编码排序去重规则保持输出规范。
    std::string canon = encodeUvMarkers(markers);
    PersistedUvMarkers normalized;
    if (decodeUvMarkers(canon, normalized)) {
        return normalized;
    }
    return markers;
}

PersistedUvMarkers sliceMarkersForPart(const PersistedUvMarkers& merged, const MeshPart& part)
{
    PersistedUvMarkers out;
    const std::uint64_t vBegin = part.vertexStart;
    const std::uint64_t vEnd = vBegin + part.vertexCount;
    for (const auto& p : merged.seamEdges) {
        const std::uint32_t a = std::min(p.first, p.second);
        const std::uint32_t b = std::max(p.first, p.second);
        if (a == b) {
            continue;
        }
        if (static_cast<std::uint64_t>(a) >= vBegin && static_cast<std::uint64_t>(b) < vEnd) {
            out.seamEdges.emplace_back(static_cast<std::uint32_t>(a - vBegin),
                                       static_cast<std::uint32_t>(b - vBegin));
        }
    }
    const std::uint64_t uBegin = part.uvStart;
    const std::uint64_t uEnd = uBegin + part.uvCount;
    for (const std::uint32_t uv : merged.pinnedUvs) {
        if (static_cast<std::uint64_t>(uv) >= uBegin && static_cast<std::uint64_t>(uv) < uEnd) {
            out.pinnedUvs.push_back(static_cast<std::uint32_t>(uv - uBegin));
        }
    }
    // 复用编码排序去重规则规范化。
    PersistedUvMarkers normalized;
    if (decodeUvMarkers(encodeUvMarkers(out), normalized)) {
        return normalized;
    }
    return out;
}

PersistedUvMarkers mergeMarkersFromParts(const std::vector<PersistedUvMarkers>& partMarkers,
                                         const std::vector<MeshPart>& parts)
{
    PersistedUvMarkers out;
    const std::size_t n = std::min(partMarkers.size(), parts.size());
    const std::uint64_t maxU32 = std::numeric_limits<std::uint32_t>::max();
    for (std::size_t i = 0; i < n; ++i) {
        const MeshPart& part = parts[i];
        for (const auto& p : partMarkers[i].seamEdges) {
            const std::uint64_t a = static_cast<std::uint64_t>(std::min(p.first, p.second)) + part.vertexStart;
            const std::uint64_t b = static_cast<std::uint64_t>(std::max(p.first, p.second)) + part.vertexStart;
            if (a != b && a <= maxU32 && b <= maxU32) {
                out.seamEdges.emplace_back(static_cast<std::uint32_t>(a), static_cast<std::uint32_t>(b));
            }
        }
        for (const std::uint32_t uv : partMarkers[i].pinnedUvs) {
            const std::uint64_t g = static_cast<std::uint64_t>(uv) + part.uvStart;
            if (g <= maxU32) {
                out.pinnedUvs.push_back(static_cast<std::uint32_t>(g));
            }
        }
    }
    PersistedUvMarkers normalized;
    if (decodeUvMarkers(encodeUvMarkers(out), normalized)) {
        return normalized;
    }
    return out;
}

std::size_t applyUvMarkers(const Mesh& mesh, SeamSet& seams, const PersistedUvMarkers& markers,
                           std::vector<std::uint8_t>* pinned)
{
    std::size_t applied = 0;
    if (!seams.built() || seams.surface().faceCount() != mesh.faces.size()) {
        seams.clear();
        if (!mesh.faces.empty()) {
            seams.build(mesh);
            seams.markFromUvBreaks(mesh);
        }
    }
    for (const auto& p : markers.seamEdges) {
        const std::uint32_t a = std::min(p.first, p.second);
        const std::uint32_t b = std::max(p.first, p.second);
        if (a == b || a >= mesh.positions.size() || b >= mesh.positions.size()) {
            continue;
        }
        const std::uint32_t e = seams.findEdge(a, b);
        if (e == kInvalidIndex) {
            continue;
        }
        seams.setSeam(e, true);
        ++applied;
    }
    if (pinned != nullptr) {
        pinned->assign(mesh.uvs.size(), 0);
        for (const std::uint32_t uv : markers.pinnedUvs) {
            if (uv < pinned->size()) {
                (*pinned)[uv] = 1;
                ++applied;
            }
        }
    }
    return applied;
}

} // namespace muv
