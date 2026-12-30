#include "muv/UvEdit.h"

namespace muv {

namespace {

bool applyArray(const std::vector<Vec2>& source, std::vector<Vec2>& target)
{
    if (source.size() != target.size()) {
        return false;
    }
    target = source;
    return true;
}

} // namespace

std::size_t UvChannelEdit::changedCount() const
{
    if (before.size() != after.size()) {
        return 0;
    }
    std::size_t changed = 0;
    for (std::size_t i = 0; i < before.size(); ++i) {
        if (before[i] != after[i]) {
            ++changed;
        }
    }
    return changed;
}

bool UvChannelEdit::empty() const
{
    return !consistent() || changedCount() == 0;
}

UvChannelEdit UvChannelEdit::offset(const std::vector<Vec2>& source, Vec2 delta, std::uint32_t channel)
{
    UvChannelEdit edit;
    edit.channel = channel;
    edit.before = source;
    edit.after = source;
    for (Vec2& t : edit.after) {
        t.u += delta.u;
        t.v += delta.v;
    }
    return edit;
}

UvChannelEdit UvChannelEdit::scale(const std::vector<Vec2>& source, Vec2 pivot, float factor, std::uint32_t channel)
{
    UvChannelEdit edit;
    edit.channel = channel;
    edit.before = source;
    edit.after.reserve(source.size());
    for (const Vec2& t : source) {
        edit.after.push_back(Vec2{pivot.u + (t.u - pivot.u) * factor, pivot.v + (t.v - pivot.v) * factor});
    }
    return edit;
}

bool UvChannelEdit::applyBefore(std::vector<Vec2>& target) const
{
    return applyArray(before, target);
}

bool UvChannelEdit::applyAfter(std::vector<Vec2>& target) const
{
    return applyArray(after, target);
}

// ---------------------------------------------------------------------------
// UvState / UvTopologyEdit（Phase 5：拓扑级编辑撤销负载）
// ---------------------------------------------------------------------------

UvState UvState::capture(const Mesh& mesh)
{
    UvState state;
    state.uvs = mesh.uvs;
    state.cornerUvs.reserve(mesh.corners.size());
    for (const Corner& c : mesh.corners) {
        state.cornerUvs.push_back(c.uv);
    }
    return state;
}

bool UvState::applyTo(Mesh& mesh) const
{
    if (cornerUvs.size() != mesh.corners.size()) {
        return false;
    }
    mesh.uvs = uvs;
    for (std::size_t i = 0; i < mesh.corners.size(); ++i) {
        mesh.corners[i].uv = cornerUvs[i];
    }
    return true;
}

bool UvState::operator==(const UvState& other) const
{
    if (uvs.size() != other.uvs.size() || cornerUvs.size() != other.cornerUvs.size()) {
        return false;
    }
    for (std::size_t i = 0; i < uvs.size(); ++i) {
        if (uvs[i] != other.uvs[i]) {
            return false;
        }
    }
    return cornerUvs == other.cornerUvs;
}

long long UvTopologyEdit::uvDelta() const
{
    return static_cast<long long>(after.uvs.size()) - static_cast<long long>(before.uvs.size());
}

std::size_t UvTopologyEdit::changedCorners() const
{
    if (before.cornerUvs.size() != after.cornerUvs.size()) {
        const std::size_t minLen = before.cornerUvs.size() < after.cornerUvs.size() ? before.cornerUvs.size()
                                                                                   : after.cornerUvs.size();
        std::size_t changed = before.cornerUvs.size() + after.cornerUvs.size() - 2 * minLen + 1;
        for (std::size_t i = 0; i < minLen; ++i) {
            if (before.cornerUvs[i] != after.cornerUvs[i]) {
                ++changed;
            }
        }
        return changed;
    }
    std::size_t changed = 0;
    for (std::size_t i = 0; i < before.cornerUvs.size(); ++i) {
        if (before.cornerUvs[i] != after.cornerUvs[i]) {
            ++changed;
        }
    }
    return changed;
}

std::size_t UvTopologyEdit::changedCoords() const
{
    const std::size_t n = before.uvs.size() < after.uvs.size() ? before.uvs.size() : after.uvs.size();
    std::size_t changed = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (before.uvs[i] != after.uvs[i]) {
            ++changed;
        }
    }
    return changed;
}

bool UvTopologyEdit::empty() const
{
    return before == after;
}

UvTopologyEdit UvTopologyEdit::capture(const UvState& beforeState, const Mesh& afterMesh, std::uint32_t channel)
{
    UvTopologyEdit edit;
    edit.channel = channel;
    edit.before = beforeState;
    edit.after = UvState::capture(afterMesh);
    return edit;
}

UvTopologyEdit UvTopologyEdit::capture(const Mesh& beforeMesh, const Mesh& afterMesh, std::uint32_t channel)
{
    return capture(UvState::capture(beforeMesh), afterMesh, channel);
}

bool UvTopologyEdit::applyBefore(Mesh& mesh) const
{
    return before.applyTo(mesh);
}

bool UvTopologyEdit::applyAfter(Mesh& mesh) const
{
    return after.applyTo(mesh);
}

} // namespace muv
