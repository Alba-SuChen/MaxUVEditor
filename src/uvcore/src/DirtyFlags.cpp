#include "muv/DirtyFlags.h"

namespace muv {

DebounceGate::DebounceGate(std::uint64_t quietMs)
    : quietMs_(quietMs)
{
}

void DebounceGate::request(DirtyFlag flags, std::uint64_t nowMs)
{
    if (!anyFlag(flags)) {
        return;
    }
    if (!armed_ || nowMs < lastEventMs_) {
        firstEventMs_ = nowMs; // 新窗口（或时钟回退重置基准）：从本次事件起算最长延迟
    }
    pending_ = pending_ | flags;
    lastEventMs_ = nowMs;
    armed_ = true;
}

bool DebounceGate::takeDue(std::uint64_t nowMs, DirtyFlag& outFlags)
{
    if (!armed_ || !anyFlag(pending_)) {
        return false;
    }
    if (nowMs < lastEventMs_) {
        // 时钟回退保护：把基准拉到当前时间，重新等待一个完整静默窗口。
        lastEventMs_ = nowMs;
        firstEventMs_ = nowMs;
        return false;
    }
    const bool quiet = nowMs - lastEventMs_ >= quietMs_;
    const bool maxDue = maxDelayMs_ > 0 && nowMs >= firstEventMs_
                        && nowMs - firstEventMs_ >= maxDelayMs_;
    if (!quiet && !maxDue) {
        return false;
    }
    outFlags = pending_;
    pending_ = DirtyFlag::None;
    armed_ = false;
    firstEventMs_ = 0;
    return true;
}

bool DebounceGate::pending(std::uint64_t nowMs) const
{
    if (!armed_ || !anyFlag(pending_)) {
        return false;
    }
    if (nowMs < lastEventMs_) {
        return false;
    }
    if (nowMs - lastEventMs_ >= quietMs_) {
        return true;
    }
    return maxDelayMs_ > 0 && nowMs >= firstEventMs_
           && nowMs - firstEventMs_ >= maxDelayMs_;
}

void DebounceGate::reset()
{
    pending_ = DirtyFlag::None;
    firstEventMs_ = 0;
    lastEventMs_ = 0;
    armed_ = false;
}

void ExclusiveSyncState::begin()
{
    ++depth_;
}

bool ExclusiveSyncState::end(bool discardPending, DebounceGate& gate, std::uint64_t nowMs)
{
    if (depth_ > 0) {
        --depth_;
    }
    if (depth_ != 0) {
        return false;
    }
    if (discardPending) {
        pendingAfterExclusive_ = DirtyFlag::None;
        return false;
    }
    if (anyFlag(pendingAfterExclusive_)) {
        gate.request(pendingAfterExclusive_, nowMs);
        pendingAfterExclusive_ = DirtyFlag::None;
        return true;
    }
    return false;
}

bool ExclusiveSyncState::markDirty(DirtyFlag flag, DebounceGate& gate, std::uint64_t nowMs)
{
    if (!anyFlag(flag)) {
        return false;
    }
    if (depth_ > 0) {
        pendingAfterExclusive_ |= flag;
        return false;
    }
    gate.request(flag, nowMs);
    return true;
}

void ExclusiveSyncState::reset()
{
    depth_ = 0;
    pendingAfterExclusive_ = DirtyFlag::None;
}

} // namespace muv
