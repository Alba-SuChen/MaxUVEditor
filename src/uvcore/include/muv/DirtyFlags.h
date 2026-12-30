#pragma once

#include <cstdint>

namespace muv {

/// 场景同步脏标记：事件回调只置位，不立即重建网格；由 DebounceGate 合并后统一刷新。
enum class DirtyFlag : std::uint32_t {
    None = 0,
    Selection = 1u << 0, ///< 节点选择集变化
    Topology = 1u << 1,  ///< 几何 / 拓扑变化（建模、修改器、撤销回写）
    Subobject = 1u << 2, ///< 子对象选择变化（Editable Poly / Mesh 子层级）
    Deleted = 1u << 3,   ///< 节点被删除
    Manual = 1u << 4,    ///< 菜单 / UI 手动请求刷新
};

constexpr DirtyFlag operator|(DirtyFlag a, DirtyFlag b)
{
    return static_cast<DirtyFlag>(static_cast<std::uint32_t>(a) | static_cast<std::uint32_t>(b));
}

constexpr DirtyFlag operator&(DirtyFlag a, DirtyFlag b)
{
    return static_cast<DirtyFlag>(static_cast<std::uint32_t>(a) & static_cast<std::uint32_t>(b));
}

inline DirtyFlag& operator|=(DirtyFlag& a, DirtyFlag b)
{
    a = a | b;
    return a;
}

constexpr bool anyFlag(DirtyFlag flags)
{
    return static_cast<std::uint32_t>(flags) != 0;
}

constexpr bool hasFlag(DirtyFlag set, DirtyFlag flag)
{
    return (static_cast<std::uint32_t>(set) & static_cast<std::uint32_t>(flag)) == static_cast<std::uint32_t>(flag);
}

/// 事件防抖门：只记录最近一次事件时间，静默 quietMs 毫秒后才放行累计的脏标记。
/// 纯状态机（时间由调用方注入），便于单元测试；Max 侧由 QTimer 轮询 takeDue()。
class DebounceGate {
public:
    explicit DebounceGate(std::uint64_t quietMs = 120);

    /// 记录一次事件（多个事件在静默窗口内会按位合并，并重置静默计时）。
    void request(DirtyFlag flags, std::uint64_t nowMs);

    /// 若自最近一次事件起已静默 >= quietMs，则取出并清空累计的脏标记并返回 true。
    bool takeDue(std::uint64_t nowMs, DirtyFlag& outFlags);

    /// 当前是否处于待刷新状态（累计了标记且已静默足够长时间）。
    bool pending(std::uint64_t nowMs) const;

    /// 连续事件的最长合并延迟（毫秒；0 表示只按静默窗口，不强制放行）。
    /// 拖拽期间事件持续到来、静默窗口永远达不到时，仍能按此上限周期性刷新。
    void setMaxDelayMs(std::uint64_t maxDelayMs) { maxDelayMs_ = maxDelayMs; }
    std::uint64_t maxDelayMs() const { return maxDelayMs_; }

    DirtyFlag pendingFlags() const { return pending_; }
    std::uint64_t quietMs() const { return quietMs_; }
    void setQuietMs(std::uint64_t quietMs) { quietMs_ = quietMs; }

    /// 清空累计状态（停止监听 / 立即刷新后调用）。
    void reset();

private:
    std::uint64_t quietMs_ = 120;
    std::uint64_t maxDelayMs_ = 0; ///< 0 = 关闭最长延迟（仅按静默窗口）
    std::uint64_t firstEventMs_ = 0; ///< 当前合并窗口内首次事件时间（最长延迟基准）
    std::uint64_t lastEventMs_ = 0;
    DirtyFlag pending_ = DirtyFlag::None;
    bool armed_ = false;
};

/// 写回屏蔽状态机（可嵌套）：写回对象期间屏蔽自身触发的回声事件；
/// 退出最外层时支持丢弃回声（discardPending=true）或重新送入 DebounceGate。
class ExclusiveSyncState {
public:
    void begin();
    /// 退出一层屏蔽；当返回 true 时表示最外层退出且已将挂起标记送入 gate，需启动轮询。
    bool end(bool discardPending, DebounceGate& gate, std::uint64_t nowMs);
    /// 标记脏；若当前处于屏蔽期则暂存并返回 false，否则直接送入 gate 并返回 true。
    bool markDirty(DirtyFlag flag, DebounceGate& gate, std::uint64_t nowMs);

    bool isExclusive() const { return depth_ > 0; }
    int depth() const { return depth_; }
    DirtyFlag pendingAfterExclusive() const { return pendingAfterExclusive_; }

    void reset();

private:
    int depth_ = 0;
    DirtyFlag pendingAfterExclusive_ = DirtyFlag::None;
};

} // namespace muv
