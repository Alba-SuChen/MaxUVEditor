#pragma once

#include <cstdint>
#include <limits>

namespace muv {

/// 通用无效索引哨兵（顶点 / 边 / 面 / UV 索引共用）。
constexpr std::uint32_t kInvalidIndex = 0xffffffffu;

/// 二维坐标：UV 空间 (u, v) 与屏幕坐标 (x, y) 共用（字段语义由上下文决定）。
struct Vec2 {
    float u = 0.0f;
    float v = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float u_, float v_) : u(u_), v(v_) {}

    Vec2 operator+(const Vec2& o) const { return {u + o.u, v + o.v}; }
    Vec2 operator-(const Vec2& o) const { return {u - o.u, v - o.v}; }
    Vec2 operator*(float s) const { return {u * s, v * s}; }
    Vec2& operator+=(const Vec2& o) { u += o.u; v += o.v; return *this; }
    bool operator==(const Vec2& o) const { return u == o.u && v == o.v; }
    bool operator!=(const Vec2& o) const { return !(*this == o); }
};

/// 三维坐标：来自 3ds Max 物体空间的顶点位置（UV 窗口不直接渲染，仅作占位/面积比计算保留）。
struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
};

/// 轴对齐包围盒（UV 空间 / 位置空间通用）。
struct Rect2 {
    Vec2 min{std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
    Vec2 max{-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};

    bool empty() const { return min.u > max.u || min.v > max.v; }

    void expand(const Vec2& p)
    {
        if (p.u < min.u) min.u = p.u;
        if (p.v < min.v) min.v = p.v;
        if (p.u > max.u) max.u = p.u;
        if (p.v > max.v) max.v = p.v;
    }

    void expand(const Rect2& r)
    {
        if (r.empty()) return;
        expand(r.min);
        expand(r.max);
    }

    float width() const { return empty() ? 0.0f : (max.u - min.u); }
    float height() const { return empty() ? 0.0f : (max.v - min.v); }
    Vec2 center() const { return empty() ? Vec2{0.0f, 0.0f} : Vec2{(min.u + max.u) * 0.5f, (min.v + max.v) * 0.5f}; }
};

} // namespace muv
