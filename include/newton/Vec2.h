// Vec2.h - a small 2D vector type used everywhere in the physics library.
//
// Linear algebra recap: a 2D vector is an element of R^2. Adding vectors is
// component-wise, scaling multiplies each component, and the dot product
// a.b = |a||b|cos(theta) measures how much two vectors point the same way.
// In mechanics we use it to project a velocity onto a contact normal
// (how fast two bodies approach each other along the line between centres).
#pragma once

#include <cmath>

namespace newton {

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    // constexpr lets the compiler evaluate these at compile time when the
    // inputs are known constants; it costs nothing at run time otherwise.
    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    // Operator overloading: lets us write a + b instead of add(a, b), so the
    // code reads like the equations on paper.
    constexpr Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
    constexpr Vec2 operator*(double s) const { return {x * s, y * s}; }
    constexpr Vec2 operator/(double s) const { return {x / s, y / s}; }

    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(double s) { x *= s; y *= s; return *this; }
    Vec2& operator/=(double s) { x /= s; y /= s; return *this; }

    constexpr double dot(const Vec2& o) const { return x * o.x + y * o.y; }

    // |v|^2 avoids a square root; use it for comparisons (e.g. overlap tests).
    constexpr double lengthSquared() const { return x * x + y * y; }
    double length() const { return std::sqrt(lengthSquared()); }

    // Unit vector in the same direction. Returns zero for a zero vector
    // instead of dividing by zero (which would produce NaN).
    Vec2 normalized() const {
        const double len = length();
        return len > 1e-12 ? Vec2{x / len, y / len} : Vec2{};
    }
};

// Allows 2.0 * v as well as v * 2.0 (scalar multiplication is commutative).
constexpr Vec2 operator*(double s, const Vec2& v) { return v * s; }

inline double distance(const Vec2& a, const Vec2& b) { return (a - b).length(); }
constexpr double distanceSquared(const Vec2& a, const Vec2& b) { return (a - b).lengthSquared(); }

} // namespace newton
