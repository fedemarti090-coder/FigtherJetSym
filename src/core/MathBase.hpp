
#pragma once

#include <cmath>
#include <array>

struct Vec3
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float in_x, float in_y, float in_z) : x(in_x), y(in_y), z(in_z) {}

    constexpr Vec3 operator-() const
    {
        return Vec3{-x, -y, -z};
    }

    constexpr Vec3 operator+(const Vec3 &rhs) const
    {
        return Vec3{x + rhs.x, y + rhs.y, z + rhs.z};
    }

    constexpr Vec3 operator-(const Vec3 &rhs) const
    {
        return Vec3{x - rhs.x, y - rhs.y, z - rhs.z};
    }

    constexpr Vec3 operator*(float scalar) const
    {
        return Vec3{x * scalar, y * scalar, z * scalar};
    }

    constexpr Vec3 operator/(float scalar) const
    {
        return Vec3{x / scalar, y / scalar, z / scalar};
    }

    constexpr Vec3 &operator+=(const Vec3 &rhs)
    {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    constexpr Vec3 &operator-=(const Vec3 &rhs)
    {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }

    constexpr Vec3 &operator*=(float scalar)
    {
        x *= scalar;
        y *= scalar;
        z *= scalar;
        return *this;
    }

    constexpr Vec3 &operator/=(float scalar)
    {
        x /= scalar;
        y /= scalar;
        z /= scalar;
        return *this;
    }

    float lengthSq() const
    {
        return x * x + y * y + z * z;
    }

    float norma()
    {
        return std::sqrt(lengthSq());
    }

    Vec3 normal()
    {
        float n = norma();
        if (n > 1e-6f)
        {
            return Vec3{x / n, y / n, z / n};
        }
        return Vec3{0.0f, 0.0f, 0.0f};
    }
};

constexpr Vec3 operator*(float scalar, const Vec3 &v)
{
    return v * scalar;
}

constexpr float dot(const Vec3 &a, const Vec3 &b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr Vec3 cross(const Vec3 &a, const Vec3 &b)
{
    return Vec3{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x};
}

struct Mat3
{
    std::array<float, 9> m{};

    constexpr Mat3()
    {
        m[0] = 1.0f;
        m[1] = 0.0f;
        m[2] = 0.0f;
        m[3] = 0.0f;
        m[4] = 1.0f;
        m[5] = 0.0f;
        m[6] = 0.0f;
        m[7] = 0.0f;
        m[8] = 1.0f;
    }

    float &at(int row, int col) { return m[static_cast<size_t>(row * 3 + col)]; }
    float at(int row, int col) const { return m[static_cast<size_t>(row * 3 + col)]; }
};

struct Quat
{
    float w = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Quat() = default;
    constexpr Quat(float in_w, float in_x, float in_y, float in_z) : w(in_w), x(in_x), y(in_y), z(in_z) {}

    static Quat fromAxisAngle(const Vec3 &axis, float angleRad)
    {
        Vec3 u = axis.normal();
        float half = 0.5f * angleRad;
        float s = std::sin(half);
        return Quat{std::cos(half), u.x * s, u.y * s, u.z * s};
    }

    constexpr Quat conjugate() const
    {
        return Quat{w, -x, -y, -z};
    }

    constexpr Quat operator*(const Quat &r) const
    {
        return Quat{
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w};
    }

    Vec3 rotate(const Vec3 &v) const
    {
        Quat u = normal();
        Quat p{0.0f, v.x, v.y, v.z};
        Quat res = (u * p) * u.conjugate();
        return Vec3{res.x, res.y, res.z};
    }

    float norma() const
    {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }

    Quat normal() const
    {
        float n = norma();
        if (n > 1e-6)
        {
            return Quat{w / n, x / n, y / n, z / n};
        }
        return Quat{1.0f, 0.0f, 0.0f, 0.0f};
    }
};
