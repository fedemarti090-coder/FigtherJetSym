#pragma once

#include <cmath>

struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double in_x, double in_y, double in_z) : x(in_x), y(in_y), z(in_z) {}

    constexpr Vec3 operator-() const
    {
        return Vec3{-x, -y, -z};
    }

    constexpr Vec3 operator+(const Vec3& rhs) const
    {
        return Vec3{x + rhs.x, y + rhs.y, z + rhs.z};
    }

    constexpr Vec3 operator-(const Vec3& rhs) const
    {
        return Vec3{x - rhs.x, y - rhs.y, z - rhs.z};
    }

    constexpr Vec3 operator*(double s) const
    {
        return Vec3{x * s, y * s, z * s};
    }

    constexpr Vec3 operator/(double s) const
    {
        return Vec3{x / s, y / s, z / s};
    }

    constexpr Vec3& operator+=(const Vec3& rhs)
    {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    constexpr Vec3& operator-=(const Vec3& rhs)
    {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }

    constexpr Vec3& operator*=(double s)
    {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    constexpr Vec3& operator/=(double s)
    {
        x /= s;
        y /= s;
        z /= s;
        return *this;
    }

    double lengthSq() const
    {
        return x * x + y * y + z * z;
    }

    double norma() const
    {
        return std::sqrt(lengthSq());
    }

    Vec3 normal() const
    {
        double n = norma();
        if (n > 1e-12)
        {
            return Vec3{x / n, y / n, z / n};
        }
        return Vec3{0.0, 0.0, 0.0};
    }
};

constexpr Vec3 operator*(double s, const Vec3& v)
{
    return v * s;
}

constexpr double dot(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr Vec3 cross(const Vec3& a, const Vec3& b)
{
    return Vec3{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double in_w, double in_x, double in_y, double in_z)
        : w(in_w), x(in_x), y(in_y), z(in_z) {}

    static Quat fromAxisAngle(const Vec3& axis, double angleRad)
    {
        Vec3 u = axis.normal();
        double half = 0.5 * angleRad;
        double s = std::sin(half);
        return Quat{std::cos(half), u.x * s, u.y * s, u.z * s};
    }

    constexpr Quat conjugate() const
    {
        return Quat{w, -x, -y, -z};
    }

    double norma() const
    {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }

    Quat normal() const
    {
        double n = norma();
        if (n > 1e-12)
        {
            return Quat{w / n, x / n, y / n, z / n};
        }
        return Quat{1.0, 0.0, 0.0, 0.0};
    }

    constexpr Quat operator*(const Quat& r) const
    {
        return Quat{
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w
        };
    }

    Vec3 rotate(const Vec3& v) const
    {
        Quat u = normal();
        Quat p{0.0, v.x, v.y, v.z};
        Quat res = (u * p) * u.conjugate();
        return Vec3{res.x, res.y, res.z};
    }
};