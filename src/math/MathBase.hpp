#pragma once

#include <cmath>
#include <array>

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

    constexpr Vec3 operator+(const Vec3 &rhs) const
    {
        return Vec3{x + rhs.x, y + rhs.y, z + rhs.z};
    }

    constexpr Vec3 operator-(const Vec3 &rhs) const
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

    constexpr Vec3 &operator*=(double s)
    {
        x *= s;
        y *= s;
        z *= s;
        return *this;
    }

    constexpr Vec3 &operator/=(double s)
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

constexpr Vec3 operator*(double s, const Vec3 &v)
{
    return v * s;
}

constexpr double dot(const Vec3 &a, const Vec3 &b)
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

struct Quat
{
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double in_w, double in_x, double in_y, double in_z)
        : w(in_w), x(in_x), y(in_y), z(in_z) {}

    static Quat fromAxisAngle(const Vec3 &axis, double angleRad)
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
        Quat p{0.0, v.x, v.y, v.z};
        Quat res = (u * p) * u.conjugate();
        return Vec3{res.x, res.y, res.z};
    }
};

struct Mat4
{
    std::array<double, 16> m{};

    constexpr Mat4()
    {
        m[0] = 1.0;
        m[5] = 1.0;
        m[10] = 1.0;
        m[15] = 1.0;
    }

    static constexpr Mat4 Identity()
    {
        return Mat4{};
    }

    constexpr Mat4 operator*(const Mat4 &rhs) const
    {
        Mat4 out{};
        for (int col = 0; col < 4; ++col)
        {
            for (int row = 0; row < 4; ++row)
            {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k)
                {
                    sum += m[static_cast<size_t>(k * 4 + row)] *
                           rhs.m[static_cast<size_t>(col * 4 + k)];
                }
                out.m[static_cast<size_t>(col * 4 + row)] = sum;
            }
        }
        return out;
    }

    constexpr Vec3 transformPoint(const Vec3 &p) const
    {
        double x = m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12];
        double y = m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13];
        double z = m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14];
        double w = m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15];
        if (std::abs(w) > 1e-12)
        {
            return Vec3{x / w, y / w, z / w};
        }
        return Vec3{x, y, z};
    }

    std::array<float, 16> toFloatArray() const
    {
        std::array<float, 16> out{};
        for (size_t i = 0; i < 16; ++i)
        {
            out[i] = static_cast<float>(m[i]);
        }
        return out;
    }
};

inline Mat4 QuatToMat4(const Quat &qIn)
{
    Quat q = qIn.normal();
    double xx = q.x * q.x;
    double yy = q.y * q.y;
    double zz = q.z * q.z;
    double xy = q.x * q.y;
    double xz = q.x * q.z;
    double yz = q.y * q.z;
    double wx = q.w * q.x;
    double wy = q.w * q.y;
    double wz = q.w * q.z;

    Mat4 mat{};
    mat.m[0] = 1.0 - 2.0 * (yy + zz);
    mat.m[1] = 2.0 * (xy + wz);
    mat.m[2] = 2.0 * (xz - wy);
    mat.m[3] = 0.0;

    mat.m[4] = 2.0 * (xy - wz);
    mat.m[5] = 1.0 - 2.0 * (xx + zz);
    mat.m[6] = 2.0 * (yz + wx);
    mat.m[7] = 0.0;

    mat.m[8] = 2.0 * (xz + wy);
    mat.m[9] = 2.0 * (yz - wx);
    mat.m[10] = 1.0 - 2.0 * (xx + yy);
    mat.m[11] = 0.0;

    mat.m[12] = 0.0;
    mat.m[13] = 0.0;
    mat.m[14] = 0.0;
    mat.m[15] = 1.0;
    return mat;
}

inline Mat4 TranslateMat4(const Vec3 &t)
{
    Mat4 mat = Mat4::Identity();
    mat.m[12] = t.x;
    mat.m[13] = t.y;
    mat.m[14] = t.z;
    return mat;
}

inline Mat4 LookAtRH(const Vec3 &eye, const Vec3 &target, const Vec3 &worldUp)
{
    Vec3 f = (target - eye).normal();
    Vec3 r = cross(f, worldUp).normal();
    Vec3 u = cross(r, f);

    Mat4 view = Mat4::Identity();
    view.m[0] = r.x;
    view.m[4] = r.y;
    view.m[8] = r.z;

    view.m[1] = u.x;
    view.m[5] = u.y;
    view.m[9] = u.z;

    view.m[2] = -f.x;
    view.m[6] = -f.y;
    view.m[10] = -f.z;

    view.m[12] = -dot(r, eye);
    view.m[13] = -dot(u, eye);
    view.m[14] = dot(f, eye);
    return view;
}

inline Mat4 PerspectiveVulkanRH(double fovYRad, double aspect, double zNear, double zFar)
{
    double tanHalfFov = std::tan(0.5 * fovYRad);
    double f = 1.0 / tanHalfFov;

    Mat4 proj{};
    proj.m[0] = f / aspect;
    proj.m[5] = -(f); /* Flip Y per clip space Vulkan */
    proj.m[10] = zFar / (zNear - zFar);
    proj.m[11] = -1.0;
    proj.m[14] = (zNear * zFar) / (zNear - zFar);
    return proj;
}