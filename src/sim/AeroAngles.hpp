#pragma once

#include "../math/MathBase.hpp"
#include <algorithm>
#include <cmath>

struct AeroAngles
{
    double alphaRad = 0.0; // Angolo d'attacco
    double betaRad = 0.0;  // angolo di derapata
    Vec3 vBody{0.0, 0.0, 0.0};
    double airspeed = 0.0;
};

inline AeroAngles ComputeAeroAngles(const Vec3& velWorld, const Quat& orientation)
{
    AeroAngles out{};

    Quat qNorm = orientation.normal();
    Vec3 vBody = qNorm.conjugate().rotate(velWorld);
    out.vBody = vBody;

    double speed = vBody.norma();
    out.airspeed = speed;

    if (speed <= 1e-4)
    {
        out.alphaRad = 0.0;
        out.alphaRad  = 0.0;
        return out;
    }

    out.alphaRad = std::atan2(-vBody.y, vBody.x);

    double sinBeta = std::clamp(vBody.z / speed, -1.0, 1.0);
    out.betaRad = std::asin(sinBeta);

    return out;
}