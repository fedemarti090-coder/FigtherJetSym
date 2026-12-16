#include "sim/FlightSim.hpp"
#include <algorithm>
#include <cmath>

namespace
{
    constexpr double PI_CONST = 3.14159265358979323846;
}

void FlightSim::Reset()
{
    params = AircraftParams{};
    state = AircraftState{};
    state.position = Vec3{0.0, 1500.0, 0.0};
    state.velocity = Vec3{130.0, 0.0, 0.0};
    state.throttle = 0.70;
    state.pitchCmdRad = 0.0;
    state.yawCmdRad = 0.0;
    UpdateOrientationFromCmd();
    SyncDerivedTelemetry();
}

void FlightSim::SetThrottle(double value)
{
    state.throttle = std::clamp(value, 0.0, 1.0);
}

void FlightSim::SetPitchCmdRad(double rad)
{
    state.pitchCmdRad = std::clamp(rad, -0.75, 0.75);
    UpdateOrientationFromCmd();
}

void FlightSim::SetYawCmdRad(double rad)
{
    state.yawCmdRad = std::clamp(rad, -1.5, 1.5);
    UpdateOrientationFromCmd();
}

void FlightSim::UpdateOrientationFromCmd()
{
    Quat qYaw = Quat::fromAxisAngle(Vec3{0.0, 1.0, 0.0}, state.yawCmdRad);
    Quat qPitch = Quat::fromAxisAngle(Vec3{0.0, 0.0, 1.0}, state.pitchCmdRad);
    state.orientation = (qYaw * qPitch).normal();
}

FlightSim::AeroForcesWorld FlightSim::ComputeAeroForces(const Vec3& velWorld, double densityKgM3) const
{
    AeroForcesWorld out{};
    out.angles = ComputeAeroAngles(velWorld, state.orientation);

    double speed = out.angles.airspeed;
    if (speed <= 1e-4)
    {
        return out;
    }

    Vec3 vDir = velWorld / speed;
    double q = 0.5 * densityKgM3 * speed * speed;

    double alpha = out.angles.alphaRad;
    double absAlpha = std::abs(alpha);
    double signAlpha = (alpha >= 0.0) ? 1.0 : -1.0;

    double clLinear = params.cl0 + params.clAlpha * alpha;
    double clAtStall = params.cl0 + params.clAlpha * (signAlpha * params.alphaStallRad);
    double clPostStall = 1.15 * std::sin(2.0 * alpha);

    double cl = clLinear;
    double stallExtraCd = 0.0;

    if (absAlpha > params.alphaStallRad)
    {
        out.stalled = true;
        double excess = std::min((absAlpha - params.alphaStallRad) / 0.35, 1.0);
        double blend = 0.5 - 0.5 * std::cos(PI_CONST * excess);
        cl = clAtStall * (1.0 - blend) + clPostStall * blend;
        stallExtraCd = 0.25 * blend;
    }

    double cd = params.cd0 + params.inducedDragK * (cl * cl) + stallExtraCd;

    double liftMag = q * params.wingAreaM2 * cl;
    double dragMag = q * params.wingAreaM2 * cd;

    // Direzione di portanza
    Vec3 bodyUpWorld = state.orientation.normal().rotate(Vec3{0.0, 1.0, 0.0}).normal();
    Vec3 liftDir = bodyUpWorld - vDir * dot(bodyUpWorld, vDir);
    if (liftDir.lengthSq() > 1e-8)
    {
        liftDir = liftDir.normal();
    }
    else
    {
        liftDir = Vec3{0.0, 1.0, 0.0};
    }

    out.liftMagN = liftMag;
    out.dragMagN = dragMag;
    out.liftForce = liftDir * liftMag;
    out.dragForce = (-vDir) * dragMag;
    return out;
}

FlightSim::TransDeriv FlightSim::ComputeDerivatives(double /*t*/, const TransState& s) const
{
    double safeAlt = std::max(0.0, s.pos.y);
    AtmosphereData atm = AtmosphereISA::Evaluate(safeAlt);

    AeroForcesWorld aero = ComputeAeroForces(s.vel, atm.densityKgM3);

    Vec3 noseDirWorld = state.orientation.normal().rotate(Vec3{1.0, 0.0, 0.0}).normal();
    double thrustMag = state.throttle * params.maxThrustN;
    Vec3 thrustForce = noseDirWorld * thrustMag;

    Vec3 gravityForce{0.0, -params.massKg * params.gravityMps2, 0.0};
    Vec3 totalForce = thrustForce + aero.liftForce + aero.dragForce + gravityForce;

    TransDeriv deriv{};
    deriv.dPos = s.vel;
    deriv.dVel = totalForce / params.massKg;
    return deriv;
}

void FlightSim::SyncDerivedTelemetry()
{
    state.altitude = std::max(0.0, state.position.y);
    state.speed = state.velocity.norma();
    state.verticalSpeed = state.velocity.y;
    state.atm = AtmosphereISA::Evaluate(state.altitude);
    state.dynamicPressure = 0.5 * state.atm.densityKgM3 * state.speed * state.speed;
    state.mach = (state.atm.speedOfSound > 1e-6) ? (state.speed / state.atm.speedOfSound) : 0.0;

    AeroForcesWorld aero = ComputeAeroForces(state.velocity, state.atm.densityKgM3);
    state.aero = aero.angles;
    state.liftForceN = aero.liftMagN;
    state.dragForceN = aero.dragMagN;
    state.stalled = aero.stalled;
}

void FlightSim::Step(double fixedDt)
{
    TransState y0{state.position, state.velocity};

    TransDeriv k1 = ComputeDerivatives(state.simTime, y0);

    TransState y2{
        y0.pos + 0.5 * fixedDt * k1.dPos,
        y0.vel + 0.5 * fixedDt * k1.dVel
    };
    TransDeriv k2 = ComputeDerivatives(state.simTime + 0.5 * fixedDt, y2);

    TransState y3{
        y0.pos + 0.5 * fixedDt * k2.dPos,
        y0.vel + 0.5 * fixedDt * k2.dVel
    };
    TransDeriv k3 = ComputeDerivatives(state.simTime + 0.5 * fixedDt, y3);

    TransState y4{
        y0.pos + fixedDt * k3.dPos,
        y0.vel + fixedDt * k3.dVel
    };
    TransDeriv k4 = ComputeDerivatives(state.simTime + fixedDt, y4);

    state.position += (fixedDt / 6.0) * (k1.dPos + 2.0 * k2.dPos + 2.0 * k3.dPos + k4.dPos);
    state.velocity += (fixedDt / 6.0) * (k1.dVel + 2.0 * k2.dVel + 2.0 * k3.dVel + k4.dVel);
    state.orientation = state.orientation.normal();

    if (state.position.y < 0.0)
    {
        state.position.y = 0.0;
        if (state.velocity.y < 0.0)
        {
            state.velocity.y = 0.0;
        }
    }

    state.simTime += fixedDt;
    SyncDerivedTelemetry();
}