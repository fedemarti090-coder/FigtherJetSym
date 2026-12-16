#include "sim/FlightSim.hpp"
#include <algorithm>
#include <cmath>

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

FlightSim::TransDeriv FlightSim::ComputeDerivatives(double /*t*/, const TransState& s) const
{
    Vec3 noseDirWorld = state.orientation.rotate(Vec3{1.0, 0.0, 0.0}).normal();
    double thrustMag = state.throttle * params.maxThrustN;

    Vec3 thrustForce = noseDirWorld * thrustMag;
    Vec3 gravityForce{0.0, -params.massKg * params.gravityMps2, 0.0};
    Vec3 totalForce = thrustForce + gravityForce;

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