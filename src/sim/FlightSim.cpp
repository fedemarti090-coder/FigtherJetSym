#include "sim/FlightSim.hpp"
#include <cmath>
#include <algorithm>

namespace
{
    constexpr double G_STANDARD = 9.80665;
} // namespace

void FlightSim::Reset()
{
    params = AircraftParams{};
    state = AircraftState{};
    state.altitude = 1500.0;
    state.speed = 130.0;
    state.pitchRad = 0.0;
    state.throttle = 0.70;
    SyncDerivedTelemetry();
}

void FlightSim::SetThrottle(double value)
{
    state.throttle = std::clamp(value, 0.0, 1.0);
}

void FlightSim::SetPitchRad(double rad)
{
    state.pitchRad = std::clamp(rad, -0.6, 0.6);
}

FlightSim::KinDeriv FlightSim::ComputeDerivatives(double t, const FlightSim::KinState &s) const
{
    double safeAlt = std::max(0.0, s.altitude);
    double safeSpeed = std::max(0.0, s.speed);

    AtmosphereData atm = AtmosphereISA::Evaluate(safeAlt);
    double q = 0.5 * atm.densityKgM3 * safeSpeed * safeSpeed;

    /* Modello longitudinale iniziale semplificato per testare RK4 + ISA */
    double thrust = state.throttle * params.maxThrustN;
    double drag = q * params.wingAreaM2 * params.baseCd0;
    double lift = q * params.wingAreaM2 * (params.clSlope * state.pitchRad);

    double sinPitch = std::sin(state.pitchRad);
    double cosPitch = std::cos(state.pitchRad);

    double accelAlongPath = (thrust * cosPitch - drag - params.massKg * G_STANDARD * sinPitch) / params.massKg;
    double accelNormal = (lift + thrust * sinPitch - params.massKg * G_STANDARD * cosPitch) / params.massKg;

    KinDeriv deriv{};
    deriv.dSpeed = accelAlongPath;
    deriv.dAltitude = safeSpeed * sinPitch + accelNormal * 0.05 * cosPitch;
    return deriv;
}

void FlightSim::SyncDerivedTelemetry()
{
    state.atm = AtmosphereISA::Evaluate(state.altitude);
    state.dynamicPressure = 0.5 * state.atm.densityKgM3 * state.speed * state.speed;
    state.mach = (state.atm.speedOfSound > 1e-6) ? (state.speed / state.atm.speedOfSound) : 0.0;
    state.verticalSpeed = state.speed * std::sin(state.pitchRad);
}

void FlightSim::Step(double fixedDt)
{
    KinState y0{state.altitude, state.speed};

    KinDeriv k1 = ComputeDerivatives(state.simTime, y0);

    KinState y2{
        y0.altitude + 0.5 * fixedDt * k1.dAltitude,
        y0.speed + 0.5 * fixedDt * k1.dSpeed};
    KinDeriv k2 = ComputeDerivatives(state.simTime + 0.5 * fixedDt, y2);

    KinState y3{
        y0.altitude + 0.5 * fixedDt * k2.dAltitude,
        y0.speed + 0.5 * fixedDt * k2.dSpeed};
    KinDeriv k3 = ComputeDerivatives(state.simTime + 0.5 * fixedDt, y3);

    KinState y4{
        y0.altitude + fixedDt * k3.dAltitude,
        y0.speed + fixedDt * k3.dSpeed};
    KinDeriv k4 = ComputeDerivatives(state.simTime + fixedDt, y4);

    state.altitude += (fixedDt / 6.0) * (k1.dAltitude + 2.0 * k2.dAltitude + 2.0 * k3.dAltitude + k4.dAltitude);
    state.speed += (fixedDt / 6.0) * (k1.dSpeed + 2.0 * k2.dSpeed + 2.0 * k3.dSpeed + k4.dSpeed);

    if (state.speed < 0.0)
    {
        state.speed = 0.0;
    }
    if (state.altitude < 0.0)
    {
        state.altitude = 0.0;
    }

    state.simTime += fixedDt;
    SyncDerivedTelemetry();
}