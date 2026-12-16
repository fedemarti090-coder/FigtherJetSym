#pragma once

#include "AtmosphereISA.hpp"

struct AircraftParams
{
    double massKg = 14000.0;
    double wingAreaM2 = 38.0;
    double maxThrustN = 110000.0;
    double baseCd0 = 0.025;
    double clSlope = 4.2;
    double gammaClimb = 0.0;
};

struct AircraftState
{
    double simTime = 0.0;
    double altitude = 0.0;
    double speed = 0.0;
    double verticalSpeed = 0.0;
    double pitchRad = 0.0;
    double mach = 0.0;
    double dynamicPressure = 0.0;
    double throttle = 0.85;
    AtmosphereData atm{};
};

class FlightSim
{
private:
    struct KinState
    {
        double altitude = 0.0;
        double speed = 0.0;
    };

    struct KinDeriv
    {
        double dAltitude = 0.0;
        double dSpeed = 0.0;
    };

    AircraftParams params{};
    AircraftState state{};

    KinDeriv ComputeDerivatives(double t, const KinState &s) const;
    void SyncDerivedTelemetry();

public:
    void Reset();
    void SetThrottle(double value);
    void SetPitchRad(double rad);
    void Step(double fixedDt);
    const AircraftState &GetState() const { return state; }
};