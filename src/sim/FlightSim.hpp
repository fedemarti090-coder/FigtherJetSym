#pragma once

#include "AtmosphereISA.hpp"
#include "../core/MathBase.hpp"

struct AircraftParams
{
    double massKg = 14000.0;
    double maxThrustN = 110000.0;
    double gravityMps2 = 9.80665;
};

struct AircraftState
{
    double simTime = 0.0;
    Vec3 position{0.0, 1500.0, 0.0};
    Vec3 velocity{130.0, 0.0, 0.0};
    Quat orientation{1.0, 0.0, 0.0, 0.0};
    double throttle = 0.70;
    double pitchCmdRad = 0.0;
    double yawCmdRad = 0.0;

    double altitude = 1500.0;
    double speed = 130.0;
    double verticalSpeed = 0.0;
    double mach = 0.0;
    double dynamicPressure = 0.0;
    AtmosphereData atm{};
};

class FlightSim
{
private:
    struct TransState
    {
        Vec3 pos;
        Vec3 vel;
    };

    struct TransDeriv{
        Vec3 dPos;
        Vec3 dVel;
    };

    AircraftParams params{};
    AircraftState state{};

    void UpdateOrientationFromCmd();
    TransDeriv ComputeDerivatives(double t, const TransState& s) const;
    void SyncDerivedTelemetry();

public:
    void Reset();
    void SetThrottle(double value);
    void SetPitchCmdRad(double rad);
    void SetYawCmdRad(double rad);
    void Step(double fixedDt);
    const AircraftState& GetState() const { return state; }
};