#pragma once

#include "AtmosphereISA.hpp"
#include "AeroAngles.hpp"
#include "../math/MathBase.hpp"

struct AircraftParams
{
    double massKg = 14000.0;
    double wingAreaM2 = 38.0;
    double maxThrustN = 110000.0;
    double gravityMps2 = 9.80665;

    double cl0 = 0.02;
    double clAlpha = 3.8;
    double alphaStallRad = 0.32;
    double cd0 = 0.022;
    double inducedDragK = 0.08;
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
    double liftForceN = 0.0;
    double dragForceN = 0.0;
    bool stalled = false;

    AeroAngles aero{};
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

    struct TransDeriv
    {
        Vec3 dPos;
        Vec3 dVel;
    };

    struct AeroForcesWorld
    {
        Vec3 liftForce{0.0, 0.0, 0.0};
        Vec3 dragForce{0.0, 0.0, 0.0};
        double liftMagN = 0.0;
        double dragMagN = 0.0;
        bool stalled = false;
        AeroAngles angles{};
    };

    AircraftParams params{};
    AircraftState state{};

    void UpdateOrientationFromCmd();
    AeroForcesWorld ComputeAeroForces(const Vec3& velWorld, double densityKgM3) const;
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