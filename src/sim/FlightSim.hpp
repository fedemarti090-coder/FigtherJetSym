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

    double cl0 = 0.40;
    double clAlpha = 3.8;
    double alphaStallRad = 0.32;
    double cd0 = 0.022;
    double inducedDragK = 0.08;
    double cyBeta = -0.8;
    double attitudeResponseRate = 4.0;
    double pitchLevelRate = 1.2;
    double rollResponseRate = 5.0;
    double maxPitchRateRadS = 1.0;
    double maxYawRateRadS = 1.0;
    double maxBankRad = 0.8;
    double arcadeMaxSpeedMps = 1000.0;
    double arcadeAccelerationMps2 = 200.0;
    double arcadeBrakeMps2 = 200.0;
    double arcadeDragMps2 = 0.0;
};

struct AircraftState
{
    double simTime = 0.0;
    Vec3 position{0.0, 1500.0, 0.0};
    Vec3 velocity{130.0, 0.0, 0.0};
    Quat orientation{1.0, 0.0, 0.0, 0.0};
    double throttle = 0.70;
    double speedControlInput = 0.0;
    double pitchRateCmdRadS = 0.0;
    double yawRateCmdRadS = 0.0;

    double altitude = 1500.0;
    double speed = 130.0;
    double verticalSpeed = 0.0;
    double gForce = 1.0;
    double mach = 0.0;
    double dynamicPressure = 0.0;
    double liftForceN = 0.0;
    double dragForceN = 0.0;
    double sideForceN = 0.0;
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
        Vec3 sideForce{0.0, 0.0, 0.0};
        double liftMagN = 0.0;
        double dragMagN = 0.0;
        double sideForceN = 0.0;
        bool stalled = false;
        AeroAngles angles{};
    };

    AircraftParams params{};
    AircraftState state{};
    bool arcadeMode = true;
    double actualPitchRateRadS = 0.0;
    double actualYawRateRadS = 0.0;
    double actualPitchRad = 0.0;
    double actualYawRad = 0.0;
    double actualRollRad = 0.0;

    void AdvanceOrientation(double dt);
    void StepArcade(double fixedDt);
    AeroForcesWorld ComputeAeroForces(const Vec3& velWorld, double densityKgM3) const;
    TransDeriv ComputeDerivatives(double t, const TransState& s) const;
    void SyncDerivedTelemetry();

public:
    void Reset();
    void SetThrottle(double value);
    void SetSpeedControlInput(double value);
    void SetPitchRateCmdRadS(double radPerSecond);
    void SetYawRateCmdRadS(double radPerSecond);
    void SetArcadeMode(bool enabled);
    bool IsArcadeMode() const { return arcadeMode; }
    void Step(double fixedDt);
    const AircraftState& GetState() const { return state; }
};
