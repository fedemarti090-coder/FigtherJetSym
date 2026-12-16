#pragma once

struct AircraftState
{
    double simTime = 0.0;
    double altitude = 0.0;
    double speed = 0.0;
    double verticalSpeed = 0.0;
    double pitchRad = 0.0;
    double mach = 0.0;
    double throttle = 0.0;
};

class FlightSim
{
private:
    AircraftState state{};

public:
    void Reset();
    void Step(double fixedDt);
    const AircraftState& GetState() const { return state; }
};