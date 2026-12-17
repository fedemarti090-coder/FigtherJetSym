#include "sim/FlightSim.hpp"
#include <cmath>
#include <algorithm>

void FlightSim::Reset()
{
    state = AircraftState{};
}

void FlightSim::Step(double fixedDt)
{
    state.simTime += fixedDt;
    double speedOfSound = std::max(295.0, 340.29 - 0.004 * state.altitude);
    state.mach = state.speed / speedOfSound;
}