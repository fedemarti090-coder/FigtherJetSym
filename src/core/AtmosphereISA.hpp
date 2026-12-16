#pragma once

#include <cmath>

struct AtmosphereData
{
    double temperatureK = 288.15;  // [K]
    double pressurePa = 101325.0;  // [Pa]
    double densityKgM3 = 1.225;    // [kg/m^3]
    double speedOfSound = 340.294; // [m/s]
};

class AtmosphereISA
{
private:
    static constexpr double T0 = 288.15;
    static constexpr double P0 = 101325.0;
    static constexpr double G0 = 9.80665;
    static constexpr double R_AIR = 287.05287;
    static constexpr double GAMMA = 1.4;

    static void IntegrateLayer(double dh, double lapseRate, double &temp, double &pressure)
    {
        if (std::abs(lapseRate) > 1e-12)
        {
            double newTemp = temp + lapseRate * dh;
            double exponent = -G0 / (lapseRate * R_AIR);
            pressure = pressure * std::pow(newTemp / temp, exponent);
            temp = newTemp;
        }
        else
        {
            pressure = pressure * std::exp((-G0 * dh) / (R_AIR * temp));
        }
    }

public:
    static AtmosphereData Evaluete(double altitudeMeters){
        double h = std::max(0.0, altitudeMeters);
        double temp = T0;
        double pressure = P0;

        // Troposfera 0m -> 11000m
        if (h <= 11000.0)
        {
            IntegrateLayer(h, -0.0065, temp, pressure);
        }
        else
        {
            IntegrateLayer(11000.0, -0.0065, temp, pressure);

            //Tropopause 11000m -> 20000m
            if (h <= 20000.0)
            {
                IntegrateLayer(h - 11000.0, 0.0, temp, pressure);
            }
            else
            {
                IntegrateLayer(9000.0, 0.0, temp, pressure);

                //Stratosfera 11000m -> 20000m
                double h3 = std::min(h, 32000.0);
                IntegrateLayer(h3 - 20000.0, 0.0010, temp, pressure);
            }
        }

        double density = pressure / (R_AIR * temp);
        double speedOfSound = std::sqrt(GAMMA * R_AIR * temp);

        return AtmosphereData{temp, pressure, density, speedOfSound};
    }
};