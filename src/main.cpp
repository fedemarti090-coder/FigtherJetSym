#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>

#include "platform/Win32Window.hpp"
#include "renderer/VulkanRenderer.hpp"
#include "sim/FlightSim.hpp"

namespace
{
    constexpr double PI_VAL = 3.14159265358979323846;
}

int WINAPI wWinMain(HINSTANCE hInstance, HINSTANCE hPrevInstance, PWSTR pCmdLine, int nCmdShow)
{
    (void)hPrevInstance;
    (void)pCmdLine;

    Win32Window window(1280, 720);
    if (!window.Create(hInstance, nCmdShow, L"FigtherJetSym - Debug 3-DOF + ISA + RK4"))
    {
        std::cerr << "[ERR] Creazione finestra Win32 fallita\n";
        return -1;
    }

    VulkanRenderer renderer;
    try
    {
        renderer.Init(
            window.GetHandle(),
            window.GetInstance(),
            static_cast<uint32_t>(window.GetWidth()),
            static_cast<uint32_t>(window.GetHeight()));
    }
    catch (const std::exception &e)
    {
        std::cerr << "[ERR] Vulkan init: " << e.what() << "\n";
        MessageBoxA(window.GetHandle(), e.what(), "Errore Critico Vulkan", MB_OK | MB_ICONERROR);
        return -1;
    }

    FlightSim sim;
    sim.Reset();

    constexpr double FIXED_DT = 1.0 / 120.0;
    constexpr double MAX_FRAME_DT = 0.05;
    constexpr double TELEMETRY_INTERVAL = 0.25;

    using Clock = std::chrono::steady_clock;
    auto previousTime = Clock::now();
    double accumulator = 0.0;
    double telemetryTimer = 0.0;

    double currentThrottle = sim.GetState().throttle;
    double currentPitch = sim.GetState().pitchCmdRad;
    double currentYaw = sim.GetState().yawCmdRad;
    bool prevResetDown = false;

    std::cout << "[INFO] Comandi 3-DOF: W/S = manetta, Su/Giu = pitch, A/D = yaw, R = reset\n";

    while (!window.ShouldClose())
    {
        window.PollEvents();
        if (window.ShouldClose())
        {
            break;
        }

        auto currentTime = Clock::now();
        double frameDt = std::chrono::duration<double>(currentTime - previousTime).count();
        previousTime = currentTime;
        frameDt = std::min(frameDt, MAX_FRAME_DT);

        if (GetForegroundWindow() == window.GetHandle())
        {
            if (GetAsyncKeyState('W') & 0x8000)
            {
                currentThrottle = std::min(1.0, currentThrottle + 0.5 * frameDt);
            }
            if (GetAsyncKeyState('S') & 0x8000)
            {
                currentThrottle = std::max(0.0, currentThrottle - 0.5 * frameDt);
            }
            if (GetAsyncKeyState(VK_UP) & 0x8000)
            {
                currentPitch = std::min(0.75, currentPitch + 0.45 * frameDt);
            }
            if (GetAsyncKeyState(VK_DOWN) & 0x8000)
            {
                currentPitch = std::max(-0.75, currentPitch - 0.45 * frameDt);
            }
            if (GetAsyncKeyState('A') & 0x8000)
            {
                currentYaw = std::min(1.5, currentYaw + 0.65 * frameDt);
            }
            if (GetAsyncKeyState('D') & 0x8000)
            {
                currentYaw = std::max(-1.5, currentYaw - 0.65 * frameDt);
            }

            bool resetDown = (GetAsyncKeyState('R') & 0x8000) != 0;
            if (resetDown && !prevResetDown)
            {
                sim.Reset();
                currentThrottle = sim.GetState().throttle;
                currentPitch = sim.GetState().pitchCmdRad;
                currentYaw = sim.GetState().yawCmdRad;
                accumulator = 0.0;
                std::cout << "[DEBUG] Simulazione resettata\n";
            }
            prevResetDown = resetDown;
        }

        sim.SetThrottle(currentThrottle);
        sim.SetPitchCmdRad(currentPitch);
        sim.SetYawCmdRad(currentYaw);

        accumulator += frameDt;
        while (accumulator >= FIXED_DT)
        {
            sim.Step(FIXED_DT);
            accumulator -= FIXED_DT;
        }

        telemetryTimer += frameDt;
        if (telemetryTimer >= TELEMETRY_INTERVAL)
        {
            telemetryTimer = 0.0;
            const AircraftState &st = sim.GetState();
            std::cout << std::fixed << std::setprecision(1)
                      << "t=" << st.simTime << "s | "
                      << "pos=(" << st.position.x << "," << st.position.y << "," << st.position.z << ") | "
                      << "vel=(" << st.velocity.x << "," << st.velocity.y << "," << st.velocity.z << ") | "
                      << "v=" << st.speed << "m/s | "
                      << std::setprecision(2)
                      << "M=" << st.mach << " | "
                      << "thr=" << st.throttle << " | "
                      << "p=" << (st.pitchCmdRad * 180.0 / PI_VAL) << "deg | "
                      << "y=" << (st.yawCmdRad * 180.0 / PI_VAL) << "deg\n";
        }

        if (!window.IsMinimized())
        {
            if (window.WasResized())
            {
                renderer.RecreateSwapChain(
                    static_cast<uint32_t>(window.GetWidth()),
                    static_cast<uint32_t>(window.GetHeight()));
                window.ResetResizedFlag();
            }

            float altFactor = static_cast<float>(std::clamp(sim.GetState().altitude / 20000.0, 0.0, 1.0));
            float r = 0.06f * (1.0f - altFactor) + 0.01f * altFactor;
            float g = 0.14f * (1.0f - altFactor) + 0.03f * altFactor;
            float b = 0.28f * (1.0f - altFactor) + 0.12f * altFactor;

            renderer.DrawFrame(
                static_cast<uint32_t>(window.GetWidth()),
                static_cast<uint32_t>(window.GetHeight()),
                r, g, b);
        }
    }

    renderer.WaitIdle();
    return 0;
}