#include <iostream>
#include <iomanip>
#include <chrono>
#include <algorithm>

#include "platform/Win32Window.hpp"
#include "renderer/VulkanRenderer.hpp"
#include "sim/FlightSim.hpp"

int WINAPI wWinMain(HINSTANCE hInstance, HINSTANCE hPrevInstance, PWSTR pCmdLine, int nCmdShow)
{
    (void)hPrevInstance;
    (void)pCmdLine;

    Win32Window window(1280, 720);
    if (!window.Create(hInstance, nCmdShow, L"FigtherJetSym - Debug ISA + RK4"))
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
    catch (const std::exception& e)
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
    double currentPitch = sim.GetState().pitchRad;

    std::cout << "[INFO] Comandi debug: W/S = manetta, Su/Giu = beccheggio, R = reset\n";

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

        /* Input di test solo quando la finestra e' in primo piano */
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
                currentPitch = std::min(0.45, currentPitch + 0.35 * frameDt);
            }
            if (GetAsyncKeyState(VK_DOWN) & 0x8000)
            {
                currentPitch = std::max(-0.45, currentPitch - 0.35 * frameDt);
            }
            if (GetAsyncKeyState('R') & 0x8000)
            {
                sim.Reset();
                currentThrottle = sim.GetState().throttle;
                currentPitch = sim.GetState().pitchRad;
                std::cout << "[DEBUG] Simulazione resettata\n";
            }
        }

        sim.SetThrottle(currentThrottle);
        sim.SetPitchRad(currentPitch);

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
            const AircraftState& st = sim.GetState();
            std::cout << std::fixed << std::setprecision(2)
                      << "t=" << st.simTime << "s | "
                      << "h=" << st.altitude << "m | "
                      << "v=" << st.speed << "m/s | "
                      << "M=" << st.mach << " | "
                      << "rho=" << std::setprecision(4) << st.atm.densityKgM3 << " | "
                      << std::setprecision(1)
                      << "T=" << st.atm.temperatureK << "K | "
                      << "thr=" << std::setprecision(2) << st.throttle << " | "
                      << "pitch=" << (st.pitchRad * 180.0 / 3.14159265) << "deg\n";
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

            /* Cambia leggermente tono del clear in base alla quota normalizzata (0..20km) */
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