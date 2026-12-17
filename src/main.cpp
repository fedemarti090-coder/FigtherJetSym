#include <iostream>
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
    if (!window.Create(hInstance, nCmdShow, L"FigtherJetSym - Vulkan Base"))
    {
        std::cerr << "Errore creazione finestra Win32\n";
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
        MessageBoxA(window.GetHandle(), e.what(), "Errore Critico Vulkan", MB_OK | MB_ICONERROR);
        return -1;
    }

    FlightSim sim;
    sim.Reset();

    constexpr double FIXED_DT = 1.0 / 120.0;
    constexpr double MAX_FRAME_DT = 0.05;

    using Clock = std::chrono::steady_clock;
    auto previousTime = Clock::now();
    double accumulator = 0.0;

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
        accumulator += frameDt;

        while (accumulator >= FIXED_DT)
        {
            sim.Step(FIXED_DT);
            accumulator -= FIXED_DT;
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

            renderer.DrawFrame(
                static_cast<uint32_t>(window.GetWidth()),
                static_cast<uint32_t>(window.GetHeight()),
                0.08f, 0.14f, 0.24f);
        }
    }

    renderer.WaitIdle();
    return 0;
}