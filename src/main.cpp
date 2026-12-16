#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "math/MathBase.hpp"
#include "platform/Win32Window.hpp"
#include "renderer/VulkanRenderer.hpp"
#include "sim/FlightSim.hpp"

namespace
{
    constexpr double PI_VAL = 3.14159265358979323846;

    void BuildDebugScene(
        const AircraftState &st,
        double aspect,
        std::vector<DebugLineVertex> &outVerts,
        std::array<float, 16> &outMvp)
    {
        outVerts.clear();

        /* Griglia di riferimento a quota y = 0 centrata attorno alla posizione XZ */
        constexpr double cellSize = 200.0;
        constexpr int halfCells = 15;
        double centerX = std::floor(st.position.x / cellSize) * cellSize;
        double centerZ = std::floor(st.position.z / cellSize) * cellSize;
        double span = halfCells * cellSize;

        for (int i = -halfCells; i <= halfCells; ++i)
        {
            double offset = i * cellSize;
            float shade = (i % 5 == 0) ? 0.45f : 0.22f;
            float rCol = shade;
            float gCol = shade;
            float bCol = shade + 0.08f;

            float xFixed = static_cast<float>(centerX + offset);
            float zMin = static_cast<float>(centerZ - span);
            float zMax = static_cast<float>(centerZ + span);
            outVerts.push_back({{xFixed, 0.0f, zMin}, {rCol, gCol, bCol}});
            outVerts.push_back({{xFixed, 0.0f, zMax}, {rCol, gCol, bCol}});

            float zFixed = static_cast<float>(centerZ + offset);
            float xMin = static_cast<float>(centerX - span);
            float xMax = static_cast<float>(centerX + span);
            outVerts.push_back({{xMin, 0.0f, zFixed}, {rCol, gCol, bCol}});
            outVerts.push_back({{xMax, 0.0f, zFixed}, {rCol, gCol, bCol}});
        }

        /* Assi locali del velivolo nel frame mondo */
        Quat qNorm = st.orientation.normal();
        Vec3 noseDir = qNorm.rotate(Vec3{1.0, 0.0, 0.0}).normal();
        Vec3 upDir = qNorm.rotate(Vec3{0.0, 1.0, 0.0}).normal();
        Vec3 rightDir = qNorm.rotate(Vec3{0.0, 0.0, 1.0}).normal();

        constexpr double axisLen = 30.0;
        Vec3 p0 = st.position;
        Vec3 pNose = p0 + noseDir * axisLen;
        Vec3 pUp = p0 + upDir * (axisLen * 0.65);
        Vec3 pRight = p0 + rightDir * (axisLen * 0.85);

        float fx0 = static_cast<float>(p0.x);
        float fy0 = static_cast<float>(p0.y);
        float fz0 = static_cast<float>(p0.z);

        /* Muso (+X) rosso */
        outVerts.push_back({{fx0, fy0, fz0}, {1.0f, 0.25f, 0.25f}});
        outVerts.push_back({{static_cast<float>(pNose.x), static_cast<float>(pNose.y), static_cast<float>(pNose.z)}, {1.0f, 0.25f, 0.25f}});

        /* Dorso/Alto (+Y) verde */
        outVerts.push_back({{fx0, fy0, fz0}, {0.25f, 1.0f, 0.35f}});
        outVerts.push_back({{static_cast<float>(pUp.x), static_cast<float>(pUp.y), static_cast<float>(pUp.z)}, {0.25f, 1.0f, 0.35f}});

        /* Ala destra (+Z) azzurro */
        outVerts.push_back({{fx0, fy0, fz0}, {0.30f, 0.70f, 1.0f}});
        outVerts.push_back({{static_cast<float>(pRight.x), static_cast<float>(pRight.y), static_cast<float>(pRight.z)}, {0.30f, 0.70f, 1.0f}});

        /* Profilo schematico a freccia/ala */
        Vec3 wingLeft = p0 - noseDir * 14.0 - rightDir * 16.0;
        Vec3 wingRight = p0 - noseDir * 14.0 + rightDir * 16.0;

        outVerts.push_back({{static_cast<float>(pNose.x), static_cast<float>(pNose.y), static_cast<float>(pNose.z)}, {0.95f, 0.95f, 1.0f}});
        outVerts.push_back({{static_cast<float>(wingLeft.x), static_cast<float>(wingLeft.y), static_cast<float>(wingLeft.z)}, {0.95f, 0.95f, 1.0f}});

        outVerts.push_back({{static_cast<float>(pNose.x), static_cast<float>(pNose.y), static_cast<float>(pNose.z)}, {0.95f, 0.95f, 1.0f}});
        outVerts.push_back({{static_cast<float>(wingRight.x), static_cast<float>(wingRight.y), static_cast<float>(wingRight.z)}, {0.95f, 0.95f, 1.0f}});

        outVerts.push_back({{static_cast<float>(wingLeft.x), static_cast<float>(wingLeft.y), static_cast<float>(wingLeft.z)}, {0.95f, 0.95f, 1.0f}});
        outVerts.push_back({{static_cast<float>(wingRight.x), static_cast<float>(wingRight.y), static_cast<float>(wingRight.z)}, {0.95f, 0.95f, 1.0f}});

        /* Vettore velocita' (giallo) */
        Vec3 velEnd = p0 + st.velocity * 0.25;
        outVerts.push_back({{fx0, fy0, fz0}, {1.0f, 0.90f, 0.20f}});
        outVerts.push_back({{static_cast<float>(velEnd.x), static_cast<float>(velEnd.y), static_cast<float>(velEnd.z)}, {1.0f, 0.90f, 0.20f}});

        /* Camera chase dietro e leggermente sopra */
        Vec3 eye = p0 - noseDir * 90.0 + Vec3{0.0, 28.0, 0.0};
        Vec3 target = p0 + noseDir * 40.0;

        Mat4 view = LookAtRH(eye, target, Vec3{0.0, 1.0, 0.0});
        Mat4 proj = PerspectiveVulkanRH(PI_VAL / 3.0, std::max(0.1, aspect), 0.5, 25000.0);
        outMvp = (proj * view).toFloatArray();
    }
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

    std::vector<DebugLineVertex> debugVerts;
    std::array<float, 16> debugMvp{};
    debugVerts.reserve(256);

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

            double w = static_cast<double>(window.GetWidth());
            double h = static_cast<double>(window.GetHeight());
            BuildDebugScene(sim.GetState(), w / std::max(1.0, h), debugVerts, debugMvp);
            renderer.SetDebugLines(debugVerts, debugMvp);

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