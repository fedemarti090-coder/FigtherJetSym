#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

#include "math/MathBase.hpp"
#include "hub/Hud.hpp"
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

        Vec3 p0 = st.position;
        /* Vettore velocita' (giallo) */
        double velocityArrowLength = std::min(st.speed * 0.25, 80.0);
        Vec3 velEnd = p0 + st.velocity.normal() * velocityArrowLength;
        outVerts.push_back({
            {static_cast<float>(p0.x), static_cast<float>(p0.y), static_cast<float>(p0.z)},
            {1.0f, 0.90f, 0.20f}});
        outVerts.push_back({{static_cast<float>(velEnd.x), static_cast<float>(velEnd.y), static_cast<float>(velEnd.z)}, {1.0f, 0.90f, 0.20f}});

        /* Camera chase dietro e leggermente sopra */
        Quat qNorm = st.orientation.normal();
        Vec3 noseDir = qNorm.rotate(Vec3{1.0, 0.0, 0.0}).normal();
        Vec3 eye = p0 - noseDir * 90.0 + Vec3{0.0, 28.0, 0.0};
        Vec3 target = p0 + noseDir * 40.0;

        Mat4 view = LookAtRH(eye, target, Vec3{0.0, 1.0, 0.0});
        Mat4 proj = PerspectiveVulkanRH(PI_VAL / 3.0, std::max(0.1, aspect), 0.5, 25000.0);
        outMvp = (proj * view).toFloatArray();

        Vec3 cameraForward = (target - eye).normal();
        Vec3 cameraRight = cross(cameraForward, Vec3{0.0, 1.0, 0.0}).normal();
        Vec3 cameraUp = cross(cameraRight, cameraForward).normal();
        constexpr double crosshairDistance = 60.0;
        Vec3 crosshairCenter =
            eye + cameraForward * crosshairDistance +
            cameraUp * (0.5 * crosshairDistance * std::tan(PI_VAL / 6.0));
        constexpr double crosshairHalfSize = 1.0;
        constexpr double crosshairGap = 0.25;
        const std::array<float, 3> crosshairColor{0.25f, 0.95f, 0.85f};

        auto addCrosshairLine = [&](const Vec3 &a, const Vec3 &b)
        {
            outVerts.push_back({
                {static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z)},
                {crosshairColor[0], crosshairColor[1], crosshairColor[2]}});
            outVerts.push_back({
                {static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.z)},
                {crosshairColor[0], crosshairColor[1], crosshairColor[2]}});
        };

        addCrosshairLine(
            crosshairCenter - cameraRight * crosshairHalfSize,
            crosshairCenter - cameraRight * crosshairGap);
        addCrosshairLine(
            crosshairCenter + cameraRight * crosshairGap,
            crosshairCenter + cameraRight * crosshairHalfSize);
        addCrosshairLine(
            crosshairCenter - cameraUp * crosshairHalfSize,
            crosshairCenter - cameraUp * crosshairGap);
        addCrosshairLine(
            crosshairCenter + cameraUp * crosshairGap,
            crosshairCenter + cameraUp * crosshairHalfSize);
    }

    void BuildJetMesh(const AircraftState &st, std::vector<DebugLineVertex> &outVerts)
    {
        using Color = std::array<float, 3>;
        struct Triangle
        {
            Vec3 a;
            Vec3 b;
            Vec3 c;
            Color color;
            double depth;
        };

        const Color bodyTop{0.48f, 0.56f, 0.65f};
        const Color bodySide{0.31f, 0.39f, 0.48f};
        const Color bodyBottom{0.16f, 0.21f, 0.28f};
        const Color wingTop{0.39f, 0.48f, 0.57f};
        const Color wingBottom{0.22f, 0.28f, 0.35f};
        const Color finColor{0.34f, 0.43f, 0.52f};
        const Color canopy{0.08f, 0.48f, 0.62f};
        const Color exhaust{0.10f, 0.12f, 0.15f};

        const Quat orientation = st.orientation.normal();
        const Vec3 position = st.position;
        const Vec3 noseDir = orientation.rotate(Vec3{1.0, 0.0, 0.0}).normal();
        const Vec3 eye = position - noseDir * 90.0 + Vec3{0.0, 28.0, 0.0};
        const Vec3 target = position + noseDir * 40.0;
        const Vec3 cameraForward = (target - eye).normal();

        std::vector<Triangle> triangles;
        triangles.reserve(96);

        auto addTriangle = [&](const Vec3 &a, const Vec3 &b, const Vec3 &c, const Color &color)
        {
            Triangle triangle{
                position + orientation.rotate(a),
                position + orientation.rotate(b),
                position + orientation.rotate(c),
                color,
                0.0};
            Vec3 center = (triangle.a + triangle.b + triangle.c) / 3.0;
            triangle.depth = dot(center - eye, cameraForward);
            triangles.push_back(triangle);
        };

        auto addQuad = [&](const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d, const Color &color)
        {
            addTriangle(a, b, c, color);
            addTriangle(a, c, d, color);
        };

        const Vec3 nose{27.0, 0.0, 0.0};
        const std::array<std::array<Vec3, 6>, 3> fuselageRings = {{
            {{{13.0, 1.7, 0.0}, {13.0, 1.0, 1.7}, {13.0, -0.9, 1.7},
              {13.0, -1.5, 0.0}, {13.0, -0.9, -1.7}, {13.0, 1.0, -1.7}}},
            {{{-2.0, 2.5, 0.0}, {-2.0, 1.4, 2.6}, {-2.0, -1.2, 2.6},
              {-2.0, -1.8, 0.0}, {-2.0, -1.2, -2.6}, {-2.0, 1.4, -2.6}}},
            {{{-18.0, 1.7, 0.0}, {-18.0, 0.9, 1.7}, {-18.0, -0.8, 1.7},
              {-18.0, -1.2, 0.0}, {-18.0, -0.8, -1.7}, {-18.0, 0.9, -1.7}}}
        }};
        const std::array<Color, 6> fuselageColors = {
            bodyTop, bodySide, bodyBottom, bodyBottom, bodySide, bodyTop};

        for (size_t side = 0; side < fuselageRings[0].size(); ++side)
        {
            size_t next = (side + 1) % fuselageRings[0].size();
            addTriangle(nose, fuselageRings[0][side], fuselageRings[0][next], fuselageColors[side]);
        }

        for (size_t section = 0; section + 1 < fuselageRings.size(); ++section)
        {
            for (size_t side = 0; side < fuselageRings[section].size(); ++side)
            {
                size_t next = (side + 1) % fuselageRings[section].size();
                addQuad(
                    fuselageRings[section][side],
                    fuselageRings[section + 1][side],
                    fuselageRings[section + 1][next],
                    fuselageRings[section][next],
                    fuselageColors[side]);
            }
        }

        for (double side : {-1.0, 1.0})
        {
            addQuad(
                {8.0, -0.1, side * 2.0}, {-7.0, -0.2, side * 18.0},
                {-16.0, -0.4, side * 17.0}, {-8.0, -0.1, side * 2.0},
                wingTop);
            addQuad(
                {8.0, -0.1, side * 2.0}, {-8.0, -0.1, side * 2.0},
                {-16.0, -0.4, side * 17.0}, {-7.0, -0.2, side * 18.0},
                wingBottom);

            addQuad(
                {-11.0, 0.5, side * 1.4}, {-16.0, 0.5, side * 7.5},
                {-20.0, 0.4, side * 7.0}, {-18.0, 0.5, side * 1.4},
                bodyTop);

            addQuad(
                {-12.0, 1.2, side * 1.1}, {-18.0, 7.0, side * 2.4},
                {-21.0, 6.0, side * 2.4}, {-18.0, 1.2, side * 1.1},
                finColor);
            addTriangle(
                {-12.0, 1.2, side * 1.1}, {-21.0, 6.0, side * 2.4},
                {-21.0, 1.2, side * 1.1}, bodySide);
        }

        addTriangle({14.0, 1.6, 0.0}, {7.0, 4.0, 0.0}, {0.0, 2.3, 1.4}, canopy);
        addTriangle({14.0, 1.6, 0.0}, {0.0, 2.3, 1.4}, {1.0, 1.8, 1.5}, canopy);
        addTriangle({14.0, 1.6, 0.0}, {0.0, 2.3, -1.4}, {7.0, 4.0, 0.0}, canopy);
        addTriangle({14.0, 1.6, 0.0}, {1.0, 1.8, -1.5}, {0.0, 2.3, -1.4}, canopy);

        for (double side : {-1.0, 1.0})
        {
            Vec3 center{-18.5, -0.1, side * 0.9};
            std::array<Vec3, 6> ring{};
            for (size_t i = 0; i < ring.size(); ++i)
            {
                double angle = 2.0 * PI_VAL * static_cast<double>(i) / static_cast<double>(ring.size());
                ring[i] = Vec3{-18.5, center.y + 0.45 * std::cos(angle), center.z + 0.45 * std::sin(angle)};
            }
            for (size_t i = 0; i < ring.size(); ++i)
            {
                addTriangle(center, ring[i], ring[(i + 1) % ring.size()], exhaust);
            }
        }

        std::sort(triangles.begin(), triangles.end(), [](const Triangle &a, const Triangle &b)
        {
            return a.depth < b.depth;
        });

        outVerts.clear();
        outVerts.reserve(triangles.size() * 3);
        for (const Triangle &triangle : triangles)
        {
            for (const Vec3 &vertex : {triangle.a, triangle.b, triangle.c})
            {
                outVerts.push_back({
                    {static_cast<float>(vertex.x), static_cast<float>(vertex.y), static_cast<float>(vertex.z)},
                    {triangle.color[0], triangle.color[1], triangle.color[2]}});
            }
        }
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
    double currentSpeedControlInput = 0.0;
    double currentPitchRate = 0.0;
    double currentYawRate = 0.0;
    bool prevResetDown = false;
    bool prevModeToggleDown = false;
    bool mouseControlActive = false;
    bool hasMouseSample = false;
    POINT previousMousePosition{};

    std::vector<DebugLineVertex> debugVerts;
    std::vector<DebugLineVertex> meshVerts;
    std::vector<DebugLineVertex> hudVerts;
    std::array<float, 16> debugMvp{};
    debugVerts.reserve(512);
    meshVerts.reserve(300);
    hudVerts.reserve(4096);

    std::cout << "[INFO] Modalita arcade: mouse per assetto, W accelera, S frena; M alterna la fisica, R reset\n"
              << "[INFO] Mirino neutro: centro orizzontale, 25% dall'alto\n";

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
            bool accelerateDown = (GetAsyncKeyState('W') & 0x8000) != 0;
            bool brakeDown = (GetAsyncKeyState('S') & 0x8000) != 0;

            bool modeToggleDown = (GetAsyncKeyState('M') & 0x8000) != 0;
            if (modeToggleDown && !prevModeToggleDown)
            {
                sim.SetArcadeMode(!sim.IsArcadeMode());
                std::cout << "[INFO] Modello di volo: "
                          << (sim.IsArcadeMode() ? "arcade\n" : "aerodinamico\n");
            }
            prevModeToggleDown = modeToggleDown;

            if (sim.IsArcadeMode())
            {
                currentSpeedControlInput = accelerateDown ? 1.0 : (brakeDown ? -1.0 : 0.0);
                sim.SetSpeedControlInput(currentSpeedControlInput);
            }
            else
            {
                currentSpeedControlInput = 0.0;
                sim.SetSpeedControlInput(0.0);
                if (accelerateDown)
                {
                    currentThrottle = std::min(1.0, currentThrottle + 0.5 * frameDt);
                }
                if (brakeDown)
                {
                    currentThrottle = std::max(0.0, currentThrottle - 0.5 * frameDt);
                }
            }

            currentPitchRate = 0.0;
            currentYawRate = 0.0;
            int clientWidth = window.GetWidth();
            int clientHeight = window.GetHeight();
            if (clientWidth > 0 && clientHeight > 0)
            {
                POINT mousePosition{};
                if (!GetCursorPos(&mousePosition) || !ScreenToClient(window.GetHandle(), &mousePosition))
                {
                    std::cerr << "[ERR] Impossibile leggere la posizione del mouse nella finestra.\n";
                    return -1;
                }

                bool insideClient =
                    mousePosition.x >= 0 && mousePosition.x < clientWidth &&
                    mousePosition.y >= 0 && mousePosition.y < clientHeight;
                bool mouseMoved = hasMouseSample &&
                    (mousePosition.x != previousMousePosition.x ||
                     mousePosition.y != previousMousePosition.y);
                if (insideClient && mouseMoved)
                {
                    mouseControlActive = true;
                }

                if (insideClient && mouseControlActive)
                {
                    double centerX = static_cast<double>(clientWidth) * 0.5;
                    double centerY = static_cast<double>(clientHeight) * 0.25;
                    double inputX = std::clamp(
                        (mousePosition.x - centerX) / centerX,
                        -1.0,
                        1.0);
                    double inputY = std::clamp(
                        -(mousePosition.y - centerY) / (static_cast<double>(clientHeight) * 0.75),
                        -1.0,
                        1.0);

                    constexpr double MOUSE_DEADZONE = 0.05;
                    if (std::abs(inputX) <= MOUSE_DEADZONE)
                    {
                        inputX = 0.0;
                    }
                    if (std::abs(inputY) <= MOUSE_DEADZONE)
                    {
                        inputY = 0.0;
                    }

                    currentYawRate = -inputX;
                    currentPitchRate = inputY;
                }

                previousMousePosition = mousePosition;
                hasMouseSample = true;
            }

            bool resetDown = (GetAsyncKeyState('R') & 0x8000) != 0;
            if (resetDown && !prevResetDown)
            {
                sim.Reset();
                currentThrottle = sim.GetState().throttle;
                currentPitchRate = 0.0;
                currentYawRate = 0.0;
                accumulator = 0.0;
                std::cout << "[DEBUG] Simulazione resettata\n";
            }
            prevResetDown = resetDown;
        }
        else
        {
            currentSpeedControlInput = 0.0;
            sim.SetSpeedControlInput(0.0);
            currentPitchRate = 0.0;
            currentYawRate = 0.0;
            hasMouseSample = false;
        }

        sim.SetThrottle(currentThrottle);
        sim.SetPitchRateCmdRadS(currentPitchRate);
        sim.SetYawRateCmdRadS(currentYawRate);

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
                      << "mode=" << (sim.IsArcadeMode() ? "arcade" : "aero") << " | "
                      << (sim.IsArcadeMode() ? "accel=" : "thr=")
                      << (sim.IsArcadeMode() ? st.speedControlInput : st.throttle) << " | "
                      << "pCmd=" << st.pitchRateCmdRadS << "rad/s | "
                      << "yCmd=" << st.yawRateCmdRadS << "rad/s\n";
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
            BuildJetMesh(sim.GetState(), meshVerts);
            const AircraftState &aircraft = sim.GetState();
            HudData hudData{
                aircraft.speed,
                aircraft.altitude,
                aircraft.mach,
                aircraft.verticalSpeed,
                aircraft.gForce,
                aircraft.throttle,
                aircraft.speedControlInput,
                sim.IsArcadeMode()};
            BuildHudVertices(
                hudData,
                static_cast<uint32_t>(window.GetWidth()),
                static_cast<uint32_t>(window.GetHeight()),
                hudVerts);
            renderer.SetDebugLines(debugVerts, debugMvp);
            renderer.SetDebugMesh(meshVerts);
            renderer.SetHudVertices(hudVerts);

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