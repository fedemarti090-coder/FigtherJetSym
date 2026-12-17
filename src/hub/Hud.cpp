#include "Hud.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <string_view>

namespace
{
    constexpr std::array<float, 3> HUD_GREEN{0.52f, 0.78f, 0.39f};
    constexpr std::array<float, 3> HUD_DIM_GREEN{0.20f, 0.40f, 0.22f};

    using Glyph = std::array<std::string_view, 7>;

    Glyph GetGlyph(char character)
    {
        switch (character)
        {
        case 'A': return {".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"};
        case 'B': return {"####.", "#...#", "#...#", "####.", "#...#", "#...#", "####."};
        case 'C': return {".####", "#....", "#....", "#....", "#....", "#....", ".####"};
        case 'D': return {"####.", "#...#", "#...#", "#...#", "#...#", "#...#", "####."};
        case 'E': return {"#####", "#....", "#....", "####.", "#....", "#....", "#####"};
        case 'F': return {"#####", "#....", "#....", "####.", "#....", "#....", "#...."};
        case 'G': return {".####", "#....", "#....", "#.###", "#...#", "#...#", ".###."};
        case 'H': return {"#...#", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"};
        case 'I': return {"###", ".#.", ".#.", ".#.", ".#.", ".#.", "###"};
        case 'J': return {"..###", "...#.", "...#.", "...#.", "...#.", "#..#.", ".##.."};
        case 'L': return {"#....", "#....", "#....", "#....", "#....", "#....", "#####"};
        case 'M': return {"#...#", "##.##", "#.#.#", "#.#.#", "#...#", "#...#", "#...#"};
        case 'N': return {"#...#", "##..#", "##..#", "#.#.#", "#..##", "#..##", "#...#"};
        case 'O': return {".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."};
        case 'P': return {"####.", "#...#", "#...#", "####.", "#....", "#....", "#...."};
        case 'R': return {"####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"};
        case 'S': return {".####", "#....", "#....", ".###.", "....#", "....#", "####."};
        case 'T': return {"#####", "..#..", "..#..", "..#..", "..#..", "..#..", "..#.."};
        case 'U': return {"#...#", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."};
        case 'V': return {"#...#", "#...#", "#...#", "#...#", "#...#", ".#.#.", "..#.."};
        case '0': return {".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."};
        case '1': return {"..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."};
        case '2': return {".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"};
        case '3': return {"####.", "....#", "....#", ".###.", "....#", "....#", "####."};
        case '4': return {"...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."};
        case '5': return {"#####", "#....", "#....", "####.", "....#", "....#", "####."};
        case '6': return {".###.", "#....", "#....", "####.", "#...#", "#...#", ".###."};
        case '7': return {"#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."};
        case '8': return {".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."};
        case '9': return {".###.", "#...#", "#...#", ".####", "....#", "....#", ".###."};
        case '.': return {"...", "...", "...", "...", "...", ".#.", ".#."};
        case '+': return {".....", "..#..", "..#..", "#####", "..#..", "..#..", "....."};
        case '-': return {".....", ".....", ".....", "#####", ".....", ".....", "....."};
        case '/': return {"....#", "...#.", "...#.", "..#..", ".#...", ".#...", "#...."};
        default: return {".....", ".....", ".....", ".....", ".....", ".....", "....."};
        }
    }

    void AddLine(
        std::vector<DebugLineVertex> &vertices,
        double x1,
        double y1,
        double x2,
        double y2,
        const std::array<float, 3> &color,
        uint32_t width,
        uint32_t height)
    {
        const auto makeVertex = [&](double x, double y)
        {
            return DebugLineVertex{
                {
                    static_cast<float>(2.0 * x / width - 1.0),
                    static_cast<float>(2.0 * y / height - 1.0),
                    0.0f
                },
                {color[0], color[1], color[2]}
            };
        };
        vertices.push_back(makeVertex(x1, y1));
        vertices.push_back(makeVertex(x2, y2));
    }

    void AddText(
        std::vector<DebugLineVertex> &vertices,
        std::string_view text,
        double x,
        double y,
        double scale,
        const std::array<float, 3> &color,
        uint32_t width,
        uint32_t height)
    {
        double penX = x;
        for (char character : text)
        {
            if (character == ' ')
            {
                penX += 4.0 * scale;
                continue;
            }

            Glyph glyph = GetGlyph(character);
            for (size_t row = 0; row < glyph.size(); ++row)
            {
                size_t column = 0;
                while (column < glyph[row].size())
                {
                    while (column < glyph[row].size() && glyph[row][column] != '#')
                    {
                        ++column;
                    }
                    size_t runStart = column;
                    while (column < glyph[row].size() && glyph[row][column] == '#')
                    {
                        ++column;
                    }
                    if (runStart < column)
                    {
                        AddLine(
                            vertices,
                            penX + runStart * scale,
                            y + (row + 0.5) * scale,
                            penX + column * scale,
                            y + (row + 0.5) * scale,
                            color,
                            width,
                            height);
                    }
                }
            }
            penX += 6.0 * scale;
        }
    }

    std::string FormatNumber(double value, int precision, int width = 0, bool showPositive = false)
    {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(precision);
        if (showPositive)
        {
            stream << std::showpos;
        }
        stream << std::internal << std::setfill('0') << std::setw(width) << value;
        return stream.str();
    }

    void AddCorner(
        std::vector<DebugLineVertex> &vertices,
        double x,
        double y,
        double horizontalDirection,
        double verticalDirection,
        uint32_t width,
        uint32_t height)
    {
        constexpr double length = 22.0;
        AddLine(vertices, x, y, x + horizontalDirection * length, y, HUD_DIM_GREEN, width, height);
        AddLine(vertices, x, y, x, y + verticalDirection * length, HUD_DIM_GREEN, width, height);
    }
}

void BuildHudVertices(
    const HudData &data,
    uint32_t width,
    uint32_t height,
    std::vector<DebugLineVertex> &vertices)
{
    vertices.clear();
    if (width == 0 || height == 0)
    {
        return;
    }

    constexpr double scale = 2.2;
    constexpr double margin = 30.0;
    const double right = static_cast<double>(width) - margin;
    const double bottom = static_cast<double>(height) - margin;

    AddCorner(vertices, margin, margin, 1.0, 1.0, width, height);
    AddCorner(vertices, right, margin, -1.0, 1.0, width, height);
    AddCorner(vertices, margin, bottom, 1.0, -1.0, width, height);
    AddCorner(vertices, right, bottom, -1.0, -1.0, width, height);

    const double leftX = margin + 32.0;
    const double rightTextX = std::max(leftX + 200.0, right - 220.0);
    const double topY = margin + 32.0;
    const double lineStep = 21.0;

    AddText(vertices, "SPD " + FormatNumber(data.speedMps, 0, 4) + " M/S",
            leftX, topY, scale, HUD_GREEN, width, height);
    AddText(vertices, "MACH " + FormatNumber(data.mach, 2),
            leftX, topY + lineStep, scale, HUD_DIM_GREEN, width, height);
    AddText(vertices, "V/S " + FormatNumber(data.verticalSpeedMps, 1, 6, true) + " M/S",
            leftX, topY + 2.0 * lineStep, scale, HUD_DIM_GREEN, width, height);

    AddText(vertices, "ALT " + FormatNumber(data.altitudeM, 0, 5) + " M",
            rightTextX, topY, scale, HUD_GREEN, width, height);
    AddText(vertices, std::string("MODE ") + (data.arcadeMode ? "ARCADE" : "AERO"),
            rightTextX, topY + lineStep, scale, HUD_DIM_GREEN, width, height);

    const std::string gText = "G " + FormatNumber(data.gForce, 1, 4) + " G";
    const double gTextWidth = gText.size() * 6.0 * scale;
    AddText(vertices, gText, right - gTextWidth - 10.0, bottom - 25.0,
            scale, HUD_GREEN, width, height);

    if (data.arcadeMode)
    {
        int acceleration = static_cast<int>(std::round(data.speedControlInput * 100.0));
        AddText(vertices, "ACC " + std::to_string(acceleration) + " PCT",
                leftX, bottom - 25.0, scale, HUD_DIM_GREEN, width, height);
    }
    else
    {
        int throttle = static_cast<int>(std::round(data.throttle * 100.0));
        AddText(vertices, "THR " + std::to_string(throttle) + " PCT",
                leftX, bottom - 25.0, scale, HUD_DIM_GREEN, width, height);
    }
}
