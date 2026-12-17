#pragma once

#include "HudData.hpp"
#include "../renderer/VulkanRenderer.hpp"

#include <cstdint>
#include <vector>

void BuildHudVertices(
    const HudData &data,
    uint32_t width,
    uint32_t height,
    std::vector<DebugLineVertex> &vertices);
