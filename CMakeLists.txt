cmake_minimum_required(VERSION 3.20)
project(FigtherJetSym LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(FigtherJetSym
    src/main.cpp
    src/math/MathBase.hpp
    src/platform/Win32Window.hpp
    src/platform/Win32Window.cpp
    src/renderer/VulkanRenderer.hpp
    src/renderer/VulkanRenderer.cpp
    src/sim/FlightSim.hpp
    src/sim/FlightSim.cpp
    src/hub/HudData.hpp
    src/hub/Hud.hpp
    src/hub/Hud.cpp
    src/sim/AtmosphereISA.hpp
    src/sim/AeroAngles.hpp
)

add_custom_command(TARGET FigtherJetSym POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory
        "$<TARGET_FILE_DIR:FigtherJetSym>/shaders/build"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/src/renderer/shaders/build/debug_line.vert.spv"
        "$<TARGET_FILE_DIR:FigtherJetSym>/shaders/build/debug_line.vert.spv"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/src/renderer/shaders/build/debug_line.frag.spv"
        "$<TARGET_FILE_DIR:FigtherJetSym>/shaders/build/debug_line.frag.spv"
)

target_include_directories(FigtherJetSym PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_compile_definitions(FigtherJetSym PRIVATE
    NOMINMAX
    WIN32_LEAN_AND_MEAN
)

set(Vulkan_ROOT "$ENV{VULKAN_SDK}")
find_package(Vulkan REQUIRED)

target_link_libraries(FigtherJetSym PRIVATE
    Vulkan::Vulkan
    user32
    gdi32
)

if(MSVC)
    target_link_options(FigtherJetSym PRIVATE "/SUBSYSTEM:CONSOLE")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    if(MINGW)
        target_link_options(FigtherJetSym PRIVATE "-municode")
    endif()
endif()