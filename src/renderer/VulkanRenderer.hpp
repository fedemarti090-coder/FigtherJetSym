#pragma once

#define VK_USE_PLATFORM_WIN32_KHR
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>
#include <vulkan/vulkan.h>
#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

struct DebugLineVertex
{
    float pos[3];
    float color[3];
};

class VulkanRenderer
{
private:
    static constexpr int MAX_FRAMES_IN_FLIGHT = 2;
    static constexpr uint32_t MAX_DEBUG_LINE_VERTICES = 8192;
    static constexpr uint32_t MAX_DEBUG_MESH_VERTICES = 4096;
    static constexpr uint32_t MAX_HUD_VERTICES = 32768;

    VkInstance instance = VK_NULL_HANDLE;
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    uint32_t graphicsQueueFamily = 0;
    VkQueue graphicsQueue = VK_NULL_HANDLE;

    VkSwapchainKHR swapChain = VK_NULL_HANDLE;
    std::vector<VkImage> swapChainImages;
    std::vector<VkImageView> swapChainImageViews;
    VkFormat swapChainImageFormat = VK_FORMAT_B8G8R8A8_SRGB;
    VkExtent2D swapChainExtent{};
    VkFormat depthFormat = VK_FORMAT_D32_SFLOAT;
    std::vector<VkImage> depthImages;
    std::vector<VkDeviceMemory> depthImageMemories;
    std::vector<VkImageView> depthImageViews;

    VkRenderPass renderPass = VK_NULL_HANDLE;
    std::vector<VkFramebuffer> swapChainFramebuffers;

    VkPipelineLayout linePipelineLayout = VK_NULL_HANDLE;
    VkPipeline linePipeline = VK_NULL_HANDLE;
    VkPipeline meshPipeline = VK_NULL_HANDLE;
    VkPipeline hudPipeline = VK_NULL_HANDLE;

    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> debugLineBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> debugLineMemories{};
    std::array<void *, MAX_FRAMES_IN_FLIGHT> debugLineMappedPtrs{};
    uint32_t activeDebugLineVertexCount = 0;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> debugMeshBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> debugMeshMemories{};
    std::array<void *, MAX_FRAMES_IN_FLIGHT> debugMeshMappedPtrs{};
    uint32_t activeDebugMeshVertexCount = 0;
    std::vector<DebugLineVertex> pendingDebugLineVertices;
    std::vector<DebugLineVertex> pendingDebugMeshVertices;
    std::array<VkBuffer, MAX_FRAMES_IN_FLIGHT> hudBuffers{};
    std::array<VkDeviceMemory, MAX_FRAMES_IN_FLIGHT> hudMemories{};
    std::array<void *, MAX_FRAMES_IN_FLIGHT> hudMappedPtrs{};
    uint32_t activeHudVertexCount = 0;
    std::vector<DebugLineVertex> pendingHudVertices;
    std::array<float, 16> debugMvp{
        1.0f, 0.0f, 0.0f, 0.0f,
        0.0f, 1.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 1.0f, 0.0f,
        0.0f, 0.0f, 0.0f, 1.0f};

    VkCommandPool commandPool = VK_NULL_HANDLE;
    std::vector<VkCommandBuffer> commandBuffers;

    std::vector<VkSemaphore> imageAvailableSemaphores;
    std::vector<VkSemaphore> renderFinishedSemaphores;
    std::vector<VkFence> inFlightFences;
    uint32_t currentFrame = 0;

    struct SwapChainSupportDetails
    {
        VkSurfaceCapabilitiesKHR capabilities;
        std::vector<VkSurfaceFormatKHR> formats;
        std::vector<VkPresentModeKHR> presentModes;
    };

    uint32_t FindGraphicsQueueFamily(VkPhysicalDevice dev);
    VkPhysicalDevice PickBestPhysicalDevice(const std::vector<VkPhysicalDevice> &devices);
    SwapChainSupportDetails QuerySwapChainSupport(VkPhysicalDevice dev);
    VkSurfaceFormatKHR ChooseSwapSurfaceFormat(const std::vector<VkSurfaceFormatKHR> &formats);
    VkPresentModeKHR ChooseSwapPresentMode(const std::vector<VkPresentModeKHR> &modes);
    VkExtent2D ChooseSwapExtent(const VkSurfaceCapabilitiesKHR &capabilities, uint32_t width, uint32_t height);
    VkFormat FindDepthFormat();

    uint32_t FindMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags properties);
    std::vector<char> ReadSpvFile(const std::string &fileName);
    VkShaderModule CreateShaderModule(const std::vector<char> &code);

    void CreateInstance();
    void CreateSurface(HWND hwnd, HINSTANCE hInstance);
    void PickPhysicalDevice();
    void CreateLogicalDevice();
    void CreateSwapChain(uint32_t width, uint32_t height);
    void CreateImageViews();
    void CreateDepthResources();
    void CreateRenderPass();
    void CreateDebugLineBuffer();
    void CreateDebugMeshBuffer();
    void CreateHudBuffer();
    void CreateLinePipeline();
    void CreateFramebuffers();
    void CreateCommandPool();
    void CreateCommandBuffers();
    void CreateSyncObjects();

    void CleanupSwapChain();
    void RecordCommandBuffer(VkCommandBuffer cmd, uint32_t imageIndex, float skyR, float skyG, float skyB);

public:
    VulkanRenderer() = default;
    ~VulkanRenderer();

    void Init(HWND hwnd, HINSTANCE hInstance, uint32_t width, uint32_t height);
    void SetDebugLines(const std::vector<DebugLineVertex> &vertices, const std::array<float, 16> &mvp);
    void SetDebugMesh(const std::vector<DebugLineVertex> &vertices);
    void SetHudVertices(const std::vector<DebugLineVertex> &vertices);
    void RecreateSwapChain(uint32_t width, uint32_t height);
    void DrawFrame(uint32_t width, uint32_t height, float skyR, float skyG, float skyB);
    void WaitIdle();
    void Cleanup();
};