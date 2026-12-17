#include "renderer/VulkanRenderer.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace
{
    std::filesystem::path GetExecutableDirectory()
    {
        std::vector<wchar_t> pathBuffer(MAX_PATH);
        for (;;)
        {
            DWORD length = GetModuleFileNameW(nullptr, pathBuffer.data(), static_cast<DWORD>(pathBuffer.size()));
            if (length == 0)
            {
                throw std::runtime_error("Impossibile determinare la cartella dell'eseguibile.");
            }
            if (length < pathBuffer.size())
            {
                return std::filesystem::path(std::wstring(pathBuffer.data(), length)).parent_path();
            }
            pathBuffer.resize(pathBuffer.size() * 2);
        }
    }
}

VulkanRenderer::~VulkanRenderer()
{
    Cleanup();
}

uint32_t VulkanRenderer::FindGraphicsQueueFamily(VkPhysicalDevice dev)
{
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(dev, &count, families.data());

    for (uint32_t i = 0; i < count; ++i)
    {
        VkBool32 presentSupport = VK_FALSE;
        vkGetPhysicalDeviceSurfaceSupportKHR(dev, i, surface, &presentSupport);
        if ((families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && presentSupport == VK_TRUE)
        {
            return i;
        }
    }

    throw std::runtime_error("Nessuna coda con supporto Graphics + Present trovata!");
}

VkPhysicalDevice VulkanRenderer::PickBestPhysicalDevice(const std::vector<VkPhysicalDevice>& devices)
{
    VkPhysicalDevice fallback = VK_NULL_HANDLE;

    for (VkPhysicalDevice dev : devices)
    {
        try
        {
            FindGraphicsQueueFamily(dev);
            SwapChainSupportDetails support = QuerySwapChainSupport(dev);
            if (support.formats.empty() || support.presentModes.empty())
            {
                continue;
            }

            VkPhysicalDeviceProperties props{};
            vkGetPhysicalDeviceProperties(dev, &props);
            if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)
            {
                return dev;
            }
            if (fallback == VK_NULL_HANDLE)
            {
                fallback = dev;
            }
        }
        catch (...)
        {
        }
    }

    if (fallback == VK_NULL_HANDLE)
    {
        throw std::runtime_error("Nessuna GPU compatibile con Vulkan trovata!");
    }
    return fallback;
}

VulkanRenderer::SwapChainSupportDetails VulkanRenderer::QuerySwapChainSupport(VkPhysicalDevice dev)
{
    SwapChainSupportDetails details;
    vkGetPhysicalDeviceSurfaceCapabilitiesKHR(dev, surface, &details.capabilities);

    uint32_t formatCount = 0;
    vkGetPhysicalDeviceSurfaceFormatsKHR(dev, surface, &formatCount, nullptr);
    if (formatCount != 0)
    {
        details.formats.resize(formatCount);
        vkGetPhysicalDeviceSurfaceFormatsKHR(dev, surface, &formatCount, details.formats.data());
    }

    uint32_t presentModeCount = 0;
    vkGetPhysicalDeviceSurfacePresentModesKHR(dev, surface, &presentModeCount, nullptr);
    if (presentModeCount != 0)
    {
        details.presentModes.resize(presentModeCount);
        vkGetPhysicalDeviceSurfacePresentModesKHR(dev, surface, &presentModeCount, details.presentModes.data());
    }

    return details;
}

VkSurfaceFormatKHR VulkanRenderer::ChooseSwapSurfaceFormat(const std::vector<VkSurfaceFormatKHR>& formats)
{
    for (const auto& f : formats)
    {
        if (f.format == VK_FORMAT_B8G8R8A8_SRGB && f.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
        {
            return f;
        }
    }
    return formats[0];
}

VkPresentModeKHR VulkanRenderer::ChooseSwapPresentMode(const std::vector<VkPresentModeKHR>& modes)
{
    for (const auto& m : modes)
    {
        if (m == VK_PRESENT_MODE_MAILBOX_KHR)
        {
            return m;
        }
    }
    return VK_PRESENT_MODE_FIFO_KHR;
}

VkExtent2D VulkanRenderer::ChooseSwapExtent(const VkSurfaceCapabilitiesKHR& capabilities, uint32_t width, uint32_t height)
{
    if (capabilities.currentExtent.width != UINT32_MAX)
    {
        return capabilities.currentExtent;
    }

    VkExtent2D extent{width, height};
    extent.width = std::clamp(extent.width, capabilities.minImageExtent.width, capabilities.maxImageExtent.width);
    extent.height = std::clamp(extent.height, capabilities.minImageExtent.height, capabilities.maxImageExtent.height);
    return extent;
}

VkFormat VulkanRenderer::FindDepthFormat()
{
    const std::array<VkFormat, 3> candidates = {
        VK_FORMAT_D32_SFLOAT,
        VK_FORMAT_D32_SFLOAT_S8_UINT,
        VK_FORMAT_D24_UNORM_S8_UINT};

    for (VkFormat format : candidates)
    {
        VkFormatProperties properties{};
        vkGetPhysicalDeviceFormatProperties(physicalDevice, format, &properties);
        if (properties.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT)
        {
            return format;
        }
    }

    throw std::runtime_error("Nessun formato depth buffer Vulkan supportato.");
}

uint32_t VulkanRenderer::FindMemoryType(uint32_t typeFilter, VkMemoryPropertyFlags properties)
{
    VkPhysicalDeviceMemoryProperties memProps{};
    vkGetPhysicalDeviceMemoryProperties(physicalDevice, &memProps);

    for (uint32_t i = 0; i < memProps.memoryTypeCount; ++i)
    {
        bool typeMatches = (typeFilter & (1u << i)) != 0;
        bool propsMatch = (memProps.memoryTypes[i].propertyFlags & properties) == properties;
        if (typeMatches && propsMatch)
        {
            return i;
        }
    }

    throw std::runtime_error("Nessun tipo di memoria GPU idoneo trovato!");
}

std::vector<char> VulkanRenderer::ReadSpvFile(const std::string& fileName)
{
    const std::filesystem::path relativePath = std::filesystem::path("shaders") / "build" / fileName;
    const std::filesystem::path executableDir = GetExecutableDirectory();
    const std::filesystem::path workingDir = std::filesystem::current_path();
    const std::array<std::filesystem::path, 6> candidates = {
        executableDir / relativePath,
        executableDir / "src" / "renderer" / "shaders" / "build" / fileName,
        executableDir / ".." / "src" / "renderer" / "shaders" / "build" / fileName,
        executableDir / ".." / ".." / "src" / "renderer" / "shaders" / "build" / fileName,
        workingDir / "src" / "renderer" / "shaders" / "build" / fileName,
        workingDir / relativePath};

    for (const std::filesystem::path& candidate : candidates)
    {
        std::ifstream file(candidate, std::ios::ate | std::ios::binary);
        if (!file.is_open())
        {
            continue;
        }

        std::streamsize fileSize = file.tellg();
        if (fileSize <= 0)
        {
            throw std::runtime_error("Shader SPIR-V vuoto o non leggibile: " + candidate.string());
        }

        std::vector<char> buffer(static_cast<size_t>(fileSize));
        file.seekg(0);
        if (!file.read(buffer.data(), fileSize))
        {
            throw std::runtime_error("Errore durante la lettura dello shader SPIR-V: " + candidate.string());
        }
        return buffer;
    }

    throw std::runtime_error("Shader SPIR-V non trovato: " + fileName);
}

VkShaderModule VulkanRenderer::CreateShaderModule(const std::vector<char>& code)
{
    VkShaderModuleCreateInfo createInfo{};
    createInfo.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    createInfo.codeSize = code.size();
    createInfo.pCode = reinterpret_cast<const uint32_t*>(code.data());

    VkShaderModule module = VK_NULL_HANDLE;
    if (vkCreateShaderModule(device, &createInfo, nullptr, &module) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkShaderModule!");
    }
    return module;
}

void VulkanRenderer::CreateInstance()
{
    VkApplicationInfo appInfo{};
    appInfo.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    appInfo.pApplicationName = "FigtherJetSym";
    appInfo.applicationVersion = VK_MAKE_VERSION(0, 1, 0);
    appInfo.apiVersion = VK_API_VERSION_1_2;

    std::vector<const char*> extensions = {
        VK_KHR_SURFACE_EXTENSION_NAME,
        VK_KHR_WIN32_SURFACE_EXTENSION_NAME
    };

    VkInstanceCreateInfo createInfo{};
    createInfo.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    createInfo.pApplicationInfo = &appInfo;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(extensions.size());
    createInfo.ppEnabledExtensionNames = extensions.data();

    if (vkCreateInstance(&createInfo, nullptr, &instance) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkInstance!");
    }
}

void VulkanRenderer::CreateSurface(HWND hwnd, HINSTANCE hInstance)
{
    VkWin32SurfaceCreateInfoKHR createInfo{};
    createInfo.sType = VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR;
    createInfo.hwnd = hwnd;
    createInfo.hinstance = hInstance;

    if (vkCreateWin32SurfaceKHR(instance, &createInfo, nullptr, &surface) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkSurfaceKHR Win32!");
    }
}

void VulkanRenderer::PickPhysicalDevice()
{
    uint32_t deviceCount = 0;
    vkEnumeratePhysicalDevices(instance, &deviceCount, nullptr);
    if (deviceCount == 0)
    {
        throw std::runtime_error("Nessuna scheda video Vulkan trovata!");
    }

    std::vector<VkPhysicalDevice> devices(deviceCount);
    vkEnumeratePhysicalDevices(instance, &deviceCount, devices.data());
    physicalDevice = PickBestPhysicalDevice(devices);
}

void VulkanRenderer::CreateLogicalDevice()
{
    graphicsQueueFamily = FindGraphicsQueueFamily(physicalDevice);

    float priority = 1.0f;
    VkDeviceQueueCreateInfo queueInfo{};
    queueInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queueInfo.queueFamilyIndex = graphicsQueueFamily;
    queueInfo.queueCount = 1;
    queueInfo.pQueuePriorities = &priority;

    std::vector<const char*> deviceExtensions = {
        VK_KHR_SWAPCHAIN_EXTENSION_NAME
    };

    VkDeviceCreateInfo createInfo{};
    createInfo.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    createInfo.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    createInfo.queueCreateInfoCount = 1;
    createInfo.pQueueCreateInfos = &queueInfo;
    createInfo.enabledExtensionCount = static_cast<uint32_t>(deviceExtensions.size());
    createInfo.ppEnabledExtensionNames = deviceExtensions.data();

    if (vkCreateDevice(physicalDevice, &createInfo, nullptr, &device) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkDevice!");
    }

    vkGetDeviceQueue(device, graphicsQueueFamily, 0, &graphicsQueue);
}

void VulkanRenderer::CreateSwapChain(uint32_t width, uint32_t height)
{
    SwapChainSupportDetails support = QuerySwapChainSupport(physicalDevice);
    VkSurfaceFormatKHR surfaceFormat = ChooseSwapSurfaceFormat(support.formats);
    VkPresentModeKHR presentMode = ChooseSwapPresentMode(support.presentModes);
    VkExtent2D extent = ChooseSwapExtent(support.capabilities, width, height);

    uint32_t imageCount = support.capabilities.minImageCount + 1;
    if (support.capabilities.maxImageCount > 0 && imageCount > support.capabilities.maxImageCount)
    {
        imageCount = support.capabilities.maxImageCount;
    }

    VkSwapchainCreateInfoKHR createInfo{};
    createInfo.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
    createInfo.surface = surface;
    createInfo.minImageCount = imageCount;
    createInfo.imageFormat = surfaceFormat.format;
    createInfo.imageColorSpace = surfaceFormat.colorSpace;
    createInfo.imageExtent = extent;
    createInfo.imageArrayLayers = 1;
    createInfo.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    createInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    createInfo.preTransform = support.capabilities.currentTransform;
    createInfo.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    createInfo.presentMode = presentMode;
    createInfo.clipped = VK_TRUE;
    createInfo.oldSwapchain = VK_NULL_HANDLE;

    if (vkCreateSwapchainKHR(device, &createInfo, nullptr, &swapChain) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkSwapchainKHR!");
    }

    vkGetSwapchainImagesKHR(device, swapChain, &imageCount, nullptr);
    swapChainImages.resize(imageCount);
    vkGetSwapchainImagesKHR(device, swapChain, &imageCount, swapChainImages.data());

    swapChainImageFormat = surfaceFormat.format;
    swapChainExtent = extent;
}

void VulkanRenderer::CreateImageViews()
{
    swapChainImageViews.resize(swapChainImages.size());

    for (size_t i = 0; i < swapChainImages.size(); ++i)
    {
        VkImageViewCreateInfo createInfo{};
        createInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        createInfo.image = swapChainImages[i];
        createInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        createInfo.format = swapChainImageFormat;
        createInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        createInfo.subresourceRange.baseMipLevel = 0;
        createInfo.subresourceRange.levelCount = 1;
        createInfo.subresourceRange.baseArrayLayer = 0;
        createInfo.subresourceRange.layerCount = 1;

        if (vkCreateImageView(device, &createInfo, nullptr, &swapChainImageViews[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare VkImageView!");
        }
    }
}

void VulkanRenderer::CreateDepthResources()
{
    depthFormat = FindDepthFormat();
    depthImages.resize(swapChainImages.size(), VK_NULL_HANDLE);
    depthImageMemories.resize(swapChainImages.size(), VK_NULL_HANDLE);
    depthImageViews.resize(swapChainImages.size(), VK_NULL_HANDLE);

    for (size_t i = 0; i < swapChainImages.size(); ++i)
    {
        VkImageCreateInfo imageInfo{};
        imageInfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        imageInfo.imageType = VK_IMAGE_TYPE_2D;
        imageInfo.extent = {swapChainExtent.width, swapChainExtent.height, 1};
        imageInfo.mipLevels = 1;
        imageInfo.arrayLayers = 1;
        imageInfo.format = depthFormat;
        imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        imageInfo.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
        imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        if (vkCreateImage(device, &imageInfo, nullptr, &depthImages[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare immagine depth buffer.");
        }

        VkMemoryRequirements memReqs{};
        vkGetImageMemoryRequirements(device, depthImages[i], &memReqs);

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(
            memReqs.memoryTypeBits,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

        if (vkAllocateMemory(device, &allocInfo, nullptr, &depthImageMemories[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile allocare memoria per depth buffer.");
        }
        if (vkBindImageMemory(device, depthImages[i], depthImageMemories[i], 0) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile collegare memoria al depth buffer.");
        }

        VkImageViewCreateInfo viewInfo{};
        viewInfo.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        viewInfo.image = depthImages[i];
        viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        viewInfo.format = depthFormat;
        viewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
        viewInfo.subresourceRange.baseMipLevel = 0;
        viewInfo.subresourceRange.levelCount = 1;
        viewInfo.subresourceRange.baseArrayLayer = 0;
        viewInfo.subresourceRange.layerCount = 1;

        if (vkCreateImageView(device, &viewInfo, nullptr, &depthImageViews[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare view per depth buffer.");
        }
    }
}

void VulkanRenderer::CreateRenderPass()
{
    VkAttachmentDescription colorAttachment{};
    colorAttachment.format = swapChainImageFormat;
    colorAttachment.samples = VK_SAMPLE_COUNT_1_BIT;
    colorAttachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    colorAttachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    colorAttachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    colorAttachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    colorAttachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    colorAttachment.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;

    VkAttachmentDescription depthAttachment{};
    depthAttachment.format = depthFormat;
    depthAttachment.samples = VK_SAMPLE_COUNT_1_BIT;
    depthAttachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depthAttachment.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depthAttachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
    depthAttachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depthAttachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    depthAttachment.finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    VkAttachmentReference colorRef{};
    colorRef.attachment = 0;
    colorRef.layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;

    VkAttachmentReference depthRef{};
    depthRef.attachment = 1;
    depthRef.layout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

    VkSubpassDescription subpass{};
    subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
    subpass.colorAttachmentCount = 1;
    subpass.pColorAttachments = &colorRef;
    subpass.pDepthStencilAttachment = &depthRef;

    VkSubpassDependency dependency{};
    dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
    dependency.dstSubpass = 0;
    dependency.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    dependency.srcAccessMask = 0;
    dependency.dstStageMask =
        VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
    dependency.dstAccessMask =
        VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;

    const VkAttachmentDescription attachments[] = {colorAttachment, depthAttachment};

    VkRenderPassCreateInfo renderPassInfo{};
    renderPassInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
    renderPassInfo.attachmentCount = static_cast<uint32_t>(std::size(attachments));
    renderPassInfo.pAttachments = attachments;
    renderPassInfo.subpassCount = 1;
    renderPassInfo.pSubpasses = &subpass;
    renderPassInfo.dependencyCount = 1;
    renderPassInfo.pDependencies = &dependency;

    if (vkCreateRenderPass(device, &renderPassInfo, nullptr, &renderPass) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkRenderPass!");
    }
}

void VulkanRenderer::CreateDebugLineBuffer()
{
    VkDeviceSize bufferSize = static_cast<VkDeviceSize>(MAX_DEBUG_LINE_VERTICES) * sizeof(DebugLineVertex);

    for (size_t i = 0; i < debugLineBuffers.size(); ++i)
    {
        VkBufferCreateInfo bufferInfo{};
        bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bufferInfo.size = bufferSize;
        bufferInfo.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
        bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        if (vkCreateBuffer(device, &bufferInfo, nullptr, &debugLineBuffers[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare buffer linee di debug!");
        }

        VkMemoryRequirements memReqs{};
        vkGetBufferMemoryRequirements(device, debugLineBuffers[i], &memReqs);

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(
            memReqs.memoryTypeBits,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

        if (vkAllocateMemory(device, &allocInfo, nullptr, &debugLineMemories[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile allocare memoria per buffer linee di debug!");
        }
        vkBindBufferMemory(device, debugLineBuffers[i], debugLineMemories[i], 0);

        if (vkMapMemory(device, debugLineMemories[i], 0, bufferSize, 0, &debugLineMappedPtrs[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile mappare memoria buffer linee di debug!");
        }
    }
}

void VulkanRenderer::CreateDebugMeshBuffer()
{
    VkDeviceSize bufferSize = static_cast<VkDeviceSize>(MAX_DEBUG_MESH_VERTICES) * sizeof(DebugLineVertex);

    for (size_t i = 0; i < debugMeshBuffers.size(); ++i)
    {
        VkBufferCreateInfo bufferInfo{};
        bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bufferInfo.size = bufferSize;
        bufferInfo.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
        bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        if (vkCreateBuffer(device, &bufferInfo, nullptr, &debugMeshBuffers[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare buffer mesh debug!");
        }

        VkMemoryRequirements memReqs{};
        vkGetBufferMemoryRequirements(device, debugMeshBuffers[i], &memReqs);

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(
            memReqs.memoryTypeBits,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

        if (vkAllocateMemory(device, &allocInfo, nullptr, &debugMeshMemories[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile allocare memoria per buffer mesh debug!");
        }
        vkBindBufferMemory(device, debugMeshBuffers[i], debugMeshMemories[i], 0);

        if (vkMapMemory(device, debugMeshMemories[i], 0, bufferSize, 0, &debugMeshMappedPtrs[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile mappare memoria buffer mesh debug!");
        }
    }
}

void VulkanRenderer::CreateHudBuffer()
{
    VkDeviceSize bufferSize = static_cast<VkDeviceSize>(MAX_HUD_VERTICES) * sizeof(DebugLineVertex);

    for (size_t i = 0; i < hudBuffers.size(); ++i)
    {
        VkBufferCreateInfo bufferInfo{};
        bufferInfo.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        bufferInfo.size = bufferSize;
        bufferInfo.usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
        bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;

        if (vkCreateBuffer(device, &bufferInfo, nullptr, &hudBuffers[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare buffer HUD!");
        }

        VkMemoryRequirements memReqs{};
        vkGetBufferMemoryRequirements(device, hudBuffers[i], &memReqs);

        VkMemoryAllocateInfo allocInfo{};
        allocInfo.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        allocInfo.allocationSize = memReqs.size;
        allocInfo.memoryTypeIndex = FindMemoryType(
            memReqs.memoryTypeBits,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);

        if (vkAllocateMemory(device, &allocInfo, nullptr, &hudMemories[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile allocare memoria per buffer HUD!");
        }
        vkBindBufferMemory(device, hudBuffers[i], hudMemories[i], 0);

        if (vkMapMemory(device, hudMemories[i], 0, bufferSize, 0, &hudMappedPtrs[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile mappare memoria buffer HUD!");
        }
    }
}

void VulkanRenderer::CreateLinePipeline()
{
    std::vector<char> vertCode;
    std::vector<char> fragCode;

    vertCode = ReadSpvFile("debug_line.vert.spv");
    fragCode = ReadSpvFile("debug_line.frag.spv");

    VkShaderModule vertModule = CreateShaderModule(vertCode);
    VkShaderModule fragModule = CreateShaderModule(fragCode);

    VkPipelineShaderStageCreateInfo vertStage{};
    vertStage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    vertStage.stage = VK_SHADER_STAGE_VERTEX_BIT;
    vertStage.module = vertModule;
    vertStage.pName = "main";

    VkPipelineShaderStageCreateInfo fragStage{};
    fragStage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    fragStage.stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    fragStage.module = fragModule;
    fragStage.pName = "main";

    VkPipelineShaderStageCreateInfo stages[] = {vertStage, fragStage};

    VkVertexInputBindingDescription bindingDesc{};
    bindingDesc.binding = 0;
    bindingDesc.stride = sizeof(DebugLineVertex);
    bindingDesc.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;

    std::array<VkVertexInputAttributeDescription, 2> attrDescs{};
    attrDescs[0].binding = 0;
    attrDescs[0].location = 0;
    attrDescs[0].format = VK_FORMAT_R32G32B32_SFLOAT;
    attrDescs[0].offset = offsetof(DebugLineVertex, pos);

    attrDescs[1].binding = 0;
    attrDescs[1].location = 1;
    attrDescs[1].format = VK_FORMAT_R32G32B32_SFLOAT;
    attrDescs[1].offset = offsetof(DebugLineVertex, color);

    VkPipelineVertexInputStateCreateInfo vertexInput{};
    vertexInput.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
    vertexInput.vertexBindingDescriptionCount = 1;
    vertexInput.pVertexBindingDescriptions = &bindingDesc;
    vertexInput.vertexAttributeDescriptionCount = static_cast<uint32_t>(attrDescs.size());
    vertexInput.pVertexAttributeDescriptions = attrDescs.data();

    VkPipelineInputAssemblyStateCreateInfo inputAssembly{};
    inputAssembly.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
    inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
    inputAssembly.primitiveRestartEnable = VK_FALSE;

    VkViewport viewport{};
    viewport.x = 0.0f;
    viewport.y = 0.0f;
    viewport.width = static_cast<float>(swapChainExtent.width);
    viewport.height = static_cast<float>(swapChainExtent.height);
    viewport.minDepth = 0.0f;
    viewport.maxDepth = 1.0f;

    VkRect2D scissor{};
    scissor.offset = {0, 0};
    scissor.extent = swapChainExtent;

    std::vector<VkDynamicState> dynamicStates = {
        VK_DYNAMIC_STATE_VIEWPORT,
        VK_DYNAMIC_STATE_SCISSOR
    };

    VkPipelineDynamicStateCreateInfo dynamicState{};
    dynamicState.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
    dynamicState.dynamicStateCount = static_cast<uint32_t>(dynamicStates.size());
    dynamicState.pDynamicStates = dynamicStates.data();

    VkPipelineViewportStateCreateInfo viewportState{};
    viewportState.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
    viewportState.viewportCount = 1;
    viewportState.pViewports = &viewport;
    viewportState.scissorCount = 1;
    viewportState.pScissors = &scissor;

    VkPipelineRasterizationStateCreateInfo rasterizer{};
    rasterizer.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
    rasterizer.depthClampEnable = VK_FALSE;
    rasterizer.rasterizerDiscardEnable = VK_FALSE;
    rasterizer.polygonMode = VK_POLYGON_MODE_FILL;
    rasterizer.lineWidth = 1.0f;
    rasterizer.cullMode = VK_CULL_MODE_NONE;
    rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    rasterizer.depthBiasEnable = VK_FALSE;

    VkPipelineMultisampleStateCreateInfo multisampling{};
    multisampling.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
    multisampling.sampleShadingEnable = VK_FALSE;
    multisampling.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

    VkPipelineDepthStencilStateCreateInfo depthStencil{};
    depthStencil.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
    depthStencil.depthTestEnable = VK_TRUE;
    depthStencil.depthWriteEnable = VK_TRUE;
    depthStencil.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;
    depthStencil.depthBoundsTestEnable = VK_FALSE;
    depthStencil.stencilTestEnable = VK_FALSE;

    VkPipelineColorBlendAttachmentState colorBlendAttachment{};
    colorBlendAttachment.colorWriteMask =
        VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
        VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    colorBlendAttachment.blendEnable = VK_FALSE;

    VkPipelineColorBlendStateCreateInfo colorBlending{};
    colorBlending.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
    colorBlending.logicOpEnable = VK_FALSE;
    colorBlending.attachmentCount = 1;
    colorBlending.pAttachments = &colorBlendAttachment;

    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
    pushRange.offset = 0;
    pushRange.size = sizeof(float) * 16;

    VkPipelineLayoutCreateInfo layoutInfo{};
    layoutInfo.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;

    if (vkCreatePipelineLayout(device, &layoutInfo, nullptr, &linePipelineLayout) != VK_SUCCESS)
    {
        vkDestroyShaderModule(device, fragModule, nullptr);
        vkDestroyShaderModule(device, vertModule, nullptr);
        throw std::runtime_error("Impossibile creare VkPipelineLayout per linee debug!");
    }

    VkGraphicsPipelineCreateInfo pipelineInfo{};
    pipelineInfo.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
    pipelineInfo.stageCount = 2;
    pipelineInfo.pStages = stages;
    pipelineInfo.pVertexInputState = &vertexInput;
    pipelineInfo.pInputAssemblyState = &inputAssembly;
    pipelineInfo.pViewportState = &viewportState;
    pipelineInfo.pRasterizationState = &rasterizer;
    pipelineInfo.pMultisampleState = &multisampling;
    pipelineInfo.pDepthStencilState = &depthStencil;
    pipelineInfo.pColorBlendState = &colorBlending;
    pipelineInfo.pDynamicState = &dynamicState;
    pipelineInfo.layout = linePipelineLayout;
    pipelineInfo.renderPass = renderPass;
    pipelineInfo.subpass = 0;

    VkResult lineResult = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &linePipeline);
    VkResult meshResult = VK_ERROR_INITIALIZATION_FAILED;
    VkResult hudResult = VK_ERROR_INITIALIZATION_FAILED;
    if (lineResult == VK_SUCCESS)
    {
        inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        meshResult = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &meshPipeline);
    }
    if (meshResult == VK_SUCCESS)
    {
        inputAssembly.topology = VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
        depthStencil.depthTestEnable = VK_FALSE;
        depthStencil.depthWriteEnable = VK_FALSE;
        hudResult = vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &hudPipeline);
    }

    vkDestroyShaderModule(device, fragModule, nullptr);
    vkDestroyShaderModule(device, vertModule, nullptr);

    if (lineResult != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkPipeline per linee debug!");
    }
    if (meshResult != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkPipeline per mesh debug!");
    }
    if (hudResult != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkPipeline per HUD!");
    }
}

void VulkanRenderer::CreateFramebuffers()
{
    swapChainFramebuffers.resize(swapChainImageViews.size());

    for (size_t i = 0; i < swapChainImageViews.size(); ++i)
    {
        VkImageView attachments[] = {swapChainImageViews[i], depthImageViews[i]};

        VkFramebufferCreateInfo fbInfo{};
        fbInfo.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
        fbInfo.renderPass = renderPass;
        fbInfo.attachmentCount = static_cast<uint32_t>(std::size(attachments));
        fbInfo.pAttachments = attachments;
        fbInfo.width = swapChainExtent.width;
        fbInfo.height = swapChainExtent.height;
        fbInfo.layers = 1;

        if (vkCreateFramebuffer(device, &fbInfo, nullptr, &swapChainFramebuffers[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare VkFramebuffer!");
        }
    }
}

void VulkanRenderer::CreateCommandPool()
{
    VkCommandPoolCreateInfo poolInfo{};
    poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = graphicsQueueFamily;

    if (vkCreateCommandPool(device, &poolInfo, nullptr, &commandPool) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile creare VkCommandPool!");
    }
}

void VulkanRenderer::CreateCommandBuffers()
{
    commandBuffers.resize(MAX_FRAMES_IN_FLIGHT);

    VkCommandBufferAllocateInfo allocInfo{};
    allocInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    allocInfo.commandPool = commandPool;
    allocInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocInfo.commandBufferCount = static_cast<uint32_t>(commandBuffers.size());

    if (vkAllocateCommandBuffers(device, &allocInfo, commandBuffers.data()) != VK_SUCCESS)
    {
        throw std::runtime_error("Impossibile allocare VkCommandBuffer!");
    }
}

void VulkanRenderer::CreateSyncObjects()
{
    imageAvailableSemaphores.resize(MAX_FRAMES_IN_FLIGHT);
    renderFinishedSemaphores.resize(MAX_FRAMES_IN_FLIGHT);
    inFlightFences.resize(MAX_FRAMES_IN_FLIGHT);

    VkSemaphoreCreateInfo semInfo{};
    semInfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;

    VkFenceCreateInfo fenceInfo{};
    fenceInfo.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;

    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
    {
        if (vkCreateSemaphore(device, &semInfo, nullptr, &imageAvailableSemaphores[i]) != VK_SUCCESS ||
            vkCreateSemaphore(device, &semInfo, nullptr, &renderFinishedSemaphores[i]) != VK_SUCCESS ||
            vkCreateFence(device, &fenceInfo, nullptr, &inFlightFences[i]) != VK_SUCCESS)
        {
            throw std::runtime_error("Impossibile creare oggetti di sincronizzazione Vulkan!");
        }
    }
}

void VulkanRenderer::Init(HWND hwnd, HINSTANCE hInstance, uint32_t width, uint32_t height)
{
    CreateInstance();
    CreateSurface(hwnd, hInstance);
    PickPhysicalDevice();
    CreateLogicalDevice();
    CreateSwapChain(width, height);
    CreateImageViews();
    CreateDepthResources();
    CreateRenderPass();
    CreateDebugLineBuffer();
    CreateDebugMeshBuffer();
    CreateHudBuffer();
    CreateLinePipeline();
    CreateFramebuffers();
    CreateCommandPool();
    CreateCommandBuffers();
    CreateSyncObjects();
}

void VulkanRenderer::SetDebugLines(const std::vector<DebugLineVertex>& vertices, const std::array<float, 16>& mvp)
{
    debugMvp = mvp;
    activeDebugLineVertexCount = static_cast<uint32_t>(std::min<size_t>(vertices.size(), MAX_DEBUG_LINE_VERTICES));
    pendingDebugLineVertices.assign(vertices.begin(), vertices.begin() + activeDebugLineVertexCount);
}

void VulkanRenderer::SetDebugMesh(const std::vector<DebugLineVertex>& vertices)
{
    activeDebugMeshVertexCount = static_cast<uint32_t>(std::min<size_t>(vertices.size(), MAX_DEBUG_MESH_VERTICES));
    pendingDebugMeshVertices.assign(vertices.begin(), vertices.begin() + activeDebugMeshVertexCount);
}

void VulkanRenderer::SetHudVertices(const std::vector<DebugLineVertex>& vertices)
{
    activeHudVertexCount = static_cast<uint32_t>(std::min<size_t>(vertices.size(), MAX_HUD_VERTICES));
    pendingHudVertices.assign(vertices.begin(), vertices.begin() + activeHudVertexCount);
}

void VulkanRenderer::CleanupSwapChain()
{
    for (VkFramebuffer fb : swapChainFramebuffers)
    {
        vkDestroyFramebuffer(device, fb, nullptr);
    }
    swapChainFramebuffers.clear();

    for (VkImageView view : swapChainImageViews)
    {
        vkDestroyImageView(device, view, nullptr);
    }
    swapChainImageViews.clear();

    for (VkImageView view : depthImageViews)
    {
        if (view != VK_NULL_HANDLE)
        {
            vkDestroyImageView(device, view, nullptr);
        }
    }
    depthImageViews.clear();

    for (VkImage image : depthImages)
    {
        if (image != VK_NULL_HANDLE)
        {
            vkDestroyImage(device, image, nullptr);
        }
    }
    depthImages.clear();

    for (VkDeviceMemory memory : depthImageMemories)
    {
        if (memory != VK_NULL_HANDLE)
        {
            vkFreeMemory(device, memory, nullptr);
        }
    }
    depthImageMemories.clear();

    if (swapChain != VK_NULL_HANDLE)
    {
        vkDestroySwapchainKHR(device, swapChain, nullptr);
        swapChain = VK_NULL_HANDLE;
    }
}

void VulkanRenderer::RecreateSwapChain(uint32_t width, uint32_t height)
{
    if (width == 0 || height == 0)
    {
        return;
    }

    vkDeviceWaitIdle(device);
    CleanupSwapChain();
    CreateSwapChain(width, height);
    CreateImageViews();
    CreateDepthResources();
    CreateFramebuffers();
}

void VulkanRenderer::RecordCommandBuffer(VkCommandBuffer cmd, uint32_t imageIndex, float skyR, float skyG, float skyB)
{
    VkCommandBufferBeginInfo beginInfo{};
    beginInfo.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;

    if (vkBeginCommandBuffer(cmd, &beginInfo) != VK_SUCCESS)
    {
        throw std::runtime_error("vkBeginCommandBuffer fallito!");
    }

    std::array<VkClearValue, 2> clearValues{};
    clearValues[0].color = {{skyR, skyG, skyB, 1.0f}};
    clearValues[1].depthStencil = {1.0f, 0};

    VkRenderPassBeginInfo rpInfo{};
    rpInfo.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
    rpInfo.renderPass = renderPass;
    rpInfo.framebuffer = swapChainFramebuffers[imageIndex];
    rpInfo.renderArea.offset = {0, 0};
    rpInfo.renderArea.extent = swapChainExtent;
    rpInfo.clearValueCount = static_cast<uint32_t>(clearValues.size());
    rpInfo.pClearValues = clearValues.data();

    vkCmdBeginRenderPass(cmd, &rpInfo, VK_SUBPASS_CONTENTS_INLINE);

    bool drawLines = linePipeline != VK_NULL_HANDLE && debugLineBuffers[currentFrame] != VK_NULL_HANDLE && activeDebugLineVertexCount >= 2;
    bool drawMesh = meshPipeline != VK_NULL_HANDLE && debugMeshBuffers[currentFrame] != VK_NULL_HANDLE && activeDebugMeshVertexCount >= 3;
    bool drawHud = hudPipeline != VK_NULL_HANDLE && hudBuffers[currentFrame] != VK_NULL_HANDLE && activeHudVertexCount >= 2;
    if (drawLines || drawMesh || drawHud)
    {
        VkViewport vp{};
        vp.x = 0.0f;
        vp.y = 0.0f;
        vp.width = static_cast<float>(swapChainExtent.width);
        vp.height = static_cast<float>(swapChainExtent.height);
        vp.minDepth = 0.0f;
        vp.maxDepth = 1.0f;
        vkCmdSetViewport(cmd, 0, 1, &vp);

        VkRect2D sc{};
        sc.offset = {0, 0};
        sc.extent = swapChainExtent;
        vkCmdSetScissor(cmd, 0, 1, &sc);

        VkDeviceSize offset = 0;
        if (drawMesh || drawLines)
        {
            vkCmdPushConstants(
                cmd,
                linePipelineLayout,
                VK_SHADER_STAGE_VERTEX_BIT,
                0,
                sizeof(float) * 16,
                debugMvp.data());
        }
        if (drawMesh)
        {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, meshPipeline);
            vkCmdBindVertexBuffers(cmd, 0, 1, &debugMeshBuffers[currentFrame], &offset);
            vkCmdDraw(cmd, activeDebugMeshVertexCount, 1, 0, 0);
        }
        if (drawLines)
        {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, linePipeline);
            vkCmdBindVertexBuffers(cmd, 0, 1, &debugLineBuffers[currentFrame], &offset);
            vkCmdDraw(cmd, activeDebugLineVertexCount, 1, 0, 0);
        }
        if (drawHud)
        {
            const std::array<float, 16> identityMvp{
                1.0f, 0.0f, 0.0f, 0.0f,
                0.0f, 1.0f, 0.0f, 0.0f,
                0.0f, 0.0f, 1.0f, 0.0f,
                0.0f, 0.0f, 0.0f, 1.0f};
            vkCmdPushConstants(
                cmd,
                linePipelineLayout,
                VK_SHADER_STAGE_VERTEX_BIT,
                0,
                sizeof(float) * 16,
                identityMvp.data());
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, hudPipeline);
            vkCmdBindVertexBuffers(cmd, 0, 1, &hudBuffers[currentFrame], &offset);
            vkCmdDraw(cmd, activeHudVertexCount, 1, 0, 0);
        }
    }

    vkCmdEndRenderPass(cmd);

    if (vkEndCommandBuffer(cmd) != VK_SUCCESS)
    {
        throw std::runtime_error("vkEndCommandBuffer fallito!");
    }
}

void VulkanRenderer::DrawFrame(uint32_t width, uint32_t height, float skyR, float skyG, float skyB)
{
    if (width == 0 || height == 0)
    {
        return;
    }

    vkWaitForFences(device, 1, &inFlightFences[currentFrame], VK_TRUE, UINT64_MAX);

    if (activeDebugLineVertexCount > 0)
    {
        std::memcpy(
            debugLineMappedPtrs[currentFrame],
            pendingDebugLineVertices.data(),
            static_cast<size_t>(activeDebugLineVertexCount) * sizeof(DebugLineVertex));
    }
    if (activeDebugMeshVertexCount > 0)
    {
        std::memcpy(
            debugMeshMappedPtrs[currentFrame],
            pendingDebugMeshVertices.data(),
            static_cast<size_t>(activeDebugMeshVertexCount) * sizeof(DebugLineVertex));
    }
    if (activeHudVertexCount > 0)
    {
        std::memcpy(
            hudMappedPtrs[currentFrame],
            pendingHudVertices.data(),
            static_cast<size_t>(activeHudVertexCount) * sizeof(DebugLineVertex));
    }

    uint32_t imageIndex = 0;
    VkResult result = vkAcquireNextImageKHR(
        device,
        swapChain,
        UINT64_MAX,
        imageAvailableSemaphores[currentFrame],
        VK_NULL_HANDLE,
        &imageIndex);

    if (result == VK_ERROR_OUT_OF_DATE_KHR)
    {
        RecreateSwapChain(width, height);
        return;
    }
    if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR)
    {
        throw std::runtime_error("Impossibile acquisire immagine dalla swapchain!");
    }

    vkResetFences(device, 1, &inFlightFences[currentFrame]);
    vkResetCommandBuffer(commandBuffers[currentFrame], 0);
    RecordCommandBuffer(commandBuffers[currentFrame], imageIndex, skyR, skyG, skyB);

    VkSemaphore waitSemaphores[] = {imageAvailableSemaphores[currentFrame]};
    VkPipelineStageFlags waitStages[] = {VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT};
    VkSemaphore signalSemaphores[] = {renderFinishedSemaphores[currentFrame]};

    VkSubmitInfo submitInfo{};
    submitInfo.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submitInfo.waitSemaphoreCount = 1;
    submitInfo.pWaitSemaphores = waitSemaphores;
    submitInfo.pWaitDstStageMask = waitStages;
    submitInfo.commandBufferCount = 1;
    submitInfo.pCommandBuffers = &commandBuffers[currentFrame];
    submitInfo.signalSemaphoreCount = 1;
    submitInfo.pSignalSemaphores = signalSemaphores;

    if (vkQueueSubmit(graphicsQueue, 1, &submitInfo, inFlightFences[currentFrame]) != VK_SUCCESS)
    {
        throw std::runtime_error("vkQueueSubmit fallito!");
    }

    VkPresentInfoKHR presentInfo{};
    presentInfo.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    presentInfo.waitSemaphoreCount = 1;
    presentInfo.pWaitSemaphores = signalSemaphores;
    presentInfo.swapchainCount = 1;
    presentInfo.pSwapchains = &swapChain;
    presentInfo.pImageIndices = &imageIndex;

    result = vkQueuePresentKHR(graphicsQueue, &presentInfo);
    if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR)
    {
        RecreateSwapChain(width, height);
    }
    else if (result != VK_SUCCESS)
    {
        throw std::runtime_error("vkQueuePresentKHR fallito!");
    }

    currentFrame = (currentFrame + 1) % MAX_FRAMES_IN_FLIGHT;
}

void VulkanRenderer::WaitIdle()
{
    if (device != VK_NULL_HANDLE)
    {
        vkDeviceWaitIdle(device);
    }
}

void VulkanRenderer::Cleanup()
{
    if (device == VK_NULL_HANDLE)
    {
        return;
    }

    vkDeviceWaitIdle(device);
    CleanupSwapChain();

    if (linePipeline != VK_NULL_HANDLE)
    {
        vkDestroyPipeline(device, linePipeline, nullptr);
        linePipeline = VK_NULL_HANDLE;
    }

    if (meshPipeline != VK_NULL_HANDLE)
    {
        vkDestroyPipeline(device, meshPipeline, nullptr);
        meshPipeline = VK_NULL_HANDLE;
    }

    if (hudPipeline != VK_NULL_HANDLE)
    {
        vkDestroyPipeline(device, hudPipeline, nullptr);
        hudPipeline = VK_NULL_HANDLE;
    }

    if (linePipelineLayout != VK_NULL_HANDLE)
    {
        vkDestroyPipelineLayout(device, linePipelineLayout, nullptr);
        linePipelineLayout = VK_NULL_HANDLE;
    }

    for (size_t i = 0; i < debugLineBuffers.size(); ++i)
    {
        if (debugLineMappedPtrs[i] != nullptr && debugLineMemories[i] != VK_NULL_HANDLE)
        {
            vkUnmapMemory(device, debugLineMemories[i]);
            debugLineMappedPtrs[i] = nullptr;
        }
        if (debugLineBuffers[i] != VK_NULL_HANDLE)
        {
            vkDestroyBuffer(device, debugLineBuffers[i], nullptr);
            debugLineBuffers[i] = VK_NULL_HANDLE;
        }
        if (debugLineMemories[i] != VK_NULL_HANDLE)
        {
            vkFreeMemory(device, debugLineMemories[i], nullptr);
            debugLineMemories[i] = VK_NULL_HANDLE;
        }
    }

    for (size_t i = 0; i < debugMeshBuffers.size(); ++i)
    {
        if (debugMeshMappedPtrs[i] != nullptr && debugMeshMemories[i] != VK_NULL_HANDLE)
        {
            vkUnmapMemory(device, debugMeshMemories[i]);
            debugMeshMappedPtrs[i] = nullptr;
        }
        if (debugMeshBuffers[i] != VK_NULL_HANDLE)
        {
            vkDestroyBuffer(device, debugMeshBuffers[i], nullptr);
            debugMeshBuffers[i] = VK_NULL_HANDLE;
        }
        if (debugMeshMemories[i] != VK_NULL_HANDLE)
        {
            vkFreeMemory(device, debugMeshMemories[i], nullptr);
            debugMeshMemories[i] = VK_NULL_HANDLE;
        }
    }

    for (size_t i = 0; i < hudBuffers.size(); ++i)
    {
        if (hudMappedPtrs[i] != nullptr && hudMemories[i] != VK_NULL_HANDLE)
        {
            vkUnmapMemory(device, hudMemories[i]);
            hudMappedPtrs[i] = nullptr;
        }
        if (hudBuffers[i] != VK_NULL_HANDLE)
        {
            vkDestroyBuffer(device, hudBuffers[i], nullptr);
            hudBuffers[i] = VK_NULL_HANDLE;
        }
        if (hudMemories[i] != VK_NULL_HANDLE)
        {
            vkFreeMemory(device, hudMemories[i], nullptr);
            hudMemories[i] = VK_NULL_HANDLE;
        }
    }

    for (int i = 0; i < MAX_FRAMES_IN_FLIGHT; ++i)
    {
        if (i < static_cast<int>(renderFinishedSemaphores.size()) && renderFinishedSemaphores[i] != VK_NULL_HANDLE)
        {
            vkDestroySemaphore(device, renderFinishedSemaphores[i], nullptr);
        }
        if (i < static_cast<int>(imageAvailableSemaphores.size()) && imageAvailableSemaphores[i] != VK_NULL_HANDLE)
        {
            vkDestroySemaphore(device, imageAvailableSemaphores[i], nullptr);
        }
        if (i < static_cast<int>(inFlightFences.size()) && inFlightFences[i] != VK_NULL_HANDLE)
        {
            vkDestroyFence(device, inFlightFences[i], nullptr);
        }
    }
    renderFinishedSemaphores.clear();
    imageAvailableSemaphores.clear();
    inFlightFences.clear();

    if (commandPool != VK_NULL_HANDLE)
    {
        vkDestroyCommandPool(device, commandPool, nullptr);
        commandPool = VK_NULL_HANDLE;
    }

    if (renderPass != VK_NULL_HANDLE)
    {
        vkDestroyRenderPass(device, renderPass, nullptr);
        renderPass = VK_NULL_HANDLE;
    }

    vkDestroyDevice(device, nullptr);
    device = VK_NULL_HANDLE;

    if (surface != VK_NULL_HANDLE)
    {
        vkDestroySurfaceKHR(instance, surface, nullptr);
        surface = VK_NULL_HANDLE;
    }

    if (instance != VK_NULL_HANDLE)
    {
        vkDestroyInstance(instance, nullptr);
        instance = VK_NULL_HANDLE;
    }
}