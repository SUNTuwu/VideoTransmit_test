#include "renderer.hpp"

#define GLFW_INCLUDE_VULKAN
#include <GLFW/glfw3.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

#ifndef IMU_SHADER_DIR
#define IMU_SHADER_DIR "shaders"
#endif

namespace imu_demo {
namespace {

// GLFW is process-global, while renderers have independent windows/devices.
// All accesses are on the main thread, as required by the public renderer API.
unsigned glfw_renderer_users = 0;
using CpuClock = std::chrono::steady_clock;
double elapsed_ms(CpuClock::time_point start) {
    return std::chrono::duration<double, std::milli>(CpuClock::now() - start).count();
}
double host_seconds() {
    return std::chrono::duration<double>(CpuClock::now().time_since_epoch()).count();
}

void acquire_glfw() {
    if (glfw_renderer_users == 0 && !glfwInit())
        throw std::runtime_error("glfwInit failed");
    ++glfw_renderer_users;
}

void release_glfw() {
    if (glfw_renderer_users && --glfw_renderer_users == 0) glfwTerminate();
}

void check(VkResult result, const char* operation) {
    if (result != VK_SUCCESS)
        throw std::runtime_error(std::string(operation) + " failed: VkResult " +
                                 std::to_string(static_cast<int>(result)));
}

std::vector<std::uint32_t> read_spirv(const std::string& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) throw std::runtime_error("Cannot open compiled shader: " + path);
    const auto size = file.tellg();
    if (size <= 0 || static_cast<std::size_t>(size) % 4 != 0)
        throw std::runtime_error("Invalid SPIR-V byte size: " + path);
    std::vector<std::uint32_t> words(static_cast<std::size_t>(size) / 4);
    file.seekg(0);
    if (!file.read(reinterpret_cast<char*>(words.data()), size))
        throw std::runtime_error("Cannot read shader: " + path);
    return words;
}

struct PushConstants {
    float rows[3][4];
    float intrinsics[4];
    float k[4];
    float roi[4];
    float output[4];
    float texture[4];
};
static_assert(sizeof(PushConstants) == 128, "Vulkan minimum push constant budget");

} // namespace

struct VulkanRenderer::Impl {
    GLFWwindow* window = nullptr;
    bool glfw_initialized = false, resized = false, prefer_immediate = false;
    std::string shader_directory, screenshot_path;
    RendererStats stats;
    std::atomic<std::uint64_t> validation_errors{0};
    VkInstance instance = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT debug_messenger = VK_NULL_HANDLE;
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    VkPhysicalDevice physical = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties properties{};
    VkDevice device = VK_NULL_HANDLE;
    std::uint32_t queue_family = 0, timestamp_bits = 0;
    VkQueue queue = VK_NULL_HANDLE;
    VkCommandPool command_pool = VK_NULL_HANDLE;
    VkCommandBuffer command = VK_NULL_HANDLE;
    VkCommandBuffer upload_command = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkFence upload_fence = VK_NULL_HANDLE;
    VkSemaphore acquired = VK_NULL_HANDLE;
    VkQueryPool query_pool = VK_NULL_HANDLE;
    VkQueryPool upload_query_pool = VK_NULL_HANDLE;
    bool query_pending = false;
    bool upload_query_pending = false;
    bool image_acquired = false;
    std::uint32_t acquired_index = 0;
    VkSwapchainKHR swapchain = VK_NULL_HANDLE;
    VkFormat swap_format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
    std::vector<VkImage> swap_images;
    std::vector<VkImageView> swap_views;
    std::vector<VkFramebuffer> framebuffers;
    // Presentation waits are associated with acquired images, not CPU frames.
    std::vector<VkSemaphore> present_ready;
    VkRenderPass render_pass = VK_NULL_HANDLE;
    VkDescriptorSetLayout descriptor_layout = VK_NULL_HANDLE;
    VkDescriptorPool descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet descriptor_set = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkSampler sampler = VK_NULL_HANDLE;
    VkImage texture_image = VK_NULL_HANDLE;
    VkImageView texture_view = VK_NULL_HANDLE;
    VkDeviceMemory texture_memory = VK_NULL_HANDLE;
    int texture_width = 0, texture_height = 0;
    PixelFormat texture_pixel_format = PixelFormat::Rgba8;
    bool texture_initialized = false;
    int roi_x = 0, roi_y = 0, roi_width = 1, roi_height = 1;

    struct Buffer {
        VkBuffer handle = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        void* mapped = nullptr;
        VkDeviceSize capacity = 0;
        bool coherent = false;
    } staging, readback;

    static VKAPI_ATTR VkBool32 VKAPI_CALL debug_callback(
        VkDebugUtilsMessageSeverityFlagBitsEXT severity,
        VkDebugUtilsMessageTypeFlagsEXT,
        const VkDebugUtilsMessengerCallbackDataEXT* data, void* userdata) {
        auto* self = static_cast<Impl*>(userdata);
        if (severity & VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT)
            ++self->validation_errors;
        if (severity & (VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                        VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT))
            std::cerr << "[Vulkan] " << data->pMessage << '\n';
        return VK_FALSE;
    }

    std::uint32_t memory_type(std::uint32_t bits, VkMemoryPropertyFlags required,
                              VkMemoryPropertyFlags preferred = 0) const {
        VkPhysicalDeviceMemoryProperties memory{};
        vkGetPhysicalDeviceMemoryProperties(physical, &memory);
        for (int pass = 0; pass != 2; ++pass) {
            const auto flags = required | (pass == 0 ? preferred : 0);
            for (std::uint32_t i = 0; i < memory.memoryTypeCount; ++i)
                if ((bits & (1u << i)) &&
                    (memory.memoryTypes[i].propertyFlags & flags) == flags) return i;
        }
        throw std::runtime_error("No compatible Vulkan memory type");
    }

    void free_buffer(Buffer& buffer) {
        if (buffer.mapped) vkUnmapMemory(device, buffer.memory);
        if (buffer.handle) vkDestroyBuffer(device, buffer.handle, nullptr);
        if (buffer.memory) vkFreeMemory(device, buffer.memory, nullptr);
        buffer = {};
    }

    void ensure_buffer(Buffer& buffer, VkDeviceSize bytes, VkBufferUsageFlags usage) {
        if (buffer.capacity >= bytes) return;
        free_buffer(buffer);
        VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        info.size = bytes;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        check(vkCreateBuffer(device, &info, nullptr, &buffer.handle), "vkCreateBuffer");
        VkMemoryRequirements requirements{};
        vkGetBufferMemoryRequirements(device, buffer.handle, &requirements);
        const auto type = memory_type(requirements.memoryTypeBits,
                                      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
                                      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        VkPhysicalDeviceMemoryProperties memory{};
        vkGetPhysicalDeviceMemoryProperties(physical, &memory);
        buffer.coherent = (memory.memoryTypes[type].propertyFlags &
                           VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
        VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocation.allocationSize = requirements.size;
        allocation.memoryTypeIndex = type;
        check(vkAllocateMemory(device, &allocation, nullptr, &buffer.memory), "vkAllocateMemory(buffer)");
        check(vkBindBufferMemory(device, buffer.handle, buffer.memory, 0), "vkBindBufferMemory");
        check(vkMapMemory(device, buffer.memory, 0, VK_WHOLE_SIZE, 0, &buffer.mapped), "vkMapMemory");
        buffer.capacity = bytes;
    }

    void wait_for_frame() {
        if (!device || !fence) return;
        const auto wait_start = CpuClock::now();
        check(vkWaitForFences(device, 1, &fence, VK_TRUE, UINT64_MAX), "vkWaitForFences");
        stats.cpu_frame_wait_ms += elapsed_ms(wait_start);
        if (query_pending) {
            std::uint64_t values[3]{};
            const auto result = vkGetQueryPoolResults(device, query_pool, 0, 3,
                sizeof(values), values, sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT);
            if (result == VK_SUCCESS) {
                const auto mask = timestamp_bits >= 64 ? UINT64_MAX :
                                  ((std::uint64_t(1) << timestamp_bits) - 1);
                stats.gpu_ms = double((values[2] - values[0]) & mask) *
                               properties.limits.timestampPeriod * 1e-6;
                stats.draw_ms = double((values[2] - values[1]) & mask) *
                                properties.limits.timestampPeriod * 1e-6;
            } else if (result != VK_NOT_READY) check(result, "vkGetQueryPoolResults");
            query_pending = false;
        }
        collect_upload_timing();
    }

    void collect_upload_timing() {
        if (!upload_query_pending) return;
        // A newly queued reset has not necessarily executed yet. The upload
        // fence prevents reading the preceding use's still-available queries.
        const auto complete = vkGetFenceStatus(device, upload_fence);
        if (complete == VK_NOT_READY) return;
        check(complete, "vkGetFenceStatus(upload)");
        std::uint64_t values[2]{};
        const auto result = vkGetQueryPoolResults(device, upload_query_pool, 0, 2,
            sizeof(values), values, sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT);
        if (result == VK_NOT_READY) return;
        check(result, "vkGetQueryPoolResults(upload)");
        const auto mask = timestamp_bits >= 64 ? UINT64_MAX :
                          ((std::uint64_t(1) << timestamp_bits) - 1);
        stats.upload_gpu_ms = double((values[1] - values[0]) & mask) *
                              properties.limits.timestampPeriod * 1e-6;
        upload_query_pending = false;
    }

    void wait_for_upload() {
        const auto wait_start = CpuClock::now();
        check(vkWaitForFences(device, 1, &upload_fence, VK_TRUE, UINT64_MAX),
              "vkWaitForFences(upload)");
        stats.cpu_upload_wait_ms += elapsed_ms(wait_start);
        collect_upload_timing();
    }

    bool frame_ready() const {
        if (!device || !fence || !window || glfwWindowShouldClose(window) ||
            glfwGetWindowAttrib(window, GLFW_ICONIFIED)) return false;
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width <= 0 || height <= 0) return false;
        const auto result = vkGetFenceStatus(device, fence);
        if (result == VK_NOT_READY) return false;
        check(result, "vkGetFenceStatus");
        return true;
    }

    void create_instance(bool validation) {
        std::uint32_t count = 0;
        const auto* required = glfwGetRequiredInstanceExtensions(&count);
        if (!required || !count) throw std::runtime_error("GLFW found no Vulkan WSI extensions");
        std::vector<const char*> extensions(required, required + count);
        std::vector<const char*> layers;
        if (validation) {
            std::uint32_t n = 0;
            check(vkEnumerateInstanceLayerProperties(&n, nullptr), "vkEnumerateInstanceLayerProperties");
            std::vector<VkLayerProperties> available(n);
            check(vkEnumerateInstanceLayerProperties(&n, available.data()), "vkEnumerateInstanceLayerProperties");
            for (const auto& layer : available)
                if (!std::strcmp(layer.layerName, "VK_LAYER_KHRONOS_validation"))
                    layers.push_back("VK_LAYER_KHRONOS_validation");
            if (layers.empty()) std::cerr << "[Vulkan] Validation requested but layer is unavailable\n";
        }
        std::uint32_t n = 0;
        check(vkEnumerateInstanceExtensionProperties(nullptr, &n, nullptr), "vkEnumerateInstanceExtensionProperties");
        std::vector<VkExtensionProperties> available(n);
        check(vkEnumerateInstanceExtensionProperties(nullptr, &n, available.data()), "vkEnumerateInstanceExtensionProperties");
        bool debug_available = false;
        for (const auto& extension : available)
            if (!std::strcmp(extension.extensionName, VK_EXT_DEBUG_UTILS_EXTENSION_NAME))
                debug_available = true;
        if (!layers.empty() && debug_available) extensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName = "IMU Fisheye Timewarp";
        app.applicationVersion = VK_MAKE_VERSION(0, 1, 0);
        app.pEngineName = "Single-pass output-driven fisheye reprojection";
        app.apiVersion = VK_API_VERSION_1_0;
        VkDebugUtilsMessengerCreateInfoEXT debug{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
        debug.messageSeverity = VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
                                VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
        debug.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
        debug.pfnUserCallback = debug_callback;
        debug.pUserData = this;
        VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        info.pApplicationInfo = &app;
        info.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
        info.ppEnabledExtensionNames = extensions.data();
        info.enabledLayerCount = static_cast<std::uint32_t>(layers.size());
        info.ppEnabledLayerNames = layers.data();
        if (!layers.empty() && debug_available) info.pNext = &debug;
        check(vkCreateInstance(&info, nullptr, &instance), "vkCreateInstance");
        stats.validation_enabled = !layers.empty();
        if (info.pNext) {
            const auto create = reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkCreateDebugUtilsMessengerEXT"));
            if (create) check(create(instance, &debug, nullptr, &debug_messenger), "vkCreateDebugUtilsMessengerEXT");
        }
        check(glfwCreateWindowSurface(instance, window, nullptr, &surface), "glfwCreateWindowSurface");
    }

    void create_device() {
        std::uint32_t count = 0;
        check(vkEnumeratePhysicalDevices(instance, &count, nullptr), "vkEnumeratePhysicalDevices");
        if (!count) throw std::runtime_error("No Vulkan physical device found");
        std::vector<VkPhysicalDevice> candidates(count);
        check(vkEnumeratePhysicalDevices(instance, &count, candidates.data()), "vkEnumeratePhysicalDevices");
        int best = -1;
        for (auto candidate : candidates) {
            std::uint32_t extension_count = 0;
            check(vkEnumerateDeviceExtensionProperties(candidate, nullptr, &extension_count, nullptr), "vkEnumerateDeviceExtensionProperties");
            std::vector<VkExtensionProperties> extensions(extension_count);
            check(vkEnumerateDeviceExtensionProperties(candidate, nullptr, &extension_count, extensions.data()), "vkEnumerateDeviceExtensionProperties");
            bool swap_supported = false;
            for (const auto& extension : extensions)
                if (!std::strcmp(extension.extensionName, VK_KHR_SWAPCHAIN_EXTENSION_NAME)) swap_supported = true;
            if (!swap_supported) continue;
            VkFormatProperties format{};
            vkGetPhysicalDeviceFormatProperties(candidate, VK_FORMAT_R8G8B8A8_UNORM, &format);
            const auto needed = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
            if ((format.optimalTilingFeatures & needed) != needed) continue;
            std::uint32_t queue_count = 0;
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &queue_count, nullptr);
            std::vector<VkQueueFamilyProperties> queues(queue_count);
            vkGetPhysicalDeviceQueueFamilyProperties(candidate, &queue_count, queues.data());
            VkPhysicalDeviceProperties candidate_properties{};
            vkGetPhysicalDeviceProperties(candidate, &candidate_properties);
            for (std::uint32_t i = 0; i < queue_count; ++i) {
                VkBool32 present = VK_FALSE;
                check(vkGetPhysicalDeviceSurfaceSupportKHR(candidate, i, surface, &present), "vkGetPhysicalDeviceSurfaceSupportKHR");
                if (!present || !(queues[i].queueFlags & VK_QUEUE_GRAPHICS_BIT)) continue;
                const int score = candidate_properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 100 : 10;
                if (score > best) {
                    best = score;
                    physical = candidate;
                    properties = candidate_properties;
                    queue_family = i;
                    timestamp_bits = queues[i].timestampValidBits;
                }
            }
        }
        if (!physical) throw std::runtime_error("No Vulkan graphics+present queue with RGBA8 linear sampling");
        stats.device_name = properties.deviceName;
        const float priority = 1;
        VkDeviceQueueCreateInfo queue_info{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queue_info.queueFamilyIndex = queue_family;
        queue_info.queueCount = 1;
        queue_info.pQueuePriorities = &priority;
        const char* extension = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
        VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        info.queueCreateInfoCount = 1;
        info.pQueueCreateInfos = &queue_info;
        info.enabledExtensionCount = 1;
        info.ppEnabledExtensionNames = &extension;
        check(vkCreateDevice(physical, &info, nullptr, &device), "vkCreateDevice");
        vkGetDeviceQueue(device, queue_family, 0, &queue);
        VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        pool.queueFamilyIndex = queue_family;
        check(vkCreateCommandPool(device, &pool, nullptr, &command_pool), "vkCreateCommandPool");
        VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocate.commandPool = command_pool;
        allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocate.commandBufferCount = 1;
        check(vkAllocateCommandBuffers(device, &allocate, &command), "vkAllocateCommandBuffers");
        check(vkAllocateCommandBuffers(device, &allocate, &upload_command), "vkAllocateCommandBuffers(upload)");
        VkFenceCreateInfo fence_info{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence_info.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        check(vkCreateFence(device, &fence_info, nullptr, &fence), "vkCreateFence");
        check(vkCreateFence(device, &fence_info, nullptr, &upload_fence), "vkCreateFence(upload)");
        VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        check(vkCreateSemaphore(device, &semaphore, nullptr, &acquired), "vkCreateSemaphore(acquire)");
        if (timestamp_bits) {
            VkQueryPoolCreateInfo query{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
            query.queryType = VK_QUERY_TYPE_TIMESTAMP;
            query.queryCount = 3;
            check(vkCreateQueryPool(device, &query, nullptr, &query_pool), "vkCreateQueryPool");
            query.queryCount = 2;
            check(vkCreateQueryPool(device, &query, nullptr, &upload_query_pool), "vkCreateQueryPool(upload)");
            stats.timestamps_supported = true;
        }
    }

    void create_descriptors() {
        VkDescriptorSetLayoutBinding binding{};
        binding.binding = 0;
        binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        binding.descriptorCount = 1;
        binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        layout.bindingCount = 1;
        layout.pBindings = &binding;
        check(vkCreateDescriptorSetLayout(device, &layout, nullptr, &descriptor_layout), "vkCreateDescriptorSetLayout");
        VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1};
        VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        pool.maxSets = 1;
        pool.poolSizeCount = 1;
        pool.pPoolSizes = &size;
        check(vkCreateDescriptorPool(device, &pool, nullptr, &descriptor_pool), "vkCreateDescriptorPool");
        VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        allocate.descriptorPool = descriptor_pool;
        allocate.descriptorSetCount = 1;
        allocate.pSetLayouts = &descriptor_layout;
        check(vkAllocateDescriptorSets(device, &allocate, &descriptor_set), "vkAllocateDescriptorSets");
        VkPushConstantRange range{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PushConstants)};
        VkPipelineLayoutCreateInfo pipeline_info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pipeline_info.setLayoutCount = 1;
        pipeline_info.pSetLayouts = &descriptor_layout;
        pipeline_info.pushConstantRangeCount = 1;
        pipeline_info.pPushConstantRanges = &range;
        check(vkCreatePipelineLayout(device, &pipeline_info, nullptr, &pipeline_layout), "vkCreatePipelineLayout");
        VkSamplerCreateInfo sample{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        sample.magFilter = sample.minFilter = VK_FILTER_LINEAR;
        sample.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        sample.addressModeU = sample.addressModeV = sample.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sample.maxLod = 0;
        check(vkCreateSampler(device, &sample, nullptr, &sampler), "vkCreateSampler");
    }

    VkImageView make_view(VkImage image, VkFormat format,
                          PixelFormat pixel_format = PixelFormat::Rgba8) {
        VkImageViewCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        info.image = image;
        info.viewType = VK_IMAGE_VIEW_TYPE_2D;
        info.format = format;
        // Source images use portable RGBA8 storage. Interpret BGRA memory via
        // the sampled view, without a CPU conversion or shader branch/pass.
        if (pixel_format == PixelFormat::Bgra8)
            info.components = {VK_COMPONENT_SWIZZLE_B, VK_COMPONENT_SWIZZLE_G,
                               VK_COMPONENT_SWIZZLE_R, VK_COMPONENT_SWIZZLE_ONE};
        info.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        info.subresourceRange.levelCount = 1;
        info.subresourceRange.layerCount = 1;
        VkImageView view = VK_NULL_HANDLE;
        check(vkCreateImageView(device, &info, nullptr, &view), "vkCreateImageView");
        return view;
    }

    void free_texture() {
        if (texture_view) vkDestroyImageView(device, texture_view, nullptr);
        if (texture_image) vkDestroyImage(device, texture_image, nullptr);
        if (texture_memory) vkFreeMemory(device, texture_memory, nullptr);
        texture_view = VK_NULL_HANDLE;
        texture_image = VK_NULL_HANDLE;
        texture_memory = VK_NULL_HANDLE;
        texture_width = texture_height = 0;
        texture_initialized = false;
    }

    void ensure_texture(int width, int height, PixelFormat pixel_format) {
        if (texture_width == width && texture_height == height &&
            texture_pixel_format == pixel_format) return;
        // Descriptor/image replacement must wait for every use of the old image.
        wait_for_frame();
        wait_for_upload();
        free_texture();
        if (width <= 0 || height <= 0 ||
            std::uint32_t(width) > properties.limits.maxImageDimension2D ||
            std::uint32_t(height) > properties.limits.maxImageDimension2D)
            throw std::runtime_error("Source dimensions exceed Vulkan texture limits");
        VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        image.imageType = VK_IMAGE_TYPE_2D;
        image.format = VK_FORMAT_R8G8B8A8_UNORM;
        image.extent = {std::uint32_t(width), std::uint32_t(height), 1};
        image.mipLevels = image.arrayLayers = 1;
        image.samples = VK_SAMPLE_COUNT_1_BIT;
        image.tiling = VK_IMAGE_TILING_OPTIMAL;
        image.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        image.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        image.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        check(vkCreateImage(device, &image, nullptr, &texture_image), "vkCreateImage(texture)");
        VkMemoryRequirements requirements{};
        vkGetImageMemoryRequirements(device, texture_image, &requirements);
        VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocation.allocationSize = requirements.size;
        allocation.memoryTypeIndex = memory_type(requirements.memoryTypeBits, 0, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        check(vkAllocateMemory(device, &allocation, nullptr, &texture_memory), "vkAllocateMemory(texture)");
        check(vkBindImageMemory(device, texture_image, texture_memory, 0), "vkBindImageMemory");
        texture_view = make_view(texture_image, VK_FORMAT_R8G8B8A8_UNORM, pixel_format);
        texture_width = width;
        texture_height = height;
        texture_pixel_format = pixel_format;
        VkDescriptorImageInfo descriptor{sampler, texture_view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = descriptor_set;
        write.dstBinding = 0;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.pImageInfo = &descriptor;
        vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }

    void upload_pixels(int width, int height, int full_width, int full_height,
                       int x, int y, const std::uint8_t* pixels,
                       std::size_t row_stride, std::uint64_t sequence,
                       PixelFormat pixel_format) {
        if (pixel_format != PixelFormat::Rgba8 && pixel_format != PixelFormat::Bgra8)
            throw std::invalid_argument("Unsupported source pixel byte order");
        if (width <= 0 || height <= 0 || x < 0 || y < 0 || !pixels ||
            width > full_width || height > full_height ||
            x > full_width - width || y > full_height - height ||
            std::uint64_t(width) * std::uint64_t(height) * 4 >
                std::numeric_limits<std::size_t>::max() ||
            row_stride < std::uint64_t(width) * 4 ||
            (height > 1 && row_stride > (std::numeric_limits<std::size_t>::max() -
                std::size_t(width) * 4) / std::size_t(height - 1)))
            throw std::invalid_argument("Invalid strided RGBA frame / ROI dimensions");
        if (std::uint32_t(full_width) > properties.limits.maxImageDimension2D ||
            std::uint32_t(full_height) > properties.limits.maxImageDimension2D)
            throw std::invalid_argument("Source dimensions exceed Vulkan texture limits");
        // Only the transfer owns staging. The previous draw may still be running
        // while the CPU copies a new ROI. A queue barrier orders texture access.
        wait_for_upload();
        // Allocate once at sensor size. Varying ROI dimensions do not reallocate.
        ensure_texture(full_width, full_height, pixel_format);
        const auto maximum_bytes = VkDeviceSize(full_width) * VkDeviceSize(full_height) * 4;
        ensure_buffer(staging, maximum_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
        const auto copy_start = CpuClock::now();
        const auto row_bytes = std::size_t(width) * 4;
        if (row_stride == row_bytes) {
            std::memcpy(staging.mapped, pixels, row_bytes * std::size_t(height));
        } else {
            auto* target = static_cast<std::uint8_t*>(staging.mapped);
            for (int row = 0; row < height; ++row)
                std::memcpy(target + std::size_t(row) * row_bytes,
                            pixels + std::size_t(row) * row_stride, row_bytes);
        }
        if (!staging.coherent) {
            VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
            range.memory = staging.memory;
            range.size = VK_WHOLE_SIZE;
            check(vkFlushMappedMemoryRanges(device, 1, &range), "vkFlushMappedMemoryRanges");
        }
        stats.cpu_upload_copy_ms += elapsed_ms(copy_start);
        roi_x = x; roi_y = y;
        roi_width = width; roi_height = height;
        check(vkResetCommandBuffer(upload_command, 0), "vkResetCommandBuffer(upload)");
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        check(vkBeginCommandBuffer(upload_command, &begin), "vkBeginCommandBuffer(upload)");
        image_barrier(upload_command, texture_image,
            texture_initialized ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL : VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            texture_initialized ? VK_ACCESS_SHADER_READ_BIT : 0, VK_ACCESS_TRANSFER_WRITE_BIT,
            texture_initialized ? VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT : VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT);
        if (upload_query_pool) {
            vkCmdResetQueryPool(upload_command, upload_query_pool, 0, 2);
            vkCmdWriteTimestamp(upload_command, VK_PIPELINE_STAGE_TRANSFER_BIT, upload_query_pool, 0);
        }
        VkBufferImageCopy copy{};
        copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        copy.imageSubresource.layerCount = 1;
        copy.imageExtent = {std::uint32_t(width), std::uint32_t(height), 1};
        vkCmdCopyBufferToImage(upload_command, staging.handle, texture_image,
                              VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
        if (upload_query_pool)
            vkCmdWriteTimestamp(upload_command, VK_PIPELINE_STAGE_TRANSFER_BIT, upload_query_pool, 1);
        image_barrier(upload_command, texture_image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT,
            VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        check(vkEndCommandBuffer(upload_command), "vkEndCommandBuffer(upload)");
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &upload_command;
        check(vkResetFences(device, 1, &upload_fence), "vkResetFences(upload)");
        check(vkQueueSubmit(queue, 1, &submit, upload_fence), "vkQueueSubmit(upload)");
        upload_query_pending = upload_query_pool != VK_NULL_HANDLE;
        texture_initialized = true;
        ++stats.uploaded_frames;
        stats.uploaded_bytes += std::uint64_t(row_bytes) * std::uint64_t(height);
        stats.last_source_sequence = sequence;
    }

    void upload(const RgbaFrame& frame) {
        const auto full_width = frame.full_width > 0 ? frame.full_width : frame.width;
        const auto full_height = frame.full_height > 0 ? frame.full_height : frame.height;
        if (frame.width <= 0 || frame.height <= 0 ||
            frame.pixels.size() != std::uint64_t(frame.width) * frame.height * 4)
            throw std::invalid_argument("Invalid tightly packed RGBA storage");
        upload_pixels(frame.width, frame.height, full_width, full_height,
                      frame.roi_x, frame.roi_y, frame.pixels.data(),
                      std::size_t(frame.width) * 4, frame.sequence, frame.pixel_format);
    }

    void create_pipeline() {
        const auto vertex_code = read_spirv(shader_directory + "/fisheye.vert.spv");
        const auto fragment_code = read_spirv(shader_directory + "/fisheye.frag.spv");
        VkShaderModule vertex = VK_NULL_HANDLE, fragment = VK_NULL_HANDLE;
        const auto make = [this](const std::vector<std::uint32_t>& words, VkShaderModule& module) {
            VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
            info.codeSize = words.size() * 4;
            info.pCode = words.data();
            check(vkCreateShaderModule(device, &info, nullptr, &module), "vkCreateShaderModule");
        };
        try {
            make(vertex_code, vertex); make(fragment_code, fragment);
            VkPipelineShaderStageCreateInfo stages[2]{};
            for (auto& stage : stages) {
                stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
                stage.pName = "main";
            }
            stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT; stages[0].module = vertex;
            stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT; stages[1].module = fragment;
            VkPipelineVertexInputStateCreateInfo input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
            VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
            assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
            VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
            viewport.viewportCount = viewport.scissorCount = 1;
            VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
            raster.polygonMode = VK_POLYGON_MODE_FILL;
            raster.cullMode = VK_CULL_MODE_NONE;
            raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
            raster.lineWidth = 1;
            VkPipelineMultisampleStateCreateInfo samples{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
            samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
            VkPipelineColorBlendAttachmentState attachment{};
            attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                        VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
            VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
            blend.attachmentCount = 1;
            blend.pAttachments = &attachment;
            const VkDynamicState dynamic_states[]{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
            VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
            dynamic.dynamicStateCount = 2;
            dynamic.pDynamicStates = dynamic_states;
            VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
            info.stageCount = 2; info.pStages = stages;
            info.pVertexInputState = &input; info.pInputAssemblyState = &assembly;
            info.pViewportState = &viewport; info.pRasterizationState = &raster;
            info.pMultisampleState = &samples; info.pColorBlendState = &blend;
            info.pDynamicState = &dynamic;
            info.layout = pipeline_layout; info.renderPass = render_pass;
            check(vkCreateGraphicsPipelines(device, VK_NULL_HANDLE, 1, &info, nullptr, &pipeline), "vkCreateGraphicsPipelines");
        } catch (...) {
            if (vertex) vkDestroyShaderModule(device, vertex, nullptr);
            if (fragment) vkDestroyShaderModule(device, fragment, nullptr);
            throw;
        }
        vkDestroyShaderModule(device, vertex, nullptr);
        vkDestroyShaderModule(device, fragment, nullptr);
    }

    void free_swapchain() {
        for (auto framebuffer : framebuffers) vkDestroyFramebuffer(device, framebuffer, nullptr);
        framebuffers.clear();
        if (pipeline) vkDestroyPipeline(device, pipeline, nullptr);
        if (render_pass) vkDestroyRenderPass(device, render_pass, nullptr);
        pipeline = VK_NULL_HANDLE; render_pass = VK_NULL_HANDLE;
        for (auto view : swap_views) vkDestroyImageView(device, view, nullptr);
        swap_views.clear(); swap_images.clear();
        for (auto semaphore : present_ready) vkDestroySemaphore(device, semaphore, nullptr);
        present_ready.clear();
        if (swapchain) vkDestroySwapchainKHR(device, swapchain, nullptr);
        swapchain = VK_NULL_HANDLE;
    }

    bool create_swapchain() {
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width <= 0 || height <= 0) return false;
        // Resize and shutdown are the only device-idle boundaries.
        check(vkDeviceWaitIdle(device), "vkDeviceWaitIdle(resize)");
        query_pending = false;
        collect_upload_timing();
        image_acquired = false;
        free_swapchain();
        VkSurfaceCapabilitiesKHR capabilities{};
        check(vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physical, surface, &capabilities), "vkGetPhysicalDeviceSurfaceCapabilitiesKHR");
        std::uint32_t count = 0;
        check(vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &count, nullptr), "vkGetPhysicalDeviceSurfaceFormatsKHR");
        if (!count) throw std::runtime_error("Surface has no Vulkan formats");
        std::vector<VkSurfaceFormatKHR> formats(count);
        check(vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &count, formats.data()), "vkGetPhysicalDeviceSurfaceFormatsKHR");
        auto selected = formats.front();
        if (formats.size() == 1 && selected.format == VK_FORMAT_UNDEFINED)
            selected = {VK_FORMAT_B8G8R8A8_UNORM, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR};
        for (const auto preferred : {VK_FORMAT_B8G8R8A8_UNORM, VK_FORMAT_R8G8B8A8_UNORM,
                                     VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_SRGB}) {
            const auto found = std::find_if(formats.begin(), formats.end(), [preferred](auto value) {
                return value.format == preferred && value.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
            });
            if (found != formats.end()) { selected = *found; break; }
        }
        swap_format = selected.format;
        check(vkGetPhysicalDeviceSurfacePresentModesKHR(physical, surface, &count, nullptr), "vkGetPhysicalDeviceSurfacePresentModesKHR");
        std::vector<VkPresentModeKHR> modes(count);
        check(vkGetPhysicalDeviceSurfacePresentModesKHR(physical, surface, &count, modes.data()), "vkGetPhysicalDeviceSurfacePresentModesKHR");
        const auto supports = [&modes](VkPresentModeKHR mode) {
            return std::find(modes.begin(), modes.end(), mode) != modes.end();
        };
        auto mode = VK_PRESENT_MODE_FIFO_KHR;
        if (prefer_immediate && supports(VK_PRESENT_MODE_IMMEDIATE_KHR)) mode = VK_PRESENT_MODE_IMMEDIATE_KHR;
        else if (supports(VK_PRESENT_MODE_MAILBOX_KHR)) mode = VK_PRESENT_MODE_MAILBOX_KHR;
        else if (supports(VK_PRESENT_MODE_IMMEDIATE_KHR)) mode = VK_PRESENT_MODE_IMMEDIATE_KHR;
        stats.present_mode = mode == VK_PRESENT_MODE_MAILBOX_KHR ? "MAILBOX" :
                             mode == VK_PRESENT_MODE_IMMEDIATE_KHR ? "IMMEDIATE" : "FIFO";
        extent = capabilities.currentExtent;
        if (extent.width == UINT32_MAX) {
            extent.width = std::clamp(std::uint32_t(width), capabilities.minImageExtent.width, capabilities.maxImageExtent.width);
            extent.height = std::clamp(std::uint32_t(height), capabilities.minImageExtent.height, capabilities.maxImageExtent.height);
        }
        std::uint32_t images = capabilities.minImageCount + 1;
        if (capabilities.maxImageCount) images = std::min(images, capabilities.maxImageCount);
        VkCompositeAlphaFlagBitsKHR alpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        for (auto candidate : {VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR, VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
                               VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR, VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR})
            if (capabilities.supportedCompositeAlpha & candidate) { alpha = candidate; break; }
        const bool byte_format = swap_format == VK_FORMAT_B8G8R8A8_UNORM || swap_format == VK_FORMAT_R8G8B8A8_UNORM ||
                                 swap_format == VK_FORMAT_B8G8R8A8_SRGB || swap_format == VK_FORMAT_R8G8B8A8_SRGB;
        stats.screenshot_supported = byte_format && (capabilities.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
        VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
        info.surface = surface; info.minImageCount = images;
        info.imageFormat = swap_format; info.imageColorSpace = selected.colorSpace;
        info.imageExtent = extent; info.imageArrayLayers = 1;
        info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                          (stats.screenshot_supported ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0);
        info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.preTransform = capabilities.currentTransform;
        info.compositeAlpha = alpha; info.presentMode = mode; info.clipped = VK_TRUE;
        check(vkCreateSwapchainKHR(device, &info, nullptr, &swapchain), "vkCreateSwapchainKHR");
        check(vkGetSwapchainImagesKHR(device, swapchain, &count, nullptr), "vkGetSwapchainImagesKHR");
        swap_images.resize(count);
        check(vkGetSwapchainImagesKHR(device, swapchain, &count, swap_images.data()), "vkGetSwapchainImagesKHR");
        for (auto image : swap_images) swap_views.push_back(make_view(image, swap_format));
        VkAttachmentDescription attachment{};
        attachment.format = swap_format; attachment.samples = VK_SAMPLE_COUNT_1_BIT;
        attachment.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        attachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        attachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        attachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        attachment.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        VkAttachmentReference reference{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1; subpass.pColorAttachments = &reference;
        VkSubpassDependency dependency{};
        dependency.srcSubpass = VK_SUBPASS_EXTERNAL; dependency.dstSubpass = 0;
        dependency.srcStageMask = dependency.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        dependency.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        VkRenderPassCreateInfo pass{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        pass.attachmentCount = 1; pass.pAttachments = &attachment;
        pass.subpassCount = 1; pass.pSubpasses = &subpass;
        pass.dependencyCount = 1; pass.pDependencies = &dependency;
        check(vkCreateRenderPass(device, &pass, nullptr, &render_pass), "vkCreateRenderPass");
        create_pipeline();
        for (auto view : swap_views) {
            VkFramebufferCreateInfo framebuffer{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
            framebuffer.renderPass = render_pass;
            framebuffer.attachmentCount = 1; framebuffer.pAttachments = &view;
            framebuffer.width = extent.width; framebuffer.height = extent.height; framebuffer.layers = 1;
            VkFramebuffer handle = VK_NULL_HANDLE;
            check(vkCreateFramebuffer(device, &framebuffer, nullptr, &handle), "vkCreateFramebuffer");
            framebuffers.push_back(handle);
            VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
            VkSemaphore ready = VK_NULL_HANDLE;
            check(vkCreateSemaphore(device, &semaphore, nullptr, &ready), "vkCreateSemaphore(present)");
            present_ready.push_back(ready);
        }
        stats.width = int(extent.width); stats.height = int(extent.height);
        resized = false;
        return true;
    }

    void image_barrier(VkCommandBuffer target, VkImage image,
                       VkImageLayout old_layout, VkImageLayout new_layout,
                       VkAccessFlags source_access, VkAccessFlags destination_access,
                       VkPipelineStageFlags source_stage, VkPipelineStageFlags destination_stage) {
        VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        barrier.srcAccessMask = source_access; barrier.dstAccessMask = destination_access;
        barrier.oldLayout = old_layout; barrier.newLayout = new_layout;
        barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = image;
        barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        barrier.subresourceRange.levelCount = barrier.subresourceRange.layerCount = 1;
        vkCmdPipelineBarrier(target, source_stage, destination_stage, 0, 0, nullptr, 0, nullptr, 1, &barrier);
    }

    void write_screenshot() {
        wait_for_frame();
        if (!readback.coherent) {
            VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
            range.memory = readback.memory; range.size = VK_WHOLE_SIZE;
            check(vkInvalidateMappedMemoryRanges(device, 1, &range), "vkInvalidateMappedMemoryRanges");
        }
        std::ofstream output(screenshot_path, std::ios::binary);
        if (!output) throw std::runtime_error("Cannot write screenshot: " + screenshot_path);
        output << "P6\n" << extent.width << ' ' << extent.height << "\n255\n";
        const auto* bytes = static_cast<const std::uint8_t*>(readback.mapped);
        const bool bgra = swap_format == VK_FORMAT_B8G8R8A8_UNORM || swap_format == VK_FORMAT_B8G8R8A8_SRGB;
        std::vector<char> row(std::size_t(extent.width) * 3);
        for (std::uint32_t y = 0; y < extent.height; ++y) {
            for (std::uint32_t x = 0; x < extent.width; ++x) {
                const auto offset = (std::size_t(y) * extent.width + x) * 4;
                row[x * 3] = char(bytes[offset + (bgra ? 2 : 0)]);
                row[x * 3 + 1] = char(bytes[offset + 1]);
                row[x * 3 + 2] = char(bytes[offset + (bgra ? 0 : 2)]);
            }
            output.write(row.data(), std::streamsize(row.size()));
        }
        if (!output) throw std::runtime_error("Failed to write screenshot: " + screenshot_path);
        screenshot_path.clear();
    }

    bool prepare_frame(bool nonblocking) {
        if (!device) throw std::logic_error("Renderer is not initialized");
        if (image_acquired) return true;
        if (nonblocking && !frame_ready()) return false;
        int width = 0, height = 0;
        glfwGetFramebufferSize(window, &width, &height);
        if (width <= 0 || height <= 0) return false;
        if ((resized || !swapchain) && !create_swapchain()) return false;
        wait_for_frame();
        const auto acquire_start = CpuClock::now();
        auto acquired_result = vkAcquireNextImageKHR(device, swapchain,
            nonblocking ? 0 : UINT64_MAX, acquired, VK_NULL_HANDLE, &acquired_index);
        stats.cpu_acquire_ms += elapsed_ms(acquire_start);
        if (acquired_result == VK_NOT_READY || acquired_result == VK_TIMEOUT) return false;
        if (acquired_result == VK_ERROR_OUT_OF_DATE_KHR) { resized = true; return false; }
        if (acquired_result == VK_SUBOPTIMAL_KHR) resized = true;
        else check(acquired_result, "vkAcquireNextImageKHR");
        image_acquired = true;
        return true;
    }

    bool render(const RenderParams& params, bool nonblocking) {
        if (!prepare_frame(nonblocking)) return false;
        const auto image_index = acquired_index;
        const bool screenshot = !screenshot_path.empty();
        if (screenshot && !stats.screenshot_supported)
            throw std::runtime_error("This Vulkan surface does not support RGBA8 screenshot readback");
        if (screenshot) ensure_buffer(readback, VkDeviceSize(extent.width) * extent.height * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
        check(vkResetCommandBuffer(command, 0), "vkResetCommandBuffer");
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        check(vkBeginCommandBuffer(command, &begin), "vkBeginCommandBuffer");
        if (query_pool) {
            vkCmdResetQueryPool(command, query_pool, 0, 3);
            vkCmdWriteTimestamp(command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, query_pool, 0);
        }
        if (query_pool) vkCmdWriteTimestamp(command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, query_pool, 1);
        VkRenderPassBeginInfo pass{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        pass.renderPass = render_pass; pass.framebuffer = framebuffers[image_index];
        pass.renderArea.extent = extent;
        vkCmdBeginRenderPass(command, &pass, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
        VkViewport viewport{0, 0, float(extent.width), float(extent.height), 0, 1};
        VkRect2D scissor{{0, 0}, extent};
        vkCmdSetViewport(command, 0, 1, &viewport);
        vkCmdSetScissor(command, 0, 1, &scissor);
        vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_layout, 0, 1, &descriptor_set, 0, nullptr);
        PushConstants push{};
        for (int row = 0; row != 3; ++row)
            for (int column = 0; column != 3; ++column)
                push.rows[row][column] = params.target_to_source[row * 3 + column];
        // Reuse the three unused row padding slots; keep the Vulkan 1.0
        // minimum guaranteed 128-byte push-constant layout unchanged.
        push.rows[0][3] = params.show_overlay ? params.camera_latency_ms : -1.0f;
        push.rows[1][3] = params.prediction_ms;
        push.rows[2][3] = float(params.hardware_gain);
        push.intrinsics[0] = params.fx; push.intrinsics[1] = params.fy;
        push.intrinsics[2] = params.cx; push.intrinsics[3] = params.cy;
        std::copy(params.k.begin(), params.k.end(), push.k);
        push.roi[0] = float(roi_x); push.roi[1] = float(roi_y);
        push.roi[2] = float(roi_width); push.roi[3] = float(roi_height);
        push.output[0] = params.raw_preview ? -1.0f :
            std::tan(std::clamp(params.output_fov_degrees, 1.0f, 175.0f) * 0.00872664625997164788f);
        push.output[1] = float(extent.height) / float(extent.width);
        push.output[2] = params.theta_max_radians;
        push.output[3] = params.valid_radius_pixels;
        push.texture[0] = float(texture_width); push.texture[1] = float(texture_height);
        // Encode small integer flags numerically in the existing float slot,
        // preserving the 128-byte Vulkan 1.0 push-constant budget. Bit 0 is the
        // swapchain sRGB flag; bits 1..2 carry the HUD mode (1 or 2). The shader
        // tests only bit 0 for output encoding, regardless of the selected mode.
        const unsigned srgb = (swap_format == VK_FORMAT_B8G8R8A8_SRGB ||
                               swap_format == VK_FORMAT_R8G8B8A8_SRGB) ? 1u : 0u;
        const unsigned compensation_mode = params.compensation_mode == 1 ? 1u : 2u;
        push.texture[2] = float(srgb | (compensation_mode << 1u));
        push.texture[3] = std::isfinite(params.brightness_gain) ?
            std::clamp(params.brightness_gain, 0.25f, 16.0f) : 1.0f;
        vkCmdPushConstants(command, pipeline_layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(push), &push);
        vkCmdDraw(command, 3, 1, 0, 0);
        vkCmdEndRenderPass(command);
        if (query_pool) vkCmdWriteTimestamp(command, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, query_pool, 2);
        if (screenshot) {
            image_barrier(command, swap_images[image_index], VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                VK_ACCESS_TRANSFER_READ_BIT, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkBufferImageCopy copy{};
            copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            copy.imageSubresource.layerCount = 1;
            copy.imageExtent = {extent.width, extent.height, 1};
            vkCmdCopyImageToBuffer(command, swap_images[image_index], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, readback.handle, 1, &copy);
            image_barrier(command, swap_images[image_index], VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_ACCESS_TRANSFER_READ_BIT, 0,
                VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT);
            VkBufferMemoryBarrier host{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
            host.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT; host.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
            host.srcQueueFamilyIndex = host.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            host.buffer = readback.handle; host.size = VK_WHOLE_SIZE;
            vkCmdPipelineBarrier(command, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT,
                                 0, 0, nullptr, 1, &host, 0, nullptr);
        }
        check(vkEndCommandBuffer(command), "vkEndCommandBuffer");
        const VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.waitSemaphoreCount = 1; submit.pWaitSemaphores = &acquired;
        submit.pWaitDstStageMask = &wait_stage;
        submit.commandBufferCount = 1; submit.pCommandBuffers = &command;
        submit.signalSemaphoreCount = 1; submit.pSignalSemaphores = &present_ready[image_index];
        check(vkResetFences(device, 1, &fence), "vkResetFences");
        stats.last_submit_host_seconds = host_seconds();
        check(vkQueueSubmit(queue, 1, &submit, fence), "vkQueueSubmit");
        image_acquired = false;
        query_pending = query_pool != VK_NULL_HANDLE;
        ++stats.submitted_frames;
        VkPresentInfoKHR present{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        present.waitSemaphoreCount = 1; present.pWaitSemaphores = &present_ready[image_index];
        present.swapchainCount = 1; present.pSwapchains = &swapchain;
        present.pImageIndices = &image_index;
        const auto present_start = CpuClock::now();
        const auto result = vkQueuePresentKHR(queue, &present);
        stats.last_present_return_host_seconds = host_seconds();
        stats.cpu_present_ms += elapsed_ms(present_start);
        if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR) resized = true;
        else check(result, "vkQueuePresentKHR");
        if (screenshot) write_screenshot();
        return true;
    }

    void shutdown() {
        if (device) {
            vkDeviceWaitIdle(device);
            free_swapchain();
            free_texture();
            free_buffer(staging); free_buffer(readback);
            if (sampler) vkDestroySampler(device, sampler, nullptr);
            if (pipeline_layout) vkDestroyPipelineLayout(device, pipeline_layout, nullptr);
            if (descriptor_pool) vkDestroyDescriptorPool(device, descriptor_pool, nullptr);
            if (descriptor_layout) vkDestroyDescriptorSetLayout(device, descriptor_layout, nullptr);
            if (query_pool) vkDestroyQueryPool(device, query_pool, nullptr);
            if (upload_query_pool) vkDestroyQueryPool(device, upload_query_pool, nullptr);
            if (acquired) vkDestroySemaphore(device, acquired, nullptr);
            if (fence) vkDestroyFence(device, fence, nullptr);
            if (upload_fence) vkDestroyFence(device, upload_fence, nullptr);
            if (command_pool) vkDestroyCommandPool(device, command_pool, nullptr);
            vkDestroyDevice(device, nullptr);
            device = VK_NULL_HANDLE;
        }
        if (surface) vkDestroySurfaceKHR(instance, surface, nullptr);
        surface = VK_NULL_HANDLE;
        if (debug_messenger) {
            const auto destroy = reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(instance, "vkDestroyDebugUtilsMessengerEXT"));
            if (destroy) destroy(instance, debug_messenger, nullptr);
        }
        debug_messenger = VK_NULL_HANDLE;
        if (instance) vkDestroyInstance(instance, nullptr);
        instance = VK_NULL_HANDLE;
        if (window) glfwDestroyWindow(window);
        window = nullptr;
        if (glfw_initialized) release_glfw();
        glfw_initialized = false;
    }
};

VulkanRenderer::VulkanRenderer() : impl_(std::make_unique<Impl>()) {}
VulkanRenderer::~VulkanRenderer() { impl_->shutdown(); }

void VulkanRenderer::init(int width, int height, const std::string& title,
                          const std::string& shader_directory, bool enable_validation,
                          bool prefer_immediate) {
    if (impl_->instance) throw std::logic_error("Renderer already initialized");
    if (width <= 0 || height <= 0) throw std::invalid_argument("Window dimensions must be positive");
    // Reset handles after a prior explicit shutdown, also supporting init retries.
    impl_->shutdown();
    impl_ = std::make_unique<Impl>();
    auto& self = *impl_;
    self.shader_directory = shader_directory.empty() ? IMU_SHADER_DIR : shader_directory;
    self.prefer_immediate = prefer_immediate;
    try {
        acquire_glfw();
        self.glfw_initialized = true;
        if (!glfwVulkanSupported()) throw std::runtime_error("No Vulkan loader/driver found by GLFW");
        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        self.window = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
        if (!self.window) throw std::runtime_error("glfwCreateWindow failed");
        glfwSetWindowUserPointer(self.window, &self);
        glfwSetFramebufferSizeCallback(self.window, [](GLFWwindow* window, int, int) {
            static_cast<Impl*>(glfwGetWindowUserPointer(window))->resized = true;
        });
        self.create_instance(enable_validation);
        self.create_device();
        self.create_descriptors();
        self.create_swapchain();
        RgbaFrame black;
        black.width = black.height = black.full_width = black.full_height = 1;
        black.pixels = {0, 0, 0, 255};
        self.upload(black);
    } catch (...) {
        self.shutdown();
        throw;
    }
}

void VulkanRenderer::upload(const RgbaFrame& frame) {
    if (!impl_->device) throw std::logic_error("Renderer is not initialized");
    impl_->upload(frame);
}
void VulkanRenderer::upload_full_frame(int width, int height,
                                       const std::uint8_t* rgba,
                                       std::uint64_t sequence, PixelFormat format) {
    if (!impl_->device) throw std::logic_error("Renderer is not initialized");
    if (width <= 0 || height <= 0 || !rgba ||
        std::uint64_t(width) * std::uint64_t(height) * 4 >
            std::numeric_limits<std::size_t>::max())
        throw std::invalid_argument("Invalid tightly packed full RGBA frame");
    impl_->upload_pixels(width, height, width, height, 0, 0, rgba,
                         std::size_t(width) * 4, sequence, format);
}
void VulkanRenderer::upload_roi(int full_width, int full_height, int x, int y,
                               int width, int height, const std::uint8_t* rgba,
                               std::size_t row_stride_bytes, std::uint64_t sequence,
                               PixelFormat format) {
    if (!impl_->device) throw std::logic_error("Renderer is not initialized");
    if (full_width <= 0 || full_height <= 0 || width <= 0 || height <= 0 ||
        x < 0 || y < 0 || !rgba || width > full_width || height > full_height ||
        x > full_width - width || y > full_height - height ||
        std::uint64_t(full_width) * 4 > std::numeric_limits<std::size_t>::max() ||
        row_stride_bytes < std::uint64_t(full_width) * 4 ||
        (full_height > 1 && row_stride_bytes >
            (std::numeric_limits<std::size_t>::max() - std::size_t(full_width) * 4) /
            std::size_t(full_height - 1)))
        throw std::invalid_argument("Invalid full-image stride / ROI dimensions");
    impl_->upload_pixels(width, height, full_width, full_height, x, y,
        rgba + std::size_t(y) * row_stride_bytes + std::size_t(x) * 4,
        row_stride_bytes, sequence, format);
}
bool VulkanRenderer::prepare_frame(bool nonblocking) {
    return impl_->prepare_frame(nonblocking);
}
bool VulkanRenderer::render(const RenderParams& params, bool nonblocking) {
    return impl_->render(params, nonblocking);
}
bool VulkanRenderer::frame_ready() const { return impl_->frame_ready(); }
void VulkanRenderer::wait_for_frame() { impl_->wait_for_frame(); }
void VulkanRenderer::poll_events() { glfwPollEvents(); }
bool VulkanRenderer::should_close() const { return !impl_->window || glfwWindowShouldClose(impl_->window); }
bool VulkanRenderer::key_pressed(int glfw_key) const {
    return impl_->window && glfwGetKey(impl_->window, glfw_key) == GLFW_PRESS;
}
std::pair<int, int> VulkanRenderer::framebuffer_size() const {
    int width = 0, height = 0;
    if (impl_->window) glfwGetFramebufferSize(impl_->window, &width, &height);
    return {width, height};
}
void VulkanRenderer::set_title(const std::string& title) {
    if (impl_->window) glfwSetWindowTitle(impl_->window, title.c_str());
}
void VulkanRenderer::set_position(int x, int y) {
    if (impl_->window) glfwSetWindowPos(impl_->window, x, y);
}
void VulkanRenderer::place_beside(const VulkanRenderer& other) {
    if (!impl_->window || !other.impl_->window || this == &other) return;
    struct WindowBounds {
        int x = 0, y = 0, width = 0, height = 0, left = 0, top = 0;
    };
    const auto bounds = [](GLFWwindow* window) {
        WindowBounds result;
        int right = 0, bottom = 0;
        glfwGetWindowPos(window, &result.x, &result.y);
        glfwGetWindowSize(window, &result.width, &result.height);
        glfwGetWindowFrameSize(window, &result.left, &result.top, &right, &bottom);
        result.x -= result.left; result.y -= result.top;
        result.width += result.left + right;
        result.height += result.top + bottom;
        return result;
    };
    const auto main = bounds(other.impl_->window);
    const auto side = bounds(impl_->window);
    int count = 0;
    auto** monitors = glfwGetMonitors(&count);
    auto* selected = glfwGetPrimaryMonitor();
    std::int64_t largest_intersection = -1;
    for (int i = 0; i < count; ++i) {
        int x = 0, y = 0, width = 0, height = 0;
        glfwGetMonitorWorkarea(monitors[i], &x, &y, &width, &height);
        const auto overlap_width = std::max(0, std::min(main.x + main.width, x + width) - std::max(main.x, x));
        const auto overlap_height = std::max(0, std::min(main.y + main.height, y + height) - std::max(main.y, y));
        const auto intersection = std::int64_t(overlap_width) * overlap_height;
        if (intersection > largest_intersection) {
            largest_intersection = intersection;
            selected = monitors[i];
        }
    }
    if (!selected) return;
    int x = 0, y = 0, width = 0, height = 0;
    glfwGetMonitorWorkarea(selected, &x, &y, &width, &height);
    if (width <= 0 || height <= 0) return;
    if (main.width + side.width <= width && main.height <= height && side.height <= height) {
        const int gap = std::min(16, width - main.width - side.width);
        const int left = x + (width - main.width - side.width - gap) / 2;
        const int top = y + (height - std::max(main.height, side.height)) / 2;
        glfwSetWindowPos(other.impl_->window, left + main.left, top + main.top);
        glfwSetWindowPos(impl_->window, left + main.width + gap + side.left, top + side.top);
    } else {
        const int left = x + std::max(0, width - side.width);
        const int top = std::clamp(main.y, y, y + std::max(0, height - side.height));
        glfwSetWindowPos(impl_->window, left + side.left, top + side.top);
    }
}
void VulkanRenderer::request_screenshot(const std::string& ppm_path) {
    if (!impl_->stats.screenshot_supported) throw std::runtime_error("Vulkan swapchain screenshot unsupported");
    impl_->screenshot_path = ppm_path;
}
const RendererStats& VulkanRenderer::stats() const {
    impl_->stats.validation_errors = impl_->validation_errors.load();
    return impl_->stats;
}
void VulkanRenderer::shutdown() { impl_->shutdown(); }

} // namespace imu_demo
