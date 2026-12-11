// SPDX-License-Identifier: GPL-2.0-or-later

#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <unistd.h>

#include "vk_copy.h"

#ifdef VPU_HAVE_VULKAN

#include <drm_fourcc.h>
#include <vulkan/vulkan.h>

#ifndef DRM_FORMAT_MOD_QCOM_COMPRESSED
#define DRM_FORMAT_MOD_QCOM_COMPRESSED fourcc_mod_code(QCOM, 1)
#endif

#define VPU_VK_MAX_BUFFERS 192
#define VPU_VK_MAX_IMAGES 512
#define VPU_VK_MAX_JOBS 32

struct vpu_vk_buffer {
	VkBuffer buffer;
	VkDeviceMemory memory;
	uint64_t key;
	size_t size;
};

struct vpu_vk_image {
	VkImage image;
	VkDeviceMemory memory;
	uint64_t key;
	uint64_t modifier;
	uint32_t width;
	uint32_t height;
	uint32_t pitch;
	uint32_t uv_off;
	VkImageUsageFlags usage;
};

struct vpu_vk_job {
	VkCommandBuffer command;
	VkFence fence;
	int in_use;
};

struct vpu_vk_copy {
	pthread_mutex_t mutex;
	VkInstance instance;
	VkPhysicalDevice physical;
	VkDevice device;
	VkQueue queue;
	uint32_t queue_family;
	VkCommandPool command_pool;
	PFN_vkGetMemoryFdPropertiesKHR get_memory_fd_properties;
	struct vpu_vk_buffer buffers[VPU_VK_MAX_BUFFERS];
	unsigned int buffer_count;
	struct vpu_vk_image images[VPU_VK_MAX_IMAGES];
	unsigned int image_count;
	struct vpu_vk_job jobs[VPU_VK_MAX_JOBS];
	int ubwc_nv12_supported;
	int shared;
};

static int
has_device_extension(VkPhysicalDevice physical, const char *name)
{
	VkExtensionProperties *props;
	uint32_t count = 0, i;
	int found = 0;

	if (vkEnumerateDeviceExtensionProperties(physical, NULL, &count, NULL) !=
	    VK_SUCCESS || !count)
		return 0;
	props = calloc(count, sizeof(*props));
	if (!props)
		return 0;
	if (vkEnumerateDeviceExtensionProperties(physical, NULL, &count, props) ==
	    VK_SUCCESS) {
		for (i = 0; i < count; i++) {
			if (!strcmp(props[i].extensionName, name)) {
				found = 1;
				break;
			}
		}
	}
	free(props);
	return found;
}

static int
select_physical_device(struct vpu_vk_copy *copy)
{
	VkPhysicalDevice *devices;
	uint32_t count = 0, i;
	int ret = -ENODEV;

	if (vkEnumeratePhysicalDevices(copy->instance, &count, NULL) != VK_SUCCESS ||
	    !count)
		return -ENODEV;
	devices = calloc(count, sizeof(*devices));
	if (!devices)
		return -ENOMEM;
	if (vkEnumeratePhysicalDevices(copy->instance, &count, devices) !=
	    VK_SUCCESS) {
		free(devices);
		return -ENODEV;
	}

	for (i = 0; i < count; i++) {
		VkExternalBufferProperties external = {
			.sType = VK_STRUCTURE_TYPE_EXTERNAL_BUFFER_PROPERTIES,
		};
		VkPhysicalDeviceExternalBufferInfo info = {
			.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_BUFFER_INFO,
			.handleType =
				VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
			.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
				 VK_BUFFER_USAGE_TRANSFER_DST_BIT,
		};
		VkQueueFamilyProperties *families;
		uint32_t family_count = 0, j;

		if (!has_device_extension(devices[i],
				VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME) ||
		    !has_device_extension(devices[i],
				VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME) ||
		    !has_device_extension(devices[i],
				VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME))
			continue;
		vkGetPhysicalDeviceExternalBufferProperties(devices[i], &info,
						    &external);
		if (!(external.externalMemoryProperties.externalMemoryFeatures &
		      VK_EXTERNAL_MEMORY_FEATURE_IMPORTABLE_BIT))
			continue;

		vkGetPhysicalDeviceQueueFamilyProperties(devices[i],
						 &family_count, NULL);
		families = calloc(family_count, sizeof(*families));
		if (!families) {
			ret = -ENOMEM;
			break;
		}
		vkGetPhysicalDeviceQueueFamilyProperties(devices[i],
						 &family_count, families);
		for (j = 0; j < family_count; j++) {
			if (families[j].queueCount &&
			    (families[j].queueFlags &
			     (VK_QUEUE_TRANSFER_BIT | VK_QUEUE_GRAPHICS_BIT))) {
				copy->physical = devices[i];
				copy->queue_family = j;
				ret = 0;
				break;
			}
		}
		free(families);
		if (!ret)
			break;
	}
	free(devices);
	return ret;
}

static int
probe_ubwc_nv12_support(VkPhysicalDevice physical)
{
	VkDrmFormatModifierPropertiesListEXT mod_list = {
		.sType = VK_STRUCTURE_TYPE_DRM_FORMAT_MODIFIER_PROPERTIES_LIST_EXT,
	};
	VkFormatProperties2 fmt_props = {
		.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2,
		.pNext = &mod_list,
	};
	VkDrmFormatModifierPropertiesEXT *mods;
	int has_ubwc_src = 0, has_linear_dst = 0;

	if (!has_device_extension(physical,
			VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME))
		return 0;
	vkGetPhysicalDeviceFormatProperties2(physical,
		VK_FORMAT_G8_B8R8_2PLANE_420_UNORM, &fmt_props);
	if (!mod_list.drmFormatModifierCount)
		return 0;
	mods = calloc(mod_list.drmFormatModifierCount, sizeof(*mods));
	if (!mods)
		return 0;
	mod_list.pDrmFormatModifierProperties = mods;
	vkGetPhysicalDeviceFormatProperties2(physical,
		VK_FORMAT_G8_B8R8_2PLANE_420_UNORM, &fmt_props);
	for (uint32_t i = 0; i < mod_list.drmFormatModifierCount; i++) {
		if (mods[i].drmFormatModifier == DRM_FORMAT_MOD_QCOM_COMPRESSED &&
		    mods[i].drmFormatModifierPlaneCount == 2 &&
		    (mods[i].drmFormatModifierTilingFeatures &
		     VK_FORMAT_FEATURE_TRANSFER_SRC_BIT))
			has_ubwc_src = 1;
		if (mods[i].drmFormatModifier == DRM_FORMAT_MOD_LINEAR &&
		    mods[i].drmFormatModifierPlaneCount == 2 &&
		    (mods[i].drmFormatModifierTilingFeatures &
		     VK_FORMAT_FEATURE_TRANSFER_DST_BIT))
			has_linear_dst = 1;
	}
	free(mods);
	return has_ubwc_src && has_linear_dst;
}

struct vpu_vk_copy *
vpu_vk_copy_create(void)
{
	const char *extensions[4] = {
		VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
		VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME,
		VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME,
		NULL,
	};
	uint32_t ext_count = 3;
	VkApplicationInfo app = {
		.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
		.pApplicationName = "vpu-vaapi-copy",
		.apiVersion = VK_API_VERSION_1_1,
	};
	VkInstanceCreateInfo instance_info = {
		.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
		.pApplicationInfo = &app,
	};
	VkDeviceQueueCreateInfo queue_info = {
		.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
		.queueCount = 1,
	};
	VkDeviceCreateInfo device_info = {
		.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
		.ppEnabledExtensionNames = extensions,
		.queueCreateInfoCount = 1,
		.pQueueCreateInfos = &queue_info,
	};
	VkCommandPoolCreateInfo pool_info = {
		.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
		.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
	};
	VkCommandBufferAllocateInfo command_info = {
		.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
		.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
		.commandBufferCount = VPU_VK_MAX_JOBS,
	};
	VkCommandBuffer commands[VPU_VK_MAX_JOBS];
	VkFenceCreateInfo fence_info = {
		.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
	};
	VkPhysicalDeviceProperties props;
	struct vpu_vk_copy *copy;
	float priority = 1.0f;
	int ret, has_drm_mod;

	copy = calloc(1, sizeof(*copy));
	if (!copy)
		return NULL;
	pthread_mutex_init(&copy->mutex, NULL);
	if (vkCreateInstance(&instance_info, NULL, &copy->instance) != VK_SUCCESS)
		goto fail;
	ret = select_physical_device(copy);
	if (ret)
		goto fail;

	has_drm_mod = probe_ubwc_nv12_support(copy->physical) &&
		      vpu_vk_copy_is_turnip(copy);
	if (has_drm_mod)
		extensions[ext_count++] =
			VK_EXT_IMAGE_DRM_FORMAT_MODIFIER_EXTENSION_NAME;
	device_info.enabledExtensionCount = ext_count;

	queue_info.queueFamilyIndex = copy->queue_family;
	queue_info.pQueuePriorities = &priority;
	if (vkCreateDevice(copy->physical, &device_info, NULL, &copy->device) !=
	    VK_SUCCESS)
		goto fail;
	copy->ubwc_nv12_supported = has_drm_mod;
	copy->get_memory_fd_properties =
		(PFN_vkGetMemoryFdPropertiesKHR)vkGetDeviceProcAddr(
			copy->device, "vkGetMemoryFdPropertiesKHR");
	if (!copy->get_memory_fd_properties)
		goto fail;
	vkGetDeviceQueue(copy->device, copy->queue_family, 0, &copy->queue);

	pool_info.queueFamilyIndex = copy->queue_family;
	if (vkCreateCommandPool(copy->device, &pool_info, NULL,
				&copy->command_pool) != VK_SUCCESS)
		goto fail;
	command_info.commandPool = copy->command_pool;
	if (vkAllocateCommandBuffers(copy->device, &command_info, commands) !=
	    VK_SUCCESS)
		goto fail;
	for (unsigned int i = 0; i < VPU_VK_MAX_JOBS; i++) {
		copy->jobs[i].command = commands[i];
		if (vkCreateFence(copy->device, &fence_info, NULL,
				  &copy->jobs[i].fence) != VK_SUCCESS)
			goto fail;
	}

	vkGetPhysicalDeviceProperties(copy->physical, &props);
	fprintf(stderr, "vpu-vaapi: Vulkan DMA-BUF copy enabled on %s%s\n",
		props.deviceName,
		copy->ubwc_nv12_supported ? " (NV12_UBWC)" : "");
	return copy;

fail:
	fprintf(stderr,
		"vpu-vaapi: Vulkan DMA-BUF copy unavailable; using CPU copy\n");
	vpu_vk_copy_destroy(copy);
	return NULL;
}

static pthread_mutex_t g_shared_vk_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_once_t g_shared_vk_fork_once = PTHREAD_ONCE_INIT;
static struct vpu_vk_copy *g_shared_vk;
static int g_shared_vk_tried;
static int g_shared_vk_forked;

static void
shared_vk_before_fork(void)
{
	pthread_mutex_lock(&g_shared_vk_mutex);
}

static void
shared_vk_after_fork_parent(void)
{
	pthread_mutex_unlock(&g_shared_vk_mutex);
}

static void
shared_vk_after_fork_child(void)
{
	g_shared_vk = NULL;
	g_shared_vk_tried = 1;
	g_shared_vk_forked = 1;
	pthread_mutex_unlock(&g_shared_vk_mutex);
}

static void
shared_vk_register_fork(void)
{
	(void)pthread_atfork(shared_vk_before_fork, shared_vk_after_fork_parent,
			     shared_vk_after_fork_child);
}

void
vpu_vk_copy_shared_prepare(void)
{
	pthread_once(&g_shared_vk_fork_once, shared_vk_register_fork);
	pthread_mutex_lock(&g_shared_vk_mutex);
	if (!g_shared_vk_tried && !g_shared_vk_forked) {
		struct vpu_vk_copy *copy = vpu_vk_copy_create();

		g_shared_vk_tried = 1;
		if (copy && copy->ubwc_nv12_supported) {
			copy->shared = 1;
			g_shared_vk = copy;
		} else {
			vpu_vk_copy_destroy(copy);
		}
	}
	pthread_mutex_unlock(&g_shared_vk_mutex);
}

struct vpu_vk_copy *
vpu_vk_copy_shared_get(void)
{
	struct vpu_vk_copy *copy;

	vpu_vk_copy_shared_prepare();
	pthread_mutex_lock(&g_shared_vk_mutex);
	copy = g_shared_vk_forked ? NULL : g_shared_vk;
	pthread_mutex_unlock(&g_shared_vk_mutex);
	return copy;
}

int
vpu_vk_copy_ubwc_nv12_supported(const struct vpu_vk_copy *copy)
{
	return copy ? copy->ubwc_nv12_supported : 0;
}

int
vpu_vk_copy_is_turnip(const struct vpu_vk_copy *copy)
{
	VkPhysicalDeviceDriverProperties driver = {
		.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES,
	};
	VkPhysicalDeviceProperties2 props = {
		.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2,
		.pNext = &driver,
	};

	if (!copy)
		return 0;
	vkGetPhysicalDeviceProperties2(copy->physical, &props);
	return driver.driverID == VK_DRIVER_ID_MESA_TURNIP;
}

static int
choose_memory_type(struct vpu_vk_copy *copy, uint32_t bits)
{
	VkPhysicalDeviceMemoryProperties props;
	uint32_t i;

	vkGetPhysicalDeviceMemoryProperties(copy->physical, &props);
	for (i = 0; i < props.memoryTypeCount; i++) {
		if ((bits & (1U << i)) &&
		    (props.memoryTypes[i].propertyFlags &
		     VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))
			return (int)i;
	}
	for (i = 0; i < props.memoryTypeCount; i++)
		if (bits & (1U << i))
			return (int)i;
	return -1;
}

static struct vpu_vk_buffer *
import_buffer(struct vpu_vk_copy *copy, uint64_t key, int fd, size_t size)
{
	VkExternalMemoryBufferCreateInfo external = {
		.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO,
		.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
	};
	VkBufferCreateInfo buffer_info = {
		.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
		.pNext = &external,
		.size = size,
		.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
			 VK_BUFFER_USAGE_TRANSFER_DST_BIT,
		.sharingMode = VK_SHARING_MODE_EXCLUSIVE,
	};
	VkMemoryFdPropertiesKHR fd_props = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR,
	};
	VkMemoryRequirements requirements;
	VkMemoryDedicatedAllocateInfo dedicated = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO,
	};
	VkImportMemoryFdInfoKHR import = {
		.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR,
		.pNext = &dedicated,
		.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
	};
	VkMemoryAllocateInfo alloc = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
		.pNext = &import,
	};
	struct vpu_vk_buffer *buffer;
	uint32_t memory_bits;
	int memory_type, import_fd;

	if (!key || !size)
		return NULL;
	for (unsigned int i = 0; i < copy->buffer_count; i++) {
		buffer = &copy->buffers[i];
		if (buffer->key == key && buffer->size == size)
			return buffer;
	}
	if (copy->buffer_count >= VPU_VK_MAX_BUFFERS)
		return NULL;

	buffer = &copy->buffers[copy->buffer_count];
	if (vkCreateBuffer(copy->device, &buffer_info, NULL, &buffer->buffer) !=
	    VK_SUCCESS)
		return NULL;
	vkGetBufferMemoryRequirements(copy->device, buffer->buffer, &requirements);
	if (copy->get_memory_fd_properties(copy->device,
			VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT, fd,
			&fd_props) != VK_SUCCESS)
		goto fail;
	memory_bits = requirements.memoryTypeBits & fd_props.memoryTypeBits;
	memory_type = choose_memory_type(copy, memory_bits);
	if (memory_type < 0 || requirements.size > size)
		goto fail;

	import_fd = dup(fd);
	if (import_fd < 0)
		goto fail;
	dedicated.buffer = buffer->buffer;
	import.fd = import_fd;
	alloc.allocationSize = requirements.size;
	alloc.memoryTypeIndex = (uint32_t)memory_type;
	if (vkAllocateMemory(copy->device, &alloc, NULL, &buffer->memory) !=
	    VK_SUCCESS) {
		/* Vulkan consumes the fd only when import succeeds. */
		close(import_fd);
		goto fail;
	}
	if (vkBindBufferMemory(copy->device, buffer->buffer, buffer->memory, 0) !=
	    VK_SUCCESS)
		goto fail;
	buffer->key = key;
	buffer->size = size;
	copy->buffer_count++;
	return buffer;

fail:
	if (buffer->memory)
		vkFreeMemory(copy->device, buffer->memory, NULL);
	if (buffer->buffer)
		vkDestroyBuffer(copy->device, buffer->buffer, NULL);
	memset(buffer, 0, sizeof(*buffer));
	return NULL;
}

static int
vpu_vk_copy_submit_locked(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			const VkBufferCopy *regions, uint32_t count,
			struct vpu_vk_job **job_out)
{
	VkCommandBufferBeginInfo begin = {
		.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
		.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	};
	VkBufferMemoryBarrier acquire[2];
	VkBufferMemoryBarrier release[2];
	VkSubmitInfo submit = {
		.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
		.commandBufferCount = 1,
	};
	struct vpu_vk_buffer *src, *dst;
	struct vpu_vk_job *job = NULL;
	VkResult result;

	if (!job_out || !count)
		return -EINVAL;
	for (uint32_t i = 0; i < count; i++) {
		const VkBufferCopy *region = &regions[i];

		if (!region->size || region->srcOffset > src_size ||
		    region->dstOffset > dst_size ||
		    region->size > src_size - region->srcOffset ||
		    region->size > dst_size - region->dstOffset)
			return -EINVAL;
	}
	for (unsigned int i = 0; i < VPU_VK_MAX_JOBS; i++) {
		if (!__atomic_load_n(&copy->jobs[i].in_use,
				     __ATOMIC_ACQUIRE)) {
			job = &copy->jobs[i];
			break;
		}
	}
	if (!job)
		return -EAGAIN;
	src = import_buffer(copy, src_key, src_fd, src_size);
	dst = import_buffer(copy, dst_key, dst_fd, dst_size);
	if (!src || !dst)
		return -ENOTSUP;

	if (vkResetFences(copy->device, 1, &job->fence) != VK_SUCCESS)
		return -EIO;
	if (vkResetCommandBuffer(job->command, 0) != VK_SUCCESS)
		return -EIO;
	if (vkBeginCommandBuffer(job->command, &begin) != VK_SUCCESS)
		return -EIO;
	memset(acquire, 0, sizeof(acquire));
	memset(release, 0, sizeof(release));
	for (unsigned int i = 0; i < 2; i++) {
		acquire[i].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
		acquire[i].srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
		acquire[i].dstQueueFamilyIndex = copy->queue_family;
		acquire[i].offset = 0;
		acquire[i].size = VK_WHOLE_SIZE;
		release[i].sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
		release[i].srcQueueFamilyIndex = copy->queue_family;
		release[i].dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
		release[i].offset = 0;
		release[i].size = VK_WHOLE_SIZE;
	}
	acquire[0].buffer = src->buffer;
	acquire[0].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	acquire[1].buffer = dst->buffer;
	acquire[1].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	release[0].buffer = src->buffer;
	release[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	release[1].buffer = dst->buffer;
	release[1].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
		0, 0, NULL, 2, acquire, 0, NULL);
	vkCmdCopyBuffer(job->command, src->buffer, dst->buffer, count, regions);
	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
		0, 0, NULL, 2, release, 0, NULL);
	if (vkEndCommandBuffer(job->command) != VK_SUCCESS)
		return -EIO;
	submit.pCommandBuffers = &job->command;
	result = vkQueueSubmit(copy->queue, 1, &submit, job->fence);
	if (result != VK_SUCCESS)
		return -EIO;
	__atomic_store_n(&job->in_use, 1, __ATOMIC_RELEASE);
	*job_out = job;
	return 0;
}

int
vpu_vk_copy_submit(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size, struct vpu_vk_job **job_out)
{
	const VkBufferCopy region = { .size = size };
	int ret;

	if (!copy)
		return -EINVAL;
	pthread_mutex_lock(&copy->mutex);
	ret = vpu_vk_copy_submit_locked(copy, src_key, src_fd, src_size,
					 dst_key, dst_fd, dst_size,
					 &region, 1, job_out);
	pthread_mutex_unlock(&copy->mutex);
	return ret;
}

int
vpu_vk_copy_job_wait(struct vpu_vk_copy *copy, struct vpu_vk_job *job,
			  uint64_t timeout_ns)
{
	VkResult result;

	if (!copy || !job || !__atomic_load_n(&job->in_use,
					      __ATOMIC_ACQUIRE))
		return -EINVAL;
	if (!timeout_ns)
		result = vkGetFenceStatus(copy->device, job->fence);
	else
		result = vkWaitForFences(copy->device, 1, &job->fence, VK_TRUE,
					 timeout_ns);
	if (result == VK_SUCCESS)
		return 1;
	if (result == VK_NOT_READY || result == VK_TIMEOUT)
		return 0;
	return -EIO;
}

void
vpu_vk_copy_job_release(struct vpu_vk_job *job)
{
	if (job)
		__atomic_store_n(&job->in_use, 0, __ATOMIC_RELEASE);
}

static void
vpu_vk_copy_forget_locked(struct vpu_vk_copy *copy, uint64_t key)
{
	unsigned int i;

	if (!copy || !key)
		return;
	for (i = 0; i < copy->buffer_count; i++) {
		if (copy->buffers[i].key != key)
			continue;
		vkDestroyBuffer(copy->device, copy->buffers[i].buffer, NULL);
		vkFreeMemory(copy->device, copy->buffers[i].memory, NULL);
		copy->buffers[i] = copy->buffers[copy->buffer_count - 1];
		memset(&copy->buffers[copy->buffer_count - 1], 0,
		       sizeof(copy->buffers[0]));
		copy->buffer_count--;
		break;
	}
	for (i = 0; i < copy->image_count; i++) {
		if (copy->images[i].key != key)
			continue;
		vkDestroyImage(copy->device, copy->images[i].image, NULL);
		vkFreeMemory(copy->device, copy->images[i].memory, NULL);
		copy->images[i] = copy->images[copy->image_count - 1];
		memset(&copy->images[copy->image_count - 1], 0,
		       sizeof(copy->images[0]));
		copy->image_count--;
		break;
	}
}

void
vpu_vk_copy_forget(struct vpu_vk_copy *copy, uint64_t key)
{
	if (!copy || !key)
		return;
	pthread_mutex_lock(&copy->mutex);
	vpu_vk_copy_forget_locked(copy, key);
	pthread_mutex_unlock(&copy->mutex);
}

int
vpu_vk_copy_dmabuf(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size)
{
	struct vpu_vk_job *job;
	int ret;

	ret = vpu_vk_copy_submit(copy, src_key, src_fd, src_size,
				  dst_key, dst_fd, dst_size, size, &job);
	if (ret)
		return ret;
	ret = vpu_vk_copy_job_wait(copy, job, UINT64_MAX);
	vpu_vk_copy_job_release(job);
	return ret == 1 ? 0 : ret;
}

int
vpu_vk_copy_nv12_2160p(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size)
{
	static const VkBufferCopy regions[] = {
		{ .size = 3840u * 2160u },
		{ .srcOffset = 3840u * 2176u, .dstOffset = 3840u * 2176u,
		  .size = 3840u * 1080u },
	};
	struct vpu_vk_job *job;
	int ret;

	if (!copy)
		return -EINVAL;
	pthread_mutex_lock(&copy->mutex);
	ret = vpu_vk_copy_submit_locked(copy, src_key, src_fd, src_size,
					dst_key, dst_fd, dst_size, regions, 2, &job);
	pthread_mutex_unlock(&copy->mutex);
	if (ret)
		return ret;

	/* Keep the firmware slot leased through completion. On device error,
	 * drain before teardown frees the imports. */
	do {
		ret = vpu_vk_copy_job_wait(copy, job, UINT64_MAX);
	} while (!ret);
	if (ret < 0) {
		pthread_mutex_lock(&copy->mutex);
		(void)vkDeviceWaitIdle(copy->device);
		pthread_mutex_unlock(&copy->mutex);
	}
	vpu_vk_copy_job_release(job);
	return ret == 1 ? 0 : ret;
}

static uint32_t
vk_align_up(uint32_t v, uint32_t a)
{
	return ((v + a - 1u) / a) * a;
}

static uint32_t
ubwc_nv12_y_total(uint32_t w, uint32_t h)
{
	uint32_t y_stride = vk_align_up(w, 128);
	uint32_t y_sclines = vk_align_up(h, 32);
	uint32_t y_meta_stride = vk_align_up((w + 31u) / 32u, 64);
	uint32_t y_meta_sclines = vk_align_up((h + 7u) / 8u, 16);

	return vk_align_up(y_meta_stride * y_meta_sclines, 4096) +
	       vk_align_up(y_stride * y_sclines, 4096);
}

static struct vpu_vk_image *
import_nv12_image(struct vpu_vk_copy *copy, uint64_t key, int fd,
		  uint32_t width, uint32_t height, uint32_t pitch,
		  uint32_t uv_off, uint64_t modifier, VkImageUsageFlags usage)
{
	VkSubresourceLayout layouts[2] = {
		{ .offset = 0, .rowPitch = pitch },
		{ .offset = uv_off, .rowPitch = pitch },
	};
	VkImageDrmFormatModifierExplicitCreateInfoEXT mod_info = {
		.sType = VK_STRUCTURE_TYPE_IMAGE_DRM_FORMAT_MODIFIER_EXPLICIT_CREATE_INFO_EXT,
		.drmFormatModifier = modifier,
		.drmFormatModifierPlaneCount = 2,
		.pPlaneLayouts = layouts,
	};
	VkExternalMemoryImageCreateInfo ext_info = {
		.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO,
		.pNext = &mod_info,
		.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
	};
	VkImageCreateInfo image_info = {
		.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
		.pNext = &ext_info,
		.imageType = VK_IMAGE_TYPE_2D,
		.format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM,
		.extent = { (width + 1u) & ~1u, (height + 1u) & ~1u, 1 },
		.mipLevels = 1,
		.arrayLayers = 1,
		.samples = VK_SAMPLE_COUNT_1_BIT,
		.tiling = VK_IMAGE_TILING_DRM_FORMAT_MODIFIER_EXT,
		.usage = usage,
		.sharingMode = VK_SHARING_MODE_EXCLUSIVE,
		.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
	};
	VkMemoryFdPropertiesKHR fd_props = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR,
	};
	VkMemoryRequirements requirements;
	VkMemoryDedicatedAllocateInfo dedicated = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO,
	};
	VkImportMemoryFdInfoKHR import = {
		.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR,
		.pNext = &dedicated,
		.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
	};
	VkMemoryAllocateInfo alloc = {
		.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
		.pNext = &import,
	};
	struct vpu_vk_image *img = NULL;
	uint32_t memory_bits;
	int memory_type, import_fd;
	int reusing = 0;

	if (!key || !width || !height || !pitch || !uv_off)
		return NULL;
	for (unsigned int i = 0; i < copy->image_count; i++) {
		if (copy->images[i].key != key)
			continue;
		img = &copy->images[i];
		if (img->width == image_info.extent.width &&
		    img->height == image_info.extent.height &&
		    img->pitch == pitch && img->uv_off == uv_off &&
		    img->modifier == modifier && img->usage == usage)
			return img;
		vkDestroyImage(copy->device, img->image, NULL);
		vkFreeMemory(copy->device, img->memory, NULL);
		memset(img, 0, sizeof(*img));
		reusing = 1;
		break;
	}
	if (!img) {
		if (copy->image_count >= VPU_VK_MAX_IMAGES)
			return NULL;
		img = &copy->images[copy->image_count];
	}

	if (vkCreateImage(copy->device, &image_info, NULL, &img->image) !=
	    VK_SUCCESS)
		goto fail;
	vkGetImageMemoryRequirements(copy->device, img->image, &requirements);
	if (copy->get_memory_fd_properties(copy->device,
			VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT, fd,
			&fd_props) != VK_SUCCESS)
		goto fail;
	memory_bits = requirements.memoryTypeBits & fd_props.memoryTypeBits;
	memory_type = choose_memory_type(copy, memory_bits);
	if (memory_type < 0)
		goto fail;

	import_fd = dup(fd);
	if (import_fd < 0)
		goto fail;
	dedicated.image = img->image;
	import.fd = import_fd;
	alloc.allocationSize = requirements.size;
	alloc.memoryTypeIndex = (uint32_t)memory_type;
	if (vkAllocateMemory(copy->device, &alloc, NULL, &img->memory) !=
	    VK_SUCCESS) {
		close(import_fd);
		goto fail;
	}
	if (vkBindImageMemory(copy->device, img->image, img->memory, 0) !=
	    VK_SUCCESS)
		goto fail;
	img->key = key;
	img->modifier = modifier;
	img->width = image_info.extent.width;
	img->height = image_info.extent.height;
	img->pitch = pitch;
	img->uv_off = uv_off;
	img->usage = usage;
	if (!reusing)
		copy->image_count++;
	return img;

fail:
	if (img->memory)
		vkFreeMemory(copy->device, img->memory, NULL);
	if (img->image)
		vkDestroyImage(copy->device, img->image, NULL);
	memset(img, 0, sizeof(*img));
	if (reusing) {
		*img = copy->images[copy->image_count - 1];
		memset(&copy->images[copy->image_count - 1], 0, sizeof(*img));
		copy->image_count--;
	}
	return NULL;
}

static int
vpu_vk_copy_ubwc_nv12_submit_locked(struct vpu_vk_copy *copy,
				    uint64_t src_key, int src_fd,
				    unsigned int src_w, unsigned int src_h,
				    uint64_t dst_key, int dst_fd,
				    unsigned int dst_w, unsigned int dst_h,
				    unsigned int dst_pitch, unsigned int dst_uv_off,
				    unsigned int copy_w, unsigned int copy_h,
				    struct vpu_vk_job **job_out)
{
	VkCommandBufferBeginInfo begin = {
		.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
		.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	};
	VkImageMemoryBarrier pre[2];
	VkImageMemoryBarrier post[2];
	VkImageCopy regions[2];
	VkSubmitInfo submit = {
		.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
		.commandBufferCount = 1,
	};
	struct vpu_vk_image *src, *dst;
	struct vpu_vk_job *job = NULL;
	uint32_t src_pitch = vk_align_up(src_w, 128);
	uint32_t src_uv_off = ubwc_nv12_y_total(src_w, src_h);
	VkResult result;

	if (!copy->ubwc_nv12_supported)
		return -ENOTSUP;
	if (!job_out || copy_w < 2 || copy_h < 2 ||
	    copy_w > src_w || copy_h > src_h ||
	    copy_w > dst_w || copy_h > dst_h)
		return -EINVAL;
	for (unsigned int i = 0; i < VPU_VK_MAX_JOBS; i++) {
		if (!__atomic_load_n(&copy->jobs[i].in_use, __ATOMIC_ACQUIRE)) {
			job = &copy->jobs[i];
			break;
		}
	}
	if (!job)
		return -EAGAIN;

	src = import_nv12_image(copy, src_key, src_fd, src_w, src_h,
				src_pitch, src_uv_off,
				DRM_FORMAT_MOD_QCOM_COMPRESSED,
				VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
	dst = import_nv12_image(copy, dst_key, dst_fd, dst_w, dst_h,
				dst_pitch, dst_uv_off,
				DRM_FORMAT_MOD_LINEAR,
				VK_IMAGE_USAGE_TRANSFER_DST_BIT);
	if (!src || !dst)
		return -ENOTSUP;

	if (vkResetFences(copy->device, 1, &job->fence) != VK_SUCCESS)
		return -EIO;
	if (vkResetCommandBuffer(job->command, 0) != VK_SUCCESS)
		return -EIO;
	if (vkBeginCommandBuffer(job->command, &begin) != VK_SUCCESS)
		return -EIO;

	memset(pre, 0, sizeof(pre));
	memset(post, 0, sizeof(post));
	pre[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	pre[0].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	pre[0].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
	pre[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	pre[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	pre[0].dstQueueFamilyIndex = copy->queue_family;
	pre[0].image = src->image;
	pre[0].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	pre[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	pre[1].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	pre[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	pre[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	pre[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	pre[1].dstQueueFamilyIndex = copy->queue_family;
	pre[1].image = dst->image;
	pre[1].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
		0, 0, NULL, 0, NULL, 2, pre);

	memset(regions, 0, sizeof(regions));
	regions[0].srcSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_0_BIT, 0, 0, 1
	};
	regions[0].dstSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_0_BIT, 0, 0, 1
	};
	regions[0].extent = (VkExtent3D){ copy_w, copy_h, 1 };

	regions[1].srcSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_1_BIT, 0, 0, 1
	};
	regions[1].dstSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_1_BIT, 0, 0, 1
	};
	regions[1].extent = (VkExtent3D){ (copy_w + 1u) / 2u, (copy_h + 1u) / 2u, 1 };

	vkCmdCopyImage(job->command,
		src->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
		dst->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
		2, regions);

	post[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	post[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	post[0].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	post[0].newLayout = VK_IMAGE_LAYOUT_GENERAL;
	post[0].srcQueueFamilyIndex = copy->queue_family;
	post[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	post[0].image = src->image;
	post[0].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	post[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	post[1].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	post[1].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	post[1].newLayout = VK_IMAGE_LAYOUT_GENERAL;
	post[1].srcQueueFamilyIndex = copy->queue_family;
	post[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	post[1].image = dst->image;
	post[1].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
		0, 0, NULL, 0, NULL, 2, post);

	if (vkEndCommandBuffer(job->command) != VK_SUCCESS)
		return -EIO;
	submit.pCommandBuffers = &job->command;
	result = vkQueueSubmit(copy->queue, 1, &submit, job->fence);
	if (result != VK_SUCCESS)
		return -EIO;
	__atomic_store_n(&job->in_use, 1, __ATOMIC_RELEASE);
	*job_out = job;
	return 0;
}

int
vpu_vk_copy_ubwc_nv12(struct vpu_vk_copy *copy,
		      uint64_t src_key, int src_fd,
		      unsigned int src_w, unsigned int src_h,
		      uint64_t dst_key, int dst_fd,
		      unsigned int dst_w, unsigned int dst_h,
		      unsigned int dst_pitch, unsigned int dst_uv_off,
		      unsigned int copy_w, unsigned int copy_h)
{
	struct vpu_vk_job *job;
	int ret;

	if (!copy)
		return -EINVAL;
	pthread_mutex_lock(&copy->mutex);
	ret = vpu_vk_copy_ubwc_nv12_submit_locked(copy, src_key, src_fd,
						  src_w, src_h,
						  dst_key, dst_fd,
						  dst_w, dst_h,
						  dst_pitch, dst_uv_off,
						  copy_w, copy_h, &job);
	pthread_mutex_unlock(&copy->mutex);
	if (ret)
		return ret;
	do {
		ret = vpu_vk_copy_job_wait(copy, job, UINT64_MAX);
	} while (!ret);
	if (ret < 0) {
		pthread_mutex_lock(&copy->mutex);
		(void)vkDeviceWaitIdle(copy->device);
		pthread_mutex_unlock(&copy->mutex);
	}
	vpu_vk_copy_job_release(job);
	return ret == 1 ? 0 : ret;
}

static int
vpu_vk_copy_nv12_to_ubwc_submit_locked(struct vpu_vk_copy *copy,
				       uint64_t src_key, int src_fd,
				       unsigned int src_w, unsigned int src_h,
				       unsigned int src_pitch, unsigned int src_uv_off,
				       uint64_t dst_key, int dst_fd,
				       unsigned int dst_w, unsigned int dst_h,
				       unsigned int copy_w, unsigned int copy_h,
				       struct vpu_vk_job **job_out)
{
	VkCommandBufferBeginInfo begin = {
		.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
		.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
	};
	VkSubmitInfo submit = {
		.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
		.commandBufferCount = 1,
	};
	VkImageMemoryBarrier pre[2], post[2];
	VkImageCopy regions[2];
	struct vpu_vk_image *src, *dst;
	struct vpu_vk_job *job = NULL;
	VkResult result;

	if (!copy || !copy->ubwc_nv12_supported || !job_out)
		return -ENOTSUP;
	for (unsigned int i = 0; i < VPU_VK_MAX_JOBS; i++) {
		if (!__atomic_load_n(&copy->jobs[i].in_use, __ATOMIC_ACQUIRE)) {
			job = &copy->jobs[i];
			break;
		}
	}
	if (!job)
		return -EAGAIN;

	src = import_nv12_image(copy, src_key, src_fd, src_w, src_h,
				src_pitch, src_uv_off,
				DRM_FORMAT_MOD_LINEAR,
				VK_IMAGE_USAGE_TRANSFER_SRC_BIT);
	dst = import_nv12_image(copy, dst_key, dst_fd, dst_w, dst_h,
				vk_align_up(dst_w, 128),
				ubwc_nv12_y_total(dst_w, dst_h),
				DRM_FORMAT_MOD_QCOM_COMPRESSED,
				VK_IMAGE_USAGE_TRANSFER_DST_BIT);
	if (!src || !dst)
		return -ENOTSUP;

	if (vkResetFences(copy->device, 1, &job->fence) != VK_SUCCESS)
		return -EIO;
	if (vkResetCommandBuffer(job->command, 0) != VK_SUCCESS)
		return -EIO;
	if (vkBeginCommandBuffer(job->command, &begin) != VK_SUCCESS)
		return -EIO;

	memset(pre, 0, sizeof(pre));
	memset(post, 0, sizeof(post));
	pre[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	pre[0].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	pre[0].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
	pre[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	pre[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	pre[0].dstQueueFamilyIndex = copy->queue_family;
	pre[0].image = src->image;
	pre[0].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	pre[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	pre[1].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	pre[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	pre[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	pre[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	pre[1].dstQueueFamilyIndex = copy->queue_family;
	pre[1].image = dst->image;
	pre[1].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
		0, 0, NULL, 0, NULL, 2, pre);

	memset(regions, 0, sizeof(regions));
	regions[0].srcSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_0_BIT, 0, 0, 1
	};
	regions[0].dstSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_0_BIT, 0, 0, 1
	};
	regions[0].extent = (VkExtent3D){ copy_w, copy_h, 1 };

	regions[1].srcSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_1_BIT, 0, 0, 1
	};
	regions[1].dstSubresource = (VkImageSubresourceLayers){
		VK_IMAGE_ASPECT_PLANE_1_BIT, 0, 0, 1
	};
	regions[1].extent = (VkExtent3D){ (copy_w + 1u) / 2u, (copy_h + 1u) / 2u, 1 };

	vkCmdCopyImage(job->command,
		src->image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
		dst->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
		2, regions);

	post[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	post[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
	post[0].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	post[0].newLayout = VK_IMAGE_LAYOUT_GENERAL;
	post[0].srcQueueFamilyIndex = copy->queue_family;
	post[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	post[0].image = src->image;
	post[0].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	post[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	post[1].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	post[1].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	post[1].newLayout = VK_IMAGE_LAYOUT_GENERAL;
	post[1].srcQueueFamilyIndex = copy->queue_family;
	post[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_FOREIGN_EXT;
	post[1].image = dst->image;
	post[1].subresourceRange = (VkImageSubresourceRange){
		VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
	};

	vkCmdPipelineBarrier(job->command,
		VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
		0, 0, NULL, 0, NULL, 2, post);

	if (vkEndCommandBuffer(job->command) != VK_SUCCESS)
		return -EIO;
	submit.pCommandBuffers = &job->command;
	result = vkQueueSubmit(copy->queue, 1, &submit, job->fence);
	if (result != VK_SUCCESS)
		return -EIO;
	__atomic_store_n(&job->in_use, 1, __ATOMIC_RELEASE);
	*job_out = job;
	return 0;
}

int
vpu_vk_copy_nv12_to_ubwc(struct vpu_vk_copy *copy,
			 uint64_t src_key, int src_fd,
			 unsigned int src_w, unsigned int src_h,
			 unsigned int src_pitch, unsigned int src_uv_off,
			 uint64_t dst_key, int dst_fd,
			 unsigned int dst_w, unsigned int dst_h,
			 unsigned int copy_w, unsigned int copy_h)
{
	struct vpu_vk_job *job;
	int ret;

	if (!copy)
		return -EINVAL;
	pthread_mutex_lock(&copy->mutex);
	ret = vpu_vk_copy_nv12_to_ubwc_submit_locked(copy, src_key, src_fd,
						     src_w, src_h,
						     src_pitch, src_uv_off,
						     dst_key, dst_fd,
						     dst_w, dst_h,
						     copy_w, copy_h, &job);
	pthread_mutex_unlock(&copy->mutex);
	if (ret)
		return ret;
	do {
		ret = vpu_vk_copy_job_wait(copy, job, UINT64_MAX);
	} while (!ret);
	if (ret < 0) {
		pthread_mutex_lock(&copy->mutex);
		(void)vkDeviceWaitIdle(copy->device);
		pthread_mutex_unlock(&copy->mutex);
	}
	vpu_vk_copy_job_release(job);
	return ret == 1 ? 0 : ret;
}

void
vpu_vk_copy_destroy(struct vpu_vk_copy *copy)
{
	unsigned int i;

	if (!copy || copy->shared)
		return;
	if (copy->device)
		vkDeviceWaitIdle(copy->device);
	for (i = 0; i < VPU_VK_MAX_JOBS; i++)
		if (copy->jobs[i].fence)
			vkDestroyFence(copy->device, copy->jobs[i].fence, NULL);
	for (i = 0; i < copy->buffer_count; i++) {
		if (copy->buffers[i].buffer)
			vkDestroyBuffer(copy->device, copy->buffers[i].buffer, NULL);
		if (copy->buffers[i].memory)
			vkFreeMemory(copy->device, copy->buffers[i].memory, NULL);
	}
	for (i = 0; i < copy->image_count; i++) {
		if (copy->images[i].image)
			vkDestroyImage(copy->device, copy->images[i].image, NULL);
		if (copy->images[i].memory)
			vkFreeMemory(copy->device, copy->images[i].memory, NULL);
	}
	if (copy->command_pool)
		vkDestroyCommandPool(copy->device, copy->command_pool, NULL);
	if (copy->device)
		vkDestroyDevice(copy->device, NULL);
	if (copy->instance)
		vkDestroyInstance(copy->instance, NULL);
	pthread_mutex_destroy(&copy->mutex);
	free(copy);
}

#else

int
vpu_vk_copy_is_turnip(const struct vpu_vk_copy *copy)
{
	return 0;
}

void
vpu_vk_copy_shared_prepare(void)
{
}

struct vpu_vk_copy *
vpu_vk_copy_shared_get(void)
{
	return NULL;
}

int
vpu_vk_copy_ubwc_nv12_supported(const struct vpu_vk_copy *copy)
{
	(void)copy;
	return 0;
}

int
vpu_vk_copy_ubwc_nv12(struct vpu_vk_copy *copy,
		      uint64_t src_key, int src_fd,
		      unsigned int src_w, unsigned int src_h,
		      uint64_t dst_key, int dst_fd,
		      unsigned int dst_w, unsigned int dst_h,
		      unsigned int dst_pitch, unsigned int dst_uv_off,
		      unsigned int copy_w, unsigned int copy_h)
{
	(void)copy; (void)src_key; (void)src_fd; (void)src_w; (void)src_h;
	(void)dst_key; (void)dst_fd; (void)dst_w; (void)dst_h;
	(void)dst_pitch; (void)dst_uv_off; (void)copy_w; (void)copy_h;
	return -ENOTSUP;
}

int
vpu_vk_copy_nv12_to_ubwc(struct vpu_vk_copy *copy,
			 uint64_t src_key, int src_fd,
			 unsigned int src_w, unsigned int src_h,
			 unsigned int src_pitch, unsigned int src_uv_off,
			 uint64_t dst_key, int dst_fd,
			 unsigned int dst_w, unsigned int dst_h,
			 unsigned int copy_w, unsigned int copy_h)
{
	(void)copy; (void)src_key; (void)src_fd; (void)src_w; (void)src_h;
	(void)src_pitch; (void)src_uv_off; (void)dst_key; (void)dst_fd;
	(void)dst_w; (void)dst_h; (void)copy_w; (void)copy_h;
	return -ENOTSUP;
}

int
vpu_vk_copy_nv12_2160p(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size)
{
	return -ENOTSUP;
}

struct vpu_vk_copy *
vpu_vk_copy_create(void)
{
	fprintf(stderr,
		"vpu-vaapi: built without Vulkan support; using CPU copy\n");
	return NULL;
}

void
vpu_vk_copy_destroy(struct vpu_vk_copy *copy)
{
	(void)copy;
}

int
vpu_vk_copy_submit(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size, struct vpu_vk_job **job)
{
	(void)copy;
	(void)src_key;
	(void)src_fd;
	(void)src_size;
	(void)dst_key;
	(void)dst_fd;
	(void)dst_size;
	(void)size;
	(void)job;
	return -ENOTSUP;
}

int
vpu_vk_copy_job_wait(struct vpu_vk_copy *copy, struct vpu_vk_job *job,
			  uint64_t timeout_ns)
{
	(void)copy;
	(void)job;
	(void)timeout_ns;
	return -ENOTSUP;
}

void
vpu_vk_copy_job_release(struct vpu_vk_job *job)
{
	(void)job;
}

void
vpu_vk_copy_forget(struct vpu_vk_copy *copy, uint64_t key)
{
	(void)copy;
	(void)key;
}

int
vpu_vk_copy_dmabuf(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size)
{
	(void)copy;
	(void)src_key;
	(void)src_fd;
	(void)src_size;
	(void)dst_key;
	(void)dst_fd;
	(void)dst_size;
	(void)size;
	return -ENOTSUP;
}

#endif
