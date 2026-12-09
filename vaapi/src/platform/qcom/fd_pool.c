// SPDX-License-Identifier: GPL-2.0-or-later
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "fd_pool.h"
#include "sc8180x_bringup.h"
#include "v4l2_decoder.h"

#define IRIS_FD_POOL_MAX 8

/* The original Stage115 kernel requires two independent one-shot opens.
 * The recycling build advertises queue release on persistent opens, and
 * multi-session builds expose max_sessions=N for concurrent contexts.
 */
static struct {
	int fd;
	bool leased;
	int export_mode;
} slots[IRIS_FD_POOL_MAX] = {
	{-1, false, 0}, {-1, false, 0}, {-1, false, 0}, {-1, false, 0},
	{-1, false, 0}, {-1, false, 0}, {-1, false, 0}, {-1, false, 0},
};

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_once_t register_once = PTHREAD_ONCE_INIT;
static int register_error;
static bool forked_child;
static bool pool_recycles;
static bool separate_export_slot;
static bool cpu_output2;
static bool hevc_cpu_output2;
static bool hevc_p010_output2;
static bool all_cpu_output2;
static bool ubwc_output;
static unsigned int max_sessions = 1;
static size_t slot_count;
static char *pool_device;
static unsigned int output_mask, capture_mask;
static const unsigned int output_formats[] = {
	V4L2_PIX_FMT_H264, V4L2_PIX_FMT_HEVC, V4L2_PIX_FMT_VP9, V4L2_PIX_FMT_VP8,
};
static const unsigned int capture_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_P010,
};

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

static void before_fork(void)
{
	pthread_mutex_lock(&mutex);
}

static void after_fork_parent(void)
{
	pthread_mutex_unlock(&mutex);
}

static void after_fork_child(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (slots[i].fd >= 0)
			close(slots[i].fd);
		slots[i].fd = -1;
	}
	forked_child = true;
	pthread_mutex_unlock(&mutex);
}

static void register_fork_handlers(void)
{
	register_error = pthread_atfork(before_fork, after_fork_parent,
				       after_fork_child);
}

static int iris_decoder_identity(int fd, struct stat *node)
{
	struct v4l2_capability cap = {0};
	int ret;

	if (fstat(fd, node) < 0)
		return -errno;
	do {
		ret = ioctl(fd, VIDIOC_QUERYCAP, &cap);
	} while (ret < 0 && errno == EINTR);
	if (ret < 0)
		return -errno;
	unsigned int caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ?
			    cap.device_caps : cap.capabilities;
	unsigned int required = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	if (!S_ISCHR(node->st_mode) || (caps & required) != required ||
	    strncmp((char *)cap.driver, "iris_driver", sizeof("iris_driver")) ||
	    strncmp((char *)cap.card, "Iris Decoder", sizeof("Iris Decoder")))
		return -ENODEV;
	return 0;
}

static unsigned int format_bit(unsigned int format, const unsigned int *list,
				size_t count)
{
	for (size_t i = 0; i < count; i++)
		if (list[i] == format)
			return 1U << i;
	return 0;
}

static bool kernel_supports_recycle(const char *device, bool *cpu_export)
{
	static const char prefix[] = "/dev/video";
	char path[128], preflight[512];
	const char *index;
	FILE *file;
	bool supported;

	if (strncmp(device, prefix, sizeof(prefix) - 1))
		return false;
	index = device + sizeof(prefix) - 1;
	if (!*index || strlen(index) > 10 || index[strspn(index, "0123456789")])
		return false;
	snprintf(path, sizeof(path), "/sys/class/video4linux/video%s/device/preflight", index);
	file = fopen(path, "re");
	if (!file)
		return false;
	supported = fgets(preflight, sizeof(preflight), file) &&
		    strstr(preflight, " reqbufs_recycle=1 ");
	*cpu_export = supported && strstr(preflight, " cpu_output2=1 ") &&
		      !getenv("VPU_TEST_BOOK_S_OUTPUT2_EXPORT") &&
		      !getenv("VPU_TEST_BOOK_S_OUTPUT2");
	hevc_p010_output2 = *cpu_export && strstr(preflight, " hevc_p010_output2=1 ");
	hevc_cpu_output2 = *cpu_export && strstr(preflight, " hevc_cpu_output2=1 ");
	all_cpu_output2 = *cpu_export && strstr(preflight, " all_cpu_output2=1 ");
	ubwc_output = supported && strstr(preflight, " ubwc_output=1 ") &&
		      !getenv("VPU_DISABLE_UBWC") &&
		      !getenv("VPU_TEST_BOOK_S_OUTPUT2_EXPORT") &&
		      !getenv("VPU_TEST_BOOK_S_OUTPUT2");
	max_sessions = 1;
	if (supported) {
		const char *ms = strstr(preflight, " max_sessions=");
		if (ms) {
			unsigned long val = strtoul(ms + sizeof(" max_sessions=") - 1, NULL, 10);
			if (val >= 1)
				max_sessions = val > IRIS_FD_POOL_MAX ? IRIS_FD_POOL_MAX : (unsigned int)val;
		}
	}
	fclose(file);
	return supported;
}

static int prepare_locked(const char *device, bool recycle)
{
	const char *selected = getenv("VPU_DEVICE");
	struct stat first, node;
	int ret = -ENODEV;
	char *path;

	if (forked_child)
		return -ECHILD;
	if (!device || (selected && *selected && strcmp(device, selected)))
		return -EINVAL;
	if (pool_device)
		return strcmp(pool_device, device) || recycle != pool_recycles ? -EXDEV : 0;
	if (recycle && !kernel_supports_recycle(device, &cpu_output2))
		return -EOPNOTSUPP;
	path = strdup(device);
	if (!path)
		return -ENOMEM;

	separate_export_slot = recycle && max_sessions <= 1 &&
			       (cpu_output2 || ubwc_output || vpu_sc_output2_export());
	size_t target = max_sessions > 1 ? max_sessions :
			(recycle && !separate_export_slot ? 1u : 2u);
	size_t opened = 0;
	for (size_t i = 0; i < target; i++) {
		slots[i].fd = open(device, O_RDWR | O_NONBLOCK | O_CLOEXEC);
		slots[i].leased = false;
		slots[i].export_mode = 0;
		if (slots[i].fd < 0) {
			if (i == 1 && max_sessions <= 1 && (cpu_output2 || ubwc_output)) {
				cpu_output2 = false;
				ubwc_output = false;
				separate_export_slot = false;
				break;
			}
			if (i >= 1 && max_sessions > 1)
				break;
			ret = -errno;
			goto fail;
		}
		ret = iris_decoder_identity(slots[i].fd, &node);
		if (ret)
			goto fail;
		if (i == 0)
			first = node;
		else if (node.st_rdev != first.st_rdev) {
			ret = -EXDEV;
			goto fail;
		}
		opened++;
	}
	slot_count = opened;

	for (size_t i = 0; i < ARRAY_SIZE(output_formats); i++)
		if (v4l2_dec_supports_format_fd(slots[0].fd,
				V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, output_formats[i]))
			output_mask |= 1U << i;
	for (size_t i = 0; i < ARRAY_SIZE(capture_formats); i++)
		if (v4l2_dec_supports_format_fd(slots[0].fd,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, capture_formats[i]))
			capture_mask |= 1U << i;
	if (!output_mask || !capture_mask) {
		ret = -ENOTSUP;
		goto fail;
	}
	pool_device = path;
	pool_recycles = recycle;
	fprintf(stderr, "[iris-fd] prepared %zu independent handles for %s (max_sessions=%u)\n",
		slot_count, device, max_sessions);
	return 0;

fail:
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (slots[i].fd >= 0)
			close(slots[i].fd);
		slots[i].fd = -1;
		slots[i].leased = false;
		slots[i].export_mode = 0;
	}
	slot_count = 0;
	output_mask = capture_mask = 0;
	free(path);
	return ret;
}

char *iris_fd_pool_device(void)
{
	char *device = NULL;

	pthread_mutex_lock(&mutex);
	if (pool_device && !forked_child)
		device = strdup(pool_device);
	pthread_mutex_unlock(&mutex);
	return device;
}

int iris_fd_pool_supports(const char *device, unsigned int output,
			  unsigned int capture, bool recycle)
{
	pthread_once(&register_once, register_fork_handlers);
	if (register_error)
		return 0;
	pthread_mutex_lock(&mutex);
	bool supported = prepare_locked(device, recycle) == 0 &&
		(output_mask & format_bit(output, output_formats, ARRAY_SIZE(output_formats))) &&
		(capture_mask & format_bit(capture, capture_formats, ARRAY_SIZE(capture_formats)));
	pthread_mutex_unlock(&mutex);
	return supported;
}

bool iris_fd_pool_cpu_output2(unsigned int output, unsigned int capture,
			      unsigned int width, unsigned int height)
{
	pthread_mutex_lock(&mutex);
	bool available = false;
	bool has_slot = max_sessions > 1 ? slot_count >= 1 : slots[1].fd >= 0;
	if (pool_device && !forked_child && cpu_output2 && has_slot) {
		if (all_cpu_output2 && (width > 1920 || height > 1088)) {
			available = (capture == V4L2_PIX_FMT_NV12 &&
				     (output == V4L2_PIX_FMT_H264 ||
				      output == V4L2_PIX_FMT_HEVC ||
				      output == V4L2_PIX_FMT_VP9 ||
				      output == V4L2_PIX_FMT_VP8)) ||
				    (capture == V4L2_PIX_FMT_P010 &&
				     (output == V4L2_PIX_FMT_HEVC ||
				      output == V4L2_PIX_FMT_VP9));
		} else if (width == 3840 && height == 2160) {
			available = (capture == V4L2_PIX_FMT_NV12 &&
				     (output == V4L2_PIX_FMT_VP9 ||
				      (output == V4L2_PIX_FMT_HEVC && hevc_cpu_output2))) ||
				    (capture == V4L2_PIX_FMT_P010 &&
				     output == V4L2_PIX_FMT_HEVC && hevc_p010_output2);
		}
	}
	pthread_mutex_unlock(&mutex);
	return available;
}

bool iris_fd_pool_ubwc_output(unsigned int output, unsigned int capture,
			      unsigned int width, unsigned int height)
{
	pthread_mutex_lock(&mutex);
	bool has_slot = max_sessions > 1 ? slot_count >= 1 : slots[1].fd >= 0;
	bool available = pool_device && !forked_child && ubwc_output &&
			 has_slot && capture == V4L2_PIX_FMT_NV12 &&
			 width >= 64 && height >= 64 &&
			 (output == V4L2_PIX_FMT_H264 ||
			  output == V4L2_PIX_FMT_HEVC ||
			  output == V4L2_PIX_FMT_VP9 ||
			  output == V4L2_PIX_FMT_VP8);
	pthread_mutex_unlock(&mutex);
	return available;
}

int iris_fd_pool_export_mode(int fd)
{
	int mode = 0;

	pthread_mutex_lock(&mutex);
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (slots[i].fd == fd) {
			mode = slots[i].export_mode;
			break;
		}
	}
	pthread_mutex_unlock(&mutex);
	return mode;
}

void iris_fd_pool_set_export_mode(int fd, int mode)
{
	pthread_mutex_lock(&mutex);
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (slots[i].fd == fd) {
			slots[i].export_mode = mode;
			break;
		}
	}
	pthread_mutex_unlock(&mutex);
}

bool iris_fd_pool_export_enabled(int fd)
{
	return iris_fd_pool_export_mode(fd) == 1;
}

void iris_fd_pool_mark_exported(int fd)
{
	iris_fd_pool_set_export_mode(fd, 1);
}

int iris_fd_pool_take(const char *device, bool exported_output)
{
	int fd = -ENOSPC;

	pthread_once(&register_once, register_fork_handlers);
	if (register_error)
		return -register_error;
	pthread_mutex_lock(&mutex);
	if (forked_child || !pool_device || !device || strcmp(pool_device, device)) {
		fd = -ENODEV;
		goto out;
	}
	if (max_sessions <= 1) {
		for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
			if (slots[i].fd >= 0 && slots[i].leased) {
				fd = -EBUSY;
				goto out;
			}
		}
	}
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (separate_export_slot && i != (exported_output ? 1u : 0u))
			continue;
		if (slots[i].fd < 0 || slots[i].leased)
			continue;
		slots[i].leased = true;
		fd = slots[i].fd;
		fprintf(stderr, "[iris-fd] acquired slot %zu\n", i);
		break;
	}
	if (fd == -ENOSPC && max_sessions > 1) {
		for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
			if (slots[i].fd >= 0 && slots[i].leased) {
				fd = -EBUSY;
				break;
			}
		}
	}
out:
	pthread_mutex_unlock(&mutex);
	return fd;
}

void iris_fd_pool_release(int fd, bool reusable)
{
	pthread_mutex_lock(&mutex);
	for (size_t i = 0; i < ARRAY_SIZE(slots); i++) {
		if (!slots[i].leased || slots[i].fd != fd)
			continue;
		if (pool_recycles && reusable) {
			slots[i].leased = false;
			if (max_sessions > 1)
				slots[i].export_mode = 0;
			fprintf(stderr, "[iris-fd] recycled slot %zu\n", i);
		} else {
			close(fd);
			slots[i].fd = -1;
			slots[i].export_mode = 0;
			fprintf(stderr, "[iris-fd] closed slot %zu\n", i);
		}
		break;
	}
	pthread_mutex_unlock(&mutex);
}
