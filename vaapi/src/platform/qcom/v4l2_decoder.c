// SPDX-License-Identifier: GPL-2.0-or-later
/* Low-level stateful V4L2 M2M decoder transport.
 *
 * Feeds whole H.264/HEVC/VP9 access units to the OUTPUT (bitstream) queue and
 * returns decoded NV12 frames from the CAPTURE queue.  The CAPTURE queue is
 * set up only after the decoder reports the stream resolution through
 * V4L2_EVENT_SOURCE_CHANGE, mirroring the FFmpeg v4l2-m2m flow.
 */

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <stdint.h>

#include "v4l2_decoder.h"
#include "fd_pool.h"
#include "surface_fence.h"
#include "sc8180x_bringup.h"
#include <drm.h>
#include <msm_drm.h>

static int register_imported_output2(struct v4l2_dec *d)
{
	struct iris_sc_import_output2 pool;
	int drm = open("/dev/dri/renderD128", O_RDWR | O_CLOEXEC);
	int i = 0, ret = 0;

	if (drm < 0)
		return -errno;
	while (i < SC_IMPORT_COUNT) {
		struct drm_msm_gem_new alloc = { .size = SC_IMPORT_BYTES, .flags = 0x080000 };
		struct drm_prime_handle prime = { .flags = DRM_CLOEXEC | DRM_RDWR, .fd = -1 };
		struct drm_gem_close release = {0};

		if (ioctl(drm, DRM_IOCTL_MSM_GEM_NEW, &alloc) < 0) {
			if (errno != EINVAL && errno != EOPNOTSUPP) {
				ret = -errno;
				goto out;
			}
			alloc.flags = MSM_BO_WC;
			if (ioctl(drm, DRM_IOCTL_MSM_GEM_NEW, &alloc) < 0) {
				ret = -errno;
				goto out;
			}
		}
		prime.handle = release.handle = alloc.handle;
		if (ioctl(drm, DRM_IOCTL_PRIME_HANDLE_TO_FD, &prime) < 0)
			ret = -errno;
		if (ioctl(drm, DRM_IOCTL_GEM_CLOSE, &release) < 0 && !ret)
			ret = -errno;
		if (ret) {
			if (prime.fd >= 0)
				close(prime.fd);
			goto out;
		}
		pool.fds[i++] = prime.fd;
	}
	if (!d->output2_gpu) {
		for (int j = 0; j < SC_IMPORT_COUNT; j++) {
			void *map = mmap(NULL, SC_IMPORT_BYTES, PROT_READ,
					 MAP_SHARED, pool.fds[j], 0);

			if (map == MAP_FAILED) {
				ret = -errno;
				goto out;
			}
			d->output2_maps[j] = map;
		}
	}
	if (ioctl(d->fd, VIDIOC_IRIS_SC_IMPORT_OUTPUT2, &pool) < 0) {
		ret = -errno;
	} else {
		struct iris_sc_output2_handoff req = { .op = IRIS_SC_OUTPUT2_ENABLE };

		if (ioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_HANDOFF, &req) < 0)
			ret = -errno;
	}
out:
	if (!ret && d->output2_gpu)
		for (int j = 0; j < SC_IMPORT_COUNT; j++)
			d->output2_fds[j] = pool.fds[j];
	else
		while (i)
			close(pool.fds[--i]);
	close(drm);
	d->output2_handoff = !ret;
	return ret;
}

static int enable_exported_output2(struct v4l2_dec *d)
{
	struct iris_sc_output2_handoff req = { .op = IRIS_SC_OUTPUT2_ENABLE_EXPORT };

	for (unsigned int i = 0; i < SC_EXPORT_MAX_SLOTS; i++)
		d->output2_fds[i] = -1;
	if (iris_fd_pool_export_mode(d->fd) != 1) {
		if (ioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_HANDOFF, &req) < 0)
			return -errno;
		iris_fd_pool_set_export_mode(d->fd, 1);
	}
	d->output2_export = true;
	d->output2_handoff = true;
	return 0;
}

static int enable_ubwc_output(struct v4l2_dec *d)
{
	struct iris_sc_output2_handoff req = { .op = IRIS_SC_OUTPUT2_ENABLE_UBWC };

	for (unsigned int i = 0; i < SC_EXPORT_MAX_SLOTS; i++)
		d->output2_fds[i] = -1;
	if (iris_fd_pool_export_mode(d->fd) != 2) {
		if (ioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_HANDOFF, &req) < 0)
			return -errno;
		iris_fd_pool_set_export_mode(d->fd, 2);
	}
	d->output2_export = true;
	d->output2_handoff = true;
	d->output2_gpu = true;
	d->ubwc_output = true;
	return 0;
}

#define OUT_BUFFERS	16
#define CAP_BUFFERS	20

static unsigned int
out_sizeimage(unsigned int width, unsigned int height)
{
	uint64_t pixels = (uint64_t)width * height;
	uint64_t size = pixels * 2; /* generous compressed-frame working size */

	if (size < 1U * 1024 * 1024)
		size = 1U * 1024 * 1024;
	if (size > UINT32_MAX)
		size = UINT32_MAX;
	return (unsigned int)size;
}

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;

	do {
		r = ioctl(fd, req, arg);
	} while (r == -1 && errno == EINTR);

	return r;
}

/* Locate the Iris decoder node.  The camera pipeline can register
 * /dev/video0..N before the codec, so the decoder has to be identified by its
 * sysfs name and driver instead of a fixed minor.  Returns a malloc'd path
 * (caller frees) or NULL when no decoder is present. */
char *v4l2_dec_find_iris_device(void)
{
	glob_t devices = {0};
	char *device = NULL;
	size_t i;

	if (glob("/dev/video[0-9]*", 0, NULL, &devices))
		return NULL;

	for (i = 0; i < devices.gl_pathc; i++) {
		char sysfs_path[256], name[128];
		struct v4l2_capability cap;
		unsigned int caps;
		FILE *sysfs;
		int fd, ret;

		snprintf(sysfs_path, sizeof(sysfs_path),
			 "/sys/class/video4linux/%s/name",
			 strrchr(devices.gl_pathv[i], '/') + 1);
		sysfs = fopen(sysfs_path, "r");
		if (!sysfs)
			continue;
		ret = fgets(name, sizeof(name), sysfs) != NULL;
		fclose(sysfs);
		if (!ret)
			continue;
		name[strcspn(name, "\n")] = '\0';
		if (strcmp(name, "qcom-iris-decoder") &&
		    strcmp(name, "Iris Decoder"))
			continue;

		fd = open(devices.gl_pathv[i], O_RDWR | O_NONBLOCK);
		if (fd < 0)
			continue;
		do {
			ret = ioctl(fd, VIDIOC_QUERYCAP, &cap);
		} while (ret < 0 && errno == EINTR);
		close(fd);
		if (ret < 0 || strcmp((char *)cap.driver, "iris_driver"))
			continue;

		caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ?
			cap.device_caps : cap.capabilities;
		if (!(caps & V4L2_CAP_VIDEO_M2M_MPLANE))
			continue;

		device = strdup(devices.gl_pathv[i]);
		break;
	}

	globfree(&devices);
	return device;
}

int v4l2_dec_supports_format_fd(int fd, enum v4l2_buf_type type,
			       unsigned int pixelformat)
{
	struct v4l2_fmtdesc fmt;

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = type;
	while (xioctl(fd, VIDIOC_ENUM_FMT, &fmt) == 0) {
		if (fmt.pixelformat == pixelformat)
			return 1;
		fmt.index++;
	}
	return 0;
}

static int v4l2_dec_supports_format(const char *dev,
				    enum v4l2_buf_type type,
				    unsigned int pixelformat)
{
	int fd, supported;

	if (!dev || !*dev)
		return 0;
	fd = open(dev, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		return 0;
	supported = v4l2_dec_supports_format_fd(fd, type, pixelformat);
	close(fd);
	return supported;
}

int v4l2_dec_supports_capture_format(const char *dev,
				      unsigned int pixelformat)
{
	return v4l2_dec_supports_format(dev,
		V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, pixelformat);
}

int v4l2_dec_supports_output_format(const char *dev,
				     unsigned int pixelformat)
{
	return v4l2_dec_supports_format(dev,
		V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, pixelformat);
}

int v4l2_dec_attach_surface_fence(struct v4l2_dec *d, int dmabuf_fd,
				  uint64_t token)
{
	struct iris_surface_fence_cmd cmd = {
		.op = IRIS_SURFACE_FENCE_ATTACH,
		.dmabuf_fd = dmabuf_fd,
		.token = token,
	};

	return xioctl(d->fd, VIDIOC_IRIS_SURFACE_FENCE, &cmd) < 0 ?
		-errno : 0;
}

int v4l2_dec_signal_surface_fence(struct v4l2_dec *d, uint64_t token)
{
	struct iris_surface_fence_cmd cmd = {
		.op = IRIS_SURFACE_FENCE_SIGNAL,
		.dmabuf_fd = -1,
		.token = token,
	};

	return xioctl(d->fd, VIDIOC_IRIS_SURFACE_FENCE, &cmd) < 0 ?
		-errno : 0;
}

int v4l2_dec_cancel_surface_fence(struct v4l2_dec *d, uint64_t token)
{
	struct iris_surface_fence_cmd cmd = {
		.op = IRIS_SURFACE_FENCE_CANCEL,
		.dmabuf_fd = -1,
		.token = token,
	};

	return xioctl(d->fd, VIDIOC_IRIS_SURFACE_FENCE, &cmd) < 0 ?
		-errno : 0;
}

static int v4l2_dec_enable_decode_order(struct v4l2_dec *d)
{
	struct v4l2_control ctrl = {
		.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY,
		.value = 0,
	};

	if (xioctl(d->fd, VIDIOC_S_CTRL, &ctrl) < 0)
		goto unsupported;

	ctrl.id = V4L2_CID_MPEG_VIDEO_DEC_DISPLAY_DELAY_ENABLE;
	ctrl.value = 1;
	if (xioctl(d->fd, VIDIOC_S_CTRL, &ctrl) < 0)
		goto unsupported;

	fprintf(stderr, "v4l2-dec: decode-order control accepted; firmware output behavior is checked per frame\n");
	return 0;

unsupported:
	int saved_errno = errno;
	fprintf(stderr,
		"v4l2-dec: firmware decode-order output unavailable: %s\n",
		strerror(saved_errno));
	return -saved_errno;
}

static int v4l2_dec_mmap(struct v4l2_dec *d, enum v4l2_buf_type type)
{
	struct v4l2_buffer *meta;
	void ***mem;
	size_t **size;
	unsigned int count, i;

	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		meta = d->out_meta;
		mem = &d->out_mem;
		size = &d->out_size;
		count = d->out_count;
	} else {
		meta = d->cap_meta;
		mem = &d->cap_mem;
		size = &d->cap_size;
		count = d->cap_count;
	}

	*mem = calloc(count, sizeof(void *));
	if (!*size)
		*size = calloc(count, sizeof(size_t));
	if (!*mem || !*size)
		return -ENOMEM;

	for (i = 0; i < count; i++) {
		void *addr;

		addr = mmap(NULL, meta[i].m.planes[0].length,
			    PROT_READ | PROT_WRITE, MAP_SHARED, d->fd,
			    meta[i].m.planes[0].m.mem_offset);
		if (addr == MAP_FAILED)
			return -errno;
		(*mem)[i] = addr;
		(*size)[i] = meta[i].m.planes[0].length;
	}

	return 0;
}

static void reset_exported_output2_cache(struct v4l2_dec *d)
{
	unsigned int i;

	if (!d->output2_export)
		return;
	for (i = 0; i < SC_EXPORT_MAX_SLOTS; i++) {
		if (d->output2_maps[i]) {
			size_t map_sz = d->output2_map_sizes[i] ?
				d->output2_map_sizes[i] : d->output2_bytes;
			munmap(d->output2_maps[i], map_sz);
			d->output2_maps[i] = NULL;
		}
		d->output2_map_sizes[i] = 0;
		if (d->output2_fds[i] >= 0) {
			close(d->output2_fds[i]);
			d->output2_fds[i] = -1;
		}
	}
	memset(d->output2_lease, 0, sizeof(d->output2_lease));
	d->pending_capture = 0;
}

/* Set up (or re-set-up) the CAPTURE queue using the driver's current format,
 * which is the default before the first DRC event and the real resolution
 * afterwards. */
static int v4l2_dec_setup_capture(struct v4l2_dec *d)
{
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	enum v4l2_memory memory = d->cap_dmabuf_count ?
		V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
	unsigned int i;

	/* Drop any previous CAPTURE buffers. */
	if (d->cap_meta) {
		reset_exported_output2_cache(d);
		if (d->streaming_cap) {
			enum v4l2_buf_type type =
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			xioctl(d->fd, VIDIOC_STREAMOFF, &type);
			d->streaming_cap = 0;
		}
		for (i = 0; i < d->cap_count; i++) {
			if (d->cap_mem && d->cap_mem[i])
				munmap(d->cap_mem[i], d->cap_size[i]);
			free(d->cap_meta[i].m.planes);
		}
		free(d->cap_mem);
		free(d->cap_size);
		free(d->cap_queued);
		free(d->cap_meta);
		d->cap_mem = NULL;
		d->cap_size = NULL;
		d->cap_queued = NULL;
		d->cap_meta = NULL;
		d->cap_count = 0;

		memset(&req, 0, sizeof(req));
		req.count = 0;
		req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		req.memory = d->cap_memory;
		xioctl(d->fd, VIDIOC_REQBUFS, &req);
	}

	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	fmt.fmt.pix_mp.width = d->width;
	fmt.fmt.pix_mp.height = d->height;
	fmt.fmt.pix_mp.pixelformat = d->cap_pixfmt;
	fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	fmt.fmt.pix_mp.num_planes = 1;
	if (xioctl(d->fd, VIDIOC_S_FMT, &fmt) < 0) {
		perror("S_FMT CAPTURE");
		return -errno;
	}
	d->cap_fmt = fmt;
	d->cap_pixfmt = fmt.fmt.pix_mp.pixelformat;
	if (d->output2_export && !d->ubwc_output &&
	    fmt.fmt.pix_mp.plane_fmt[0].sizeimage)
		d->output2_bytes = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
	/* Keep the negotiated capture geometry, not merely the requested one.
	 * This matters after a V4L2 source-change event and for codecs whose
	 * coded dimensions are aligned differently at different resolutions. */
	d->width = fmt.fmt.pix_mp.width;
	d->height = fmt.fmt.pix_mp.height;

	memset(&req, 0, sizeof(req));
	req.count = vpu_sc8180x_bringup() ? 4 :
		(d->cap_dmabuf_count ? d->cap_dmabuf_count : CAP_BUFFERS);
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	req.memory = memory;
	if (xioctl(d->fd, VIDIOC_REQBUFS, &req) < 0) {
		perror("REQBUFS CAPTURE");
		return -errno;
	}
	/* Slot N is permanently associated with direct surface N.  Accepting a
	 * smaller queue would leave valid VA targets without a V4L2 slot. */
	if (memory == V4L2_MEMORY_DMABUF && req.count != d->cap_dmabuf_count)
		return -EINVAL;
	d->cap_count = req.count;
	d->cap_generation++;
	d->cap_memory = memory;
	d->cap_meta = calloc(d->cap_count, sizeof(*d->cap_meta));
	d->cap_size = calloc(d->cap_count, sizeof(*d->cap_size));
	d->cap_queued = calloc(d->cap_count, sizeof(*d->cap_queued));
	if (!d->cap_meta || !d->cap_size || !d->cap_queued)
		return -ENOMEM;
	for (i = 0; i < d->cap_count; i++) {
		memset(&d->cap_meta[i], 0, sizeof(d->cap_meta[i]));
		d->cap_meta[i].type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		d->cap_meta[i].memory = memory;
		d->cap_meta[i].index = i;
		d->cap_meta[i].m.planes = calloc(1, sizeof(struct v4l2_plane));
		d->cap_meta[i].length = 1;
		if (memory == V4L2_MEMORY_DMABUF) {
			d->cap_meta[i].m.planes[0].m.fd = d->cap_dmabuf_fds[i];
			d->cap_meta[i].m.planes[0].length =
				d->cap_dmabuf_sizes[i];
			d->cap_size[i] = d->cap_dmabuf_sizes[i];
		} else if (xioctl(d->fd, VIDIOC_QUERYBUF,
				  &d->cap_meta[i]) < 0) {
			perror("QUERYBUF CAPTURE");
			return -errno;
		} else {
			d->cap_size[i] = d->cap_meta[i].m.planes[0].length;
		}
	}
	if (memory == V4L2_MEMORY_MMAP &&
	    v4l2_dec_mmap(d, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE) < 0) {
		perror("mmap CAPTURE");
		return -ENOMEM;
	}

	for (i = 0; i < d->cap_count; i++) {
		memset(&d->cap_meta[i].m.planes[0], 0,
		       sizeof(d->cap_meta[i].m.planes[0]));
		d->cap_meta[i].m.planes[0].bytesused = 0;
		if (memory == V4L2_MEMORY_DMABUF) {
			d->cap_meta[i].m.planes[0].m.fd = d->cap_dmabuf_fds[i];
			d->cap_meta[i].m.planes[0].length =
				d->cap_dmabuf_sizes[i];
		}
		if (xioctl(d->fd, VIDIOC_QBUF, &d->cap_meta[i]) < 0) {
			perror("QBUF CAPTURE");
			return -errno;
		}
		d->cap_queued[i] = 1;
	}

	{
		enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

		if (xioctl(d->fd, VIDIOC_STREAMON, &type) < 0)
			return -errno;
		d->streaming_cap = 1;
	}

	fprintf(stderr, "v4l2-dec: CAPTURE %ux%u sizeimage=%u bufs=%u memory=%s\n",
	       d->width, d->height, fmt.fmt.pix_mp.plane_fmt[0].sizeimage,
	       d->cap_count, memory == V4L2_MEMORY_DMABUF ? "DMABUF" : "MMAP");
	return 0;
}

int v4l2_dec_open(struct v4l2_dec *d, const char *dev,
		  unsigned int width, unsigned int height,
		  unsigned int pixelformat, unsigned int cap_pixelformat)
{
	char *discovered = NULL;
	bool ubwc_allowed = d->ubwc_allowed;
	int fd, ret;

	memset(d, 0, sizeof(*d));
	d->ubwc_allowed = ubwc_allowed;
	d->cap_memory = V4L2_MEMORY_MMAP;
	d->fd = -1;

	if (!dev || !*dev) {
		discovered = v4l2_dec_find_iris_device();
		if (!discovered) {
			fprintf(stderr, "v4l2-dec: no Iris decoder device found\n");
			return -ENODEV;
		}
		dev = discovered;
	}

	fd = open(dev, O_RDWR | O_NONBLOCK);
	if (fd < 0) {
		ret = -errno;
		fprintf(stderr, "open %s: %s\n", dev, strerror(-ret));
	} else {
		ret = v4l2_dec_open_fd(d, fd, false, NULL, dev, width, height,
				      pixelformat, cap_pixelformat);
	}
	free(discovered);
	return ret;
}

int v4l2_dec_open_fd(struct v4l2_dec *d, int fd, bool recycle,
		     void (*release)(int, bool),
		     const char *dev, unsigned int width, unsigned int height,
		     unsigned int pixelformat, unsigned int cap_pixelformat)
{
	struct v4l2_capability cap;
	struct v4l2_format cap_fmt;
	struct v4l2_requestbuffers req;
	struct v4l2_event_subscription sub;
	bool ubwc_allowed = d->ubwc_allowed;
	unsigned int i;
	int ret;

	memset(d, 0, sizeof(*d));
	d->ubwc_allowed = ubwc_allowed;
	d->cap_memory = V4L2_MEMORY_MMAP;
	d->fd = fd;
	d->release_fd = release;

	if (xioctl(d->fd, VIDIOC_QUERYCAP, &cap) < 0) {
		perror("QUERYCAP");
		ret = -errno;
		goto error;
	}
	if (!(cap.capabilities & V4L2_CAP_VIDEO_M2M_MPLANE)) {
		fprintf(stderr, "not an M2M mplane device: %s\n",
			(char *)cap.driver);
		ret = -EINVAL;
		goto error;
	}
	fprintf(stderr, "v4l2-dec: device %s driver '%s' card '%s'\n", dev,
	       (char *)cap.driver, (char *)cap.card);

	memset(&sub, 0, sizeof(sub));
	sub.type = V4L2_EVENT_SOURCE_CHANGE;
	if (xioctl(d->fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0)
		perror("SUBSCRIBE_EVENT SOURCE_CHANGE");

	d->width = width;
	d->height = height;
	d->cap_pixfmt = cap_pixelformat;

	/* ---- OUTPUT (bitstream) ---- */
	memset(&d->out_fmt, 0, sizeof(d->out_fmt));
	d->out_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	d->out_fmt.fmt.pix_mp.width = width;
	d->out_fmt.fmt.pix_mp.height = height;
	d->out_fmt.fmt.pix_mp.pixelformat = pixelformat;
	d->out_fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	d->out_fmt.fmt.pix_mp.num_planes = 1;
	d->out_fmt.fmt.pix_mp.plane_fmt[0].sizeimage =
		out_sizeimage(width, height);
	if (xioctl(d->fd, VIDIOC_S_FMT, &d->out_fmt) < 0) {
		perror("S_FMT OUTPUT");
		ret = -errno;
		goto error;
	}

	/* Select the raw output before OUTPUT STREAMON.  HFI Gen1 applies the
	 * NV12/P010 and internal UBWC format pair while starting the compressed
	 * queue; changing CAPTURE only after the first bit-depth event is too
	 * late for 10-bit streams. */
	memset(&cap_fmt, 0, sizeof(cap_fmt));
	cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	cap_fmt.fmt.pix_mp.width = width;
	cap_fmt.fmt.pix_mp.height = height;
	cap_fmt.fmt.pix_mp.pixelformat = cap_pixelformat;
	cap_fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
	cap_fmt.fmt.pix_mp.num_planes = 1;
	if (xioctl(d->fd, VIDIOC_S_FMT, &cap_fmt) < 0) {
		perror("S_FMT CAPTURE preconfigure");
		ret = -errno;
		goto error;
	}
	if (cap_fmt.fmt.pix_mp.pixelformat != cap_pixelformat) {
		fprintf(stderr, "CAPTURE format %#x rejected (got %#x)\n",
			cap_pixelformat, cap_fmt.fmt.pix_mp.pixelformat);
		ret = -ENOTSUP;
		goto error;
	}

	bool ubwc_export = recycle && d->ubwc_allowed &&
			   iris_fd_pool_ubwc_output(pixelformat, cap_pixelformat, width, height);
	bool cpu_export = !ubwc_export && recycle &&
			  iris_fd_pool_cpu_output2(pixelformat, cap_pixelformat, width, height);
	if (ubwc_export) {
		ret = enable_ubwc_output(d);
		if (ret) {
			fprintf(stderr, "VA single-stream UBWC setup: %s\n", strerror(-ret));
			goto error;
		}
	} else if (cpu_export || (cap_pixelformat == V4L2_PIX_FMT_NV12 && pixelformat == V4L2_PIX_FMT_VP9 &&
			   vpu_sc_output2_test(width, height))) {
		unsigned int cap_size = cap_fmt.fmt.pix_mp.plane_fmt[0].sizeimage;

		d->output2_bytes = (cpu_export && cap_size) ? cap_size :
			SC_IMPORT_BYTES * (cap_pixelformat == V4L2_PIX_FMT_P010 ? 2 : 1);
		d->output2_gpu = cap_pixelformat == V4L2_PIX_FMT_NV12 && vpu_sc_output2_gpu(width, height);
		if (vpu_sc_output2_export() || cpu_export) {
			ret = enable_exported_output2(d);
		} else if (geteuid() == 0) {
			ret = register_imported_output2(d);
		} else {
			ret = -EPERM;
		}
		if (ret) {
			fprintf(stderr, "VA OUTPUT2 handoff setup: %s\n", strerror(-ret));
			goto error;
		}
	}

	/* Chrome can release a VA surface for presentation before a stateful
	 * decoder has emitted that frame in display order.  Decode-order output
	 * makes reference frames available early enough for the driver's stable
	 * exported backing store to be populated before presentation. */
	if (vpu_sc8180x_present() &&
	    (pixelformat == V4L2_PIX_FMT_H264 || pixelformat == V4L2_PIX_FMT_HEVC)) {
		ret = v4l2_dec_enable_decode_order(d);
		if (ret) goto error;
	} else if (!vpu_sc8180x_bringup())
		(void)v4l2_dec_enable_decode_order(d);

	memset(&req, 0, sizeof(req));
	req.count = vpu_sc8180x_bringup() ? 4 : OUT_BUFFERS;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(d->fd, VIDIOC_REQBUFS, &req) < 0) {
		perror("REQBUFS OUTPUT");
		ret = -errno;
		goto error;
	}
	d->out_count = req.count;
	d->out_meta = calloc(d->out_count, sizeof(*d->out_meta));
	if (!d->out_meta) {
		ret = -ENOMEM;
		goto error;
	}
	d->free_out = malloc(d->out_count * sizeof(*d->free_out));
	if (!d->free_out) {
		ret = -ENOMEM;
		goto error;
	}
	for (i = 0; i < d->out_count; i++)
		d->free_out[i] = d->out_count - 1 - i;
	d->free_out_n = d->out_count;
	for (i = 0; i < d->out_count; i++) {
		memset(&d->out_meta[i], 0, sizeof(d->out_meta[i]));
		d->out_meta[i].type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		d->out_meta[i].memory = V4L2_MEMORY_MMAP;
		d->out_meta[i].index = i;
		d->out_meta[i].m.planes = calloc(1, sizeof(struct v4l2_plane));
		d->out_meta[i].length = 1;
		if (!d->out_meta[i].m.planes) {
			ret = -ENOMEM;
			goto error;
		}
		if (xioctl(d->fd, VIDIOC_QUERYBUF, &d->out_meta[i]) < 0) {
			ret = -errno;
			goto error;
		}
	}
	ret = v4l2_dec_mmap(d, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (ret)
		goto error;

	d->recycle_fd = recycle;
	return 0;

error:
	v4l2_dec_close(d);
	return ret;
}

int v4l2_dec_set_capture_dmabufs(struct v4l2_dec *d, const int *fds,
				 const size_t *sizes, unsigned int count)
{
	if (!d || !fds || !sizes || count < 4 || d->streaming || d->cap_meta)
		return -EINVAL;
	d->cap_dmabuf_fds = malloc(count * sizeof(*d->cap_dmabuf_fds));
	d->cap_dmabuf_sizes = malloc(count * sizeof(*d->cap_dmabuf_sizes));
	if (!d->cap_dmabuf_fds || !d->cap_dmabuf_sizes) {
		free(d->cap_dmabuf_fds);
		free(d->cap_dmabuf_sizes);
		d->cap_dmabuf_fds = NULL;
		d->cap_dmabuf_sizes = NULL;
		return -ENOMEM;
	}
	memcpy(d->cap_dmabuf_fds, fds, count * sizeof(*fds));
	memcpy(d->cap_dmabuf_sizes, sizes, count * sizeof(*sizes));
	d->cap_dmabuf_count = count;
	return 0;
}

static int v4l2_dec_wait_first_source_change(struct v4l2_dec *d)
{
	struct pollfd pfd = {
		.fd = d->fd,
		.events = POLLPRI,
	};
	struct v4l2_event ev;
	struct v4l2_format fmt;
	int ret;

	for (;;) {
		do {
			ret = poll(&pfd, 1, 3000);
		} while (ret < 0 && errno == EINTR);
		if (ret == 0)
			return -ETIMEDOUT;
		if (ret < 0)
			return -errno;

		memset(&ev, 0, sizeof(ev));
		if (xioctl(d->fd, VIDIOC_DQEVENT, &ev) < 0) {
			if (errno == EAGAIN || errno == ENOENT)
				continue;
			return -errno;
		}
		if (ev.type != V4L2_EVENT_SOURCE_CHANGE)
			continue;

		memset(&fmt, 0, sizeof(fmt));
		fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		if (xioctl(d->fd, VIDIOC_G_FMT, &fmt) < 0)
			return -errno;
		d->width = fmt.fmt.pix_mp.width;
		d->height = fmt.fmt.pix_mp.height;
		return 0;
	}
}

int v4l2_dec_start(struct v4l2_dec *d)
{
	enum v4l2_buf_type type;
	int ret;

	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (xioctl(d->fd, VIDIOC_STREAMON, &type) < 0)
		return -errno;
	d->streaming = 1;

	/* A stateful decoder does not know its decoded layout until the first
	 * compressed access unit has been parsed.  Starting CAPTURE immediately
	 * races that sequence event; legacy Venus can enter a global fatal state
	 * if SESSION_START arrives while the instance is still in FIRST_IPSC
	 * (substate 0x80). */
	ret = v4l2_dec_wait_first_source_change(d);
	if (ret)
		return ret;
	return v4l2_dec_setup_capture(d);
}

/* Poll the device for any progress (CAPTURE frames, events, OUTPUT space).
 *
 * Used by feed/drain loops: the OUTPUT queue being writable must wake the
 * caller promptly so consumed bitstream buffers get recycled, otherwise the
 * pipeline stalls waiting for frames that need more input first.
 */
int v4l2_dec_poll(struct v4l2_dec *d, int timeout_ms)
{
	struct pollfd pfd;
	int ret;

	pfd.fd = d->fd;
	pfd.events = POLLIN | POLLPRI | POLLOUT;
	pfd.revents = 0;
	ret = poll(&pfd, 1, timeout_ms);
	d->poll_revents = ret > 0 ? pfd.revents : 0;
	if (ret > 0 && (pfd.revents & POLLPRI))
		return 2;
	return ret;
}

/* Poll waiting specifically for a decoded CAPTURE frame or an event.
 *
 * Only POLLIN|POLLPRI: adding POLLOUT here made vaSyncSurface-style waiters
 * spin through their whole retry budget in microseconds (OUTPUT is almost
 * always writable) and report a timeout while the frame was still in flight.
 */
int v4l2_dec_poll_cap(struct v4l2_dec *d, int timeout_ms)
{
	struct pollfd pfd;
	int ret;

	pfd.fd = d->fd;
	pfd.events = POLLIN | POLLPRI;
	pfd.revents = 0;
	ret = poll(&pfd, 1, timeout_ms);
	d->poll_revents = ret > 0 ? pfd.revents : 0;
	if (ret > 0 && (pfd.revents & POLLPRI))
		return 2;
	return ret;
}

static int release_pending_capture(struct v4l2_dec *d)
{
	int ret;

	if (!d->pending_capture)
		return 0;
	ret = v4l2_dec_qcap_idx(d, d->pending_capture - 1);
	if (!ret)
		d->pending_capture = 0;
	return ret;
}

int v4l2_dec_feed(struct v4l2_dec *d, const void *data, size_t len,
		  uint64_t timestamp)
{
	unsigned int idx;
	struct v4l2_buffer *b;

	if (d->free_out_n <= 0)
		return -EAGAIN;
	idx = d->free_out[--d->free_out_n];

	if (len == 0 || len > d->out_size[idx]) {
		fprintf(stderr, "v4l2-dec: access unit too large (%zu > %zu)\n",
			len, d->out_size[idx]);
		d->free_out[d->free_out_n++] = idx;
		return -E2BIG;
	}

	memcpy(d->out_mem[idx], data, len);
	b = &d->out_meta[idx];
	memset(&b->m.planes[0], 0, sizeof(b->m.planes[0]));
	b->m.planes[0].bytesused = len;
	b->timestamp.tv_sec = timestamp / 1000000000ULL;
	b->timestamp.tv_usec = (timestamp % 1000000000ULL) / 1000ULL;
	if (xioctl(d->fd, VIDIOC_QBUF, b) < 0) {
		d->free_out[d->free_out_n++] = idx;
		return -errno;
	}

	/* QBUF has accepted the input. An error returning the previous
	 * CAPTURE must not cause the caller to resubmit this input. */
	int ret = release_pending_capture(d);
	return ret == -EAGAIN ? -EIO : ret;
}

/* Handle a DRC event if one is pending; returns 1 if CAPTURE was (re)built. */
int v4l2_dec_handle_events(struct v4l2_dec *d, int *changed)
{
	struct v4l2_event ev;
	int ret;

	*changed = 0;
	/* All callers handle events immediately after poll().  Avoid a guaranteed
	 * failing VIDIOC_DQEVENT on ordinary frame/output readiness; V4L2 signals
	 * queued events through POLLPRI. */
	if (!(d->poll_revents & POLLPRI))
		return 0;
	d->poll_revents &= (short)~POLLPRI;
	for (;;) {
		ret = xioctl(d->fd, VIDIOC_DQEVENT, &ev);
		if (ret < 0) {
			if (errno == EAGAIN || errno == ENOENT ||
			    errno == ENODEV)
				break;
			return -errno;
		}

		if (ev.type == V4L2_EVENT_SOURCE_CHANGE) {
			struct v4l2_format fmt;

			/* The first DRC report usually matches the CAPTURE format
			 * we already requested; only renegotiate on a real
			 * resolution change. On crop-only / VP9 inter-frame
			 * resize, refresh the visible rectangle via G_SELECTION. */
			memset(&fmt, 0, sizeof(fmt));
			fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			if (xioctl(d->fd, VIDIOC_G_FMT, &fmt) == 0 &&
			    fmt.fmt.pix_mp.width ==
					 d->cap_fmt.fmt.pix_mp.width &&
			    fmt.fmt.pix_mp.height ==
				    d->cap_fmt.fmt.pix_mp.height) {
				struct v4l2_selection sel;

				memset(&sel, 0, sizeof(sel));
				sel.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
				sel.target = V4L2_SEL_TGT_COMPOSE;
				if (xioctl(d->fd, VIDIOC_G_SELECTION, &sel) == 0 &&
				    sel.r.width && sel.r.height) {
					d->width = sel.r.width;
					d->height = sel.r.height;
				}
				continue;
			}

			ret = release_pending_capture(d);
			if (ret)
				return ret;

			/* Re-read G_FMT inside and renegotiate CAPTURE. */
			d->width = fmt.fmt.pix_mp.width;
			d->height = fmt.fmt.pix_mp.height;
			ret = v4l2_dec_setup_capture(d);
			if (ret)
				return ret;
			*changed = 1;
		}
	}
	return 0;
}

static int cache_output2_fd(struct v4l2_dec *d, const struct iris_sc_output2_handoff *lease)
{
	if (d->output2_export && d->output2_fds[lease->slot] < 0) {
		struct iris_sc_output2_export_fd req = {
			.timestamp = lease->timestamp,
			.slot = lease->slot,
			.token = lease->token,
			.fd = -1,
		};

		if (xioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_EXPORT, &req) < 0)
			return -errno;
		if (req.fd < 0)
			return -EPROTO;
		d->output2_fds[lease->slot] = req.fd;
		d->output2_exports++;
	}
	return 0;
}

/* Dequeue one CAPTURE frame; returns 0, 1 at EOS, -EAGAIN if none ready. */
int v4l2_dec_dqcap(struct v4l2_dec *d, struct v4l2_dec_frame *frame)
{
	struct v4l2_buffer b;
	struct v4l2_plane plane;
	int ret;

	memset(&b, 0, sizeof(b));
	memset(&plane, 0, sizeof(plane));
	b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	b.memory = d->cap_memory;
	b.length = 1;
	b.m.planes = &plane;
	if (xioctl(d->fd, VIDIOC_DQBUF, &b) < 0) {
		if (errno == EAGAIN)
			return -EAGAIN;
		perror("DQBUF CAPTURE");
		return -errno;
	}

	if (b.index >= d->cap_count)
		return -EPROTO;
	frame->index = b.index;
	frame->bytesused = b.m.planes[0].bytesused;
	frame->width = d->width;
	frame->height = d->height;
	frame->mem = d->cap_memory == V4L2_MEMORY_MMAP ?
		d->cap_mem[b.index] : NULL;
	frame->flags = b.flags;
	frame->timestamp = b.timestamp.tv_sec * 1000000000ULL +
			   b.timestamp.tv_usec * 1000ULL;
	frame->capture_generation = d->cap_generation;
	frame->cpu_output2 = false;
	frame->ubwc_output = false;
	frame->output2_slot_id = 0;
	d->cap_queued[b.index] = 0;
	if (vpu_sc8180x_bringup() && (b.flags & V4L2_BUF_FLAG_ERROR))
		return -EIO;
	if (b.flags & V4L2_BUF_FLAG_LAST)
		d->eos = 1;
	if (d->output2_handoff && !d->eos) {
		struct iris_sc_output2_handoff req = {
			.op = IRIS_SC_OUTPUT2_ACQUIRE, .timestamp = frame->timestamp,
		};

		if (frame->bytesused || !req.timestamp || b.index >= SC_HANDOFF_CAP ||
		    d->output2_lease[b.index].token)
			return -EPROTO;
		if (xioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_HANDOFF, &req) < 0)
			return -errno;
		if (req.slot >= (d->output2_export ? SC_EXPORT_MAX_SLOTS : SC_IMPORT_COUNT) || !req.token ||
		    (!d->output2_export && !d->output2_gpu && !d->output2_maps[req.slot]))
			return -EPROTO;
		d->output2_lease[b.index] = req;
		if (d->ubwc_output) {
			if (!d->output2_map_sizes[req.slot]) {
				ret = cache_output2_fd(d, &req);
				if (ret)
					goto return_lease;
				off_t dmabuf_sz = lseek(d->output2_fds[req.slot], 0, SEEK_END);
				if (dmabuf_sz <= 0) {
					ret = -EPROTO;
					goto return_lease;
				}
				d->output2_map_sizes[req.slot] = (size_t)dmabuf_sz;
			}
			frame->ubwc_output = true;
			frame->mem = NULL;
			frame->output2_slot_id = req.slot + 1;
			frame->bytesused = (unsigned int)d->output2_map_sizes[req.slot];
			d->output2_reads++;
		} else {
			if (d->output2_export && !d->output2_gpu) {
				if (!d->output2_maps[req.slot]) {
					ret = cache_output2_fd(d, &req);
					if (ret)
						goto return_lease;
					off_t dmabuf_sz = lseek(d->output2_fds[req.slot], 0, SEEK_END);
					size_t map_sz = dmabuf_sz > 0 ? (size_t)dmabuf_sz : d->output2_bytes;
					void *map = mmap(NULL, map_sz, PROT_READ, MAP_SHARED,
							 d->output2_fds[req.slot], 0);
					if (map == MAP_FAILED) {
						ret = -errno;
						goto return_lease;
					}
					d->output2_maps[req.slot] = map;
					d->output2_map_sizes[req.slot] = map_sz;
				}
				frame->cpu_output2 = true;
			}
			frame->mem = d->output2_maps[req.slot];
			if (d->output2_gpu)
				frame->output2_slot_id = req.slot + 1;
			frame->bytesused = d->output2_map_sizes[req.slot] ?
				(unsigned int)d->output2_map_sizes[req.slot] : d->output2_bytes;
			d->output2_reads++;
		}
	}

	return d->eos ? 1 : 0;

return_lease:
	{
		int release = v4l2_dec_qcap_idx(d, b.index);
		return release ? release : ret;
	}
}

int v4l2_dec_qcap_idx(struct v4l2_dec *d, unsigned int index)
{
	int ret;

	if (index >= d->cap_count)
		return -EINVAL;
	if (d->cap_queued[index])
		return 0;
	if (d->output2_handoff) {
		struct iris_sc_output2_handoff *lease;

		if (index >= SC_HANDOFF_CAP)
			return -ERANGE;
		lease = &d->output2_lease[index];
		if (lease->token) {
			lease->op = IRIS_SC_OUTPUT2_RETURN;
			if (xioctl(d->fd, VIDIOC_IRIS_SC_OUTPUT2_HANDOFF, lease) < 0)
				return -errno;
			memset(lease, 0, sizeof(*lease));
			d->output2_returns++;
		}
	}
	memset(&d->cap_meta[index].m.planes[0], 0,
	       sizeof(d->cap_meta[index].m.planes[0]));
	if (d->cap_memory == V4L2_MEMORY_DMABUF) {
		d->cap_meta[index].m.planes[0].m.fd = d->cap_dmabuf_fds[index];
		d->cap_meta[index].m.planes[0].length = d->cap_dmabuf_sizes[index];
	}
	ret = xioctl(d->fd, VIDIOC_QBUF, &d->cap_meta[index]);
	if (ret < 0)
		return -errno;
	d->cap_queued[index] = 1;
	return 0;
}

int v4l2_dec_qcap(struct v4l2_dec *d, const struct v4l2_dec_frame *frame)
{
	return v4l2_dec_qcap_idx(d, frame->index);
}

int v4l2_dec_export(struct v4l2_dec *d, unsigned int cap_index, int *fd,
		    unsigned int *pitch, unsigned int *size)
{
	struct v4l2_exportbuffer exp;
	struct v4l2_plane *pl;

	if (cap_index >= d->cap_count)
		return -EINVAL;
	pl = &d->cap_meta[cap_index].m.planes[0];
	if (d->output2_gpu) {
		const struct iris_sc_output2_handoff *lease;

		if (cap_index >= SC_HANDOFF_CAP)
			return -EINVAL;
		lease = &d->output2_lease[cap_index];
		if (!lease->token || lease->slot >= (d->output2_export ? SC_EXPORT_MAX_SLOTS : SC_IMPORT_COUNT))
			return -EINVAL;
		int ret = cache_output2_fd(d, lease);
		if (ret)
			return ret;
		*fd = fcntl(d->output2_fds[lease->slot], F_DUPFD_CLOEXEC, 0);
		if (*fd < 0)
			return -errno;
		*pitch = d->cap_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
		*size = (d->ubwc_output && d->output2_map_sizes[lease->slot]) ?
			(unsigned int)d->output2_map_sizes[lease->slot] : SC_IMPORT_BYTES;
		return 0;
	}
	memset(&exp, 0, sizeof(exp));
	if (d->cap_memory == V4L2_MEMORY_DMABUF) {
		*fd = fcntl(d->cap_dmabuf_fds[cap_index], F_DUPFD_CLOEXEC, 0);
		if (*fd < 0)
			return -errno;
		*pitch = d->cap_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
		*size = d->cap_dmabuf_sizes[cap_index];
		return 0;
	}
	exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	exp.index = cap_index;
	if (xioctl(d->fd, VIDIOC_EXPBUF, &exp) < 0)
		return -errno;
	*fd = exp.fd;
	*pitch = d->cap_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	*size = d->cap_size[cap_index];
	(void)pl;
	return 0;
}

void v4l2_dec_size(struct v4l2_dec *d, unsigned int *w, unsigned int *h)
{
	*w = d->width;
	*h = d->height;
}

/* Recycle a finished OUTPUT buffer so it can be reused. Returns 0 on success,
 * -EAGAIN if no OUTPUT buffer is ready yet. */
int v4l2_dec_dqout(struct v4l2_dec *d)
{
	struct v4l2_buffer b;
	struct v4l2_plane plane;

	memset(&b, 0, sizeof(b));
	memset(&plane, 0, sizeof(plane));
	b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	b.memory = V4L2_MEMORY_MMAP;
	b.length = 1;
	b.m.planes = &plane;
	if (xioctl(d->fd, VIDIOC_DQBUF, &b) < 0) {
		if (errno == EAGAIN)
			return -EAGAIN;
		return -errno;
	}
	d->free_out[d->free_out_n++] = b.index;
	return 0;
}

int v4l2_dec_flush(struct v4l2_dec *d)
{
	struct v4l2_decoder_cmd cmd;
	int ret;

	d->draining = true;
	ret = release_pending_capture(d);
	if (ret)
		return ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.cmd = V4L2_DEC_CMD_STOP;
	return xioctl(d->fd, VIDIOC_DECODER_CMD, &cmd) < 0 ? -errno : 0;
}

int v4l2_dec_stop(struct v4l2_dec *d)
{
	enum v4l2_buf_type type;
	int ret = release_pending_capture(d);

	/* A stateful decoder must stop accepting compressed input before its
	 * decoded-output buffers are torn down.  For qcom-iris this ordering is
	 * especially important: OUTPUT STREAMOFF issues HFI_FLUSH_ALL and moves
	 * the session out of IRIS_INST_STREAMING; stopping CAPTURE first only
	 * issues HFI_FLUSH_OUTPUT and can time out while 4K pictures are still in
	 * flight, leaving subsequent SESSION_INIT commands wedged. */
	if (d->streaming) {
		type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		if (xioctl(d->fd, VIDIOC_STREAMOFF, &type) < 0) {
			ret = -errno;
			perror("STREAMOFF OUTPUT");
		}
		d->streaming = 0;
	}
	if (d->streaming_cap) {
		type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		if (xioctl(d->fd, VIDIOC_STREAMOFF, &type) < 0) {
			if (!ret)
				ret = -errno;
			perror("STREAMOFF CAPTURE");
		}
		d->streaming_cap = 0;
	}
	return ret;
}

static bool v4l2_dec_release_queues(struct v4l2_dec *d)
{
	struct v4l2_requestbuffers req = {0};
	struct v4l2_event_subscription events = {.type = V4L2_EVENT_ALL};

	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	req.memory = V4L2_MEMORY_MMAP;
	if (xioctl(d->fd, VIDIOC_REQBUFS, &req) < 0 || req.count) {
		fprintf(stderr, "[iris-fd] failed to release OUTPUT queue\n");
		return false;
	}
	memset(&req, 0, sizeof(req));
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	req.memory = d->cap_memory;
	if (xioctl(d->fd, VIDIOC_REQBUFS, &req) < 0 || req.count) {
		fprintf(stderr, "[iris-fd] failed to release CAPTURE queue and session\n");
		return false;
	}
	if (xioctl(d->fd, VIDIOC_UNSUBSCRIBE_EVENT, &events) < 0) {
		perror("UNSUBSCRIBE_EVENT ALL");
		return false;
	}
	return true;
}

void v4l2_dec_close(struct v4l2_dec *d)
{
	unsigned int i;
	int stopped;

	if (!d)
		return;
	/* Politely drain before tearing the queues down.  A stateful session
	 * killed mid-flight (client error path, context destroyed between
	 * pictures) is what wedges the firmware into SESSION_INIT timeouts
	 * until the module is reloaded; V4L2_DEC_CMD_STOP + FLAG_LAST lets
	 * the firmware finish its current picture first. */
	if (d->streaming && !d->eos && v4l2_dec_flush(d) == 0) {
		int spin;

		for (spin = 0; spin < 25; spin++) {
			struct v4l2_dec_frame frame;
			int r;

			while (v4l2_dec_dqout(d) == 0)
				;
			r = v4l2_dec_dqcap(d, &frame);
			if (r == 1)
				break;	/* FLAG_LAST seen */
			if (!r) {
				if (v4l2_dec_qcap(d, &frame) < 0)
					break;
			} else if (r == -EAGAIN) {
				v4l2_dec_poll_cap(d, 10);
			} else if (r < 0) {
				break;
			}
		}
	}
	stopped = v4l2_dec_stop(d);
	if (d->cap_meta) {
		for (i = 0; i < d->cap_count; i++) {
			if (d->cap_mem && d->cap_mem[i])
				munmap(d->cap_mem[i], d->cap_size[i]);
			free(d->cap_meta[i].m.planes);
		}
		free(d->cap_mem);
		free(d->cap_size);
		free(d->cap_queued);
		free(d->cap_meta);
	}
	if (d->out_meta) {
		for (i = 0; i < d->out_count; i++) {
			if (d->out_mem && d->out_mem[i])
				munmap(d->out_mem[i], d->out_size[i]);
			free(d->out_meta[i].m.planes);
		}
		free(d->out_mem);
		free(d->out_size);
		free(d->out_meta);
		free(d->free_out);
	}
	free(d->cap_dmabuf_fds);
	free(d->cap_dmabuf_sizes);
	if (d->fd >= 0) {
		if (d->release_fd) {
			bool reusable = d->recycle_fd && !stopped &&
					v4l2_dec_release_queues(d);

			d->release_fd(d->fd, reusable);
		} else {
			close(d->fd);
		}
	}
	for (i = 0; i < (d->output2_export ? SC_EXPORT_MAX_SLOTS : SC_IMPORT_COUNT); i++) {
		if (d->output2_maps[i]) {
			size_t map_sz = d->output2_map_sizes[i] ?
				d->output2_map_sizes[i] : d->output2_bytes;
			munmap(d->output2_maps[i], map_sz);
		}
		if (d->output2_handoff && (d->output2_gpu || d->output2_export) && d->output2_fds[i] >= 0)
			close(d->output2_fds[i]);
	}
	if (d->output2_handoff)
		fprintf(stderr, "[vpu-handoff] shared_source=%u returned=%u exports=%u\n",
			d->output2_reads, d->output2_returns, d->output2_exports);
	memset(d, 0, sizeof(*d));
	d->fd = -1;
}
