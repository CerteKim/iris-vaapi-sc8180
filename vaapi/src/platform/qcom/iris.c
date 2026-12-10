// SPDX-License-Identifier: GPL-2.0-or-later

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/videodev2.h>

#include "../platform_internal.h"
#include "fd_pool.h"
#include "sc8180x_bringup.h"
#include "v4l2_decoder.h"

enum iris_fd_mode {
	IRIS_FD_DEFAULT,
	IRIS_FD_ONCE,
	IRIS_FD_RECYCLE,
};

static enum iris_fd_mode fd_mode(void)
{
	const char *mode = getenv("VPU_IRIS_PREOPEN");

	if (!vpu_sc8180x_present())
		return IRIS_FD_DEFAULT;
	if (!mode) {
#ifdef VPU_BOOK_S
		return IRIS_FD_RECYCLE;
#else
		return IRIS_FD_DEFAULT;
#endif
	}
	if (!strcmp(mode, "1"))
		return IRIS_FD_ONCE;
	return !strcmp(mode, "recycle") ? IRIS_FD_RECYCLE : IRIS_FD_DEFAULT;
}

static unsigned int v4l2_codec_format(enum vpu_codec_id codec)
{
	switch (codec) {
	case VPU_CODEC_HEVC:
		return V4L2_PIX_FMT_HEVC;
	case VPU_CODEC_VP8:
		return V4L2_PIX_FMT_VP8;
	case VPU_CODEC_VP9:
		return V4L2_PIX_FMT_VP9;
	case VPU_CODEC_H264:
	default:
		return V4L2_PIX_FMT_H264;
	}
}

static int qcom_iris_supports(const char *device, enum vpu_codec_id codec,
				 enum vpu_pixel_format format)
{
	enum iris_fd_mode mode = fd_mode();

	if (mode != IRIS_FD_DEFAULT)
		return iris_fd_pool_supports(device, v4l2_codec_format(codec),
					     (unsigned int)format, mode == IRIS_FD_RECYCLE);
	return v4l2_dec_supports_output_format(device,
					       v4l2_codec_format(codec)) &&
	       v4l2_dec_supports_capture_format(device, (unsigned int)format);
}

static char *qcom_iris_discover_device(void)
{
	glob_t devices = {0};
	char *device = NULL;

#ifdef VPU_BOOK_S
	/* Later VA displays in the GPU sandbox reuse the verified open device. */
	if (fd_mode() != IRIS_FD_DEFAULT) {
		device = iris_fd_pool_device();
		if (device)
			return device;
	}
	if (glob("/sys/bus/platform/devices/aa00000.video-codec/video4linux/video[0-9]*",
		 0, NULL, &devices) == 0) {
		for (size_t i = 0; i < devices.gl_pathc; i++) {
			const char *vname = strrchr(devices.gl_pathv[i], '/') + 1;
			char npath[128], label[128], dpath[64];
			FILE *f;
			int length;

			if (devices.gl_pathc > 1) {
				snprintf(npath, sizeof(npath), "%s/name", devices.gl_pathv[i]);
				f = fopen(npath, "r");
				if (!f)
					continue;
				if (!fgets(label, sizeof(label), f)) {
					fclose(f);
					continue;
				}
				fclose(f);
				label[strcspn(label, "\n")] = '\0';
				if (strcmp(label, "qcom-iris-decoder") &&
				    strcmp(label, "Iris Decoder"))
					continue;
			}
			length = snprintf(dpath, sizeof(dpath), "/dev/%s", vname);
			if (length > 0 && (size_t)length < sizeof(dpath)) {
				device = strdup(dpath);
				break;
			}
		}
	}
	globfree(&devices);
	return device;
#else
	if (fd_mode() != IRIS_FD_DEFAULT)
		return NULL;
	if (glob("/dev/video[0-9]*", 0, NULL, &devices)) {
		globfree(&devices);
		return NULL;
	}
	for (size_t i = 0; i < devices.gl_pathc; i++) {
		struct v4l2_capability cap = {0};
		char path[256], name[128];
		FILE *sysfs;
		unsigned int caps;
		int ret, fd;

		/* Opening a camera can power up its pipeline. Filter by the
		 * sysfs node name before touching any V4L2 device. */
		snprintf(path, sizeof(path), "/sys/class/video4linux/%s/name",
			 strrchr(devices.gl_pathv[i], '/') + 1);
		sysfs = fopen(path, "r");
		if (!sysfs)
			continue;
		ret = fgets(name, sizeof(name), sysfs) != NULL;
		fclose(sysfs);
		if (!ret)
			continue;
		name[strcspn(name, "\n")] = '\0';
		if (strcmp(name, "qcom-iris-decoder") && strcmp(name, "Iris Decoder"))
			continue;
		fd = open(devices.gl_pathv[i], O_RDWR | O_NONBLOCK | O_CLOEXEC);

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
		if (!(caps & V4L2_CAP_VIDEO_M2M_MPLANE) ||
		    !(caps & V4L2_CAP_STREAMING))
			continue;
		/* Compressed OUTPUT + raw CAPTURE distinguishes the decoder
		 * from the Iris encoder, which shares the same driver name. */
		for (int codec = VPU_CODEC_H264; codec <= VPU_CODEC_VP8; codec++) {
			if (qcom_iris_supports(devices.gl_pathv[i], codec, VPU_PIXEL_FORMAT_NV12) ||
			    qcom_iris_supports(devices.gl_pathv[i], codec, VPU_PIXEL_FORMAT_P010)) {
				device = strdup(devices.gl_pathv[i]);
				break;
			}
		}
		if (device)
			break;
	}
	globfree(&devices);
	return device;
#endif
}

static void *qcom_iris_session_create(void)
{
	struct v4l2_dec *dec = calloc(1, sizeof(*dec));

	if (dec)
		dec->fd = -1;
	return dec;
}

static void qcom_iris_session_destroy(void *session)
{
	free(session);
}

static int qcom_iris_open(void *session, const char *device,
			     unsigned int width, unsigned int height,
			     enum vpu_codec_id codec,
			     enum vpu_pixel_format format)
{
	enum iris_fd_mode mode = fd_mode();

	bool output2 = codec == VPU_CODEC_VP9 && format == VPU_PIXEL_FORMAT_NV12 &&
		       vpu_sc_output2_test(width, height);

	/* The import test uses a dedicated file. An export test can consume a
	 * pre-opened file, but the kernel's handoff flag is file-local and sticky. */
	if (output2 && !vpu_sc_output2_export())
		return v4l2_dec_open(session, device, width, height, v4l2_codec_format(codec),
				     (unsigned int)format);
	if (mode != IRIS_FD_DEFAULT) {
		struct v4l2_dec *d = session;
		bool use_ubwc = mode == IRIS_FD_RECYCLE && d->ubwc_allowed &&
				iris_fd_pool_ubwc_output(v4l2_codec_format(codec),
							 (unsigned int)format, width, height);
		int fd = iris_fd_pool_take(device, output2 || use_ubwc ||
			(mode == IRIS_FD_RECYCLE &&
			 iris_fd_pool_cpu_output2(v4l2_codec_format(codec), (unsigned int)format,
						  width, height)));

		if (fd < 0) {
			fprintf(stderr, "[iris-fd] no available handle: %s\n",
				strerror(-fd));
			return fd;
		}
		return v4l2_dec_open_fd(session, fd, mode == IRIS_FD_RECYCLE,
					iris_fd_pool_release, device,
					width, height, v4l2_codec_format(codec),
					(unsigned int)format);
	}
	return v4l2_dec_open(session, device, width, height,
			     v4l2_codec_format(codec), (unsigned int)format);
}

static int qcom_iris_dequeue_frame(void *session, struct vpu_decoded_frame *frame)
{
	struct v4l2_dec_frame native;
	int ret = v4l2_dec_dqcap(session, &native);

	if (ret < 0)
		return ret;
	frame->index = native.index;
	frame->bytesused = native.bytesused;
	frame->width = native.width;
	frame->height = native.height;
	frame->mem = native.mem;
	frame->flags = native.flags;
	frame->timestamp = native.timestamp;
	frame->capture_generation = native.capture_generation;
	frame->cpu_output2 = native.cpu_output2;
	frame->ubwc_output = native.ubwc_output;
	frame->output2_slot_id = native.output2_slot_id;
	return ret;
}

static void qcom_iris_close(void *session)
{
	v4l2_dec_close(session);
}

static void qcom_iris_set_ubwc(void *session, bool allow)
{
	((struct v4l2_dec *)session)->ubwc_allowed = allow;
}

static bool qcom_iris_ubwc_output(const void *session)
{
	return ((const struct v4l2_dec *)session)->ubwc_output;
}

static int qcom_iris_set_capture_dmabufs(void *session, const int *fds,
					    const size_t *sizes,
					    unsigned int count)
{
	return v4l2_dec_set_capture_dmabufs(session, fds, sizes, count);
}

static int qcom_iris_start(void *session)
{
	return v4l2_dec_start(session);
}

static int qcom_iris_poll(void *session, int timeout_ms)
{
	return v4l2_dec_poll(session, timeout_ms);
}

static int qcom_iris_poll_capture(void *session, int timeout_ms)
{
	return v4l2_dec_poll_cap(session, timeout_ms);
}

static int qcom_iris_submit(void *session, const void *data, size_t len,
			       uint64_t timestamp)
{
	return v4l2_dec_feed(session, data, len, timestamp);
}

static int qcom_iris_handle_events(void *session, int *changed)
{
	return v4l2_dec_handle_events(session, changed);
}

static int qcom_iris_requeue_frame(void *session,
				      const struct vpu_decoded_frame *frame)
{
	struct v4l2_dec *d = session;

	/* The CPU copy and destination fence have completed. Keep at most
	 * one source slot until the next input is queued. */
	if (frame->cpu_output2 && !d->draining && !d->pending_capture &&
	    frame->index < SC_HANDOFF_CAP && d->output2_lease[frame->index].token) {
		d->pending_capture = frame->index + 1;
		return 0;
	}
	return v4l2_dec_qcap_idx(d, frame->index);
}

static int qcom_iris_requeue_index(void *session, unsigned int index)
{
	return v4l2_dec_qcap_idx(session, index);
}

static int qcom_iris_export_frame(void *session, unsigned int index,
				     int *fd, unsigned int *pitch,
				     unsigned int *size)
{
	return v4l2_dec_export(session, index, fd, pitch, size);
}

static int qcom_iris_dequeue_input(void *session)
{
	return v4l2_dec_dqout(session);
}

static int qcom_iris_flush(void *session)
{
	return v4l2_dec_flush(session);
}

static int qcom_iris_eos(const void *session)
{
	return ((const struct v4l2_dec *)session)->eos;
}

static int qcom_iris_capture_queued(const void *session,
				       unsigned int index)
{
	const struct v4l2_dec *dec = session;

	return dec->cap_queued && index < dec->cap_count &&
	       dec->cap_queued[index];
}

static int qcom_iris_attach_surface_fence(void *session, int dmabuf_fd,
					     uint64_t token)
{
	return v4l2_dec_attach_surface_fence(session, dmabuf_fd, token);
}

static int qcom_iris_signal_surface_fence(void *session, uint64_t token)
{
	return v4l2_dec_signal_surface_fence(session, token);
}

static int qcom_iris_cancel_surface_fence(void *session, uint64_t token)
{
	return v4l2_dec_cancel_surface_fence(session, token);
}

static void qcom_iris_capture_layout(const void *session,
					unsigned int *pitch,
					unsigned int *width,
					unsigned int *height)
{
	const struct v4l2_dec *dec = session;

	if (pitch)
		*pitch = dec->cap_fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
	if (width)
		*width = dec->cap_fmt.fmt.pix_mp.width;
	if (height)
		*height = dec->cap_fmt.fmt.pix_mp.height;
}

const struct vpu_platform_ops qcom_vpu_platform_ops = {
	.name = "qcom-iris",
	.description = "Qualcomm Iris stateful V4L2 M2M",
	.discover_device = qcom_iris_discover_device,
	.quirks = VPU_PLATFORM_QUIRK_HEVC_CAPTURE_FIFO |
		  VPU_PLATFORM_QUIRK_VP9_RELEASE_AU,
	.supports = qcom_iris_supports,
	.session_create = qcom_iris_session_create,
	.session_destroy = qcom_iris_session_destroy,
	.open = qcom_iris_open,
	.close = qcom_iris_close,
	.set_ubwc = qcom_iris_set_ubwc,
	.ubwc_output = qcom_iris_ubwc_output,
	.set_capture_dmabufs = qcom_iris_set_capture_dmabufs,
	.start = qcom_iris_start,
	.poll = qcom_iris_poll,
	.poll_capture = qcom_iris_poll_capture,
	.submit = qcom_iris_submit,
	.handle_events = qcom_iris_handle_events,
	.dequeue_frame = qcom_iris_dequeue_frame,
	.requeue_frame = qcom_iris_requeue_frame,
	.requeue_index = qcom_iris_requeue_index,
	.export_frame = qcom_iris_export_frame,
	.capture_layout = qcom_iris_capture_layout,
	.dequeue_input = qcom_iris_dequeue_input,
	.flush = qcom_iris_flush,
	.eos = qcom_iris_eos,
	.capture_queued = qcom_iris_capture_queued,
	.attach_surface_fence = qcom_iris_attach_surface_fence,
	.signal_surface_fence = qcom_iris_signal_surface_fence,
	.cancel_surface_fence = qcom_iris_cancel_surface_fence,
};
