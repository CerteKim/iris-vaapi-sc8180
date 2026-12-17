// SPDX-License-Identifier: GPL-2.0-or-later
/* V4L2 M2M hardware encoder backend for VA-API (H.264 / HEVC, zero-copy DMA-BUF). */

#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/dma-buf.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <va/va.h>
#include <va/va_enc_h264.h>
#include <va/va_enc_hevc.h>

#include "encode.h"
#include "vk_copy.h"

#ifndef ALIGN
#define ALIGN(x, a) (((x) + (a) - 1) & ~((a) - 1))
#endif
#ifndef DRM_FORMAT_MOD_LINEAR
#define DRM_FORMAT_MOD_LINEAR 0ULL
#endif
#ifndef DRM_FORMAT_MOD_QCOM_COMPRESSED
#define DRM_FORMAT_MOD_QCOM_COMPRESSED 0x0500000000000001ULL
#endif
#ifndef V4L2_PIX_FMT_QC08C
#define V4L2_PIX_FMT_QC08C v4l2_fourcc('Q', '0', '8', 'C')
#endif
#ifndef V4L2_MEMORY_FLAG_NON_COHERENT
#define V4L2_MEMORY_FLAG_NON_COHERENT (1 << 0)
#endif

#define VPU_ENC_OUT_BUFS 8
#define VPU_ENC_CAP_BUFS 8
#define VPU_ENC_MAX_INFLIGHT 8

struct vpu_enc_mmap {
	void *ptr;
	size_t len;
};

struct vpu_enc_job {
	int active;
	unsigned int out_idx;
	VASurfaceID src_surface;
	VABufferID coded_buf_id;
	struct vpu_coded_buf *coded;
	int out_done;
	int cap_done;
};

struct vpu_encode_ctx {
	int v4l2_fd;
	VAProfile profile;
	uint32_t v4l2_codec;
	uint32_t rc_mode;
	struct vpu_surfaces *surfs;

	unsigned int width;
	unsigned int height;
	unsigned int stride;
	unsigned int y_scanlines;
	unsigned int yuv_size;

	unsigned int bitrate;
	unsigned int fps;
	unsigned int gop;
	unsigned int qp;
	unsigned int min_qp;
	unsigned int max_qp;

	int started;
	int use_dmabuf;
	int use_ubwc;
	int use_vk_ubwc;
	struct vpu_vk_copy *vk;
	int ubwc_exp_fd[VPU_ENC_OUT_BUFS];
	uint64_t ubwc_exp_key[VPU_ENC_OUT_BUFS];
	int fatal_error;
	unsigned int out_count;
	unsigned int cap_count;
	uint64_t frame_num;
	uint64_t zero_copy_count;
	uint64_t copy_count;
	uint64_t cap_zc_count;
	uint64_t cap_copy_count;

	struct vpu_enc_mmap out_mmap[VPU_ENC_OUT_BUFS];
	struct vpu_enc_mmap cap_mmap[VPU_ENC_CAP_BUFS];
	int out_busy[VPU_ENC_OUT_BUFS];
	int cap_held[VPU_ENC_CAP_BUFS];
	struct vpu_coded_buf *cap_owner[VPU_ENC_CAP_BUFS];
	unsigned int cap_held_count;
	struct vpu_enc_job jobs[VPU_ENC_MAX_INFLIGHT];
	unsigned int job_head;
	unsigned int job_tail;
	unsigned int inflight_count;

	/* Per-picture state accumulated between BeginPicture and EndPicture. */
	VASurfaceID src_surface;
	VABufferID coded_buf_id;
	int force_idr;
	int bitrate_dirty;
	unsigned int pending_bitrate;
	int fps_dirty;
	unsigned int pending_fps;
};

static int
xioctl(int fd, unsigned long req, void *arg)
{
	int r;

	do {
		r = ioctl(fd, req, arg);
	} while (r < 0 && errno == EINTR);
	return r;
}

static int
discover_encoder_device(char *out_path, size_t out_sz)
{
	glob_t g;
	size_t i;
	int found = -1;

	memset(&g, 0, sizeof(g));
	if (glob("/sys/class/video4linux/video*/name", 0, NULL, &g) != 0)
		return -1;
	for (i = 0; i < g.gl_pathc; i++) {
		FILE *f = fopen(g.gl_pathv[i], "r");
		char line[128] = {0};

		if (!f)
			continue;
		if (fgets(line, sizeof(line), f)) {
			if (strstr(line, "qcom-iris-encoder") ||
			    strstr(line, "Iris Encoder")) {
				const char *base = strstr(g.gl_pathv[i], "/video4linux/");
				const char *v = base ? base + 13 : NULL;
				const char *end = v ? strchr(v, '/') : NULL;

				if (v && end && out_path && out_sz) {
					size_t n = (size_t)(end - v);

					snprintf(out_path, out_sz, "/dev/%.*s",
						 (int)n, v);
				}
				found = 0;
				fclose(f);
				break;
			}
		}
		fclose(f);
	}
	globfree(&g);
	return found;
}

int
vpu_encode_available(void)
{
	static int cached = -1;

	if (cached < 0)
		cached = discover_encoder_device(NULL, 0) == 0 ? 1 : 0;
	return cached;
}

int
vpu_encode_profile_supported(VAProfile profile)
{
	if (!vpu_encode_available())
		return 0;
	switch (profile) {
	case VAProfileH264ConstrainedBaseline:
	case VAProfileH264Main:
	case VAProfileH264High:
	case VAProfileHEVCMain:
		return 1;
	default:
		return 0;
	}
}

static int
set_ctrl(int fd, uint32_t id, int32_t val)
{
	struct v4l2_control c = { .id = id, .value = val };

	return xioctl(fd, VIDIOC_S_CTRL, &c);
}

static int
set_fps_parm(int fd, unsigned int fps)
{
	struct v4l2_streamparm sp;

	if (!fps)
		fps = 30;
	memset(&sp, 0, sizeof(sp));
	sp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	sp.parm.output.timeperframe.numerator = 1;
	sp.parm.output.timeperframe.denominator = fps;
	return xioctl(fd, VIDIOC_S_PARM, &sp);
}

static int
va_h264_profile_to_v4l2(VAProfile profile)
{
	switch (profile) {
	case VAProfileH264ConstrainedBaseline:
		return V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE;
	case VAProfileH264Main:
		return V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
	case VAProfileH264High:
	default:
		return V4L2_MPEG_VIDEO_H264_PROFILE_HIGH;
	}
}

static void
enc_stop_v4l2(struct vpu_encode_ctx *ctx)
{
	unsigned int i;

	if (ctx->v4l2_fd < 0)
		return;
	if (ctx->started) {
		enum v4l2_buf_type t;

		t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		(void)xioctl(ctx->v4l2_fd, VIDIOC_STREAMOFF, &t);
		t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		(void)xioctl(ctx->v4l2_fd, VIDIOC_STREAMOFF, &t);
		ctx->started = 0;
	}
	for (i = 0; i < VPU_ENC_OUT_BUFS; i++) {
		if (ctx->ubwc_exp_fd[i] >= 0) {
			if (ctx->vk && ctx->ubwc_exp_key[i])
				vpu_vk_copy_forget(ctx->vk, ctx->ubwc_exp_key[i]);
			close(ctx->ubwc_exp_fd[i]);
			ctx->ubwc_exp_fd[i] = -1;
			ctx->ubwc_exp_key[i] = 0;
		}
		if (ctx->out_mmap[i].ptr && ctx->out_mmap[i].ptr != MAP_FAILED)
			munmap(ctx->out_mmap[i].ptr, ctx->out_mmap[i].len);
		ctx->out_mmap[i].ptr = NULL;
		ctx->out_mmap[i].len = 0;
	}
	for (i = 0; i < VPU_ENC_CAP_BUFS; i++) {
		if (ctx->cap_mmap[i].ptr && ctx->cap_mmap[i].ptr != MAP_FAILED)
			munmap(ctx->cap_mmap[i].ptr, ctx->cap_mmap[i].len);
		ctx->cap_mmap[i].ptr = NULL;
		ctx->cap_mmap[i].len = 0;
	}
	close(ctx->v4l2_fd);
	ctx->v4l2_fd = -1;
	for (unsigned int i = 0; i < VPU_ENC_OUT_BUFS; i++)
		ctx->ubwc_exp_fd[i] = -1;
}

static int
enc_start_v4l2(struct vpu_encode_ctx *ctx, int use_dmabuf, int use_ubwc)
{
	char devpath[64];
	struct v4l2_format fmt;
	struct v4l2_requestbuffers req;
	unsigned int i;
	enum v4l2_buf_type type;

	if (ctx->started)
		return 0;
	if (discover_encoder_device(devpath, sizeof(devpath)) < 0)
		return -ENODEV;

	ctx->v4l2_fd = open(devpath, O_RDWR | O_NONBLOCK | O_CLOEXEC);
	if (ctx->v4l2_fd < 0)
		return -errno;

	/* 1. CAPTURE (compressed H.264 / HEVC) */
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	fmt.fmt.pix_mp.width = ctx->width;
	fmt.fmt.pix_mp.height = ctx->height;
	fmt.fmt.pix_mp.pixelformat = ctx->v4l2_codec;
	fmt.fmt.pix_mp.num_planes = 1;
	fmt.fmt.pix_mp.plane_fmt[0].sizeimage = ctx->width * ctx->height * 3u / 2u;
	if (fmt.fmt.pix_mp.plane_fmt[0].sizeimage < 2u * 1024u * 1024u)
		fmt.fmt.pix_mp.plane_fmt[0].sizeimage = 2u * 1024u * 1024u;
	if (xioctl(ctx->v4l2_fd, VIDIOC_S_FMT, &fmt) < 0)
		goto fail;

	/* 2. OUTPUT (NV12 linear or QC08C NV12_UBWC) */
	memset(&fmt, 0, sizeof(fmt));
	fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	fmt.fmt.pix_mp.width = ctx->width;
	fmt.fmt.pix_mp.height = ctx->height;
	fmt.fmt.pix_mp.pixelformat = use_ubwc ? V4L2_PIX_FMT_QC08C : V4L2_PIX_FMT_NV12;
	fmt.fmt.pix_mp.num_planes = 1;
	if (xioctl(ctx->v4l2_fd, VIDIOC_S_FMT, &fmt) < 0)
		goto fail;

	ctx->use_ubwc = (fmt.fmt.pix_mp.pixelformat == V4L2_PIX_FMT_QC08C);
	ctx->stride = fmt.fmt.pix_mp.plane_fmt[0].bytesperline ?
		      fmt.fmt.pix_mp.plane_fmt[0].bytesperline : ALIGN(ctx->width, 128);
	ctx->y_scanlines = ALIGN(ctx->height, 32);
	if (ctx->use_ubwc && fmt.fmt.pix_mp.plane_fmt[0].sizeimage)
		ctx->yuv_size = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;
	else
		ctx->yuv_size = ALIGN(ctx->stride * (ctx->y_scanlines + ctx->y_scanlines / 2u), 4096);

	/* 3. Framerate & Encoder Controls */
	(void)set_fps_parm(ctx->v4l2_fd, ctx->fps);
	(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
		       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_GOP_SIZE,
		       (int32_t)(ctx->gop ? ctx->gop : 60));

	if (ctx->rc_mode == VA_RC_CQP) {
		int32_t q = (int32_t)(ctx->qp ? ctx->qp : 26);

		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0);
		if (ctx->v4l2_codec == V4L2_PIX_FMT_HEVC) {
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, q);
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP, q);
		} else {
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, q);
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, q);
		}
	} else {
		unsigned int br = ctx->bitrate ? ctx->bitrate : 2000000u;
		int32_t min_qp, max_qp;

		/* Clamp RC QP range: Venus 5.x defaults to 1..51, which lets
		 * the firmware spike QP > 40 on scene changes/motion and
		 * produce heavy macroblocking even at high CBR/VBR bitrates. */
		if (ctx->min_qp >= 1u && ctx->min_qp <= 51u)
			min_qp = (int32_t)ctx->min_qp;
		else
			min_qp = 10;

		if (ctx->max_qp >= 1u && ctx->max_qp <= 51u)
			max_qp = (int32_t)ctx->max_qp;
		else if (br >= 12000000u)
			max_qp = 28;
		else if (br >= 6000000u)
			max_qp = 32;
		else if (br >= 3000000u)
			max_qp = 36;
		else
			max_qp = 40;

		if (max_qp < min_qp)
			max_qp = min_qp;

		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1);
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       ctx->rc_mode == VA_RC_CBR ?
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR :
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_BITRATE,
			       (int32_t)br);
		if (ctx->v4l2_codec == V4L2_PIX_FMT_HEVC) {
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, min_qp);
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP, max_qp);
		} else {
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, min_qp);
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, max_qp);
		}
	}

	if (ctx->v4l2_codec == V4L2_PIX_FMT_H264) {
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       va_h264_profile_to_v4l2(ctx->profile));
		if (ctx->profile != VAProfileH264ConstrainedBaseline)
			(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
				       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
	} else {
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	}

	/* 4. REQBUFS OUTPUT (DMABUF zero-copy or MMAP / VK-UBWC) */
	ctx->use_dmabuf = use_dmabuf;
	ctx->use_vk_ubwc = (!use_dmabuf && ctx->use_ubwc);
	memset(&req, 0, sizeof(req));
	req.count = VPU_ENC_OUT_BUFS;
	req.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	req.memory = use_dmabuf ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
	if (xioctl(ctx->v4l2_fd, VIDIOC_REQBUFS, &req) < 0)
		goto fail;
	ctx->out_count = req.count > VPU_ENC_OUT_BUFS ? VPU_ENC_OUT_BUFS : req.count;
	if (ctx->use_vk_ubwc) {
		static uint64_t g_ubwc_exp_serial = 0x5542574300000000ULL;

		ctx->vk = vpu_vk_copy_shared_get();
		if (!ctx->vk || !vpu_vk_copy_ubwc_nv12_supported(ctx->vk))
			goto fail;
		for (i = 0; i < ctx->out_count; i++) {
			struct v4l2_exportbuffer exp;

			memset(&exp, 0, sizeof(exp));
			exp.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			exp.index = i;
			exp.plane = 0;
			exp.flags = O_RDWR | O_CLOEXEC;
			if (xioctl(ctx->v4l2_fd, VIDIOC_EXPBUF, &exp) < 0)
				goto fail;
			ctx->ubwc_exp_fd[i] = exp.fd;
			ctx->ubwc_exp_key[i] = __atomic_add_fetch(&g_ubwc_exp_serial, 1,
								  __ATOMIC_RELAXED);
		}
	} else if (!use_dmabuf) {
		for (i = 0; i < ctx->out_count; i++) {
			struct v4l2_buffer b;
			struct v4l2_plane pl;

			memset(&b, 0, sizeof(b));
			memset(&pl, 0, sizeof(pl));
			b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			b.memory = V4L2_MEMORY_MMAP;
			b.index = i;
			b.length = 1;
			b.m.planes = &pl;
			if (xioctl(ctx->v4l2_fd, VIDIOC_QUERYBUF, &b) < 0)
				goto fail;
			ctx->out_mmap[i].len = pl.length;
			ctx->out_mmap[i].ptr = mmap(NULL, pl.length,
						    PROT_READ | PROT_WRITE, MAP_SHARED,
						    ctx->v4l2_fd, pl.m.mem_offset);
			if (ctx->out_mmap[i].ptr == MAP_FAILED)
				goto fail;
		}
	}

	/* 5. REQBUFS CAPTURE (cacheable non-coherent MMAP) + prime all capture buffers */
	memset(&req, 0, sizeof(req));
	req.count = VPU_ENC_CAP_BUFS;
	req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	req.memory = V4L2_MEMORY_MMAP;
	req.flags = V4L2_MEMORY_FLAG_NON_COHERENT;
	if (xioctl(ctx->v4l2_fd, VIDIOC_REQBUFS, &req) < 0)
		goto fail;
	ctx->cap_count = req.count > VPU_ENC_CAP_BUFS ? VPU_ENC_CAP_BUFS : req.count;
	for (i = 0; i < ctx->cap_count; i++) {
		struct v4l2_buffer b;
		struct v4l2_plane pl;

		memset(&b, 0, sizeof(b));
		memset(&pl, 0, sizeof(pl));
		b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		b.memory = V4L2_MEMORY_MMAP;
		b.index = i;
		b.length = 1;
		b.m.planes = &pl;
		if (xioctl(ctx->v4l2_fd, VIDIOC_QUERYBUF, &b) < 0)
			goto fail;
		ctx->cap_mmap[i].len = pl.length;
		ctx->cap_mmap[i].ptr = mmap(NULL, pl.length,
					    PROT_READ | PROT_WRITE, MAP_SHARED,
					    ctx->v4l2_fd, pl.m.mem_offset);
		if (ctx->cap_mmap[i].ptr == MAP_FAILED)
			goto fail;
		if (xioctl(ctx->v4l2_fd, VIDIOC_QBUF, &b) < 0)
			goto fail;
	}

	/* 6. STREAMON both queues */
	type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	if (xioctl(ctx->v4l2_fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;
	type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	if (xioctl(ctx->v4l2_fd, VIDIOC_STREAMON, &type) < 0)
		goto fail;

	ctx->started = 1;
	fprintf(stderr,
		"[vpu-enc] started %s %ux%u@%u br=%u rc=%#x dmabuf_zc=%d ubwc=%d\n",
		ctx->v4l2_codec == V4L2_PIX_FMT_HEVC ? "hevc" : "h264",
		ctx->width, ctx->height, ctx->fps, ctx->bitrate, ctx->rc_mode,
		ctx->use_dmabuf, ctx->use_ubwc);
	return 0;

fail:
	{
		int err = errno ? -errno : -EIO;

		fprintf(stderr, "[vpu-enc] failed to start %s (%ux%u): %s\n",
			devpath, ctx->width, ctx->height, strerror(-err));
		enc_stop_v4l2(ctx);
		return err;
	}
}

struct vpu_encode_ctx *
vpu_encode_create(VAProfile profile, uint32_t rc_mode,
		  unsigned int width, unsigned int height,
		  struct vpu_surfaces *surfs)
{
	struct vpu_encode_ctx *ctx;

	if (!vpu_encode_profile_supported(profile) || !width || !height || !surfs)
		return NULL;
	ctx = calloc(1, sizeof(*ctx));
	if (!ctx)
		return NULL;
	ctx->v4l2_fd = -1;
	for (unsigned int i = 0; i < VPU_ENC_OUT_BUFS; i++)
		ctx->ubwc_exp_fd[i] = -1;
	ctx->profile = profile;
	ctx->v4l2_codec = profile == VAProfileHEVCMain ?
			  V4L2_PIX_FMT_HEVC : V4L2_PIX_FMT_H264;
	ctx->rc_mode = rc_mode ? rc_mode : VA_RC_VBR;
	ctx->surfs = surfs;
	ctx->width = width;
	ctx->height = height;
	ctx->stride = ALIGN(width, 128);
	ctx->y_scanlines = ALIGN(height, 32);
	ctx->yuv_size = ALIGN(ctx->stride * (ctx->y_scanlines + ctx->y_scanlines / 2u), 4096);
	ctx->bitrate = 2000000;
	ctx->fps = 30;
	ctx->gop = 60;
	ctx->qp = 26;
	ctx->src_surface = VA_INVALID_SURFACE;
	ctx->coded_buf_id = VA_INVALID_ID;
	return ctx;
}

static int
enc_drain(struct vpu_encode_ctx *ctx, int blocking)
{
	int progressed = 0;

	if (!ctx || !ctx->started || ctx->v4l2_fd < 0)
		return 0;
	if (ctx->fatal_error)
		return ctx->fatal_error;

	for (;;) {
		int did = 0;

		/* Drain completed OUTPUT buffers (frees input slots & surfaces). */
		for (;;) {
			struct v4l2_buffer dq;
			struct v4l2_plane pl;
			unsigned int i;

			memset(&dq, 0, sizeof(dq));
			memset(&pl, 0, sizeof(pl));
			dq.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			dq.memory = ctx->use_dmabuf ? V4L2_MEMORY_DMABUF : V4L2_MEMORY_MMAP;
			dq.length = 1;
			dq.m.planes = &pl;
			if (xioctl(ctx->v4l2_fd, VIDIOC_DQBUF, &dq) < 0) {
				if (errno == EAGAIN)
					break;
				ctx->fatal_error = -errno;
				return ctx->fatal_error;
			}
			if (dq.index < VPU_ENC_OUT_BUFS)
				ctx->out_busy[dq.index] = 0;
			for (i = 0; i < ctx->inflight_count; i++) {
				struct vpu_enc_job *j =
					&ctx->jobs[(ctx->job_head + i) % VPU_ENC_MAX_INFLIGHT];
				if (j->active && !j->out_done && j->out_idx == dq.index) {
					j->out_done = 1;
					break;
				}
			}
			did = 1;
			progressed = 1;
		}

		/* Drain completed CAPTURE buffers (FIFO order matches submission). */
		for (;;) {
			struct v4l2_buffer cap_b;
			struct v4l2_plane cap_pl;
			struct vpu_enc_job *target = NULL;
			unsigned int i;

			memset(&cap_b, 0, sizeof(cap_b));
			memset(&cap_pl, 0, sizeof(cap_pl));
			cap_b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			cap_b.memory = V4L2_MEMORY_MMAP;
			cap_b.length = 1;
			cap_b.m.planes = &cap_pl;
			if (xioctl(ctx->v4l2_fd, VIDIOC_DQBUF, &cap_b) < 0) {
				if (errno == EAGAIN)
					break;
				ctx->fatal_error = -errno;
				return ctx->fatal_error;
			}

			for (i = 0; i < ctx->inflight_count; i++) {
				struct vpu_enc_job *j =
					&ctx->jobs[(ctx->job_head + i) % VPU_ENC_MAX_INFLIGHT];
				if (j->active && !j->cap_done) {
					target = j;
					break;
				}
			}

			int handed_off = 0;

			if (target && target->coded) {
				struct vpu_coded_buf *coded = target->coded;
				size_t len = cap_pl.bytesused;

				if (coded->held_ctx)
					vpu_encode_release_coded_buf(coded);

				if (ctx->cap_count - ctx->cap_held_count > 2 &&
				    cap_b.index < VPU_ENC_CAP_BUFS &&
				    ctx->cap_mmap[cap_b.index].ptr) {
					/* Zero-copy handoff: point VACodedBufferSegment directly
					 * at the cached V4L2 CAPTURE mmap until vaUnmapBuffer. */
					coded->seg.buf = (uint8_t *)ctx->cap_mmap[cap_b.index].ptr +
							 cap_pl.data_offset;
					coded->seg.size = (unsigned int)len;
					coded->seg.bit_offset = 0;
					coded->seg.status = 0;
					coded->seg.next = NULL;
					coded->held_ctx = ctx;
					coded->held_cap_idx = (int)cap_b.index;
					ctx->cap_held[cap_b.index] = 1;
					ctx->cap_owner[cap_b.index] = coded;
					ctx->cap_held_count++;
					ctx->cap_zc_count++;
					handed_off = 1;
				} else {
					if (len > coded->cap) {
						uint8_t *nbuf = realloc(coded->payload, len);

						if (!nbuf) {
							(void)xioctl(ctx->v4l2_fd, VIDIOC_QBUF, &cap_b);
							ctx->fatal_error = -ENOMEM;
							return ctx->fatal_error;
						}
						coded->payload = nbuf;
						coded->cap = len;
					}
					if (len)
						memcpy(coded->payload,
						       (const uint8_t *)ctx->cap_mmap[cap_b.index].ptr +
						       cap_pl.data_offset, len);
					coded->seg.buf = coded->payload;
					coded->seg.size = (unsigned int)len;
					coded->seg.bit_offset = 0;
					coded->seg.status = 0;
					coded->seg.next = NULL;
					ctx->cap_copy_count++;
				}
				target->cap_done = 1;
			}

			if (!handed_off) {
				cap_pl.bytesused = 0;
				cap_pl.data_offset = 0;
				if (xioctl(ctx->v4l2_fd, VIDIOC_QBUF, &cap_b) < 0) {
					ctx->fatal_error = -errno;
					return ctx->fatal_error;
				}
			}
			did = 1;
			progressed = 1;
		}

		/* Retire completed jobs from FIFO head. */
		while (ctx->inflight_count > 0) {
			struct vpu_enc_job *j = &ctx->jobs[ctx->job_head];

			if (!j->active || !j->out_done || !j->cap_done)
				break;
			memset(j, 0, sizeof(*j));
			ctx->job_head = (ctx->job_head + 1u) % VPU_ENC_MAX_INFLIGHT;
			ctx->inflight_count--;
		}

		if (did || !blocking || !ctx->inflight_count)
			return progressed ? 0 : 0;

		/* Blocking wait for next OUTPUT or CAPTURE completion. */
		{
			struct pollfd pfd;
			int pr;

			pfd.fd = ctx->v4l2_fd;
			pfd.events = POLLIN | POLLOUT;
			pfd.revents = 0;
			pr = poll(&pfd, 1, 5000);
			if (pr < 0) {
				if (errno == EINTR)
					continue;
				ctx->fatal_error = -errno;
				return ctx->fatal_error;
			}
			if (pr == 0) {
				ctx->fatal_error = -ETIMEDOUT;
				return ctx->fatal_error;
			}
			if (pfd.revents & POLLERR) {
				ctx->fatal_error = -EIO;
				return ctx->fatal_error;
			}
		}
	}
}

int
vpu_encode_sync_surface(struct vpu_encode_ctx *ctx, VASurfaceID surface)
{
	if (!ctx || !ctx->started)
		return 0;
	for (;;) {
		int found = 0;
		unsigned int i;

		if (enc_drain(ctx, 0) < 0)
			return ctx->fatal_error;
		for (i = 0; i < ctx->inflight_count; i++) {
			struct vpu_enc_job *j =
				&ctx->jobs[(ctx->job_head + i) % VPU_ENC_MAX_INFLIGHT];
			if (j->active && j->src_surface == surface) {
				found = 1;
				break;
			}
		}
		if (!found)
			return 0;
		if (enc_drain(ctx, 1) < 0)
			return ctx->fatal_error;
	}
}

int
vpu_encode_sync_coded_buf(struct vpu_encode_ctx *ctx, VABufferID coded_buf_id)
{
	if (!ctx || !ctx->started)
		return 0;
	for (;;) {
		int found = 0;
		unsigned int i;

		if (enc_drain(ctx, 0) < 0)
			return ctx->fatal_error;
		for (i = 0; i < ctx->inflight_count; i++) {
			struct vpu_enc_job *j =
				&ctx->jobs[(ctx->job_head + i) % VPU_ENC_MAX_INFLIGHT];
			if (j->active && j->coded_buf_id == coded_buf_id) {
				found = 1;
				break;
			}
		}
		if (!found)
			return 0;
		if (enc_drain(ctx, 1) < 0)
			return ctx->fatal_error;
	}
}

void
vpu_encode_release_coded_buf(struct vpu_coded_buf *coded)
{
	struct vpu_encode_ctx *ctx;
	struct v4l2_buffer cap_b;
	struct v4l2_plane cap_pl;
	int idx;

	if (!coded || !coded->held_ctx || coded->held_cap_idx < 0)
		return;
	ctx = coded->held_ctx;
	idx = coded->held_cap_idx;
	coded->held_ctx = NULL;
	coded->held_cap_idx = -1;
	coded->seg.buf = coded->payload;

	if (idx < VPU_ENC_CAP_BUFS && ctx->cap_held[idx]) {
		ctx->cap_held[idx] = 0;
		ctx->cap_owner[idx] = NULL;
		if (ctx->cap_held_count > 0)
			ctx->cap_held_count--;
		if (ctx->started && ctx->v4l2_fd >= 0 && !ctx->fatal_error) {
			memset(&cap_b, 0, sizeof(cap_b));
			memset(&cap_pl, 0, sizeof(cap_pl));
			cap_b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
			cap_b.memory = V4L2_MEMORY_MMAP;
			cap_b.index = (unsigned int)idx;
			cap_b.length = 1;
			cap_b.m.planes = &cap_pl;
			if (xioctl(ctx->v4l2_fd, VIDIOC_QBUF, &cap_b) < 0)
				ctx->fatal_error = -errno;
		}
	}
}

void
vpu_encode_destroy(struct vpu_encode_ctx *ctx)
{
	unsigned int i;

	if (!ctx)
		return;
	while (ctx->started && ctx->inflight_count > 0 && !ctx->fatal_error)
		(void)enc_drain(ctx, 1);
	/* Detach any coded buffers still pointing at cap_mmap before munmap. */
	for (i = 0; i < VPU_ENC_CAP_BUFS; i++) {
		struct vpu_coded_buf *coded = ctx->cap_owner[i];

		if (!coded)
			continue;
		if (coded->seg.size && coded->seg.buf && coded->seg.buf != coded->payload) {
			if (coded->seg.size > coded->cap) {
				uint8_t *nbuf = realloc(coded->payload, coded->seg.size);

				if (nbuf) {
					coded->payload = nbuf;
					coded->cap = coded->seg.size;
				}
			}
			if (coded->payload && coded->cap >= coded->seg.size) {
				memcpy(coded->payload, coded->seg.buf, coded->seg.size);
				coded->seg.buf = coded->payload;
			} else {
				coded->seg.buf = NULL;
				coded->seg.size = 0;
			}
		}
		coded->held_ctx = NULL;
		coded->held_cap_idx = -1;
		ctx->cap_owner[i] = NULL;
		ctx->cap_held[i] = 0;
	}
	ctx->cap_held_count = 0;
	if (ctx->frame_num)
		fprintf(stderr,
			"[vpu-enc] closed frames=%llu (in_zc=%llu in_cp=%llu cap_zc=%llu cap_cp=%llu)\n",
			(unsigned long long)ctx->frame_num,
			(unsigned long long)ctx->zero_copy_count,
			(unsigned long long)ctx->copy_count,
			(unsigned long long)ctx->cap_zc_count,
			(unsigned long long)ctx->cap_copy_count);
	enc_stop_v4l2(ctx);
	free(ctx);
}

int
vpu_encode_begin(struct vpu_encode_ctx *ctx, VASurfaceID src_surface)
{
	if (!ctx)
		return -EINVAL;
	ctx->src_surface = src_surface;
	ctx->coded_buf_id = VA_INVALID_ID;
	ctx->force_idr = 0;
	ctx->bitrate_dirty = 0;
	ctx->fps_dirty = 0;
	return 0;
}

int
vpu_encode_render(struct vpu_encode_ctx *ctx, VABufferType type,
		  const void *data, size_t size, unsigned int elements)
{
	(void)elements;
	if (!ctx || !data)
		return -EINVAL;

	switch (type) {
	case VAEncSequenceParameterBufferType:
		if (ctx->v4l2_codec == V4L2_PIX_FMT_H264 &&
		    size >= sizeof(VAEncSequenceParameterBufferH264)) {
			const VAEncSequenceParameterBufferH264 *seq = data;

			if (seq->bits_per_second)
				ctx->bitrate = seq->bits_per_second;
			if (seq->intra_period)
				ctx->gop = seq->intra_period;
			else if (seq->intra_idr_period)
				ctx->gop = seq->intra_idr_period;
			if (seq->num_units_in_tick && seq->time_scale) {
				unsigned int f = seq->time_scale / (2u * seq->num_units_in_tick);

				if (f >= 1 && f <= 480)
					ctx->fps = f;
			}
		} else if (ctx->v4l2_codec == V4L2_PIX_FMT_HEVC &&
			   size >= sizeof(VAEncSequenceParameterBufferHEVC)) {
			const VAEncSequenceParameterBufferHEVC *seq = data;

			if (seq->bits_per_second)
				ctx->bitrate = seq->bits_per_second;
			if (seq->intra_period)
				ctx->gop = seq->intra_period;
			else if (seq->intra_idr_period)
				ctx->gop = seq->intra_idr_period;
		}
		return 0;

	case VAEncPictureParameterBufferType:
		if (ctx->v4l2_codec == V4L2_PIX_FMT_H264 &&
		    size >= sizeof(VAEncPictureParameterBufferH264)) {
			const VAEncPictureParameterBufferH264 *pic = data;

			ctx->coded_buf_id = pic->coded_buf;
			if (pic->pic_fields.bits.idr_pic_flag)
				ctx->force_idr = 1;
			if (pic->pic_init_qp)
				ctx->qp = pic->pic_init_qp;
		} else if (ctx->v4l2_codec == V4L2_PIX_FMT_HEVC &&
			   size >= sizeof(VAEncPictureParameterBufferHEVC)) {
			const VAEncPictureParameterBufferHEVC *pic = data;

			ctx->coded_buf_id = pic->coded_buf;
			if (pic->pic_fields.bits.idr_pic_flag)
				ctx->force_idr = 1;
			if (pic->pic_init_qp)
				ctx->qp = pic->pic_init_qp;
		}
		return 0;

	case VAEncSliceParameterBufferType:
		/* Single-slice IPPP hardware encoding; accept slice params cleanly. */
		return 0;

	case VAEncMiscParameterBufferType:
		if (size >= sizeof(VAEncMiscParameterBuffer)) {
			const VAEncMiscParameterBuffer *misc = data;

			if (misc->type == VAEncMiscParameterTypeRateControl &&
			    size >= sizeof(VAEncMiscParameterBuffer) +
				    sizeof(VAEncMiscParameterRateControl)) {
				const VAEncMiscParameterRateControl *rc =
					(const VAEncMiscParameterRateControl *)misc->data;

				if (rc->bits_per_second) {
					unsigned int br = rc->bits_per_second;

					if (ctx->rc_mode == VA_RC_VBR &&
					    rc->target_percentage > 0 &&
					    rc->target_percentage <= 100)
						br = (unsigned int)((uint64_t)br *
								    rc->target_percentage / 100u);
					if (br != ctx->bitrate) {
						ctx->pending_bitrate = br;
						ctx->bitrate_dirty = 1;
						if (!ctx->started)
							ctx->bitrate = br;
					}
				}
				if (rc->min_qp >= 1u && rc->min_qp <= 51u)
					ctx->min_qp = rc->min_qp;
				if (rc->max_qp >= 1u && rc->max_qp <= 51u)
					ctx->max_qp = rc->max_qp;
			} else if (misc->type == VAEncMiscParameterTypeFrameRate &&
				   size >= sizeof(VAEncMiscParameterBuffer) +
					   sizeof(VAEncMiscParameterFrameRate)) {
				const VAEncMiscParameterFrameRate *fr =
					(const VAEncMiscParameterFrameRate *)misc->data;
				unsigned int num = fr->framerate & 0xffffu;
				unsigned int den = (fr->framerate >> 16) & 0xffffu;
				unsigned int f = den ? (num / den) : num;

				if (f >= 1 && f <= 480 && f != ctx->fps) {
					ctx->pending_fps = f;
					ctx->fps_dirty = 1;
					if (!ctx->started)
						ctx->fps = f;
				}
			}
		}
		return 0;

	case VAEncPackedHeaderParameterBufferType:
	case VAEncPackedHeaderDataBufferType:
		/* Venus hardware generates compliant SPS/PPS/IDR headers inline. */
		return 0;

	default:
		return 0;
	}
}

VABufferID
vpu_encode_coded_buf_id(const struct vpu_encode_ctx *ctx)
{
	return ctx ? ctx->coded_buf_id : VA_INVALID_ID;
}

static int
copy_surface_to_nv12(const struct vpu_surface_encode_info *sinfo,
		     uint8_t *dst, unsigned int dst_stride,
		     unsigned int dst_y_scanlines,
		     unsigned int width, unsigned int height)
{
	void *mapped = sinfo->map;
	int need_unmap = 0;
	const uint8_t *src;
	unsigned int y, uv_h = (height + 1u) / 2u;

	if (!mapped) {
		if (sinfo->fd < 0 || !sinfo->size)
			return -EINVAL;
		mapped = mmap(NULL, sinfo->size, PROT_READ, MAP_SHARED, sinfo->fd, 0);
		if (mapped == MAP_FAILED)
			return -errno;
		need_unmap = 1;
	}
	if (sinfo->is_dmabuf && sinfo->fd >= 0) {
		struct dma_buf_sync sync = { .flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ };
		(void)ioctl(sinfo->fd, DMA_BUF_IOCTL_SYNC, &sync);
	}

	src = (const uint8_t *)mapped + sinfo->offset[0];
	if (sinfo->pitch[0] == dst_stride) {
		memcpy(dst, src, (size_t)dst_stride * height);
	} else {
		for (y = 0; y < height; y++)
			memcpy(dst + (size_t)y * dst_stride,
			       src + (size_t)y * sinfo->pitch[0], width);
	}

	src = (const uint8_t *)mapped + sinfo->offset[1];
	dst += (size_t)dst_stride * dst_y_scanlines;
	if (sinfo->pitch[1] == dst_stride) {
		memcpy(dst, src, (size_t)dst_stride * uv_h);
	} else {
		for (y = 0; y < uv_h; y++)
			memcpy(dst + (size_t)y * dst_stride,
			       src + (size_t)y * sinfo->pitch[1], width);
	}

	if (sinfo->is_dmabuf && sinfo->fd >= 0) {
		struct dma_buf_sync sync = { .flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ };
		(void)ioctl(sinfo->fd, DMA_BUF_IOCTL_SYNC, &sync);
	}
	if (need_unmap)
		munmap(mapped, sinfo->size);
	return 0;
}

int
vpu_encode_end(struct vpu_encode_ctx *ctx, VABufferID coded_buf_id,
	       struct vpu_coded_buf *coded)
{
	struct vpu_surface_encode_info sinfo;
	struct v4l2_buffer out_b;
	struct v4l2_plane out_pl;
	struct vpu_enc_job *job;
	int direct_zc, is_ubwc, ret;
	unsigned int idx;

	if (!ctx || !coded)
		return -EINVAL;
	if (ctx->fatal_error)
		return ctx->fatal_error;
	if (coded->held_ctx)
		vpu_encode_release_coded_buf(coded);
	if (vpu_surfaces_get_encode_info(ctx->surfs, ctx->src_surface, &sinfo) < 0)
		return -EINVAL;

	is_ubwc = sinfo.is_dmabuf && sinfo.fd >= 0 &&
		  sinfo.modifier == DRM_FORMAT_MOD_QCOM_COMPRESSED &&
		  sinfo.size > 0;
	direct_zc = is_ubwc ||
		    (sinfo.is_dmabuf && sinfo.fd >= 0 &&
		     sinfo.modifier == DRM_FORMAT_MOD_LINEAR &&
		     sinfo.pitch[0] == ctx->stride &&
		     sinfo.offset[0] == 0 &&
		     sinfo.offset[1] == ctx->stride * ctx->y_scanlines &&
		     sinfo.size >= ctx->yuv_size);

	if (!ctx->started) {
		int want_vk_ubwc = 0;
		const char *ubwc_env = getenv("VPU_ENC_UBWC");

		/* VA-API contexts often pass macroblock-aligned coded dimensions
		 * (e.g. 1920x1088 for 1080p); use the surface's visible dimensions
		 * so Venus emits the exact SPS conformance/crop window for HEVC/H264
		 * while keeping 128x32-aligned DMA-BUF stride/scanlines. */
		if (sinfo.width && sinfo.height &&
		    sinfo.width <= ctx->width && sinfo.height <= ctx->height) {
			ctx->width = sinfo.width;
			ctx->height = sinfo.height;
			ctx->stride = ALIGN(ctx->width, 128);
			ctx->y_scanlines = ALIGN(ctx->height, 32);
			ctx->yuv_size = ALIGN(ctx->stride *
					      (ctx->y_scanlines + ctx->y_scanlines / 2u), 4096);
		}
		direct_zc = is_ubwc ||
			    (sinfo.is_dmabuf && sinfo.fd >= 0 &&
			     sinfo.modifier == DRM_FORMAT_MOD_LINEAR &&
			     sinfo.pitch[0] == ctx->stride &&
			     sinfo.offset[0] == 0 &&
			     sinfo.offset[1] == ctx->stride * ctx->y_scanlines &&
			     sinfo.size >= ctx->yuv_size);
		want_vk_ubwc = !is_ubwc && ubwc_env && !strcmp(ubwc_env, "1") &&
			       sinfo.is_dmabuf && sinfo.fd >= 0 &&
			       sinfo.modifier == DRM_FORMAT_MOD_LINEAR;
		if (want_vk_ubwc) {
			ret = enc_start_v4l2(ctx, 0, 1);
			if (ret)
				want_vk_ubwc = 0;
		}
		if (!want_vk_ubwc) {
			ret = enc_start_v4l2(ctx, direct_zc, is_ubwc);
			if (ret && direct_zc && !is_ubwc) {
				/* Fallback to MMAP if DMABUF mode was rejected. */
				direct_zc = 0;
				ret = enc_start_v4l2(ctx, 0, 0);
			}
		}
		if (ret)
			return ret;
	}

	/* Reap any completed frames first; block only when pipeline is full. */
	ret = enc_drain(ctx, 0);
	if (ret < 0)
		return ret;
	for (;;) {
		for (idx = 0; idx < ctx->out_count; idx++) {
			if (!ctx->out_busy[idx])
				break;
		}
		if (idx < ctx->out_count && ctx->inflight_count < VPU_ENC_MAX_INFLIGHT)
			break;
		ret = enc_drain(ctx, 1);
		if (ret < 0)
			return ret;
	}

	/* Apply dynamic runtime controls before queuing this frame. */
	if (ctx->bitrate_dirty && ctx->rc_mode != VA_RC_CQP) {
		ctx->bitrate = ctx->pending_bitrate;
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_BITRATE,
			       (int32_t)ctx->bitrate);
	}
	if (ctx->fps_dirty) {
		ctx->fps = ctx->pending_fps;
		(void)set_fps_parm(ctx->v4l2_fd, ctx->fps);
	}
	if (ctx->force_idr && ctx->frame_num > 0)
		(void)set_ctrl(ctx->v4l2_fd, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0);

	memset(&out_b, 0, sizeof(out_b));
	memset(&out_pl, 0, sizeof(out_pl));
	out_b.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	out_b.index = idx;
	out_b.length = 1;
	out_b.m.planes = &out_pl;
	out_b.timestamp.tv_sec = (time_t)(ctx->frame_num / (ctx->fps ? ctx->fps : 30));
	out_b.timestamp.tv_usec = (suseconds_t)((ctx->frame_num % (ctx->fps ? ctx->fps : 30)) *
						(1000000u / (ctx->fps ? ctx->fps : 30)));

	if (ctx->use_vk_ubwc) {
		out_b.memory = V4L2_MEMORY_MMAP;
		ret = vpu_vk_copy_nv12_to_ubwc(ctx->vk,
					       sinfo.serial, sinfo.fd,
					       ctx->width, ctx->height,
					       sinfo.pitch[0], sinfo.offset[1],
					       ctx->ubwc_exp_key[idx],
					       ctx->ubwc_exp_fd[idx],
					       ctx->width, ctx->height,
					       ctx->width, ctx->height);
		if (ret)
			return ret;
		out_pl.bytesused = ctx->yuv_size;
		ctx->zero_copy_count++;
	} else if (ctx->use_dmabuf && direct_zc) {
		out_b.memory = V4L2_MEMORY_DMABUF;
		out_pl.m.fd = sinfo.fd;
		out_pl.length = sinfo.size;
		out_pl.bytesused = ctx->use_ubwc ?
				   (sinfo.size >= ctx->yuv_size ? ctx->yuv_size : sinfo.size) :
				   ctx->yuv_size;
		ctx->zero_copy_count++;
	} else if (!ctx->use_dmabuf) {
		out_b.memory = V4L2_MEMORY_MMAP;
		ret = copy_surface_to_nv12(&sinfo, ctx->out_mmap[idx].ptr,
					   ctx->stride, ctx->y_scanlines,
					   ctx->width, ctx->height);
		if (ret)
			return ret;
		out_pl.bytesused = ctx->yuv_size;
		ctx->copy_count++;
	} else {
		/* Session opened in DMABUF mode but this frame has non-matching layout. */
		return -EINVAL;
	}

	if (xioctl(ctx->v4l2_fd, VIDIOC_QBUF, &out_b) < 0)
		return -errno;

	ctx->out_busy[idx] = 1;
	job = &ctx->jobs[ctx->job_tail];
	job->active = 1;
	job->out_idx = idx;
	job->src_surface = ctx->src_surface;
	job->coded_buf_id = coded_buf_id;
	job->coded = coded;
	job->out_done = 0;
	job->cap_done = 0;
	ctx->job_tail = (ctx->job_tail + 1u) % VPU_ENC_MAX_INFLIGHT;
	ctx->inflight_count++;
	ctx->frame_num++;

	/* Non-blocking drain to keep CAPTURE ring moving without stalling caller. */
	(void)enc_drain(ctx, 0);
	return 0;
}
