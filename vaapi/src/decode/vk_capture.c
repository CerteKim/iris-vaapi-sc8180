// SPDX-License-Identifier: GPL-2.0-or-later
/* Lifecycle of the opt-in Vulkan DMA-BUF capture copies.
 *
 * A decoded frame is copied GPU-side into the surface's stable backing so the
 * exported buffer stays valid.  Copies are asynchronous: the pending ring
 * tracks each in-flight job until it completes, the surface is recycled and
 * its reservation fence signalled. */

#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "decode_internal.h"
#include "sc8180x_bringup.h"

static int
finish_vk_copy(struct vpu_decode_ctx *ctx, unsigned int index, int wait)
{
	typeof(ctx->pending_copies[0]) *pending = &ctx->pending_copies[index];
	struct vpu_surface *s;
	int ret, finish_ret = 0;

	if (!pending->used)
		return 0;
	ret = vpu_vk_copy_job_wait(ctx->vk_copy, pending->job,
				    wait ? UINT64_MAX : 0);
	if (ret <= 0)
		return ret;

	s = find_surface(ctx, pending->id);
	if (s && s->generation == pending->generation &&
	    s->fence_token == pending->fence_token) {
		finish_ret = surface_finish_write(ctx->session, s);
		s->initialized = 1;
		surfaces_mark_decoded(ctx, s);
	} else if (pending->fence_token) {
		/* The VA client should not destroy/recycle an in-flight target,
		 * but never leave its reservation fence permanently unsignalled if
		 * it does. */
		finish_ret = vpu_platform_session_signal_surface_fence(
			ctx->session, pending->fence_token);
	}
	ret = vpu_platform_session_requeue_index(ctx->session, pending->capture_index);
	if (!finish_ret && ret)
		finish_ret = ret;
	if (ctx->stats_enabled) {
		ctx->stats_vk_copy_ns += vpu_monotonic_ns() - pending->start_ns;
		ctx->stats_vk_copy_bytes += pending->bytes;
		ctx->stats_vk_copy_frames++;
	}
	vpu_vk_copy_job_release(pending->job);
	memset(pending, 0, sizeof(*pending));
	return finish_ret ? finish_ret : 1;
}

static int finish_submission(struct vpu_decode_ctx *ctx, int wait)
{
	if (!ctx->submitted.pending)
		return 0;
	struct pollfd p = { .fd = ctx->submitted.fd, .events = POLLIN };
	int ret;
	do {
		ret = poll(&p, 1, wait ? -1 : 0);
	} while (ret < 0 && errno == EINTR);
	if (ret < 0)
		return -errno;
	if (!ret)
		return -EAGAIN;
	if ((p.revents & (POLLERR | POLLNVAL)) || !(p.revents & POLLIN))
		return -EIO;
	struct vpu_surface *s = find_surface(ctx, ctx->submitted.id);
	if (s && s->generation == ctx->submitted.generation) {
		s->present_gpu_write = 0;
		s->initialized = s->own_layout = 1;
		surfaces_mark_decoded(ctx, s);
	}
	close(ctx->submitted.fd);
	ctx->submitted.pending = 0;
	return vpu_platform_session_requeue_index(ctx->session, ctx->submitted.index);
}

int
reap_vk_copies(struct vpu_decode_ctx *ctx, int wait_all)
{
	unsigned int i;
	int ret;

	ret = finish_submission(ctx, wait_all);
	if (ret && ret != -EAGAIN)
		return ret;
	if (!ctx->vk_copy)
		return 0;
	for (i = 0; i < ARRAY_SIZE(ctx->pending_copies); i++) {
		if (!ctx->pending_copies[i].used)
			continue;
		ret = finish_vk_copy(ctx, i, wait_all);
		if (ret < 0)
			return ret;
	}
	return 0;
}

void
forget_vk_capture_buffers(struct vpu_decode_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->vk_capture_keys); i++) {
		vpu_vk_copy_forget(ctx->vk_copy, ctx->vk_capture_keys[i]);
		vpu_gles_copy_forget(ctx->gles_copy, ctx->vk_capture_keys[i]);
	}
	ctx->vk_capture_generation = 0;
	memset(ctx->vk_capture_keys, 0, sizeof(ctx->vk_capture_keys));
}

int
finish_vk_surface(struct vpu_decode_ctx *ctx, VASurfaceID id, int wait)
{
	unsigned int i;

	if (ctx->submitted.pending && ctx->submitted.id == id)
		return finish_submission(ctx, wait);
	for (i = 0; i < ARRAY_SIZE(ctx->pending_copies); i++) {
		int ret;

		if (!ctx->pending_copies[i].used ||
		    ctx->pending_copies[i].id != id)
			continue;
		ret = finish_vk_copy(ctx, i, wait);
		if (ret < 0)
			return ret;
		if (!ret)
			return -EAGAIN;
	}
	return 0;
}

int
surface_vk_submit(struct vpu_decode_ctx *ctx, struct vpu_surface *s,
		  const struct vpu_decoded_frame *frame)
{
	unsigned int pitch, source_size;
	const int output2 = frame->output2_slot_id != 0;
	unsigned int key_index = output2 ? frame->output2_slot_id - 1 : frame->index;
	unsigned int slot;
	struct vpu_vk_job *job;
	int source_fd, ret, completed = 0;

	if ((!ctx->vk_copy && !(output2 && ctx->gles_copy)) || ctx->vk_copy_failed)
		return -ENOTSUP;
	if (key_index >= ARRAY_SIZE(ctx->vk_capture_keys))
		return -ERANGE;
	if (ctx->vk_capture_generation != frame->capture_generation) {
		ret = reap_vk_copies(ctx, 1);
		if (ret)
			return ret;
		forget_vk_capture_buffers(ctx);
		ctx->vk_capture_generation = frame->capture_generation;
	}
	if (!ctx->vk_capture_keys[key_index]) {
		ctx->vk_capture_keys[key_index] = __atomic_add_fetch(
			&g_buffer_serial, 1, __ATOMIC_RELAXED);
		if (output2)
			ctx->output2_vk_sources++;
	}
	ret = vpu_platform_session_export_frame(ctx->session, frame->index, &source_fd, &pitch,
			      &source_size);
	if (ret)
		return ret;
	/* Chrome imports stable surfaces before decode.  Legacy ANGLE does not
	 * reliably observe reservation fences attached after that import, so
	 * finish the GPU copy before returning a dequeued exported surface.  The
	 * decode-only path below remains fully asynchronous. */
	if (frame->ubwc_output) {
		uint64_t start = ctx->stats_enabled ? vpu_monotonic_ns() : 0;
		unsigned int dst_pitch = surface_pitch(s->sw, s->fourcc);
		unsigned int dst_uv_off = dst_pitch * ALIGN_TO(s->sh, 32);
		unsigned int copy_w = s->sw <= frame->width ? s->sw : frame->width;
		unsigned int copy_h = s->sh <= frame->height ? s->sh : frame->height;

		if (!ctx->vk_copy || !vpu_vk_copy_ubwc_nv12_supported(ctx->vk_copy) ||
		    s->fourcc != VPU_PIXEL_FORMAT_NV12 || !s->present_gpu_write ||
		    copy_w < 2 || copy_h < 2) {
			fprintf(stderr, "vpu-vaapi: UBWC layout %ux%u, VA %ux%u format=%#x gpu=%d\n",
				frame->width, frame->height, s->sw, s->sh,
				s->fourcc, s->present_gpu_write);
			ret = -EINVAL;
			goto out;
		}
		ret = vpu_vk_copy_ubwc_nv12(ctx->vk_copy,
					    ctx->vk_capture_keys[key_index], source_fd,
					    frame->width, frame->height,
					    s->backing_serial, s->bfd,
					    s->sw, s->sh, dst_pitch, dst_uv_off,
					    copy_w, copy_h);
		if (!ret)
			ret = surface_finish_write(ctx->session, s);
		if (!ret) {
			s->initialized = 1;
			s->own_layout = 1;
			if (ctx->stats_enabled) {
				ctx->stats_vk_copy_ns += vpu_monotonic_ns() - start;
				ctx->stats_vk_copy_bytes += (size_t)copy_w * copy_h * 3 / 2;
				ctx->stats_vk_copy_frames++;
			}
			completed = 1;
		}
		goto out;
	}
	if (output2) {
		uint64_t start = ctx->stats_enabled ? vpu_monotonic_ns() : 0;

		if (pitch != 3840 || frame->width != 3840 ||
		    frame->height < 2160 || ALIGN_TO(frame->height, 32) != 2176 ||
		    s->sw != 3840 || s->sh < 2160 || ALIGN_TO(s->sh, 32) != 2176 ||
		    s->fourcc != VPU_PIXEL_FORMAT_NV12 || !s->present_gpu_write ||
		    source_size != 12533760u) {
			fprintf(stderr, "vpu-vaapi: OUTPUT2 layout %ux%u pitch=%u size=%u, VA %ux%u format=%#x\n",
				frame->width, frame->height, pitch, source_size,
				s->sw, s->sh, s->fourcc);
			ret = -EINVAL;
			goto out;
		}
		ret = finish_submission(ctx, 1);
		if (ret)
			goto out;
		if (ctx->gles_copy)
			ret = vpu_gles_copy_nv12(ctx->gles_copy, ctx->vk_capture_keys[key_index],
						source_fd, s->backing_serial, s->bfd);
		else
			ret = vpu_vk_copy_nv12_2160p(ctx->vk_copy, ctx->vk_capture_keys[key_index],
						    source_fd, source_size,
						    s->backing_serial, s->bfd, s->bsize);
		if (!ret && ctx->gles_copy && vpu_gles_submit_enabled()) {
			int fd = vpu_gles_take_fence(ctx->gles_copy);
			if (fd >= 0) {
				ctx->submitted.fd = fd;
				ctx->submitted.index = frame->index;
				ctx->submitted.id = s->id;
				ctx->submitted.generation = s->generation;
				ctx->submitted.pending = 1;
				ctx->gpu_submissions++;
				if (ctx->stats_enabled) {
					ctx->stats_vk_copy_ns += vpu_monotonic_ns() - start;
					ctx->stats_vk_copy_frames++;
					ctx->stats_vk_copy_bytes += 3840u * 3240u;
				}
				goto out;
			}
			s->present_gpu_write = 0;
		} else if (!ret)
			ret = surface_finish_write(ctx->session, s);
		if (!ret) {
			s->initialized = 1;
			s->own_layout = 1;
			if (ctx->stats_enabled) {
				ctx->stats_vk_copy_ns += vpu_monotonic_ns() - start;
				ctx->stats_vk_copy_bytes += 3840u * (2160u + 1080u);
				ctx->stats_vk_copy_frames++;
			}
			completed = 1;
		}
		goto out;
	}
	if (s->exported) {
		uint64_t start = ctx->stats_enabled ? vpu_monotonic_ns() : 0;

		ret = vpu_vk_copy_dmabuf(ctx->vk_copy,
					  ctx->vk_capture_keys[frame->index],
					  source_fd, source_size,
					  s->backing_serial, s->bfd, s->bsize,
					  frame->bytesused);
		if (!ret)
			ret = surface_finish_write(ctx->session, s);
		if (!ret) {
			if (ctx->stats_enabled) {
				ctx->stats_vk_copy_ns += vpu_monotonic_ns() - start;
				ctx->stats_vk_copy_bytes += frame->bytesused;
				ctx->stats_vk_copy_frames++;
			}
			completed = 1;
		}
		goto out;
	}
	for (slot = 0; slot < ARRAY_SIZE(ctx->pending_copies); slot++)
		if (!ctx->pending_copies[slot].used)
			break;
	if (slot == ARRAY_SIZE(ctx->pending_copies)) {
		ret = reap_vk_copies(ctx, 0);
		if (ret)
			goto out;
		for (slot = 0; slot < ARRAY_SIZE(ctx->pending_copies); slot++)
			if (!ctx->pending_copies[slot].used)
				break;
	}
	if (slot == ARRAY_SIZE(ctx->pending_copies)) {
		/* V4L2 currently has at most 20 CAPTURE buffers, so this is only
		 * a defensive pressure valve. */
		ret = finish_vk_copy(ctx, 0, 1);
		if (ret < 0)
			goto out;
		slot = 0;
	}

	ret = vpu_vk_copy_submit(ctx->vk_copy,
				 ctx->vk_capture_keys[frame->index],
				 source_fd, source_size,
				 s->backing_serial, s->bfd, s->bsize,
				 frame->bytesused, &job);
	if (!ret) {
		ctx->pending_copies[slot].job = job;
		ctx->pending_copies[slot].id = s->id;
		ctx->pending_copies[slot].generation = s->generation;
		ctx->pending_copies[slot].fence_token = s->fence_token;
		ctx->pending_copies[slot].start_ns = vpu_monotonic_ns();
		ctx->pending_copies[slot].bytes = frame->bytesused;
		ctx->pending_copies[slot].capture_index = frame->index;
		ctx->pending_copies[slot].used = 1;
	}
out:
	close(source_fd);
	if (ret) {
		if (output2) {
			fprintf(stderr, "vpu-vaapi: %s GPU transfer failed: %s\n",
				frame->ubwc_output ? "UBWC" : "OUTPUT2",
				strerror(-ret));
			return ret;
		}
		ctx->stats_vk_copy_fallbacks++;
		if (!ctx->vk_copy_failed)
			fprintf(stderr,
				"vpu-vaapi: Vulkan DMA-BUF copy failed (%s); using CPU copy\n",
				strerror(-ret));
		ctx->vk_copy_failed = 1;
		return ret;
	}
	return completed ? 1 : 0;
}

void
finish_pending_writes(struct vpu_decode_ctx *ctx)
{
	int i;

	if (!ctx->surfs || !ctx->dec_open)
		return;
	(void)reap_vk_copies(ctx, 1);
	for (i = 0; i < ctx->surfs->n; i++) {
		struct vpu_surface *s = &ctx->surfs->s[i];

		if (s->owner == ctx && (s->write_started || s->fence_token))
			(vpu_sc8180x_present()?surface_cancel_write(ctx->session,s):surface_finish_write(ctx->session,s));
	}
}
