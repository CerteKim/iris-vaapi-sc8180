// SPDX-License-Identifier: GPL-2.0-or-later
/* V4L2 M2M hardware encoder backend for VA-API (H.264 / HEVC, zero-copy DMA-BUF). */

#ifndef VPU_VAAPI_ENCODE_H
#define VPU_VAAPI_ENCODE_H

#include <stddef.h>
#include <stdint.h>
#include <va/va.h>

#include "decode/decode.h"

struct vpu_encode_ctx;

struct vpu_coded_buf {
	VACodedBufferSegment seg;
	uint8_t *payload;
	size_t cap;
	struct vpu_encode_ctx *held_ctx;
	int held_cap_idx;
};

/* Returns 1 if a Qualcomm Iris V4L2 M2M encoder (/dev/video*) is present. */
int vpu_encode_available(void);
int vpu_encode_profile_supported(VAProfile profile);

struct vpu_encode_ctx *vpu_encode_create(VAProfile profile, uint32_t rc_mode,
					 unsigned int width, unsigned int height,
					 struct vpu_surfaces *surfs);
void vpu_encode_destroy(struct vpu_encode_ctx *ctx);

int vpu_encode_begin(struct vpu_encode_ctx *ctx, VASurfaceID src_surface);
int vpu_encode_render(struct vpu_encode_ctx *ctx, VABufferType type,
		      const void *data, size_t size, unsigned int elements);
int vpu_encode_end(struct vpu_encode_ctx *ctx, VABufferID coded_buf_id,
		   struct vpu_coded_buf *coded);
int vpu_encode_sync_surface(struct vpu_encode_ctx *ctx, VASurfaceID surface);
int vpu_encode_sync_coded_buf(struct vpu_encode_ctx *ctx, VABufferID coded_buf_id);
void vpu_encode_release_coded_buf(struct vpu_coded_buf *coded);
VABufferID vpu_encode_coded_buf_id(const struct vpu_encode_ctx *ctx);

#endif
