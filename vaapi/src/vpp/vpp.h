// SPDX-License-Identifier: GPL-2.0-or-later
/* Hardware VAEntrypointVideoProc (VPP) backend using Adreno FD680 GLES3
 * (zero-copy DMA-BUF CSC RGB/BGRA <-> NV12 + bilinear scaling & crop). */

#ifndef VPU_VAAPI_VPP_H
#define VPU_VAAPI_VPP_H

#include <stddef.h>
#include <stdint.h>
#include <va/va.h>
#include <va/va_vpp.h>

#include "decode/decode.h"

struct vpu_vpp_ctx;

struct vpu_vpp_ctx *vpu_vpp_create(int render_fd, struct vpu_surfaces *surfs);
void vpu_vpp_destroy(struct vpu_vpp_ctx *ctx);

int vpu_vpp_begin(struct vpu_vpp_ctx *ctx, VASurfaceID dst_surface);
int vpu_vpp_render(struct vpu_vpp_ctx *ctx, VABufferType type,
		   const void *data, size_t size);
int vpu_vpp_end(struct vpu_vpp_ctx *ctx);
void vpu_vpp_forget(uint64_t serial);

#endif
