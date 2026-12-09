// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef VPU_GLES_COPY_H
#define VPU_GLES_COPY_H
#include <stdint.h>

struct vpu_gles_copy;
void vpu_gles_copy_prepare(int render_fd);
struct vpu_gles_copy *vpu_gles_copy_take(int render_fd);
void vpu_gles_copy_return(struct vpu_gles_copy *copy);
int vpu_gles_copy_nv12(struct vpu_gles_copy *copy, uint64_t input_key, int input_fd,
		       uint64_t output_key, int output_fd);
int vpu_gles_submit_enabled(void);
int vpu_gles_take_fence(struct vpu_gles_copy *copy);
void vpu_gles_copy_forget(struct vpu_gles_copy *copy, uint64_t key);

#endif
