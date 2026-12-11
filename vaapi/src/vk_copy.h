// SPDX-License-Identifier: GPL-2.0-or-later

#ifndef VPU_VAAPI_VK_COPY_H
#define VPU_VAAPI_VK_COPY_H

#include <stddef.h>
#include <stdint.h>

struct vpu_vk_copy;
struct vpu_vk_job;

/* Create a Vulkan transfer engine capable of importing Linux DMA-BUFs.
 * Returns NULL when Vulkan or the required external-memory extensions are not
 * available. */
struct vpu_vk_copy *vpu_vk_copy_create(void);
void vpu_vk_copy_destroy(struct vpu_vk_copy *copy);
void vpu_vk_copy_shared_prepare(void);
struct vpu_vk_copy *vpu_vk_copy_shared_get(void);
int vpu_vk_copy_is_turnip(const struct vpu_vk_copy *copy);
int vpu_vk_copy_ubwc_nv12_supported(const struct vpu_vk_copy *copy);

/* Decompress a Qualcomm NV12_UBWC DMA-BUF into a linear NV12 DMA-BUF via
 * Turnip vkCmdCopyImage and wait for completion. */
int vpu_vk_copy_ubwc_nv12(struct vpu_vk_copy *copy,
			  uint64_t src_key, int src_fd,
			  unsigned int src_w, unsigned int src_h,
			  uint64_t dst_key, int dst_fd,
			  unsigned int dst_w, unsigned int dst_h,
			  unsigned int dst_pitch, unsigned int dst_uv_off,
			  unsigned int copy_w, unsigned int copy_h);

/* Compress a linear NV12 DMA-BUF into a Qualcomm NV12_UBWC DMA-BUF via
 * Turnip vkCmdCopyImage and wait for completion (for V4L2_PIX_FMT_QC08C
 * hardware encode). */
int vpu_vk_copy_nv12_to_ubwc(struct vpu_vk_copy *copy,
			     uint64_t src_key, int src_fd,
			     unsigned int src_w, unsigned int src_h,
			     unsigned int src_pitch, unsigned int src_uv_off,
			     uint64_t dst_key, int dst_fd,
			     unsigned int dst_w, unsigned int dst_h,
			     unsigned int copy_w, unsigned int copy_h);

/* Transfer the two visible NV12 ranges for the Book S 3840x2160 layout. */
int vpu_vk_copy_nv12_2160p(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size);

/* Copy @size bytes between DMA-BUFs and wait for the transfer to complete.
 * Imported buffer objects are cached by DMA-BUF identity, so the steady-state
 * path only records and submits a transfer command. */
int vpu_vk_copy_dmabuf(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size);

/* Asynchronous variant.  A submitted job owns its command buffer until the
 * caller observes completion and releases it. */
int vpu_vk_copy_submit(struct vpu_vk_copy *copy,
			uint64_t src_key, int src_fd, size_t src_size,
			uint64_t dst_key, int dst_fd, size_t dst_size,
			size_t size, struct vpu_vk_job **job);
/* Return 1 when complete, 0 when not ready, or a negative errno. */
int vpu_vk_copy_job_wait(struct vpu_vk_copy *copy,
			  struct vpu_vk_job *job, uint64_t timeout_ns);
void vpu_vk_copy_job_release(struct vpu_vk_job *job);
/* Drop a cached import after the caller has completed every job using it. */
void vpu_vk_copy_forget(struct vpu_vk_copy *copy, uint64_t key);

#endif
