// SPDX-License-Identifier: GPL-2.0-or-later
/* Exercise reference ownership and strided surface copies without a VPU. */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "../src/decode/decode_internal.h"

static int uhd_layout; /* 0=720p, 1=4K NV12, 2=4K P010, 3=1440p NV12 */

void vpu_platform_session_capture_layout(const struct vpu_platform_session *session,
	unsigned int *pitch, unsigned int *width, unsigned int *height)
{
	if (uhd_layout == 3) {
		*width = 2560;
		*pitch = 2560;
		*height = 1440;
		return;
	}
	*width = uhd_layout ? 3840 : 1280;
	*pitch = uhd_layout == 2 ? 7680 : *width;
	*height = uhd_layout ? 2176 : 736;
}

int vpu_platform_session_signal_surface_fence(struct vpu_platform_session *session,
	uint64_t token)
{
	return 0;
}

int vpu_platform_session_cancel_surface_fence(struct vpu_platform_session *session,
	uint64_t token)
{
	return 0;
}

int main(void)
{
	struct vpu_surfaces surfaces = {0};
	struct vpu_decode_ctx old = { .codec = VPU_CODEC_VP9,
		.dec_started = 1, .dec_open = 1, .width = 1280, .height = 720,
		.pixel_format = VPU_PIXEL_FORMAT_NV12, .surfs = &surfaces };
	struct vpu_decode_ctx next = { .codec = VPU_CODEC_VP9,
		.width = 640, .height = 360, .pixel_format = VPU_PIXEL_FORMAT_NV12,
		.surfs = &surfaces };
	VADecPictureParameterBufferVP9 pic = {0};
	unsigned int pitch, width, height;
	size_t src_size = 1280 * 736 * 3 / 2;
	size_t dst_size = 640 * 384 * 3 / 2;
	uint8_t *src = malloc(src_size), *dst = malloc(dst_size + 16);
	struct vpu_surface target = { .sw = 640, .sh = 360,
		.fourcc = VPU_PIXEL_FORMAT_NV12, .owner = &old,
		.bsize = dst_size, .bmap = dst };

	assert(src && dst);
	surfaces.n = 2;
	surfaces.s[0].id = 10;
	surfaces.s[1].id = 11;
	surfaces.s[0].owner = surfaces.s[1].owner = &old;
	pic.reference_frames[0] = 10;
	pic.reference_frames[1] = 11;
	pic.pic_fields.bits.frame_type = 1;
	pic.pic_fields.bits.golden_ref_frame = 1;
	assert(vpu_decode_vp9_predecessor(&next, &pic) == &old);
	/* Never continue from mixed owners, absent references, or a keyframe. */
	surfaces.s[1].owner = &next;
	assert(!vpu_decode_vp9_predecessor(&next, &pic));
	surfaces.s[1].owner = &old;
	pic.reference_frames[1] = VA_INVALID_SURFACE;
	assert(!vpu_decode_vp9_predecessor(&next, &pic));
	pic.reference_frames[1] = 11;
	pic.pic_fields.bits.frame_type = 0;
	assert(!vpu_decode_vp9_predecessor(&next, &pic));
	pic.pic_fields.bits.frame_type = 1;
	next.dec_open = 1;
	assert(!vpu_decode_vp9_predecessor(&next, &pic));
	next.dec_open = 0;
	old.eos_sent = 1;
	assert(!vpu_decode_retain_vp9(&old));
	old.eos_sent = 0;
	surfaces.n = 0;
	assert(!vpu_decode_retain_vp9(&old));

	/* Distinct row patterns expose both luma stride and UV offset errors. */
	for (unsigned int y = 0; y < 736 * 3 / 2; y++)
		memset(src + y * 1280, y % 251, 1280);
	memset(dst, 0xa5, dst_size + 16);
	target.bfd = open("/dev/null", O_RDWR);
	assert(target.bfd >= 0);
	assert(surface_copy(&old, &target, src, src_size, false) == 0);
	surface_layout(&target, &pitch, &width, &height);
	assert(pitch == 640 && width == 640 && height == 384);
	for (unsigned int y = 0; y < 360; y++)
		assert(!memcmp(dst + y * 640, src + y * 1280, 640));
	for (unsigned int y = 0; y < 180; y++)
		assert(!memcmp(dst + 640 * 384 + y * 640,
			src + 1280 * 736 + y * 1280, 640));
	for (size_t i = dst_size; i < dst_size + 16; i++)
		assert(dst[i] == 0xa5);
	assert(surface_copy(&old, &target, src, 1280 * 736, false) == -EINVAL);
	/* A smaller VA target can receive a late 4K VP9 picture. */
	uhd_layout = 1;
	free(src);
	src_size = 3840u * 2176 * 3 / 2;
	src = malloc(src_size);
	assert(src);
	for (size_t i = 0; i < src_size; i++)
		src[i] = (i ^ (i >> 12)) | 1;
	assert(surface_copy(&old, &target, src, src_size - 1, true) == -EINVAL);
	assert(surface_copy(&old, &target, src, src_size, true) == 0);
	for (unsigned int row = 0; row < 384 + 192; row++) {
		const uint8_t *expected = NULL;
		if (row < 360)
			expected = src + row * 3840;
		else if (row >= 384 && row < 384 + 180)
			expected = src + (2176 + row - 384) * 3840;
		for (unsigned int col = 0; col < 640; col++)
			assert(dst[row * 640 + col] == (expected ? expected[col] : 0));
	}
	for (size_t i = dst_size; i < dst_size + 16; i++)
		assert(dst[i] == 0xa5);
	close(target.bfd);
	free(src);
	free(dst);

	/* Exercise parallel 4K P010 OUTPUT2 copy, including zeroed padding rows. */
	{
		struct vpu_surfaces mt_surfs = {0};
		struct vpu_decode_ctx hevc = { .codec = VPU_CODEC_HEVC,
			.dec_started = 1, .dec_open = 1, .width = 3840, .height = 2160,
			.pixel_format = VPU_PIXEL_FORMAT_P010, .surfs = &mt_surfs };
		size_t p010_size = 7680u * 2176 * 3 / 2;
		uint8_t *p010_src = malloc(p010_size);
		uint8_t *p010_dst = malloc(p010_size + 16);
		struct vpu_surface p010_target = { .sw = 3840, .sh = 2160,
			.fourcc = VPU_PIXEL_FORMAT_P010, .owner = &hevc,
			.bsize = p010_size, .bmap = p010_dst };

		pthread_mutex_init(&mt_surfs.owner_mutex, NULL);
		assert(p010_src && p010_dst);
		uhd_layout = 2;
		p010_target.bfd = open("/dev/null", O_RDWR);
		assert(p010_target.bfd >= 0);
		for (size_t i = 0; i < p010_size; i++)
			p010_src[i] = (uint8_t)((i * 31u) ^ (i >> 11) ^ 0x5au);
		memset(p010_dst, 0xa5, p010_size + 16);
		assert(surface_copy(&hevc, &p010_target, p010_src, p010_size, true) == 0);
		assert(memcmp(p010_dst, p010_src, 7680u * 2160) == 0);
		for (size_t i = 7680u * 2160; i < 7680u * 2176; i++)
			assert(p010_dst[i] == 0);
		assert(memcmp(p010_dst + 7680u * 2176, p010_src + 7680u * 2176, 7680u * 1080) == 0);
		for (size_t i = 7680u * (2176 + 1080); i < p010_size; i++)
			assert(p010_dst[i] == 0);
		for (size_t i = p010_size; i < p010_size + 16; i++)
			assert(p010_dst[i] == 0xa5);
		close(p010_target.bfd);
		surfaces_copy_pool_destroy(&mt_surfs);
		pthread_mutex_destroy(&mt_surfs.owner_mutex);
		free(p010_src);
		free(p010_dst);
	}
	/* Exercise generalized 1440p H.264 NV12 OUTPUT2 copy. */
	{
		struct vpu_surfaces qhd_surfs = {0};
		struct vpu_decode_ctx avc = { .codec = VPU_CODEC_H264,
			.dec_started = 1, .dec_open = 1, .width = 2560, .height = 1440,
			.pixel_format = VPU_PIXEL_FORMAT_NV12, .surfs = &qhd_surfs };
		size_t qhd_size = 2560u * 1440 * 3 / 2;
		uint8_t *qhd_src = malloc(qhd_size);
		uint8_t *qhd_dst = malloc(qhd_size + 16);
		struct vpu_surface qhd_target = { .sw = 2560, .sh = 1440,
			.fourcc = VPU_PIXEL_FORMAT_NV12, .owner = &avc,
			.bsize = qhd_size, .bmap = qhd_dst };

		pthread_mutex_init(&qhd_surfs.owner_mutex, NULL);
		assert(qhd_src && qhd_dst);
		uhd_layout = 3;
		qhd_target.bfd = open("/dev/null", O_RDWR);
		assert(qhd_target.bfd >= 0);
		for (size_t i = 0; i < qhd_size; i++)
			qhd_src[i] = (uint8_t)((i * 17u) ^ (i >> 9) ^ 0x3cu);
		memset(qhd_dst, 0x5a, qhd_size + 16);
		assert(surface_copy(&avc, &qhd_target, qhd_src, qhd_size - 1, true) == -EINVAL);
		assert(surface_copy(&avc, &qhd_target, qhd_src, qhd_size, true) == 0);
		assert(memcmp(qhd_dst, qhd_src, qhd_size) == 0);
		for (size_t i = qhd_size; i < qhd_size + 16; i++)
			assert(qhd_dst[i] == 0x5a);
		close(qhd_target.bfd);
		surfaces_copy_pool_destroy(&qhd_surfs);
		pthread_mutex_destroy(&qhd_surfs.owner_mutex);
		free(qhd_src);
		free(qhd_dst);
	}
	puts("VP9 reference continuation and rectangular copy: ok");
	return 0;
}
