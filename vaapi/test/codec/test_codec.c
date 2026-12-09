// SPDX-License-Identifier: GPL-2.0-or-later

#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "codec/codec.h"

static void test_registry(void)
{
	enum vpu_codec_id id;
	enum vpu_pixel_format format;

	assert(vpu_codec_profile_count() == 8);
	assert(vpu_codec_profile_info(VAProfileVP8Version0_3, &id, &format,
				       NULL) == 0);
	assert(id == VPU_CODEC_VP8 && format == VPU_PIXEL_FORMAT_NV12);
	assert(vpu_codec_profile_info(VAProfileH264High, &id, &format,
				       NULL) == 0);
	assert(id == VPU_CODEC_H264 && format == VPU_PIXEL_FORMAT_NV12);
	assert(vpu_codec_profile_info(VAProfileHEVCMain10, &id, &format,
				       NULL) == 0);
	assert(id == VPU_CODEC_HEVC && format == VPU_PIXEL_FORMAT_P010);
	assert(vpu_codec_profile_info(VAProfileVP9Profile2, &id, &format,
				       NULL) == 0);
	assert(id == VPU_CODEC_VP9 && format == VPU_PIXEL_FORMAT_P010);
	assert(vpu_codec_profile_info(VAProfileNone, NULL, NULL, NULL) ==
	       -ENOTSUP);
}

static void test_vp9(void)
{
	static const uint8_t key_frame[] = { 0x82, 0x00, 0x00 };
	struct vpu_codec_access_unit unit;
	struct vpu_codec *codec;
	uint8_t release[2];
	size_t release_size = 0;

	codec = vpu_codec_create(VAProfileVP9Profile0, 320, 240);
	assert(codec);
	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VASliceDataBufferType, key_frame,
				 sizeof(key_frame), 1) == 0);
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(unit.size == sizeof(key_frame));
	assert(!memcmp(unit.data, key_frame, sizeof(key_frame)));
	assert(unit.random_access);
	assert(vpu_codec_build_release_access_unit(codec, release,
						    &release_size) == 0);
	assert(release_size == 1);
	vpu_codec_finish_picture(codec);
	vpu_codec_destroy(codec);
}

static void test_h264_dispatch(void)
{
	VAPictureParameterBufferH264 picture;
	struct vpu_codec *codec;

	memset(&picture, 0, sizeof(picture));
	picture.seq_fields.bits.chroma_format_idc = 1;
	picture.seq_fields.bits.frame_mbs_only_flag = 1;
	picture.picture_width_in_mbs_minus1 = 19;
	picture.picture_height_in_mbs_minus1 = 14;
	codec = vpu_codec_create(VAProfileH264High, 320, 240);
	assert(codec);
	assert(vpu_codec_render(codec, VAPictureParameterBufferType, &picture,
				 sizeof(picture) - 1, 1) == -EINVAL);
	assert(vpu_codec_render(codec, VAPictureParameterBufferType, &picture,
				 sizeof(picture), 1) == 0);
	vpu_codec_destroy(codec);
}

static void render_hevc_picture(struct vpu_codec *codec,
				const VAPictureParameterBufferHEVC *picture,
				const uint8_t *irap, size_t irap_size)
{
	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VAPictureParameterBufferType, picture,
				 sizeof(*picture), 1) == 0);
	assert(vpu_codec_render(codec, VASliceDataBufferType, irap,
				 irap_size, 1) == 0);
}

static void test_hevc_access_unit(void)
{
	static const uint8_t irap[] = { 0, 0, 1, 0x26, 0x01, 0x80 };
	VAPictureParameterBufferHEVC picture;
	struct vpu_codec_access_unit unit;
	struct vpu_codec *codec;

	memset(&picture, 0, sizeof(picture));
	picture.pic_width_in_luma_samples = 320;
	picture.pic_height_in_luma_samples = 240;
	picture.pic_fields.bits.chroma_format_idc = 1;
	codec = vpu_codec_create(VAProfileHEVCMain, 320, 240);
	assert(codec);

	/* The first access unit establishes the parameter sets. */
	render_hevc_picture(codec, &picture, irap, sizeof(irap));
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(unit.size > sizeof(irap));
	assert(unit.random_access);
	assert(unit.new_sequence);

	/* Identical parameters must not be mistaken for a new sequence. */
	vpu_codec_finish_picture(codec);
	render_hevc_picture(codec, &picture, irap, sizeof(irap));
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(!unit.new_sequence);

	/* A parameter-set change is a genuine boundary signal. */
	picture.pic_width_in_luma_samples = 640;
	vpu_codec_finish_picture(codec);
	render_hevc_picture(codec, &picture, irap, sizeof(irap));
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(unit.new_sequence);

	vpu_codec_destroy(codec);
}

static void test_vp8(void)
{
	/* Keyframe: bit0=0, show_frame=1 (bit4=1), start code 9d 01 2a at bytes 3..5 */
	static const uint8_t key_frame[] = {
		0x10, 0x00, 0x00, 0x9d, 0x01, 0x2a, 0x40, 0x01, 0xf0, 0x00, 0xaa
	};
	/* Interframe: bit0=1, show_frame=1 */
	static const uint8_t inter_frame[] = { 0x11, 0x00, 0x00, 0xbb };
	/* Invisible altref: bit0=1, show_frame=0 */
	static const uint8_t altref_frame[] = { 0x01, 0x00, 0x00, 0xcc };
	static const uint8_t bad_key[] = {
		0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x01, 0xf0, 0x00
	};
	struct vpu_codec_access_unit unit;
	struct vpu_codec *codec;

	codec = vpu_codec_create(VAProfileVP8Version0_3, 320, 240);
	assert(codec);

	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VASliceDataBufferType, key_frame,
				 sizeof(key_frame), 1) == 0);
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(unit.size == sizeof(key_frame));
	assert(unit.random_access && !unit.non_display);
	vpu_codec_finish_picture(codec);

	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VASliceDataBufferType, inter_frame,
				 sizeof(inter_frame), 1) == 0);
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(!unit.random_access && !unit.non_display);
	vpu_codec_finish_picture(codec);

	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VASliceDataBufferType, altref_frame,
				 sizeof(altref_frame), 1) == 0);
	assert(vpu_codec_build_access_unit(codec, &unit) == 0);
	assert(!unit.random_access && unit.non_display);
	vpu_codec_finish_picture(codec);

	vpu_codec_begin_picture(codec);
	assert(vpu_codec_render(codec, VASliceDataBufferType, bad_key,
				 sizeof(bad_key), 1) == 0);
	assert(vpu_codec_build_access_unit(codec, &unit) == -EINVAL);
	vpu_codec_finish_picture(codec);

	/* FFmpeg-style stripped keyframe (slice_data_offset == 0): must
	 * reconstruct exact RFC 6386 10-byte uncompressed data chunk. */
	{
		VAPictureParameterBufferVP8 pic = {0};
		VASliceParameterBufferVP8 slc = {0};
		static const uint8_t expected_hdr[10] = {
			0xf0, 0x84, 0x02, 0x9d, 0x01, 0x2a, 0x80, 0x07, 0x38, 0x04
		};
		uint8_t *payload = calloc(1, 11216);

		assert(payload);
		payload[0] = 0x05;
		pic.frame_width = 1920;
		pic.frame_height = 1080;
		pic.pic_fields.bits.key_frame = 0;
		pic.pic_fields.bits.version = 0;
		slc.slice_data_size = 11216;
		slc.slice_data_offset = 0;
		slc.macroblock_offset = 1093;
		slc.num_of_partitions = 2;
		slc.partition_size[0] = 5022;
		slc.partition_size[1] = 6057;
		vpu_codec_begin_picture(codec);
		assert(vpu_codec_render(codec, VAPictureParameterBufferType,
					 &pic, sizeof(pic), 1) == 0);
		assert(vpu_codec_render(codec, VASliceParameterBufferType,
					 &slc, sizeof(slc), 1) == 0);
		assert(vpu_codec_render(codec, VASliceDataBufferType,
					 payload, 11216, 1) == 0);
		assert(vpu_codec_build_access_unit(codec, &unit) == 0);
		assert(unit.size == 11226);
		assert(unit.random_access && !unit.non_display);
		assert(memcmp(unit.data, expected_hdr, 10) == 0);
		assert(unit.data[10] == 0x05);
		vpu_codec_finish_picture(codec);
		free(payload);
	}

	vpu_codec_destroy(codec);
}

int main(void)
{
	test_registry();
	test_vp8();
	test_vp9();
	test_h264_dispatch();
	test_hevc_access_unit();
	puts("codec abstraction: ok");
	return 0;
}
