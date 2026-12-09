// SPDX-License-Identifier: GPL-2.0-or-later

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "codec/codec_internal.h"
#include "h264_params.h"
#include "sc8180x_bringup.h"

#define H264_MAX_SLICES 128

struct h264_codec {
	VAProfile profile;
	unsigned int width;
	unsigned int height;
	VAPictureParameterBufferH264 picture;
	VAIQMatrixBufferH264 iq_matrix;
	int have_picture;
	int have_iq_matrix;
	VASliceParameterBufferH264 slices[H264_MAX_SLICES];
	unsigned int slice_count;
	int refs_l0;
	int refs_l1;
	uint8_t *slice_data;
	size_t slice_length;
	size_t slice_capacity;
	uint8_t *access_unit;
	size_t access_unit_capacity;
	uint8_t last_sps[256];
	int last_sps_length;
	uint8_t last_pps[4096];
	int last_pps_length;
	int pps_refs_l0;
	int pps_refs_l1;
	int cur_field_pic;
	int last_field_pic;
	int sc_have_poc;
	int32_t sc_last_poc;
};

static int h264_supports_profile(VAProfile profile)
{
	return profile == VAProfileH264ConstrainedBaseline ||
	       profile == VAProfileH264Main || profile == VAProfileH264High;
}

static enum vpu_pixel_format h264_pixel_format(VAProfile profile)
{
	return VPU_PIXEL_FORMAT_NV12;
}

static void h264_reset_session(void *private)
{
	struct h264_codec *codec = private;

	codec->last_sps_length = 0;
	codec->last_pps_length = 0;
	codec->pps_refs_l0 = -1;
	codec->pps_refs_l1 = -1;
	codec->sc_have_poc = 0;
}

static void h264_begin_picture(void *private)
{
	struct h264_codec *codec = private;

	codec->have_picture = 0;
	codec->slice_length = 0;
	codec->slice_count = 0;
	codec->refs_l0 = 0;
	codec->refs_l1 = 0;
}

static void *h264_create(VAProfile profile, unsigned int width,
			 unsigned int height)
{
	struct h264_codec *codec = calloc(1, sizeof(*codec));

	if (!codec)
		return NULL;
	codec->profile = profile;
	codec->width = width;
	codec->height = height;
	h264_reset_session(codec);
	h264_begin_picture(codec);
	return codec;
}

static void h264_destroy(void *private)
{
	struct h264_codec *codec = private;

	free(codec->slice_data);
	free(codec->access_unit);
	free(codec);
}

static void h264_reconfigure(void *private, unsigned int width,
			     unsigned int height)
{
	struct h264_codec *codec = private;

	codec->width = width;
	codec->height = height;
}

static void h264_finish_picture(void *private)
{
	struct h264_codec *codec = private;

	codec->slice_length = 0;
	codec->have_picture = 0;
	codec->last_field_pic = codec->cur_field_pic;
}

static int h264_field_state(void *private)
{
	struct h264_codec *codec = private;

	return (codec->cur_field_pic ? 1 : 0) |
	       (codec->last_field_pic ? 2 : 0);
}

static int h264_render(void *private, VABufferType type, const void *data,
		       size_t size, unsigned int elements)
{
	struct h264_codec *codec = private;
	unsigned int i;

	switch (type) {
	case VAPictureParameterBufferType:
		if (size < sizeof(codec->picture))
			return -EINVAL;
		memcpy(&codec->picture, data, sizeof(codec->picture));
		codec->cur_field_pic =
			codec->picture.pic_fields.bits.field_pic_flag;
		codec->have_picture = 1;
		return 0;
	case VASliceParameterBufferType:
		if (elements > H264_MAX_SLICES - codec->slice_count ||
		    size < sizeof(codec->slices[0]) * elements)
			return -EINVAL;
		for (i = 0; i < elements; i++) {
			const VASliceParameterBufferH264 *slice =
				(const VASliceParameterBufferH264 *)data + i;

			if (slice->num_ref_idx_l0_active_minus1 > codec->refs_l0)
				codec->refs_l0 =
					slice->num_ref_idx_l0_active_minus1;
			if (slice->num_ref_idx_l1_active_minus1 > codec->refs_l1)
				codec->refs_l1 =
					slice->num_ref_idx_l1_active_minus1;
			memcpy(&codec->slices[codec->slice_count++], slice,
			       sizeof(*slice));
		}
		return 0;
	case VASliceDataBufferType:
		return vpu_codec_append(&codec->slice_data,
			&codec->slice_length, &codec->slice_capacity,
			data, size, 1);
	case VAIQMatrixBufferType:
		if (size < sizeof(codec->iq_matrix))
			return -EINVAL;
		memcpy(&codec->iq_matrix, data, sizeof(codec->iq_matrix));
		codec->have_iq_matrix = 1;
		return 0;
	default:
		return 0;
	}
}

static int h264_is_intra_only(const struct h264_codec *codec)
{
	if (!codec->slice_count)
		return 0;
	for (unsigned int i = 0; i < codec->slice_count; i++)
		if (codec->slices[i].slice_type % 5 != 2)
			return 0;
	return 1;
}

static int h264_random_access(const struct h264_codec *codec)
{
	size_t offset = 0;

	while (offset + 3 < codec->slice_length) {
		int prefix = 0;
		size_t pos = vpu_codec_find_start_code(codec->slice_data,
						       codec->slice_length,
						       offset, &prefix);

		if (!prefix)
			break;
		offset = pos + prefix;
		if (offset < codec->slice_length &&
		    (codec->slice_data[offset] & 0x1f) == 5)
			return 1;
	}
	return 0;
}

static int h264_update_pps_defaults(struct h264_codec *codec)
{
	size_t offset = 0;
	unsigned int slice_index = 0;
 int inferred_l0=-1,inferred_l1=-1;

	while (offset + 3 < codec->slice_length) {
		int prefix = 0;
		size_t pos = vpu_codec_find_start_code(codec->slice_data,
						       codec->slice_length,
						       offset, &prefix);
		size_t start;
		size_t end;
		int mask;
  unsigned int parsed_mb,parsed_type;
		const VASliceParameterBufferH264 *slice;

		if (!prefix)
			break;
		start = pos + prefix;
		end = vpu_codec_find_start_code(codec->slice_data,
						codec->slice_length,
						start, NULL);
		if (end <= start || (codec->slice_data[start] & 0x1f) < 1 ||
		    (codec->slice_data[start] & 0x1f) > 5) {
			if (vpu_sc8180x_flexible() && end > start &&
			    ((codec->slice_data[start] & 0x1f) == 7 ||
			     (codec->slice_data[start] & 0x1f) == 8))
				return -ENOTSUP;
			offset = end;
			continue;
		}
		if (slice_index >= codec->slice_count)
			return -EINVAL;
		slice = &codec->slices[slice_index++];
		mask = h264_slice_default_ref_mask_info(codec->slice_data + start,
   end-start,&codec->picture,&parsed_mb,&parsed_type);
		if (mask < 0)
			return mask;
  if(vpu_sc8180x_bringup() && (parsed_mb!=slice->first_mb_in_slice || parsed_type%5!=slice->slice_type%5))return -EINVAL;
		if (mask & 1) {
   if (inferred_l0>=0 && inferred_l0!=slice->num_ref_idx_l0_active_minus1)return -ENOTSUP;
   inferred_l0=slice->num_ref_idx_l0_active_minus1;
  }
		if (mask & 2) {
   if (inferred_l1>=0 && inferred_l1!=slice->num_ref_idx_l1_active_minus1)return -ENOTSUP;
   inferred_l1=slice->num_ref_idx_l1_active_minus1;
  }
		offset = end;
	}
	if(slice_index!=codec->slice_count)return -EINVAL;
 if(inferred_l0>=0)codec->pps_refs_l0=inferred_l0;
 if(inferred_l1>=0)codec->pps_refs_l1=inferred_l1;
 return 0;
}

static int h264_reserve_access_unit(struct h264_codec *codec, size_t capacity)
{
	void *allocation;

	if (capacity <= codec->access_unit_capacity)
		return 0;
	allocation = realloc(codec->access_unit, capacity);
	if (!allocation)
		return -ENOMEM;
	codec->access_unit = allocation;
	codec->access_unit_capacity = capacity;
	return 0;
}

static int h264_build_access_unit(void *private,
				  struct vpu_codec_access_unit *unit)
{
	static const uint8_t start_code[4] = { 0, 0, 0, 1 };
	struct h264_codec *codec = private;
	const uint8_t *data;
	size_t capacity;
	size_t length = 0;
	int sps_changed = 0;
	int bytes;
	int ret;

	if (vpu_sc8180x_bringup()) {
		if (vpu_sc8180x_reorder()) {
			unsigned int coded_w =
				((unsigned int)codec->picture.picture_width_in_mbs_minus1 + 1u) * 16u;
			unsigned int coded_h =
				((unsigned int)codec->picture.picture_height_in_mbs_minus1 + 1u) * 16u;
			if ((((codec->width + 15u) & ~15u) != coded_w ||
			     ((codec->height + 15u) & ~15u) != coded_h) &&
			    vpu_sc8180x_geometry(coded_w, coded_h)) {
				codec->width = coded_w;
				codec->height = coded_h;
			}
		}
		if (!h264_sc_picture_supported(&codec->picture, codec->profile,
					       codec->width, codec->height) ||
		    (!vpu_sc8180x_flexible() && codec->slice_count != 1) ||
                    !codec->slice_count || codec->slice_count > H264_MAX_SLICES) {
			fprintf(stderr, "[h264-sc] rejected pic profile=%d size=%ux%u mbs=%ux%u refs=%u poc_type=%u field=%u/%u chroma=%u depth=%u/%u slices=%u\n",
				codec->profile, codec->width, codec->height,
				codec->picture.picture_width_in_mbs_minus1 + 1,
				codec->picture.picture_height_in_mbs_minus1 + 1,
				codec->picture.num_ref_frames,
				codec->picture.seq_fields.bits.pic_order_cnt_type,
				codec->picture.seq_fields.bits.frame_mbs_only_flag,
				codec->picture.pic_fields.bits.field_pic_flag,
				codec->picture.seq_fields.bits.chroma_format_idc,
				codec->picture.bit_depth_luma_minus8,
				codec->picture.bit_depth_chroma_minus8,
				codec->slice_count);
			return -ENOTSUP;
		}
		for (size_t i = 0; i < codec->slice_count; i++)
			/* Weighted prediction may duplicate a DPB picture in L0.
			 * Bound VA's list separately from the four-picture DPB. */
			if ((codec->slices[i].slice_type % 5 != 0 &&
			     codec->slices[i].slice_type % 5 != 2 &&
                     !(vpu_sc8180x_reorder() && codec->profile!=VAProfileH264ConstrainedBaseline && codec->slices[i].slice_type%5==1)) ||
			    (i == 0 ? codec->slices[i].first_mb_in_slice != 0 :
                     codec->slices[i].first_mb_in_slice <= codec->slices[i-1].first_mb_in_slice) ||
                    codec->slices[i].first_mb_in_slice >=
                     ((unsigned int)codec->picture.picture_width_in_mbs_minus1+1) *
                     ((unsigned int)codec->picture.picture_height_in_mbs_minus1+1) ||
                    codec->slices[i].slice_type > 9 ||
                    codec->slices[i].num_ref_idx_l1_active_minus1 >= 32 ||
			    codec->slices[i].slice_data_flag != VA_SLICE_DATA_FLAG_ALL ||
			    (vpu_sc8180x_flexible() &&
			     codec->slices[i].num_ref_idx_l0_active_minus1 >= 32))
				return -ENOTSUP;
	}
	if (!codec->have_picture || !codec->slice_length)
		return -EINVAL;
	if (vpu_sc8180x_flexible() &&
	    ((!codec->sc_have_poc && !h264_random_access(codec) &&
	      !(vpu_sc8180x_reorder() && h264_is_intra_only(codec))) ||
	     (codec->sc_have_poc && !vpu_sc8180x_reorder() && !h264_random_access(codec) &&
	      codec->picture.CurrPic.TopFieldOrderCnt <= codec->sc_last_poc))) {
		fprintf(stderr, "[h264-sc] rejected start/poc have_poc=%d ra=%d intra=%d poc=%d last=%d\n",
			codec->sc_have_poc, h264_random_access(codec),
			h264_is_intra_only(codec),
			codec->picture.CurrPic.TopFieldOrderCnt, codec->sc_last_poc);
		return -ENOTSUP;
	}
	if (codec->slice_length > SIZE_MAX - sizeof(codec->last_sps) -
	    sizeof(codec->last_pps) - 16)
		return -E2BIG;
	capacity = codec->slice_length + sizeof(codec->last_sps) +
		sizeof(codec->last_pps) + 16;
	ret = h264_reserve_access_unit(codec, capacity);
	if (ret)
		return ret;
	data = codec->access_unit;

	if (codec->pps_refs_l0 < 0)
		codec->pps_refs_l0 = codec->picture.num_ref_frames ?
			(codec->picture.num_ref_frames > 3 ? 2 :
			 codec->picture.num_ref_frames - 1) : 0;
	if (codec->pps_refs_l1 < 0)
		codec->pps_refs_l1 = 0;
	ret = h264_update_pps_defaults(codec);
	if (ret)
		return ret;

	bytes = h264_build_sps(codec->access_unit + 4,
		capacity - 4 - codec->slice_length, &codec->picture,
		codec->profile, codec->width, codec->height);
	if (bytes <= 0)
		return -EINVAL;
	if (bytes != codec->last_sps_length ||
	    memcmp(codec->access_unit + 4, codec->last_sps, bytes)) {
		memcpy(codec->access_unit, start_code, 4);
		memcpy(codec->last_sps, codec->access_unit + 4, bytes);
		codec->last_sps_length = bytes;
		sps_changed = 1;
		length = 4 + bytes;
	}

	bytes = h264_build_pps(codec->access_unit + length + 4,
		capacity - length - 4 - codec->slice_length, &codec->picture,
		codec->have_iq_matrix ? &codec->iq_matrix : NULL,
		codec->pps_refs_l0 < 0 ? 0 : codec->pps_refs_l0,
		codec->pps_refs_l1 < 0 ? 0 : codec->pps_refs_l1);
	if (bytes <= 0)
		return -EINVAL;
	if (bytes != codec->last_pps_length ||
	    memcmp(codec->access_unit + length + 4,
		   codec->last_pps, bytes)) {
		memcpy(codec->access_unit + length, start_code, 4);
		memcpy(codec->last_pps, codec->access_unit + length + 4, bytes);
		codec->last_pps_length = bytes;
		length += 4 + bytes;
	}
	if (codec->slice_length > capacity - length)
		return -E2BIG;
	if (!length) {
		data = codec->slice_data;
		length = codec->slice_length;
	} else {
		memcpy(codec->access_unit + length, codec->slice_data,
		       codec->slice_length);
		length += codec->slice_length;
	}

	unit->data = data;
	unit->size = length;
	unit->random_access = h264_random_access(codec);
	unit->new_sequence = sps_changed;
	unit->refs_l0 = codec->refs_l0;
	unit->refs_l1 = codec->refs_l1;
	if (vpu_sc8180x_flexible()) {
		codec->sc_last_poc = codec->picture.CurrPic.TopFieldOrderCnt;
		codec->sc_have_poc = 1;
	}
	return 0;
}

const struct vpu_codec_ops vpu_h264_codec_ops = {
	.name = "h264",
	.supports_profile = h264_supports_profile,
	.id = VPU_CODEC_H264,
	.pixel_format = h264_pixel_format,
	.create = h264_create,
	.destroy = h264_destroy,
	.reconfigure = h264_reconfigure,
	.reset_session = h264_reset_session,
	.begin_picture = h264_begin_picture,
	.finish_picture = h264_finish_picture,
	.render = h264_render,
	.build_access_unit = h264_build_access_unit,
	.field_state = h264_field_state,
};
