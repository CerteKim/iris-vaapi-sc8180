// SPDX-License-Identifier: GPL-2.0-or-later
/* VA config objects and the profile/capability queries they are built on. */

#include "vaapi_internal.h"
#include "sc8180x_bringup.h"

int
vpu_profile_is_10bit(VAProfile profile)
{
	enum vpu_pixel_format format;

	return !vpu_codec_profile_info(profile, NULL, &format, NULL) &&
	       format == VPU_PIXEL_FORMAT_P010;
}

unsigned int
vpu_profile_fourcc(VAProfile profile)
{
	return vpu_profile_is_10bit(profile) ? VA_FOURCC_P010 : VA_FOURCC_NV12;
}

unsigned int
vpu_profile_rt_format(VAProfile profile)
{
	/* Chrome 156 probes HEVC Main 10 with VA_RT_FORMAT_YUV420. Advertise
	 * that bit too; queried surfaces still use the P010 fourcc. */
	return vpu_profile_is_10bit(profile) ?
		(VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_YUV420_10) :
		VA_RT_FORMAT_YUV420;
}

int
vpu_profile_known(VAProfile profile)
{
	return vpu_codec_profile_info(profile, NULL, NULL, NULL) == 0;
}

enum vpu_codec_id
vpu_profile_codec(VAProfile profile)
{
	enum vpu_codec_id codec = VPU_CODEC_H264;

	(void)vpu_codec_profile_info(profile, &codec, NULL, NULL);
	return codec;
}

void
vpu_profile_max_dimensions(VAProfile profile, unsigned int *width,
			   unsigned int *height)
{
	*width = vpu_sc8180x_bringup() ? vpu_sc8180x_max_width() : 4096;
	*height = vpu_sc8180x_bringup() ? vpu_sc8180x_max_height() : 4096;
}

int
vpu_profile_supported(struct vpu_drv_data *dd, VAProfile profile)
{
	enum vpu_pixel_format format;

	if (vpu_sc8180x_bringup() && !vpu_sc8180x_h264_profile(profile) &&
	    !(vpu_sc8180x_flexible() && profile == VAProfileHEVCMain) &&
	    !(vpu_sc8180x_present() && profile == VAProfileHEVCMain10) &&
	    !(vpu_sc8180x_present() && (profile == VAProfileVP8Version0_3 ||
				       profile == VAProfileVP9Profile0 ||
				       profile == VAProfileVP9Profile2)))
		return 0;
	if (!vpu_profile_known(profile) || !dd || !dd->platform)
		return 0;
	format = vpu_profile_is_10bit(profile) ? VPU_PIXEL_FORMAT_P010 :
		VPU_PIXEL_FORMAT_NV12;
	return vpu_platform_supports(dd->platform, vpu_profile_codec(profile),
				    format);
}

VAStatus
vpu_vaQueryConfigProfiles(VADriverContextP ctx, VAProfile *profile_list,
			   int *num_profiles)
{
	struct vpu_drv_data *dd;
	int count = 0;
	unsigned int i;

	if (!num_profiles)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;

	for (i = 0; i < vpu_codec_profile_count(); i++) {
		VAProfile profile = vpu_codec_profile_at(i);

		if (!vpu_profile_supported(dd, profile))
			continue;
		if (profile_list)
			profile_list[count] = profile;
		count++;
	}
	if (profile_list)
		profile_list[count] = VAProfileNone;
	count++;
	*num_profiles = count;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaQueryConfigEntrypoints(VADriverContextP ctx, VAProfile profile,
			      VAEntrypoint *entrypoint_list, int *num_entrypoints)
{
	struct vpu_drv_data *dd;

	int count = 0;

	if (!num_entrypoints)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if (profile == VAProfileNone) {
		if (entrypoint_list)
			entrypoint_list[0] = VAEntrypointVideoProc;
		*num_entrypoints = 1;
		return VA_STATUS_SUCCESS;
	}
	if (!vpu_profile_supported(dd, profile)) {
		*num_entrypoints = 0;
		return VA_STATUS_SUCCESS;
	}

	if (entrypoint_list)
		entrypoint_list[count] = VAEntrypointVLD;
	count++;
	if (vpu_encode_profile_supported(profile)) {
		if (entrypoint_list)
			entrypoint_list[count] = VAEntrypointEncSlice;
		count++;
	}
	*num_entrypoints = count;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaGetConfigAttributes(VADriverContextP ctx, VAProfile profile,
			   VAEntrypoint entrypoint, VAConfigAttrib *attrib_list,
			   int num_attribs)
{
	struct vpu_drv_data *dd;
	unsigned int max_width, max_height;
	int i;

	if (entrypoint == VAEntrypointVideoProc && profile == VAProfileNone) {
		if (num_attribs < 0 || (num_attribs && !attrib_list))
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		for (i = 0; i < num_attribs; i++) {
			switch (attrib_list[i].type) {
			case VAConfigAttribRTFormat:
				attrib_list[i].value = VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_RGB32;
				break;
			case VAConfigAttribMaxPictureWidth:
				attrib_list[i].value = 4096;
				break;
			case VAConfigAttribMaxPictureHeight:
				attrib_list[i].value = 4096;
				break;
			default:
				attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
				break;
			}
		}
		return VA_STATUS_SUCCESS;
	}
	if (entrypoint != VAEntrypointVLD &&
	    !(entrypoint == VAEntrypointEncSlice && vpu_encode_profile_supported(profile)))
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if (!vpu_profile_supported(dd, profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (num_attribs < 0 || (num_attribs && !attrib_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	vpu_profile_max_dimensions(profile, &max_width, &max_height);
	for (i = 0; i < num_attribs; i++) {
		if (entrypoint == VAEntrypointEncSlice) {
			switch (attrib_list[i].type) {
			case VAConfigAttribRTFormat:
				attrib_list[i].value = VA_RT_FORMAT_YUV420;
				break;
			case VAConfigAttribRateControl:
				attrib_list[i].value = VA_RC_CBR | VA_RC_VBR | VA_RC_CQP;
				break;
			case VAConfigAttribEncPackedHeaders:
				attrib_list[i].value = VA_ENC_PACKED_HEADER_SEQUENCE |
						       VA_ENC_PACKED_HEADER_PICTURE |
						       VA_ENC_PACKED_HEADER_RAW_DATA |
						       VA_ENC_PACKED_HEADER_MISC;
				break;
			case VAConfigAttribEncMaxRefFrames:
				attrib_list[i].value = 1; /* 1 L0 ref, 0 L1 ref */
				break;
			case VAConfigAttribEncMaxSlices:
				attrib_list[i].value = 1;
				break;
			case VAConfigAttribEncSliceStructure:
				attrib_list[i].value = VA_ENC_SLICE_STRUCTURE_ARBITRARY_ROWS |
						       VA_ENC_SLICE_STRUCTURE_ARBITRARY_MACROBLOCKS;
				break;
			case VAConfigAttribEncInterlaced:
				attrib_list[i].value = VA_ENC_INTERLACED_NONE;
				break;
			case VAConfigAttribEncQualityRange:
				attrib_list[i].value = 1;
				break;
			case VAConfigAttribMaxPictureWidth:
				attrib_list[i].value = max_width;
				break;
			case VAConfigAttribMaxPictureHeight:
				attrib_list[i].value = max_height;
				break;
			default:
				attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
				break;
			}
			continue;
		}
		switch (attrib_list[i].type) {
		case VAConfigAttribRTFormat:
			attrib_list[i].value = vpu_profile_rt_format(profile);
			break;
		case VAConfigAttribDecProcessing:
			attrib_list[i].value = 0;
			break;
		case VAConfigAttribMaxPictureWidth:
			attrib_list[i].value = max_width;
			break;
		case VAConfigAttribMaxPictureHeight:
			attrib_list[i].value = max_height;
			break;
		default:
			attrib_list[i].value = VA_ATTRIB_NOT_SUPPORTED;
			break;
		}
	}
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaCreateConfig(VADriverContextP ctx, VAProfile profile,
		    VAEntrypoint entrypoint, VAConfigAttrib *attrib_list,
		    int num_attribs, VAConfigID *config_id)
{
	struct vpu_drv_data *dd;
	uint32_t rc_mode = VA_RC_VBR;
	int i;

	if (entrypoint == VAEntrypointVideoProc && profile == VAProfileNone) {
		if (!config_id)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		if (num_attribs < 0 || (num_attribs && !attrib_list))
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		dd = vpu_drv_data(ctx);
		if (!dd)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		if (dd->n_configs >= VPU_MAX_CONFIGS)
			return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
		for (i = 0; i < num_attribs; i++) {
			if (attrib_list[i].type == VAConfigAttribRTFormat &&
			    !(attrib_list[i].value & (VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_RGB32)))
				return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
		}
		*config_id = ++dd->config_id;
		dd->configs[dd->n_configs].id = *config_id;
		dd->configs[dd->n_configs].profile = VAProfileNone;
		dd->configs[dd->n_configs].entrypoint = VAEntrypointVideoProc;
		dd->configs[dd->n_configs].rc_mode = 0;
		dd->n_configs++;
		return VA_STATUS_SUCCESS;
	}
	if (entrypoint != VAEntrypointVLD &&
	    !(entrypoint == VAEntrypointEncSlice && vpu_encode_profile_supported(profile)))
		return VA_STATUS_ERROR_UNSUPPORTED_ENTRYPOINT;
	if (!config_id)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (num_attribs < 0 || (num_attribs && !attrib_list))
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if (!vpu_profile_supported(dd, profile))
		return VA_STATUS_ERROR_UNSUPPORTED_PROFILE;
	if (dd->n_configs >= VPU_MAX_CONFIGS)
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
	for (i = 0; i < num_attribs; i++) {
		if (attrib_list[i].type == VAConfigAttribRTFormat &&
		    !(attrib_list[i].value & vpu_profile_rt_format(profile)))
			return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
		if (attrib_list[i].type == VAConfigAttribDecProcessing &&
		    attrib_list[i].value)
			return VA_STATUS_ERROR_UNSUPPORTED_FILTER;
		if (entrypoint == VAEntrypointEncSlice &&
		    attrib_list[i].type == VAConfigAttribRateControl) {
			if (!(attrib_list[i].value & (VA_RC_CBR | VA_RC_VBR | VA_RC_CQP)))
				return VA_STATUS_ERROR_INVALID_VALUE;
			rc_mode = attrib_list[i].value;
		}
	}

	*config_id = ++dd->config_id;
	dd->configs[dd->n_configs].id = *config_id;
	dd->configs[dd->n_configs].profile = profile;
	dd->configs[dd->n_configs].entrypoint = entrypoint;
	dd->configs[dd->n_configs].rc_mode = rc_mode;
	dd->n_configs++;
	fprintf(stderr, "[cfg] created config=%u profile=%d ep=%d\n", *config_id,
		profile, entrypoint);
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaDestroyConfig(VADriverContextP ctx, VAConfigID config_id)
{
	struct vpu_drv_data *dd = ctx ? ctx->pDriverData : NULL;
	int i;

	if (!dd)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	for (i = 0; i < dd->n_configs; i++) {
		if (dd->configs[i].id != config_id)
			continue;
		dd->configs[i] = dd->configs[dd->n_configs - 1];
		dd->n_configs--;
		return VA_STATUS_SUCCESS;
	}
	return VA_STATUS_ERROR_INVALID_CONFIG;
}

VAStatus
vpu_vaQueryConfigAttributes(VADriverContextP ctx, VAConfigID config_id,
			     VAProfile *profile, VAEntrypoint *entrypoint,
			     VAConfigAttrib *attrib_list, int *num_attribs)
{
	struct vpu_drv_data *dd = ctx ? ctx->pDriverData : NULL;
	struct vpu_config *cfg;

	if (!dd || !profile || !entrypoint || !num_attribs)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	cfg = vpu_find_config(dd, config_id);
	if (!cfg)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	*profile = cfg->profile;
	*entrypoint = cfg->entrypoint;
	if (attrib_list) {
		/* num_attribs is an output here (clients pass uninitialized
		 * garbage); always report one supported RT format. */
		attrib_list[0].type = VAConfigAttribRTFormat;
		attrib_list[0].value = cfg->entrypoint == VAEntrypointVideoProc ?
			(VA_RT_FORMAT_YUV420 | VA_RT_FORMAT_RGB32) :
			vpu_profile_rt_format(cfg->profile);
		*num_attribs = 1;
	} else {
		*num_attribs = 1;
	}
	return VA_STATUS_SUCCESS;
}
