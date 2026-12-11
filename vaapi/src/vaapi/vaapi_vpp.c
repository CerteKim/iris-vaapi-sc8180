// SPDX-License-Identifier: GPL-2.0-or-later
/* VA-API Video Processing (VPP) capability query entrypoints. */

#include "vaapi_internal.h"

VAStatus
vpu_vaQueryVideoProcFilters(VADriverContextP ctx, VAContextID context,
			    VAProcFilterType *filters, unsigned int *num_filters)
{
	(void)ctx;
	(void)context;
	(void)filters;
	if (!num_filters)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	*num_filters = 0;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaQueryVideoProcFilterCaps(VADriverContextP ctx, VAContextID context,
			       VAProcFilterType type, void *filter_caps,
			       unsigned int *num_filter_caps)
{
	(void)ctx;
	(void)context;
	(void)type;
	(void)filter_caps;
	if (!num_filter_caps)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	*num_filter_caps = 0;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaQueryVideoProcPipelineCaps(VADriverContextP ctx, VAContextID context,
				 VABufferID *filters, unsigned int num_filters,
				 VAProcPipelineCaps *pipeline_caps)
{
	static VAProcColorStandardType color_stds[] = {
		VAProcColorStandardBT601,
		VAProcColorStandardBT709,
		VAProcColorStandardSRGB,
	};

	(void)ctx;
	(void)context;
	(void)filters;
	(void)num_filters;
	if (!pipeline_caps)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	memset(pipeline_caps, 0, sizeof(*pipeline_caps));
	pipeline_caps->pipeline_flags = 0;
	pipeline_caps->filter_flags = VA_FRAME_PICTURE |
				      VA_FILTER_SCALING_FAST |
				      VA_FILTER_SCALING_HQ;
	pipeline_caps->num_forward_references = 0;
	pipeline_caps->num_backward_references = 0;
	pipeline_caps->input_color_standards = color_stds;
	pipeline_caps->num_input_color_standards = ARRAY_SIZE(color_stds);
	pipeline_caps->output_color_standards = color_stds;
	pipeline_caps->num_output_color_standards = ARRAY_SIZE(color_stds);
	pipeline_caps->rotation_flags = VA_ROTATION_NONE;
	pipeline_caps->blend_flags = 0;
	pipeline_caps->mirror_flags = VA_MIRROR_NONE;
	pipeline_caps->num_additional_outputs = 0;
	pipeline_caps->num_input_pixel_formats = 0;
	pipeline_caps->num_output_pixel_formats = 0;
	pipeline_caps->min_input_width = 16;
	pipeline_caps->max_input_width = 4096;
	pipeline_caps->min_input_height = 16;
	pipeline_caps->max_input_height = 4096;
	pipeline_caps->min_output_width = 16;
	pipeline_caps->max_output_width = 4096;
	pipeline_caps->min_output_height = 16;
	pipeline_caps->max_output_height = 4096;
	return VA_STATUS_SUCCESS;
}
