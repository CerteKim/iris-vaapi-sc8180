// SPDX-License-Identifier: GPL-2.0-or-later
/* VA surface objects: pool allocation into the display-level registry, the
 * opt-in direct CAPTURE spare pool, surface attribute queries and DRM PRIME
 * export. */

#include "vaapi_internal.h"
#include "sc8180x_bringup.h"

VAStatus
vpu_vaCreateSurfaces(VADriverContextP ctx, int width, int height, int format,
		      int num_surfaces, VASurfaceID *surfaces)
{
	struct vpu_drv_data *dd;
	struct vpu_surfaces *t;
	unsigned int fourcc;
	int i = 0;

	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	t = vpu_ensure_surfs(dd);
	if (!t)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if ((format & VA_RT_FORMAT_YUV420_10) && !dd->p010_supported)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (format & VA_RT_FORMAT_RGB32)
		fourcc = VA_FOURCC_BGRA;
	else if (format & VA_RT_FORMAT_YUV420_10)
		fourcc = VA_FOURCC_P010;
	else
		fourcc = VA_FOURCC_NV12;

	while (i < num_surfaces && dd->direct_spare_count &&
	       dd->direct_spare_width == (unsigned int)width &&
	       dd->direct_spare_height == (unsigned int)height &&
	       dd->direct_spare_fourcc == fourcc) {
		surfaces[i++] = dd->direct_spares[0];
		memmove(dd->direct_spares, dd->direct_spares + 1,
			(--dd->direct_spare_count) * sizeof(dd->direct_spares[0]));
	}

	if (i < num_surfaces && getenv("VPU_DIRECT_CAPTURE") &&
	    !dd->direct_pool_initialized) {
		const char *slots_env = getenv("VPU_DIRECT_CAPTURE_SLOTS");
		int requested = num_surfaces - i;
		int allocate = requested < 20 ? 20 : requested;
		int j;

		if (slots_env && *slots_env) {
			char *end;
			unsigned long slots = strtoul(slots_env, &end, 10);

			if (!*end && slots > (unsigned int)allocate &&
			    slots <= ARRAY_SIZE(dd->direct_spares))
				allocate = (int)slots;
		}

		dd->direct_pool_initialized = 1;
		dd->direct_spare_width = width;
		dd->direct_spare_height = height;
		dd->direct_spare_fourcc = fourcc;
		for (j = 0; j < allocate; j++) {
			VASurfaceID id = ++dd->surface_id;

			if (vpu_surfaces_alloc(t, id, width, height, fourcc))
				return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
			if (j < requested)
				surfaces[i++] = id;
			else if (dd->direct_spare_count <
				 ARRAY_SIZE(dd->direct_spares))
				dd->direct_spares[dd->direct_spare_count++] = id;
		}
	}

	for (; i < num_surfaces; i++) {
		VASurfaceID id = ++dd->surface_id;

		if (vpu_surfaces_alloc(t, id, width, height, fourcc))
			return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
		surfaces[i] = id;
	}

	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaDestroySurfaces(VADriverContextP ctx, VASurfaceID *surface_list,
		       int num_surfaces)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	int i;

	if (!dd || !dd->surfs || !surface_list || num_surfaces < 0)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	for (i = 0; i < num_surfaces; i++) {
		void *surface_mem;
		unsigned int pitch, size, width, height, fourcc;
		int j = 0;

		if (vpu_surfaces_peek_buffer(dd->surfs, surface_list[i], &surface_mem,
				      &pitch, &size, &width, &height, &fourcc))
			return VA_STATUS_ERROR_INVALID_SURFACE;
		/* A client should destroy derived images first.  Invalidate any that
		 * remain so vaMapBuffer can never return a dangling surface mapping. */
		while (j < dd->derived_n) {
			if (dd->derived_mem[j] != surface_mem) {
				j++;
				continue;
			}
			dd->derived_ids[j] = dd->derived_ids[dd->derived_n - 1];
			dd->derived_mem[j] = dd->derived_mem[dd->derived_n - 1];
			dd->derived_n--;
		}
		vpu_surfaces_free(dd->surfs, surface_list[i]);
	}
	for (i = 0; i < dd->n_retired_vp9;) {
		if (vpu_decode_retain_vp9(dd->retired_vp9[i])) {
			i++;
			continue;
		}
		vpu_decode_destroy(dd->retired_vp9[i]);
		dd->retired_vp9[i] = dd->retired_vp9[--dd->n_retired_vp9];
	}
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaCreateSurfaces2(VADriverContextP ctx, unsigned int format,
		       unsigned int width, unsigned int height,
		       VASurfaceID *surfaces, unsigned int num_surfaces,
		       VASurfaceAttrib *attrib_list, unsigned int num_attribs)
{
	struct vpu_drv_data *dd;
	struct vpu_surfaces *t;
	unsigned int i;
	int mem_type = VA_SURFACE_ATTRIB_MEM_TYPE_VA;
	unsigned int req_fourcc = 0;
	const VADRMPRIMESurfaceDescriptor *prime2 = NULL;

	for (i = 0; i < num_attribs; i++) {
		if (attrib_list[i].type == VASurfaceAttribPixelFormat &&
		    attrib_list[i].value.type == VAGenericValueTypeInteger) {
			req_fourcc = (unsigned int)attrib_list[i].value.value.i;
			if (req_fourcc == VA_FOURCC_P010)
				format = VA_RT_FORMAT_YUV420_10;
		} else if (attrib_list[i].type == VASurfaceAttribMemoryType &&
			   attrib_list[i].value.type == VAGenericValueTypeInteger)
			mem_type = attrib_list[i].value.value.i;
		else if (attrib_list[i].type == VASurfaceAttribExternalBufferDescriptor &&
			 attrib_list[i].value.type == VAGenericValueTypePointer)
			prime2 = attrib_list[i].value.value.p;
	}

	if (mem_type == VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2) {
		unsigned int fourcc, pitch0 = 0, offset0 = 0, pitch1 = 0, offset1 = 0;
		unsigned int obj_idx = 0;
		uint64_t mod = DRM_FORMAT_MOD_LINEAR;
		int fd;
		unsigned int size;

		if (!prime2 || !surfaces || num_surfaces != 1 || !prime2->num_objects ||
		    !prime2->num_layers)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		dd = vpu_drv_data(ctx);
		if (!dd)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		t = vpu_ensure_surfs(dd);
		if (!t)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;

		fourcc = prime2->fourcc ? prime2->fourcc :
			 (req_fourcc ? req_fourcc :
			  ((format & VA_RT_FORMAT_RGB32) ? VA_FOURCC_BGRA :
			   ((format & VA_RT_FORMAT_YUV420_10) ? VA_FOURCC_P010 : VA_FOURCC_NV12)));
		if (prime2->num_layers == 1) {
			obj_idx = prime2->layers[0].object_index[0];
			pitch0 = prime2->layers[0].pitch[0];
			offset0 = prime2->layers[0].offset[0];
			if (prime2->layers[0].num_planes >= 2) {
				pitch1 = prime2->layers[0].pitch[1];
				offset1 = prime2->layers[0].offset[1];
			}
		} else {
			obj_idx = prime2->layers[0].object_index[0];
			pitch0 = prime2->layers[0].pitch[0];
			offset0 = prime2->layers[0].offset[0];
			pitch1 = prime2->layers[1].pitch[0];
			offset1 = prime2->layers[1].offset[0];
		}
		if (obj_idx >= prime2->num_objects)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		fd = prime2->objects[obj_idx].fd;
		size = prime2->objects[obj_idx].size;
		mod = prime2->objects[obj_idx].drm_format_modifier;
		if (!pitch0)
			pitch0 = ALIGN(width, 128);
		if (!pitch1)
			pitch1 = pitch0;
		if (!offset1)
			offset1 = pitch0 * height;
		surfaces[0] = ++dd->surface_id;
		if (vpu_surfaces_import_dmabuf(t, surfaces[0],
					       prime2->width ? prime2->width : width,
					       prime2->height ? prime2->height : height,
					       fourcc, fd, size,
					       pitch0, offset0, pitch1, offset1, mod))
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		DBG("[surf] imported DRM_PRIME_2 surf=%u fd=%d %ux%u pitch=%u/%u off=%u/%u mod=%#llx\n",
		    surfaces[0], fd, width, height, pitch0, pitch1, offset0, offset1,
		    (unsigned long long)mod);
		return VA_STATUS_SUCCESS;
	}

	if (req_fourcc && (format & VA_RT_FORMAT_RGB32)) {
		dd = vpu_drv_data(ctx);
		if (!dd)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		t = vpu_ensure_surfs(dd);
		if (!t)
			return VA_STATUS_ERROR_ALLOCATION_FAILED;
		for (i = 0; i < num_surfaces; i++) {
			VASurfaceID id = ++dd->surface_id;

			if (vpu_surfaces_alloc(t, id, width, height, req_fourcc))
				return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
			surfaces[i] = id;
		}
		return VA_STATUS_SUCCESS;
	}

	return vpu_vaCreateSurfaces(ctx, width, height, format, num_surfaces,
				     surfaces);
}

VAStatus
vpu_vaQuerySurfaceAttributes(VADriverContextP dpy, VAConfigID config,
			      VASurfaceAttrib *attrib_list,
			      unsigned int *num_attribs)
{
	struct vpu_drv_data *dd = dpy ? dpy->pDriverData : NULL;
	struct vpu_config *cfg;
	unsigned int max_width, max_height;
	enum { PIXEL_FORMAT, MIN_WIDTH, MAX_WIDTH, MIN_HEIGHT, MAX_HEIGHT, MEM_TYPE };
	VASurfaceAttrib attrs[] = {
		[PIXEL_FORMAT] = { .type = VASurfaceAttribPixelFormat,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
		  .value.type = VAGenericValueTypeInteger,
		  .value.value.i = VA_FOURCC_NV12 },
		[MIN_WIDTH] = { .type = VASurfaceAttribMinWidth,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE,
		  .value.type = VAGenericValueTypeInteger, .value.value.i = vpu_sc8180x_flexible()?96:16 },
		[MAX_WIDTH] = { .type = VASurfaceAttribMaxWidth,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE,
		  .value.type = VAGenericValueTypeInteger },
		[MIN_HEIGHT] = { .type = VASurfaceAttribMinHeight,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE,
		  .value.type = VAGenericValueTypeInteger, .value.value.i = vpu_sc8180x_flexible()?96:16 },
		[MAX_HEIGHT] = { .type = VASurfaceAttribMaxHeight,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE,
		  .value.type = VAGenericValueTypeInteger },
		[MEM_TYPE] = { .type = VASurfaceAttribMemoryType,
		  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
		  .value.type = VAGenericValueTypeInteger,
		  .value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
				   VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 },
	};
	unsigned int want = ARRAY_SIZE(attrs);

	if (!num_attribs)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (!dd)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	cfg = vpu_find_config(dd, config);
	if (!cfg)
		return VA_STATUS_ERROR_INVALID_CONFIG;
	if (cfg->entrypoint == VAEntrypointVideoProc) {
		static const VASurfaceAttrib vpp_attrs[] = {
			{ .type = VASurfaceAttribPixelFormat,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_FOURCC_NV12 },
			{ .type = VASurfaceAttribPixelFormat,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_FOURCC_BGRA },
			{ .type = VASurfaceAttribPixelFormat,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_FOURCC_BGRX },
			{ .type = VASurfaceAttribPixelFormat,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_FOURCC_RGBA },
			{ .type = VASurfaceAttribPixelFormat,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_FOURCC_RGBX },
			{ .type = VASurfaceAttribMinWidth,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE,
			  .value.type = VAGenericValueTypeInteger, .value.value.i = 16 },
			{ .type = VASurfaceAttribMaxWidth,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE,
			  .value.type = VAGenericValueTypeInteger, .value.value.i = 4096 },
			{ .type = VASurfaceAttribMinHeight,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE,
			  .value.type = VAGenericValueTypeInteger, .value.value.i = 16 },
			{ .type = VASurfaceAttribMaxHeight,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE,
			  .value.type = VAGenericValueTypeInteger, .value.value.i = 4096 },
			{ .type = VASurfaceAttribMemoryType,
			  .flags = VA_SURFACE_ATTRIB_GETTABLE | VA_SURFACE_ATTRIB_SETTABLE,
			  .value.type = VAGenericValueTypeInteger,
			  .value.value.i = VA_SURFACE_ATTRIB_MEM_TYPE_VA |
					   VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2 },
		};
		unsigned int vwant = ARRAY_SIZE(vpp_attrs);

		if (attrib_list) {
			if (*num_attribs < vwant) {
				*num_attribs = vwant;
				return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
			}
			memcpy(attrib_list, vpp_attrs, sizeof(vpp_attrs));
		}
		*num_attribs = vwant;
		return VA_STATUS_SUCCESS;
	}
	vpu_profile_max_dimensions(cfg->profile, &max_width, &max_height);
	attrs[PIXEL_FORMAT].value.value.i = vpu_profile_fourcc(cfg->profile);
	attrs[MAX_WIDTH].value.value.i = max_width;
	attrs[MAX_HEIGHT].value.value.i = max_height;
	if (attrib_list) {
		if (*num_attribs < want) {
			*num_attribs = want;
			return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
		}
		memcpy(attrib_list, attrs, sizeof(attrs));
		*num_attribs = want;
	} else {
		*num_attribs = want;
	}
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaExportSurfaceHandle(VADriverContextP ctx, VASurfaceID surface_id,
			   uint32_t mem_type, uint32_t flags, void *descriptor)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	VADRMPRIMESurfaceDescriptor *d = descriptor;
	unsigned int w, h, pitch, size, fourcc;
	uint32_t layer_flags;
	int fd;

        /* This experimental async mode is CPU readback only until the
         * GPU fence/presentation path is independently verified. */
        if(vpu_sc8180x_reorder() && !vpu_sc8180x_present())return VA_STATUS_ERROR_UNIMPLEMENTED;
 if(vpu_sc8180x_present() && (flags & VA_EXPORT_SURFACE_READ_WRITE)!=VA_EXPORT_SURFACE_READ_ONLY)
  return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (mem_type != VA_SURFACE_ATTRIB_MEM_TYPE_DRM_PRIME_2)
		return VA_STATUS_ERROR_UNSUPPORTED_BUFFERTYPE;
	if (!dd || !dd->surfs)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (!descriptor)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	layer_flags = flags & (VA_EXPORT_SURFACE_SEPARATE_LAYERS |
			       VA_EXPORT_SURFACE_COMPOSED_LAYERS);
	if (layer_flags != VA_EXPORT_SURFACE_SEPARATE_LAYERS &&
	    layer_flags != VA_EXPORT_SURFACE_COMPOSED_LAYERS)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	DBG("[export] surf=%u type=%u flags=0x%x\n", surface_id,
	    mem_type, flags);
	if (vpu_surfaces_export(dd->surfs, surface_id, &fd, &pitch, &size,
			      &w, &h, &fourcc))
		return VA_STATUS_ERROR_INVALID_SURFACE;

	memset(d, 0, sizeof(*d));
	d->fourcc = fourcc;
	d->width = w;
	d->height = h;
	d->num_objects = 1;
	d->objects[0].fd = fd;
	d->objects[0].size = size;
	d->objects[0].drm_format_modifier = DRM_FORMAT_MOD_LINEAR;
	if (fourcc == VA_FOURCC_BGRA || fourcc == VA_FOURCC_BGRX ||
	    fourcc == VA_FOURCC_RGBA || fourcc == VA_FOURCC_RGBX) {
		uint32_t drm_fmt = fourcc == VA_FOURCC_BGRA ? 0x34325241u : /* AR24 */
				   fourcc == VA_FOURCC_BGRX ? 0x34325258u : /* XR24 */
				   fourcc == VA_FOURCC_RGBA ? 0x34324241u : /* AB24 */
				   0x34324258u; /* XB24 */

		d->num_layers = 1;
		d->layers[0].drm_format = drm_fmt;
		d->layers[0].num_planes = 1;
		d->layers[0].object_index[0] = 0;
		d->layers[0].offset[0] = 0;
		d->layers[0].pitch[0] = pitch;
	} else if (layer_flags == VA_EXPORT_SURFACE_COMPOSED_LAYERS) {
		d->num_layers = 1;
		d->layers[0].drm_format = fourcc == VA_FOURCC_P010 ?
			DRM_FORMAT_P010 : DRM_FORMAT_NV12;
		d->layers[0].num_planes = 2;
		d->layers[0].object_index[0] = 0;
		d->layers[0].object_index[1] = 0;
		d->layers[0].offset[0] = 0;
		d->layers[0].offset[1] = pitch * h;
		d->layers[0].pitch[0] = pitch;
		d->layers[0].pitch[1] = pitch;
	} else {
		/* Chrome requests separate layers and requires one plane per layer. */
		d->num_layers = 2;
		d->layers[0].drm_format = fourcc == VA_FOURCC_P010 ?
			DRM_FORMAT_R16 : DRM_FORMAT_R8;
		d->layers[0].num_planes = 1;
		d->layers[0].object_index[0] = 0;
		d->layers[0].offset[0] = 0;
		d->layers[0].pitch[0] = pitch;
		d->layers[1].drm_format = fourcc == VA_FOURCC_P010 ?
			DRM_FORMAT_GR1616 : DRM_FORMAT_GR88;
		d->layers[1].num_planes = 1;
		d->layers[1].object_index[0] = 0;
		d->layers[1].offset[0] = pitch * h;
		d->layers[1].pitch[0] = pitch;
	}
	return VA_STATUS_SUCCESS;
}
