// SPDX-License-Identifier: GPL-2.0-or-later
/* VA image objects: explicit CPU transfer images (vaCreateImage/vaGetImage)
 * and lightweight derived views over a surface backing (vaDeriveImage). */

#include "vaapi_internal.h"
#include <linux/dma-buf.h>
#include <sys/ioctl.h>

static int
vpu_fourcc_is_rgb32(unsigned int fourcc)
{
	switch (fourcc) {
	case VA_FOURCC_BGRA:
	case VA_FOURCC_BGRX:
	case VA_FOURCC_RGBA:
	case VA_FOURCC_RGBX:
		return 1;
	default:
		return 0;
	}
}

static unsigned int
vpu_surface_pitch(unsigned int width, unsigned int fourcc)
{
	if (vpu_fourcc_is_rgb32(fourcc))
		return ALIGN(width * 4u, 256);
	unsigned int bytes = fourcc == VA_FOURCC_P010 ? 2 : 1;
	unsigned int alignment = fourcc == VA_FOURCC_P010 ? 256 : 128;

	return ALIGN(width * bytes, alignment);
}

VAStatus
vpu_vaQueryImageFormats(VADriverContextP ctx, VAImageFormat *format_list,
			 int *num_formats)
{
	struct vpu_drv_data *dd;
	static const VAImageFormat nv12 = {
		.fourcc = VA_FOURCC_NV12,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 12,
	};
	static const VAImageFormat p010 = {
		.fourcc = VA_FOURCC_P010,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 24,
	};
	static const VAImageFormat bgra = {
		.fourcc = VA_FOURCC_BGRA,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 32,
		.depth = 32,
		.red_mask = 0x00ff0000,
		.green_mask = 0x0000ff00,
		.blue_mask = 0x000000ff,
		.alpha_mask = 0xff000000,
	};
	static const VAImageFormat bgrx = {
		.fourcc = VA_FOURCC_BGRX,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 32,
		.depth = 24,
		.red_mask = 0x00ff0000,
		.green_mask = 0x0000ff00,
		.blue_mask = 0x000000ff,
		.alpha_mask = 0x00000000,
	};
	static const VAImageFormat rgba = {
		.fourcc = VA_FOURCC_RGBA,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 32,
		.depth = 32,
		.red_mask = 0x000000ff,
		.green_mask = 0x0000ff00,
		.blue_mask = 0x00ff0000,
		.alpha_mask = 0xff000000,
	};
	static const VAImageFormat rgbx = {
		.fourcc = VA_FOURCC_RGBX,
		.byte_order = VA_LSB_FIRST,
		.bits_per_pixel = 32,
		.depth = 24,
		.red_mask = 0x000000ff,
		.green_mask = 0x0000ff00,
		.blue_mask = 0x00ff0000,
		.alpha_mask = 0x00000000,
	};
	int n = 0;

	if (!num_formats)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	dd = vpu_drv_data(ctx);
	if (!dd)
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	if (format_list)
		format_list[n] = nv12;
	n++;
	if (dd->p010_supported) {
		if (format_list)
			format_list[n] = p010;
		n++;
	}
	if (format_list) {
		format_list[n] = bgra;
		format_list[n + 1] = bgrx;
		format_list[n + 2] = rgba;
		format_list[n + 3] = rgbx;
	}
	n += 4;
	*num_formats = n;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaCreateImage(VADriverContextP ctx, VAImageFormat *format, int width,
		   int height, VAImage *image)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	unsigned int pitch, size;
	VABufferID bid;

	if (!dd || !format || !image)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (dd->img_n >= 64)
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;
	if (format->fourcc != VA_FOURCC_NV12 &&
	    format->fourcc != VA_FOURCC_P010 &&
	    !vpu_fourcc_is_rgb32(format->fourcc))
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;
	if (format->fourcc == VA_FOURCC_P010 && !dd->p010_supported)
		return VA_STATUS_ERROR_UNSUPPORTED_RT_FORMAT;

	/* Match the stable surface/CAPTURE layout used by the selected platform. */
	pitch = vpu_surface_pitch(width, format->fourcc);
	size = vpu_fourcc_is_rgb32(format->fourcc) ?
	       ((unsigned int)pitch * ALIGN(height, 32)) :
	       ((unsigned int)pitch * ALIGN(height, 32) * 3 / 2);
	dd->img_data[dd->img_n] = calloc(1, size);
	if (!dd->img_data[dd->img_n])
		return VA_STATUS_ERROR_ALLOCATION_FAILED;
	bid = ++dd->buffer_id;
	dd->img_ids[dd->img_n] = bid;
	dd->img_sizes[dd->img_n] = size;
	dd->img_ws[dd->img_n] = width;
	dd->img_hs[dd->img_n] = height;
	dd->img_fourcc[dd->img_n] = format->fourcc;

	memset(image, 0, sizeof(*image));
	image->image_id = bid;
	image->width = width;
	image->height = height;
	image->format = *format;
	image->data_size = size;
	if (vpu_fourcc_is_rgb32(format->fourcc)) {
		image->num_planes = 1;
		image->pitches[0] = pitch;
		image->offsets[0] = 0;
	} else {
		image->num_planes = 2;
		image->pitches[0] = pitch;
		image->pitches[1] = pitch;
		image->offsets[0] = 0;
		image->offsets[1] = (unsigned int)pitch * ALIGN(height, 32);
	}
	image->buf = bid;
	dd->img_n++;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaDeriveImage(VADriverContextP ctx, VASurfaceID surface, VAImage *image)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	unsigned int pitch, size, w, h, fourcc;
	void *mem;
	VABufferID bid;

	if (!dd || !image)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (vpu_surfaces_buffer(dd->surfs, surface, &mem, &pitch, &size,
			      &w, &h, &fourcc))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (dd->derived_n >= 256)
		return VA_STATUS_ERROR_MAX_NUM_EXCEEDED;

	bid = ++dd->buffer_id;
	dd->derived_ids[dd->derived_n] = bid;
	dd->derived_mem[dd->derived_n] = mem;
	dd->derived_n++;

	memset(image, 0, sizeof(*image));
	image->image_id = bid;
	image->width = w;
	image->height = h;
	image->format.fourcc = fourcc;
	image->format.byte_order = VA_LSB_FIRST;
	image->format.bits_per_pixel = vpu_fourcc_is_rgb32(fourcc) ? 32 :
				       (fourcc == VA_FOURCC_P010 ? 24 : 12);
	image->data_size = size;
	if (vpu_fourcc_is_rgb32(fourcc)) {
		image->num_planes = 1;
		image->pitches[0] = pitch;
		image->offsets[0] = 0;
	} else {
		image->num_planes = 2;
		image->pitches[0] = pitch;
		image->pitches[1] = pitch;
		image->offsets[0] = 0;
		image->offsets[1] = pitch * h;
	}
	image->buf = bid;
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaDestroyImage(VADriverContextP ctx, VAImageID image)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	int i;

	if (!dd)
		return VA_STATUS_ERROR_INVALID_IMAGE;
	for (i = 0; i < dd->derived_n; i++) {
		if (dd->derived_ids[i] != image)
			continue;
		dd->derived_ids[i] = dd->derived_ids[dd->derived_n - 1];
		dd->derived_mem[i] = dd->derived_mem[dd->derived_n - 1];
		dd->derived_n--;
		return VA_STATUS_SUCCESS;
	}
	for (i = 0; i < dd->img_n; i++) {
		if (dd->img_ids[i] != image)
			continue;
		free(dd->img_data[i]);
		dd->img_ids[i] = dd->img_ids[dd->img_n - 1];
		dd->img_data[i] = dd->img_data[dd->img_n - 1];
		dd->img_sizes[i] = dd->img_sizes[dd->img_n - 1];
		dd->img_ws[i] = dd->img_ws[dd->img_n - 1];
		dd->img_hs[i] = dd->img_hs[dd->img_n - 1];
		dd->img_fourcc[i] = dd->img_fourcc[dd->img_n - 1];
		dd->img_n--;
		return VA_STATUS_SUCCESS;
	}
	return VA_STATUS_ERROR_INVALID_IMAGE;
}

VAStatus
vpu_vaSetImagePalette(VADriverContextP ctx, VAImageID image,
		       unsigned char *palette)
{
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaGetImage(VADriverContextP ctx, VASurfaceID surface, int x, int y,
		unsigned int width, unsigned int height, VAImageID image)
{
	struct vpu_drv_data *dd = ctx->pDriverData;
	unsigned int pitch, size, cap_w, cap_h, fourcc;
	int img_i = -1;
	void *mem, *dst = NULL;
	int i;

	if (!dd)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (!dd->surfs || !vpu_surfaces_valid(dd->surfs, surface))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	i = vpu_surfaces_sync(dd->surfs, surface);
	if (i)
		return i == -ETIMEDOUT ? VA_STATUS_ERROR_TIMEDOUT :
			VA_STATUS_ERROR_DECODING_ERROR;
	if (vpu_surfaces_buffer(dd->surfs, surface, &mem, &pitch, &size,
			      &cap_w, &cap_h, &fourcc))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	for (i = 0; i < dd->img_n; i++)
		if (dd->img_ids[i] == image) {
			dst = dd->img_data[i];
			img_i = i;
			break;
		}
	if (!dst)
		return VA_STATUS_ERROR_INVALID_IMAGE;
	if (dd->img_fourcc[img_i] != fourcc)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	/* The image was created with the aligned coded layout; the buffer may
	 * carry the CAPTURE-negotiated one.  Copy row-wise between them so
	 * diverging strides cannot garble rows or overrun the image. */
	{
		unsigned int img_w = dd->img_ws[img_i];
		unsigned int img_h = dd->img_hs[img_i];
		unsigned int img_pitch = vpu_surface_pitch(img_w, fourcc);
		unsigned int img_chroma = img_pitch * ALIGN(img_h, 32);
		unsigned int bytes = vpu_fourcc_is_rgb32(fourcc) ? 4 :
				     (fourcc == VA_FOURCC_P010 ? 2 : 1);
		unsigned int row_bytes;
		const uint8_t *src;
		uint8_t *d = dst;

		if (x < 0 || y < 0 ||
		    (!vpu_fourcc_is_rgb32(fourcc) && ((x | y | width | height) & 1)) ||
		    width > img_w || height > img_h ||
		    (unsigned int)x > cap_w || (unsigned int)y > cap_h ||
		    width > cap_w - (unsigned int)x ||
		    height > cap_h - (unsigned int)y)
			return VA_STATUS_ERROR_INVALID_PARAMETER;
		row_bytes = width * bytes;
		src = (const uint8_t *)mem + (unsigned int)y * pitch +
		      (unsigned int)x * bytes;
		for (i = 0; i < (int)height; i++)
			memcpy(d + (unsigned int)i * img_pitch,
			       src + (unsigned int)i * pitch, row_bytes);
		if (!vpu_fourcc_is_rgb32(fourcc)) {
			src = (const uint8_t *)mem + pitch * cap_h +
			      (unsigned int)(y / 2) * pitch + (unsigned int)x * bytes;
			d = dst + img_chroma;
			for (i = 0; i < (int)(height / 2); i++)
				memcpy(d + (unsigned int)i * img_pitch,
				       src + (unsigned int)i * pitch, row_bytes);
		}
	}
	return VA_STATUS_SUCCESS;
}

VAStatus
vpu_vaPutImage(VADriverContextP ctx, VASurfaceID surface, VAImageID image,
		int src_x, int src_y, unsigned int src_width,
		unsigned int src_height, int dest_x, int dest_y,
		unsigned int dest_width, unsigned int dest_height)
{
	struct vpu_drv_data *dd = ctx ? ctx->pDriverData : NULL;
	struct vpu_surface_encode_info sinfo;
	unsigned int pitch, size, cap_w, cap_h, fourcc;
	int img_i = -1, i;
	void *mem = NULL;
	const uint8_t *src_base = NULL;
	unsigned int img_w, img_h, img_pitch, img_chroma, bytes, row_bytes, copy_w, copy_h;

	if (!dd || !dd->surfs)
		return VA_STATUS_ERROR_INVALID_PARAMETER;
	if (!vpu_surfaces_valid(dd->surfs, surface))
		return VA_STATUS_ERROR_INVALID_SURFACE;
	for (i = 0; i < dd->img_n; i++) {
		if (dd->img_ids[i] == image) {
			src_base = dd->img_data[i];
			img_i = i;
			break;
		}
	}
	if (!src_base)
		return VA_STATUS_ERROR_INVALID_IMAGE;
	if (vpu_surfaces_buffer(dd->surfs, surface, &mem, &pitch, &size,
				&cap_w, &cap_h, &fourcc) || !mem)
		return VA_STATUS_ERROR_INVALID_SURFACE;
	if (dd->img_fourcc[img_i] != fourcc)
		return VA_STATUS_ERROR_OPERATION_FAILED;

	img_w = dd->img_ws[img_i];
	img_h = dd->img_hs[img_i];
	img_pitch = vpu_surface_pitch(img_w, fourcc);
	img_chroma = img_pitch * ALIGN(img_h, 32);
	bytes = vpu_fourcc_is_rgb32(fourcc) ? 4 :
		(fourcc == VA_FOURCC_P010 ? 2 : 1);
	copy_w = src_width < dest_width ? src_width : dest_width;
	copy_h = src_height < dest_height ? src_height : dest_height;
	if (src_x < 0 || src_y < 0 || dest_x < 0 || dest_y < 0 ||
	    (!vpu_fourcc_is_rgb32(fourcc) &&
	     ((src_x | src_y | dest_x | dest_y | copy_w | copy_h) & 1)) ||
	    (unsigned int)src_x + copy_w > img_w ||
	    (unsigned int)src_y + copy_h > img_h ||
	    (unsigned int)dest_x + copy_w > cap_w ||
	    (unsigned int)dest_y + copy_h > cap_h)
		return VA_STATUS_ERROR_INVALID_PARAMETER;

	if (vpu_surfaces_get_encode_info(dd->surfs, surface, &sinfo) == 0 &&
	    sinfo.is_dmabuf && sinfo.fd >= 0) {
		struct dma_buf_sync sync = { .flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_WRITE };
		(void)ioctl(sinfo.fd, DMA_BUF_IOCTL_SYNC, &sync);
	} else {
		sinfo.is_dmabuf = 0;
	}

	row_bytes = copy_w * bytes;
	for (i = 0; i < (int)copy_h; i++)
		memcpy((uint8_t *)mem + (unsigned int)(dest_y + i) * pitch + (unsigned int)dest_x * bytes,
		       src_base + (unsigned int)(src_y + i) * img_pitch + (unsigned int)src_x * bytes,
		       row_bytes);
	if (!vpu_fourcc_is_rgb32(fourcc)) {
		for (i = 0; i < (int)(copy_h / 2); i++)
			memcpy((uint8_t *)mem + pitch * cap_h + (unsigned int)(dest_y / 2 + i) * pitch + (unsigned int)dest_x * bytes,
			       src_base + img_chroma + (unsigned int)(src_y / 2 + i) * img_pitch + (unsigned int)src_x * bytes,
			       row_bytes);
	}

	if (sinfo.is_dmabuf && sinfo.fd >= 0) {
		struct dma_buf_sync sync = { .flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_WRITE };
		(void)ioctl(sinfo.fd, DMA_BUF_IOCTL_SYNC, &sync);
	}
	return VA_STATUS_SUCCESS;
}
