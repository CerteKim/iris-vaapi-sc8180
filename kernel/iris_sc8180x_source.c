// SPDX-License-Identifier: GPL-2.0-only
/* Initial source discovery for negotiated8-bit copied-buffer geometry. */
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include "iris_instance.h"
#include "iris_sc8180x_boot.h"
#include "iris_sc8180x_frame.h"

void iris_sc_v4l2_source_init(struct iris_inst *inst)
{
 if (!inst->core->sc8180x_source_change)
  return;
 inst->sc_source_seen = inst->sc_first_ready = false;
 inst->sc_first_src = NULL;
 inst->sc_first_frame = NULL;
 inst->m2m_ctx->ignore_cap_streaming = true;
 v4l2_m2m_set_src_buffered(inst->m2m_ctx, true);
 v4l2_m2m_set_dst_buffered(inst->m2m_ctx, true);
}

bool iris_sc_v4l2_source_ready(struct iris_inst *inst)
{
 if (!READ_ONCE(inst->sc_source_seen))
  return v4l2_m2m_num_src_bufs_ready(inst->m2m_ctx) != 0;
 if (READ_ONCE(inst->sc_first_ready))
  return vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) &&
         v4l2_m2m_num_dst_bufs_ready(inst->m2m_ctx) != 0;
 return true; /* Normal framework SOURCE/CAPTURE checks are restored. */
}

/* Called only after the frame worker is quiescent, before vb2/file teardown. */
void iris_sc_v4l2_source_cancel(struct iris_inst *inst)
{
 struct vb2_v4l2_buffer *src;
 void *frame;
 if (!inst->core->sc8180x_source_change)
  return;
 mutex_lock(&inst->lock);
 src = inst->sc_first_src;
 frame = inst->sc_first_frame;
 inst->sc_first_src = NULL;
 inst->sc_first_frame = NULL;
 inst->sc_first_ready = false;
 mutex_unlock(&inst->lock);
 if (src)
  v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
 kvfree(frame);
}

static void sc_source_parse(struct iris_inst *inst)
{
 struct vb2_v4l2_buffer *src;
 struct v4l2_event event = {.type = V4L2_EVENT_SOURCE_CHANGE};
 void *frame = kvzalloc(inst->sc_format.capture_size, GFP_KERNEL);
 const void *input = NULL;
 unsigned long bytes = 0;
 int ret;
 mutex_lock(&inst->lock);
 src = v4l2_m2m_src_buf_remove(inst->m2m_ctx);
 if (src && src->vb2_buf.num_planes == 1 && !src->vb2_buf.planes[0].data_offset &&
     !inst->sc_drain_canceled) {
  bytes = vb2_get_plane_payload(&src->vb2_buf, 0);
  if (bytes && bytes <= vb2_plane_size(&src->vb2_buf, 0))
   input = vb2_plane_vaddr(&src->vb2_buf, 0);
 }
 mutex_unlock(&inst->lock);
 ret = !frame ? -ENOMEM : !input ? -EINVAL :
       iris_sc_v4l2_decode_buffer(inst, input, bytes, frame, inst->sc_format.capture_size);
 mutex_lock(&inst->lock);
 if (!ret && inst->sc_drain_canceled)
  ret = -ECANCELED;
 if (!ret) {
  /* Backend success means the real sequence packet and image were verified.
   * The negotiated profile fixes this file geometry; advertise its padded layout.
   * No client CAPTURE is completed before allocation/STREAMON.
   */
  inst->fmt_src->fmt.pix_mp.width = inst->sc_format.width;
  inst->fmt_src->fmt.pix_mp.height = inst->sc_format.height;
  inst->fmt_dst->fmt.pix_mp.width = inst->sc_format.stride;
  inst->fmt_dst->fmt.pix_mp.height = inst->sc_format.scanlines;
  inst->fmt_dst->fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
  inst->fmt_dst->fmt.pix_mp.num_planes = 1;
  inst->fmt_dst->fmt.pix_mp.plane_fmt[0].bytesperline = inst->sc_format.stride;
  inst->fmt_dst->fmt.pix_mp.plane_fmt[0].sizeimage = inst->sc_format.capture_size;
  inst->crop.left = inst->crop.top = 0;
  inst->crop.width = inst->sc_format.width;
  inst->crop.height = inst->sc_format.height;
  inst->sc_first_src = src;
  inst->sc_first_frame = frame;
  inst->sc_source_seen = inst->sc_first_ready = true;
  inst->core->sc_staged_frames++;
  inst->core->sc_source_events++;
  event.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
  v4l2_event_queue_fh(&inst->fh, &event);
 }
 mutex_unlock(&inst->lock);
 if (ret) {
  if (src)
   v4l2_m2m_buf_done(src, VB2_BUF_STATE_ERROR);
  kvfree(frame);
  iris_sc_v4l2_frame_returned(inst, ret);
 }
 v4l2_m2m_job_finish(inst->m2m_dev, inst->m2m_ctx);
}

static void sc_source_deliver(struct iris_inst *inst)
{
 struct vb2_v4l2_buffer *src, *dst;
 void *frame, *capture = NULL;
 int ret = -EINVAL;
 mutex_lock(&inst->lock);
 src = inst->sc_first_src;
 frame = inst->sc_first_frame;
 dst = v4l2_m2m_dst_buf_remove(inst->m2m_ctx);
 inst->sc_first_src = NULL;
 inst->sc_first_frame = NULL;
 inst->sc_first_ready = false;
 if (src && frame && dst && dst->vb2_buf.num_planes == 1 &&
     !dst->vb2_buf.planes[0].data_offset &&
     vb2_plane_size(&dst->vb2_buf, 0) >= inst->sc_format.capture_size && !inst->sc_drain_canceled)
  capture = vb2_plane_vaddr(&dst->vb2_buf, 0);
 if (capture) {
  memcpy(capture, frame, inst->sc_format.capture_size);
  dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
  dst->field = V4L2_FIELD_NONE;
  dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
  dst->flags |= inst->sc_frame_keyframe ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
  dst->sequence = inst->sequence_cap++;
  src->sequence = inst->sequence_out++;
  vb2_set_plane_payload(&dst->vb2_buf, 0, inst->sc_format.capture_size);
  inst->core->sc_staged_deliveries++;
  ret = 0;
 } else if (dst) {
  vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
 }
 inst->m2m_ctx->ignore_cap_streaming = false;
 v4l2_m2m_set_src_buffered(inst->m2m_ctx, false);
 v4l2_m2m_set_dst_buffered(inst->m2m_ctx, false);
 mutex_unlock(&inst->lock);
 if (src)
  v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 if (dst)
  v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 kvfree(frame);
 iris_sc_v4l2_frame_returned(inst, ret);
 v4l2_m2m_job_finish(inst->m2m_dev, inst->m2m_ctx);
}

bool iris_sc_v4l2_source_work(struct iris_inst *inst)
{
 if (!inst->core->sc8180x_source_change)
  return false;
 if (!READ_ONCE(inst->sc_source_seen))
  sc_source_parse(inst);
 else if (READ_ONCE(inst->sc_first_ready))
  sc_source_deliver(inst);
 else
  return false;
 return true;
}
