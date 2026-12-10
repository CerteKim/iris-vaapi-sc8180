// SPDX-License-Identifier: GPL-2.0-only
/* Bounded H264/HEVC V4L2 pairs; private firmware DMA is copied. */
#include <linux/workqueue.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-event.h>
#include "iris_instance.h"
#include "iris_sc8180x_boot.h"
#include "iris_sc8180x_async.h"
#include "iris_sc8180x_enc.h"
#include "iris_sc8180x_frame.h"

int iris_sc_v4l2_try_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *cmd)
{
 struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
 (void)fh;
 if (!inst->core->sc8180x_eos_test)
  return -ENOTTY;
 if ((cmd->cmd != V4L2_DEC_CMD_STOP &&
      !(inst->core->sc8180x_resume && cmd->cmd == V4L2_DEC_CMD_START)) || cmd->flags || cmd->stop.pts)
  return -EINVAL;
 return 0;
}

int iris_sc_v4l2_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
 struct iris_inst *inst = container_of(fh, struct iris_inst, fh);
 if (!inst->core->sc8180x_eos_test)
  return -ENOTTY;
 if (sub->id || sub->flags)
  return -EINVAL;
 if (sub->type == V4L2_EVENT_SOURCE_CHANGE && inst->core->sc8180x_source_change)
  return v4l2_src_change_event_subscribe(fh, sub);
 if (sub->type != V4L2_EVENT_EOS)
  return -EINVAL;
 return v4l2_event_subscribe(fh, sub, 1, NULL);
}

int iris_sc_v4l2_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *cmd)
{
 struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
 struct vb2_v4l2_buffer *dst;
 struct v4l2_event event = {.type = V4L2_EVENT_EOS};
 unsigned long flags;
 int ret = iris_sc_v4l2_try_decoder_cmd(file, fh, cmd);
 if (ret)
  return ret;
 if(inst->core->sc8180x_reorder)return iris_sc_async_stop(inst);
 if (cmd->cmd == V4L2_DEC_CMD_START)
  return iris_sc_v4l2_async_start(inst);
 if (!vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx)) ||
     !vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)))
  return 0;
 if (inst->core->sc8180x_async_drain)
  return iris_sc_v4l2_async_stop(inst);
 /* Never wait for work while holding inst->lock. The ioctl mutex serializes
  * submissions; close the scheduling gate before publishing EOS below.
  */
 flush_work(&inst->sc_frame_work);
 mutex_lock(&inst->lock);
 if (inst->sc_drain_attempted || (inst->core->sc8180x_stream_test ?
     (!inst->sc_frame_jobs || inst->sc_frame_jobs > 256) : inst->sc_frame_jobs != 24) ||
     v4l2_m2m_num_src_bufs_ready(inst->m2m_ctx) ||
     v4l2_m2m_num_dst_bufs_ready(inst->m2m_ctx) != 1) {
  mutex_unlock(&inst->lock);
  return -EBUSY;
 }
 dst = v4l2_m2m_dst_buf_remove(inst->m2m_ctx);
 spin_lock_irqsave(&inst->sc_frame_lock, flags);
 WRITE_ONCE(inst->sc_frame_consumed, true);
 spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 inst->sc_drain_attempted = true;
 mutex_unlock(&inst->lock);
 ret = iris_sc_v4l2_drain(inst);
 vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
 if (!ret) {
  dst->vb2_buf.timestamp = 0;
  dst->field = V4L2_FIELD_NONE;
  dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
  dst->flags |= V4L2_BUF_FLAG_LAST;
  dst->sequence = inst->sequence_cap++;
  v4l2_event_queue_fh(&inst->fh, &event);
 }
 v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 return ret;
}

void iris_sc_v4l2_cancel_frame(struct iris_inst *inst)
{
 unsigned long flags;
 if (inst->core->sc8180x_reorder) {
  if (inst->domain == ENCODER)
   iris_sc_enc_cancel(inst);
  else
   iris_sc_async_cancel(inst);
  return;
 }
 iris_sc_v4l2_drain_cancel(inst);
 /* Serialize the final queue_work against close/abort before draining it. */
 spin_lock_irqsave(&inst->sc_frame_lock, flags);
 WRITE_ONCE(inst->sc_frame_consumed, true);
 spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 /* Pending work has not removed buffers or touched firmware. Running work
  * finishes its bounded waits and calls job_finish itself. Never double-finish.
  */
 if (cancel_work_sync(&inst->sc_frame_work))
  v4l2_m2m_job_finish(inst->m2m_dev, inst->m2m_ctx);
 iris_sc_v4l2_source_cancel(inst);
}

void iris_sc_v4l2_frame_work(struct work_struct *work)
{
 struct iris_inst *inst = container_of(work, struct iris_inst, sc_frame_work);
 struct vb2_v4l2_buffer *src, *dst;
 const void *input = NULL;
 void *capture = NULL;
 unsigned long bytes = 0, size = 0;
 int ret;

 if (iris_sc_v4l2_source_work(inst))
  return;
 mutex_lock(&inst->lock);
 src = v4l2_m2m_src_buf_remove(inst->m2m_ctx);
 dst = v4l2_m2m_dst_buf_remove(inst->m2m_ctx);
 if (src && dst && src->vb2_buf.num_planes == 1 && dst->vb2_buf.num_planes == 1 &&
     !src->vb2_buf.planes[0].data_offset && !dst->vb2_buf.planes[0].data_offset) {
  bytes = vb2_get_plane_payload(&src->vb2_buf, 0);
  size = vb2_plane_size(&dst->vb2_buf, 0);
  if (bytes <= vb2_plane_size(&src->vb2_buf, 0)) {
   input = vb2_plane_vaddr(&src->vb2_buf, 0);
   capture = vb2_plane_vaddr(&dst->vb2_buf, 0);
  }
 }
 mutex_unlock(&inst->lock);

 ret = iris_sc_v4l2_decode_buffer(inst, input, bytes, capture, size);
 if (!ret) {
  dst->vb2_buf.timestamp = src->vb2_buf.timestamp;
  dst->field = V4L2_FIELD_NONE;
  dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
  dst->flags |= inst->sc_frame_keyframe ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
  dst->sequence = inst->sequence_cap++;
  src->sequence = inst->sequence_out++;
  vb2_set_plane_payload(&dst->vb2_buf, 0, inst->sc_format.capture_size);
 } else if (dst) {
  vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
 }
 if (src)
  v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 if (dst)
  v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 iris_sc_v4l2_frame_returned(inst, ret);
 v4l2_m2m_job_finish(inst->m2m_dev, inst->m2m_ctx);
}
