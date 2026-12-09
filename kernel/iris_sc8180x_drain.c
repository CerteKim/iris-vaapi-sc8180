// SPDX-License-Identifier: GPL-2.0-only
/* Stage84: drain all accepted OUTPUT buffers without blocking the ioctl. */
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include "iris_instance.h"
#include "iris_sc8180x_boot.h"
#include "iris_sc8180x_async.h"
#include "iris_sc8180x_pool.h"

static void sc_async_drain_work(struct work_struct *work)
{
 struct iris_inst *inst = container_of(work, struct iris_inst, sc_drain_work);
 struct vb2_v4l2_buffer *dst;
 struct v4l2_event event = {.type = V4L2_EVENT_EOS};
 int ret;
 mutex_lock(&inst->lock);
 if (inst->sc_drain_canceled) {
  mutex_unlock(&inst->lock);
  return;
 }
 dst = v4l2_m2m_dst_buf_remove(inst->m2m_ctx);
 mutex_unlock(&inst->lock);
 if (!dst)
  return; /* A concurrent streamoff canceled the queue. */
 ret = iris_sc_v4l2_drain(inst);
 mutex_lock(&inst->lock);
 vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
 if (!ret && !inst->sc_drain_canceled) {
  dst->vb2_buf.timestamp = 0;
  dst->field = V4L2_FIELD_NONE;
  dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME | V4L2_BUF_FLAG_BFRAME);
  dst->flags |= V4L2_BUF_FLAG_LAST;
  dst->sequence = inst->sequence_cap++;
  inst->core->sc_async_completed++;
  inst->sc_drain_finished = true;
  v4l2_event_queue_fh(&inst->fh, &event);
 } else {
  ret = ret ? ret : -ECANCELED;
 }
 v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
 mutex_unlock(&inst->lock);
}

/* inst->lock protects the accepted-input boundary and drain scheduling.
 * The ioctl mutex serializes QBUF against STOP; worker completion never needs it.
 */
static void sc_maybe_async_drain(struct iris_inst *inst)
{
 unsigned long flags;
 mutex_lock(&inst->lock);
 if (inst->sc_drain_requested && !inst->sc_drain_attempted && !inst->sc_drain_canceled &&
     inst->sc_frames_returned == inst->sc_drain_target &&
     !v4l2_m2m_num_src_bufs_ready(inst->m2m_ctx) &&
     v4l2_m2m_num_dst_bufs_ready(inst->m2m_ctx) &&
     vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx)) &&
     vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx))) {
  inst->sc_drain_attempted = true;
  spin_lock_irqsave(&inst->sc_frame_lock, flags);
  WRITE_ONCE(inst->sc_frame_consumed, true);
  schedule_work(&inst->sc_drain_work);
  spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 }
 mutex_unlock(&inst->lock);
}

void iris_sc_v4l2_drain_init(struct iris_inst *inst)
{
 if (inst->core->sc8180x_async_drain)
  INIT_WORK(&inst->sc_drain_work, sc_async_drain_work);
}

void iris_sc_v4l2_drain_cancel(struct iris_inst *inst)
{
 unsigned long flags;
 if (!inst->core->sc8180x_async_drain)
  return;
 mutex_lock(&inst->lock);
 inst->sc_drain_canceled = true;
 spin_lock_irqsave(&inst->sc_frame_lock, flags);
 WRITE_ONCE(inst->sc_frame_consumed, true);
 spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 mutex_unlock(&inst->lock);
 /* A queued worker has not removed CAPTURE. A running worker owns it and
  * returns ERROR if canceled. Wait before the queues/filehandle can disappear.
  */
 cancel_work_sync(&inst->sc_drain_work);
}

void iris_sc_v4l2_frame_returned(struct iris_inst *inst, int ret)
{
 unsigned long flags;
 if (!inst->core->sc8180x_async_drain)
  return;
 mutex_lock(&inst->lock);
 if (ret) {
  inst->sc_drain_canceled = true;
  spin_lock_irqsave(&inst->sc_frame_lock, flags);
  WRITE_ONCE(inst->sc_frame_consumed, true);
  spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 } else
  inst->sc_frames_returned++;
 mutex_unlock(&inst->lock);
 sc_maybe_async_drain(inst);
}

int iris_sc_v4l2_async_stop(struct iris_inst *inst)
{
 int ret = 0;
 mutex_lock(&inst->lock);
 if (inst->sc_drain_requested || inst->sc_drain_canceled || !inst->sc_source_queued ||
     inst->sc_source_queued > SC_STREAM_LIMIT(inst->core) || inst->sc_frames_returned > inst->sc_source_queued) {
  ret = -EBUSY;
 } else {
  inst->sc_drain_target = inst->sc_source_queued;
  inst->sc_drain_requested = true;
  inst->core->sc_async_stops++;
  inst->core->sc_async_pending += inst->sc_drain_target - inst->sc_frames_returned;
  dev_info(inst->core->dev, "SC8180X queued STOP target=%llu returned=%llu pending=%llu; ioctl returns before EOS\n",
           inst->sc_drain_target, inst->sc_frames_returned, inst->sc_drain_target - inst->sc_frames_returned);
 }
 mutex_unlock(&inst->lock);
 if (!ret)
  sc_maybe_async_drain(inst);
 return ret;
}

int iris_sc_v4l2_queued_qbuf(struct file *file, void *fh, struct v4l2_buffer *buffer)
{
 struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
 bool source = V4L2_TYPE_IS_OUTPUT(buffer->type);
 bool held;
 int ret;
 if(inst->core->sc8180x_reorder)return iris_sc_async_qbuf(file,fh,buffer);
 if (!inst->core->sc8180x_async_drain)
  return v4l2_m2m_ioctl_qbuf(file, fh, buffer);
 mutex_lock(&inst->lock);
 held = source && inst->core->sc8180x_resume && inst->sc_drain_finished &&
        v4l2_m2m_get_dst_vq(inst->m2m_ctx)->last_buffer_dequeued;
 if (inst->sc_drain_canceled || (source && ((inst->sc_drain_requested && !held) || inst->sc_source_queued >= SC_STREAM_LIMIT(inst->core)))) {
  if (source && inst->sc_drain_requested)
   inst->core->sc_async_rejected++;
  mutex_unlock(&inst->lock);
  return -EBUSY;
 }
 mutex_unlock(&inst->lock);
 ret = v4l2_m2m_ioctl_qbuf(file, fh, buffer);
 if (!ret) {
  mutex_lock(&inst->lock);
  if (source)
   inst->sc_source_queued++;
  if (held)
   inst->core->sc_held_sources++;
  mutex_unlock(&inst->lock);
  sc_maybe_async_drain(inst);
 }
 return ret;
}

/* Legacy Iris1 has no session_resume_drain command. Restore the one EOS
 * OUTPUT2 credit, preserve DPBs/sequence, then reopen the existing m2m gate.
 */
int iris_sc_v4l2_async_start(struct iris_inst *inst)
{
 struct vb2_queue *dst = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
 unsigned long flags;
 int ret;
 mutex_lock(&inst->lock);
 if (!inst->core->sc8180x_resume || inst->sc_drain_canceled) {
  mutex_unlock(&inst->lock);
  return -EBUSY;
 }
 if (!inst->sc_drain_requested) {
  inst->core->sc_start_noops++;
  mutex_unlock(&inst->lock);
  return 0;
 }
 if (!inst->sc_drain_finished || !dst->last_buffer_dequeued ||
     inst->sc_frames_returned != inst->sc_drain_target ||
     !vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx)) || !vb2_is_streaming(dst)) {
  mutex_unlock(&inst->lock);
  return -EBUSY;
 }
 mutex_unlock(&inst->lock);
 /* LAST has been dequeued. Wait for its publisher to release inst before
  * changing drain state; never flush work with the instance mutex held.
  */
 flush_work(&inst->sc_frame_work);
 flush_work(&inst->sc_drain_work);
 ret = iris_sc_v4l2_resume(inst);
 if (ret)
  return ret;
 mutex_lock(&inst->lock);
 vb2_clear_last_buffer_dequeued(dst);
 inst->sc_drain_requested = inst->sc_drain_attempted = inst->sc_drain_finished = false;
 inst->sc_drain_target = 0;
 spin_lock_irqsave(&inst->sc_frame_lock, flags);
 WRITE_ONCE(inst->sc_frame_consumed, false);
 spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 inst->core->sc_decoder_restarts++;
 mutex_unlock(&inst->lock);
 v4l2_m2m_try_schedule(inst->m2m_ctx);
 return 0;
}
