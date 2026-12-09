// SPDX-License-Identifier: GPL-2.0-only
/* Input EBD, display output and terminal EOS are independent queue events. */
#ifdef SC_PIPE_HOST_TEST
#include "test_async_shim.h"
#else
#include <linux/jiffies.h>
#include <linux/workqueue.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-event.h>
#include "iris_instance.h"
#include "iris_common.h"
#include "iris_sc8180x_async.h"
#include "iris_sc8180x_pipe.h"
#endif

static void sc_async_source(struct iris_inst *inst)
{
 struct v4l2_event event={.type=V4L2_EVENT_SOURCE_CHANGE};
 struct sc_decode_format *f=&inst->sc_format;
 mutex_lock(&inst->lock);
 if(!inst->sc_source_seen) {
  inst->fmt_src->fmt.pix_mp.width=f->width;inst->fmt_src->fmt.pix_mp.height=f->height;
  inst->fmt_dst->fmt.pix_mp.width=f->stride/sc_format_sample_bytes(f);
  inst->fmt_dst->fmt.pix_mp.height=f->scanlines;
  inst->fmt_dst->fmt.pix_mp.plane_fmt[0].bytesperline=f->stride;
  inst->fmt_dst->fmt.pix_mp.plane_fmt[0].sizeimage=f->capture_size;
  inst->crop.width=f->width;inst->crop.height=f->height;
  inst->sc_source_seen=true;inst->core->sc_source_events++;
  event.u.src_change.changes=V4L2_EVENT_SRC_CH_RESOLUTION;
  v4l2_event_queue_fh(&inst->fh,&event);
 }
 mutex_unlock(&inst->lock);
}

static bool sc_dst_done_empty(struct iris_inst *inst)
{
#ifdef SC_PIPE_HOST_TEST
 return true;
#else
 struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(inst->m2m_ctx);
 unsigned long flags;
 bool empty;

 if (!vb2_is_streaming(dst_vq))
  return true;
 spin_lock_irqsave(&dst_vq->done_lock, flags);
 empty = list_empty(&dst_vq->done_list);
 spin_unlock_irqrestore(&dst_vq->done_lock, flags);
 return empty;
#endif
}

static void sc_async_finish_capture(struct iris_inst *inst, struct vb2_v4l2_buffer *buffer,
                                    u64 stamp, u32 kind, u32 frame_w, u32 frame_h,
                                    bool last, int ret)
{
 struct v4l2_event eos={.type=V4L2_EVENT_EOS};
#ifndef SC_PIPE_HOST_TEST
   if (inst->sc_output2_handoff)
    vb2_set_plane_payload(&buffer->vb2_buf, 0, 0);
   else
#endif
    vb2_set_plane_payload(&buffer->vb2_buf,0,ret || last?0:inst->sc_format.capture_size);
   if(!ret) {
#ifndef SC_PIPE_HOST_TEST
    if (!last) {
     struct iris_buffer *ibuf = to_iris_buffer(buffer);
     u32 vis_w = (frame_w && frame_w < inst->sc_format.width) ? frame_w : inst->sc_format.width;
     u32 vis_h = (frame_h && frame_h < inst->sc_format.height) ? frame_h : inst->sc_format.height;
     bool crop_changed = false;

     ibuf->crop.left = 0;
     ibuf->crop.top = 0;
     ibuf->crop.width = vis_w;
     ibuf->crop.height = vis_h;
     mutex_lock(&inst->lock);
     if (inst->sc_source_seen &&
         (inst->crop.width != vis_w || inst->crop.height != vis_h)) {
      inst->crop.left = 0;
      inst->crop.top = 0;
      inst->crop.width = vis_w;
      inst->crop.height = vis_h;
      crop_changed = true;
     }
     mutex_unlock(&inst->lock);
     if (crop_changed) {
      struct v4l2_event ev = { .type = V4L2_EVENT_SOURCE_CHANGE };

      ev.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
      v4l2_event_queue_fh(&inst->fh, &ev);
     }
    }
#endif
    buffer->vb2_buf.timestamp=last?0:stamp;
    buffer->field=V4L2_FIELD_NONE;buffer->sequence=inst->sequence_cap++;
    buffer->flags&=~(V4L2_BUF_FLAG_KEYFRAME|V4L2_BUF_FLAG_PFRAME|V4L2_BUF_FLAG_BFRAME|V4L2_BUF_FLAG_LAST);
    buffer->flags|=last?V4L2_BUF_FLAG_LAST:(kind==1 || kind==8)?V4L2_BUF_FLAG_KEYFRAME:kind==4?V4L2_BUF_FLAG_BFRAME:V4L2_BUF_FLAG_PFRAME;
    if(last){inst->sc_drain_finished=true;v4l2_event_queue_fh(&inst->fh,&eos);}
   }
 v4l2_m2m_buf_done(buffer, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void sc_async_worker(struct work_struct *work)
{
 struct iris_inst *inst=container_of(to_delayed_work(work),struct iris_inst,sc_async_work);
 struct sc_async_progress p = {};
 struct vb2_v4l2_buffer *buffer;
 u64 stamp=0;u32 kind=0,frame_w=0,frame_h=0;bool last,source,stop;int ret=0;
 void *data;u32 bytes;
 for(;;) {
  struct vb2_v4l2_buffer *paired = NULL;
  struct sc_async_capture previous = {};

  iris_sc_async_progress(inst,&p);
  mutex_lock(&inst->lock);
  if(inst->sc_drain_canceled){mutex_unlock(&inst->lock);return;}
  if(p.error){mutex_unlock(&inst->lock);ret=p.error;break;}
  buffer=NULL;source=false;last=false;
  if(inst->sc_source_seen && !p.drc_wait_capture &&
     vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) &&
     (p.queued || p.last_ready)) {
   buffer=v4l2_m2m_dst_buf_remove(inst->m2m_ctx);last=p.last_ready;
  }
  if((!buffer || (p.pair_ready && !last)) && !p.eos_sent && !p.drc_pending &&
     !inst->sc_drc_src_buf && !p.output2_input_paused && p.active<SC_PIPE_CREDITS &&
     vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx))) {
   struct vb2_v4l2_buffer *input = v4l2_m2m_src_buf_remove(inst->m2m_ctx);
   if (input) {
    paired = buffer;
    buffer = input;
    source = true;
   }
  }
  stop=inst->sc_drain_requested && !p.eos_sent && !p.drc_pending && !inst->sc_drc_src_buf &&
       p.submitted==inst->sc_drain_target && p.acked==p.submitted &&
       !v4l2_m2m_num_src_bufs_ready(inst->m2m_ctx);
  mutex_unlock(&inst->lock);
  if(!buffer) {
   if (p.drc_pending && !p.queued) {
    int drc_ret = iris_sc_async_drc_step(inst, sc_dst_done_empty(inst));

    if (drc_ret < 0) {
     ret = drc_ret;
     break;
    }
    if (drc_ret == SC_ASYNC_DRC_PENDING) {
     struct vb2_v4l2_buffer *drc_src;

     mutex_lock(&inst->lock);
     drc_src = inst->sc_drc_src_buf;
     inst->sc_drc_src_buf = NULL;
     if (drc_src) {
      drc_src->sequence = inst->sequence_out++;
      inst->sc_frames_returned++;
     }
     mutex_unlock(&inst->lock);
     if (drc_src)
      v4l2_m2m_buf_done(drc_src, VB2_BUF_STATE_DONE);
     continue;
    }
    return;
   }
   if(stop) {
    ret=iris_sc_async_eos(inst);
    if(ret)break;
    inst->sc_async_eos_deadline=jiffies+msecs_to_jiffies(5000);
    continue;
   }
   if(p.eos_sent && !p.last_ready && !inst->sc_drain_finished &&
      (p.received!=p.submitted || !p.eos_replied)) {
    unsigned long irqflags;
    if(time_after_eq(jiffies,inst->sc_async_eos_deadline)){ret=-ETIMEDOUT;break;}
    /* Do not overwrite an IRQ/QBUF's immediate wake with the watchdog. */
    spin_lock_irqsave(&inst->sc_frame_lock,irqflags);
    iris_sc_async_progress(inst,&p);
    if(!inst->sc_drain_canceled)
     mod_delayed_work(system_unbound_wq,&inst->sc_async_work,
      p.error || ((p.queued || p.last_ready) && vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) &&
       v4l2_m2m_num_dst_bufs_ready(inst->m2m_ctx)) || time_after_eq(jiffies,inst->sc_async_eos_deadline)?
       0:inst->sc_async_eos_deadline-jiffies);
    spin_unlock_irqrestore(&inst->sc_frame_lock,irqflags);
   }
   return;
  }
  data=buffer->vb2_buf.num_planes==1 && !buffer->vb2_buf.planes[0].data_offset?
       vb2_plane_vaddr(&buffer->vb2_buf,0):NULL;
  bytes=source?vb2_get_plane_payload(&buffer->vb2_buf,0):vb2_plane_size(&buffer->vb2_buf,0);
  if (paired && paired->vb2_buf.num_planes == 1 && !paired->vb2_buf.planes[0].data_offset) {
   previous.data = vb2_plane_vaddr(&paired->vb2_buf, 0);
   previous.size = vb2_plane_size(&paired->vb2_buf, 0);
  }
  if((paired && !previous.data) || !data || (source && bytes>vb2_plane_size(&buffer->vb2_buf,0)))ret=-EINVAL;
  else if(last)ret=iris_sc_async_last(inst)?0:-EPROTO;
  else if(source)ret=iris_sc_async_submit(inst,data,bytes,buffer->vb2_buf.timestamp,
                                          paired ? &previous : NULL);
  else ret=iris_sc_async_read(inst,data,bytes,&stamp,&kind,&frame_w,&frame_h);
  if (source && ret == SC_ASYNC_DRC_PENDING) {
   mutex_lock(&inst->lock);
   inst->sc_drc_src_buf = buffer;
   mutex_unlock(&inst->lock);
   if (paired)
    sc_async_finish_capture(inst, paired, previous.stamp, previous.kind,
                            previous.frame_w, previous.frame_h, false, 0);
   ret = 0;
   continue;
  }
  if(!ret && source) {
   buffer->sequence=inst->sequence_out++;
   inst->sc_frames_returned++;
   if(!inst->sc_source_seen)sc_async_source(inst);
  }
  if (source)
   v4l2_m2m_buf_done(buffer, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
  else
   sc_async_finish_capture(inst, buffer, stamp, kind, frame_w, frame_h, last, ret);
  if (paired)
   sc_async_finish_capture(inst, paired, previous.stamp, previous.kind,
                           previous.frame_w, previous.frame_h, false, ret);
  if(ret || last)break;
 }
 if(ret) {
  struct vb2_v4l2_buffer *drc_src;

  iris_sc_async_fault(inst,ret);
  mutex_lock(&inst->lock);
  inst->sc_drain_canceled=true;
  drc_src = inst->sc_drc_src_buf;
  inst->sc_drc_src_buf = NULL;
  if (drc_src)
   v4l2_m2m_buf_done(drc_src, VB2_BUF_STATE_ERROR);
  vb2_queue_error(v4l2_m2m_get_src_vq(inst->m2m_ctx));
  vb2_queue_error(v4l2_m2m_get_dst_vq(inst->m2m_ctx));
  iris_helper_buffers_done(inst,V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,VB2_BUF_STATE_ERROR);
  iris_helper_buffers_done(inst,V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,VB2_BUF_STATE_ERROR);
  mutex_unlock(&inst->lock);
 }
}

void iris_sc_async_init(struct iris_inst *inst)
{
 INIT_DELAYED_WORK(&inst->sc_async_work,sc_async_worker);
}
void iris_sc_async_wake(struct iris_inst *inst)
{
 unsigned long flags;
 if(!inst || !inst->core->sc8180x_reorder)return;
 spin_lock_irqsave(&inst->sc_frame_lock,flags);
 if(!inst->sc_drain_canceled)mod_delayed_work(system_unbound_wq,&inst->sc_async_work,0);
 spin_unlock_irqrestore(&inst->sc_frame_lock,flags);
}
void iris_sc_async_cancel(struct iris_inst *inst)
{
 unsigned long flags;
 spin_lock_irqsave(&inst->sc_frame_lock,flags);
 WRITE_ONCE(inst->sc_drain_canceled,true);
 spin_unlock_irqrestore(&inst->sc_frame_lock,flags);
 cancel_delayed_work_sync(&inst->sc_async_work);
}
int iris_sc_async_streamon(struct file *file,void *fh,enum v4l2_buf_type type)
{
 struct iris_inst *inst=container_of(file->private_data,struct iris_inst,fh);
 int ret=v4l2_m2m_ioctl_streamon(file,fh,type);
 if(!ret && inst->core->sc8180x_reorder) {
  if (V4L2_TYPE_IS_CAPTURE(type))
   iris_sc_async_drc_capture_ready(inst);
  iris_sc_async_wake(inst);
 }
 return ret;
}
int iris_sc_async_qbuf(struct file *file,void *fh,struct v4l2_buffer *buf)
{
 struct iris_inst *inst=container_of(file->private_data,struct iris_inst,fh);
 bool source=V4L2_TYPE_IS_OUTPUT(buf->type);int ret;
 mutex_lock(&inst->lock);
 ret=inst->sc_drain_canceled || (source && inst->sc_drain_requested)?-EBUSY:
     source && inst->sc_source_queued>=SC_PIPE_LIMIT?-EOVERFLOW:0;
 mutex_unlock(&inst->lock);
 if(ret)return ret;
 ret=v4l2_m2m_ioctl_qbuf(file,fh,buf);
 if(!ret) {
  mutex_lock(&inst->lock);if(source)inst->sc_source_queued++;mutex_unlock(&inst->lock);
  iris_sc_async_wake(inst);
 }
 return ret;
}
int iris_sc_async_stop(struct iris_inst *inst)
{
 int ret=0;
 mutex_lock(&inst->lock);
 if(inst->sc_drain_requested || inst->sc_drain_canceled || !inst->sc_source_queued)ret=-EBUSY;
 else {inst->sc_drain_target=inst->sc_source_queued;inst->sc_drain_requested=true;inst->core->sc_async_stops++;}
 mutex_unlock(&inst->lock);
 if(!ret)iris_sc_async_wake(inst);
 return ret;
}
