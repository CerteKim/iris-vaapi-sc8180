// SPDX-License-Identifier: GPL-2.0-only
/* SC8180X V4L2 M2M hardware video encoder worker, vb2 queue glue, and HFI command audit. */
#include <linux/jiffies.h>
#include <linux/workqueue.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "iris_common.h"
#include "iris_hfi_gen1_defines.h"
#include "iris_instance.h"
#include "iris_sc8180x_boot.h"
#include "iris_sc8180x_enc.h"
#include "iris_sc8180x_format.h"

#define SC_ENC_MAX_INT_BYTES	(128u * 1024u * 1024u)
#define SC_ENC_MAX_BUF_BYTES	(64u * 1024u * 1024u)
#define SC_ENC_IOVA_MIN		0x25800000u
#define SC_ENC_IOVA_MAX		0xdf000000u
#define SC_ENC_CP_NP_MIN	0x01000000u
#define SC_ENC_CP_NP_MAX	0x25800000u

#ifndef HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME
#define HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME	0x2006004u
#endif
#ifndef HFI_BUFFERFLAG_SYNCFRAME
#define HFI_BUFFERFLAG_SYNCFRAME	0x00000020u
#endif

static bool sc_enc_iova_valid(u32 addr, u32 size, u32 max_size)
{
	return size && size <= max_size &&
	       addr >= SC_ENC_IOVA_MIN && addr <= SC_ENC_IOVA_MAX - size;
}

static bool sc_enc_cp_np_iova_valid(u32 addr, u32 size, u32 max_size)
{
	return size && size <= max_size &&
	       addr >= SC_ENC_CP_NP_MIN && addr <= SC_ENC_CP_NP_MAX - size;
}

bool iris_sc_enc_allow_cmd(const u32 *words, u32 pkt_size)
{
	u32 ptype;

	if (pkt_size < 12 || words[0] != pkt_size || !words[2])
		return false;

	switch (words[1]) {
	case HFI_CMD_SYS_SESSION_INIT:
		return pkt_size == 20 &&
		       words[3] == HFI_SESSION_TYPE_ENC &&
		       (words[4] == HFI_VIDEO_CODEC_H264 ||
			words[4] == HFI_VIDEO_CODEC_HEVC);
	case HFI_CMD_SYS_SESSION_END:
	case HFI_CMD_SESSION_LOAD_RESOURCES:
	case HFI_CMD_SESSION_START:
	case HFI_CMD_SESSION_STOP:
	case HFI_CMD_SESSION_RELEASE_RESOURCES:
		return pkt_size == 12;
	case HFI_CMD_SESSION_GET_PROPERTY:
		return pkt_size == 20 && words[3] == 1 &&
		       words[4] == HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS;
	case HFI_CMD_SESSION_SET_PROPERTY:
		if (pkt_size < 20 || words[3] != 1)
			return false;
		ptype = words[4];
		switch (ptype) {
		case HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME:
			return pkt_size == 20;
		case HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE:
		case HFI_PROPERTY_PARAM_WORK_MODE:
		case HFI_PROPERTY_PARAM_VENC_RATE_CONTROL:
		case HFI_PROPERTY_CONFIG_VENC_SYNC_FRAME_SEQUENCE_HEADER:
			return pkt_size == 24;
		case HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT:
		case HFI_PROPERTY_CONFIG_FRAME_RATE:
		case HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT:
		case HFI_PROPERTY_CONFIG_VENC_TARGET_BITRATE:
		case HFI_PROPERTY_CONFIG_VENC_INTRA_PERIOD:
		case HFI_PROPERTY_PARAM_VENC_H264_ENTROPY_CONTROL:
		case HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL:
			return pkt_size == 28;
		case HFI_PROPERTY_PARAM_FRAME_SIZE:
		case HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL:
			return pkt_size == 32;
		case HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_INFO:
			return pkt_size == 44;
		case HFI_PROPERTY_PARAM_VENC_SESSION_QP_RANGE_V2:
			return pkt_size == 84;
		default:
			return false;
		}
	case HFI_CMD_SESSION_SET_BUFFERS:
		return pkt_size == 36 &&
		       words[3] >= HFI_BUFFER_INTERNAL_PERSIST &&
		       words[3] <= HFI_BUFFER_INTERNAL_SCRATCH_2 &&
		       !words[5] && words[6] == words[4] && words[7] == 1 &&
		       (sc_enc_iova_valid(words[8], words[4], SC_ENC_MAX_INT_BYTES) ||
			(words[3] == HFI_BUFFER_INTERNAL_PERSIST &&
			 sc_enc_cp_np_iova_valid(words[8], words[4], SC_ENC_MAX_INT_BYTES)));
	case HFI_CMD_SESSION_EMPTY_BUFFER:
		return pkt_size == 64 &&
		       !words[3] && !words[7] && !words[8] && !words[11] &&
		       !words[14] && !words[15] &&
		       !(words[6] & ~HFI_BUFFERFLAG_EOS) &&
		       words[10] <= words[9] &&
		       sc_enc_iova_valid(words[13], words[9], SC_ENC_MAX_BUF_BYTES);
	case HFI_CMD_SESSION_FILL_BUFFER:
		return pkt_size == 44 &&
		       !words[3] && !words[4] && !words[6] && !words[9] && !words[10] &&
		       sc_enc_iova_valid(words[8], words[5], SC_ENC_MAX_BUF_BYTES);
	default:
		return false;
	}
}

static void sc_enc_finish_capture(struct iris_inst *inst, struct vb2_v4l2_buffer *dst,
				  const struct sc_enc_output_info *info, int ret)
{
	struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

	vb2_set_plane_payload(&dst->vb2_buf, 0, ret ? 0 : info->filled_len);
	if (!ret) {
		dst->vb2_buf.timestamp = info->filled_len ? info->timestamp : 0;
		dst->field = V4L2_FIELD_NONE;
		dst->sequence = inst->sequence_cap++;
		dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
				V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
		if (info->filled_len) {
			if ((info->flags & HFI_BUFFERFLAG_SYNCFRAME) ||
			    info->picture_type == HFI_GEN1_PICTURE_I ||
			    info->picture_type == HFI_GEN1_PICTURE_IDR)
				dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
			else if (info->picture_type == HFI_GEN1_PICTURE_B)
				dst->flags |= V4L2_BUF_FLAG_BFRAME;
			else
				dst->flags |= V4L2_BUF_FLAG_PFRAME;
		}
		if (info->eos) {
			dst->flags |= V4L2_BUF_FLAG_LAST;
			inst->sc_drain_finished = true;
			v4l2_event_queue_fh(&inst->fh, &eos);
			v4l2_m2m_mark_stopped(inst->m2m_ctx);
		}
	}
	v4l2_m2m_buf_done(dst, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static void sc_enc_worker(struct work_struct *work)
{
	struct iris_inst *inst = container_of(to_delayed_work(work), struct iris_inst, sc_enc_work);
	struct sc_enc_progress p;
	int ret = 0;

	for (;;) {
		struct vb2_v4l2_buffer *dst = NULL, *src = NULL;
		u32 src_w = 0, src_h = 0, src_stride = 0;
		bool need_eos = false;
		bool did_work = false;

		iris_sc_enc_progress(inst, &p);

		mutex_lock(&inst->lock);
		if (inst->sc_enc_canceled) {
			mutex_unlock(&inst->lock);
			return;
		}
		if (!inst->hfi_session_opened) {
			mutex_unlock(&inst->lock);
			return;
		}
		if (p.error) {
			mutex_unlock(&inst->lock);
			ret = p.error;
			break;
		}

		if (p.ready_outputs &&
		    vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)))
			dst = v4l2_m2m_dst_buf_remove(inst->m2m_ctx);

		if (!dst && !p.eos_sent && p.free_in_slots &&
		    vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx))) {
			src = v4l2_m2m_src_buf_remove(inst->m2m_ctx);
			if (src) {
				src_w = inst->fmt_src->fmt.pix_mp.width;
				src_h = inst->fmt_src->fmt.pix_mp.height;
				src_stride = inst->fmt_src->fmt.pix_mp.plane_fmt[0].bytesperline;
			}
		}

		if (!dst && !src && inst->sc_enc_eos_requested && !p.eos_sent &&
		    p.free_in_slots && !v4l2_m2m_num_src_bufs_ready(inst->m2m_ctx))
			need_eos = true;
		mutex_unlock(&inst->lock);

		if (dst) {
			struct sc_enc_output_info info = {};
			void *vaddr = (dst->vb2_buf.num_planes == 1 &&
				       !dst->vb2_buf.planes[0].data_offset) ?
				      vb2_plane_vaddr(&dst->vb2_buf, 0) : NULL;
			u32 dsize = vb2_plane_size(&dst->vb2_buf, 0);

			ret = iris_sc_enc_pop_output(inst, vaddr, dsize, &info);
			if (ret == -EAGAIN) {
				v4l2_m2m_buf_queue(inst->m2m_ctx, dst);
				ret = 0;
				continue;
			}
			sc_enc_finish_capture(inst, dst, &info, ret);
			if (ret)
				break;
			if (!info.eos) {
				ret = iris_sc_enc_requeue_output(inst, info.slot);
				if (ret)
					break;
			}
			did_work = true;
		} else if (src) {
			void *vaddr = (src->vb2_buf.num_planes == 1 &&
				       !src->vb2_buf.planes[0].data_offset) ?
				      vb2_plane_vaddr(&src->vb2_buf, 0) : NULL;
			dma_addr_t iova = (src->vb2_buf.num_planes == 1 &&
					   !src->vb2_buf.planes[0].data_offset) ?
					  vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0) : 0;
			u32 plane_size = vb2_plane_size(&src->vb2_buf, 0);
			u32 bytesused = vb2_get_plane_payload(&src->vb2_buf, 0);
			bool held = false;

			if (!bytesused || bytesused > plane_size ||
			    (!vaddr && !iova)) {
				ret = -EINVAL;
			} else {
				src->sequence = inst->sequence_out;
				ret = iris_sc_enc_submit_frame(inst, src, vaddr, iova,
							       plane_size, bytesused,
							       src_w, src_h, src_stride,
							       src->vb2_buf.timestamp, &held);
			}
			if (ret == -EAGAIN) {
				v4l2_m2m_buf_queue(inst->m2m_ctx, src);
				ret = 0;
				return;
			}
			if (!ret)
				inst->sequence_out++;
			if (!held || ret)
				v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
			if (ret)
				break;
			did_work = true;
		} else if (need_eos) {
			ret = iris_sc_enc_submit_eos(inst);
			if (ret == -EAGAIN) {
				ret = 0;
				return;
			}
			if (ret)
				break;
			inst->sc_async_eos_deadline = jiffies + msecs_to_jiffies(5000);
			did_work = true;
		}

		if (did_work)
			continue;

		if (p.eos_sent && !p.eos_delivered && !inst->sc_drain_finished) {
			unsigned long irqflags;

			if (time_after_eq(jiffies, inst->sc_async_eos_deadline)) {
				ret = -ETIMEDOUT;
				break;
			}
			spin_lock_irqsave(&inst->sc_frame_lock, irqflags);
			iris_sc_enc_progress(inst, &p);
			if (!inst->sc_enc_canceled) {
				bool wake_now = p.error ||
					(p.ready_outputs &&
					 vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) &&
					 v4l2_m2m_num_dst_bufs_ready(inst->m2m_ctx)) ||
					time_after_eq(jiffies, inst->sc_async_eos_deadline);

				mod_delayed_work(system_dfl_wq, &inst->sc_enc_work,
						 wake_now ? 0 : inst->sc_async_eos_deadline - jiffies);
			}
			spin_unlock_irqrestore(&inst->sc_frame_lock, irqflags);
		}
		return;
	}

	if (ret) {
		iris_sc_enc_fault(inst, ret);
		mutex_lock(&inst->lock);
		inst->sc_enc_canceled = true;
		vb2_queue_error(v4l2_m2m_get_src_vq(inst->m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(inst->m2m_ctx));
		iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
					 VB2_BUF_STATE_ERROR);
		iris_helper_buffers_done(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE,
					 VB2_BUF_STATE_ERROR);
		mutex_unlock(&inst->lock);
	}
}

void iris_sc_enc_init(struct iris_inst *inst)
{
	INIT_DELAYED_WORK(&inst->sc_enc_work, sc_enc_worker);
	inst->sc_enc_canceled = false;
	inst->sc_enc_eos_requested = false;
	inst->sc_enc_queued = 0;
	if (inst->m2m_ctx) {
		inst->m2m_ctx->ignore_cap_streaming = true;
		v4l2_m2m_set_src_buffered(inst->m2m_ctx, true);
		v4l2_m2m_set_dst_buffered(inst->m2m_ctx, true);
	}
}

void iris_sc_enc_wake(struct iris_inst *inst)
{
	unsigned long flags;

	if (!inst || !inst->core->sc8180x_reorder || inst->domain != ENCODER)
		return;
	spin_lock_irqsave(&inst->sc_frame_lock, flags);
	if (!inst->sc_enc_canceled)
		mod_delayed_work(system_dfl_wq, &inst->sc_enc_work, 0);
	spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
}

void iris_sc_enc_cancel(struct iris_inst *inst)
{
	unsigned long flags;

	if (!inst || inst->domain != ENCODER)
		return;
	spin_lock_irqsave(&inst->sc_frame_lock, flags);
	WRITE_ONCE(inst->sc_enc_canceled, true);
	spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
	cancel_delayed_work_sync(&inst->sc_enc_work);
}

int iris_sc_enc_queue_setup(struct iris_inst *inst, struct vb2_queue *q,
			    unsigned int *num_buffers, unsigned int *num_planes,
			    unsigned int sizes[])
{
	struct v4l2_format *f = V4L2_TYPE_IS_OUTPUT(q->type) ? inst->fmt_src : inst->fmt_dst;
	u32 size = f->fmt.pix_mp.plane_fmt[0].sizeimage;

	if (inst->domain != ENCODER || !size || size > SC_ENC_MAX_BUF_BYTES)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(q->type) && f->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_NV12)
		return -EINVAL;
	if (V4L2_TYPE_IS_CAPTURE(q->type) &&
	    f->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_H264 &&
	    f->fmt.pix_mp.pixelformat != V4L2_PIX_FMT_HEVC)
		return -EINVAL;

	*num_buffers = clamp_t(unsigned int, *num_buffers, 2u, 16u);
	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < size)
			return -EINVAL;
		return 0;
	}
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

void iris_sc_enc_stop_streaming(struct iris_inst *inst, struct vb2_queue *q)
{
	struct vb2_queue *other_vq = V4L2_TYPE_IS_OUTPUT(q->type) ?
				     v4l2_m2m_get_dst_vq(inst->m2m_ctx) :
				     v4l2_m2m_get_src_vq(inst->m2m_ctx);
	unsigned long flags;

	iris_sc_enc_cancel(inst);

	mutex_lock(&inst->lock);
	if (V4L2_TYPE_IS_OUTPUT(q->type))
		iris_sc_enc_drain_in_vbs(inst);
	iris_helper_buffers_done(inst, q->type, VB2_BUF_STATE_ERROR);
	if (!vb2_is_streaming(other_vq) && inst->hfi_session_opened) {
		iris_hfi_session_close(inst);
		mutex_unlock(&inst->lock);

		iris_sc_v4l2_session_detach(inst);
		mutex_lock(&inst->core->lock);
		inst->session_id = ++inst->core->sc_next_session_id;
		mutex_unlock(&inst->core->lock);

		mutex_lock(&inst->lock);
		inst->sc_enc_eos_requested = false;
		inst->sc_drain_finished = false;
		inst->sc_enc_queued = 0;
		inst->sc_async_eos_deadline = 0;
		inst->sequence_out = 0;
		inst->sequence_cap = 0;
		v4l2_m2m_clear_state(inst->m2m_ctx);
		spin_lock_irqsave(&inst->sc_frame_lock, flags);
		WRITE_ONCE(inst->sc_enc_canceled, false);
		spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
	}
	mutex_unlock(&inst->lock);
}

int iris_sc_enc_streamon(struct file *file, void *fh, enum v4l2_buf_type type)
{
	struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
	bool both_streaming;
	int ret;

	ret = v4l2_m2m_ioctl_streamon(file, fh, type);
	if (ret)
		return ret;

	both_streaming = vb2_is_streaming(v4l2_m2m_get_src_vq(inst->m2m_ctx)) &&
			 vb2_is_streaming(v4l2_m2m_get_dst_vq(inst->m2m_ctx));
	if (both_streaming) {
		unsigned long flags;

		mutex_lock(&inst->lock);
		if (!inst->hfi_session_opened) {
			spin_lock_irqsave(&inst->sc_frame_lock, flags);
			WRITE_ONCE(inst->sc_enc_canceled, false);
			spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
			ret = iris_sc_enc_session_open(inst);
		}
		mutex_unlock(&inst->lock);
		if (ret) {
			v4l2_m2m_ioctl_streamoff(file, fh, type);
			return ret;
		}
		iris_sc_enc_wake(inst);
	}
	return 0;
}

int iris_sc_enc_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
	bool source = V4L2_TYPE_IS_OUTPUT(buf->type);
	int ret;

	mutex_lock(&inst->lock);
	ret = (inst->sc_enc_canceled || (source && inst->sc_enc_eos_requested)) ? -EBUSY : 0;
	mutex_unlock(&inst->lock);
	if (ret)
		return ret;

	ret = v4l2_m2m_ioctl_qbuf(file, fh, buf);
	if (!ret) {
		if (source) {
			mutex_lock(&inst->lock);
			inst->sc_enc_queued++;
			mutex_unlock(&inst->lock);
		}
		iris_sc_enc_wake(inst);
	}
	return ret;
}

int iris_sc_enc_try_encoder_cmd(struct file *file, void *fh,
				struct v4l2_encoder_cmd *cmd)
{
	(void)file;
	(void)fh;
	if (cmd->cmd != V4L2_ENC_CMD_STOP && cmd->cmd != V4L2_ENC_CMD_START)
		return -EINVAL;
	if (cmd->flags)
		return -EINVAL;
	return 0;
}

int iris_sc_enc_encoder_cmd(struct file *file, void *fh,
			    struct v4l2_encoder_cmd *cmd)
{
	struct iris_inst *inst = container_of(file->private_data, struct iris_inst, fh);
	int ret;

	ret = iris_sc_enc_try_encoder_cmd(file, fh, cmd);
	if (ret)
		return ret;

	if (cmd->cmd == V4L2_ENC_CMD_START)
		return 0;

	mutex_lock(&inst->lock);
	if (inst->sc_enc_canceled) {
		ret = -EBUSY;
	} else if (!inst->hfi_session_opened || !inst->sc_enc_queued) {
		/* Stop before any frames were submitted: mark stopped cleanly. */
		struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

		inst->sc_enc_eos_requested = true;
		inst->sc_drain_finished = true;
		v4l2_event_queue_fh(&inst->fh, &eos);
		v4l2_m2m_mark_stopped(inst->m2m_ctx);
		ret = 0;
	} else if (inst->sc_enc_eos_requested) {
		ret = 0;
	} else {
		inst->sc_enc_eos_requested = true;
		ret = 0;
	}
	mutex_unlock(&inst->lock);

	if (!ret)
		iris_sc_enc_wake(inst);
	return ret;
}

int iris_sc_enc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 1, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}
