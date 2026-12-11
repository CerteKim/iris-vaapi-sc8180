// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-resv.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "iris_common.h"
#include "iris_vidc.h"
#include "iris_instance.h"
#include "iris_vdec.h"
#include "iris_venc.h"
#include "iris_vb2.h"
#include "iris_vpu_buffer.h"
#include "iris_platform_common.h"
#include "iris_sc8180x.h"
#include "iris_sc8180x_boot.h"
#include "iris_sc8180x_async.h"
#include "iris_sc8180x_enc.h"
#include "iris_sc8180x_pool.h"

#define IRIS_DRV_NAME "iris_driver"
#define IRIS_BUS_NAME "platform:iris_icc"
#define STEP_WIDTH 1
#define STEP_HEIGHT 1

static bool allow_fw_boot;
module_param(allow_fw_boot, bool, 0644);
MODULE_PARM_DESC(allow_fw_boot,
		 "Allow opening the video node to boot Iris firmware");

static inline struct iris_inst *iris_get_inst(struct file *filp, void *fh)
{
	return container_of(filp->private_data, struct iris_inst, fh);
}

#include "iris_sc8180x_present_fence.h"

static long iris_vidioc_default(struct file *file, void *fh, bool valid_prio,
				unsigned int cmd, void *arg)
{
	struct iris_surface_fence_cmd *fence_cmd = arg;
	struct iris_inst *inst = iris_get_inst(file, fh);
	int ret;

	if (cmd == VIDIOC_IRIS_SC_IMPORT_OUTPUT2 && inst->core->sc8180x_host_buffers)
		return valid_prio ? iris_sc_import_output2(inst, arg) : -EBUSY;
	if (cmd == VIDIOC_IRIS_SC_OUTPUT2_HANDOFF && inst->core->sc8180x_host_buffers)
		return valid_prio ? iris_sc_output2_handoff(inst, arg) : -EBUSY;
	if (cmd == VIDIOC_IRIS_SC_OUTPUT2_EXPORT && inst->core->sc8180x_host_buffers)
		return valid_prio ? iris_sc_output2_export_fd(inst, arg) : -EBUSY;
	if (cmd != VIDIOC_IRIS_SURFACE_FENCE || inst->domain != DECODER)
		return -ENOTTY;
	if (!valid_prio)
		return -EBUSY;

	mutex_lock(&inst->lock);
	if (fence_cmd->op == IRIS_SURFACE_FENCE_ATTACH)
		ret = iris_surface_fence_attach(inst, fence_cmd);
	else if (fence_cmd->op == IRIS_SURFACE_FENCE_SIGNAL)
		ret = iris_surface_fence_signal(inst, fence_cmd->token,0);
 else if(fence_cmd->op==IRIS_SURFACE_FENCE_CANCEL)
  ret=iris_surface_fence_signal(inst,fence_cmd->token,-ECANCELED);
	else
		ret = -EINVAL;
	mutex_unlock(&inst->lock);

	return ret;
}

static void iris_v4l2_fh_init(struct iris_inst *inst, struct file *filp)
{
	if (inst->domain == ENCODER)
		v4l2_fh_init(&inst->fh, inst->core->vdev_enc);
	else if (inst->domain == DECODER)
		v4l2_fh_init(&inst->fh, inst->core->vdev_dec);
	inst->fh.ctrl_handler = &inst->ctrl_handler;
	v4l2_fh_add(&inst->fh, filp);
}

static void iris_v4l2_fh_deinit(struct iris_inst *inst, struct file *filp)
{
	v4l2_fh_del(&inst->fh, filp);
	inst->fh.ctrl_handler = NULL;
	v4l2_fh_exit(&inst->fh);
}

static void iris_add_session(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;

	mutex_lock(&core->lock);
	list_add_tail(&inst->list, &core->instances);
	if (core->sc8180x_host_buffers)
		core->sc_host_opens++;
	mutex_unlock(&core->lock);
}

static void iris_remove_session(struct iris_inst *inst)
{
	struct iris_core *core = inst->core;

	mutex_lock(&core->lock);
	list_del_init(&inst->list);
	if (core->sc8180x_host_buffers)
		core->sc_host_closes++;
	mutex_unlock(&core->lock);
}

static void iris_m2m_device_run(void *priv)
{
 struct iris_inst *inst = priv;
 unsigned long flags;
 bool canceled = false;
 if (!inst->core->sc8180x_v4l2_bridge)
  return;
 spin_lock_irqsave(&inst->sc_frame_lock, flags);
 if (inst->sc_frame_consumed) {
  canceled = true;
 } else {
  if (!(inst->core->sc8180x_source_change && READ_ONCE(inst->sc_first_ready)))
   inst->sc_frame_jobs++;
  if (inst->sc_frame_jobs >= (inst->core->sc8180x_stream_test ? SC_STREAM_LIMIT(inst->core) :
                            inst->core->sc8180x_recycle_output ? 24u :
                            inst->core->sc8180x_multi_frame ? 4u : 1u))
   WRITE_ONCE(inst->sc_frame_consumed, true);
  schedule_work(&inst->sc_frame_work);
 }
 spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
 if (canceled)
  v4l2_m2m_job_finish(inst->m2m_dev, inst->m2m_ctx);
}

static int iris_m2m_job_ready(void *priv)
{
 struct iris_inst *inst = priv;
 if(inst->core->sc8180x_reorder)return 0;
 return !inst->core->sc8180x_v4l2_bridge ||
        (!READ_ONCE(inst->sc_frame_consumed) && iris_sc_boot_ready(inst->core) &&
         (!inst->core->sc8180x_source_change || iris_sc_v4l2_source_ready(inst)));
}

static void iris_m2m_job_abort(void *priv)
{
	struct iris_inst *inst = priv;
	struct v4l2_m2m_ctx *m2m_ctx = inst->m2m_ctx;

	if (inst->core->sc8180x_v4l2_bridge) {
		iris_sc_v4l2_cancel_frame(inst);
		return;
	}
	v4l2_m2m_job_finish(inst->m2m_dev, m2m_ctx);
}

static const struct v4l2_m2m_ops iris_m2m_ops = {
	.device_run = iris_m2m_device_run,
	.job_ready = iris_m2m_job_ready,
	.job_abort = iris_m2m_job_abort,
};

static int
iris_m2m_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct iris_inst *inst = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = (inst->core->sc8180x_host_buffers && inst->domain != ENCODER) ?
			   VB2_MMAP : (VB2_MMAP | VB2_DMABUF);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->ops = inst->core->iris_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->drv_priv = inst;
	src_vq->buf_struct_size = sizeof(struct iris_buffer);
	src_vq->min_reqbufs_allocation = MIN_BUFFERS;
	src_vq->dev = inst->core->dev;
	src_vq->lock = &inst->ctx_q_lock;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = (inst->core->sc8180x_host_buffers && inst->domain != ENCODER) ?
			   VB2_MMAP : (VB2_MMAP | VB2_DMABUF);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->ops = inst->core->iris_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	if (inst->core->sc8180x_host_buffers && inst->domain == ENCODER) {
		/* Encoder CAPTURE submits vb2 IOVAs directly to Venus FILL_BUFFER
		 * (zero kernel memcpy). Venus reads and writes compressed output
		 * headers, so bidirectional IOMMU_READ|WRITE + optional non-coherent
		 * cacheable mmap hints are enabled. */
		dst_vq->bidirectional = 1;
		dst_vq->allow_cache_hints = 1;
	} else if (IS_REACHABLE(CONFIG_VIDEOBUF2_VMALLOC) &&
		   inst->core->sc8180x_host_buffers && inst->core->sc8180x_reorder) {
		/* The Book S decoder async worker copies from the firmware DMA pool
		 * with the CPU. CAPTURE can use cached host pages shared with userspace. */
		dst_vq->mem_ops = &vb2_vmalloc_memops;
	}
	dst_vq->drv_priv = inst;
	dst_vq->buf_struct_size = sizeof(struct iris_buffer);
	dst_vq->min_reqbufs_allocation = MIN_BUFFERS;
	dst_vq->dev = inst->core->dev;
	dst_vq->lock = &inst->ctx_q_lock;

	return vb2_queue_init(dst_vq);
}

int iris_open(struct file *filp)
{
	struct iris_core *core = video_drvdata(filp);
	struct video_device *vdev;
	struct iris_inst *inst;
	u32 session_type;
	int ret;

	if (!READ_ONCE(allow_fw_boot) && !core->sc8180x_host_buffers)
		return -EACCES;

	vdev = video_devdata(filp);
	if (strcmp(vdev->name, "qcom-iris-decoder") == 0)
		session_type = DECODER;
	else if (strcmp(vdev->name, "qcom-iris-encoder") == 0)
		session_type = ENCODER;
	else
		return -EINVAL;

	if (core->sc8180x_host_buffers)
		goto core_ready;
	ret = pm_runtime_resume_and_get(core->dev);
	if (ret < 0)
		return ret;

	ret = iris_pc_resume(core);
	if (ret) {
		/*
		 * The VPU did not come back from its power collapse.  core->state
		 * is still IRIS_CORE_INIT here, so the iris_core_init() below
		 * would happily return 0 and hand out a session on a dead VPU --
		 * which also leaves the device wedged for the next system
		 * suspend.  Restart the core from scratch instead: the recovery
		 * does a PAS shutdown, reloads the firmware and re-inits HFI.
		 */
		dev_warn(core->dev,
			 "failed to resume from power collapse; restarting the core\n");
		WRITE_ONCE(core->recovery_pending, false);
		ret = iris_core_recover(core);
		if (ret)
			dev_err(core->dev,
				"restarting the core failed: %d\n", ret);
	}

	ret = iris_core_init(core);
	if (ret && core->state == IRIS_CORE_ERROR) {
		/*
		 * A previous fatal error can leave the core in IRIS_CORE_ERROR,
		 * which makes every later iris_core_init() fail with -EINVAL.
		 * Power-cycle once so a wedged core does not require a module
		 * reload.
		 */
		dev_warn(core->dev,
			 "core init failed (%d); power-cycling core\n", ret);
		WRITE_ONCE(core->recovery_pending, false);
		ret = iris_core_recover(core);
	}
	if (ret) {
		dev_err(core->dev, "core init failed\n");
		pm_runtime_put_sync(core->dev);
		return ret;
	}

	/*
	 * Hold the runtime PM reference until iris_close().  Autosuspend may
	 * only power-collapse the VPU once no session is open, so keep the
	 * core busy for the whole lifetime of the instance.
	 */
core_ready:
	inst = core->iris_platform_data->get_instance();
	if (!inst) {
		if (!core->sc8180x_host_buffers)
			pm_runtime_put_autosuspend(core->dev);
		return -ENOMEM;
	}

	inst->core = core;
	if (core->sc8180x_v4l2_bridge) {
		spin_lock_init(&inst->sc_frame_lock);
		inst->sc_frame_jobs = 0;
		inst->sc_frame_consumed = false;
		INIT_WORK(&inst->sc_frame_work, iris_sc_v4l2_frame_work);
        if(core->sc8180x_reorder)iris_sc_async_init(inst);
		iris_sc_v4l2_drain_init(inst);
	}
	inst->domain = session_type;
	inst->session_id = hash32_ptr(inst);
	if (core->sc8180x_v4l2_sessions) {
		mutex_lock(&core->lock);
		inst->session_id = ++core->sc_next_session_id;
		mutex_unlock(&core->lock);
	}
	inst->state = IRIS_INST_DEINIT;
	INIT_LIST_HEAD(&inst->list);
	INIT_LIST_HEAD(&inst->surface_fences);
	inst->surface_fence_context = dma_fence_context_alloc(1);

	mutex_init(&inst->lock);
	mutex_init(&inst->ctx_q_lock);
	init_rwsem(&inst->sc_handoff_rwsem);

	INIT_LIST_HEAD(&inst->buffers[BUF_BIN].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_ARP].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_COMV].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_NON_COMV].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_LINE].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_DPB].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_PERSIST].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_SCRATCH_1].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_SCRATCH_2].list);
	INIT_LIST_HEAD(&inst->buffers[BUF_VPSS].list);
	init_completion(&inst->completion);
	init_completion(&inst->flush_completion);

	iris_v4l2_fh_init(inst, filp);

	inst->m2m_dev = v4l2_m2m_init(&iris_m2m_ops);
	if (IS_ERR_OR_NULL(inst->m2m_dev)) {
		ret = -EINVAL;
		goto fail_v4l2_fh_deinit;
	}

	inst->m2m_ctx = v4l2_m2m_ctx_init(inst->m2m_dev, inst, iris_m2m_queue_init);
	if (IS_ERR_OR_NULL(inst->m2m_ctx)) {
		ret = -EINVAL;
		goto fail_m2m_release;
	}

	if (inst->domain == DECODER)
		ret = iris_vdec_inst_init(inst);
	else if (inst->domain == ENCODER)
		ret = iris_venc_inst_init(inst);
	if (ret)
		goto fail_m2m_ctx_release;

	if (inst->domain == ENCODER && core->sc8180x_reorder)
		iris_sc_enc_init(inst);
	else
		iris_sc_v4l2_source_init(inst);
	iris_add_session(inst);

	inst->fh.m2m_ctx = inst->m2m_ctx;

	return 0;

fail_m2m_ctx_release:
	v4l2_m2m_ctx_release(inst->m2m_ctx);
fail_m2m_release:
	v4l2_m2m_release(inst->m2m_dev);
fail_v4l2_fh_deinit:
	iris_v4l2_fh_deinit(inst, filp);
	mutex_destroy(&inst->ctx_q_lock);
	mutex_destroy(&inst->lock);
	kfree(inst);
	if (!core->sc8180x_host_buffers)
		pm_runtime_put_autosuspend(core->dev);

	return ret;
}

static void iris_check_num_queued_internal_buffers(struct iris_inst *inst, u32 plane)
{
	const struct iris_platform_data *platform_data = inst->core->iris_platform_data;
	struct iris_buffer *buf, *next;
	struct iris_buffers *buffers;
	const u32 *internal_buf_type;
	u32 internal_buffer_count, i;
	u32 count = 0;

	if (V4L2_TYPE_IS_OUTPUT(plane)) {
		internal_buf_type = platform_data->dec_ip_int_buf_tbl;
		internal_buffer_count = platform_data->dec_ip_int_buf_tbl_size;
	} else {
		internal_buf_type = platform_data->dec_op_int_buf_tbl;
		internal_buffer_count = platform_data->dec_op_int_buf_tbl_size;
	}

	for (i = 0; i < internal_buffer_count; i++) {
		buffers = &inst->buffers[internal_buf_type[i]];
		count = 0;
		list_for_each_entry_safe(buf, next, &buffers->list, list)
			count++;
		if (count)
			dev_err(inst->core->dev, "%d buffer of type %d not released",
				count, internal_buf_type[i]);
	}

	if (inst->domain == DECODER)
		buffers = &inst->buffers[BUF_PERSIST];
	else
		buffers = &inst->buffers[BUF_ARP];

	count = 0;
	list_for_each_entry_safe(buf, next, &buffers->list, list)
		count++;
	if (count)
		dev_err(inst->core->dev, "%d buffer of type %d not released",
			count, inst->domain == DECODER ? BUF_PERSIST : BUF_ARP);
}

int iris_close(struct file *filp)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	struct iris_core *core = inst->core;
	int sc_ret = 0;
	if (core->sc8180x_v4l2_bridge)
		iris_sc_v4l2_cancel_frame(inst);
	if (core->sc8180x_v4l2_sessions) {
		/* END while the queues/filehandle still exist, then detach lookup
		 * and wait out every IRQ user before tearing down host objects.
		 */
		mutex_lock(&inst->lock);
		sc_ret = iris_hfi_session_close(inst);
		mutex_unlock(&inst->lock);
		iris_remove_session(inst);
		iris_sc_v4l2_session_detach(inst);
		iris_sc_import_put(inst);
	}

	mutex_lock(&inst->lock);
	iris_surface_fence_signal_all(inst);
	mutex_unlock(&inst->lock);

	v4l2_ctrl_handler_free(&inst->ctrl_handler);
	v4l2_m2m_ctx_release(inst->m2m_ctx);
	v4l2_m2m_release(inst->m2m_dev);
	mutex_lock(&inst->lock);
	if (!core->sc8180x_v4l2_sessions)
		iris_hfi_session_close(inst);
	iris_v4l2_fh_deinit(inst, filp);
	iris_destroy_all_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	iris_destroy_all_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	iris_check_num_queued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	iris_check_num_queued_internal_buffers(inst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (!core->sc8180x_v4l2_sessions)
		iris_remove_session(inst);
	mutex_unlock(&inst->lock);
	if (!core->sc8180x_host_buffers)
		iris_run_pending_core_recovery(inst->core);
	if (inst->domain == DECODER)
		iris_vdec_inst_deinit(inst);
	else if (inst->domain == ENCODER)
		iris_venc_inst_deinit(inst);
	mutex_destroy(&inst->ctx_q_lock);
	mutex_destroy(&inst->lock);
	kfree(inst);
	filp->private_data = NULL;
	if (!core->sc8180x_host_buffers) {
		pm_runtime_put_autosuspend(core->dev);
		iris_pc_schedule(core);
	}

	return sc_ret;
}

static int iris_enum_fmt(struct file *filp, void *fh, struct v4l2_fmtdesc *f)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);

	if (inst->domain == DECODER)
		return iris_vdec_enum_fmt(inst, f);
	else if (inst->domain == ENCODER)
		return iris_venc_enum_fmt(inst, f);
	else
		return -EINVAL;
}

static int iris_try_fmt_vid_mplane(struct file *filp, void *fh, struct v4l2_format *f)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret = 0;

	mutex_lock(&inst->lock);

	if (inst->domain == DECODER)
		ret = iris_vdec_try_fmt(inst, f);
	else if (inst->domain == ENCODER)
		ret = iris_venc_try_fmt(inst, f);

	mutex_unlock(&inst->lock);

	return ret;
}

static int iris_s_fmt_vid_mplane(struct file *filp, void *fh, struct v4l2_format *f)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret = 0;

	mutex_lock(&inst->ctx_q_lock);
	mutex_lock(&inst->lock);

	if (inst->domain == DECODER)
		ret = iris_vdec_s_fmt(inst, f);
	else if (inst->domain == ENCODER)
		ret = iris_venc_s_fmt(inst, f);

	mutex_unlock(&inst->lock);
	mutex_unlock(&inst->ctx_q_lock);

	return ret;
}

static int iris_g_fmt_vid_mplane(struct file *filp, void *fh, struct v4l2_format *f)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret = 0;

	mutex_lock(&inst->lock);
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		*f = *inst->fmt_src;
	else if (V4L2_TYPE_IS_CAPTURE(f->type))
		*f = *inst->fmt_dst;
	else
		ret = -EINVAL;

	mutex_unlock(&inst->lock);

	return ret;
}

static int iris_enum_framesizes(struct file *filp, void *fh,
				struct v4l2_frmsizeenum *fsize)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	struct platform_inst_caps *caps;
	int ret = 0;

	if (fsize->index)
		return -EINVAL;

	if (inst->domain == DECODER)
		ret = iris_vdec_validate_format(inst, fsize->pixel_format);
	else
		ret = iris_venc_validate_format(inst, fsize->pixel_format);

	if (ret)
		return ret;

	caps = inst->core->iris_platform_data->inst_caps;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = caps->min_frame_width;
	fsize->stepwise.max_width = caps->max_frame_width;
	fsize->stepwise.step_width = STEP_WIDTH;
	fsize->stepwise.min_height = caps->min_frame_height;
	fsize->stepwise.max_height = caps->max_frame_height;
	fsize->stepwise.step_height = STEP_HEIGHT;

	if (inst->core->sc8180x_host_buffers) {
		fsize->stepwise.step_width = 2;
		fsize->stepwise.step_height = 2;
	}
	return ret;
}

static int iris_enum_frameintervals(struct file *filp, void *fh,
				    struct v4l2_frmivalenum *fival)

{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	struct iris_core *core = inst->core;
	struct platform_inst_caps *caps;
	u32 fps, mbpf;
	int ret = 0;

	if (inst->domain == DECODER)
		return -ENOTTY;

	if (fival->index)
		return -EINVAL;

	ret = iris_venc_validate_format(inst, fival->pixel_format);
	if (ret)
		return ret;

	if (!fival->width || !fival->height)
		return -EINVAL;

	caps = inst->core->iris_platform_data->inst_caps;
	if (fival->width > caps->max_frame_width ||
	    fival->width < caps->min_frame_width ||
	    fival->height > caps->max_frame_height ||
	    fival->height < caps->min_frame_height)
		return -EINVAL;

	mbpf = NUM_MBS_PER_FRAME(fival->height, fival->width);
	fps = DIV_ROUND_UP(core->iris_platform_data->max_core_mbps, mbpf);

	fival->type = V4L2_FRMIVAL_TYPE_STEPWISE;
	fival->stepwise.min.numerator = 1;
	fival->stepwise.min.denominator =
			min_t(u32, fps, MAXIMUM_FPS);
	fival->stepwise.max.numerator = 1;
	fival->stepwise.max.denominator = 1;
	fival->stepwise.step.numerator = 1;
	fival->stepwise.step.denominator = MAXIMUM_FPS;

	return 0;
}

static int iris_querycap(struct file *filp, void *fh, struct v4l2_capability *cap)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);

	strscpy(cap->driver, IRIS_DRV_NAME, sizeof(cap->driver));

	if (inst->domain == DECODER)
		strscpy(cap->card, "Iris Decoder", sizeof(cap->card));
	else
		strscpy(cap->card, "Iris Encoder", sizeof(cap->card));

	return 0;
}

static int iris_g_selection(struct file *filp, void *fh, struct v4l2_selection *s)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    inst->domain == DECODER)
		return -EINVAL;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE &&
	    inst->domain == ENCODER)
		return -EINVAL;

	if (inst->domain == DECODER) {
		switch (s->target) {
		case V4L2_SEL_TGT_CROP_BOUNDS:
		case V4L2_SEL_TGT_CROP_DEFAULT:
		case V4L2_SEL_TGT_CROP:
		case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		case V4L2_SEL_TGT_COMPOSE_PADDED:
		case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		case V4L2_SEL_TGT_COMPOSE:
			/* Prefer the visible rectangle of the buffer userspace just
			 * dequeued; fall back to the current firmware geometry. */
			if (inst->dqbuf_crop_valid) {
				s->r.left = inst->dqbuf_crop.left;
				s->r.top = inst->dqbuf_crop.top;
				s->r.width = inst->dqbuf_crop.width;
				s->r.height = inst->dqbuf_crop.height;
			} else {
				s->r.left = inst->crop.left;
				s->r.top = inst->crop.top;
				s->r.width = inst->crop.width;
				s->r.height = inst->crop.height;
			}
			break;
		default:
			return -EINVAL;
		}
	} else if (inst->domain == ENCODER) {
		switch (s->target) {
		case V4L2_SEL_TGT_CROP_BOUNDS:
		case V4L2_SEL_TGT_CROP_DEFAULT:
			s->r.width = inst->fmt_src->fmt.pix_mp.width;
			s->r.height = inst->fmt_src->fmt.pix_mp.height;
			break;
		case V4L2_SEL_TGT_CROP:
			s->r.width = inst->crop.width;
			s->r.height = inst->crop.height;
			break;
		default:
			return -EINVAL;
		}
		s->r.left = inst->crop.left;
		s->r.top = inst->crop.top;
	}

	return 0;
}

/* Initial discovery queries must see the metadata published before the event.
 * Keep this read-only API gated with the SOURCE_CHANGE bring-up mode.
 */
static int iris_sc_g_selection(struct file *filp, void *fh, struct v4l2_selection *s)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret;

	if (!inst->core->sc8180x_source_change)
		return -EOPNOTSUPP;

	mutex_lock(&inst->lock);
	ret = inst->sc_source_seen ? iris_g_selection(filp, fh, s) : -EAGAIN;
	mutex_unlock(&inst->lock);
	return ret;
}

static int iris_s_selection(struct file *filp, void *fh, struct v4l2_selection *s)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);

	if (inst->domain == DECODER)
		return -EINVAL;
	else if (inst->domain == ENCODER)
		return iris_venc_s_selection(inst, s);

	return -EINVAL;
}

static int iris_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	struct iris_inst *inst = container_of(fh, struct iris_inst, fh);

	if (inst->domain == DECODER)
		return iris_vdec_subscribe_event(inst, sub);
	else if (inst->domain == ENCODER)
		return iris_venc_subscribe_event(inst, sub);

	return -EINVAL;
}

static int iris_s_parm(struct file *filp, void *fh, struct v4l2_streamparm *a)
{
	struct iris_inst *inst = iris_get_inst(filp, fh);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    a->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	if (inst->domain == ENCODER)
		return iris_venc_s_param(inst, a);
	else
		return -EINVAL;
}

static int iris_g_parm(struct file *filp, void *fh, struct v4l2_streamparm *a)
{
	struct iris_inst *inst = iris_get_inst(filp, fh);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE &&
	    a->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;

	if (inst->domain == ENCODER)
		return iris_venc_g_param(inst, a);
	else
		return -EINVAL;
}

static int iris_dec_cmd(struct file *filp, void *fh,
			struct v4l2_decoder_cmd *dec)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret = 0;

	mutex_lock(&inst->lock);

	if (dec->cmd != V4L2_DEC_CMD_STOP && dec->cmd != V4L2_DEC_CMD_START) {
		ret = -EINVAL;
		goto unlock;
	}

	if (inst->state == IRIS_INST_DEINIT)
		goto unlock;

	if (!iris_allow_cmd(inst, dec->cmd)) {
		ret = -EBUSY;
		goto unlock;
	}

	if (dec->cmd == V4L2_DEC_CMD_START)
		ret = iris_vdec_start_cmd(inst);
	else if (dec->cmd == V4L2_DEC_CMD_STOP)
		ret = iris_vdec_stop_cmd(inst);
	else
		ret = -EINVAL;

unlock:
	mutex_unlock(&inst->lock);

	return ret;
}

static int iris_enc_cmd(struct file *filp, void *fh,
			struct v4l2_encoder_cmd *enc)
{
	struct iris_inst *inst = iris_get_inst(filp, NULL);
	int ret = 0;

	mutex_lock(&inst->lock);

	if (enc->cmd != V4L2_ENC_CMD_STOP && enc->cmd != V4L2_ENC_CMD_START) {
		ret = -EINVAL;
		goto unlock;
	}

	if (inst->state == IRIS_INST_DEINIT)
		goto unlock;

	if (!iris_allow_cmd(inst, enc->cmd)) {
		ret = -EBUSY;
		goto unlock;
	}

	if (enc->cmd == V4L2_ENC_CMD_START)
		ret = iris_venc_start_cmd(inst);
	else if (enc->cmd == V4L2_ENC_CMD_STOP)
		ret = iris_venc_stop_cmd(inst);
	else
		ret = -EINVAL;

unlock:
	mutex_unlock(&inst->lock);

	return ret;
}

static struct v4l2_file_operations iris_v4l2_file_ops = {
	.owner                          = THIS_MODULE,
	.open                           = iris_open,
	.release                        = iris_close,
	.unlocked_ioctl                 = video_ioctl2,
	.poll                           = v4l2_m2m_fop_poll,
	.mmap                           = v4l2_m2m_fop_mmap,
};

static const struct vb2_ops iris_vb2_ops = {
	.buf_init                       = iris_vb2_buf_init,
	.queue_setup                    = iris_vb2_queue_setup,
	.start_streaming                = iris_vb2_start_streaming,
	.stop_streaming                 = iris_vb2_stop_streaming,
	.buf_prepare                    = iris_vb2_buf_prepare,
	.buf_out_validate               = iris_vb2_buf_out_validate,
	.buf_queue                      = iris_vb2_buf_queue,
	.buf_finish                     = iris_vb2_buf_finish,
};

static const struct v4l2_ioctl_ops iris_v4l2_ioctl_ops_dec = {
	.vidioc_enum_fmt_vid_cap        = iris_enum_fmt,
	.vidioc_enum_fmt_vid_out        = iris_enum_fmt,
	.vidioc_try_fmt_vid_cap_mplane  = iris_try_fmt_vid_mplane,
	.vidioc_try_fmt_vid_out_mplane  = iris_try_fmt_vid_mplane,
	.vidioc_s_fmt_vid_cap_mplane    = iris_s_fmt_vid_mplane,
	.vidioc_s_fmt_vid_out_mplane    = iris_s_fmt_vid_mplane,
	.vidioc_g_fmt_vid_cap_mplane    = iris_g_fmt_vid_mplane,
	.vidioc_g_fmt_vid_out_mplane    = iris_g_fmt_vid_mplane,
	.vidioc_enum_framesizes         = iris_enum_framesizes,
	.vidioc_reqbufs                 = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf                = v4l2_m2m_ioctl_querybuf,
	.vidioc_create_bufs             = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf             = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_expbuf                  = v4l2_m2m_ioctl_expbuf,
	.vidioc_qbuf                    = iris_sc_v4l2_queued_qbuf,
	.vidioc_dqbuf                   = v4l2_m2m_ioctl_dqbuf,
	.vidioc_remove_bufs             = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_querycap                = iris_querycap,
	.vidioc_g_selection             = iris_g_selection,
	.vidioc_subscribe_event         = iris_subscribe_event,
	.vidioc_unsubscribe_event       = v4l2_event_unsubscribe,
	.vidioc_streamon                = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff               = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd         = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd             = iris_dec_cmd,
	.vidioc_default                 = iris_vidioc_default,
};

/* The STREAMING capability is required by V4L2 to expose REQBUFS/QUERYBUF.
 * Stage58/59 expose allocation only: no QBUF, stream or decoder cmd.
 */
static const struct v4l2_ioctl_ops iris_host_ioctl_ops = {
	.vidioc_querycap = iris_querycap,
	.vidioc_enum_fmt_vid_cap = iris_enum_fmt,
	.vidioc_enum_fmt_vid_out = iris_enum_fmt,
	.vidioc_try_fmt_vid_cap_mplane = iris_try_fmt_vid_mplane,
	.vidioc_try_fmt_vid_out_mplane = iris_try_fmt_vid_mplane,
	.vidioc_s_fmt_vid_cap_mplane = iris_s_fmt_vid_mplane,
	.vidioc_s_fmt_vid_out_mplane = iris_s_fmt_vid_mplane,
	.vidioc_g_fmt_vid_cap_mplane = iris_g_fmt_vid_mplane,
	.vidioc_g_fmt_vid_out_mplane = iris_g_fmt_vid_mplane,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
};

static int iris_sc_reqbufs(struct file *file, void *fh,
			   struct v4l2_requestbuffers *req)
{
	struct iris_inst *inst = iris_get_inst(file, fh);
	struct iris_core *core = inst->core;
	bool release = !req->count;
	unsigned long flags;
	int ret;

	/* Device enumeration only opens the node and queries capabilities. */
	if (!release) {
		ret = iris_sc8180x_boot_if_needed(core);
		if (ret)
			return ret;
		if (inst->domain == ENCODER) {
			u32 hfi_codec = inst->codec == V4L2_PIX_FMT_H264 ? 0x2u :
					inst->codec == V4L2_PIX_FMT_HEVC ? 0x2000u : 0u;
			u32 enc_codecs = iris_sc_boot_encode_codecs(core);

			if (!hfi_codec || !(enc_codecs & hfi_codec)) {
				dev_warn(core->dev,
					 "SC8180X ENC codec %#x not supported by firmware (encode_codecs=%#x)\n",
					 hfi_codec, enc_codecs);
				return -EOPNOTSUPP;
			}
		}
	}
	ret = v4l2_m2m_ioctl_reqbufs(file, fh, req);
	if (ret || !release || !core->sc8180x_reorder ||
	    !READ_ONCE(inst->hfi_session_opened) ||
	    vb2_is_busy(v4l2_m2m_get_src_vq(inst->m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(inst->m2m_ctx)))
		return ret;

	/* Both queues are gone. CAPTURE-only reconfiguration leaves OUTPUT
	 * allocated and keeps the current firmware session.
	 */
	iris_sc_v4l2_cancel_frame(inst);
	mutex_lock(&inst->lock);
	ret = iris_hfi_session_close(inst);
	if (!ret)
		iris_surface_fence_signal_all(inst);
	mutex_unlock(&inst->lock);
	if (ret)
		return ret;

	iris_sc_v4l2_session_detach(inst);
	/* Detach waits for the last IRQ user before changing the lookup ID. */
	mutex_lock(&core->lock);
	inst->session_id = ++core->sc_next_session_id;
	mutex_unlock(&core->lock);

	mutex_lock(&inst->lock);
	inst->sc_drain_requested = false;
	inst->sc_drain_finished = false;
	inst->sc_enc_eos_requested = false;
	inst->sc_enc_queued = 0;
	inst->sc_drain_target = 0;
	inst->sc_source_queued = 0;
	inst->sc_frames_returned = 0;
	inst->sc_async_eos_deadline = 0;
	inst->sc_source_seen = false;
	inst->sc_output2_handoff = false;
	inst->sc_output2_export = false;
	inst->sc_ubwc_output = false;
	inst->sc_drc_src_buf = NULL;
	inst->dqbuf_crop_valid = false;
	inst->sequence_out = 0;
	inst->sequence_cap = 0;
	v4l2_m2m_clear_state(inst->m2m_ctx);
	spin_lock_irqsave(&inst->sc_frame_lock, flags);
	WRITE_ONCE(inst->sc_drain_canceled, false);
	WRITE_ONCE(inst->sc_enc_canceled, false);
	spin_unlock_irqrestore(&inst->sc_frame_lock, flags);
	mutex_unlock(&inst->lock);
	return 0;
}

static int iris_sc_dqbuf(struct file *file, void *fh, struct v4l2_buffer *buf)
{
	struct iris_inst *inst = iris_get_inst(file, fh);
	int ret = v4l2_m2m_ioctl_dqbuf(file, fh, buf);

	if (!ret && inst->core->sc8180x_reorder && V4L2_TYPE_IS_CAPTURE(buf->type)) {
		struct sc_async_progress p = {};

		iris_sc_async_progress(inst, &p);
		if (p.drc_pending)
			iris_sc_async_wake(inst);
	}
	return ret;
}

/* Stage60 adds host QBUF/STREAMON/OFF. Stage81 gates bounded drain/EOS
 * callbacks; CREATE_BUFS and EXPBUF stay closed.
 */
static const struct v4l2_ioctl_ops iris_host_streaming_ioctl_ops = {
 .vidioc_default = iris_vidioc_default,
	.vidioc_g_selection = iris_sc_g_selection,
	.vidioc_try_decoder_cmd = iris_sc_v4l2_try_decoder_cmd,
	.vidioc_decoder_cmd = iris_sc_v4l2_decoder_cmd,
	.vidioc_subscribe_event = iris_sc_v4l2_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_querycap = iris_querycap,
	.vidioc_enum_fmt_vid_cap = iris_enum_fmt,
	.vidioc_enum_fmt_vid_out = iris_enum_fmt,
	.vidioc_enum_framesizes = iris_enum_framesizes,
	.vidioc_try_fmt_vid_cap_mplane = iris_try_fmt_vid_mplane,
	.vidioc_try_fmt_vid_out_mplane = iris_try_fmt_vid_mplane,
	.vidioc_s_fmt_vid_cap_mplane = iris_s_fmt_vid_mplane,
	.vidioc_s_fmt_vid_out_mplane = iris_s_fmt_vid_mplane,
	.vidioc_g_fmt_vid_cap_mplane = iris_g_fmt_vid_mplane,
	.vidioc_g_fmt_vid_out_mplane = iris_g_fmt_vid_mplane,
	.vidioc_reqbufs = iris_sc_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = iris_sc_v4l2_queued_qbuf,
	.vidioc_dqbuf = iris_sc_dqbuf,
	.vidioc_streamon = iris_sc_async_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

const struct v4l2_ioctl_ops *iris_host_buffer_ioctl_ops(bool host_streaming)
{
	return host_streaming ? &iris_host_streaming_ioctl_ops : &iris_host_ioctl_ops;
}

static const struct v4l2_ioctl_ops iris_sc_enc_ioctl_ops = {
	.vidioc_querycap = iris_querycap,
	.vidioc_enum_fmt_vid_cap = iris_enum_fmt,
	.vidioc_enum_fmt_vid_out = iris_enum_fmt,
	.vidioc_enum_framesizes = iris_enum_framesizes,
	.vidioc_enum_frameintervals = iris_enum_frameintervals,
	.vidioc_try_fmt_vid_cap_mplane = iris_try_fmt_vid_mplane,
	.vidioc_try_fmt_vid_out_mplane = iris_try_fmt_vid_mplane,
	.vidioc_s_fmt_vid_cap_mplane = iris_s_fmt_vid_mplane,
	.vidioc_s_fmt_vid_out_mplane = iris_s_fmt_vid_mplane,
	.vidioc_g_fmt_vid_cap_mplane = iris_g_fmt_vid_mplane,
	.vidioc_g_fmt_vid_out_mplane = iris_g_fmt_vid_mplane,
	.vidioc_g_selection = iris_g_selection,
	.vidioc_s_selection = iris_s_selection,
	.vidioc_s_parm = iris_s_parm,
	.vidioc_g_parm = iris_g_parm,
	.vidioc_subscribe_event = iris_sc_enc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
	.vidioc_reqbufs = iris_sc_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_qbuf = iris_sc_enc_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = iris_sc_enc_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = iris_sc_enc_try_encoder_cmd,
	.vidioc_encoder_cmd = iris_sc_enc_encoder_cmd,
};

const struct v4l2_ioctl_ops *iris_host_enc_ioctl_ops(void)
{
	return &iris_sc_enc_ioctl_ops;
}

static const struct v4l2_ioctl_ops iris_v4l2_ioctl_ops_enc = {
	.vidioc_enum_fmt_vid_cap        = iris_enum_fmt,
	.vidioc_enum_fmt_vid_out        = iris_enum_fmt,
	.vidioc_try_fmt_vid_cap_mplane  = iris_try_fmt_vid_mplane,
	.vidioc_try_fmt_vid_out_mplane  = iris_try_fmt_vid_mplane,
	.vidioc_s_fmt_vid_cap_mplane    = iris_s_fmt_vid_mplane,
	.vidioc_s_fmt_vid_out_mplane    = iris_s_fmt_vid_mplane,
	.vidioc_g_fmt_vid_cap_mplane    = iris_g_fmt_vid_mplane,
	.vidioc_g_fmt_vid_out_mplane    = iris_g_fmt_vid_mplane,
	.vidioc_enum_framesizes         = iris_enum_framesizes,
	.vidioc_enum_frameintervals     = iris_enum_frameintervals,
	.vidioc_querycap                = iris_querycap,
	.vidioc_subscribe_event         = iris_subscribe_event,
	.vidioc_unsubscribe_event       = v4l2_event_unsubscribe,
	.vidioc_g_selection             = iris_g_selection,
	.vidioc_s_selection             = iris_s_selection,
	.vidioc_s_parm                  = iris_s_parm,
	.vidioc_g_parm                  = iris_g_parm,
	.vidioc_streamon                = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff               = v4l2_m2m_ioctl_streamoff,
	.vidioc_reqbufs                 = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf                = v4l2_m2m_ioctl_querybuf,
	.vidioc_create_bufs             = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf             = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_expbuf                  = v4l2_m2m_ioctl_expbuf,
	.vidioc_qbuf                    = iris_sc_v4l2_queued_qbuf,
	.vidioc_dqbuf                   = v4l2_m2m_ioctl_dqbuf,
	.vidioc_remove_bufs             = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_try_encoder_cmd         = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd             = iris_enc_cmd,
};

void iris_init_ops(struct iris_core *core)
{
	core->iris_v4l2_file_ops = &iris_v4l2_file_ops;
	core->iris_vb2_ops = &iris_vb2_ops;
	core->iris_v4l2_ioctl_ops_dec = &iris_v4l2_ioctl_ops_dec;
	core->iris_v4l2_ioctl_ops_enc = &iris_v4l2_ioctl_ops_enc;
}
