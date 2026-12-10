/* SPDX-License-Identifier: GPL-2.0-only */
/* SC8180X V4L2 M2M hardware video encoder HFI engine (H.264 / HEVC, NV12).
 * Included by iris_sc8180x_boot.c so it shares the verified HFI queue, IRQ
 * demux, multi-session registry, IOVA budget, and DVFS machinery.
 */
#ifndef IRIS_SC8180X_ENC_CORE_H
#define IRIS_SC8180X_ENC_CORE_H

#include "iris_sc8180x_enc.h"

#define SC_ENC_MAX_IN		8u
#define SC_ENC_MAX_OUT		8u

#define SC_ENC_HFI_OPTIONAL_FIRST	0x9u
#define SC_ENC_HFI_OPTIONAL_LAST	0xcu
#define SC_ENC_READY_CAP	16u
#define SC_ENC_MAX_INT_BYTES	(128u * 1024u * 1024u)
#define SC_ENC_MAX_BUF_BYTES	(64u * 1024u * 1024u)
#define SC_ENC_IOVA_MIN		0x25800000u
#define SC_ENC_IOVA_MAX		0xdf000000u

#define SC_ENC_IN_TAG_BASE	0x1000u
#define SC_ENC_OUT_TAG_BASE	0x2000u
#define SC_ENC_EOS_TAG_BASE	0x70000000u

#ifndef HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME
#define HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME	0x2006004u
#endif
#ifndef HFI_BUFFERFLAG_SYNCFRAME
#define HFI_BUFFERFLAG_SYNCFRAME	0x00000020u
#endif
#ifndef HFI_BUFFERFLAG_CODECCONFIG
#define HFI_BUFFERFLAG_CODECCONFIG	0x00000080u
#endif
#ifndef HFI_ERR_SESSION_EMPTY_BUFFER_DONE_OUTPUT_PENDING
#define HFI_ERR_SESSION_EMPTY_BUFFER_DONE_OUTPUT_PENDING	0x1001001u
#endif

struct sc_enc_dma_buf {
	void *cpu;
	struct sg_table *sgt;
	dma_addr_t iova;
	u32 size;
	enum dma_data_direction dir;
};

struct sc_enc_state {
	u32 hfi_codec;
	u32 width, height;
	u32 stride, y_scanlines, uv_scanlines, yuv_size;
	u32 fps;

	u32 req_input_size, req_input_count;
	u32 req_output_size, req_output_count;

	u32 in_count, in_buf_size;
	u32 out_count, out_buf_size;
	struct sc_enc_dma_buf in_bufs[SC_ENC_MAX_IN];
	struct sc_enc_dma_buf out_bufs[SC_ENC_MAX_OUT];
	struct vb2_v4l2_buffer *in_vbs[SC_ENC_MAX_IN];
	u64 zero_copy_frames;
	u64 repack_frames;

	/* Optional secure non-pixel (0x2304, VMID_CP_NON_PIXEL) PERSIST/ARP buffer */
	void *sec_persist_cpu;
	phys_addr_t sec_persist_phys;
	dma_addr_t sec_persist_iova;
	u32 sec_persist_size;
	u64 sec_persist_vm;
	bool sec_persist_mapped;
	bool sec_persist_assigned;

	u32 unknown_type, unknown_size;

	/* Protected by s->pipe_lock */
	u32 in_busy_mask;
	u32 in_tags[SC_ENC_MAX_IN];
	u32 in_seq;
	u64 in_submitted;
	u64 in_acked;

	u32 out_in_fw_mask;
	u32 out_tags[SC_ENC_MAX_OUT];
	u32 out_seq;
	u64 out_received;
	u64 out_delivered;

	struct sc_enc_output_info ready[SC_ENC_READY_CAP];
	u32 ready_head;
	u32 ready_tail;
	u32 ready_count;

	bool eos_sent;
	u32 eos_slot;
	u32 eos_tag;
	bool eos_ebd_seen;
	bool eos_fbd_seen;
	bool eos_delivered;
};

static u32 sc_enc_v4l2_to_hfi_codec(u32 pixfmt)
{
	switch (pixfmt) {
	case V4L2_PIX_FMT_H264:
		return HFI_VIDEO_CODEC_H264;
	case V4L2_PIX_FMT_HEVC:
		return HFI_VIDEO_CODEC_HEVC;
	default:
		return 0;
	}
}

u32 iris_sc_boot_encode_codecs(struct iris_core *core)
{
	struct sc8180x_boot *b = container_of(core, struct sc8180x_boot, core);

	return READ_ONCE(b->encode_codecs);
}

static void sc_enc_ensure_sec_np(struct sc8180x_boot *b)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct iommu_domain *dom;
	int ret;

	if (b->sec_np_tried)
		return;
	b->sec_np_tried = true;

	np = of_find_compatible_node(NULL, NULL, "certe,sc8180x-venus-sec-non-pixel");
	if (!np)
		return;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev) {
		dev_warn(b->core.dev, "SC8180X ENC sec_np platform device not found\n");
		return;
	}
	dom = iommu_paging_domain_alloc(&pdev->dev);
	if (IS_ERR(dom)) {
		dev_warn(b->core.dev, "SC8180X ENC sec_np domain alloc failed: %ld\n",
			 PTR_ERR(dom));
		put_device(&pdev->dev);
		return;
	}
	ret = iommu_attach_device(dom, &pdev->dev);
	if (ret) {
		dev_warn(b->core.dev, "SC8180X ENC sec_np iommu_attach_device failed: %d\n", ret);
		iommu_domain_free(dom);
		put_device(&pdev->dev);
		return;
	}
	b->sec_np_dev = &pdev->dev;
	b->sec_np_domain = dom;
	dev_info(b->core.dev, "SC8180X ENC sec_np attached (0x2304/0x60) dev=%s\n",
		 dev_name(b->sec_np_dev));
}

void iris_sc_enc_cleanup_sec_np(struct sc8180x_boot *b)
{
	if (!b)
		return;
	if (b->sec_np_domain && b->sec_np_dev) {
		iommu_detach_device(b->sec_np_domain, b->sec_np_dev);
		iommu_domain_free(b->sec_np_domain);
		b->sec_np_domain = NULL;
	}
	if (b->sec_np_dev) {
		put_device(b->sec_np_dev);
		b->sec_np_dev = NULL;
	}
	b->sec_np_tried = false;
}

static void sc_enc_free_sec_persist(struct sc8180x_boot *b, struct sc_enc_state *e)
{
	struct qcom_scm_vmperm dst_hlos = {
		.vmid = QCOM_SCM_VMID_HLOS,
		.perm = QCOM_SCM_PERM_RWX,
	};
	bool can_free = true;
	int ret;

	if (!e || !e->sec_persist_cpu)
		return;
	if (e->sec_persist_mapped && b->sec_np_domain) {
		iommu_unmap(b->sec_np_domain, e->sec_persist_iova, e->sec_persist_size);
		e->sec_persist_mapped = false;
	}
	if (e->sec_persist_assigned) {
		ret = qcom_scm_assign_mem(e->sec_persist_phys, e->sec_persist_size,
					  &e->sec_persist_vm, &dst_hlos, 1);
		if (ret) {
			dev_err(b->core.dev,
				"SC8180X ENC sec_np return to HLOS failed ret=%d (leaking %u bytes safely)\n",
				ret, e->sec_persist_size);
			can_free = false;
		} else {
			e->sec_persist_assigned = false;
		}
	}
	if (can_free)
		free_pages_exact(e->sec_persist_cpu, e->sec_persist_size);
	e->sec_persist_cpu = NULL;
	e->sec_persist_phys = 0;
	e->sec_persist_iova = 0;
	e->sec_persist_size = 0;
}

static int sc_enc_alloc_sec_persist(struct sc8180x_boot *b, struct sc8180x_session *s, u32 req_size)
{
	struct sc_enc_state *e = s->enc;
	struct qcom_scm_vmperm dst_cp = {
		.vmid = QCOM_SCM_VMID_CP_NON_PIXEL,
		.perm = QCOM_SCM_PERM_RW,
	};
	u32 alloc_sz = PAGE_ALIGN(req_size);
	dma_addr_t iova = 0x01000000u + (s->sid & 0x3fu) * 0x100000u;
	void *cpu;
	phys_addr_t phys;
	u64 src_vm = BIT_ULL(QCOM_SCM_VMID_HLOS);
	int ret;

	if (!alloc_sz || alloc_sz > 0x100000u)
		return -EINVAL;
	cpu = alloc_pages_exact(alloc_sz, GFP_KERNEL | GFP_DMA32);
	if (!cpu)
		return -ENOMEM;
	memset(cpu, 0, alloc_sz);
	/* Venus is non-coherent: clean CPU cache lines to DRAM (PoC) before
	 * assigning the pages to CP_NON_PIXEL, otherwise CVP reads stale DRAM
	 * contents instead of the zeroed PERSIST header and faults. */
	{
		dma_addr_t flush_dma = dma_map_single(b->core.dev, cpu, alloc_sz,
						      DMA_TO_DEVICE);
		if (!dma_mapping_error(b->core.dev, flush_dma))
			dma_unmap_single(b->core.dev, flush_dma, alloc_sz,
					 DMA_TO_DEVICE);
	}
	phys = virt_to_phys(cpu);

	e->sec_persist_cpu = cpu;
	e->sec_persist_phys = phys;
	e->sec_persist_iova = iova;
	e->sec_persist_size = alloc_sz;
	e->sec_persist_vm = src_vm;

	ret = qcom_scm_assign_mem(phys, alloc_sz, &e->sec_persist_vm, &dst_cp, 1);
	if (ret) {
		dev_err(b->core.dev,
			"SC8180X ENC sec_np assign_mem(CP_NON_PIXEL) failed ret=%d phys=%pa sz=%u\n",
			ret, &phys, alloc_sz);
		sc_enc_free_sec_persist(b, e);
		return ret;
	}
	e->sec_persist_assigned = true;

	ret = iommu_map(b->sec_np_domain, iova, phys, alloc_sz,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		dev_err(b->core.dev,
			"SC8180X ENC sec_np iommu_map failed ret=%d iova=%pad phys=%pa sz=%u\n",
			ret, &iova, &phys, alloc_sz);
		sc_enc_free_sec_persist(b, e);
		return ret;
	}
	e->sec_persist_mapped = true;

	s->internal[0].type = HFI_BUFFER_INTERNAL_PERSIST;
	s->internal[0].size = req_size;
	s->internal[0].iova = iova;
	s->internal[0].cpu = NULL;
	dev_info(b->core.dev,
		 "SC8180X ENC sec_np PERSIST sid=%u phys=%pa iova=%pad size=%u (aligned %u) vm=%#llx\n",
		 s->sid, &phys, &iova, req_size, alloc_sz, e->sec_persist_vm);
	return 0;
}

static int sc_enc_alloc_cached_buf(struct device *dev, struct sc_enc_dma_buf *buf,
				   u32 size, enum dma_data_direction dir)
{
	size_t aligned = PAGE_ALIGN(size);
	struct sg_table *sgt;
	dma_addr_t iova;
	void *cpu;

	if (buf->cpu)
		return 0;
	sgt = dma_alloc_noncontiguous(dev, aligned, dir, GFP_KERNEL, 0);
	if (!sgt)
		return -ENOMEM;
	iova = sg_dma_address(sgt->sgl);
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < aligned ||
	    iova < SC_ENC_IOVA_MIN || iova > SC_ENC_IOVA_MAX - aligned) {
		dma_free_noncontiguous(dev, aligned, sgt, dir);
		return -ENOMEM;
	}
	cpu = dma_vmap_noncontiguous(dev, aligned, sgt);
	if (!cpu) {
		dma_free_noncontiguous(dev, aligned, sgt, dir);
		return -ENOMEM;
	}
	flush_kernel_vmap_range(cpu, aligned);
	dma_sync_sgtable_for_device(dev, sgt, dir);
	buf->cpu = cpu;
	buf->sgt = sgt;
	buf->iova = iova;
	buf->size = aligned;
	buf->dir = dir;
	return 0;
}

static void sc_enc_free_cached_buf(struct device *dev, struct sc_enc_dma_buf *buf)
{
	if (!buf->cpu)
		return;
	dma_vunmap_noncontiguous(dev, buf->cpu);
	dma_free_noncontiguous(dev, buf->size, buf->sgt, buf->dir);
	*buf = (struct sc_enc_dma_buf){};
}

static void sc_enc_free_dma(struct sc8180x_boot *b, struct sc8180x_session *s)
{
	struct sc_enc_state *e = s ? s->enc : NULL;
	unsigned int i;

	if (!e)
		return;
	sc_enc_free_sec_persist(b, e);
	for (i = 0; i < SC_ENC_MAX_IN; i++)
		sc_enc_free_cached_buf(b->core.dev, &e->in_bufs[i]);
	for (i = 0; i < SC_ENC_MAX_OUT; i++)
		sc_enc_free_cached_buf(b->core.dev, &e->out_bufs[i]);
	kfree(e);
	s->enc = NULL;
}

static int sc_enc_rx_bufreq(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply)
{
	struct iris_core *c = &b->core;
	struct iris_inst *inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : s->inst;
	struct sc_enc_state *e = s->enc;
	u32 words, off;

	if (!e || reply[0] < 52 || reply[0] > 1044 || (reply[0] / 4 - 5) % 8 ||
	    reply[3] != 1 || reply[4] != HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS)
		return -EPROTO;

	WRITE_ONCE(b->session_reply_type, reply[1]);
	WRITE_ONCE(b->session_reply_id, reply[2]);
	WRITE_ONCE(s->cmd_reply_type, reply[1]);
	WRITE_ONCE(s->cmd_reply_id, reply[2]);
	if (!inst || inst != s->inst ||
	    READ_ONCE(s->cmd_expected) != HFI_MSG_SESSION_PROPERTY_INFO ||
	    reply[2] != inst->session_id || completion_done(&inst->completion)) {
		sc_capture_session_reject(b, s, reply, -EPROTO);
		sc_session_fault(b, s, -EPROTO);
		return 0;
	}

	e->req_input_size = 0;
	e->req_input_count = 0;
	e->req_output_size = 0;
	e->req_output_count = 0;
	e->unknown_type = 0;
	e->unknown_size = 0;
	memset(s->req_internal, 0, sizeof(s->req_internal));
	s->req_output = 0;
	s->req_output2 = 0;

	words = reply[0] / 4;
	for (off = 5; off + 8 <= words; off += 8) {
		u32 btype = reply[off];
		u32 bsize = reply[off + 1];
		u32 region = reply[off + 2];
		u32 hold = reply[off + 3];
		u32 cmin = reply[off + 4];
		u32 cact = reply[off + 5];
		u32 align = reply[off + 7];
		u32 cnt = max(cmin, cact);

		dev_info(c->dev,
			 "SC8180X ENC BUFREQ sid=%u type=%#x size=%u region=%u hold=%u min=%u actual=%u align=%u\n",
			 s->sid, btype, bsize, region, hold, cmin, cact, align);
		switch (btype) {
		case HFI_BUFFER_INPUT:
			e->req_input_size = bsize;
			e->req_input_count = cnt;
			break;
		case HFI_BUFFER_OUTPUT:
			e->req_output_size = bsize;
			e->req_output_count = cnt;
			s->req_output = bsize;
			s->req_min_output = cnt;
			break;
		case HFI_BUFFER_INTERNAL_PERSIST:
			s->req_internal[0] = bsize;
			break;
		case HFI_BUFFER_INTERNAL_PERSIST_1:
			s->req_internal[1] = bsize;
			s->req_persist = bsize;
			break;
		case HFI_BUFFER_INTERNAL_SCRATCH:
			s->req_internal[2] = bsize;
			s->req_scratch = bsize;
			break;
		case HFI_BUFFER_INTERNAL_SCRATCH_1:
			s->req_internal[3] = bsize;
			s->req_scratch1 = bsize;
			break;
		case HFI_BUFFER_INTERNAL_SCRATCH_2:
			s->req_internal[4] = bsize;
			break;
		default:
			/* Optional VPSS/extradata buffer types (0x9..0xc) are not
			 * registered via SET_BUFFERS unless those features are enabled. */
			if (btype >= SC_ENC_HFI_OPTIONAL_FIRST &&
			    btype <= SC_ENC_HFI_OPTIONAL_LAST)
				break;
			if (bsize && cnt && !e->unknown_type) {
				e->unknown_type = btype;
				e->unknown_size = bsize;
			}
			break;
		}
	}

	b->session_queries++;
	complete(&inst->completion);
	complete(&s->cmd_done);
	return 0;
}

static int sc_enc_rx_ebd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply)
{
	struct sc_enc_state *e = s->enc;
	struct vb2_v4l2_buffer *done_vb = NULL;
	unsigned long flags;
	u32 err, tag, addr, slot;
	bool stopping = READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_STOP;

	if (!e || reply[0] < 32)
		return -EPROTO;

	err = reply[3];
	tag = reply[6];
	addr = reply[7];
	if (err && err != HFI_ERR_SESSION_EMPTY_BUFFER_DONE_OUTPUT_PENDING) {
		dev_err(b->core.dev,
			"SC8180X ENC EBD error sid=%u err=%#x tag=%#x addr=%#x\n",
			s->sid, err, tag, addr);
		if (!stopping) {
			sc_capture_session_reject(b, s, reply, -EREMOTEIO);
			sc_session_fault(b, s, -EREMOTEIO);
		}
		return 0;
	}

	spin_lock_irqsave(&s->pipe_lock, flags);
	if (e->eos_sent && tag == e->eos_tag) {
		slot = e->eos_slot;
		if (slot < e->in_count)
			e->in_busy_mask &= ~BIT(slot);
		e->eos_ebd_seen = true;
		WRITE_ONCE(b->eos_ebds, b->eos_ebds + 1);
	} else {
		bool matched = false;

		for (slot = 0; slot < e->in_count; slot++) {
			if ((e->in_busy_mask & BIT(slot)) && e->in_tags[slot] == tag) {
				e->in_busy_mask &= ~BIT(slot);
				done_vb = e->in_vbs[slot];
				e->in_vbs[slot] = NULL;
				e->in_acked++;
				matched = true;
				break;
			}
		}
		if (!matched && !stopping) {
			spin_unlock_irqrestore(&s->pipe_lock, flags);
			dev_err(b->core.dev,
				"SC8180X ENC EBD unknown tag sid=%u tag=%#x addr=%#x busy=%#x\n",
				s->sid, tag, addr, e->in_busy_mask);
			sc_capture_session_reject(b, s, reply, -EPROTO);
			sc_session_fault(b, s, -EPROTO);
			return 0;
		}
		if (matched)
			WRITE_ONCE(b->frame_ebds, b->frame_ebds + 1);
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	if (done_vb)
		v4l2_m2m_buf_done(done_vb, stopping ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	if (!stopping)
		iris_sc_enc_wake(s->inst);
	return 0;
}

static int sc_enc_rx_fbd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply)
{
	struct sc_enc_state *e = s->enc;
	unsigned long flags;
	u32 err, hflags, offset, filled_len, output_tag, pic_type, addr;
	u64 ts_us;
	u32 slot;
	bool stopping = READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_STOP;
	bool matched = false;
	bool is_eos;

	if (!e || reply[0] < sizeof(struct hfi_msg_session_fbd_compressed_pkt))
		return -EPROTO;

	ts_us = ((u64)reply[3] << 32) | reply[4];
	err = reply[5];
	hflags = reply[6];
	offset = reply[10];
	filled_len = reply[12];
	output_tag = reply[14];
	pic_type = reply[15];
	addr = reply[16];
	is_eos = !!(hflags & HFI_BUFFERFLAG_EOS);

	if (err && !stopping) {
		dev_err(b->core.dev,
			"SC8180X ENC FBD error sid=%u err=%#x flags=%#x len=%u tag=%#x addr=%#x\n",
			s->sid, err, hflags, filled_len, output_tag, addr);
		sc_capture_session_reject(b, s, reply, -EREMOTEIO);
		sc_session_fault(b, s, -EREMOTEIO);
		return 0;
	}

	spin_lock_irqsave(&s->pipe_lock, flags);
	for (slot = 0; slot < e->out_count; slot++) {
		if ((e->out_in_fw_mask & BIT(slot)) && e->out_tags[slot] == output_tag) {
			if (addr && addr != lower_32_bits(e->out_bufs[slot].iova)) {
				spin_unlock_irqrestore(&s->pipe_lock, flags);
				dev_err(b->core.dev,
					"SC8180X ENC FBD iova mismatch sid=%u slot=%u got=%#x exp=%#x\n",
					s->sid, slot, addr, lower_32_bits(e->out_bufs[slot].iova));
				sc_capture_session_reject(b, s, reply, -EPROTO);
				sc_session_fault(b, s, -EPROTO);
				return 0;
			}
			e->out_in_fw_mask &= ~BIT(slot);
			matched = true;
			break;
		}
	}
	if (!matched) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		if (!stopping) {
			dev_err(b->core.dev,
				"SC8180X ENC FBD unknown tag sid=%u tag=%#x addr=%#x in_fw=%#x\n",
				s->sid, output_tag, addr, e->out_in_fw_mask);
			sc_capture_session_reject(b, s, reply, -EPROTO);
			sc_session_fault(b, s, -EPROTO);
		}
		return 0;
	}

	if (stopping) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		return 0;
	}

	if ((u64)offset + filled_len > e->out_bufs[slot].size) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		dev_err(b->core.dev,
			"SC8180X ENC FBD overflow sid=%u offset=%u len=%u buf=%u\n",
			s->sid, offset, filled_len, e->out_bufs[slot].size);
		sc_capture_session_reject(b, s, reply, -EOVERFLOW);
		sc_session_fault(b, s, -EOVERFLOW);
		return 0;
	}

	if (e->ready_count >= SC_ENC_READY_CAP) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		sc_session_fault(b, s, -EOVERFLOW);
		return 0;
	}

	e->ready[e->ready_tail] = (struct sc_enc_output_info){
		.slot = slot,
		.offset = offset,
		.filled_len = filled_len,
		.flags = hflags,
		.picture_type = pic_type,
		.timestamp = ts_us * 1000ULL,
		.eos = is_eos,
	};
	e->ready_tail = (e->ready_tail + 1u) % SC_ENC_READY_CAP;
	e->ready_count++;
	if (filled_len) {
		e->out_received++;
		WRITE_ONCE(b->frame_outputs, b->frame_outputs + 1);
	}
	if (is_eos) {
		e->eos_fbd_seen = true;
		WRITE_ONCE(b->eos_fbds, b->eos_fbds + 1);
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	iris_sc_enc_wake(s->inst);
	return 0;
}

static int sc_enc_send_prop(struct sc8180x_boot *b, struct sc8180x_session *s,
			    const u32 *words, u32 bytes)
{
	struct iris_core *c = &b->core;
	u32 target_widx = 0;
	int ret;

	ret = READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	WRITE_ONCE(s->last_config_property, words[4]);
	WRITE_ONCE(s->last_config_port, bytes >= 24 ? words[5] : 0);
	WRITE_ONCE(b->last_config_property, words[4]);
	WRITE_ONCE(b->last_config_port, bytes >= 24 ? words[5] : 0);

	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, (void *)words, bytes);
	if (!ret)
		target_widx = READ_ONCE(c->command_queue.qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	if (!ret) {
		ret = READ_ONCE(b->irq_error);
		if (!ret && READ_ONCE(s->failed))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	}
	if (ret)
		dev_err(c->dev,
			"SC8180X ENC SET_PROPERTY sid=%u prop=%#x bytes=%u failed ret=%d\n",
			words[2], words[4], bytes, ret);
	return ret;
}

static void sc_enc_select_profile_level(struct iris_inst *inst, struct sc_enc_state *e,
					u32 *out_profile, u32 *out_level)
{
	u32 mbs = DIV_ROUND_UP(e->width, 16u) * DIV_ROUND_UP(e->height, 16u);
	u64 mbps = (u64)mbs * e->fps;

	if (e->hfi_codec == HFI_VIDEO_CODEC_H264) {
		u32 v4l2_prof = inst->fw_caps[PROFILE_H264].value;
		u32 v4l2_lvl = inst->fw_caps[LEVEL_H264].value;
		u32 min_lvl;

		switch (v4l2_prof) {
		case V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE:
			*out_profile = BIT(0);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_MAIN:
			*out_profile = BIT(1);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_STEREO_HIGH:
			*out_profile = BIT(3);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_MULTIVIEW_HIGH:
			*out_profile = BIT(4);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE:
			*out_profile = BIT(5);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_HIGH:
			*out_profile = BIT(6);
			break;
		case V4L2_MPEG_VIDEO_H264_PROFILE_HIGH:
		default:
			*out_profile = BIT(2);
			break;
		}

		if (mbs <= 3600u && mbps <= 108000ULL)
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_3_1;
		else if (mbs <= 8192u && mbps <= 245760ULL)
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_4_1;
		else if (mbs <= 8704u && mbps <= 522240ULL)
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_4_2;
		else if (mbs <= 22080u && mbps <= 589824ULL)
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_5_0;
		else if (mbs <= 36864u && mbps <= 983040ULL)
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_5_1;
		else
			min_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_5_2;

		if (!(inst->fw_caps[LEVEL_H264].flags & CAP_FLAG_CLIENT_SET) ||
		    v4l2_lvl < min_lvl)
			v4l2_lvl = min_lvl;
		if (v4l2_lvl > V4L2_MPEG_VIDEO_H264_LEVEL_5_2)
			v4l2_lvl = V4L2_MPEG_VIDEO_H264_LEVEL_5_2;
		*out_level = BIT(v4l2_lvl);
	} else {
		u32 v4l2_prof = inst->fw_caps[PROFILE_HEVC].value;
		u32 v4l2_lvl = inst->fw_caps[LEVEL_HEVC].value;
		u32 min_lvl;

		switch (v4l2_prof) {
		case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_STILL_PICTURE:
			*out_profile = BIT(2);
			break;
		case V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN:
		default:
			*out_profile = BIT(0);
			break;
		}

		if (mbs <= 3600u && mbps <= 108000ULL)
			min_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1;
		else if (mbs <= 8192u && mbps <= 245760ULL)
			min_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_4;
		else if (mbs <= 8704u && mbps <= 522240ULL)
			min_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1;
		else if (mbs <= 36864u && mbps <= 1044480ULL)
			min_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_5;
		else
			min_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1;

		if (!(inst->fw_caps[LEVEL_HEVC].flags & CAP_FLAG_CLIENT_SET) ||
		    v4l2_lvl < min_lvl)
			v4l2_lvl = min_lvl;
		if (v4l2_lvl > V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2)
			v4l2_lvl = V4L2_MPEG_VIDEO_HEVC_LEVEL_6_2;
		*out_level = BIT(v4l2_lvl);
	}
}

static int sc_enc_config_props(struct sc8180x_boot *b, struct sc8180x_session *s,
			       struct iris_inst *inst)
{
	struct sc_enc_state *e = s->enc;
	u32 sid = inst->session_id;
	u32 profile = 0, level = 0;
	u32 rc_mode, bitrate, gop, pframes, hdr_enable;
	u32 entropy_val, cabac_model;
	u32 min_qp, max_qp;
	int ret;

	sc_enc_select_profile_level(inst, e, &profile, &level);

	if (!inst->fw_caps[FRAME_RC_ENABLE].value)
		rc_mode = HFI_RATE_CONTROL_OFF;
	else if (inst->fw_caps[BITRATE_MODE].value == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR)
		rc_mode = inst->fw_caps[FRAME_SKIP_MODE].value ?
			  HFI_RATE_CONTROL_CBR_VFR : HFI_RATE_CONTROL_CBR_CFR;
	else
		rc_mode = inst->fw_caps[FRAME_SKIP_MODE].value ?
			  HFI_RATE_CONTROL_VBR_VFR : HFI_RATE_CONTROL_VBR_CFR;

	bitrate = inst->fw_caps[BITRATE].value;
	if (bitrate < 32000u)
		bitrate = 32000u;
	gop = inst->fw_caps[GOP_SIZE].value;
	pframes = gop ? gop - 1u : 0u;
	hdr_enable = inst->fw_caps[HEADER_MODE].value ==
		     V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE ? 0u : 1u;

	if (inst->fw_caps[ENTROPY_MODE].value == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC &&
	    profile != BIT(0) && profile != BIT(5)) {
		entropy_val = HFI_H264_ENTROPY_CABAC;
		cabac_model = HFI_H264_CABAC_MODEL_0;
	} else {
		entropy_val = HFI_H264_ENTROPY_CAVLC;
		cabac_model = 0;
	}

	if (e->hfi_codec == HFI_VIDEO_CODEC_HEVC) {
		min_qp = inst->fw_caps[MIN_FRAME_QP_HEVC].value;
		max_qp = inst->fw_caps[MAX_FRAME_QP_HEVC].value;
	} else {
		min_qp = inst->fw_caps[MIN_FRAME_QP_H264].value;
		max_qp = inst->fw_caps[MAX_FRAME_QP_H264].value;
	}
	min_qp = clamp_t(u32, min_qp, 1u, 51u);
	max_qp = clamp_t(u32, max_qp, min_qp, 51u);

	mutex_unlock(&inst->lock);

	{
		u32 work_mode = READ_ONCE(sc_enc_work_mode) == 2u ? 2u : 1u;
		u32 p_core[] = { 24, 0x11001, sid, 1, HFI_PROPERTY_CONFIG_VIDEOCORES_USAGE,
				 HFI_CORE_ID_1 };
		u32 p_wmode[] = { 24, 0x11001, sid, 1, HFI_PROPERTY_PARAM_WORK_MODE, work_mode };
		u32 p_stride[] = { 44, 0x11001, sid, 1,
				   HFI_PROPERTY_PARAM_UNCOMPRESSED_PLANE_ACTUAL_INFO,
				   HFI_BUFFER_INPUT, 2,
				   e->stride, e->y_scanlines,
				   e->stride, e->uv_scanlines };
		u32 p_in_sz[] = { 32, 0x11001, sid, 1, HFI_PROPERTY_PARAM_FRAME_SIZE,
				  HFI_BUFFER_INPUT, e->width, e->height };
		u32 p_out_sz[] = { 32, 0x11001, sid, 1, HFI_PROPERTY_PARAM_FRAME_SIZE,
				   HFI_BUFFER_OUTPUT, e->width, e->height };
		u32 p_fmt[] = { 28, 0x11001, sid, 1,
				HFI_PROPERTY_PARAM_UNCOMPRESSED_FORMAT_SELECT,
				HFI_BUFFER_INPUT, HFI_COLOR_FORMAT_NV12 };
		u32 p_fps[] = { 28, 0x11001, sid, 1, HFI_PROPERTY_CONFIG_FRAME_RATE,
				HFI_BUFFER_OUTPUT, e->fps << 16 };
		u32 p_pl[] = { 28, 0x11001, sid, 1, HFI_PROPERTY_PARAM_PROFILE_LEVEL_CURRENT,
			       profile, level };
		u32 p_rc[] = { 24, 0x11001, sid, 1, HFI_PROPERTY_PARAM_VENC_RATE_CONTROL,
			       rc_mode };
		u32 p_br[] = { 28, 0x11001, sid, 1, HFI_PROPERTY_CONFIG_VENC_TARGET_BITRATE,
			       bitrate, 0 };
		u32 p_gop[] = { 28, 0x11001, sid, 1, HFI_PROPERTY_CONFIG_VENC_INTRA_PERIOD,
				pframes, 0 };
		u32 p_hdr[] = { 24, 0x11001, sid, 1,
				HFI_PROPERTY_CONFIG_VENC_SYNC_FRAME_SEQUENCE_HEADER,
				hdr_enable };
		u32 p_ent[] = { 28, 0x11001, sid, 1,
				HFI_PROPERTY_PARAM_VENC_H264_ENTROPY_CONTROL,
				entropy_val, cabac_model };
		u32 p_qp[21] = { 84, 0x11001, sid, 1,
				 HFI_PROPERTY_PARAM_VENC_SESSION_QP_RANGE_V2,
				 min_qp | (min_qp << 8) | (min_qp << 16), 0xff, 7, 0, 0, 0,
				 max_qp | (max_qp << 8) | (max_qp << 16), 0xff, 7, 0, 0, 0,
				 0, 0, 0, 0 };

		ret = sc_enc_send_prop(b, s, p_core, sizeof(p_core));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_wmode, sizeof(p_wmode));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_stride, sizeof(p_stride));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_in_sz, sizeof(p_in_sz));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_out_sz, sizeof(p_out_sz));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_fmt, sizeof(p_fmt));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_fps, sizeof(p_fps));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_pl, sizeof(p_pl));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_rc, sizeof(p_rc));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_br, sizeof(p_br));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_gop, sizeof(p_gop));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_hdr, sizeof(p_hdr));
		if (!ret && e->hfi_codec == HFI_VIDEO_CODEC_H264)
			ret = sc_enc_send_prop(b, s, p_ent, sizeof(p_ent));
		if (!ret)
			ret = sc_enc_send_prop(b, s, p_qp, sizeof(p_qp));
	}

	mutex_lock(&inst->lock);
	if (!ret)
		WRITE_ONCE(b->session_configs, b->session_configs + 1);
	dev_info(b->core.dev,
		 "SC8180X ENC config sid=%u codec=%#x %ux%u@%u wmode=%u br=%u rc=%#x gop=%u pl=%#x/%#x ret=%d\n",
		 sid, e->hfi_codec, e->width, e->height, e->fps,
		 READ_ONCE(sc_enc_work_mode) == 2u ? 2u : 1u,
		 bitrate, rc_mode, gop, profile, level, ret);
	return ret;
}

static int sc_enc_set_buf_counts(struct sc8180x_boot *b, struct sc8180x_session *s,
				 struct iris_inst *inst)
{
	struct sc_enc_state *e = s->enc;
	u32 sid = inst->session_id;
	u32 p_in_cnt[] = { 32, 0x11001, sid, 1, HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL,
			   HFI_BUFFER_INPUT, e->in_count, e->in_count };
	u32 p_out_cnt[] = { 32, 0x11001, sid, 1, HFI_PROPERTY_PARAM_BUFFER_COUNT_ACTUAL,
			    HFI_BUFFER_OUTPUT, e->out_count, e->out_count };
	u32 p_out_sz[] = { 28, 0x11001, sid, 1, HFI_PROPERTY_PARAM_BUFFER_SIZE_ACTUAL,
			   HFI_BUFFER_OUTPUT, e->out_buf_size };
	int ret;

	mutex_unlock(&inst->lock);
	ret = sc_enc_send_prop(b, s, p_in_cnt, sizeof(p_in_cnt));
	if (!ret)
		ret = sc_enc_send_prop(b, s, p_out_cnt, sizeof(p_out_cnt));
	if (!ret)
		ret = sc_enc_send_prop(b, s, p_out_sz, sizeof(p_out_sz));
	mutex_lock(&inst->lock);
	return ret;
}

static int sc_enc_alloc_internal(struct sc8180x_boot *b, struct sc8180x_session *s,
				 struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	static const u32 types[5] = {
		HFI_BUFFER_INTERNAL_PERSIST,
		HFI_BUFFER_INTERNAL_PERSIST_1,
		HFI_BUFFER_INTERNAL_SCRATCH,
		HFI_BUFFER_INTERNAL_SCRATCH_1,
		HFI_BUFFER_INTERNAL_SCRATCH_2,
	};
	u32 target_widx = 0;
	unsigned int i, total = 0, sent = 0;
	int ret = 0;

	if (!qhdr)
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if (!s->req_internal[i])
			continue;
		if (s->req_internal[i] > SC_ENC_MAX_INT_BYTES)
			return -E2BIG;
		total++;
	}
	if (!total)
		return 0;

	sc_enc_ensure_sec_np(b);
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if (!s->req_internal[i])
			continue;
		if (types[i] == HFI_BUFFER_INTERNAL_PERSIST && b->sec_np_domain) {
			ret = sc_enc_alloc_sec_persist(b, s, s->req_internal[i]);
			if (ret)
				return ret;
			continue;
		}
		s->internal[i].type = types[i];
		s->internal[i].size = s->req_internal[i];
		s->internal[i].cpu = dma_alloc_coherent(c->dev, s->internal[i].size,
							&s->internal[i].iova, GFP_KERNEL);
		if (!s->internal[i].cpu || s->internal[i].iova < 0x25800000 ||
		    s->internal[i].iova > 0xdf000000 - s->internal[i].size)
			return -ENOMEM;
	}

	WRITE_ONCE(s->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(types) && !ret; i++) {
		if (!s->internal[i].iova)
			continue;
		{
			u32 pkt[9] = {
				36, HFI_CMD_SESSION_SET_BUFFERS, inst->session_id,
				types[i], s->internal[i].size, 0, s->internal[i].size, 1,
				lower_32_bits(s->internal[i].iova),
			};

			sent++;
			ret = (sent == total) ?
				iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt)) :
				iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		}
	}
	if (!ret)
		target_widx = READ_ONCE(qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (!ret)
		WRITE_ONCE(b->session_internals, b->session_internals + 1);
	return ret;
}

static int sc_enc_alloc_rings(struct sc8180x_boot *b, struct sc8180x_session *s)
{
	struct iris_core *c = &b->core;
	struct sc_enc_state *e = s->enc;
	unsigned int i;
	int ret;

	/* Input buffers are allocated lazily on repack fallback; zero-copy
	 * DMA-BUF / aligned MMAP sessions submit vb2 IOVAs directly without
	 * allocating duplicate input ring buffers. Output ring uses cacheable
	 * DMA_FROM_DEVICE pages for fast CPU bitstream reads at up to 160 Mbps. */
	for (i = 0; i < e->out_count; i++) {
		ret = sc_enc_alloc_cached_buf(c->dev, &e->out_bufs[i],
					      e->out_buf_size, DMA_BIDIRECTIONAL);
		if (ret)
			return ret;
	}
	return 0;
}

static int sc_enc_prime_outputs(struct sc8180x_boot *b, struct sc8180x_session *s,
				struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	struct sc_enc_state *e = s->enc;
	unsigned long flags;
	u32 slot, target_widx = 0;
	int ret = 0;

	WRITE_ONCE(s->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (slot = 0; slot < e->out_count; slot++) {
		u32 tag = SC_ENC_OUT_TAG_BASE + slot;
		u32 pkt[11] = {
			44, HFI_CMD_SESSION_FILL_BUFFER, inst->session_id,
			0 /* stream_id */, 0 /* offset */, e->out_buf_size,
			0 /* filled_len */, tag, lower_32_bits(e->out_bufs[slot].iova),
			0, 0,
		};

		spin_lock_irqsave(&s->pipe_lock, flags);
		e->out_tags[slot] = tag;
		e->out_in_fw_mask |= BIT(slot);
		spin_unlock_irqrestore(&s->pipe_lock, flags);

		ret = (slot + 1u == e->out_count) ?
			iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt)) :
			iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
		b->pool_submitted++;
	}
	e->out_seq = 1;
	if (!ret)
		target_widx = READ_ONCE(qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (!ret) {
		WRITE_ONCE(s->frame_armed, true);
		WRITE_ONCE(b->session_fills, b->session_fills + 1);
	}
	return ret;
}

int iris_sc_enc_session_open(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s;
	struct sc_enc_state *e;
	unsigned long flags;
	unsigned int slot;
	u32 hfi_codec, w, h, fps;
	u64 need;
	int ret = 0;

	if (!b->v4l2_mode || !iris_sc_boot_ready(inst->core))
		return -EIO;
	if (inst->hfi_session_opened)
		return 0;
	if (inst->sc_session)
		return -EBUSY;

	hfi_codec = sc_enc_v4l2_to_hfi_codec(inst->codec);
	if (!hfi_codec || !(READ_ONCE(b->encode_codecs) & hfi_codec)) {
		dev_warn(b->core.dev,
			 "SC8180X ENC codec %#x unavailable (firmware encode_codecs=%#x)\n",
			 hfi_codec, READ_ONCE(b->encode_codecs));
		return -EOPNOTSUPP;
	}

	w = inst->fmt_src->fmt.pix_mp.width;
	h = inst->fmt_src->fmt.pix_mp.height;
	fps = inst->operating_rate ? inst->operating_rate :
	      (inst->frame_rate ? inst->frame_rate : DEFAULT_FPS);
	if (w < 96u || h < 96u || w > SC_NEXT_MAX_WIDTH || h > SC_NEXT_MAX_HEIGHT)
		return -EINVAL;

	mutex_unlock(&inst->lock);
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!s || !e) {
		kfree(e);
		kfree(s);
		mutex_lock(&inst->lock);
		return -ENOMEM;
	}
	mutex_init(&s->lock);
	spin_lock_init(&s->pipe_lock);
	init_completion(&s->cmd_done);
	init_completion(&s->frame_sequence_done);
	init_completion(&s->frame_input_done);
	init_completion(&s->frame_output_done);
	init_completion(&s->eos_input_done);
	init_completion(&s->eos_output_done);
	s->boot = b;
	s->inst = inst;
	s->is_encoder = true;
	s->enc = e;

	mutex_lock(&s->lock);
	mutex_lock(&inst->lock);
	if (!b->v4l2_mode || !iris_sc_boot_ready(inst->core)) {
		ret = -EIO;
		goto err_free;
	}
	if (inst->hfi_session_opened) {
		mutex_unlock(&s->lock);
		kfree(e);
		kfree(s);
		return 0;
	}
	if (inst->sc_session) {
		ret = -EBUSY;
		goto err_free;
	}

	s->sid = inst->session_id;
	s->enc_fps = fps;
	e->hfi_codec = hfi_codec;
	e->width = w;
	e->height = h;
	e->fps = fps;
	e->stride = ALIGN(w, 128u);
	e->y_scanlines = ALIGN(h, 32u);
	e->uv_scanlines = e->y_scanlines / 2u;
	e->yuv_size = ALIGN(e->stride * (e->y_scanlines + e->uv_scanlines), PAGE_SIZE);

	/* Populate s->format so sc_recalc_perf() scales clocks & BW cleanly. */
	s->format.codec = hfi_codec;
	s->format.width = w;
	s->format.height = h;
	s->format.bit_depth = 8;

	mutex_lock(&b->session_lock);
	spin_lock_irqsave(&b->sessions_lock, flags);
	for (slot = 0; slot < SC_MAX_SESSIONS; slot++) {
		if (!b->active_sessions[slot]) {
			b->active_sessions[slot] = s;
			b->active_session_count++;
			break;
		}
	}
	spin_unlock_irqrestore(&b->sessions_lock, flags);
	if (slot >= SC_MAX_SESSIONS) {
		mutex_unlock(&b->session_lock);
		ret = -EBUSY;
		goto err_free;
	}
	WRITE_ONCE(inst->sc_session, s);
	sc_recalc_perf(b, "enc-open");
	mutex_unlock(&b->session_lock);

	ret = sc_session_command(b, s, inst, true);
	if (!ret)
		ret = sc_enc_config_props(b, s, inst);
	if (!ret)
		ret = sc_session_query(b, s, inst);
	if (!ret && e->unknown_type) {
		dev_err(b->core.dev,
			"SC8180X ENC sid=%u firmware requires unsupported buffer type=%#x size=%u; refusing to start\n",
			inst->session_id, e->unknown_type, e->unknown_size);
		ret = -EOPNOTSUPP;
	}
	if (!ret) {
		u32 cap_sz = inst->fmt_dst->fmt.pix_mp.plane_fmt[0].sizeimage;

		e->in_count = clamp_t(u32, max(e->req_input_count, 4u), 4u, SC_ENC_MAX_IN);
		e->out_count = clamp_t(u32, max(e->req_output_count, 4u), 4u, SC_ENC_MAX_OUT);
		e->in_buf_size = ALIGN(max(e->req_input_size, e->yuv_size), PAGE_SIZE);
		e->out_buf_size = ALIGN(max(e->req_output_size, cap_sz), PAGE_SIZE);
		if (!e->in_buf_size || e->in_buf_size > SC_ENC_MAX_BUF_BYTES ||
		    !e->out_buf_size || e->out_buf_size > SC_ENC_MAX_BUF_BYTES) {
			ret = -E2BIG;
		} else {
			need = (u64)e->in_count * e->in_buf_size +
			       (u64)e->out_count * e->out_buf_size +
			       s->req_internal[0] + s->req_internal[1] +
			       s->req_internal[2] + s->req_internal[3] + s->req_internal[4];
			mutex_lock(&b->session_lock);
			if (b->total_iova_bytes + need > SC_TOTAL_IOVA_BUDGET) {
				ret = -ENOMEM;
				dev_warn(b->core.dev,
					 "SC8180X ENC IOVA budget exceeded sid=%u need=%llu used=%llu\n",
					 inst->session_id, need, b->total_iova_bytes);
			} else {
				s->iova_bytes = need;
				b->total_iova_bytes += need;
			}
			mutex_unlock(&b->session_lock);
		}
	}
	if (!ret)
		ret = sc_enc_set_buf_counts(b, s, inst);
	if (!ret)
		ret = sc_enc_alloc_internal(b, s, inst);
	if (!ret)
		ret = sc_enc_alloc_rings(b, s);
	if (!ret)
		ret = sc_session_load(b, s, inst);
	if (!ret)
		ret = sc_session_start(b, s, inst);
	if (!ret)
		ret = sc_enc_prime_outputs(b, s, inst);

	WRITE_ONCE(b->session_result, ret);
	if (ret) {
		/* Nothing was handed to firmware yet: end the session cleanly so a
		 * refused encoder open never leaves a half-configured session. */
		if (inst->hfi_session_opened && !s->dma_owned && !READ_ONCE(s->failed) &&
		    !READ_ONCE(b->irq_error))
			sc_session_command(b, s, inst, false);
		if (!inst->hfi_session_opened && !s->dma_owned) {
			mutex_lock(&b->session_lock);
			sc_session_unregister_locked(b, s);
			b->total_iova_bytes -= min(b->total_iova_bytes, s->iova_bytes);
			s->iova_bytes = 0;
			sc_recalc_perf(b, "enc-open-err");
			mutex_unlock(&b->session_lock);
			sc_session_free_dma(b, s);
			WRITE_ONCE(inst->sc_session, NULL);
			goto err_free;
		}
		sc_session_fault(b, s, ret);
	} else {
		dev_info(b->core.dev,
			 "SC8180X ENC started sid=%u in=%ux%u out=%ux%u int=%u(%pad)/%u(%pad)/%u(%pad)/%u(%pad)/%u(%pad)\n",
			 inst->session_id, e->in_count, e->in_buf_size,
			 e->out_count, e->out_buf_size,
			 s->req_internal[0], &s->internal[0].iova,
			 s->req_internal[1], &s->internal[1].iova,
			 s->req_internal[2], &s->internal[2].iova,
			 s->req_internal[3], &s->internal[3].iova,
			 s->req_internal[4], &s->internal[4].iova);
	}
	mutex_unlock(&s->lock);
	return ret;

err_free:
	mutex_unlock(&s->lock);
	kfree(s->enc);
	kfree(s);
	return ret;
}

void iris_sc_enc_drain_in_vbs(struct iris_inst *inst)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e = (s && s->is_encoder) ? s->enc : NULL;
	unsigned long flags;
	unsigned int i;

	if (!e)
		return;
	for (i = 0; i < SC_ENC_MAX_IN; i++) {
		struct vb2_v4l2_buffer *vb;

		spin_lock_irqsave(&s->pipe_lock, flags);
		vb = e->in_vbs[i];
		e->in_vbs[i] = NULL;
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		if (vb)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static int sc_enc_session_close_locked(struct sc8180x_boot *b, struct sc8180x_session *s,
				       struct iris_inst *inst)
{
	struct sc_enc_state *e = s->enc;
	int ret;

	ret = sc_session_stop(b, s, inst);
	if (!ret)
		ret = sc_session_release(b, s, inst);
	if (!ret)
		ret = sc_session_command(b, s, inst, false);
	if (!ret) {
		s->dma_release_ready = true;
		WRITE_ONCE(b->session_rounds, b->session_rounds + 1);
	}
	if (e) {
		iris_sc_enc_drain_in_vbs(inst);
		dev_info(b->core.dev,
			 "SC8180X ENC summary sid=%u codec=%#x %ux%u@%u in=%llu/%llu(zc=%llu,cp=%llu) out=%llu/%llu ret=%d\n",
			 inst->session_id, e->hfi_codec, e->width, e->height, e->fps,
			 e->in_submitted, e->in_acked, e->zero_copy_frames, e->repack_frames,
			 e->out_received, e->out_delivered, ret);
	}
	return ret;
}

void iris_sc_enc_progress(struct iris_inst *inst, struct sc_enc_progress *out)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e;
	unsigned long flags;

	memset(out, 0, sizeof(*out));
	if (!s || !s->is_encoder || !s->enc) {
		out->error = READ_ONCE(b->irq_error);
		return;
	}
	e = s->enc;
	spin_lock_irqsave(&s->pipe_lock, flags);
	out->in_submitted = e->in_submitted;
	out->in_acked = e->in_acked;
	out->out_received = e->out_received;
	out->out_delivered = e->out_delivered;
	out->free_in_slots = e->in_count > hweight32(e->in_busy_mask) ?
			     e->in_count - hweight32(e->in_busy_mask) : 0;
	out->ready_outputs = e->ready_count;
	out->eos_sent = e->eos_sent;
	out->eos_fbd_seen = e->eos_fbd_seen;
	out->eos_delivered = e->eos_delivered;
	out->error = s->pipe.error;
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (READ_ONCE(b->irq_error))
		out->error = READ_ONCE(b->irq_error);
}

static int sc_enc_copy_nv12(struct sc_enc_state *e, void *dst_buf, const void *src_buf,
			    u32 bytesused, u32 src_w, u32 src_h, u32 src_stride)
{
	u32 uv_h = (src_h + 1u) >> 1;
	u32 user_y = src_stride * src_h;
	u32 user_uv = src_stride * uv_h;
	u32 copy_w = min(src_stride, e->stride);
	u32 pad_y_end = min(ALIGN(src_h, 16u), e->y_scanlines);
	u32 pad_uv_end = min(ALIGN(uv_h, 8u), e->uv_scanlines);
	const u8 *src = src_buf;
	const u8 *src_uv;
	u8 *dst = dst_buf;
	u8 *dst_uv;
	u32 y;

	if (src_w != e->width || src_h != e->height || src_stride < src_w)
		return -EINVAL;
	if ((u64)user_y + user_uv > bytesused)
		return -EINVAL;

	if (src_stride == e->stride) {
		memcpy(dst, src, user_y);
	} else {
		for (y = 0; y < src_h; y++)
			memcpy(dst + y * e->stride, src + y * src_stride, copy_w);
	}
	for (y = src_h; y < pad_y_end; y++)
		memcpy(dst + y * e->stride, dst + (src_h - 1u) * e->stride, e->stride);

	src_uv = src + user_y;
	dst_uv = dst + e->stride * e->y_scanlines;
	if (src_stride == e->stride) {
		memcpy(dst_uv, src_uv, user_uv);
	} else {
		for (y = 0; y < uv_h; y++)
			memcpy(dst_uv + y * e->stride, src_uv + y * src_stride, copy_w);
	}
	for (y = uv_h; y < pad_uv_end; y++)
		memcpy(dst_uv + y * e->stride, dst_uv + (uv_h - 1u) * e->stride, e->stride);

	return 0;
}

int iris_sc_enc_submit_frame(struct iris_inst *inst, struct vb2_v4l2_buffer *src_vb,
			     const void *src_vaddr, dma_addr_t src_iova,
			     u32 src_plane_size, u32 bytesused,
			     u32 src_w, u32 src_h, u32 src_stride,
			     u64 timestamp_ns, bool *held_out)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e;
	struct hfi_session_empty_buffer_uncompressed_pkt pkt = {};
	unsigned long flags;
	dma_addr_t pkt_iova;
	u32 slot = SC_ENC_MAX_IN, tag = 0;
	u64 ts_us = div_u64(timestamp_ns, 1000u);
	bool zero_copy;
	int ret;

	if (held_out)
		*held_out = false;
	if (!s || !s->is_encoder || !s->enc)
		return -EIO;
	e = s->enc;

	mutex_lock(&s->lock);
	if (READ_ONCE(s->failed) || !inst->hfi_session_opened ||
	    !iris_sc_boot_ready(&b->core)) {
		mutex_unlock(&s->lock);
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	}

	/* Zero-copy whenever the vb2 buffer already has a valid Venus IOVA and
	 * Venus-aligned NV12 layout (stride == ALIGN(w,128), size >= yuv_size).
	 * This covers VA-API DMA-BUF imports and aligned MMAP buffers without
	 * any CPU copy. Packed MMAP frames (e.g. ffmpeg 1920x1080) repack into
	 * lazy-allocated cacheable DMA_TO_DEVICE pages. */
	zero_copy = src_vb && src_iova >= SC_ENC_IOVA_MIN &&
		    src_iova <= SC_ENC_IOVA_MAX - e->in_buf_size &&
		    src_plane_size >= e->in_buf_size &&
		    src_w == e->width && src_h == e->height &&
		    src_stride == e->stride && bytesused >= e->yuv_size;

	spin_lock_irqsave(&s->pipe_lock, flags);
	for (slot = 0; slot < e->in_count; slot++) {
		if (!(e->in_busy_mask & BIT(slot))) {
			e->in_busy_mask |= BIT(slot);
			tag = SC_ENC_IN_TAG_BASE + e->in_seq * SC_ENC_MAX_IN + slot;
			e->in_seq++;
			e->in_tags[slot] = tag;
			e->in_vbs[slot] = zero_copy ? src_vb : NULL;
			break;
		}
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	if (slot >= e->in_count) {
		mutex_unlock(&s->lock);
		return -EAGAIN;
	}

	if (zero_copy) {
		pkt_iova = src_iova;
		dma_wmb();
	} else {
		if (!src_vaddr) {
			ret = -EINVAL;
		} else {
			ret = sc_enc_alloc_cached_buf(b->core.dev, &e->in_bufs[slot],
						      e->in_buf_size, DMA_TO_DEVICE);
		}
		if (!ret) {
			dma_sync_sgtable_for_cpu(b->core.dev, e->in_bufs[slot].sgt,
						 DMA_TO_DEVICE);
			ret = sc_enc_copy_nv12(e, e->in_bufs[slot].cpu, src_vaddr,
					       bytesused, src_w, src_h, src_stride);
		}
		if (ret) {
			spin_lock_irqsave(&s->pipe_lock, flags);
			e->in_busy_mask &= ~BIT(slot);
			e->in_vbs[slot] = NULL;
			spin_unlock_irqrestore(&s->pipe_lock, flags);
			mutex_unlock(&s->lock);
			return ret;
		}
		flush_kernel_vmap_range(e->in_bufs[slot].cpu, e->yuv_size);
		dma_sync_sgtable_for_device(b->core.dev, e->in_bufs[slot].sgt,
					    DMA_TO_DEVICE);
		pkt_iova = e->in_bufs[slot].iova;
	}

	pkt.shdr.hdr.size = sizeof(pkt);
	pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
	pkt.shdr.session_id = s->sid;
	pkt.view_id = 0;
	pkt.time_stamp_hi = upper_32_bits(ts_us);
	pkt.time_stamp_lo = lower_32_bits(ts_us);
	pkt.flags = 0;
	pkt.alloc_len = e->in_buf_size;
	pkt.filled_len = e->yuv_size;
	pkt.offset = 0;
	pkt.input_tag = tag;
	pkt.packet_buffer = lower_32_bits(pkt_iova);

	if (!e->in_submitted)
		dev_info(b->core.dev,
			 "SC8180X ENC first ETB sid=%u slot=%u zc=%u iova=%#x alloc=%u filled=%u ts_us=%llu\n",
			 s->sid, slot, zero_copy ? 1u : 0u, pkt.packet_buffer,
			 pkt.alloc_len, pkt.filled_len, ts_us);

	mutex_lock(&b->core.lock);
	ret = iris_hfi_queue_cmd_write_locked(&b->core, &pkt, sizeof(pkt));
	mutex_unlock(&b->core.lock);

	if (ret) {
		spin_lock_irqsave(&s->pipe_lock, flags);
		e->in_busy_mask &= ~BIT(slot);
		e->in_vbs[slot] = NULL;
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		sc_session_fault(b, s, ret);
	} else {
		spin_lock_irqsave(&s->pipe_lock, flags);
		e->in_submitted++;
		if (zero_copy)
			e->zero_copy_frames++;
		else
			e->repack_frames++;
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		WRITE_ONCE(b->frame_inputs, b->frame_inputs + 1);
		if (held_out)
			*held_out = zero_copy;
	}
	mutex_unlock(&s->lock);
	return ret;
}

int iris_sc_enc_submit_eos(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e;
	struct hfi_session_empty_buffer_uncompressed_pkt pkt = {};
	unsigned long flags;
	u32 slot, tag;
	int ret;

	if (!s || !s->is_encoder || !s->enc)
		return -EIO;
	e = s->enc;

	mutex_lock(&s->lock);
	if (READ_ONCE(s->failed) || !inst->hfi_session_opened ||
	    !iris_sc_boot_ready(&b->core)) {
		mutex_unlock(&s->lock);
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	}

	spin_lock_irqsave(&s->pipe_lock, flags);
	if (e->eos_sent) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		mutex_unlock(&s->lock);
		return 0;
	}
	for (slot = 0; slot < e->in_count; slot++) {
		if (!(e->in_busy_mask & BIT(slot)))
			break;
	}
	if (slot >= e->in_count) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		mutex_unlock(&s->lock);
		return -EAGAIN;
	}
	tag = SC_ENC_EOS_TAG_BASE + slot;
	e->in_busy_mask |= BIT(slot);
	e->eos_slot = slot;
	e->eos_tag = tag;
	e->eos_sent = true;
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	ret = sc_enc_alloc_cached_buf(b->core.dev, &e->in_bufs[slot],
				      e->in_buf_size, DMA_TO_DEVICE);
	if (ret) {
		spin_lock_irqsave(&s->pipe_lock, flags);
		e->in_busy_mask &= ~BIT(slot);
		e->eos_sent = false;
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		mutex_unlock(&s->lock);
		return ret;
	}

	pkt.shdr.hdr.size = sizeof(pkt);
	pkt.shdr.hdr.pkt_type = HFI_CMD_SESSION_EMPTY_BUFFER;
	pkt.shdr.session_id = s->sid;
	pkt.flags = HFI_BUFFERFLAG_EOS;
	pkt.alloc_len = e->in_buf_size;
	pkt.filled_len = 0;
	pkt.offset = 0;
	pkt.input_tag = tag;
	pkt.packet_buffer = lower_32_bits(e->in_bufs[slot].iova);

	WRITE_ONCE(b->eos_requests, b->eos_requests + 1);
	mutex_lock(&b->core.lock);
	ret = iris_hfi_queue_cmd_write_locked(&b->core, &pkt, sizeof(pkt));
	mutex_unlock(&b->core.lock);
	if (ret)
		sc_session_fault(b, s, ret);
	mutex_unlock(&s->lock);
	return ret;
}

int iris_sc_enc_pop_output(struct iris_inst *inst, void *dst, u32 dst_size,
			   struct sc_enc_output_info *info)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e;
	unsigned long flags;

	if (!s || !s->is_encoder || !s->enc)
		return -EIO;
	e = s->enc;

	spin_lock_irqsave(&s->pipe_lock, flags);
	if (!e->ready_count) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		return -EAGAIN;
	}
	*info = e->ready[e->ready_head];
	e->ready_head = (e->ready_head + 1u) % SC_ENC_READY_CAP;
	e->ready_count--;
	if (info->filled_len)
		e->out_delivered++;
	if (info->eos) {
		e->eos_delivered = true;
		WRITE_ONCE(b->eos_completed, b->eos_completed + 1);
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	if (info->filled_len) {
		if (!dst || info->filled_len > dst_size ||
		    info->slot >= e->out_count ||
		    (u64)info->offset + info->filled_len > e->out_bufs[info->slot].size)
			return -EOVERFLOW;
		dma_sync_sgtable_for_cpu(b->core.dev, e->out_bufs[info->slot].sgt,
					 DMA_BIDIRECTIONAL);
		invalidate_kernel_vmap_range(e->out_bufs[info->slot].cpu,
					     PAGE_ALIGN(info->offset + info->filled_len));
		memcpy(dst, (const u8 *)e->out_bufs[info->slot].cpu + info->offset,
		       info->filled_len);
	}
	return 0;
}

int iris_sc_enc_requeue_output(struct iris_inst *inst, u32 slot)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct sc_enc_state *e;
	unsigned long flags;
	u32 tag;
	u32 pkt[11];
	int ret;

	if (!s || !s->is_encoder || !s->enc)
		return -EIO;
	e = s->enc;
	if (slot >= e->out_count)
		return -EINVAL;

	mutex_lock(&b->core.lock);
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (READ_ONCE(s->failed) || READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_STOP ||
	    e->eos_fbd_seen) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		mutex_unlock(&b->core.lock);
		return 0;
	}
	tag = SC_ENC_OUT_TAG_BASE + e->out_seq * SC_ENC_MAX_OUT + slot;
	e->out_seq++;
	e->out_tags[slot] = tag;
	e->out_in_fw_mask |= BIT(slot);
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	flush_kernel_vmap_range(e->out_bufs[slot].cpu, e->out_bufs[slot].size);
	dma_sync_sgtable_for_device(b->core.dev, e->out_bufs[slot].sgt,
				    DMA_BIDIRECTIONAL);

	pkt[0] = 44;
	pkt[1] = HFI_CMD_SESSION_FILL_BUFFER;
	pkt[2] = s->sid;
	pkt[3] = 0;
	pkt[4] = 0;
	pkt[5] = e->out_buf_size;
	pkt[6] = 0;
	pkt[7] = tag;
	pkt[8] = lower_32_bits(e->out_bufs[slot].iova);
	pkt[9] = 0;
	pkt[10] = 0;

	ret = iris_hfi_queue_cmd_write_locked(&b->core, pkt, sizeof(pkt));
	if (!ret) {
		b->pool_submitted++;
		b->pool_requeues++;
	}
	mutex_unlock(&b->core.lock);
	if (ret)
		sc_session_fault(b, s, ret);
	return ret;
}

void iris_sc_enc_fault(struct iris_inst *inst, int error)
{
	struct sc8180x_boot *b;
	struct sc8180x_session *s;

	if (!inst || error >= 0)
		return;
	b = container_of(inst->core, struct sc8180x_boot, core);
	s = READ_ONCE(inst->sc_session);
	if (s)
		sc_session_fault(b, s, error);
	else
		iris_sc_enc_wake(inst);
}

int iris_sc_enc_set_bitrate(struct iris_inst *inst, u32 bitrate)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	u32 pkt[7];
	int ret;

	if (!s || !s->is_encoder || !s->enc || !inst->hfi_session_opened)
		return 0;
	if (bitrate < 32000u)
		bitrate = 32000u;

	pkt[0] = sizeof(pkt);
	pkt[1] = HFI_CMD_SESSION_SET_PROPERTY;
	pkt[2] = s->sid;
	pkt[3] = 1;
	pkt[4] = HFI_PROPERTY_CONFIG_VENC_TARGET_BITRATE;
	pkt[5] = bitrate;
	pkt[6] = 0;

	mutex_lock(&b->core.lock);
	ret = iris_hfi_queue_cmd_write_locked(&b->core, pkt, sizeof(pkt));
	mutex_unlock(&b->core.lock);
	return ret;
}

int iris_sc_enc_set_framerate(struct iris_inst *inst, u32 fps)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	u32 pkt[7];
	int ret;

	if (!s || !s->is_encoder || !s->enc || !inst->hfi_session_opened || !fps)
		return 0;
	WRITE_ONCE(s->enc->fps, fps);
	WRITE_ONCE(s->enc_fps, fps);

	pkt[0] = sizeof(pkt);
	pkt[1] = HFI_CMD_SESSION_SET_PROPERTY;
	pkt[2] = s->sid;
	pkt[3] = 1;
	pkt[4] = HFI_PROPERTY_CONFIG_FRAME_RATE;
	pkt[5] = HFI_BUFFER_OUTPUT;
	pkt[6] = fps << 16;

	mutex_lock(&b->core.lock);
	ret = iris_hfi_queue_cmd_write_locked(&b->core, pkt, sizeof(pkt));
	mutex_unlock(&b->core.lock);

	if (!ret) {
		mutex_lock(&b->session_lock);
		sc_recalc_perf(b, "enc-fps");
		mutex_unlock(&b->session_lock);
	}
	return ret;
}

int iris_sc_enc_request_sync_frame(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	u32 pkt[5];
	int ret;

	if (!s || !s->is_encoder || !s->enc || !inst->hfi_session_opened)
		return 0;

	pkt[0] = sizeof(pkt);
	pkt[1] = HFI_CMD_SESSION_SET_PROPERTY;
	pkt[2] = s->sid;
	pkt[3] = 1;
	pkt[4] = HFI_PROPERTY_CONFIG_VENC_REQUEST_SYNC_FRAME;

	mutex_lock(&b->core.lock);
	ret = iris_hfi_queue_cmd_write_locked(&b->core, pkt, sizeof(pkt));
	mutex_unlock(&b->core.lock);
	return ret;
}

#endif
