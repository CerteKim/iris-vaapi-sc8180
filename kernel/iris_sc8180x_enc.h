/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_ENC_H
#define IRIS_SC8180X_ENC_H

#include <linux/types.h>
#include <linux/videodev2.h>

struct file;
struct iris_inst;
struct vb2_queue;
struct v4l2_buffer;
struct v4l2_encoder_cmd;
struct v4l2_event_subscription;
struct v4l2_fh;

struct sc_enc_progress {
	u64 in_submitted;
	u64 in_acked;
	u64 out_received;
	u64 out_delivered;
	u32 free_in_slots;
	u32 ready_outputs;
	bool eos_sent;
	bool eos_fbd_seen;
	bool eos_delivered;
	int error;
};

struct sc_enc_output_info {
	u32 slot;
	u32 offset;
	u32 filled_len;
	u32 flags;
	u32 picture_type;
	u64 timestamp;
	bool eos;
};

struct vb2_v4l2_buffer;

/* Core/HFI entry points (implemented in iris_sc8180x_enc_core.h via iris_sc8180x_boot.c) */
int iris_sc_enc_session_open(struct iris_inst *inst);
void iris_sc_enc_progress(struct iris_inst *inst, struct sc_enc_progress *out);
int iris_sc_enc_submit_frame(struct iris_inst *inst, struct vb2_v4l2_buffer *src_vb,
			     const void *src_vaddr, dma_addr_t src_iova,
			     u32 src_plane_size, u32 bytesused,
			     u32 src_w, u32 src_h, u32 src_stride,
			     u64 timestamp_ns, bool *held_out);
int iris_sc_enc_submit_eos(struct iris_inst *inst);
int iris_sc_enc_pop_output(struct iris_inst *inst, void *dst, u32 dst_size,
			   struct sc_enc_output_info *info);
int iris_sc_enc_requeue_output(struct iris_inst *inst, u32 slot);
void iris_sc_enc_drain_in_vbs(struct iris_inst *inst);
void iris_sc_enc_fault(struct iris_inst *inst, int error);
int iris_sc_enc_set_bitrate(struct iris_inst *inst, u32 bitrate);
int iris_sc_enc_set_framerate(struct iris_inst *inst, u32 fps);
int iris_sc_enc_request_sync_frame(struct iris_inst *inst);

/* V4L2/vb2/worker entry points (implemented in iris_sc8180x_enc.c) */
void iris_sc_enc_init(struct iris_inst *inst);
void iris_sc_enc_wake(struct iris_inst *inst);
void iris_sc_enc_cancel(struct iris_inst *inst);
int iris_sc_enc_queue_setup(struct iris_inst *inst, struct vb2_queue *q,
			    unsigned int *num_buffers, unsigned int *num_planes,
			    unsigned int sizes[]);
void iris_sc_enc_stop_streaming(struct iris_inst *inst, struct vb2_queue *q);
int iris_sc_enc_streamon(struct file *file, void *fh, enum v4l2_buf_type type);
int iris_sc_enc_qbuf(struct file *file, void *fh, struct v4l2_buffer *buf);
int iris_sc_enc_try_encoder_cmd(struct file *file, void *fh,
				struct v4l2_encoder_cmd *cmd);
int iris_sc_enc_encoder_cmd(struct file *file, void *fh,
			    struct v4l2_encoder_cmd *cmd);
int iris_sc_enc_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub);
bool iris_sc_enc_allow_cmd(const u32 *words, u32 pkt_size);

#endif
