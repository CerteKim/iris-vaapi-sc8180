/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_ASYNC_H
#define IRIS_SC8180X_ASYNC_H
#include <linux/types.h>
#include <linux/videodev2.h>
struct iris_inst;
struct file;
struct v4l2_buffer;
#define SC_ASYNC_DRC_PENDING 1
struct sc_async_progress {
 u64 submitted, acked, received, delivered;
 u32 active, queued;
 bool sequence, eos_sent, eos_replied, last_ready, output2_input_paused;
 bool pair_ready;
 bool drc_pending, drc_wait_capture;
 int error;
};
void iris_sc_async_init(struct iris_inst *inst);
void iris_sc_async_wake(struct iris_inst *inst);
void iris_sc_async_cancel(struct iris_inst *inst);
int iris_sc_async_qbuf(struct file *file,void *fh,struct v4l2_buffer *buf);
int iris_sc_async_streamon(struct file *file,void *fh,enum v4l2_buf_type type);
int iris_sc_async_stop(struct iris_inst *inst);
struct sc_async_capture {
 void *data;
 u32 size, kind, frame_w, frame_h;
 u64 stamp;
};
int iris_sc_async_submit(struct iris_inst *inst,const void *input,u32 bytes,u64 stamp,
                         struct sc_async_capture *previous);
int iris_sc_async_read(struct iris_inst *inst,void *capture,u32 bytes,u64 *stamp,u32 *kind,
                       u32 *frame_w, u32 *frame_h);
int iris_sc_async_eos(struct iris_inst *inst);
int iris_sc_async_last(struct iris_inst *inst);
int iris_sc_async_drc_step(struct iris_inst *inst, bool dst_done_empty);
bool iris_sc_async_drc_pending(struct iris_inst *inst);
bool iris_sc_async_drc_waiting(struct iris_inst *inst);
void iris_sc_async_drc_capture_ready(struct iris_inst *inst);
void iris_sc_async_drc_capture_stopped(struct iris_inst *inst);
void iris_sc_async_progress(struct iris_inst *inst,struct sc_async_progress *out);
void iris_sc_async_fault(struct iris_inst *inst,int error);
#endif
