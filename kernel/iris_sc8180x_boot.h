/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_BOOT_H
#define IRIS_SC8180X_BOOT_H
#include <linux/types.h>
struct device;
struct clk;
struct reset_control;
struct icc_path;
struct sc8180x_boot;
struct iris_core;
struct iris_inst;
struct iris_sc_import_output2;
struct iris_sc_output2_handoff;
struct iris_sc_output2_export_fd;
bool iris_sc_cpu_output2_supported(void);
bool iris_sc_ubwc_output_supported(void);
int iris_sc_output2_export_fd(struct iris_inst *inst, struct iris_sc_output2_export_fd *req);
int iris_sc_output2_handoff(struct iris_inst *inst, struct iris_sc_output2_handoff *req);
int iris_sc_import_output2(struct iris_inst *inst, const struct iris_sc_import_output2 *req);
void iris_sc_import_put(struct iris_inst *inst);
struct video_device;
struct work_struct;
struct file;
struct v4l2_decoder_cmd;
struct v4l2_fh;
struct v4l2_event_subscription;
struct v4l2_buffer;
void iris_sc_v4l2_source_init(struct iris_inst *inst);
bool iris_sc_v4l2_source_ready(struct iris_inst *inst);
bool iris_sc_v4l2_source_work(struct iris_inst *inst);
void iris_sc_v4l2_source_cancel(struct iris_inst *inst);
void iris_sc_v4l2_drain_init(struct iris_inst *inst);
void iris_sc_v4l2_drain_cancel(struct iris_inst *inst);
void iris_sc_v4l2_frame_returned(struct iris_inst *inst, int ret);
int iris_sc_v4l2_async_stop(struct iris_inst *inst);
int iris_sc_v4l2_async_start(struct iris_inst *inst);
int iris_sc_v4l2_resume(struct iris_inst *inst);
int iris_sc_v4l2_queued_qbuf(struct file *file, void *fh, struct v4l2_buffer *buffer);
int iris_sc_v4l2_drain(struct iris_inst *inst);
int iris_sc_v4l2_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *cmd);
int iris_sc_v4l2_try_decoder_cmd(struct file *file, void *fh, struct v4l2_decoder_cmd *cmd);
int iris_sc_v4l2_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub);
void iris_sc_v4l2_frame_work(struct work_struct *work);
void iris_sc_v4l2_cancel_frame(struct iris_inst *inst);
int iris_sc_v4l2_decode_buffer(struct iris_inst *inst, const void *input,
		unsigned long input_size, void *capture, unsigned long capture_size);
struct iris_core *iris_sc_boot_core(struct sc8180x_boot *b);
bool iris_sc_boot_ready(struct iris_core *core);
u32 iris_sc_boot_encode_codecs(struct iris_core *core);
/* Session calls require inst->lock; detach requires it to be released. */
int iris_sc_v4l2_session_open(struct iris_inst *inst);
int iris_sc_v4l2_session_close(struct iris_inst *inst);
void iris_sc_v4l2_session_detach(struct iris_inst *inst);
struct sc8180x_boot *iris_sc_boot_alloc(struct device *dev);
void iris_sc_boot_clock(struct sc8180x_boot *b, unsigned int i, struct clk *clk);
void iris_sc_boot_reset(struct sc8180x_boot *b, unsigned int i, struct reset_control *rst);
void iris_sc_boot_icc(struct sc8180x_boot *b, unsigned int i, struct icc_path *path);
ssize_t iris_sc_boot_status(struct sc8180x_boot *b, char *buf);
ssize_t iris_sc_rx_reject(struct sc8180x_boot *b,char *buf);
ssize_t iris_sc_format_status(struct sc8180x_boot *b,char *buf);
ssize_t iris_sc_fill_replies(struct sc8180x_boot *b, char *buf);
int iris_sc_boot_start(struct sc8180x_boot *b, const u8 *expected_hash, unsigned int stage);
bool iris_sc_boot_attempted(struct sc8180x_boot *b);
bool iris_sc_boot_suspend_idle(struct sc8180x_boot *b);
int iris_sc_boot_keep_domains(struct sc8180x_boot *b);
void iris_sc_boot_release_domains(struct sc8180x_boot *b);
void iris_sc_enc_cleanup_sec_np(struct sc8180x_boot *b);
#endif
