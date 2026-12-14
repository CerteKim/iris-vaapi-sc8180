// SPDX-License-Identifier: GPL-2.0-only
/* Board bootstrap from the tested Stage52 sequence. HFI command publication,
 * message consumption and Gen1 dispatch use the complete Iris implementation.
 * Once powered, resources remain held; no implicit shutdown/recovery/retry.
 */
#include "iris_sc8180x_boot.h"
#include "iris_core.h"
#include "iris_hfi_gen1.h"
#include "iris_hfi_gen1_defines.h"
#include "iris_instance.h"
#include "iris_hfi_queue.h"
#include "iris_sc8180x_irq.h"
#include "iris_sc8180x_irq_trace.h"
#include "iris_sc8180x_irq_progress.h"
#include "iris_sc8180x_pool.h"
#include "iris_sc8180x_pipe.h"
#include "iris_sc8180x_rx_audit.h"
#include "iris_sc8180x_async.h"
#include "iris_sc8180x_enc.h"
#include "iris_sc8180x_frame.h"
#include "h264-720p-color.h"
#include <media/v4l2-event.h>
#include <linux/vmalloc.h>
#include <linux/highmem.h>
#include <asm/virt.h>
#include <linux/interrupt.h>
#include <crypto/sha2.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/capability.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/iosys-map.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/firmware.h>
#include <linux/fcntl.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/interconnect.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/cpumask.h>
#include <linux/reset.h>
#include <linux/rwsem.h>
#include <linux/workqueue.h>
#if IS_ENABLED(CONFIG_QCOM_UBWC_CONFIG)
#include <linux/soc/qcom/ubwc.h>
#endif
#include <linux/soc/qcom/mdt_loader.h>
#include <media/v4l2-mem2mem.h>
#include <dt-bindings/power/qcom,rpmhpd.h>

_Static_assert(SC_FRAME_FLAG_DATACORRUPT == HFI_BUFFERFLAG_DATACORRUPT, "legacy corrupt flag");

#define FW_NAME "qcom/sc8180x/venus.mbn"
MODULE_FIRMWARE(FW_NAME);
#define SC_UC_BYTES SZ_16M
#define SC_RING_BYTES SZ_64K
#define SC_SFR_OFFSET 0x31000
#define SC_VPX_PROPERTY_OBSERVE_MS 50
#define SC_CLOCK_READBACK_TOLERANCE_HZ 1000UL
static bool sc_decode_timing;
module_param(sc_decode_timing, bool, 0444);
MODULE_PARM_DESC(sc_decode_timing, "Log per-session asynchronous decode timing");
static bool sc_cached_output2;
module_param(sc_cached_output2, bool, 0444);
MODULE_PARM_DESC(sc_cached_output2, "Try cacheable firmware OUTPUT2 for UHD VP9 NV12");
static bool sc_test_import_output2;
module_param(sc_test_import_output2, bool, 0444);
MODULE_PARM_DESC(sc_test_import_output2, "Allow a privileged VP9 NV12 OUTPUT2 import test");
static bool sc_test_export_output2;
module_param(sc_test_export_output2, bool, 0444);
MODULE_PARM_DESC(sc_test_export_output2, "Allow clients to export kernel-owned VP9 OUTPUT2 slots");

static bool sc_test_output2_backpressure;
module_param(sc_test_output2_backpressure, bool, 0444);
MODULE_PARM_DESC(sc_test_output2_backpressure,
		 "Reserve one free firmware output slot for the VP9 export test");

static unsigned int sc_test_perf_profile;
module_param(sc_test_perf_profile, uint, 0444);
MODULE_PARM_DESC(sc_test_perf_profile,
		 "Isolated Book S perf test: 0=stock, 1=338 MHz/SVS, 2=600 MB/s video-mem, 3=444 MHz/NOM, 4=533 MHz/TURBO");

static bool sc_dynamic_freq = true;
module_param(sc_dynamic_freq, bool, 0644);
MODULE_PARM_DESC(sc_dynamic_freq,
		 "Scale VPU clock and MMCX corner per decode session (0=pin perf profile)");

static unsigned int sc_enc_work_mode = 2;
module_param(sc_enc_work_mode, uint, 0644);
MODULE_PARM_DESC(sc_enc_work_mode,
		 "Encoder HFI work mode: 1=STAGE_1 (single-stage), 2=STAGE_2 (CVP+VCODEC0, default)");

struct sc_opp_level {
	unsigned long rate;
	u32 corner;
};

static const struct sc_opp_level sc_opp_levels[] = {
	{ 240000000UL, RPMH_REGULATOR_LEVEL_LOW_SVS },
	{ 338000000UL, RPMH_REGULATOR_LEVEL_SVS },
	{ 365000000UL, RPMH_REGULATOR_LEVEL_SVS_L1 },
	{ 444000000UL, RPMH_REGULATOR_LEVEL_NOM },
	{ 533000000UL, RPMH_REGULATOR_LEVEL_TURBO },
};

/* Sample at session open so the two bandwidth settings can be compared
 * on the same boot without changing a live decoder session. */
bool iris_sc_cpu_output2_supported(void)
{
	return sc_test_export_output2 && sc_test_output2_backpressure;
}

static bool sc_uhd_overlap = true;
module_param(sc_uhd_overlap, bool, 0644);
MODULE_PARM_DESC(sc_uhd_overlap, "Overlap a queued 4K VP9 CAPTURE copy with the next input");

static bool sc_uhd_vp9_bw;
module_param(sc_uhd_vp9_bw, bool, 0644);
MODULE_PARM_DESC(sc_uhd_vp9_bw, "Request 600 MB/s video-mem for 4K VP9 Profile 0 at the 533 MHz OPP");

static unsigned int sc_uhd_bw_kbps;
module_param(sc_uhd_bw_kbps, uint, 0644);
MODULE_PARM_DESC(sc_uhd_bw_kbps, "Optional video-mem avg/peak kB/s vote for UHD sessions at 533 MHz (0=default)");

static bool sc_parallel_dma_sync = true;
module_param(sc_parallel_dma_sync, bool, 0644);
MODULE_PARM_DESC(sc_parallel_dma_sync, "Parallelize large OUTPUT2 scatterlist DMA cache maintenance");

static bool sc_test_ubwc_probe;
module_param(sc_test_ubwc_probe, bool, 0644);
MODULE_PARM_DESC(sc_test_ubwc_probe, "Experimental: export OUTPUT (port 2 NV12_UBWC) dmabufs for GPU verification");

static unsigned int sc_ubwc_hbb;
module_param(sc_ubwc_hbb, uint, 0644);
MODULE_PARM_DESC(sc_ubwc_hbb, "Optional HFI_PROPERTY_SYS_UBWC_CONFIG highest_bank_bit (13..19, 0=default)");

static unsigned int sc_ubwc_channels;
module_param(sc_ubwc_channels, uint, 0644);
MODULE_PARM_DESC(sc_ubwc_channels, "Optional HFI_PROPERTY_SYS_UBWC_CONFIG max_channels (4 or 8, 0=default)");

static unsigned int sc_ubwc_mal;
module_param(sc_ubwc_mal, uint, 0644);
MODULE_PARM_DESC(sc_ubwc_mal, "Optional HFI_PROPERTY_SYS_UBWC_CONFIG mal_length (32 or 64, 0=default)");

static bool sc_ubwc_single_stream = true;
module_param(sc_ubwc_single_stream, bool, 0644);
MODULE_PARM_DESC(sc_ubwc_single_stream, "Allow single-stream NV12_UBWC output (no OUTPUT2) for 8-bit decode");

bool iris_sc_ubwc_output_supported(void)
{
	return sc_test_export_output2 && sc_test_output2_backpressure &&
	       READ_ONCE(sc_ubwc_single_stream);
}

struct sc_timing_bucket {
	u64 ns;
	u64 max_ns;
	u32 count;
};

struct sc_decode_times {
	u32 paired, started_before_ebd;
	struct sc_timing_bucket first_input;
	struct sc_timing_bucket input;
	struct sc_timing_bucket copy;
	struct sc_timing_bucket recycle;
	struct sc_timing_bucket sync_cpu;
	struct sc_timing_bucket sync_dev;
};

static void sc_timing_add(struct sc_timing_bucket *bucket, u64 start)
{
	u64 elapsed = ktime_get_ns() - start;

	bucket->ns += elapsed;
	bucket->max_ns = max(bucket->max_ns, elapsed);
	bucket->count++;
}

static const char *const pd_names[] = {"mmcx", "venus", "vcodec0", "cvp"};

struct sc_domain_watch {
	struct notifier_block nb;
	struct sc8180x_boot *boot;
	unsigned int index;
};

struct sc_pool_buffer {
	void *cpu;
	dma_addr_t iova;
	u32 size;
	struct sg_table *sgt;
	struct dma_buf *import;
	struct dma_buf *output2_export;
	struct dma_buf_attachment *attachment;
	struct iosys_map map;
	/* Nonzero from the verified FBD through the consumer's return. */
	u64 lease_stamp;
	u32 lease_token;
	bool leased_to_user;
	bool fw_readonly;
	bool user_returned;
};

#define SC_MAX_SESSIONS 16u
#define SC_TOTAL_IOVA_BUDGET (2400ULL * 1024ULL * 1024ULL)

enum sc_drc_phase {
	SC_DRC_NONE = 0,
	SC_DRC_DRAIN_OLD,
	SC_DRC_WAIT_CAPTURE,
};

struct sc_enc_state;

struct sc8180x_session {
	struct sc8180x_boot *boot;
	struct iris_inst *inst;
	u32 sid;
	bool is_encoder;
	u32 enc_fps;
	struct sc_enc_state *enc;
	bool failed;
	bool fault_counted;
	int result;
	struct mutex lock;
	spinlock_t pipe_lock;
	struct completion cmd_done;
	u32 cmd_expected;
	u32 cmd_reply_type;
	u32 cmd_reply_id;
	u32 cmd_reply_error;
	struct sc_decode_format format;
	bool single_stream_ubwc;
	bool drc_pending;
	bool drc_wait_capture;
	enum sc_drc_phase drc_phase;
	u32 drc_type;
	struct sc_decode_format drc_new_format;
	u32 req_output;
	u32 req_output2;
	u32 req_persist;
	u32 req_scratch;
	u32 req_scratch1;
	u32 req_min_output, req_min_output2;
	u32 req_internal[5];
	u64 iova_bytes;
	struct sc_pipe pipe;
	struct sc_decode_times times;
	u32 pipe_input_token, output_generation_highwater;
	u32 imported_frames, handed_off, handed_back, output2_peak_pending;
	u32 last_config_property, last_config_port;
	bool dma_owned, dma_release_ready;
	void *frame_input, *frame_visible;
	dma_addr_t frame_input_iova;
	struct {
		void *cpu;
		dma_addr_t iova;
		u32 size;
		u32 type;
	} internal[5];
	struct {
		void *cpu;
		dma_addr_t iova;
		u32 size;
		u32 type;
	} output[2];
	struct sc_pool_buffer pool[2 * SC_POOL_MAX];
	u32 pool_count[2], pool_seen[2], pool_user_mask;
	u32 pool_output_tag[SC_POOL_MAX];
	bool frame_armed, frame_input_seen, frame_sequence_seen, frame_output_seen;
	bool frame_continued, frame_ack_seen;
	struct completion frame_sequence_done, frame_input_done, frame_output_done;
	u32 frame_coded_bytes, frame_session_inputs, frame_inputs, frame_completed;
	u32 frame_picture, frame_output_slot;
	bool eos_armed, eos_ebd_seen, eos_fbd_seen;
	u32 eos_output_slot;
	struct completion eos_input_done, eos_output_done;
	u32 eos_requests, eos_completed;
};

struct sc8180x_boot {
 struct sc_rx_audit rx_reject;
 bool rx_reject_valid;
 u32 last_config_property, last_config_port;
 u32 rejected_config_property, rejected_config_port;
 struct sc_pipe pipe;
 spinlock_t pipe_lock;
 u32 pipe_input_token, output_generation_highwater;
 struct sc_decode_format format;
 struct sc_decode_times times; /* session_lock */
 u32 imported_frames, handed_off, handed_back, output2_peak_pending;
 struct platform_inst_caps next_caps;
	struct iris_core core;
	struct iris_platform_data pdata;
	struct clk *clk[8];
	struct reset_control *reset[2];
	struct icc_path *icc[2];
	struct device *sec_np_dev;
	struct iommu_domain *sec_np_domain;
	bool sec_np_tried;
	struct device *fw_dev;
	struct iommu_domain *fw_domain;
	bool fw_mapped;
	bool uhd_bw_active;
	u32 cur_bw_avg, cur_bw_peak;
	unsigned long max_rate, cur_rate;
	u32 max_corner, cur_corner;
	u32 opp_valid_mask;
	u32 dvfs_transitions;
	struct device *pd[ARRAY_SIZE(pd_names)];
	struct sc_domain_watch domain_watch[ARRAY_SIZE(pd_names)];
	bool domain_guard_active;
	unsigned long domain_off_blocked;
	atomic_t state;
	int result;
	u32 ctrl_status;
	u32 packets;
	u32 decode_codecs;
	u32 encode_codecs;
	bool pinned;
	bool irq_mode;
	bool irq_quiet;
	int irq;
	atomic_t irq_enabled;
	struct completion irq_done;
	int irq_error;
	u64 irq_count, irq_replies, irq_spurious, irq_deferred;
	struct sc_irq_progress irq_progress;
	u32 irq_status, irq_mask, irq_clear, irq_after;
	u32 prearm_status, prearm_clear;
	u32 irq_expected_mask, irq_mask_before;
	bool irq_unmasked;
	bool session_mode;
	struct iris_inst *sessions[2];
	struct iris_inst *active_session;
	spinlock_t sessions_lock;
	struct sc8180x_session *active_sessions[SC_MAX_SESSIONS];
	u32 active_session_count;
	u32 session_errors;
	u32 drc_events;
	u64 total_iova_bytes;
	struct completion session_done;
	u32 session_expected, session_opens, session_ends, session_rounds;
	u32 session_reply_type, session_reply_id, session_reply_error;
	struct mutex session_lock;
	struct rw_semaphore output2_sync_rwsem;
	bool v4l2_mode, session_failed, single_stream_ubwc, ubwc_config_sent;
	u32 ubwc_cfg_channels, ubwc_cfg_mal, ubwc_cfg_hbb;
	int session_result;
	u32 session_owner_id;
	u32 session_detaches;
	u32 session_configs;
	u32 session_queries;
	u32 req_output;
	u32 req_output2;
	u32 req_persist;
	u32 req_scratch;
	u32 req_scratch1;
	u32 session_internals;
	u32 session_loads;
	u32 session_releases;
	u32 session_starts;
	u32 session_stops;
	u32 session_outputs;
	u32 session_fills;
	u32 session_fill_dones;
	u32 req_min_output, req_min_output2;
	u32 pool_count[2], pool_seen[2], pool_user_mask, pool_submitted, pool_verified, pool_cycles;
	u32 pool_output_tag[SC_POOL_MAX], pool_requeues, pool_reused_frames;
	u32 frame_output_slot;
	bool dma_owned, dma_release_ready;
	void *frame_input, *frame_visible;
	dma_addr_t frame_input_iova;
	bool frame_armed, frame_input_seen, frame_sequence_seen, frame_output_seen;
	bool frame_continued, frame_ack_seen;
	struct completion frame_sequence_done, frame_input_done, frame_output_done;
	u32 frame_preloads, frame_inputs, frame_ebds, frame_sequences;
	u32 frame_ebd_bytes, frame_session_inputs, frame_coded_bytes;
	u32 frame_picture, frame_idr_outputs, frame_p_outputs;
	u32 frame_completed;
	bool eos_armed, eos_ebd_seen, eos_fbd_seen;
	u32 eos_output_slot;
	u32 frame_corruptions, frame_corrupt_flags;
	struct completion eos_input_done, eos_output_done;
	u32 eos_requests, eos_ebds, eos_fbds, eos_completed;
	bool host_drain_pending;
	u32 host_drain_input, host_drains, host_resumes;
	u32 frame_continues, frame_acks, frame_outputs, frame_verified;
	int frame_result;
	u8 frame_digest[SHA256_DIGEST_SIZE];
	u32 bridge_jobs, bridge_copied, bridge_completed, bridge_errors;
	u8 bridge_input_digest[SHA256_DIGEST_SIZE];
	bool capture_fbd;
	struct mutex fbd_lock;
	u32 fbd_count;
	bool fbd_overflow;
	struct {
		u32 owner, bytes, words;
		u32 iovas[2], sizes[2], packet[32];
	} fbd[4];
	u32 session_events;
	u32 session_event_id;
	u32 session_event_data1;
	u32 session_event_data2;
	u32 session_event_ext;
	struct {
		void *cpu;
		dma_addr_t iova;
		u32 size;
		u32 type;
	} internal[5];
	struct {
		void *cpu;
		dma_addr_t iova;
		u32 size;
		u32 type;
	} output[2];
	struct sc_pool_buffer pool[2 * SC_POOL_MAX];
};
static int sc_async_message(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *p);
static int sc_async_requeue_hidden(struct sc8180x_boot *b, struct sc8180x_session *s, u32 slot);
static int sc_enc_rx_bufreq(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply);
static int sc_enc_rx_ebd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply);
static int sc_enc_rx_fbd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply);
static void sc_enc_free_dma(struct sc8180x_boot *b, struct sc8180x_session *s);
static int sc_enc_session_close_locked(struct sc8180x_boot *b, struct sc8180x_session *s,
				       struct iris_inst *inst);

static struct sc8180x_session *sc_lookup_session(struct sc8180x_boot *b, u32 sid)
{
	unsigned long flags;
	unsigned int i;
	struct sc8180x_session *found = NULL;

	if (!sid)
		return NULL;
	spin_lock_irqsave(&b->sessions_lock, flags);
	for (i = 0; i < SC_MAX_SESSIONS; i++) {
		if (b->active_sessions[i] && b->active_sessions[i]->sid == sid) {
			found = b->active_sessions[i];
			break;
		}
	}
	spin_unlock_irqrestore(&b->sessions_lock, flags);
	return found;
}

static void sc_capture_session_reject(struct sc8180x_boot *b, struct sc8180x_session *s,
				      const u32 *reply, int ret)
{
	if (!ret)
		return;
	if (sc_rx_audit_capture(&b->rx_reject, reply, IFACEQ_CORE_PKT_SIZE, ret,
				s ? s->sid : READ_ONCE(b->session_owner_id),
				s ? READ_ONCE(s->pipe_input_token) : READ_ONCE(b->pipe_input_token),
				s ? READ_ONCE(s->frame_coded_bytes) : READ_ONCE(b->frame_coded_bytes),
				s ? lower_32_bits(s->frame_input_iova) : lower_32_bits(b->frame_input_iova),
				s ? s->format.codec : b->format.codec)) {
		b->rejected_config_property = s ? READ_ONCE(s->last_config_property) : READ_ONCE(b->last_config_property);
		b->rejected_config_port = s ? READ_ONCE(s->last_config_port) : READ_ONCE(b->last_config_port);
		smp_store_release(&b->rx_reject_valid, true);
		dev_err(b->core.dev,
			"SC8180X RX reject ret=%d bytes=%u captured=%u sid=%u codec=%#x expected_tag=%u expected_len=%u expected_addr=%#x last_config_property=%#x last_config_port=%u raw_le=%*phN\n",
			ret, b->rx_reject.bytes, b->rx_reject.copied_bytes, b->rx_reject.session_id,
			b->rx_reject.codec, b->rx_reject.expected_token, b->rx_reject.expected_input_bytes,
			b->rx_reject.expected_input_address, b->rejected_config_property, b->rejected_config_port,
			min_t(unsigned int, b->rx_reject.copied_bytes, 64),
			b->rx_reject.words);
	} else {
		dev_err_ratelimited(b->core.dev,
			"SC8180X session reject ret=%d sid=%u type=%#x bytes=%u raw_le=%*phN\n",
			ret, s ? s->sid : 0, reply[1], reply[0],
			min_t(unsigned int, reply[0], 32), reply);
	}
}

static void sc_session_fault(struct sc8180x_boot *b, struct sc8180x_session *s, int err)
{
	unsigned long flags;

	if (!s || err >= 0)
		return;
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (!s->pipe.error)
		s->pipe.error = err;
	if (!s->result)
		s->result = err;
	if (!s->fault_counted) {
		s->fault_counted = true;
		WRITE_ONCE(b->session_errors, b->session_errors + 1);
	}
	WRITE_ONCE(s->failed, true);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	complete(&s->cmd_done);
	complete(&s->frame_sequence_done);
	complete(&s->frame_input_done);
	complete(&s->frame_output_done);
	complete(&s->eos_input_done);
	complete(&s->eos_output_done);
	if (s->inst) {
		if (s->is_encoder)
			iris_sc_enc_wake(s->inst);
		else
			iris_sc_async_wake(s->inst);
	}
}

static void sc_no_recovery(struct work_struct *work)
{
	struct iris_core *core = container_of(work, struct iris_core, sys_error_handler.work);
	dev_err(core->dev,
		"SC8180X firmware error retained; no automatic power cycle, reboot required\n");
}
struct sc8180x_boot *iris_sc_boot_alloc(struct device *dev)
{
	struct sc8180x_boot *b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return NULL;
	spin_lock_init(&b->pipe_lock);
	spin_lock_init(&b->sessions_lock);
	b->core.dev = dev;
	b->pdata = sm8150_data;
 sc_format_init(&b->format,1280,720,SC_NEXT_H264);
 b->next_caps=*b->pdata.inst_caps;
 b->next_caps.min_frame_width=96;b->next_caps.min_frame_height=96;
 b->next_caps.max_frame_width=SC_NEXT_MAX_WIDTH;
 b->next_caps.max_frame_height=SC_NEXT_MAX_HEIGHT;
 b->pdata.inst_caps=&b->next_caps;
	b->pdata.num_vpp_pipe = 1;
	b->pdata.core_arch = 0;
	b->core.iris_platform_data = &b->pdata;
	mutex_init(&b->core.lock);
	mutex_init(&b->session_lock);
	init_rwsem(&b->output2_sync_rwsem);
	mutex_init(&b->fbd_lock);
	init_completion(&b->core.core_init_done);
	init_completion(&b->irq_done);
	init_completion(&b->session_done);
	init_completion(&b->frame_sequence_done);
	init_completion(&b->frame_input_done);
	init_completion(&b->frame_output_done);
	init_completion(&b->eos_input_done);
	init_completion(&b->eos_output_done);
	atomic_set(&b->irq_enabled, 0);
	INIT_LIST_HEAD(&b->core.instances);
	INIT_DELAYED_WORK(&b->core.sys_error_handler, sc_no_recovery);
	b->core.state = IRIS_CORE_DEINIT;
	b->pdata.init_hfi_command_ops(&b->core);
	b->pdata.init_hfi_response_ops(&b->core);
	atomic_set(&b->state, 0);
	return b;
}
void iris_sc_boot_clock(struct sc8180x_boot *b, unsigned int i, struct clk *clk)
{
	b->clk[i] = clk;
}
void iris_sc_boot_reset(struct sc8180x_boot *b, unsigned int i, struct reset_control *rst)
{
	b->reset[i] = rst;
}
void iris_sc_boot_icc(struct sc8180x_boot *b, unsigned int i, struct icc_path *path)
{
	b->icc[i] = path;
}
bool iris_sc_boot_attempted(struct sc8180x_boot *b) { return atomic_read(&b->state) != 0; }
struct iris_core *iris_sc_boot_core(struct sc8180x_boot *b) { return &b->core; }
bool iris_sc_boot_ready(struct iris_core *core)
{
	struct sc8180x_boot *b = container_of(core, struct sc8180x_boot, core);
	return atomic_read_acquire(&b->state) == 2 && !b->result &&
	       !READ_ONCE(b->session_failed) &&
	       !READ_ONCE(b->irq_error) && core->state == IRIS_CORE_INIT &&
	       completion_done(&core->core_init_done);
}

bool iris_sc_boot_suspend_idle(struct sc8180x_boot *b)
{
	struct iris_core *core = &b->core;
	const struct iris_hfi_queue_header *cmd = core->command_queue.qhdr;
	const struct iris_hfi_queue_header *msg = core->message_queue.qhdr;
	bool idle = false;

	/* Userspace is frozen. Decline if a kernel worker still owns either lock. */
	if (!mutex_trylock(&core->lock))
		return false;
	if (mutex_trylock(&b->session_lock)) {
		idle = iris_sc_boot_ready(core) && list_empty(&core->instances) &&
		       !b->active_session_count && !b->active_session &&
		       !b->total_iova_bytes && !b->dma_owned &&
		       !READ_ONCE(b->session_expected) &&
		       atomic_read(&b->irq_enabled) && cmd && msg &&
		       READ_ONCE(cmd->read_idx) == READ_ONCE(cmd->write_idx) &&
		       READ_ONCE(msg->read_idx) == READ_ONCE(msg->write_idx);
		mutex_unlock(&b->session_lock);
	}
	mutex_unlock(&core->lock);
	return idle;
}

static int sc_domain_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct sc_domain_watch *watch = container_of(nb, struct sc_domain_watch, nb);
	struct sc8180x_boot *b = watch->boot;

	if (event != GENPD_NOTIFY_PRE_OFF || !READ_ONCE(b->domain_guard_active))
		return NOTIFY_DONE;

	set_bit(watch->index, &b->domain_off_blocked);
	return notifier_from_errno(-EBUSY);
}

int iris_sc_boot_keep_domains(struct sc8180x_boot *b)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(b->pd); i++) {
		if (!dev_pm_genpd_is_on(b->pd[i]))
			return -EIO;
	}

	for (i = 0; i < ARRAY_SIZE(b->pd); i++) {
		struct sc_domain_watch *watch = &b->domain_watch[i];

		watch->nb.notifier_call = sc_domain_notify;
		watch->boot = b;
		watch->index = i;
		ret = dev_pm_genpd_add_notifier(b->pd[i], &watch->nb);
		if (ret)
			goto unwind;
	}

	WRITE_ONCE(b->domain_guard_active, true);
	return 0;

unwind:
	while (i)
		dev_pm_genpd_remove_notifier(b->pd[--i]);
	return ret;
}

void iris_sc_boot_release_domains(struct sc8180x_boot *b)
{
	unsigned long on = 0;
	unsigned int i;

	WRITE_ONCE(b->domain_guard_active, false);
	for (i = 0; i < ARRAY_SIZE(b->pd); i++) {
		dev_pm_genpd_remove_notifier(b->pd[i]);
		if (dev_pm_genpd_is_on(b->pd[i]))
			on |= BIT(i);
	}
	dev_info(b->core.dev, "SC8180X s2idle domains: blocked=%#lx on=%#lx\n",
		 b->domain_off_blocked, on);
}

ssize_t iris_sc_boot_status(struct sc8180x_boot *b, char *buf)
{
	int state = atomic_read_acquire(&b->state);
	if (!state)
		return sysfs_emit(buf, "armed\n");
	if (state == 1)
		return sysfs_emit(buf, "in progress\n");
	return sysfs_emit(
	    buf,
	    "completed ret=%d ctrl=%#x sys_init_done=%u decode_codecs=%#x encode_codecs=%#x packets=%u cmd=%u/%u msg_read=%u "
	    "msg_write=%u irq_mode=%u irq=%d irq_count=%llu irq_replies=%llu irq_spurious=%llu "
	    "irq_deferred=%llu irq_no_progress=%u irq_no_progress_limit=%u irq_error=%d irq_status=%#x irq_mask=%#x irq_clear=%#x irq_after=%#x "
	    "prearm_status=%#x prearm_clear=%#x irq_quiet=%u irq_mask_before=%#x "
	    "irq_unmasked=%u session_mode=%u session_opens=%u session_ends=%u session_rounds=%u "
	    "session_reply_type=%#x session_reply_id=%#x session_reply_error=%#x "
	    "host_opens=%u host_closes=%u v4l2_sessions=%u session_failed=%u "
	    "session_result=%d session_owner=%u session_detaches=%u session_configs=%u "
	    "session_queries=%u req_output=%u req_output2=%u req_persist=%u req_scratch=%u "
	    "req_scratch1=%u session_internals=%u session_loads=%u session_releases=%u session_starts=%u session_stops=%u session_outputs=%u session_fills=%u session_fill_dones=%u session_events=%u session_event_id=%#x session_event_data1=%#x session_event_data2=%#x session_event_ext=%#x "
	    "req_min_output=%u req_min_output2=%u pool_submitted=%u pool_verified=%u pool_cycles=%u "
	    "pool_seen0=%#x pool_seen1=%#x dma_owned=%u pool_requeues=%u pool_reused_frames=%u "
	    "source_events=%u staged_frames=%u staged_deliveries=%u host_drains=%u host_resumes=%u firmware_eos_disabled=%u eos_iris1=%u eos_alloc_zero=%u frame_corruptions=%u frame_corrupt_flags=%#x decoder_restarts=%u resume_refills=%u held_sources=%u start_noops=%u long_stream=%u frame_limit=%u cmd_wraps=%u msg_wraps=%u async_stops=%u async_pending=%u async_rejected=%u async_completed=%u fixture_verification=%u frame_completed=%u eos_requests=%u eos_ebds=%u eos_fbds=%u eos_completed=%u frame_picture=%u frame_idr_outputs=%u frame_p_outputs=%u frame_coded_bytes=%u frame_preloads=%u frame_inputs=%u frame_ebds=%u frame_sequences=%u frame_continues=%u "
	    "frame_acks=%u frame_outputs=%u frame_verified=%u frame_ebd_bytes=%u frame_session_inputs=%u frame_result=%d frame_sha256=%*phN bridge_jobs=%u bridge_copied=%u bridge_completed=%u bridge_errors=%u bridge_input_sha256=%*phN core_hz=%lu mmcx=%u dvfs_transitions=%u active_sessions=%u session_errors=%u drc_events=%u; resources held until reboot\n",
	    b->result, b->ctrl_status, completion_done(&b->core.core_init_done), b->decode_codecs, b->encode_codecs, b->packets,
	    b->core.command_queue.qhdr ? READ_ONCE(b->core.command_queue.qhdr->read_idx) : 0,
	    b->core.command_queue.qhdr ? READ_ONCE(b->core.command_queue.qhdr->write_idx) : 0,
	    b->core.message_queue.qhdr ? READ_ONCE(b->core.message_queue.qhdr->read_idx) : 0,
	    b->core.message_queue.qhdr ? READ_ONCE(b->core.message_queue.qhdr->write_idx) : 0,
	    b->irq_mode, b->irq, READ_ONCE(b->irq_count), READ_ONCE(b->irq_replies),
	    READ_ONCE(b->irq_spurious), READ_ONCE(b->irq_deferred),
	    READ_ONCE(b->irq_progress.empty), SC_IRQ_NO_PROGRESS_LIMIT,
	    READ_ONCE(b->irq_error), READ_ONCE(b->irq_status),
	    READ_ONCE(b->irq_mask), READ_ONCE(b->irq_clear), READ_ONCE(b->irq_after),
	    b->prearm_status, b->prearm_clear, b->irq_quiet, b->irq_mask_before, b->irq_unmasked,
	    b->session_mode, READ_ONCE(b->session_opens), READ_ONCE(b->session_ends), b->session_rounds,
	    READ_ONCE(b->session_reply_type), READ_ONCE(b->session_reply_id),
	    READ_ONCE(b->session_reply_error), READ_ONCE(b->core.sc_host_opens),
	    READ_ONCE(b->core.sc_host_closes), b->v4l2_mode, READ_ONCE(b->session_failed),
	    READ_ONCE(b->session_result), READ_ONCE(b->session_owner_id), READ_ONCE(b->session_detaches),
	    READ_ONCE(b->session_configs), READ_ONCE(b->session_queries),
	    READ_ONCE(b->req_output), READ_ONCE(b->req_output2),
	    READ_ONCE(b->req_persist), READ_ONCE(b->req_scratch),
	    READ_ONCE(b->req_scratch1), READ_ONCE(b->session_internals),
	    READ_ONCE(b->session_loads), READ_ONCE(b->session_releases),
	    READ_ONCE(b->session_starts), READ_ONCE(b->session_stops),
	    READ_ONCE(b->session_outputs), READ_ONCE(b->session_fills),
	    READ_ONCE(b->session_fill_dones), READ_ONCE(b->session_events),
	    READ_ONCE(b->session_event_id), READ_ONCE(b->session_event_data1),
	    READ_ONCE(b->session_event_data2), READ_ONCE(b->session_event_ext),
	    READ_ONCE(b->req_min_output), READ_ONCE(b->req_min_output2), READ_ONCE(b->pool_submitted),
	    READ_ONCE(b->pool_verified), READ_ONCE(b->pool_cycles), READ_ONCE(b->pool_seen[0]),
	    READ_ONCE(b->pool_seen[1]), READ_ONCE(b->dma_owned),
	    READ_ONCE(b->pool_requeues), READ_ONCE(b->pool_reused_frames),
	    READ_ONCE(b->core.sc_source_events), READ_ONCE(b->core.sc_staged_frames), READ_ONCE(b->core.sc_staged_deliveries), READ_ONCE(b->host_drains), READ_ONCE(b->host_resumes), b->core.sc8180x_host_drain, b->core.sc8180x_iris1_eos, b->core.sc8180x_zero_alloc_eos, READ_ONCE(b->frame_corruptions), READ_ONCE(b->frame_corrupt_flags), READ_ONCE(b->core.sc_decoder_restarts), READ_ONCE(b->core.sc_resume_refills), READ_ONCE(b->core.sc_held_sources), READ_ONCE(b->core.sc_start_noops),
	    b->core.sc8180x_long_stream, SC_STREAM_LIMIT(&b->core), READ_ONCE(b->core.sc_cmd_wraps), READ_ONCE(b->core.sc_msg_wraps),
	    READ_ONCE(b->core.sc_async_stops), READ_ONCE(b->core.sc_async_pending), READ_ONCE(b->core.sc_async_rejected), READ_ONCE(b->core.sc_async_completed),
	    !b->core.sc8180x_stream_test, READ_ONCE(b->frame_completed),
	    READ_ONCE(b->eos_requests), READ_ONCE(b->eos_ebds), READ_ONCE(b->eos_fbds), READ_ONCE(b->eos_completed),
	    READ_ONCE(b->frame_picture), READ_ONCE(b->frame_idr_outputs), READ_ONCE(b->frame_p_outputs),
	    READ_ONCE(b->frame_coded_bytes),
	    READ_ONCE(b->frame_preloads), READ_ONCE(b->frame_inputs), READ_ONCE(b->frame_ebds),
	    READ_ONCE(b->frame_sequences), READ_ONCE(b->frame_continues), READ_ONCE(b->frame_acks),
	    READ_ONCE(b->frame_outputs), READ_ONCE(b->frame_verified), READ_ONCE(b->frame_ebd_bytes), READ_ONCE(b->frame_session_inputs), READ_ONCE(b->frame_result),
	    SHA256_DIGEST_SIZE, b->frame_digest, READ_ONCE(b->bridge_jobs), READ_ONCE(b->bridge_copied),
	    READ_ONCE(b->bridge_completed), READ_ONCE(b->bridge_errors), SHA256_DIGEST_SIZE, b->bridge_input_digest,
	    READ_ONCE(b->cur_rate), READ_ONCE(b->cur_corner), READ_ONCE(b->dvfs_transitions),
	    READ_ONCE(b->active_session_count), READ_ONCE(b->session_errors),
	    READ_ONCE(b->drc_events));
}

/* Cached diagnostics only: no MMIO, firmware commands or implicit bootstrap. */
ssize_t iris_sc_format_status(struct sc8180x_boot *b, char *buf)
{
	if (b->core.sc8180x_reorder) {
		unsigned long flags, sflags;
		u64 submitted = 0, acked = 0, received = 0, delivered = 0;
		u32 active = 0, eos = 0, last_token = 0, generation = READ_ONCE(b->output_generation_highwater);
		unsigned int i;

		spin_lock_irqsave(&b->sessions_lock, flags);
		for (i = 0; i < SC_MAX_SESSIONS; i++) {
			struct sc8180x_session *s = b->active_sessions[i];

			if (!s)
				continue;
			spin_lock_irqsave(&s->pipe_lock, sflags);
			submitted += s->pipe.submitted;
			acked += s->pipe.acked;
			received += s->pipe.received;
			delivered += s->pipe.delivered;
			active += s->pipe.active;
			eos += s->pipe.last;
			if (s->pipe.last_token > last_token)
				last_token = s->pipe.last_token;
			spin_unlock_irqrestore(&s->pipe_lock, sflags);
		}
		spin_unlock_irqrestore(&b->sessions_lock, flags);
		return sysfs_emit(buf,
			"experimental=1 reorder=1 submitted=%llu ebd=%llu fbd=%llu delivered=%llu outstanding=%u last=%u last_token=%u output_generation=%u hardware_validated=0\n",
			submitted, acked, received, delivered, active, eos, last_token, generation);
	}
	return sysfs_emit(buf,
		"experimental=1 codec=%#x width=%u height=%u stride=%u scanlines=%u uv_lines=%u capture_bytes=%u visible_bytes=%u input_bytes=%u output_req=%u output2_req=%u persist_req=%u scratch_req=%u scratch1_req=%u output_count=%u output2_count=%u persist0_req=%u scratch2_req=%u hardware_validated=0\n",
		b->format.codec, b->format.width, b->format.height, b->format.stride,
		b->format.scanlines, b->format.uv_lines, b->format.capture_size,
		b->format.visible_size, SC_FRAME_INPUT_SIZE, b->req_output, b->req_output2,
		b->req_persist, b->req_scratch, b->req_scratch1, b->req_min_output,
		b->req_min_output2, b->core.sc_req_internal[0], b->core.sc_req_internal[4]);
}

static int sc_queues(struct sc8180x_boot *b)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_legacy_queue_table_header *table;
	struct iris_iface_q_info *info[] = {&c->command_queue, &c->message_queue, &c->debug_queue};
	struct iommu_domain *domain = iommu_get_domain_for_dev(c->dev);
	unsigned int i, page;
	int ret;
	if (!domain)
		return -ENODEV;
	ret = dma_set_mask_and_coherent(c->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	c->response_packet = devm_kzalloc(c->dev, IFACEQ_CORE_PKT_SIZE, GFP_KERNEL);
	if (!c->response_packet)
		return -ENOMEM;
	c->iface_q_table_vaddr =
	    dma_alloc_coherent(c->dev, SC_UC_BYTES, &c->iface_q_table_daddr, GFP_KERNEL);
	if (!c->iface_q_table_vaddr)
		return -ENOMEM;
	/* Resources are retained after this explicit one-shot begins, including on failure. */
	if (c->iface_q_table_daddr != 0xdf000000)
		return -ERANGE;
	for (page = 0; page < SC_UC_BYTES; page += PAGE_SIZE)
		if (!iommu_iova_to_phys(domain, c->iface_q_table_daddr + page))
			return -EFAULT;
	memset(c->iface_q_table_vaddr, 0, SC_UC_BYTES);
	BUILD_BUG_ON(sizeof(*table) != 192);
	table = c->iface_q_table_vaddr;
	table->size = sizeof(*table);
	table->qhdr0_offset = 24;
	table->qhdr_size = 56;
	table->num_q = table->num_active_q = 3;
	for (i = 0; i < 3; i++) {
		struct iris_hfi_queue_header *q = &table->q_hdr[i];
		info[i]->qhdr = q;
		info[i]->capacity = SC_RING_BYTES;
		info[i]->kernel_vaddr = c->iface_q_table_vaddr + SZ_4K + i * SC_RING_BYTES;
		info[i]->device_addr = c->iface_q_table_daddr + SZ_4K + i * SC_RING_BYTES;
		q->status = 1;
		q->start_addr = info[i]->device_addr;
		q->queue_type = i;
		q->header_type = IFACEQ_DFLT_QHDR;
		q->q_size = SC_RING_BYTES / sizeof(u32);
		q->rx_wm = q->tx_wm = 1;
		q->rx_req = i == IFACEQ_DBGQ_ID ? 0 : 1;
	}
	c->sfr_vaddr = c->iface_q_table_vaddr + SC_SFR_OFFSET;
	c->sfr_daddr = c->iface_q_table_daddr + SC_SFR_OFFSET;
	*(u32 *)c->sfr_vaddr = SFR_SIZE;
	dma_wmb();
	dev_info(
	    c->dev,
	    "SC8180X HFI queues prepared IOVA=%pad bytes=%#x rings=3x64KiB; all pages mapped\n",
	    &c->iface_q_table_daddr, SC_UC_BYTES);
	return 0;
}
static void sc_write(struct iris_core *c, u32 offset, u32 value)
{
	dev_info(c->dev, "SC8180X write +%#x=%#x BEGIN\n", offset, value);
	writel(value, c->reg_base + offset);
	mb();
	dev_info(c->dev, "SC8180X write +%#x RETURNED\n", offset);
}
/* Verify the live DT's clock/corner pair before lifting either vote. */
static int sc_verify_clock_opp(struct device *dev, u64 rate, u32 expected_level)
{
	struct device_node *table, *opp, *required;
	u64 hz;
	u32 level;
	int ret = -ENODEV;

	table = of_parse_phandle(dev->of_node, "operating-points-v2", 0);
	if (!table)
		return ret;
	for_each_available_child_of_node(table, opp) {
		if (of_property_read_u64(opp, "opp-hz", &hz) || rate != hz)
			continue;
		required = of_parse_phandle(opp, "required-opps", 0);
		if (required) {
			if (!of_property_read_u32(required, "opp-level", &level) &&
			    expected_level == level)
				ret = 0;
			of_node_put(required);
		}
		of_node_put(opp);
		break;
	}
	of_node_put(table);
	return ret;
}

static int sc_power(struct sc8180x_boot *b)
{
	struct device *dev = b->core.dev;
	unsigned long max_rate = 240000000, boot_rate, core_hz, codec_hz;
	u32 max_corner = RPMH_REGULATOR_LEVEL_LOW_SVS, boot_corner;
	u32 video_mem_avg = 200000;
	unsigned int i;
	int ret;

	switch (sc_test_perf_profile) {
	case 0:
		break;
	case 1:
		max_rate = 338000000;
		max_corner = RPMH_REGULATOR_LEVEL_SVS;
		break;
	case 2:
		video_mem_avg = 600000;
		break;
	case 3:
		max_rate = 444000000;
		max_corner = RPMH_REGULATOR_LEVEL_NOM;
		break;
	case 4:
		max_rate = 533000000;
		max_corner = RPMH_REGULATOR_LEVEL_TURBO;
		break;
	default:
		return -EINVAL;
	}
	if (max_rate != 240000000) {
		ret = sc_verify_clock_opp(dev, max_rate, max_corner);
		if (ret)
			return dev_err_probe(dev, ret, "SC8180X OPP %lu Hz at MMCX %u unavailable\n",
					     max_rate, max_corner);
	}
	b->opp_valid_mask = 0;
	for (i = 0; i < ARRAY_SIZE(sc_opp_levels); i++) {
		if (sc_opp_levels[i].rate > max_rate)
			continue;
		if (!sc_verify_clock_opp(dev, sc_opp_levels[i].rate, sc_opp_levels[i].corner))
			b->opp_valid_mask |= BIT(i);
	}
	b->max_rate = max_rate;
	b->max_corner = max_corner;
	if (READ_ONCE(sc_dynamic_freq) && max_rate > sc_opp_levels[0].rate &&
	    (b->opp_valid_mask & BIT(0))) {
		boot_rate = sc_opp_levels[0].rate;
		boot_corner = sc_opp_levels[0].corner;
	} else {
		boot_rate = max_rate;
		boot_corner = max_corner;
	}
	dev_info(dev, "SC8180X perf request profile=%u core_hz=%lu mmcx=%u max_hz=%lu dynamic=%u opp_mask=%#x video_mem_avg_kbps=%u\n",
		 sc_test_perf_profile, boot_rate, boot_corner, max_rate,
		 READ_ONCE(sc_dynamic_freq), b->opp_valid_mask, video_mem_avg);
	for (i = 0; i < ARRAY_SIZE(b->pd); i++) {
		b->pd[i] = dev_pm_domain_attach_by_name(dev, pd_names[i]);
		if (IS_ERR_OR_NULL(b->pd[i]))
			return b->pd[i] ? PTR_ERR(b->pd[i]) : -ENODEV;
	}
	ret = dev_pm_genpd_set_performance_state(b->pd[0], boot_corner);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(b->pd[0]);
	if (ret < 0)
		return ret;
	ret = clk_prepare_enable(b->clk[0]);
	if (ret)
		return ret;
	for (i = 1; i < ARRAY_SIZE(b->pd); i++) {
		ret = pm_runtime_resume_and_get(b->pd[i]);
		if (ret < 0)
			return ret;
	}
	for (i = 0; i < 2; i++) {
		ret = reset_control_assert(b->reset[i]);
		if (ret)
			return ret;
	}
	usleep_range(1000, 1500);
	for (i = 0; i < 2; i++) {
		ret = reset_control_deassert(b->reset[i]);
		if (ret)
			return ret;
	}
	usleep_range(1000, 1500);
	ret = clk_set_rate(b->clk[4], boot_rate);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		ret = icc_set_bw(b->icc[i], i ? video_mem_avg : 1000, 0);
		if (ret)
			return ret;
	}
	for (i = 1; i < 8; i++) {
		ret = clk_prepare_enable(b->clk[i]);
		if (ret)
			return ret;
	}
	core_hz = clk_get_rate(b->clk[4]);
	codec_hz = clk_get_rate(b->clk[5]);
	WRITE_ONCE(b->cur_rate, boot_rate);
	WRITE_ONCE(b->cur_corner, boot_corner);
	b->cur_bw_avg = video_mem_avg;
	b->cur_bw_peak = 0;
	dev_info(dev, "SC8180X perf active profile=%u core_hz=%lu codec_hz=%lu mmcx=%u max_hz=%lu dynamic=%u video_mem_avg_kbps=%u\n",
		 sc_test_perf_profile, core_hz, codec_hz, boot_corner, max_rate,
		 READ_ONCE(sc_dynamic_freq), video_mem_avg);
	/* The alpha PLL can read back a few Hz away from the nominal OPP. */
	if (sc_test_perf_profile &&
	    (abs_diff(core_hz, boot_rate) > SC_CLOCK_READBACK_TOLERANCE_HZ ||
	     abs_diff(codec_hz, boot_rate) > SC_CLOCK_READBACK_TOLERANCE_HZ))
		return dev_err_probe(dev, -ERANGE,
				     "SC8180X clock readback outside %lu Hz tolerance at %lu Hz\n",
				     SC_CLOCK_READBACK_TOLERANCE_HZ, boot_rate);
	return 0;
}
static int sc_firmware_no_tz(struct sc8180x_boot *b, const struct firmware *fw)
{
	struct device *dev = b->core.dev;
	void __iomem *wrapper = b->core.reg_base + 0xe0000;
	const phys_addr_t fw_phys = 0x8bd80000;
	const size_t fw_size = 0x500000;
	void *mem;
	int ret;

	if (!b->fw_domain) {
		struct device_node *np;
		struct platform_device *pdev;
		struct iommu_domain *dom;

		np = of_find_compatible_node(NULL, NULL, "certe,sc8180x-venus-firmware");
		if (!np) {
			dev_err(dev, "SC8180X EL2 no-TZ: missing certe,sc8180x-venus-firmware DT node\n");
			return -ENODEV;
		}
		pdev = of_find_device_by_node(np);
		of_node_put(np);
		if (!pdev) {
			dev_err(dev, "SC8180X EL2 no-TZ: venus-firmware platform device not found\n");
			return -ENODEV;
		}
		dom = iommu_paging_domain_alloc(&pdev->dev);
		if (IS_ERR(dom)) {
			put_device(&pdev->dev);
			return PTR_ERR(dom);
		}
		ret = iommu_attach_device(dom, &pdev->dev);
		if (ret) {
			iommu_domain_free(dom);
			put_device(&pdev->dev);
			return ret;
		}
		b->fw_dev = &pdev->dev;
		b->fw_domain = dom;
	}

	/* Hold ARM9 in reset while reloading firmware */
	writel(BIT(4), wrapper + 0x3000);
	wmb();

	mem = memremap(fw_phys, fw_size, MEMREMAP_WC);
	if (!mem)
		return -ENOMEM;
	ret = qcom_mdt_load_no_init(dev, fw, FW_NAME, mem, fw_phys, fw_size, NULL);
	wmb();
	memunmap(mem);
	if (ret)
		return ret;

	if (!b->fw_mapped) {
		ret = iommu_map(b->fw_domain, 0, fw_phys, fw_size,
				IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, GFP_KERNEL);
		if (ret) {
			dev_err(dev, "SC8180X EL2 no-TZ: iommu_map firmware failed: %d\n", ret);
			return ret;
		}
		b->fw_mapped = true;
	}

	writel(0, wrapper + 0x1028);       /* WRAPPER_FW_START_ADDR */
	writel(fw_size, wrapper + 0x102c); /* WRAPPER_FW_END_ADDR */
	writel(0, wrapper + 0x1020);       /* WRAPPER_CPA_START_ADDR */
	writel(fw_size, wrapper + 0x1024); /* WRAPPER_CPA_END_ADDR */
	writel(fw_size, wrapper + 0x1030); /* WRAPPER_NONPIX_START_ADDR */
	writel(fw_size, wrapper + 0x1034); /* WRAPPER_NONPIX_END_ADDR */
	writel(0, wrapper + 0x2010);       /* WRAPPER_CPU_CGC_DIS */
	writel(0, wrapper + 0x2000);       /* WRAPPER_CPU_CLOCK_CONFIG */
	wmb();
	writel(0, wrapper + 0x3000);       /* WRAPPER_A9SS_SW_RESET -> release ARM9 */
	wmb();
	dev_info(dev, "SC8180X EL2 no-TZ ARM9 firmware boot issued (phys=%pa size=%#zx)\n",
		 &fw_phys, fw_size);
	return 0;
}

static int sc_firmware(struct sc8180x_boot *b, const struct firmware *fw, void *metadata,
		       size_t metadata_len)
{
	struct device *dev = b->core.dev;
	void *mem;
	int ret;

	if (is_kernel_in_hyp_mode())
		return sc_firmware_no_tz(b, fw);

	mem = memremap(0x8bd80000, 0x500000, MEMREMAP_WC);
	if (!mem)
		return -ENOMEM;
	dev_info(dev, "SC8180X PAS init_image(9) BEGIN\n");
	ret = qcom_pas_init_image(9, metadata, metadata_len, NULL);
	if (!ret)
		ret = qcom_pas_mem_setup(9, 0x8bd80000, 0x500000);
	if (!ret)
		ret = qcom_mdt_load_no_init(dev, fw, FW_NAME, mem, 0x8bd80000, 0x500000, NULL);
	wmb();
	memunmap(mem);
	if (ret)
		return ret;
	dev_info(dev, "SC8180X PAS auth_and_reset(9) BEGIN\n");
	ret = qcom_pas_auth_and_reset(9);
	dev_info(dev, "SC8180X PAS auth_and_reset RETURNED ret=%d\n", ret);
	if (ret)
		return ret;
	return qcom_scm_mem_protect_video_var(0, 0x25800000, 0x1000000, 0x24800000);
}

static int sc_check_pool_fbd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *p)
{
	u32 stream, tag, slot, index, bit, alloc_len, expected;
	unsigned long flags;
	int ret = -EPROTO;

	if (!s || p[0] < 100 || p[0] > 128)
		goto bad;
	stream = p[3];
	tag = p[21];
	if (stream > 1 || (stream == 0 && !s->single_stream_ubwc && tag < 32))
		goto bad;
	slot = (stream || s->single_stream_ubwc) ?
	       sc_pool_output_slot(tag, SC_POOL_MODE(&b->core)) : tag - 32;
	if (slot >= s->pool_count[stream] || slot >= SC_POOL_MAX)
		goto bad;
	spin_lock_irqsave(&s->pipe_lock, flags);
	if ((stream || s->single_stream_ubwc) && b->core.sc8180x_recycle_output &&
	    (!sc_pool_output_tag_valid(tag, SC_POOL_MODE(&b->core)) || tag != s->pool_output_tag[slot])) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		goto bad;
	}
	index = stream * SC_POOL_MAX + slot;
	bit = BIT(slot);
	if (!s->pool[index].cpu || (s->pool_seen[stream] & bit)) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		goto bad;
	}
	expected = READ_ONCE(s->cmd_expected);
	alloc_len = s->pool[index].size;
	if (sc_codec_is_vpx(s->format.codec) &&
	    (expected == HFI_MSG_SESSION_STOP || expected == HFI_MSG_SESSION_FLUSH) &&
	    !p[12])
		alloc_len = 0;
	{
		u32 exp_flags = 0;

		if (expected == HFI_MSG_SESSION_FLUSH && !(p[8] & ~(0x20000000u | 0x200u | 1u)))
			exp_flags = p[8];
		ret = sc_pool_empty_reply_flags(p, p[0], s->sid, stream, tag,
					lower_32_bits(s->pool[index].iova), alloc_len,
					b->core.sc8180x_decode_test &&
					(expected == HFI_MSG_SESSION_STOP ||
					 expected == HFI_MSG_SESSION_FLUSH),
					exp_flags);
	}
	if (!ret) {
		s->pool[index].fw_readonly = false;
		s->pool[index].user_returned = false;
		s->pool_seen[stream] |= bit;
		b->pool_verified++;
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (ret)
		goto bad;
	return 0;
bad:
	dev_err(b->core.dev, "SC8180X pool FBD rejected sid=%u ret=%d size=%u; DMA retained\n",
		s ? s->sid : 0, ret, p[0]);
	print_hex_dump(KERN_ERR, "SC8180X pool FBD: ", DUMP_PREFIX_NONE, 16, 4,
		       p, min_t(u32, p[0], 128), false);
	return ret;
}

/* Diagnostic copies only: no packet rejection, DMA ownership change or new
 * firmware command. Post-run userspace checks the exact saved reply fields.
 */
static void sc_cache_fbd(struct sc8180x_boot *b, struct sc8180x_session *s, const u32 *reply)
{
	u32 n, i;
	if (!b->capture_fbd || !s)
		return;
	mutex_lock(&b->fbd_lock);
	n = b->fbd_count;
	if (n == ARRAY_SIZE(b->fbd)) {
		b->fbd_overflow = true;
		goto out;
	}
	b->fbd[n].owner = s->sid;
	b->fbd[n].bytes = reply[0];
	b->fbd[n].words = min_t(u32, reply[0] / sizeof(u32), ARRAY_SIZE(b->fbd[n].packet));
	for (i = 0; i < ARRAY_SIZE(s->output); i++) {
		if (b->core.sc8180x_fill_pool) {
			u32 base = i ? 0 : 32, slot = 0, index;

			if (i && b->core.sc8180x_recycle_output && reply[0] >= 100 &&
			    reply[3] == i && sc_pool_output_tag_valid(reply[21], SC_POOL_MODE(&b->core)))
				slot = sc_pool_output_slot(reply[21], SC_POOL_MODE(&b->core));
			else if (reply[0] >= 100 && reply[3] == i && reply[21] >= base &&
			    reply[21] - base < SC_POOL_MAX)
				slot = reply[21] - base;
			index = i * SC_POOL_MAX + slot;
			b->fbd[n].iovas[i] = lower_32_bits(READ_ONCE(s->pool[index].iova));
			b->fbd[n].sizes[i] = READ_ONCE(s->pool[index].size);
		} else {
			b->fbd[n].iovas[i] = lower_32_bits(READ_ONCE(s->output[i].iova));
			b->fbd[n].sizes[i] = READ_ONCE(s->output[i].size);
		}
	}
	memcpy(b->fbd[n].packet, reply, b->fbd[n].words * sizeof(u32));
	b->fbd_count++;
out:
	mutex_unlock(&b->fbd_lock);
}

ssize_t iris_sc_fill_replies(struct sc8180x_boot *b, char *buf)
{
	ssize_t pos = 0;
	u32 n, i;
	mutex_lock(&b->fbd_lock);
	pos += sysfs_emit_at(buf, pos, "{\"enabled\":%u,\"overflow\":%u,\"records\":[",
			     b->capture_fbd, b->fbd_overflow);
	for (n = 0; n < b->fbd_count; n++) {
		pos += sysfs_emit_at(buf, pos,
			"%s{\"owner\":%u,\"bytes\":%u,\"iovas\":[%u,%u],\"sizes\":[%u,%u],\"words\":[",
			n ? "," : "", b->fbd[n].owner, b->fbd[n].bytes,
			b->fbd[n].iovas[0], b->fbd[n].iovas[1], b->fbd[n].sizes[0], b->fbd[n].sizes[1]);
		for (i = 0; i < b->fbd[n].words; i++)
			pos += sysfs_emit_at(buf, pos, "%s%u", i ? "," : "", b->fbd[n].packet[i]);
		pos += sysfs_emit_at(buf, pos, "]}");
	}
	pos += sysfs_emit_at(buf, pos, "]}\n");
	mutex_unlock(&b->fbd_lock);
	return pos;
}

static int sc_parse_reply(struct sc8180x_boot *b)
{
 struct iris_core *c = &b->core;
 u32 *reply = (u32 *)c->response_packet;
 struct sc8180x_session *s = NULL;
 bool sequence_change = reply[1] == HFI_MSG_EVENT_NOTIFY && reply[0] >= 16 &&
                        reply[3] == HFI_EVENT_SESSION_SEQUENCE_CHANGED;
 bool release_ref;

 if (reply[1] == 0x20001) {
  if (completion_done(&c->core_init_done) || reply[0] < 28 || reply[2] || !reply[3] ||
      reply[4] != 0x1009 || !(reply[5] & BIT(1)))
   return -EPROTO;
  b->decode_codecs = reply[5];
  b->encode_codecs = reply[6];
  dev_info(c->dev, "SC8180X SYS_INIT decode_codecs=%#x encode_codecs=%#x\n",
           b->decode_codecs, b->encode_codecs);
  iris_hfi_gen1_process_packet(c, c->response_packet);
  return c->state == IRIS_CORE_ERROR ? -EIO : 0;
 }
 if (reply[1] == HFI_MSG_EVENT_NOTIFY && reply[0] >= 24 && reply[3] == HFI_EVENT_SYS_ERROR) {
  WRITE_ONCE(b->session_event_id, reply[3]);
  WRITE_ONCE(b->session_event_data1, reply[4]);
  WRITE_ONCE(b->session_event_data2, reply[5]);
  WRITE_ONCE(b->session_event_ext, reply[0] >= 28 ? reply[6] : 0);
  b->session_events++;
  dev_err(c->dev, "SC8180X SYS_ERROR data=%#x,%#x ext=%#x\n",
          reply[4], reply[5], reply[0] >= 28 ? reply[6] : 0);
  if (c->sfr_vaddr) {
   u32 sfr_size;
   const char *msg;
   size_t msg_len;

   dma_rmb();
   sfr_size = READ_ONCE(*(u32 *)c->sfr_vaddr);
   if (sfr_size > sizeof(u32) && sfr_size <= SFR_SIZE) {
    msg = (const char *)c->sfr_vaddr + sizeof(u32);
    msg_len = strnlen(msg, sfr_size - sizeof(u32));
    dev_err(c->dev, "SC8180X SYS_ERROR SFR: %.*s\n", (int)msg_len, msg);
   }
  }
  return -EPROTO;
 }

 if (b->session_mode && reply[0] >= 12) {
  s = sc_lookup_session(b, reply[2]);
  if (!s && reply[2]) {
   dev_warn_ratelimited(c->dev,
                        "SC8180X ignoring late packet type=%#x sid=%u size=%u\n",
                        reply[1], reply[2], reply[0]);
   return 0;
  }
 }

 if (s && s->is_encoder) {
  if (reply[1] == HFI_MSG_SESSION_PROPERTY_INFO)
   return sc_enc_rx_bufreq(b, s, reply);
  if (reply[1] == HFI_MSG_SESSION_EMPTY_BUFFER)
   return sc_enc_rx_ebd(b, s, reply);
  if (reply[1] == HFI_MSG_SESSION_FILL_BUFFER)
   return sc_enc_rx_fbd(b, s, reply);
 }

 if (c->sc8180x_reorder && s && !s->is_encoder && READ_ONCE(s->frame_armed)) {
  u32 exp = READ_ONCE(s->cmd_expected);
  bool draining_pool = exp == HFI_MSG_SESSION_STOP || exp == HFI_MSG_SESSION_FLUSH;

  release_ref = s->single_stream_ubwc && reply[1] == HFI_MSG_EVENT_NOTIFY &&
                reply[0] >= 36 && reply[3] == 0x1000006;
  if (sequence_change || release_ref || reply[1] == 0x221007 || reply[1] == 0x22100d ||
      (reply[1] == 0x221008 && reply[0] >= 100 &&
       (reply[13] || (!draining_pool && ((reply[8] & 1) || (reply[8] & 0x20000000)))))) {
   int parsed = sc_async_message(b, s, reply);

   if (parsed) {
    sc_capture_session_reject(b, s, reply, parsed);
    sc_session_fault(b, s, parsed);
    return 0;
   }
   iris_sc_async_wake(s->inst);
   return 0;
  }
 }
 if (b->session_mode && (reply[1] == HFI_MSG_SYS_SESSION_INIT ||
                         reply[1] == HFI_MSG_SYS_SESSION_END)) {
  struct iris_inst *inst;
  u32 min_size = reply[1] == HFI_MSG_SYS_SESSION_INIT ? 20 : 16;

  if (reply[0] < min_size || !s)
   return -EPROTO;
  inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : s->inst;
  WRITE_ONCE(b->session_reply_type, reply[1]);
  WRITE_ONCE(b->session_reply_id, reply[2]);
  WRITE_ONCE(b->session_reply_error, reply[3]);
  WRITE_ONCE(s->cmd_reply_type, reply[1]);
  WRITE_ONCE(s->cmd_reply_id, reply[2]);
  WRITE_ONCE(s->cmd_reply_error, reply[3]);
  if (!inst || inst != s->inst ||
      reply[1] != READ_ONCE(s->cmd_expected) ||
      reply[2] != inst->session_id || completion_done(&inst->completion)) {
   sc_capture_session_reject(b, s, reply, -EPROTO);
   sc_session_fault(b, s, -EPROTO);
   return 0;
  }
  if (reply[3]) {
   sc_capture_session_reject(b, s, reply, -EREMOTEIO);
   sc_session_fault(b, s, -EREMOTEIO);
   return 0;
  }
  iris_hfi_gen1_process_packet(c, c->response_packet);
  if (!completion_done(&inst->completion) || inst->state == IRIS_INST_ERROR) {
   sc_capture_session_reject(b, s, reply, -EPROTO);
   sc_session_fault(b, s, -EPROTO);
   return 0;
  }
  if (reply[1] == HFI_MSG_SYS_SESSION_INIT)
   b->session_opens++;
  else
   b->session_ends++;
  complete(&s->cmd_done);
  return 0;
 } else if (b->session_mode && reply[1] == HFI_MSG_SESSION_PROPERTY_INFO) {
  struct iris_inst *inst;
  u32 output = 0, output2 = 0, persist = 0, scratch = 0, scratch1 = 0;
  u32 min_output = 0, min_output2 = 0;

  if (reply[0] < 52 || reply[0] > 1044 || (reply[0] / 4 - 5) % 8 ||
      reply[3] != 1 || reply[4] != 0x202001 || !s)
   return -EPROTO;
  inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : s->inst;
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
  {
   u32 outputs[2], internals[5], counts[2];
   int parsed = sc_next_parse_requirements(reply, reply[0], &s->format, outputs, internals, counts);
   if (parsed) {
    sc_capture_session_reject(b, s, reply, parsed);
    sc_session_fault(b, s, parsed);
    return 0;
   }
   if (s->format.codec == SC_NEXT_VP9 && s->format.bit_depth == 10 && internals[3]) {
    u32 padded = ALIGN(internals[3] * 2u, PAGE_SIZE);
    u32 limit = sc_internal_limit(&s->format, HFI_BUFFER_INTERNAL_SCRATCH_1);
    if (padded > internals[3] && padded <= limit)
     internals[3] = padded;
   }
   output = outputs[0];
   output2 = outputs[1];
   persist = internals[1];
   scratch = internals[2];
   scratch1 = internals[3];
   memcpy(s->req_internal, internals, sizeof(internals));
   min_output = counts[0];
   min_output2 = counts[1];
  }
  WRITE_ONCE(s->req_output, output);
  WRITE_ONCE(s->req_output2, output2);
  WRITE_ONCE(s->req_persist, persist);
  WRITE_ONCE(s->req_scratch, scratch);
  WRITE_ONCE(s->req_scratch1, scratch1);
  WRITE_ONCE(s->req_min_output, min_output);
  WRITE_ONCE(s->req_min_output2, min_output2);
  if (s->single_stream_ubwc) {
   u32 alloc_out = min_t(u32, max(min_output + 4u, 6u), SC_POOL_MAX);
   if (!min_output || min_output > SC_POOL_MAX || min_output2 || output2) {
    sc_capture_session_reject(b, s, reply, -EPROTO);
    sc_session_fault(b, s, -EPROTO);
    return 0;
   }
   WRITE_ONCE(s->req_min_output, alloc_out);
   min_output = alloc_out;
  } else if (c->sc8180x_fill_pool && (!min_output || min_output > SC_POOL_MAX ||
             !min_output2 || min_output2 > SC_POOL_MAX)) {
   sc_capture_session_reject(b, s, reply, -EPROTO);
   sc_session_fault(b, s, -EPROTO);
   return 0;
  }
  inst->sc_req_output[0] = output;
  inst->sc_req_output[1] = output2;
  memcpy(inst->sc_req_internal, s->req_internal, sizeof(s->req_internal));
  inst->sc_req_count[0] = min_output;
  inst->sc_req_count[1] = min_output2;
  WRITE_ONCE(b->req_output, output);
  WRITE_ONCE(b->req_output2, output2);
  WRITE_ONCE(b->req_persist, persist);
  WRITE_ONCE(b->req_scratch, scratch);
  WRITE_ONCE(b->req_scratch1, scratch1);
  WRITE_ONCE(b->req_min_output, min_output);
  WRITE_ONCE(b->req_min_output2, min_output2);
  memcpy(c->sc_req_internal, s->req_internal, sizeof(s->req_internal));
  c->sc_req_output[0] = output;
  c->sc_req_output[1] = output2;
  c->sc_req_count[0] = min_output;
  c->sc_req_count[1] = min_output2;
  b->session_queries++;
  complete(&inst->completion);
  complete(&s->cmd_done);
  return 0;
 } else if (b->session_mode && (reply[1] == HFI_MSG_SESSION_LOAD_RESOURCES ||
                                reply[1] == HFI_MSG_SESSION_START ||
                                reply[1] == HFI_MSG_SESSION_STOP ||
                                reply[1] == HFI_MSG_SESSION_FLUSH ||
                                reply[1] == HFI_MSG_SESSION_RELEASE_BUFFERS ||
                                reply[1] == HFI_MSG_SESSION_RELEASE_RESOURCES)) {
  struct iris_inst *inst;
  u32 min_size = (reply[1] == HFI_MSG_SESSION_FLUSH ||
                  reply[1] == HFI_MSG_SESSION_RELEASE_BUFFERS) ? 20 : 16;

  if (reply[0] < min_size || !s)
   return -EPROTO;
  inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : s->inst;
  WRITE_ONCE(b->session_reply_type, reply[1]);
  WRITE_ONCE(b->session_reply_id, reply[2]);
  WRITE_ONCE(b->session_reply_error, reply[3]);
  WRITE_ONCE(s->cmd_reply_type, reply[1]);
  WRITE_ONCE(s->cmd_reply_id, reply[2]);
  WRITE_ONCE(s->cmd_reply_error, reply[3]);
  if (!inst || inst != s->inst ||
      READ_ONCE(s->cmd_expected) != reply[1] ||
      reply[2] != inst->session_id || completion_done(&inst->completion)) {
   sc_capture_session_reject(b, s, reply, -EPROTO);
   sc_session_fault(b, s, -EPROTO);
   return 0;
  }
  if (reply[3]) {
   sc_capture_session_reject(b, s, reply, -EREMOTEIO);
   sc_session_fault(b, s, -EREMOTEIO);
   return 0;
  }
  if (reply[1] == HFI_MSG_SESSION_LOAD_RESOURCES)
   b->session_loads++;
  else if (reply[1] == HFI_MSG_SESSION_START)
   b->session_starts++;
  else if (reply[1] == HFI_MSG_SESSION_STOP)
   b->session_stops++;
  else if (reply[1] == HFI_MSG_SESSION_RELEASE_RESOURCES)
   b->session_releases++;
  complete(&inst->completion);
  complete(&s->cmd_done);
  return 0;
 } else if (b->session_mode && reply[1] == HFI_MSG_SESSION_FILL_BUFFER) {
  if (!c->sc8180x_fill_buffers || reply[0] < 16 || !s)
   return -EPROTO;
  WRITE_ONCE(b->session_fill_dones, b->session_fill_dones + 1);
  sc_cache_fbd(b, s, reply);
  if (c->sc8180x_fill_pool) {
   int fbd_ret = sc_check_pool_fbd(b, s, reply);
   if (fbd_ret) {
    sc_capture_session_reject(b, s, reply, fbd_ret);
    sc_session_fault(b, s, fbd_ret);
   }
   return 0;
  }
  return 0;
 } else if (b->session_mode && reply[1] == HFI_MSG_EVENT_NOTIFY) {
  u32 event_id, data1, data2, ext;

  if (reply[0] < 24)
   return -EPROTO;
  event_id = reply[3];
  data1 = reply[4];
  data2 = reply[5];
  ext = reply[0] >= 28 ? reply[6] : 0;
  WRITE_ONCE(b->session_event_id, event_id);
  WRITE_ONCE(b->session_event_data1, data1);
  WRITE_ONCE(b->session_event_data2, data2);
  WRITE_ONCE(b->session_event_ext, ext);
  b->session_events++;
  dev_info(c->dev,
           "SC8180X session sid=%u event id=%#x data=%#x,%#x ext=%#x size=%u events=%u\n",
           reply[2], event_id, data1, data2, ext, reply[0], b->session_events);
  if (!c->sc8180x_event_notify)
   return -EPROTO;
  if (event_id == HFI_EVENT_SESSION_ERROR) {
   int err = data1 == HFI_ERR_SESSION_UNSUPPORTED_PROPERTY ?
             -EOPNOTSUPP : -EREMOTEIO;
   if (!s)
    return -EPROTO;
   sc_capture_session_reject(b, s, reply, err);
   sc_session_fault(b, s, err);
   return 0;
  }
  return 0;
 } else if (b->session_mode) {
  dev_err(c->dev, "SC8180X session unexpected packet type=%#x size=%u w2=%#x w3=%#x w4=%#x\n",
          reply[1], reply[0], reply[0] >= 12 ? reply[2] : 0,
          reply[0] >= 16 ? reply[3] : 0, reply[0] >= 20 ? reply[4] : 0);
  if (s) {
   sc_capture_session_reject(b, s, reply, -EPROTO);
   sc_session_fault(b, s, -EPROTO);
   return 0;
  }
  return -EPROTO;
 } else if (reply[1] != 0x21001) {
  return -EPROTO;
 }
 iris_hfi_gen1_process_packet(c, c->response_packet);
 return c->state == IRIS_CORE_ERROR ? -EIO : 0;
}

/* Preserve the exact packet that failed the existing parser. This wrapper
 * consumes no extra message and returns the unchanged parser result. */
static int sc_consume_reply(struct sc8180x_boot *b)
{
 struct iris_core *c=&b->core;
 int ret=iris_hfi_queue_msg_read(c,c->response_packet);
 if(ret)return ret;
 b->packets++;
 ret=sc_parse_reply(b);
 if(ret && sc_rx_audit_capture(&b->rx_reject,(u32 *)c->response_packet,
    IFACEQ_CORE_PKT_SIZE,ret,READ_ONCE(b->session_owner_id),
    READ_ONCE(b->pipe_input_token),READ_ONCE(b->frame_coded_bytes),
    lower_32_bits(b->frame_input_iova),b->format.codec)) {
  b->rejected_config_property = READ_ONCE(b->last_config_property);
  b->rejected_config_port = READ_ONCE(b->last_config_port);
  smp_store_release(&b->rx_reject_valid,true);
  dev_err(c->dev,"SC8180X RX reject ret=%d bytes=%u captured=%u sid=%u codec=%#x expected_tag=%u expected_len=%u expected_addr=%#x last_config_property=%#x last_config_port=%u raw_le=%*phN\n",
   ret,b->rx_reject.bytes,b->rx_reject.copied_bytes,b->rx_reject.session_id,
   b->rx_reject.codec,b->rx_reject.expected_token,b->rx_reject.expected_input_bytes,
   b->rx_reject.expected_input_address,b->rejected_config_property,b->rejected_config_port,
   min_t(unsigned int,b->rx_reject.copied_bytes,64),
   b->rx_reject.words);
 }
 return ret;
}

ssize_t iris_sc_rx_reject(struct sc8180x_boot *b,char *buf)
{
 const struct sc_rx_audit *s=&b->rx_reject;
 ssize_t pos;
 unsigned int i;
 if(!smp_load_acquire(&b->rx_reject_valid))return sysfs_emit(buf,"{\"captured\":false}\n");
 pos=sysfs_emit(buf,"{\"captured\":true,\"error\":%d,\"bytes\":%u,\"copied_bytes\":%u,\"session_id\":%u,\"codec\":%u,\"expected_token\":%u,\"expected_input_bytes\":%u,\"expected_input_address\":%u,\"last_config_property\":%u,\"last_config_port\":%u,\"words\":[",
  s->error,s->bytes,s->copied_bytes,s->session_id,s->codec,s->expected_token,
  s->expected_input_bytes,s->expected_input_address,
  b->rejected_config_property,b->rejected_config_port);
 for(i=0;i<s->copied_bytes/4;i++)pos+=sysfs_emit_at(buf,pos,"%s%u",i?",":"",s->words[i]);
 return pos+sysfs_emit_at(buf,pos,"]}\n");
}

static void sc_irq_stop(struct sc8180x_boot *b)
{
	if (atomic_cmpxchg(&b->irq_enabled, 1, 0) == 1)
		disable_irq_nosync(b->irq);
}

/* Only the known AON aperture and the Windows CPU interrupt clear are used.
 * ACK observed, unmasked bits, then read back to flush the posted write.
 */
static int sc_irq_ack(struct sc8180x_boot *b, bool prearm)
{
	struct iris_core *c = &b->core;
	u32 status, mask, active, after;
	sc_irq_trace(c->dev, prearm, "SC8180X IRQ %s status/mask read BEGIN\n", prearm ? "prearm" : "ack");
	status = readl(c->reg_base + 0xe000c);
	mask = readl(c->reg_base + 0xe0010);
	active = sc_irq_pending(status, mask);
	after = status;
	WRITE_ONCE(b->irq_status, status);
	WRITE_ONCE(b->irq_mask, mask);
	WRITE_ONCE(b->irq_clear, 0);
	WRITE_ONCE(b->irq_after, after);
	if (!sc_irq_values_valid(status, mask, b->irq_expected_mask))
		return -EPROTO;
	if (active) {
		sc_irq_trace(c->dev, prearm, "SC8180X IRQ CPU clear +0xd201c=1 BEGIN\n");
		writel(1, c->reg_base + 0xd201c);
		wmb();
		sc_irq_trace(c->dev, prearm, "SC8180X IRQ CPU clear RETURNED; AON +0xe0014=%#x BEGIN\n", active);
		writel(active, c->reg_base + 0xe0014);
		mb();
		sc_irq_trace(c->dev, prearm, "SC8180X IRQ AON clear RETURNED; status read BEGIN\n");
		after = readl(c->reg_base + 0xe000c);
	}
	WRITE_ONCE(b->irq_status, status);
	WRITE_ONCE(b->irq_mask, mask);
	WRITE_ONCE(b->irq_clear, active);
	WRITE_ONCE(b->irq_after, after);
	if (prearm) {
		b->prearm_status = status;
		b->prearm_clear = active;
	}
	sc_irq_trace(c->dev, prearm, "SC8180X IRQ %s status=%#x mask=%#x clear=%#x after=%#x\n",
		 prearm ? "prearm" : "ack", status, mask, active, after);
	if (sc_irq_pending(after, mask)) {
		/* A second HFI doorbell can arrive while this ACK posts. Stage69
		 * saw irq_after=0x4 and skipped EVENT_NOTIFY. Drain the queue.
		 */
		if (prearm || !c->sc8180x_event_notify)
			return -EIO;
		return 1;
	}
	return active ? 1 : 0;
}

static irqreturn_t sc_irq_thread(int irq, void *data)
{
	struct sc8180x_boot *b = data;
	struct iris_core *c = &b->core;
	u32 before = b->packets;
	u32 round_before, last_status, last_clear, after, mask;
	unsigned int i, round, rounds = c->sc8180x_event_notify ? 8 : 1;
	int ret;
	b->irq_count++;
	if (!c->sc8180x_long_stream && b->irq_count > (c->sc8180x_stream_test ? 2048u : c->sc8180x_recycle_output ? 256u :
			    c->sc8180x_fill_pool ? 128u : SC_IRQ_LIMIT)) {
		ret = -ELOOP;
		goto fault;
	}
	for (round = 0; round < rounds; round++) {
		round_before = b->packets;
		last_status = READ_ONCE(b->irq_status);
		last_clear = READ_ONCE(b->irq_clear);
		ret = sc_irq_ack(b, false);
		if (ret < 0)
			goto fault;
		if (!ret) {
			if (!round) {
				b->irq_spurious++;
				if (c->sc8180x_long_stream &&
				    (ret = sc_irq_progress_record(&b->irq_progress, false)))
					goto fault;
				return IRQ_NONE;
			}
			/* The source may deassert between the post-drain sample and
			 * this ACK. Still drain once; retain the last actual ACK.
			 */
			WRITE_ONCE(b->irq_status, last_status);
			WRITE_ONCE(b->irq_clear, last_clear);
		}
		for (i = 0; i < 256; i++) {
			ret = sc_consume_reply(b);
			if (ret == -ENODATA)
				break;
			if (ret)
				goto fault;
		}
		if (i == 256) {
			ret = -E2BIG;
			goto fault;
		}
		/* ACK readback predates queue consumption. STOP may return many
		 * buffers and assert another doorbell during that drain.
		 */
		after = readl(c->reg_base + 0xe000c);
		mask = readl(c->reg_base + 0xe0010);
		WRITE_ONCE(b->irq_after, after);
		WRITE_ONCE(b->irq_mask, mask);
		if (!sc_irq_values_valid(after, mask, b->irq_expected_mask)) {
			ret = -EPROTO;
			goto fault;
		}
		if (!sc_irq_pending(after, mask))
			break;
		if (!c->sc8180x_event_notify) {
			ret = -EIO;
			goto fault;
		}
		if (b->packets == round_before || round + 1 == rounds) {
			/* Leave this level-high source pending. IRQF_ONESHOT unmasks
			 * it on return so the next thread can drain a late STOP reply.
			 * Do not ACK again without draining; that could lose the reply.
			 * The consecutive no-progress budget still stops a stuck source.
			 */
			b->irq_deferred++;
			dev_info(c->dev, "SC8180X IRQ deferred after drain status=%#x packets=%u count=%llu\n",
				 after, b->packets - before, b->irq_deferred);
			break;
		}
	}
	b->irq_replies += b->packets - before;
	if (c->sc8180x_long_stream &&
	    (ret = sc_irq_progress_record(&b->irq_progress, b->packets != before)))
		goto fault;
	if (completion_done(&b->core.core_init_done))
		complete(&b->irq_done);
	return IRQ_HANDLED;
fault:
	WRITE_ONCE(b->irq_error, ret);
	{
		unsigned long sflags;
		unsigned int si;

		spin_lock_irqsave(&b->sessions_lock, sflags);
		for (si = 0; si < SC_MAX_SESSIONS; si++) {
			struct sc8180x_session *as = b->active_sessions[si];
			if (as)
				sc_session_fault(b, as, ret);
		}
		spin_unlock_irqrestore(&b->sessions_lock, sflags);
	}
	if (b->v4l2_mode) {
		WRITE_ONCE(b->session_failed, true);
		WRITE_ONCE(b->session_result, ret);
	}
	sc_irq_stop(b);
	dev_err(b->core.dev, "SC8180X IRQ stopped ret=%d count=%llu; resources held\n",
		ret, b->irq_count);
	complete(&b->irq_done);
	if (b->session_mode)
		complete(&b->session_done);
	return IRQ_HANDLED;
}

static int sc_irq_arm(struct sc8180x_boot *b)
{
	int ret;
	b->irq = platform_get_irq(to_platform_device(b->core.dev), 0);
	if (b->irq < 0)
		return b->irq;
	ret = devm_request_threaded_irq(b->core.dev, b->irq, NULL, sc_irq_thread,
			IRQF_ONESHOT | IRQF_NO_AUTOEN, "sc8180x-iris", b);
	if (ret)
		return ret;
	if (b->irq_expected_mask == SC_IRQ_HFI_MASK) {
		/* CTRL_INIT sets bit2 before SYS_INIT. Clear that stale source with
		 * Linux IRQ still disabled, so only a fresh reply can pass the test.
		 */
		b->irq_mask_before = readl(b->core.reg_base + 0xe0010);
		if (b->irq_mask_before != SC_IRQ_MASK)
			return -EPROTO;
		sc_write(&b->core, 0xe0010, SC_IRQ_HFI_MASK);
		if (readl(b->core.reg_base + 0xe0010) != SC_IRQ_HFI_MASK)
			return -EIO;
		b->irq_unmasked = true;
	}
	ret = sc_irq_ack(b, true);
	if (ret < 0)
		return ret;
	atomic_set(&b->irq_enabled, 1);
	enable_irq(b->irq);
	dev_info(b->core.dev, "SC8180X IRQ armed Linux irq=%d; SYS_INIT reply requires IRQ\n", b->irq);
	return 0;
}

static int sc_session_command(struct sc8180x_boot *b, struct sc8180x_session *s,
			      struct iris_inst *inst, bool open)
{
	struct iris_core *c = &b->core;
	u32 expected = open ? HFI_MSG_SYS_SESSION_INIT : HFI_MSG_SYS_SESSION_END;
	int ret;

	if (READ_ONCE(b->irq_error) || READ_ONCE(s->failed) || c->state != IRIS_CORE_INIT)
		return READ_ONCE(b->irq_error) ? READ_ONCE(b->irq_error) :
		       READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	reinit_completion(&inst->completion);
	reinit_completion(&s->cmd_done);
	WRITE_ONCE(s->cmd_reply_type, 0);
	WRITE_ONCE(s->cmd_reply_id, 0);
	WRITE_ONCE(s->cmd_reply_error, 0);
	WRITE_ONCE(s->cmd_expected, expected);
	dev_info(c->dev, "SC8180X session id=%u %s BEGIN; IRQ reply required\n",
		 inst->session_id, open ? "INIT" : "END");
	mutex_lock(&c->lock);
	ret = open ? iris_hfi_gen1_session_open_locked(inst) :
		     iris_hfi_gen1_session_close_locked(inst);
	mutex_unlock(&c->lock);
	if (ret) {
		WRITE_ONCE(s->cmd_expected, 0);
		return ret;
	}
	/* The IRQ dispatcher takes inst->lock. Preserve the caller's lock
	 * contract while allowing it to complete and drain this reply.
	 */
	mutex_unlock(&inst->lock);
	ret = wait_for_completion_timeout(&s->cmd_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) || inst->state == IRIS_INST_ERROR ||
	    READ_ONCE(s->cmd_reply_type) != expected ||
	    READ_ONCE(s->cmd_reply_id) != inst->session_id ||
	    READ_ONCE(s->cmd_reply_error))
		return -EPROTO;
	WRITE_ONCE(s->cmd_expected, 0);
	ret = iris_inst_change_state(inst, open ? IRIS_INST_INIT : IRIS_INST_DEINIT);
	if (!ret)
		inst->hfi_session_opened = open;
	dev_info(c->dev, "SC8180X session id=%u %s END ret=%d; opens=%u ends=%u\n",
		 inst->session_id, open ? "INIT" : "END", ret, b->session_opens, b->session_ends);
	return ret;
}

static int sc_session_cycles(struct sc8180x_boot *b)
{
	(void)b;
	return -EOPNOTSUPP;
}

int iris_sc_boot_start(struct sc8180x_boot *b, const u8 *expected_hash, unsigned int stage)
{
	struct iris_core *c = &b->core;
	const struct firmware *fw = NULL;
	void *metadata = NULL;
	size_t metadata_len;
	u8 digest[SHA256_DIGEST_SIZE];
	u32 value;
	unsigned int i;
	bool use_irq = stage != 54;
	int ret;
	if (stage != 115)
		return -EINVAL;
	if (atomic_cmpxchg(&b->state, 0, 1))
		return -EBUSY;
	b->irq_mode = use_irq;
	b->capture_fbd = stage >= 73;
	b->irq_expected_mask = stage >= 56 ? SC_IRQ_HFI_MASK : SC_IRQ_MASK;
	b->v4l2_mode = stage >= 59;
	b->session_mode = stage == 57 || b->v4l2_mode;
	ret = request_firmware_direct(&fw, FW_NAME, c->dev);
	if (ret) {
		dev_err(c->dev, "Could not load %s: %pe\n", FW_NAME, ERR_PTR(ret));
		goto done;
	}
	sha256(fw->data, fw->size, digest);
	if (memcmp(digest, expected_hash, sizeof(digest)) || qcom_mdt_get_size(fw) != 0x500000) {
		dev_err(c->dev, "Unrecognized Book S Iris firmware %s\n", FW_NAME);
		ret = -EINVAL;
		goto done;
	}
	metadata = qcom_mdt_read_metadata(fw, &metadata_len, FW_NAME, c->dev);
	if (IS_ERR(metadata)) {
		ret = PTR_ERR(metadata);
		metadata = NULL;
		goto done;
	}
	c->reg_base = devm_platform_ioremap_resource(to_platform_device(c->dev), 0);
	if (IS_ERR(c->reg_base)) {
		ret = PTR_ERR(c->reg_base);
		goto done;
	}
	/* Pin before DMA/power changes; no removal, suspend, automatic cleanup or retry. */
	__module_get(THIS_MODULE);
	b->pinned = true;
	ret = sc_queues(b);
	if (ret)
		goto done;
	ret = sc_power(b);
	if (ret)
		goto done;
	sc_write(c, 0xe2000, 0);
	sc_write(c, 0xe2010, 0);
	udelay(40);
	sc_write(c, 0xe0018, 0x55);
	sc_write(c, 0xe0010, 0x1f6);
	value = readl(c->reg_base + 0xe0000);
	if ((value & 0xffff0000) != 0x50100000 || !(readl(c->reg_base + 0xe200c) & BIT(24))) {
		ret = -ENODEV;
		goto done;
	}
	ret = sc_firmware(b, fw, metadata, metadata_len);
	if (ret)
		goto done;
	sc_write(c, 0xd2064, c->iface_q_table_daddr);
	sc_write(c, 0xd2068, SC_UC_BYTES);
	sc_write(c, 0xd205c, c->sfr_daddr);
	sc_write(c, 0xd2060, 0);
	sc_write(c, 0xd2054, c->iface_q_table_daddr);
	sc_write(c, 0xd2050, 1);
	sc_write(c, 0xd2048, 1);
	msleep(5000);
	b->ctrl_status = readl(c->reg_base + 0xd204c);
	if (b->ctrl_status != 0x40000001) {
		ret = -EIO;
		goto done;
	}
	c->state = IRIS_CORE_INIT;
	if (use_irq) {
		ret = sc_irq_arm(b);
		if (ret)
			goto done;
	}
	mutex_lock(&c->lock);
	ret = c->hfi_ops->sys_init(c);
	mutex_unlock(&c->lock);
	if (ret)
		goto done;
	if (use_irq) {
		u64 count;
		if (!wait_for_completion_timeout(&b->irq_done, msecs_to_jiffies(5000))) {
			ret = -ETIMEDOUT;
			goto done;
		}
		ret = READ_ONCE(b->irq_error);
		if (ret)
			goto done;
		if (!completion_done(&c->core_init_done) || !READ_ONCE(b->irq_replies)) {
			ret = -EPROTO;
			goto done;
		}
		count = READ_ONCE(b->irq_count);
		msleep(250);
		b->irq_quiet = count == READ_ONCE(b->irq_count) && !READ_ONCE(b->irq_error);
		ret = b->irq_quiet ? 0 : -EAGAIN;
		if (!ret && stage == 57)
			ret = sc_session_cycles(b);
		goto done;
	}
	for (i = 0; i < 50; i++) {
		ret = sc_consume_reply(b);
		if (!ret) {
			if (completion_done(&c->core_init_done))
				break;
		} else if (ret != -ENODATA)
			goto done;
		msleep(100);
	}
	ret = completion_done(&c->core_init_done) ? 0 : -ETIMEDOUT;
done:
	if (use_irq && ret)
		sc_irq_stop(b);
	kfree(metadata);
	release_firmware(fw);
	b->result = ret;
	atomic_set_release(&b->state, ret && !b->pinned ? 0 : 2);
	dev_info(c->dev, "SC8180X Iris firmware boot returned %d, SYS_INIT_DONE=%u\n",
		 ret, completion_done(&c->core_init_done));
	return ret;
}

static int sc_wait_cmd_consumed(struct sc8180x_boot *b, struct sc8180x_session *s,
				u32 target_widx)
{
	struct iris_hfi_queue_header *qhdr = b->core.command_queue.qhdr;
	u32 q_size = qhdr->q_size;
	unsigned int tries;

	for (tries = 0; tries < 500; tries++) {
		u32 r, w;
		int ret = READ_ONCE(b->irq_error);

		if (ret)
			return ret;
		if (s && READ_ONCE(s->failed))
			return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
		r = READ_ONCE(qhdr->read_idx);
		w = READ_ONCE(qhdr->write_idx);
		if (r == w ||
		    ((w + q_size - r) % q_size) <= ((w + q_size - target_widx) % q_size))
			return 0;
		msleep(10);
	}
	return -ETIMEDOUT;
}

static int sc_send_vpx_property(struct sc8180x_boot *b, struct sc8180x_session *s,
				u32 *words, u32 bytes)
{
	struct iris_core *c = &b->core;
	u32 target_widx = 0;
	int ret = READ_ONCE(b->irq_error);

	if (ret)
		return ret;
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	WRITE_ONCE(s->last_config_port, words[5]);
	WRITE_ONCE(s->last_config_property, words[4]);
	WRITE_ONCE(b->last_config_port, words[5]);
	WRITE_ONCE(b->last_config_property, words[4]);
	dev_info(c->dev, "SC8180X VPx config sid=%u property=%#x port=%u BEGIN\n",
		 words[2], words[4], words[5]);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, words, bytes);
	if (!ret)
		target_widx = READ_ONCE(c->command_queue.qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	if (!ret) {
		msleep(SC_VPX_PROPERTY_OBSERVE_MS);
		ret = READ_ONCE(b->irq_error);
		if (!ret && READ_ONCE(s->failed))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	}
	dev_info(c->dev, "SC8180X VPx config sid=%u property=%#x port=%u ret=%d\n",
		 words[2], words[4], words[5], ret);
	return ret;
}

static int sc_sys_set_ubwc_config(struct sc8180x_boot *b, struct sc8180x_session *s,
				  struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 hbb = READ_ONCE(sc_ubwc_hbb);
	u32 channels = READ_ONCE(sc_ubwc_channels);
	u32 mal = READ_ONCE(sc_ubwc_mal);
	u32 override = 0, target_widx = 0;
	u32 pkt[14] = { 56, 0x10005, 1, 0x8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	int ret;

	if (!hbb && !channels && !mal &&
	    (iris_sc_ubwc_output_supported() || READ_ONCE(sc_test_ubwc_probe))) {
#if IS_ENABLED(CONFIG_QCOM_UBWC_CONFIG)
		const struct qcom_ubwc_cfg_data *ucfg = qcom_ubwc_config_get_data();

		if (!IS_ERR_OR_NULL(ucfg) && ucfg->highest_bank_bit >= 13 &&
		    ucfg->highest_bank_bit <= 19) {
			channels = qcom_ubwc_macrotile_mode(ucfg) ? 8u : 4u;
			mal = qcom_ubwc_min_acc_length_64b(ucfg) ? 64u : 32u;
			hbb = ucfg->highest_bank_bit;
		} else {
			channels = 8u;
			mal = 32u;
			hbb = 15u;
		}
#else
		channels = 8u;
		mal = 32u;
		hbb = 15u;
#endif
	}
	if (!hbb && !channels && !mal)
		return 0;
	if (channels == 4 || channels == 8) {
		override |= BIT(0);
		pkt[7] = channels;
	}
	if (mal == 32 || mal == 64) {
		override |= BIT(1);
		pkt[8] = mal;
	}
	if (hbb >= 13 && hbb <= 19) {
		override |= BIT(2);
		pkt[9] = hbb;
	}
	if (!override)
		return 0;
	if (b->ubwc_config_sent && b->ubwc_cfg_channels == pkt[7] &&
	    b->ubwc_cfg_mal == pkt[8] && b->ubwc_cfg_hbb == pkt[9])
		return 0;
	pkt[6] = override;
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	if (!ret)
		target_widx = READ_ONCE(c->command_queue.qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	if (!ret)
		ret = READ_ONCE(b->irq_error);
	if (!ret) {
		b->ubwc_config_sent = true;
		b->ubwc_cfg_channels = pkt[7];
		b->ubwc_cfg_mal = pkt[8];
		b->ubwc_cfg_hbb = pkt[9];
	}
	dev_info(c->dev,
		 "SC8180X SYS_UBWC_CONFIG override=%#x channels=%u mal=%u hbb=%u ret=%d\n",
		 override, pkt[7], pkt[8], pkt[9], ret);
	return ret;
}

static int sc_session_config(struct sc8180x_boot *b, struct sc8180x_session *s,
			     struct iris_inst *inst)
{
	enum { INPUT_SIZE, OUTPUT2_SIZE, DPB_FORMAT, OUTPUT2_FORMAT, OUTPUT2_CONSTRAINTS };
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	struct {
		u32 bytes;
		u32 words[15];
	} pkts[] = {
		{32, {32, 0x11001, 0, 1, 0x1001, 1, 1280, 720}},
		{32, {32, 0x11001, 0, 1, 0x1001, 3, 1280, 720}},
		{28, {28, 0x11001, 0, 1, 0x1003, 2, 0x8002}},
		{28, {28, 0x11001, 0, 1, 0x1003, 3, 2}},
		{60, {60, 0x11001, 0, 1, 0x201002, 3, 2, 128, 8192, 32, 256, 128, 8192, 16, 256}},
		{28, {28, 0x11001, 0, 1, 0x1003001, 3, 1}},
		{28, {28, 0x11001, 0, 1, 0x1003001, 2, 0}},
		{24, {24, 0x11001, 0, 1, HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER, HFI_OUTPUT_ORDER_DECODE}},
	};
	bool decode_order = sc_codec_uses_decode_order(s->format.codec);
	bool size_after_split = sc_codec_is_vpx(s->format.codec);
	unsigned int i, num_properties = ARRAY_SIZE(pkts) - !decode_order;
	u32 target_widx = 0;
	int ret = 0;

	if (!c->sc8180x_session_config)
		return 0;
	if (c->sc8180x_present && decode_order &&
	    (!inst->display_delay_enable || inst->display_delay))
		return -EOPNOTSUPP;
	if (!qhdr)
		return -EIO;
	if (s->single_stream_ubwc) {
		struct {
			u32 bytes;
			u32 words[8];
		} upkts[] = {
			{32, {32, 0x11001, inst->session_id, 1, 0x1001, 1, s->format.width, s->format.height}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003, 2, SC_HFI_FORMAT_NV12_UBWC}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003001, 2, 1}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003001, 3, 0}},
			{24, {24, 0x11001, inst->session_id, 1, HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER, HFI_OUTPUT_ORDER_DECODE}},
		};
		unsigned int ucount = ARRAY_SIZE(upkts) - !decode_order;

		mutex_unlock(&inst->lock);
		for (i = 0; i < ucount; i++) {
			ret = sc_send_vpx_property(b, s, upkts[i].words, upkts[i].bytes);
			if (ret)
				break;
		}
		mutex_lock(&inst->lock);
		if (!ret)
			ret = READ_ONCE(b->irq_error);
		if (!ret && READ_ONCE(s->failed))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
		if (!ret)
			WRITE_ONCE(b->session_configs, b->session_configs + 1);
		dev_info(c->dev,
			 "SC8180X session id=%u SET_PROPERTY ubwc config output_order=%s ret=%d configs=%u\n",
			 inst->session_id, decode_order ? "decode" : "default", ret, b->session_configs);
		return ret;
	}
	pkts[INPUT_SIZE].words[6] = pkts[OUTPUT2_SIZE].words[6] = s->format.width;
	pkts[INPUT_SIZE].words[7] = pkts[OUTPUT2_SIZE].words[7] = s->format.height;
	if (s->format.bit_depth == 10) {
		pkts[DPB_FORMAT].words[6] = SC_HFI_FORMAT_TP10_UBWC;
		pkts[OUTPUT2_FORMAT].words[6] = SC_HFI_FORMAT_P010;
		pkts[OUTPUT2_CONSTRAINTS].words[7] = 256;
		pkts[OUTPUT2_CONSTRAINTS].words[11] = 256;
	}
	for (i = 0; i < num_properties; i++)
		pkts[i].words[2] = inst->session_id;
	mutex_unlock(&inst->lock);
	if (!decode_order || s->format.bit_depth == 10) {
		for (i = 0; i < num_properties; i++) {
			if (size_after_split && i == OUTPUT2_SIZE)
				continue;
			ret = sc_send_vpx_property(b, s, pkts[i].words, pkts[i].bytes);
			if (ret)
				break;
		}
		if (!ret && size_after_split)
			ret = sc_send_vpx_property(b, s, pkts[OUTPUT2_SIZE].words,
						   pkts[OUTPUT2_SIZE].bytes);
	} else {
		mutex_lock(&c->lock);
		for (i = 0; i < num_properties; i++) {
			if (i + 1 == num_properties)
				ret = iris_hfi_queue_cmd_write_locked(c, pkts[i].words, pkts[i].bytes);
			else
				ret = iris_hfi_queue_cmd_enqueue_locked(c, pkts[i].words, pkts[i].bytes);
			if (ret)
				break;
		}
		if (!ret)
			target_widx = READ_ONCE(qhdr->write_idx);
		mutex_unlock(&c->lock);
		if (!ret)
			ret = sc_wait_cmd_consumed(b, s, target_widx);
	}
	mutex_lock(&inst->lock);
	if (!ret)
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (!ret)
		WRITE_ONCE(b->session_configs, b->session_configs + 1);
	dev_info(c->dev,
		 "SC8180X session id=%u SET_PROPERTY split config output_order=%s ret=%d configs=%u\n",
		 inst->session_id, decode_order ? "decode" : "default", ret, b->session_configs);
	return ret;
}

static int sc_session_query(struct sc8180x_boot *b, struct sc8180x_session *s,
			    struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {20, 0x211009, 0, 1, 0x202001};
	int ret;

	if (!c->sc8180x_buffer_query)
		return 0;
	ret = READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&s->cmd_done);
	WRITE_ONCE(s->cmd_reply_type, 0);
	WRITE_ONCE(s->cmd_reply_id, 0);
	WRITE_ONCE(s->cmd_expected, HFI_MSG_SESSION_PROPERTY_INFO);
	dev_info(c->dev, "SC8180X session id=%u GET BUFFER_REQUIREMENTS BEGIN\n",
		 inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&s->cmd_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(s->cmd_reply_type) != HFI_MSG_SESSION_PROPERTY_INFO ||
	    READ_ONCE(s->cmd_reply_id) != inst->session_id)
		return -EPROTO;
	WRITE_ONCE(s->cmd_expected, 0);
	dev_info(c->dev,
		 "SC8180X session id=%u GET BUFFER_REQUIREMENTS END output=%u output2=%u scratch=%u/%u/%u queries=%u\n",
		 inst->session_id, s->req_output, s->req_output2,
		 s->req_internal[2], s->req_internal[3], s->req_internal[4],
		 b->session_queries);
	return 0;
}

void iris_sc_import_put(struct iris_inst *inst)
{
	unsigned int i;

	for (i = 0; i < SC_IMPORT_COUNT; i++) {
		if (inst->sc_import_output2[i])
			dma_buf_put(inst->sc_import_output2[i]);
		inst->sc_import_output2[i] = NULL;
	}
}

int iris_sc_import_output2(struct iris_inst *inst, const struct iris_sc_import_output2 *req)
{
	struct dma_buf *dma[SC_IMPORT_COUNT] = {};
	unsigned int i, j;
	int ret = 0;

	if (!sc_test_import_output2 || !inst->core->sc8180x_reorder)
		return -ENOTTY;
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	mutex_lock(&inst->lock);
	if (inst->domain != DECODER || inst->sc_import_output2[0] ||
	    inst->sc_output2_export ||
	    inst->hfi_session_opened ||
	    vb2_is_busy(v4l2_m2m_get_src_vq(inst->m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) ||
	    inst->sc_format.codec != SC_NEXT_VP9 || inst->sc_format.bit_depth != 8 ||
	    inst->sc_format.width != 3840 || inst->sc_format.height != 2160 ||
	    inst->sc_format.capture_size != SC_IMPORT_BYTES) {
		ret = -EINVAL;
		goto out;
	}
	for (i = 0; i < SC_IMPORT_COUNT; i++) {
		dma[i] = dma_buf_get(req->fds[i]);
		if (IS_ERR(dma[i])) {
			ret = PTR_ERR(dma[i]);
			dma[i] = NULL;
			goto out;
		}
		if (dma[i]->size != SC_IMPORT_BYTES || strcmp(dma[i]->exp_name, "msm")) {
			ret = -EINVAL;
			goto out;
		}
		for (j = 0; j < i; j++) {
			if (dma[i] == dma[j]) {
				ret = -EINVAL;
				goto out;
			}
		}
	}
	memcpy(inst->sc_import_output2, dma, sizeof(dma));
	memset(dma, 0, sizeof(dma));
out:
	for (i = 0; i < SC_IMPORT_COUNT; i++)
		if (dma[i])
			dma_buf_put(dma[i]);
	mutex_unlock(&inst->lock);
	return ret;
}

#include "iris_sc8180x_output2_export.h"

static void sc_session_free_dma(struct sc8180x_boot *b, struct sc8180x_session *s)
{
	unsigned int i;
	/* A consumed command or a failed shutdown does not return DMA ownership. */
	if (!s || s->dma_owned)
		return;
	if (s->is_encoder)
		sc_enc_free_dma(b, s);

	if (s->frame_input)
		dma_free_coherent(b->core.dev, SC_FRAME_INPUT_SIZE, s->frame_input, s->frame_input_iova);
	s->frame_input = NULL;
	kvfree(s->frame_visible);
	s->frame_visible = NULL;
	s->frame_input_iova = 0;
	for (i = 0; i < ARRAY_SIZE(s->internal); i++) {
		if (s->internal[i].cpu)
			dma_free_coherent(b->core.dev, s->internal[i].size,
					  s->internal[i].cpu, s->internal[i].iova);
		s->internal[i].cpu = NULL;
		s->internal[i].iova = 0;
		s->internal[i].size = 0;
		s->internal[i].type = 0;
	}
	for (i = 0; i < ARRAY_SIZE(s->output); i++) {
		if (s->output[i].cpu)
			dma_free_coherent(b->core.dev, s->output[i].size,
					  s->output[i].cpu, s->output[i].iova);
		s->output[i].cpu = NULL;
		s->output[i].iova = 0;
		s->output[i].size = 0;
		s->output[i].type = 0;
	}
	for (i = 0; i < ARRAY_SIZE(s->pool); i++) {
		struct sc_pool_buffer *buf = &s->pool[i];

		if (buf->import) {
			if (buf->lease_token)
				dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
			dma_buf_vunmap_unlocked(buf->import, &buf->map);
			dma_buf_unmap_attachment_unlocked(buf->attachment, buf->sgt,
							  DMA_FROM_DEVICE);
			dma_buf_detach(buf->import, buf->attachment);
			dma_buf_put(buf->import);
		} else if (buf->output2_export) {
			dma_buf_put(buf->output2_export);
		} else if (buf->sgt) {
			dma_vunmap_noncontiguous(b->core.dev, buf->cpu);
			dma_free_noncontiguous(b->core.dev, PAGE_ALIGN(buf->size),
					       buf->sgt, DMA_FROM_DEVICE);
		} else if (buf->cpu) {
			dma_free_coherent(b->core.dev, buf->size, buf->cpu, buf->iova);
		}
		*buf = (struct sc_pool_buffer){};
	}
}

static int sc_session_internal(struct sc8180x_boot *b, struct sc8180x_session *s,
			       struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	static const u32 types[] = {
		HFI_BUFFER_INTERNAL_PERSIST,
		HFI_BUFFER_INTERNAL_PERSIST_1,
		HFI_BUFFER_INTERNAL_SCRATCH,
		HFI_BUFFER_INTERNAL_SCRATCH_1,
		HFI_BUFFER_INTERNAL_SCRATCH_2,
	};
	u32 sizes[5];
	u32 target_widx = 0;
	unsigned int i, last = 0;
	int ret = 0;

	if (!c->sc8180x_internal_buffers)
		return 0;
	if (!qhdr)
		return -EIO;
	memcpy(sizes, s->req_internal, sizeof(sizes));
	for (i = 0; i < ARRAY_SIZE(sizes); i++) {
		if (sizes[i] > sc_internal_limit(&s->format, types[i]))
			return -E2BIG;
		if (sizes[i])
			last = i;
	}
	if (s->dma_owned)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(s->internal); i++)
		if (s->internal[i].cpu)
			return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if (!sizes[i])
			continue;
		s->internal[i].type = types[i];
		s->internal[i].size = sizes[i];
		s->internal[i].cpu = dma_alloc_coherent(c->dev, sizes[i],
							&s->internal[i].iova, GFP_KERNEL);
		if (!s->internal[i].cpu || s->internal[i].iova > U32_MAX ||
		    !sc_next_dma_range(lower_32_bits(s->internal[i].iova), sizes[i],
				      sc_internal_limit(&s->format, types[i]))) {
			ret = -ENOMEM;
			goto out;
		}
	}
	WRITE_ONCE(s->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if (!sizes[i])
			continue;
		u32 pkt[9] = {
			36, 0x11002, inst->session_id, types[i], sizes[i], 0, sizes[i], 1,
			(u32)s->internal[i].iova
		};

		if (i == last)
			ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		else
			ret = iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
	}
	if (!ret)
		target_widx = READ_ONCE(qhdr->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	mutex_lock(&inst->lock);
	if (!ret)
		WRITE_ONCE(b->session_internals, b->session_internals + 1);
out:
	if (ret)
		sc_session_free_dma(b, s);
	dev_info(c->dev, "SC8180X session id=%u SET_BUFFERS internal ret=%d internals=%u\n",
		 inst->session_id, ret, b->session_internals);
	return ret;
}

static int sc_session_simple_cmd(struct sc8180x_boot *b, struct sc8180x_session *s,
				 struct iris_inst *inst, u32 cmd_type, u32 expected_reply,
				 const char *name)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {12, cmd_type, inst->session_id};
	int ret;

	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	reinit_completion(&inst->completion);
	reinit_completion(&s->cmd_done);
	WRITE_ONCE(s->cmd_reply_type, 0);
	WRITE_ONCE(s->cmd_reply_id, 0);
	WRITE_ONCE(s->cmd_reply_error, 0);
	WRITE_ONCE(s->cmd_expected, expected_reply);
	dev_info(c->dev, "SC8180X session id=%u %s BEGIN\n", inst->session_id, name);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&s->cmd_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(s->cmd_reply_type) != expected_reply ||
	    READ_ONCE(s->cmd_reply_id) != inst->session_id ||
	    READ_ONCE(s->cmd_reply_error))
		return -EPROTO;
	WRITE_ONCE(s->cmd_expected, 0);
	dev_info(c->dev, "SC8180X session id=%u %s END\n", inst->session_id, name);
	return 0;
}

static int sc_session_load(struct sc8180x_boot *b, struct sc8180x_session *s,
			   struct iris_inst *inst)
{
	if (!b->core.sc8180x_load_resources)
		return 0;
	return sc_session_simple_cmd(b, s, inst, 0x211001, HFI_MSG_SESSION_LOAD_RESOURCES,
				     "LOAD_RESOURCES");
}

static int sc_session_start(struct sc8180x_boot *b, struct sc8180x_session *s,
			    struct iris_inst *inst)
{
	if (!b->core.sc8180x_session_start)
		return 0;
	return sc_session_simple_cmd(b, s, inst, 0x211002, HFI_MSG_SESSION_START, "START");
}

static int sc_session_stop(struct sc8180x_boot *b, struct sc8180x_session *s,
			   struct iris_inst *inst)
{
	if (!b->core.sc8180x_session_stop)
		return 0;
	return sc_session_simple_cmd(b, s, inst, 0x211003, HFI_MSG_SESSION_STOP, "STOP");
}

static int sc_session_release(struct sc8180x_boot *b, struct sc8180x_session *s,
			      struct iris_inst *inst)
{
	if (!b->core.sc8180x_release_resources)
		return 0;
	return sc_session_simple_cmd(b, s, inst, 0x21100c, HFI_MSG_SESSION_RELEASE_RESOURCES,
				     "RELEASE_RESOURCES");
}

static int sc_session_frame_preload(struct sc8180x_boot *b, struct sc8180x_session *s,
				    struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *q = c->command_queue.qhdr;
	u32 packets[SC_FRAME_PRELOAD_WORDS], at, bytes, target_widx = 0;
	int ret = 0;

	if (!c->sc8180x_decode_test)
		return 0;
	BUILD_BUG_ON(sizeof(diag_h264_color) != SC_FRAME_CODED_SIZE);
	if (!q || s->dma_owned || s->frame_input || !s->req_min_output ||
	    s->req_min_output > SC_POOL_MAX ||
	    (!s->single_stream_ubwc && (!s->req_min_output2 || s->req_min_output2 > SC_POOL_MAX)))
		return -EPROTO;
	if (!s->frame_visible)
		s->frame_visible = kvzalloc(s->format.visible_size, GFP_KERNEL);
	if (!s->frame_visible)
		return -ENOMEM;
	s->frame_input = dma_alloc_coherent(c->dev, SC_FRAME_INPUT_SIZE,
					    &s->frame_input_iova, GFP_KERNEL);
	if (!s->frame_input || s->frame_input_iova < 0x25800000 ||
	    s->frame_input_iova > 0xdf000000 - SC_FRAME_INPUT_SIZE)
		return -ENOMEM;
	memset(s->frame_input, 0, SC_FRAME_INPUT_SIZE);
	s->frame_armed = s->frame_sequence_seen = s->frame_input_seen = s->frame_output_seen = false;
	s->frame_continued = s->frame_ack_seen = false;
	s->frame_session_inputs = 0;
	s->imported_frames = s->handed_off = s->handed_back = s->output2_peak_pending = 0;
	memset(&s->times, 0, sizeof(s->times));
	memset(&s->pipe, 0, sizeof(s->pipe));
	s->pipe_input_token = 0;
	s->output_generation_highwater = 0;
	s->eos_armed = s->eos_ebd_seen = s->eos_fbd_seen = false;
	s->frame_coded_bytes = SC_FRAME_CODED_SIZE;
	s->frame_picture = 1;
	s->frame_output_slot = SC_POOL_MAX;
	reinit_completion(&s->frame_sequence_done);
	reinit_completion(&s->frame_input_done);
	reinit_completion(&s->frame_output_done);
	{
		u32 total_words = SC_FRAME_PRELOAD_WORDS;

		if (s->single_stream_ubwc) {
			u32 up[29] = {
				24, 0x11001, inst->session_id, 1, 0x2002, 1,
				32, 0x11001, inst->session_id, 1, 0x201001, 1, 4, 4,
				32, 0x11001, inst->session_id, 1, 0x201001, 2, s->req_min_output, s->req_min_output,
				28, 0x11001, inst->session_id, 1, 0x20100c, 2, s->req_output,
			};
			memcpy(packets, up, sizeof(up));
			total_words = ARRAY_SIZE(up);
		} else {
			sc_frame_preload(packets, inst->session_id);
			packets[20] = packets[21] = s->req_min_output;
			packets[28] = packets[29] = s->req_min_output2;
			packets[36] = s->req_output;
			packets[43] = s->req_output2;
		}
		mutex_unlock(&inst->lock);
		mutex_lock(&c->lock);
		for (at = 0; at < total_words; at += bytes / 4) {
			bytes = packets[at];
			ret = at + bytes / 4 == total_words ?
				iris_hfi_queue_cmd_write_locked(c, packets + at, bytes) :
				iris_hfi_queue_cmd_enqueue_locked(c, packets + at, bytes);
			if (ret)
				break;
		}
		if (!ret)
			target_widx = READ_ONCE(q->write_idx);
		mutex_unlock(&c->lock);
	}
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (!ret)
		WRITE_ONCE(b->frame_preloads, b->frame_preloads + 1);
	return ret;
}

int iris_sc_v4l2_decode_buffer(struct iris_inst *inst, const void *input,
			       unsigned long input_size, void *capture, unsigned long capture_size)
{
	return -EOPNOTSUPP;
}

/* The firmware is given only one IOVA, even when physical pages are split. */
static bool sc_alloc_cached_output2(struct device *dev, struct sc_pool_buffer *buf)
{
	size_t size = PAGE_ALIGN(buf->size);
	struct sg_table *sgt;
	dma_addr_t addr;
	void *cpu;

	sgt = dma_alloc_noncontiguous(dev, size, DMA_FROM_DEVICE, GFP_KERNEL, 0);
	if (!sgt)
		return false;
	addr = sg_dma_address(sgt->sgl);
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < size ||
	    addr < 0x25800000 || addr > 0xdf000000 - size)
		goto free_sgt;
	cpu = dma_vmap_noncontiguous(dev, size, sgt);
	if (!cpu)
		goto free_sgt;

	/* Prepare for the first FILL_BUFFER. The CPU will only read OUTPUT2. */
	flush_kernel_vmap_range(cpu, size);
	dma_sync_sgtable_for_device(dev, sgt, DMA_FROM_DEVICE);
	buf->iova = addr;
	buf->cpu = cpu;
	buf->sgt = sgt;
	return true;

free_sgt:
	dma_free_noncontiguous(dev, size, sgt, DMA_FROM_DEVICE);
	return false;
}

/* As with vb2-dma-contig, adjacent DMA segments can cover one firmware IOVA. */
static int sc_map_imported_output2(struct device *dev, struct sc_pool_buffer *buf,
				   struct dma_buf *dma)
{
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
	struct scatterlist *sg;
	struct iosys_map map = {};
	dma_addr_t base;
	u32 span = 0;
	unsigned int i;
	int ret;

	att = dma_buf_attach(dma, dev);
	if (IS_ERR(att))
		return PTR_ERR(att);
	sgt = dma_buf_map_attachment_unlocked(att, DMA_FROM_DEVICE);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}
	base = sg_dma_address(sgt->sgl);
	if (!IS_ALIGNED(base, PAGE_SIZE) || base < 0x25800000 ||
	    base > 0xdf000000 - buf->size) {
		ret = -ERANGE;
		goto unmap;
	}
	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (!sg_dma_len(sg) || sg_dma_address(sg) != base + span)
			break;
		span += min_t(u32, sg_dma_len(sg), buf->size - span);
		if (span == buf->size)
			break;
	}
	if (span != buf->size) {
		ret = -ERANGE;
		goto unmap;
	}
	ret = dma_buf_vmap_unlocked(dma, &map);
	if (ret)
		goto unmap;
	if (iosys_map_is_null(&map) || map.is_iomem) {
		dma_buf_vunmap_unlocked(dma, &map);
		ret = -EOPNOTSUPP;
		goto unmap;
	}

	/* Hold an independent reference even if the test file closes on error. */
	get_dma_buf(dma);
	buf->import = dma;
	buf->attachment = att;
	buf->map = map;
	buf->sgt = sgt;
	buf->iova = base;
	buf->cpu = map.vaddr;

	/* MSM PRIME uses drm_gem_map_dma_buf(), which skips CPU cache sync.
	 * Apply DMA ownership transitions on the VPU attachment ourselves.
	 * The test never CPU-writes the imported backing.
	 */
	flush_kernel_vmap_range(buf->cpu, PAGE_ALIGN(buf->size));
	dma_sync_sgtable_for_device(dev, sgt, DMA_FROM_DEVICE);
	return 0;

unmap:
	dma_buf_unmap_attachment_unlocked(att, sgt, DMA_FROM_DEVICE);
detach:
	dma_buf_detach(dma, att);
	return ret;
}

static bool sc_handoff_layout(const struct sc_decode_format *f, bool export, bool ubwc)
{
	if (ubwc)
		return f->bit_depth == 8 &&
		       (f->codec == SC_NEXT_H264 || f->codec == SC_NEXT_HEVC ||
			f->codec == SC_NEXT_VP9 || f->codec == SC_NEXT_VP8);
	if (!export)
		return f->width == 3840 && f->height == 2160 &&
		       f->codec == SC_NEXT_VP9 && f->bit_depth == 8 &&
		       f->capture_size == SC_IMPORT_BYTES;
	if (f->bit_depth == 10)
		return f->codec == SC_NEXT_HEVC || f->codec == SC_NEXT_VP9;
	return f->bit_depth == 8 &&
	       (f->codec == SC_NEXT_H264 || f->codec == SC_NEXT_HEVC ||
		f->codec == SC_NEXT_VP9 || f->codec == SC_NEXT_VP8);
}

static int sc_session_fill_pool(struct sc8180x_boot *b, struct sc8180x_session *s,
				struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	u32 counts[2] = { s->req_min_output, s->req_min_output2 };
	u32 sizes[2] = { s->req_output, s->req_output2 };
	u32 stream, slot, index, sent = 0, total = counts[0] + counts[1], target_widx = 0;
	bool try_cached = sc_cached_output2 && c->sc8180x_reorder &&
			  s->format.codec == SC_NEXT_VP9 && s->format.bit_depth == 8 &&
			  sc_format_above_1080p(&s->format);
	bool try_import = inst->sc_import_output2[0] != NULL;
	bool try_export = inst->sc_output2_export;
	bool ubwc = s->single_stream_ubwc;
	u32 nstreams = ubwc ? 1u : 2u;
	unsigned int cached = 0;
	int ret = 0;

	if (ubwc) {
		counts[1] = 0;
		sizes[1] = 0;
		total = counts[0];
	}
	/* Imported VP9 pools have a fixed ioctl layout. Exported pools
	 * use the firmware count and reserve one slot for drain. */
	if (try_import && (ubwc || s->format.codec != SC_NEXT_VP9 || counts[1] != SC_IMPORT_COUNT))
		return -EOPNOTSUPP;
	if ((try_import || try_export) &&
	    ((ubwc ? counts[0] : counts[1]) < 2 ||
	     !sc_handoff_layout(&s->format, try_export, ubwc) ||
	     (try_import && sizes[1] != s->format.capture_size)))
		return -EOPNOTSUPP;
	if (!sizes[0] || sizes[0] > SC_NEXT_MAX_ALLOCATION ||
	    (!ubwc && (sizes[1] < sc_format_linear_bytes(&s->format) || sizes[1] > SC_NEXT_MAX_ALLOCATION)))
		return -EPROTO;
	if (!qhdr || !counts[0] || counts[0] > SC_POOL_MAX ||
	    (!ubwc && (!counts[1] || counts[1] > SC_POOL_MAX)))
		return -EPROTO;
	s->pool_count[0] = s->pool_count[1] = 0;
	s->pool_seen[0] = s->pool_seen[1] = 0;
	s->pool_user_mask = 0;
	for (stream = 0; stream < nstreams; stream++) {
		s->pool_count[stream] = counts[stream];
		s->pool_seen[stream] = 0;
		for (slot = 0; slot < counts[stream]; slot++) {
			struct sc_pool_buffer *buf = &s->pool[stream * SC_POOL_MAX + slot];

			if (stream || ubwc)
				s->pool_output_tag[slot] = slot;
			if (buf->cpu)
				return -EBUSY;
			buf->size = sizes[stream];
			if (stream && try_import) {
				ret = sc_map_imported_output2(c->dev, buf, inst->sc_import_output2[slot]);
				if (ret) {
					dev_err(c->dev, "SC8180X import OUTPUT2 slot=%u ret=%d\n",
						slot, ret);
					return ret;
				}
				continue;
			}
			if ((stream || ubwc || (READ_ONCE(sc_test_ubwc_probe) && s->format.bit_depth == 8)) &&
			    try_export) {
				ret = sc_export_output2_alloc(c->dev, buf);
				if (ret)
					return ret;
				continue;
			}
			if (stream && try_cached && sc_alloc_cached_output2(c->dev, buf)) {
				cached++;
				continue;
			}
			buf->cpu = dma_alloc_coherent(c->dev, buf->size, &buf->iova, GFP_KERNEL);
			if (!buf->cpu || buf->iova < 0x25800000 ||
			    buf->iova > 0xdf000000 - buf->size)
				return -ENOMEM; /* Retain all allocations on uncertain failure. */
		}
	}
	if (ubwc)
		dev_info(c->dev, "SC8180X single-stream UBWC sid=%u buffers=%u size=%u\n",
			 inst->session_id, counts[0], sizes[0]);
	else if (try_import)
		dev_info(c->dev, "SC8180X imported OUTPUT2 sid=%u buffers=%u/%u\n",
			 inst->session_id, counts[1], counts[1]);
	else if (try_export)
		dev_info(c->dev, "SC8180X exported OUTPUT2 sid=%u buffers=%u/%u\n",
			 inst->session_id, counts[1], counts[1]);
	else if (try_cached)
		dev_info(c->dev, "SC8180X cached OUTPUT2 sid=%u buffers=%u/%u\n",
			 inst->session_id, cached, counts[1]);
	WRITE_ONCE(s->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (stream = 0; stream < nstreams && !ret; stream++) {
		for (slot = 0; slot < counts[stream]; slot++) {
			u32 p[11] = {44, 0x211005, inst->session_id, stream, 0, sizes[stream], 0,
				      slot + ((stream || ubwc) ? 0 : 32), 0, 0, 0};
			index = stream * SC_POOL_MAX + slot;
			p[8] = lower_32_bits(s->pool[index].iova);
			ret = sent + 1 == total ? iris_hfi_queue_cmd_write_locked(c, p, sizeof(p)) :
				iris_hfi_queue_cmd_enqueue_locked(c, p, sizeof(p));
			if (ret)
				break;
			sent++;
			b->pool_submitted++;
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
		WRITE_ONCE(b->session_fills, b->session_fills + 1);
	dev_info(c->dev, "SC8180X pool FILL id=%u counts=%u/%u sent=%u ret=%d\n",
		 inst->session_id, counts[0], counts[1], sent, ret);
	return ret;
}

static int sc_session_fill(struct sc8180x_boot *b, struct sc8180x_session *s,
			   struct iris_inst *inst)
{
	struct iris_core *c = &b->core;

	if (!c->sc8180x_fill_buffers)
		return 0;
	if (c->sc8180x_fill_pool)
		return sc_session_fill_pool(b, s, inst);
	return -EOPNOTSUPP;
}

static void sc_set_uhd_bw(struct sc8180x_boot *b, u32 kbps, bool peak)
{
	u32 avg = kbps ? min(kbps, 8000000u) : 200000u;
	u32 pk = (kbps && peak) ? avg : 0;
	bool high = kbps != 0;
	int ret;

	if (sc_test_perf_profile != 4 || (!high && !b->uhd_bw_active))
		return;
	if (b->uhd_bw_active == high && b->cur_bw_avg == avg && b->cur_bw_peak == pk)
		return;
	ret = icc_set_bw(b->icc[1], avg, pk);
	if (ret) {
		dev_warn(b->core.dev, "video-mem vote %u/%u kB/s failed: %d\n", avg, pk, ret);
		return;
	}
	b->uhd_bw_active = high;
	b->cur_bw_avg = avg;
	b->cur_bw_peak = pk;
	dev_info(b->core.dev, "video-mem session vote %u/%u kB/s\n", avg, pk);
}

static void sc_set_vpu_opp(struct sc8180x_boot *b, unsigned long target_rate,
			   u32 target_corner, const char *reason)
{
	struct device *dev = b->core.dev;
	unsigned long core_hz, codec_hz;
	int ret;

	if (!b->pd[0] || !b->clk[4] || !b->max_rate)
		return;
	if (target_rate > b->max_rate) {
		target_rate = b->max_rate;
		target_corner = b->max_corner;
	}
	if (target_rate == b->cur_rate && target_corner == b->cur_corner)
		return;

	if (target_rate > b->cur_rate) {
		/* Raise voltage corner before raising clock frequency. */
		ret = dev_pm_genpd_set_performance_state(b->pd[0], target_corner);
		if (ret) {
			dev_warn(dev, "SC8180X DVFS %s raise mmcx=%u failed: %d\n",
				 reason, target_corner, ret);
			return;
		}
		ret = clk_set_rate(b->clk[4], target_rate);
		if (ret) {
			dev_warn(dev, "SC8180X DVFS %s raise clk=%lu failed: %d\n",
				 reason, target_rate, ret);
			dev_pm_genpd_set_performance_state(b->pd[0], b->cur_corner);
			return;
		}
	} else {
		/* Lower clock frequency before lowering voltage corner. */
		ret = clk_set_rate(b->clk[4], target_rate);
		if (ret) {
			dev_warn(dev, "SC8180X DVFS %s lower clk=%lu failed: %d\n",
				 reason, target_rate, ret);
			return;
		}
		ret = dev_pm_genpd_set_performance_state(b->pd[0], target_corner);
		if (ret) {
			dev_warn(dev, "SC8180X DVFS %s lower mmcx=%u failed: %d\n",
				 reason, target_corner, ret);
			WRITE_ONCE(b->cur_rate, target_rate);
			return;
		}
	}

	WRITE_ONCE(b->cur_rate, target_rate);
	WRITE_ONCE(b->cur_corner, target_corner);
	WRITE_ONCE(b->dvfs_transitions, b->dvfs_transitions + 1);
	core_hz = clk_get_rate(b->clk[4]);
	codec_hz = clk_get_rate(b->clk[5]);
	if (abs_diff(core_hz, target_rate) > SC_CLOCK_READBACK_TOLERANCE_HZ ||
	    abs_diff(codec_hz, target_rate) > SC_CLOCK_READBACK_TOLERANCE_HZ)
		dev_warn(dev, "SC8180X DVFS %s readback drift target=%lu core_hz=%lu codec_hz=%lu\n",
			 reason, target_rate, core_hz, codec_hz);
	dev_info(dev, "SC8180X DVFS %s core_hz=%lu codec_hz=%lu mmcx=%u transitions=%u\n",
		 reason, core_hz, codec_hz, target_corner, b->dvfs_transitions);
}

static void sc_set_idle_opp(struct sc8180x_boot *b, const char *reason)
{
	if (!READ_ONCE(sc_dynamic_freq))
		return;
	if (!(b->opp_valid_mask & BIT(0)))
		return;
	sc_set_vpu_opp(b, sc_opp_levels[0].rate, sc_opp_levels[0].corner, reason);
}

static void sc_select_session_perf(const struct sc8180x_boot *b,
				   const struct sc_decode_format *f,
				   bool single_stream_ubwc,
				   unsigned long *rate, u32 *corner,
				   u32 *bw_kbps, bool *bw_peak)
{
	u32 uhd_kbps = READ_ONCE(sc_uhd_bw_kbps);
	u64 pixels = (u64)f->width * f->height;
	bool tenbit = f->bit_depth == 10;
	unsigned int idx;

	*rate = b->max_rate;
	*corner = b->max_corner;
	*bw_kbps = 0;
	*bw_peak = false;

	if (!READ_ONCE(sc_dynamic_freq)) {
		if (uhd_kbps && sc_format_above_1080p(f)) {
			*bw_kbps = uhd_kbps;
			*bw_peak = true;
		} else if (single_stream_ubwc && uhd_kbps) {
			*bw_kbps = min(uhd_kbps, 1200000u);
			*bw_peak = true;
		} else if (READ_ONCE(sc_uhd_vp9_bw) &&
			   f->codec == SC_NEXT_VP9 && f->bit_depth == 8 &&
			   f->width == 3840 && f->height == 2160) {
			*bw_kbps = 600000;
		}
		return;
	}

	if (pixels <= 1280ULL * 736ULL && !tenbit) {
		idx = 0;
		if (uhd_kbps) {
			*bw_kbps = min(uhd_kbps, 600000u);
			*bw_peak = true;
		}
	} else if (pixels <= 1920ULL * 1088ULL && !tenbit) {
		idx = 1;
		if (uhd_kbps) {
			*bw_kbps = min(uhd_kbps, 1200000u);
			*bw_peak = true;
		}
	} else if (pixels <= 1920ULL * 1088ULL && tenbit) {
		idx = 2;
		if (uhd_kbps) {
			*bw_kbps = min(uhd_kbps, 1600000u);
			*bw_peak = true;
		}
	} else if (pixels <= 2560ULL * 1440ULL && !tenbit) {
		idx = 3;
		if (uhd_kbps) {
			*bw_kbps = min(uhd_kbps, 2400000u);
			*bw_peak = true;
		}
	} else {
		idx = 4;
		if (uhd_kbps) {
			*bw_kbps = uhd_kbps;
			*bw_peak = true;
		} else if (READ_ONCE(sc_uhd_vp9_bw) &&
			   f->codec == SC_NEXT_VP9 && f->bit_depth == 8 &&
			   f->width == 3840 && f->height == 2160) {
			*bw_kbps = 600000;
		}
	}

	while (idx < ARRAY_SIZE(sc_opp_levels) && !(b->opp_valid_mask & BIT(idx)))
		idx++;
	if (idx < ARRAY_SIZE(sc_opp_levels) && sc_opp_levels[idx].rate <= b->max_rate) {
		*rate = sc_opp_levels[idx].rate;
		*corner = sc_opp_levels[idx].corner;
	}
}

static void sc_recalc_perf(struct sc8180x_boot *b, const char *reason)
{
	unsigned long max_rate = 0, target_rate = b->max_rate;
	u32 max_corner = 0, target_corner = b->max_corner;
	u64 total_px = 0;
	u32 total_bw = 0;
	bool any_peak = false;
	unsigned int i, active = 0;

	lockdep_assert_held(&b->session_lock);
	for (i = 0; i < SC_MAX_SESSIONS; i++) {
		struct sc8180x_session *s = b->active_sessions[i];
		unsigned long sr;
		u32 sc, sbw;
		bool speak;
		u64 spx;

		if (!s)
			continue;
		active++;
		spx = (u64)s->format.width * s->format.height;
		if (s->is_encoder) {
			u32 efps = max(READ_ONCE(s->enc_fps), 30u);

			spx = div_u64(spx * efps, 60u);
			spx = (spx * 3ULL) / 2ULL;
		} else if (s->format.bit_depth == 10) {
			spx = (spx * 3ULL) / 2ULL;
		}
		total_px += spx;
		sc_select_session_perf(b, &s->format, s->single_stream_ubwc,
				       &sr, &sc, &sbw, &speak);
		if (s->is_encoder && READ_ONCE(s->enc_fps) >= 50u) {
			u32 uhd_kbps = READ_ONCE(sc_uhd_bw_kbps);

			if (spx > 2560ULL * 1440ULL) {
				sbw = max(uhd_kbps, 6400000u);
				speak = true;
			} else if (spx > 1920ULL * 1088ULL && uhd_kbps) {
				sbw = max(sbw, min(uhd_kbps, 2400000u));
				speak = true;
			}
		}
		if (sr > max_rate) {
			max_rate = sr;
			max_corner = sc;
		}
		if (total_bw <= 8000000u - sbw)
			total_bw += sbw;
		else
			total_bw = 8000000u;
		any_peak |= speak;
	}
	if (!active) {
		sc_set_uhd_bw(b, 0, false);
		sc_set_idle_opp(b, reason);
		return;
	}
	if (READ_ONCE(sc_dynamic_freq)) {
		unsigned int idx;

		if (total_px <= 1280ULL * 736ULL)
			idx = 0;
		else if (total_px <= 1920ULL * 1088ULL)
			idx = 1;
		else if (total_px <= (1920ULL * 1088ULL * 3ULL) / 2ULL)
			idx = 2;
		else if (total_px <= 2560ULL * 1440ULL)
			idx = 3;
		else
			idx = 4;
		while (idx < ARRAY_SIZE(sc_opp_levels) && !(b->opp_valid_mask & BIT(idx)))
			idx++;
		if (idx < ARRAY_SIZE(sc_opp_levels) && sc_opp_levels[idx].rate <= b->max_rate) {
			target_rate = sc_opp_levels[idx].rate;
			target_corner = sc_opp_levels[idx].corner;
		}
		if (max_rate > target_rate) {
			target_rate = max_rate;
			target_corner = max_corner;
		}
	}
	sc_set_vpu_opp(b, target_rate, target_corner, reason);
	sc_set_uhd_bw(b, total_bw, any_peak);
}

#define SC_DMA_SYNC_WORKERS 4

struct sc_dma_sync_slice {
	struct work_struct work;
	struct device *dev;
	struct scatterlist *sgl;
	unsigned int nents;
	enum dma_data_direction dir;
	bool for_cpu;
	struct completion done;
};

static void sc_dma_sync_slice_work(struct work_struct *work)
{
	struct sc_dma_sync_slice *s = container_of(work, struct sc_dma_sync_slice, work);

	if (s->for_cpu)
		dma_sync_sg_for_cpu(s->dev, s->sgl, s->nents, s->dir);
	else
		dma_sync_sg_for_device(s->dev, s->sgl, s->nents, s->dir);
	complete(&s->done);
}

static void sc_dma_sync_sgtable(struct device *dev, struct sg_table *sgt,
				size_t bytes, enum dma_data_direction dir, bool for_cpu)
{
	struct sc_dma_sync_slice slices[SC_DMA_SYNC_WORKERS];
	struct scatterlist *sg;
	unsigned int total = sgt->orig_nents;
	unsigned int active = 0, used = 0, i;
	size_t target;

	if (!READ_ONCE(sc_parallel_dma_sync) || bytes < SZ_4M ||
	    total < SC_DMA_SYNC_WORKERS || num_online_cpus() < 2) {
		if (for_cpu)
			dma_sync_sgtable_for_cpu(dev, sgt, dir);
		else
			dma_sync_sgtable_for_device(dev, sgt, dir);
		return;
	}

	target = bytes / SC_DMA_SYNC_WORKERS;
	sg = sgt->sgl;
	for (i = 0; i < SC_DMA_SYNC_WORKERS && sg && used < total; i++) {
		unsigned int count = 0;
		size_t acc = 0;

		slices[active].dev = dev;
		slices[active].sgl = sg;
		slices[active].dir = dir;
		slices[active].for_cpu = for_cpu;
		if (i == SC_DMA_SYNC_WORKERS - 1) {
			count = total - used;
			used = total;
			sg = NULL;
		} else {
			while (sg && used < total && (count == 0 || acc < target)) {
				acc += sg->length;
				sg = sg_next(sg);
				count++;
				used++;
			}
		}
		slices[active].nents = count;
		if (active > 0) {
			INIT_WORK(&slices[active].work, sc_dma_sync_slice_work);
			init_completion(&slices[active].done);
		}
		active++;
	}
	for (i = 1; i < active; i++)
		queue_work(system_unbound_wq, &slices[i].work);
	if (active > 0) {
		if (for_cpu)
			dma_sync_sg_for_cpu(dev, slices[0].sgl, slices[0].nents, dir);
		else
			dma_sync_sg_for_device(dev, slices[0].sgl, slices[0].nents, dir);
	}
	for (i = 1; i < active; i++)
		wait_for_completion(&slices[i].done);
}

static u64 sc_session_calc_iova(const struct sc8180x_session *s)
{
	u64 total = SC_FRAME_INPUT_SIZE;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s->req_internal); i++)
		total += s->req_internal[i];
	total += (u64)s->req_min_output * s->req_output;
	if (!s->single_stream_ubwc)
		total += (u64)s->req_min_output2 * s->req_output2;
	return total;
}

static void sc_session_unregister_locked(struct sc8180x_boot *b, struct sc8180x_session *s)
{
	unsigned long flags;
	unsigned int i;
	struct iris_inst *fallback = NULL;

	lockdep_assert_held(&b->session_lock);
	spin_lock_irqsave(&b->sessions_lock, flags);
	for (i = 0; i < SC_MAX_SESSIONS; i++) {
		if (b->active_sessions[i] == s) {
			b->active_sessions[i] = NULL;
			if (b->active_session_count)
				b->active_session_count--;
		} else if (b->active_sessions[i] && !fallback) {
			fallback = b->active_sessions[i]->inst;
		}
	}
	WRITE_ONCE(b->active_session, fallback);
	WRITE_ONCE(b->session_owner_id, fallback ? fallback->session_id : 0);
	spin_unlock_irqrestore(&b->sessions_lock, flags);
}

#include "iris_sc8180x_enc_core.h"

/* V4L2 owns these instances; up to SC_MAX_SESSIONS concurrent firmware sessions
 * may be active. Each session owns its own mutex, pipe_lock, and DMA pools.
 */
int iris_sc_v4l2_session_open(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s;
	unsigned long flags;
	unsigned int slot;
	int ret = 0;

	if (inst->domain == ENCODER)
		return 0;

	if (!b->v4l2_mode || !iris_sc_boot_ready(inst->core))
		return -EIO;
	if (inst->hfi_session_opened)
		return 0;
	if (inst->sc_session)
		return -EBUSY;
	if (!(b->decode_codecs & inst->sc_format.codec))
		return -EOPNOTSUPP;

	mutex_unlock(&inst->lock);
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s) {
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

	mutex_lock(&s->lock);
	mutex_lock(&inst->lock);
	if (!b->v4l2_mode || !iris_sc_boot_ready(inst->core)) {
		ret = -EIO;
		goto err_free;
	}
	if (inst->hfi_session_opened) {
		mutex_unlock(&s->lock);
		kfree(s);
		return 0;
	}
	if (inst->sc_session) {
		ret = -EBUSY;
		goto err_free;
	}
	if (!(b->decode_codecs & inst->sc_format.codec)) {
		ret = -EOPNOTSUPP;
		goto err_free;
	}

	s->sid = inst->session_id;
	s->format = inst->sc_format;
	s->single_stream_ubwc = inst->sc_ubwc_output && inst->sc_format.bit_depth == 8;
	inst->sc_hfi_format = s->format;

	mutex_lock(&b->session_lock);
	spin_lock_irqsave(&b->sessions_lock, flags);
	for (slot = 0; slot < SC_MAX_SESSIONS; slot++) {
		if (!b->active_sessions[slot]) {
			b->active_sessions[slot] = s;
			b->active_session_count++;
			break;
		}
	}
	if (slot < SC_MAX_SESSIONS) {
		WRITE_ONCE(b->active_session, inst);
		WRITE_ONCE(b->session_owner_id, inst->session_id);
		b->format = s->format;
		inst->core->sc_format = s->format;
		b->single_stream_ubwc = s->single_stream_ubwc;
	}
	spin_unlock_irqrestore(&b->sessions_lock, flags);
	if (slot >= SC_MAX_SESSIONS) {
		mutex_unlock(&b->session_lock);
		ret = -EBUSY;
		goto err_free;
	}
	WRITE_ONCE(inst->sc_session, s);
	sc_recalc_perf(b, "session-open");
	mutex_unlock(&b->session_lock);

	mutex_unlock(&inst->lock);
	mutex_lock(&b->session_lock);
	ret = sc_sys_set_ubwc_config(b, s, inst);
	mutex_unlock(&b->session_lock);
	mutex_lock(&inst->lock);

	if (!ret)
		ret = sc_session_command(b, s, inst, true);
	if (!ret)
		ret = sc_session_config(b, s, inst);
	if (!ret)
		ret = sc_session_query(b, s, inst);
	if (!ret) {
		u64 need = sc_session_calc_iova(s);

		mutex_lock(&b->session_lock);
		if (b->total_iova_bytes + need > SC_TOTAL_IOVA_BUDGET) {
			ret = -ENOMEM;
			dev_warn(b->core.dev,
				 "SC8180X IOVA budget exceeded sid=%u need=%llu used=%llu limit=%llu\n",
				 inst->session_id, need, b->total_iova_bytes, SC_TOTAL_IOVA_BUDGET);
		} else {
			s->iova_bytes = need;
			b->total_iova_bytes += need;
		}
		mutex_unlock(&b->session_lock);
	}
	if (!ret)
		ret = sc_session_frame_preload(b, s, inst);
	if (!ret)
		ret = sc_session_internal(b, s, inst);
	if (!ret)
		ret = sc_session_load(b, s, inst);
	if (!ret)
		ret = sc_session_start(b, s, inst);
	if (!ret)
		ret = sc_session_fill(b, s, inst);

	WRITE_ONCE(b->session_result, ret);
	if (ret) {
		if (!inst->hfi_session_opened && !s->dma_owned) {
			mutex_lock(&b->session_lock);
			sc_session_unregister_locked(b, s);
			b->total_iova_bytes -= min(b->total_iova_bytes, s->iova_bytes);
			s->iova_bytes = 0;
			sc_recalc_perf(b, "open-err");
			mutex_unlock(&b->session_lock);
			sc_session_free_dma(b, s);
			WRITE_ONCE(inst->sc_session, NULL);
			goto err_free;
		}
		sc_session_fault(b, s, ret);
	}
	mutex_unlock(&s->lock);
	return ret;

err_free:
	mutex_unlock(&s->lock);
	kfree(s);
	return ret;
}

static void sc_log_decode_times(struct sc8180x_boot *b, struct sc8180x_session *s,
				struct iris_inst *inst, int ret)
{
	const struct sc_decode_times *t = &s->times;

	dev_info(b->core.dev,
		 "SC8180X decode timing sid=%u codec=%#x %ux%u ret=%d "
		 "first_input_ns=%llu input=%u input_ns=%llu input_max_ns=%llu "
		 "capture=%u copy_ns=%llu copy_max_ns=%llu "
		 "recycle=%u recycle_ns=%llu recycle_max_ns=%llu\n",
		 inst->session_id, s->format.codec, s->format.width,
		 s->format.height, ret, t->first_input.ns, t->input.count,
		 t->input.ns, t->input.max_ns, t->copy.count, t->copy.ns,
		 t->copy.max_ns, t->recycle.count, t->recycle.ns,
		 t->recycle.max_ns);
	if (t->sync_cpu.count || t->sync_dev.count)
		dev_info(b->core.dev,
			 "SC8180X OUTPUT2 sync timing sid=%u cpu=%u cpu_ns=%llu cpu_max_ns=%llu "
			 "dev=%u dev_ns=%llu dev_max_ns=%llu\n",
			 inst->session_id, t->sync_cpu.count, t->sync_cpu.ns, t->sync_cpu.max_ns,
			 t->sync_dev.count, t->sync_dev.ns, t->sync_dev.max_ns);
}

int iris_sc_v4l2_session_close(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = inst->sc_session;
	int ret = 0;

	if (!s || !inst->hfi_session_opened)
		return 0;
	mutex_unlock(&inst->lock);
	down_write(&inst->sc_handoff_rwsem);
	mutex_lock(&s->lock);
	mutex_lock(&inst->lock);
	if (inst->sc_session != s || !inst->hfi_session_opened)
		goto out;
	/* File release after failed setup must retain the first failure. */
	if (READ_ONCE(s->failed) || READ_ONCE(b->irq_error)) {
		ret = READ_ONCE(s->result);
		if (!ret)
			ret = READ_ONCE(b->irq_error) ? READ_ONCE(b->irq_error) : -EIO;
		if (sc_decode_timing)
			sc_log_decode_times(b, s, inst, ret);
		goto out;
	}
	if (!iris_sc_boot_ready(inst->core)) {
		ret = -EIO;
	} else if (s->is_encoder) {
		ret = sc_enc_session_close_locked(b, s, inst);
	} else {
		ret = sc_session_stop(b, s, inst);
		if (!ret)
			ret = sc_session_release(b, s, inst);
		if (!ret)
			ret = sc_session_command(b, s, inst, false);
		if (!ret) {
			u32 exp0 = s->pool_count[0] ? BIT(s->pool_count[0]) - 1 : 0;
			u32 exp1 = s->pool_count[1] ? BIT(s->pool_count[1]) - 1 : 0;

			/* END is the ownership boundary, independent of pool audit success. */
			s->dma_release_ready = true;
			if (inst->core->sc8180x_fill_pool &&
			    (s->pool_seen[0] != exp0 || s->pool_seen[1] != exp1)) {
				ret = -EPROTO;
			} else {
				WRITE_ONCE(b->session_rounds, b->session_rounds + 1);
				if (inst->core->sc8180x_fill_pool)
					WRITE_ONCE(b->pool_cycles, b->pool_cycles + 1);
			}
		}
		if (s->format.codec == SC_NEXT_VP9 && s->format.width == 3840 &&
		    s->format.height == 2160)
			dev_info(b->core.dev, "4K VP9 paired copies=%u before_ebd=%u\n",
				 s->times.paired, s->times.started_before_ebd);
		if (sc_decode_timing)
			sc_log_decode_times(b, s, inst, ret);
		if (inst->sc_import_output2[0])
			dev_info(b->core.dev, "SC8180X imported OUTPUT2 sid=%u frames=%u ret=%d\n",
				 inst->session_id, s->imported_frames, ret);
		if (inst->sc_output2_handoff)
			dev_info(b->core.dev,
				 "SC8180X OUTPUT2 handoff sid=%u delivered=%u returned=%u ret=%d\n",
				 inst->session_id, s->handed_off, s->handed_back, ret);
		if (sc_test_output2_backpressure && inst->sc_output2_export) {
			u32 pcnt = s->pool_count[s->single_stream_ubwc ? 0 : 1];
			dev_info(b->core.dev,
				 "SC8180X OUTPUT2 backpressure sid=%u peak_pending=%u limit=%u\n",
				 inst->session_id, s->output2_peak_pending, pcnt ? pcnt - 1 : 0);
		}
	}
	WRITE_ONCE(b->session_result, ret);
	if (ret)
		sc_session_fault(b, s, ret);
out:
	mutex_unlock(&s->lock);
	up_write(&inst->sc_handoff_rwsem);
	return ret;
}

void iris_sc_v4l2_session_detach(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s;
	bool can_free;

	/* Caller has ended the firmware session or removed a closing instance,
	 * and released inst->lock. Wait for a handler that already found it.
	 */
	down_write(&inst->sc_handoff_rwsem);
	s = inst->sc_session;
	if (!s) {
		up_write(&inst->sc_handoff_rwsem);
		return;
	}
	mutex_lock(&s->lock);
	mutex_lock(&b->session_lock);
	sc_session_unregister_locked(b, s);
	sc_recalc_perf(b, "idle");
	mutex_unlock(&b->session_lock);
	if (atomic_read_acquire(&b->state) == 2 && b->irq > 0)
		synchronize_irq(b->irq);
	can_free = s->dma_release_ready || !s->dma_owned;
	if (can_free) {
		s->dma_owned = false;
		sc_session_free_dma(b, s);
		mutex_lock(&b->session_lock);
		b->total_iova_bytes -= min(b->total_iova_bytes, s->iova_bytes);
		s->iova_bytes = 0;
		mutex_unlock(&b->session_lock);
		s->dma_release_ready = false;
	}
	WRITE_ONCE(inst->sc_session, NULL);
	WRITE_ONCE(b->session_detaches, b->session_detaches + 1);
	mutex_unlock(&s->lock);
	up_write(&inst->sc_handoff_rwsem);
	if (can_free)
		kfree(s);
}

int iris_sc_v4l2_resume(struct iris_inst *inst)
{
	return -EOPNOTSUPP;
}

int iris_sc_v4l2_drain(struct iris_inst *inst)
{
	return -EOPNOTSUPP;
}

/* Async ownership is split: one reusable ETB allocation waits only for EBD;
 * each returned OUTPUT2 remains host-owned until CAPTURE copies it and FILL
 * publishes a new generation. IRQ callbacks never touch a vb2 pointer.
 */
void iris_sc_async_fault(struct iris_inst *inst, int error)
{
	struct sc8180x_boot *b;
	struct sc8180x_session *s;

	if (!inst || !inst->core->sc8180x_reorder || error >= 0)
		return;
	b = container_of(inst->core, struct sc8180x_boot, core);
	s = READ_ONCE(inst->sc_session);
	if (s)
		sc_session_fault(b, s, error);
	else
		iris_sc_async_wake(inst);
}

void iris_sc_async_progress(struct iris_inst *inst, struct sc_async_progress *out)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;

	memset(out, 0, sizeof(*out));
	if (!s) {
		out->error = READ_ONCE(b->irq_error);
		return;
	}
	spin_lock_irqsave(&s->pipe_lock, flags);
	out->submitted = s->pipe.submitted;
	out->acked = s->pipe.acked;
	out->received = s->pipe.received;
	out->delivered = s->pipe.delivered;
	out->active = s->pipe.active;
	out->queued = s->pipe.queued;
	out->eos_sent = s->pipe.eos_sent;
	out->last_ready = sc_pipe_last_ready(&s->pipe);
	out->eos_replied = s->pipe.eos_ack && s->pipe.eos_marker;
	if (s->single_stream_ubwc) {
		u32 pcnt = READ_ONCE(s->pool_count[0]);
		u32 held = hweight32(READ_ONCE(s->pool_seen[0]));
		u32 user_held = hweight32(READ_ONCE(s->pool_user_mask));
		u32 in_fw = pcnt > held ? pcnt - held : 0;
		u32 inflight = (u32)(s->pipe.submitted - s->pipe.received);

		out->output2_input_paused = sc_test_output2_backpressure &&
			user_held > 0 && in_fw <= inflight + 1;
	} else {
		out->output2_input_paused = sc_test_output2_backpressure &&
			READ_ONCE(inst->sc_output2_export) &&
			!sc_pipe_output2_has_room(&s->pipe, READ_ONCE(s->handed_back),
						  READ_ONCE(s->pool_count[1]));
	}
	/* The sole submitter owns one input DMA buffer. Only pair a completed
	 * output with a new input when the previous input is acknowledged and
	 * enough firmware slots remain to make progress without this output. */
	out->pair_ready = READ_ONCE(sc_uhd_overlap) && !inst->sc_output2_handoff &&
		!s->drc_pending &&
		s->format.codec == SC_NEXT_VP9 && s->format.bit_depth == 8 &&
		s->format.width == 3840 && s->format.height == 2160 &&
		s->pipe.queued && s->pipe.submitted == s->pipe.acked &&
		s->pipe.submitted - s->pipe.delivered + 1 < s->pool_count[1];
	out->drc_pending = s->drc_pending;
	out->drc_wait_capture = s->drc_wait_capture;
	out->error = s->pipe.error;
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	out->sequence = READ_ONCE(s->frame_sequence_seen);
	if (READ_ONCE(b->irq_error))
		out->error = READ_ONCE(b->irq_error);
}

static int sc_async_publish_output_locked(struct sc8180x_boot *b, struct sc8180x_session *s,
					  u32 slot, u32 tag)
{
	u32 stream = s->single_stream_ubwc ? 0u : 1u;
	u32 index = (stream ? SC_POOL_MAX : 0u) + slot;
	u32 size = stream ? s->req_output2 : s->req_output;
	u32 packet[] = {44, 0x211005, s->sid, stream, 0, size, 0, tag,
			lower_32_bits(s->pool[index].iova), 0, 0};
	int ret = iris_hfi_queue_cmd_write_locked(&b->core, packet, sizeof(packet));

	if (!ret) {
		b->pool_submitted++;
		b->pool_requeues++;
	}
	return ret;
}

/* Both the threaded IRQ and process workers synchronize slot ownership under
 * s->pipe_lock, and hold core.lock when publishing a new FILL_BUFFER.
 */
static int sc_async_requeue_hidden(struct sc8180x_boot *b, struct sc8180x_session *s, u32 slot)
{
	u32 stream = s->single_stream_ubwc ? 0u : 1u;
	unsigned long flags;
	u32 tag = 0;
	bool publish = false;
	int ret = 0;

	mutex_lock(&b->core.lock);
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_STOP ||
	    READ_ONCE(s->cmd_expected) == HFI_MSG_SESSION_FLUSH ||
	    READ_ONCE(s->drc_pending)) {
		s->pool_seen[stream] |= BIT(slot);
	} else {
		ret = sc_pool_next_tag(s->pool_output_tag[slot], SC_POOL_MODE(&b->core), &tag);
		if (!ret) {
			WRITE_ONCE(s->pool_output_tag[slot], tag);
			s->pool_seen[stream] &= ~BIT(slot);
			if (tag / 32u > s->output_generation_highwater)
				s->output_generation_highwater = tag / 32u;
			if (tag / 32u > b->output_generation_highwater)
				b->output_generation_highwater = tag / 32u;
			publish = true;
		}
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (publish)
		ret = sc_async_publish_output_locked(b, s, slot, tag);
	mutex_unlock(&b->core.lock);
	return ret;
}

#include "iris_sc8180x_async_rx.h"

static int sc_async_read_locked(struct iris_inst *inst, struct sc8180x_session *s,
				void *capture, u32 bytes, u64 *stamp, u32 *kind,
				u32 *frame_w, u32 *frame_h);

int iris_sc_async_submit(struct iris_inst *inst, const void *input, u32 bytes, u64 stamp,
			 struct sc_async_capture *previous)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct iris_core *c = &b->core;
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;
	u32 packet[15], token = 0, resume[] = {12, 0x21100d, inst->session_id};
	u64 start = 0;
	bool first;
	int ret = -EINVAL;

	if (!s)
		return -EIO;
	mutex_lock(&s->lock);
	if (!input || !bytes || bytes > SC_FRAME_INPUT_SIZE || READ_ONCE(s->failed) ||
	    !inst->hfi_session_opened || !s->frame_input || !iris_sc_boot_ready(c))
		goto out;
	spin_lock_irqsave(&s->pipe_lock, flags);
	ret = sc_pipe_reserve(&s->pipe, stamp, &token);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (ret)
		goto out;
	if (sc_test_output2_backpressure && inst->sc_output2_export) {
		u32 pending = s->pipe.submitted - READ_ONCE(s->handed_back);

		if (pending > s->output2_peak_pending)
			s->output2_peak_pending = pending;
	}
	first = !READ_ONCE(s->frame_armed);
	memcpy(s->frame_input, input, bytes);
	dma_wmb();
	WRITE_ONCE(s->frame_coded_bytes, bytes);
	WRITE_ONCE(s->pipe_input_token, token);
	WRITE_ONCE(s->frame_input_seen, false);
	reinit_completion(&s->frame_input_done);
	sc_frame_empty(packet, inst->session_id, lower_32_bits(s->frame_input_iova));
	packet[4] = token;
	packet[10] = bytes;
	packet[11] = token;
	WRITE_ONCE(s->frame_armed, true);
	s->frame_inputs++;
	s->frame_session_inputs++;
	b->frame_inputs++;
	b->bridge_jobs++;
	if (sc_decode_timing)
		start = ktime_get_ns();
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, packet, sizeof(packet));
	mutex_unlock(&c->lock);
	mutex_unlock(&s->lock);
	/* Wait for sequence/EBD without holding s->lock so OUTPUT2 RETURN
	 * cache maintenance and FILL_BUFFER run concurrently with VPU decode.
	 * Teardown cancels sc_async_work before closing the session. */
	if (!ret && first) {
		ret = wait_for_completion_timeout(&s->frame_sequence_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
		if (!ret && READ_ONCE(s->drc_pending))
			return SC_ASYNC_DRC_PENDING;
		if (!ret && !READ_ONCE(s->frame_sequence_seen))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EPROTO;
		if (!ret) {
			WRITE_ONCE(s->frame_continued, true);
			mutex_lock(&c->lock);
			ret = iris_hfi_queue_cmd_write_locked(c, resume, sizeof(resume));
			mutex_unlock(&c->lock);
			if (!ret)
				WRITE_ONCE(b->frame_continues, b->frame_continues + 1);
		}
	}
	if (!ret && previous) {
		mutex_lock(&s->lock);
		s->times.paired++;
		if (!completion_done(&s->frame_input_done))
			s->times.started_before_ebd++;
		ret = sc_async_read_locked(inst, s, previous->data, previous->size,
					   &previous->stamp, &previous->kind,
					   &previous->frame_w, &previous->frame_h);
		mutex_unlock(&s->lock);
	}
	if (!ret)
		ret = wait_for_completion_timeout(&s->frame_input_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&s->lock);
	if (!ret && !READ_ONCE(s->frame_input_seen) && READ_ONCE(s->drc_pending)) {
		mutex_unlock(&s->lock);
		return SC_ASYNC_DRC_PENDING;
	}
	if (!ret && !READ_ONCE(s->frame_input_seen))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EPROTO;
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (sc_decode_timing)
		sc_timing_add(first ? &s->times.first_input : &s->times.input, start);
	if (!ret) {
		inst->sc_format = s->format;
		b->bridge_copied++;
	}
out:
	mutex_unlock(&s->lock);
	if (ret < 0 && ret != -EAGAIN)
		iris_sc_async_fault(inst, ret);
	return ret;
}

int iris_sc_output2_export_fd(struct iris_inst *inst, struct iris_sc_output2_export_fd *req)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s;
	struct sc_pool_buffer *buf;
	bool ubwc_probe = false;
	int ret = -EINVAL;

	if (!sc_test_export_output2 || !inst->core->sc8180x_reorder)
		return -ENOTTY;
	if (READ_ONCE(sc_test_ubwc_probe) && req->reserved == 1 &&
	    !req->timestamp && !req->token && req->fd == -1)
		ubwc_probe = true;
	else if (!req->timestamp || !req->token || req->fd != -1 || req->reserved)
		return -EINVAL;
	down_read(&inst->sc_handoff_rwsem);
	s = inst->sc_session;
	if (!s) {
		up_read(&inst->sc_handoff_rwsem);
		return -EINVAL;
	}
	mutex_lock(&s->lock);
	if (!inst->sc_output2_export || !inst->hfi_session_opened ||
	    req->slot >= s->pool_count[(ubwc_probe || s->single_stream_ubwc) ? 0 : 1])
		goto out;
	if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
	    READ_ONCE(s->failed)) {
		ret = -EIO;
		goto out;
	}

	if (ubwc_probe) {
		buf = &s->pool[req->slot];
		if (!buf->output2_export) {
			ret = -ENOENT;
			goto out;
		}
	} else {
		buf = &s->pool[(s->single_stream_ubwc ? 0u : SC_POOL_MAX) + req->slot];
		if (!buf->output2_export || !buf->leased_to_user ||
		    buf->lease_token != req->token || buf->lease_stamp != req->timestamp) {
			ret = -ESTALE;
			goto out;
		}
	}
	get_dma_buf(buf->output2_export);
	ret = dma_buf_fd(buf->output2_export, O_CLOEXEC);
	if (ret < 0) {
		dma_buf_put(buf->output2_export);
		goto out;
	}
	req->fd = ret;
	ret = 0;
out:
	mutex_unlock(&s->lock);
	up_read(&inst->sc_handoff_rwsem);
	return ret;
}

/* s->lock and inst->sc_handoff_rwsem serialize a consumer's lease with the
 * session worker and END, without blocking other concurrent sessions.
 */
int iris_sc_output2_handoff(struct iris_inst *inst, struct iris_sc_output2_handoff *req)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s;
	struct sc_pool_buffer *buf;
	unsigned int i;
	int ret = -EINVAL;
	bool fault = false;
	u32 tag = 0;

	if (!inst->core->sc8180x_reorder)
		return -ENOTTY;
	if (req->op == IRIS_SC_OUTPUT2_ENABLE_UBWC) {
		if (!iris_sc_ubwc_output_supported())
			return -ENOTTY;
	} else if (req->op == IRIS_SC_OUTPUT2_ENABLE_EXPORT || READ_ONCE(inst->sc_output2_export)) {
		if (!sc_test_export_output2)
			return -ENOTTY;
	} else {
		if (!sc_test_import_output2)
			return -ENOTTY;
		if (!capable(CAP_SYS_ADMIN))
			return -EPERM;
	}
	if (req->reserved)
		return -EINVAL;

	if (req->op == IRIS_SC_OUTPUT2_ENABLE || req->op == IRIS_SC_OUTPUT2_ENABLE_EXPORT ||
	    req->op == IRIS_SC_OUTPUT2_ENABLE_UBWC) {
		bool ubwc = req->op == IRIS_SC_OUTPUT2_ENABLE_UBWC;
		bool export = ubwc || req->op == IRIS_SC_OUTPUT2_ENABLE_EXPORT;

		mutex_lock(&inst->lock);
		if (!req->timestamp && !req->slot && !req->token &&
		    (export || !inst->sc_output2_handoff) && !inst->hfi_session_opened &&
		    !vb2_is_busy(v4l2_m2m_get_src_vq(inst->m2m_ctx)) &&
		    !vb2_is_busy(v4l2_m2m_get_dst_vq(inst->m2m_ctx)) &&
		    (export ? !inst->sc_import_output2[0] : !!inst->sc_import_output2[0]) &&
		    ((!export && inst->sc_format.codec == SC_NEXT_VP9) ||
		     (export && (inst->sc_format.codec == SC_NEXT_VP9 ||
				 iris_sc_cpu_output2_supported()))) &&
		    sc_handoff_layout(&inst->sc_format, export, ubwc)) {
			WRITE_ONCE(inst->sc_output2_export, export);
			WRITE_ONCE(inst->sc_ubwc_output, ubwc);
			inst->sc_output2_handoff = true;
			ret = 0;
		}
		mutex_unlock(&inst->lock);
		return ret;
	}

	down_read(&inst->sc_handoff_rwsem);
	s = inst->sc_session;
	if (!s) {
		up_read(&inst->sc_handoff_rwsem);
		return -EINVAL;
	}
	mutex_lock(&s->lock);
	if (!inst->sc_output2_handoff || !inst->hfi_session_opened || !req->timestamp)
		goto out;
	if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
	    READ_ONCE(s->failed)) {
		ret = -EIO;
		goto out;
	}

	if (req->op == IRIS_SC_OUTPUT2_ACQUIRE) {
		u32 stream = s->single_stream_ubwc ? 0u : 1u;
		u32 base = stream ? SC_POOL_MAX : 0u;

		if (req->token || req->slot)
			goto out;
		ret = -ENOENT;
		for (i = 0; i < s->pool_count[stream]; i++) {
			buf = &s->pool[base + i];
			if (!buf->lease_token || buf->lease_stamp != req->timestamp)
				continue;
			if (buf->leased_to_user) {
				ret = -EALREADY;
				break;
			}
			buf->leased_to_user = true;
			req->slot = i;
			req->token = buf->lease_token;
			ret = 0;
			break;
		}
		goto out;
	}
	{
		u32 stream = s->single_stream_ubwc ? 0u : 1u;
		u32 base = stream ? SC_POOL_MAX : 0u;
		bool defer_requeue = false;
		unsigned long pflags;

		if (req->op != IRIS_SC_OUTPUT2_RETURN || req->slot >= s->pool_count[stream])
			goto out;
		buf = &s->pool[base + req->slot];
		if ((!buf->import && !buf->output2_export) || !buf->leased_to_user || !buf->lease_token ||
		    buf->lease_token != req->token || buf->lease_stamp != req->timestamp) {
			ret = -ESTALE;
			goto out;
		}
		/* Detach the user lease while keeping lease_token nonzero so no other
		 * path can re-acquire, export, or re-handoff this slot during sync. */
		{
			struct dma_buf *import = buf->import;
			struct sg_table *sgt = buf->sgt;
			void *cpu = buf->cpu;
			size_t sync_size = PAGE_ALIGN(buf->size);
			u64 sync_start = 0;

			buf->leased_to_user = false;
			buf->lease_stamp = 0;
			if (!s->single_stream_ubwc) {
				mutex_unlock(&s->lock);
				if (import) {
					ret = dma_buf_end_cpu_access(import, DMA_FROM_DEVICE);
					if (ret) {
						mutex_lock(&s->lock);
						buf->lease_token = 0;
						fault = true;
						goto out;
					}
				}
				if (sc_decode_timing)
					sync_start = ktime_get_ns();
				flush_kernel_vmap_range(cpu, sync_size);
				sc_dma_sync_sgtable(b->core.dev, sgt, sync_size, DMA_FROM_DEVICE, false);
				mutex_lock(&s->lock);
				if (sc_decode_timing)
					sc_timing_add(&s->times.sync_dev, sync_start);
			}
			buf->lease_token = 0;
			if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
			    READ_ONCE(s->failed) || !inst->hfi_session_opened) {
				ret = -EIO;
				fault = true;
				goto out;
			}
		}

		/* Synchronize slot ownership with the IRQ via s->pipe_lock. */
		spin_lock_irqsave(&s->pipe_lock, pflags);
		ret = READ_ONCE(b->irq_error);
		if (!ret && READ_ONCE(s->failed))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
		if (!ret && !(s->pool_seen[stream] & BIT(req->slot)))
			ret = -EPROTO;
		if (!ret && s->single_stream_ubwc)
			s->pool_user_mask &= ~BIT(req->slot);
		if (!ret && s->single_stream_ubwc && buf->fw_readonly) {
			buf->user_returned = true;
			defer_requeue = true;
		} else if (!ret && READ_ONCE(s->drc_pending)) {
			defer_requeue = true;
		} else if (!ret) {
			ret = sc_pool_next_tag(s->pool_output_tag[req->slot],
					       SC_POOL_MODE(&b->core), &tag);
			if (!ret && !sc_pool_output_tag_valid(tag, SC_POOL_MODE(&b->core)))
				ret = -EPROTO;
			if (!ret) {
				s->pool_output_tag[req->slot] = tag;
				s->pool_seen[stream] &= ~BIT(req->slot);
				if (tag / 32u > s->output_generation_highwater)
					s->output_generation_highwater = tag / 32u;
				if (tag / 32u > b->output_generation_highwater)
					b->output_generation_highwater = tag / 32u;
			}
		}
		spin_unlock_irqrestore(&s->pipe_lock, pflags);
		if (!ret && !defer_requeue) {
			mutex_lock(&b->core.lock);
			ret = sc_async_publish_output_locked(b, s, req->slot, tag);
			mutex_unlock(&b->core.lock);
		}
	}
	if (!ret)
		WRITE_ONCE(s->handed_back, s->handed_back + 1);
	fault = ret != 0;
out:
	mutex_unlock(&s->lock);
	up_read(&inst->sc_handoff_rwsem);
	if (fault)
		iris_sc_async_fault(inst, ret);
	else if (!ret && req->op == IRIS_SC_OUTPUT2_RETURN)
		iris_sc_async_wake(inst);
	return ret;
}

static int sc_async_read_locked(struct iris_inst *inst, struct sc8180x_session *s,
				void *capture, u32 bytes, u64 *stamp, u32 *kind,
				u32 *frame_w, u32 *frame_h)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc_pipe_entry output;
	struct sc_pool_buffer *buf;
	unsigned long flags;
	u32 tag = 0;
	u64 start = 0;
	bool publish = false;
	int ret = -EINVAL;

	lockdep_assert_held(&s->lock);
	if (!capture || bytes < s->format.capture_size || READ_ONCE(s->failed))
		goto out;
	spin_lock_irqsave(&s->pipe_lock, flags);
	ret = sc_pipe_take(&s->pipe, &output);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (ret)
		goto out;
	if (frame_w)
		*frame_w = output.frame_w;
	if (frame_h)
		*frame_h = output.frame_h;
	buf = &s->pool[(s->single_stream_ubwc ? 0u : SC_POOL_MAX) + output.slot];
	if (inst->sc_output2_handoff &&
	    ((!buf->import && !buf->output2_export) || !output.stamp || buf->lease_token)) {
		ret = -EPROTO;
		goto out;
	}
	dma_rmb();
	if (sc_decode_timing)
		start = ktime_get_ns();
	/* FBD returned this slot. Hidden frames and EOS never read the CPU view. */
	if (buf->import) {
		ret = dma_buf_begin_cpu_access(buf->import, DMA_FROM_DEVICE);
		if (ret)
			goto out;
	}
	/* MSM PRIME has no begin_cpu_access callback. Invalidate the imported
	 * backing (and any vmap alias) after the verified FBD, before reading it.
	 */
	if (buf->sgt && !s->single_stream_ubwc) {
		u64 sync_start = sc_decode_timing ? ktime_get_ns() : 0;
		size_t sync_size = PAGE_ALIGN(buf->size);

		invalidate_kernel_vmap_range(buf->cpu, sync_size);
		sc_dma_sync_sgtable(b->core.dev, buf->sgt, sync_size, DMA_FROM_DEVICE, true);
		if (sc_decode_timing)
			sc_timing_add(&s->times.sync_cpu, sync_start);
	}
	if (inst->sc_output2_handoff) {
		/* CAPTURE carries just the timestamp. Hold the FBD slot until RETURN,
		 * including the CPU access transaction for a legacy MSM import. */
		spin_lock_irqsave(&s->pipe_lock, flags);
		ret = sc_pipe_deliver(&s->pipe, output.token);
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		if (ret) {
			if (buf->import)
				dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
			goto out;
		}
		buf->lease_stamp = output.stamp;
		buf->lease_token = output.token;
		*stamp = output.stamp;
		*kind = output.kind;
		s->imported_frames++;
		s->handed_off++;
		s->frame_completed++;
		b->frame_completed++;
		b->bridge_completed++;
		goto out;
	}
	sc_next_copy_capture(capture, buf->cpu, &s->format);
	if (buf->import) {
		ret = dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
		if (ret)
			goto out;
		s->imported_frames++;
	}
	if (buf->sgt) {
		flush_kernel_vmap_range(buf->cpu, PAGE_ALIGN(buf->size));
		dma_sync_sgtable_for_device(b->core.dev, buf->sgt, DMA_FROM_DEVICE);
	}
	if (sc_decode_timing) {
		sc_timing_add(&s->times.copy, start);
		start = ktime_get_ns();
	}
	*stamp = output.stamp;
	*kind = output.kind;
	spin_lock_irqsave(&s->pipe_lock, flags);
	ret = sc_pool_next_tag(s->pool_output_tag[output.slot], SC_POOL_MODE(&b->core), &tag);
	if (!ret)
		ret = !sc_pool_output_tag_valid(tag, SC_POOL_MODE(&b->core)) ||
		      !(s->pool_seen[1] & BIT(output.slot)) ? -EPROTO : READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (!ret)
		ret = sc_pipe_deliver(&s->pipe, output.token);
	if (!ret) {
		if (!READ_ONCE(s->drc_pending)) {
			s->pool_output_tag[output.slot] = tag;
			s->pool_seen[1] &= ~BIT(output.slot);
			if (tag / 32u > s->output_generation_highwater)
				s->output_generation_highwater = tag / 32u;
			if (tag / 32u > b->output_generation_highwater)
				b->output_generation_highwater = tag / 32u;
			publish = true;
		}
		s->frame_completed++;
		b->frame_completed++;
		b->bridge_completed++;
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (publish) {
		mutex_lock(&b->core.lock);
		ret = sc_async_publish_output_locked(b, s, output.slot, tag);
		mutex_unlock(&b->core.lock);
	}
	if (sc_decode_timing)
		sc_timing_add(&s->times.recycle, start);
out:
	return ret;
}

int iris_sc_async_read(struct iris_inst *inst, void *capture, u32 bytes, u64 *stamp, u32 *kind,
		       u32 *frame_w, u32 *frame_h)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	int ret;

	if (!s)
		return -EIO;
	mutex_lock(&s->lock);
	ret = sc_async_read_locked(inst, s, capture, bytes, stamp, kind, frame_w, frame_h);
	mutex_unlock(&s->lock);
	if (ret && ret != -EAGAIN)
		iris_sc_async_fault(inst, ret);
	return ret;
}

static int sc_session_flush_one(struct sc8180x_boot *b, struct sc8180x_session *s,
				struct iris_inst *inst, u32 flush_type)
{
	struct iris_core *c = &b->core;
	u32 pkt[4] = {16, HFI_CMD_SESSION_FLUSH, inst->session_id, flush_type};
	int ret;

	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	reinit_completion(&inst->completion);
	reinit_completion(&s->cmd_done);
	WRITE_ONCE(s->cmd_reply_type, 0);
	WRITE_ONCE(s->cmd_reply_id, 0);
	WRITE_ONCE(s->cmd_reply_error, 0);
	WRITE_ONCE(s->cmd_expected, HFI_MSG_SESSION_FLUSH);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&s->cmd_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (READ_ONCE(s->failed))
		return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(s->cmd_reply_type) != HFI_MSG_SESSION_FLUSH ||
	    READ_ONCE(s->cmd_reply_id) != inst->session_id ||
	    READ_ONCE(s->cmd_reply_error))
		return -EPROTO;
	WRITE_ONCE(s->cmd_expected, 0);
	return 0;
}

static int sc_session_flush_output(struct sc8180x_boot *b, struct sc8180x_session *s,
				   struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 exp0 = s->pool_count[0] ? BIT(s->pool_count[0]) - 1 : 0;
	u32 exp1 = s->pool_count[1] ? BIT(s->pool_count[1]) - 1 : 0;
	int ret;

	ret = sc_session_flush_one(b, s, inst, HFI_FLUSH_OUTPUT);
	if (!ret && !s->single_stream_ubwc && s->pool_seen[1] != exp1)
		ret = sc_session_flush_one(b, s, inst, HFI_FLUSH_OUTPUT2);
	if (ret)
		return ret;
	if (s->pool_seen[0] != exp0 || s->pool_seen[1] != exp1) {
		dev_err(c->dev, "SC8180X DRC FLUSH pool audit sid=%u seen=%#x/%#x exp=%#x/%#x\n",
			inst->session_id, s->pool_seen[0], s->pool_seen[1], exp0, exp1);
		return -EPROTO;
	}
	return 0;
}

static int sc_session_release_scratch(struct sc8180x_boot *b, struct sc8180x_session *s,
				      struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	unsigned int i;
	int ret = 0;

	/* Release only scratch buffers (types 6..8); preserve PERSIST (4..5). */
	for (i = 2; i < ARRAY_SIZE(s->internal); i++) {
		u32 pkt[9];

		if (!s->internal[i].cpu)
			continue;
		pkt[0] = 36;
		pkt[1] = HFI_CMD_SESSION_RELEASE_BUFFERS;
		pkt[2] = inst->session_id;
		pkt[3] = s->internal[i].type;
		pkt[4] = s->internal[i].size;
		pkt[5] = 0;
		pkt[6] = 1; /* response_req */
		pkt[7] = 1; /* num_buffers */
		pkt[8] = lower_32_bits(s->internal[i].iova);

		reinit_completion(&inst->completion);
		reinit_completion(&s->cmd_done);
		WRITE_ONCE(s->cmd_reply_type, 0);
		WRITE_ONCE(s->cmd_reply_id, 0);
		WRITE_ONCE(s->cmd_reply_error, 0);
		WRITE_ONCE(s->cmd_expected, HFI_MSG_SESSION_RELEASE_BUFFERS);
		mutex_unlock(&inst->lock);
		mutex_lock(&c->lock);
		ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		mutex_unlock(&c->lock);
		if (!ret)
			ret = wait_for_completion_timeout(&s->cmd_done, msecs_to_jiffies(5000)) ?
			      0 : -ETIMEDOUT;
		mutex_lock(&inst->lock);
		if (READ_ONCE(b->irq_error))
			return READ_ONCE(b->irq_error);
		if (READ_ONCE(s->failed))
			return READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
		if (ret)
			return ret;
		if (!completion_done(&inst->completion) ||
		    READ_ONCE(s->cmd_reply_type) != HFI_MSG_SESSION_RELEASE_BUFFERS ||
		    READ_ONCE(s->cmd_reply_id) != inst->session_id ||
		    READ_ONCE(s->cmd_reply_error))
			return -EPROTO;
		WRITE_ONCE(s->cmd_expected, 0);

		dma_free_coherent(c->dev, s->internal[i].size,
				  s->internal[i].cpu, s->internal[i].iova);
		mutex_lock(&b->session_lock);
		b->total_iova_bytes -= min_t(u64, b->total_iova_bytes, s->internal[i].size);
		s->iova_bytes -= min_t(u64, s->iova_bytes, s->internal[i].size);
		mutex_unlock(&b->session_lock);
		s->internal[i].cpu = NULL;
		s->internal[i].iova = 0;
		s->internal[i].size = 0;
		s->internal[i].type = 0;
	}
	return 0;
}

static void sc_session_free_pool(struct sc8180x_boot *b, struct sc8180x_session *s)
{
	u64 freed = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s->pool); i++) {
		struct sc_pool_buffer *buf = &s->pool[i];

		if (buf->import) {
			if (buf->lease_token)
				dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
			dma_buf_vunmap_unlocked(buf->import, &buf->map);
			dma_buf_unmap_attachment_unlocked(buf->attachment, buf->sgt,
							  DMA_FROM_DEVICE);
			dma_buf_detach(buf->import, buf->attachment);
			dma_buf_put(buf->import);
			freed += buf->size;
		} else if (buf->output2_export) {
			dma_buf_put(buf->output2_export);
			freed += buf->size;
		} else if (buf->sgt) {
			dma_vunmap_noncontiguous(b->core.dev, buf->cpu);
			dma_free_noncontiguous(b->core.dev, PAGE_ALIGN(buf->size),
					       buf->sgt, DMA_FROM_DEVICE);
			freed += buf->size;
		} else if (buf->cpu) {
			dma_free_coherent(b->core.dev, buf->size, buf->cpu, buf->iova);
			freed += buf->size;
		}
		*buf = (struct sc_pool_buffer){};
	}
	s->pool_count[0] = s->pool_count[1] = 0;
	s->pool_seen[0] = s->pool_seen[1] = 0;
	s->pool_user_mask = 0;
	if (freed) {
		mutex_lock(&b->session_lock);
		b->total_iova_bytes -= min(b->total_iova_bytes, freed);
		s->iova_bytes -= min(s->iova_bytes, freed);
		mutex_unlock(&b->session_lock);
	}
}

static int sc_session_set_drc_output2_size(struct sc8180x_boot *b, struct sc8180x_session *s,
					   struct iris_inst *inst)
{
	u32 pkt[8] = {32, 0x11001, inst->session_id, 1, 0x1001, 3,
		      s->format.width, s->format.height};
	int ret;

	mutex_unlock(&inst->lock);
	ret = sc_send_vpx_property(b, s, pkt, sizeof(pkt));
	mutex_lock(&inst->lock);
	return ret;
}

static int sc_session_set_drc_bufs(struct sc8180x_boot *b, struct sc8180x_session *s,
				   struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *q = c->command_queue.qhdr;
	u32 pkts[30];
	u32 total_words, at, bytes, target_widx = 0;
	int ret = 0;

	if (!q)
		return -EIO;
	if (s->single_stream_ubwc) {
		u32 up[15] = {
			32, 0x11001, inst->session_id, 1, 0x201001, 2, s->req_min_output, s->req_min_output,
			28, 0x11001, inst->session_id, 1, 0x20100c, 2, s->req_output,
		};
		memcpy(pkts, up, sizeof(up));
		total_words = ARRAY_SIZE(up);
	} else {
		u32 sp[30] = {
			32, 0x11001, inst->session_id, 1, 0x201001, 2, s->req_min_output, s->req_min_output,
			32, 0x11001, inst->session_id, 1, 0x201001, 3, s->req_min_output2, s->req_min_output2,
			28, 0x11001, inst->session_id, 1, 0x20100c, 2, s->req_output,
			28, 0x11001, inst->session_id, 1, 0x20100c, 3, s->req_output2,
		};
		memcpy(pkts, sp, sizeof(sp));
		total_words = ARRAY_SIZE(sp);
	}
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (at = 0; at < total_words; at += bytes / 4) {
		bytes = pkts[at];
		ret = at + bytes / 4 == total_words ?
			iris_hfi_queue_cmd_write_locked(c, pkts + at, bytes) :
			iris_hfi_queue_cmd_enqueue_locked(c, pkts + at, bytes);
		if (ret)
			break;
	}
	if (!ret)
		target_widx = READ_ONCE(q->write_idx);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_cmd_consumed(b, s, target_widx);
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret && READ_ONCE(s->failed))
		ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
	return ret;
}

static int sc_session_internal_scratch(struct sc8180x_boot *b, struct sc8180x_session *s,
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
	unsigned int i, last = 0;
	bool any = false;
	int ret = 0;

	if (!qhdr)
		return -EIO;
	for (i = 2; i < ARRAY_SIZE(types); i++) {
		if (!s->req_internal[i])
			continue;
		if (s->req_internal[i] > sc_internal_limit(&s->format, types[i]))
			return -E2BIG;
		any = true;
		last = i;
	}
	if (!any)
		return 0;
	for (i = 2; i < ARRAY_SIZE(types); i++) {
		if (!s->req_internal[i])
			continue;
		s->internal[i].type = types[i];
		s->internal[i].size = s->req_internal[i];
		s->internal[i].cpu = dma_alloc_coherent(c->dev, s->internal[i].size,
							&s->internal[i].iova, GFP_KERNEL);
		if (!s->internal[i].cpu || s->internal[i].iova > U32_MAX ||
		    !sc_next_dma_range(lower_32_bits(s->internal[i].iova), s->internal[i].size,
				      sc_internal_limit(&s->format, types[i])))
			return -ENOMEM;
	}
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 2; i < ARRAY_SIZE(types); i++) {
		if (!s->internal[i].cpu)
			continue;
		u32 pkt[9] = {
			36, 0x11002, inst->session_id, types[i], s->internal[i].size, 0,
			s->internal[i].size, 1, (u32)s->internal[i].iova
		};

		if (i == last)
			ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		else
			ret = iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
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
	return ret;
}

bool iris_sc_async_drc_pending(struct iris_inst *inst)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);

	return s && READ_ONCE(s->drc_pending);
}

bool iris_sc_async_drc_waiting(struct iris_inst *inst)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);

	return s && READ_ONCE(s->drc_pending) && READ_ONCE(s->drc_wait_capture);
}

void iris_sc_async_drc_capture_ready(struct iris_inst *inst)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;

	if (!s)
		return;
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (s->drc_pending && s->drc_phase == SC_DRC_WAIT_CAPTURE)
		WRITE_ONCE(s->drc_wait_capture, false);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
}

void iris_sc_async_drc_capture_stopped(struct iris_inst *inst)
{
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;

	if (!s)
		return;
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (s->drc_pending)
		WRITE_ONCE(s->drc_wait_capture, true);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
}

int iris_sc_async_drc_step(struct iris_inst *inst, bool dst_done_empty)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct iris_core *c = &b->core;
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	struct v4l2_event ev = { .type = V4L2_EVENT_SOURCE_CHANGE };
	u32 resume[3] = {12, 0x21100d, inst->session_id};
	unsigned long flags;
	enum sc_drc_phase phase;
	struct sc_decode_format new_fmt;
	u32 drc_type;
	bool same_layout;
	int ret = 0;

	if (!s)
		return -EIO;
	spin_lock_irqsave(&s->pipe_lock, flags);
	if (!s->drc_pending) {
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		return 0;
	}
	phase = s->drc_phase;
	new_fmt = s->drc_new_format;
	drc_type = s->drc_type;
	spin_unlock_irqrestore(&s->pipe_lock, flags);

	if (phase == SC_DRC_DRAIN_OLD) {
		if (!dst_done_empty)
			return 0;

		same_layout = drc_type == 0x1000001 &&
			new_fmt.stride == s->format.stride &&
			new_fmt.scanlines == s->format.scanlines &&
			new_fmt.uv_lines == s->format.uv_lines &&
			new_fmt.capture_size == s->format.capture_size;

		if (same_layout) {
			mutex_lock(&s->lock);
			mutex_lock(&inst->lock);
			s->format = new_fmt;
			inst->sc_hfi_format = new_fmt;
			inst->sc_format = new_fmt;
			inst->crop.left = 0;
			inst->crop.top = 0;
			inst->crop.width = new_fmt.width;
			inst->crop.height = new_fmt.height;
			inst->dqbuf_crop_valid = false;
			inst->sc_source_seen = true;
			inst->core->sc_source_events++;
			ev.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
			v4l2_event_queue_fh(&inst->fh, &ev);
			mutex_unlock(&inst->lock);

			spin_lock_irqsave(&s->pipe_lock, flags);
			s->drc_pending = false;
			s->drc_phase = SC_DRC_NONE;
			s->frame_sequence_seen = true;
			WRITE_ONCE(s->frame_continued, true);
			if (!READ_ONCE(s->frame_input_seen))
				reinit_completion(&s->frame_input_done);
			spin_unlock_irqrestore(&s->pipe_lock, flags);

			mutex_lock(&c->lock);
			ret = iris_hfi_queue_cmd_write_locked(c, resume, sizeof(resume));
			mutex_unlock(&c->lock);
			if (!ret)
				WRITE_ONCE(b->frame_continues, b->frame_continues + 1);
			mutex_unlock(&s->lock);
			if (!ret && !READ_ONCE(s->frame_input_seen))
				ret = wait_for_completion_timeout(&s->frame_input_done,
								  msecs_to_jiffies(5000)) ?
				      0 : -ETIMEDOUT;
			if (!ret && !READ_ONCE(s->frame_input_seen))
				ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EPROTO;
			if (READ_ONCE(b->irq_error))
				ret = READ_ONCE(b->irq_error);
			if (!ret && READ_ONCE(s->failed))
				ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
			if (!ret) {
				b->bridge_copied++;
				return SC_ASYNC_DRC_PENDING;
			}
			return ret;
		}

		/* Resolution / plane layout changed: publish new V4L2 format and
		 * notify userspace to release leases & reconfigure CAPTURE. */
		mutex_lock(&inst->lock);
		inst->sc_format = new_fmt;
		inst->fmt_src->fmt.pix_mp.width = new_fmt.width;
		inst->fmt_src->fmt.pix_mp.height = new_fmt.height;
		inst->fmt_dst->fmt.pix_mp.width = new_fmt.stride / sc_format_sample_bytes(&new_fmt);
		inst->fmt_dst->fmt.pix_mp.height = new_fmt.scanlines;
		inst->fmt_dst->fmt.pix_mp.plane_fmt[0].bytesperline = new_fmt.stride;
		inst->fmt_dst->fmt.pix_mp.plane_fmt[0].sizeimage = new_fmt.capture_size;
		inst->buffers[BUF_OUTPUT].size = new_fmt.capture_size;
		inst->crop.left = 0;
		inst->crop.top = 0;
		inst->crop.width = new_fmt.width;
		inst->crop.height = new_fmt.height;
		inst->dqbuf_crop_valid = false;
		inst->sc_source_seen = true;
		inst->core->sc_source_events++;
		spin_lock_irqsave(&s->pipe_lock, flags);
		s->drc_phase = SC_DRC_WAIT_CAPTURE;
		WRITE_ONCE(s->drc_wait_capture, true);
		spin_unlock_irqrestore(&s->pipe_lock, flags);
		ev.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
		v4l2_event_queue_fh(&inst->fh, &ev);
		mutex_unlock(&inst->lock);
		return 0;
	}

	/* Phase 2 -> 3: wait for CAPTURE STREAMON and all old user leases returned. */
	if (READ_ONCE(s->drc_wait_capture))
		return 0;
	if (inst->sc_output2_handoff &&
	    (READ_ONCE(s->handed_back) < READ_ONCE(s->handed_off) ||
	     READ_ONCE(s->pool_user_mask)))
		return 0;

	down_write(&inst->sc_handoff_rwsem);
	mutex_lock(&s->lock);
	mutex_lock(&inst->lock);

	ret = sc_session_flush_output(b, s, inst);
	if (!ret)
		ret = sc_session_release_scratch(b, s, inst);
	if (!ret) {
		sc_session_free_pool(b, s);
		if (new_fmt.visible_size > s->format.visible_size) {
			void *vis = kvzalloc(new_fmt.visible_size, GFP_KERNEL);

			if (!vis) {
				ret = -ENOMEM;
			} else {
				kvfree(s->frame_visible);
				s->frame_visible = vis;
			}
		}
	}
	if (!ret) {
		s->format = new_fmt;
		inst->sc_hfi_format = new_fmt;
		b->format = new_fmt;
		c->sc_format = new_fmt;
		if (!s->single_stream_ubwc)
			ret = sc_session_set_drc_output2_size(b, s, inst);
	}
	if (!ret)
		ret = sc_session_query(b, s, inst);
	if (!ret)
		ret = sc_session_set_drc_bufs(b, s, inst);
	if (!ret) {
		u64 need = (u64)s->req_internal[2] + s->req_internal[3] + s->req_internal[4] +
			   (u64)s->req_min_output * s->req_output +
			   (s->single_stream_ubwc ? 0 : (u64)s->req_min_output2 * s->req_output2);

		mutex_lock(&b->session_lock);
		if (b->total_iova_bytes + need > SC_TOTAL_IOVA_BUDGET) {
			ret = -ENOMEM;
			dev_warn(c->dev,
				 "SC8180X DRC IOVA budget exceeded sid=%u need=%llu used=%llu\n",
				 inst->session_id, need, b->total_iova_bytes);
		} else {
			s->iova_bytes += need;
			b->total_iova_bytes += need;
		}
		mutex_unlock(&b->session_lock);
	}
	if (!ret)
		ret = sc_session_internal_scratch(b, s, inst);
	if (!ret)
		ret = sc_session_fill_pool(b, s, inst);
	if (!ret) {
		mutex_lock(&b->session_lock);
		sc_recalc_perf(b, "drc");
		mutex_unlock(&b->session_lock);

		spin_lock_irqsave(&s->pipe_lock, flags);
		s->drc_pending = false;
		s->drc_phase = SC_DRC_NONE;
		s->frame_sequence_seen = true;
		WRITE_ONCE(s->frame_continued, true);
		if (!READ_ONCE(s->frame_input_seen))
			reinit_completion(&s->frame_input_done);
		spin_unlock_irqrestore(&s->pipe_lock, flags);

		mutex_unlock(&inst->lock);
		mutex_lock(&c->lock);
		ret = iris_hfi_queue_cmd_write_locked(c, resume, sizeof(resume));
		mutex_unlock(&c->lock);
		if (!ret)
			WRITE_ONCE(b->frame_continues, b->frame_continues + 1);
		mutex_unlock(&s->lock);
		up_write(&inst->sc_handoff_rwsem);

		if (!ret && !READ_ONCE(s->frame_input_seen))
			ret = wait_for_completion_timeout(&s->frame_input_done,
							  msecs_to_jiffies(5000)) ?
			      0 : -ETIMEDOUT;
		if (!ret && !READ_ONCE(s->frame_input_seen))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EPROTO;
		if (READ_ONCE(b->irq_error))
			ret = READ_ONCE(b->irq_error);
		if (!ret && READ_ONCE(s->failed))
			ret = READ_ONCE(s->result) ? READ_ONCE(s->result) : -EIO;
		dev_info(c->dev, "SC8180X DRC sid=%u -> %ux%u buffers=%u/%u ret=%d\n",
			 inst->session_id, new_fmt.width, new_fmt.height,
			 s->pool_count[0], s->pool_count[1], ret);
		if (!ret) {
			b->bridge_copied++;
			return SC_ASYNC_DRC_PENDING;
		}
		return ret;
	}

	mutex_unlock(&inst->lock);
	mutex_unlock(&s->lock);
	up_write(&inst->sc_handoff_rwsem);
	dev_err(c->dev, "SC8180X DRC sid=%u -> %ux%u failed ret=%d\n",
		inst->session_id, new_fmt.width, new_fmt.height, ret);
	return ret;
}

int iris_sc_async_eos(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;
	u32 packet[15];
	int ret;

	if (!s)
		return -EIO;
	mutex_lock(&s->lock);
	spin_lock_irqsave(&s->pipe_lock, flags);
	ret = sc_pipe_eos(&s->pipe);
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	if (!ret) {
		sc_frame_eos(packet, inst->session_id, lower_32_bits(s->frame_input_iova));
		if (sc_codec_is_vpx(s->format.codec)) {
			packet[9] = 0;
			packet[12] = SC_FRAME_EOS_DUMMY_ADDR;
		}
		WRITE_ONCE(s->eos_armed, true);
		s->eos_requests++;
		b->eos_requests++;
		mutex_lock(&b->core.lock);
		ret = iris_hfi_queue_cmd_write_locked(&b->core, packet, sizeof(packet));
		mutex_unlock(&b->core.lock);
	}
	mutex_unlock(&s->lock);
	if (ret)
		iris_sc_async_fault(inst, ret);
	return ret;
}

int iris_sc_async_last(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc8180x_session *s = READ_ONCE(inst->sc_session);
	unsigned long flags;
	int ready;

	if (!s)
		return 0;
	spin_lock_irqsave(&s->pipe_lock, flags);
	ready = sc_pipe_last_ready(&s->pipe);
	if (ready) {
		s->pipe.last = 1;
		s->eos_completed++;
		b->eos_completed++;
	}
	spin_unlock_irqrestore(&s->pipe_lock, flags);
	return ready;
}
