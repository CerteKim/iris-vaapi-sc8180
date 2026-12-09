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
#include "iris_sc8180x_frame.h"
#include "h264-720p-color.h"
#include <linux/vmalloc.h>
#include <linux/highmem.h>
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
	bool uhd_bw_active;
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
static int sc_async_message(struct sc8180x_boot *b,const u32 *p);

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
		       !b->active_session && !b->session_owner_id && !b->dma_owned &&
		       !b->session_result && !READ_ONCE(b->session_expected) &&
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
	    "completed ret=%d ctrl=%#x sys_init_done=%u decode_codecs=%#x packets=%u cmd=%u/%u msg_read=%u "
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
	    "frame_acks=%u frame_outputs=%u frame_verified=%u frame_ebd_bytes=%u frame_session_inputs=%u frame_result=%d frame_sha256=%*phN bridge_jobs=%u bridge_copied=%u bridge_completed=%u bridge_errors=%u bridge_input_sha256=%*phN core_hz=%lu mmcx=%u dvfs_transitions=%u; resources held until reboot\n",
	    b->result, b->ctrl_status, completion_done(&b->core.core_init_done), b->decode_codecs, b->packets,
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
	    READ_ONCE(b->cur_rate), READ_ONCE(b->cur_corner), READ_ONCE(b->dvfs_transitions));
}

/* Cached diagnostics only: no MMIO, firmware commands or implicit bootstrap. */
ssize_t iris_sc_format_status(struct sc8180x_boot *b,char *buf)
{
 if(b->core.sc8180x_reorder) {
  unsigned long flags;u64 submitted,acked,received,delivered;u32 active,eos,last_token,generation;
  spin_lock_irqsave(&b->pipe_lock,flags);
  submitted=b->pipe.submitted;acked=b->pipe.acked;received=b->pipe.received;
  delivered=b->pipe.delivered;active=b->pipe.active;eos=b->pipe.last;
  last_token=b->pipe.last_token;generation=READ_ONCE(b->output_generation_highwater);
  spin_unlock_irqrestore(&b->pipe_lock,flags);
  return sysfs_emit(buf,"experimental=1 reorder=1 submitted=%llu ebd=%llu fbd=%llu delivered=%llu outstanding=%u last=%u last_token=%u output_generation=%u hardware_validated=0\n",submitted,acked,received,delivered,active,eos,last_token,generation);
 }
 return sysfs_emit(buf,"experimental=1 codec=%#x width=%u height=%u stride=%u scanlines=%u uv_lines=%u capture_bytes=%u visible_bytes=%u input_bytes=%u output_req=%u output2_req=%u persist_req=%u scratch_req=%u scratch1_req=%u output_count=%u output2_count=%u persist0_req=%u scratch2_req=%u hardware_validated=0\n",
  b->format.codec,b->format.width,b->format.height,b->format.stride,b->format.scanlines,b->format.uv_lines,b->format.capture_size,b->format.visible_size,SC_FRAME_INPUT_SIZE,b->req_output,b->req_output2,b->req_persist,b->req_scratch,b->req_scratch1,b->req_min_output,b->req_min_output2,b->core.sc_req_internal[0],b->core.sc_req_internal[4]);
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
static int sc_firmware(struct sc8180x_boot *b, const struct firmware *fw, void *metadata,
		       size_t metadata_len)
{
	struct device *dev = b->core.dev;
	void *mem = memremap(0x8bd80000, 0x500000, MEMREMAP_WC);
	int ret;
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
/* EOS has separate completions; it cannot satisfy a coded frame's EBD/FBD. */
static int sc_eos_message(struct sc8180x_boot *b, const u32 *p)
{
 u32 sid = READ_ONCE(b->session_owner_id), slot, index, bit;
 if (!b->core.sc8180x_eos_test || !READ_ONCE(b->eos_armed) || !sid)
  return -EPROTO;
 print_hex_dump(KERN_INFO, "SC8180X EOS reply: ", DUMP_PREFIX_NONE, 16, 4,
                p, min_t(u32, p[0], 128), false);
 if (p[1] == 0x221007) {
  if (b->eos_ebd_seen || !sc_frame_eos_ebd_ok(p, p[0], sid,
      SC_FRAME_EOS_ADDR(&b->core, lower_32_bits(b->frame_input_iova))))
   return -EPROTO;
  b->eos_ebd_seen = true;
  b->eos_ebds++;
  complete(&b->eos_input_done);
 } else if (p[1] == 0x221008) {
  if (b->eos_fbd_seen || p[0] < 100 || p[0] > 128 ||
      !sc_pool_output_tag_valid(p[21], SC_POOL_MODE(&b->core)))
   return -EPROTO;
  slot = sc_pool_output_slot(p[21], SC_POOL_MODE(&b->core));
  if (slot >= b->pool_count[1] || p[21] != b->pool_output_tag[slot])
   return -EPROTO;
  index = SC_POOL_MAX + slot;bit = BIT(slot);
  if (!b->pool[index].cpu || b->pool_seen[1] & bit ||
      sc_pool_empty_reply_flags(p, p[0], sid, 1, p[21],
        lower_32_bits(b->pool[index].iova), b->pool[index].size, 1, 1))
   return -EPROTO;
  b->pool_seen[1] |= bit;
  b->pool_verified++;
  b->eos_output_slot = slot;
  b->eos_fbd_seen = true;
  b->eos_fbds++;
  complete(&b->eos_output_done);
 } else {
  return -EPROTO;
 }
 return 0;
}

/* Serialized coded-frame replies; only the process worker recycles OUTPUT2. */
static int sc_frame_message(struct sc8180x_boot *b, const u32 *p)
{
 u32 sid = READ_ONCE(b->session_owner_id), index, bit;
 int ret = -EPROTO;
 if (!READ_ONCE(b->frame_armed) || !sid)
  goto bad;
 if (p[1] == 0x21001) {
  if (b->frame_sequence_seen ||
      !sc_next_sequence(p, p[0], sid, &b->format))
   goto bad;
  b->frame_sequence_seen = true;
  b->frame_sequences++;
  b->session_events++;
  b->session_event_id = p[3]; b->session_event_data1 = p[4];
  b->session_event_data2 = p[5]; b->session_event_ext = p[6];
  complete(&b->frame_sequence_done);
 } else if (p[1] == 0x221007) {
  if (b->frame_input_seen || !b->frame_input ||
      !sc_frame_ebd_size_ok(p, p[0], sid, lower_32_bits(b->frame_input_iova), b->frame_coded_bytes))
   goto bad;
  b->frame_input_seen = true;
  b->frame_ebd_bytes = p[0];
  b->frame_ebds++;
  complete(&b->frame_input_done);
 } else if (p[1] == 0x22100d) {
  if (!b->frame_continued || b->frame_ack_seen || p[0] != 16 || p[2] != sid || p[3])
   goto bad;
  b->frame_ack_seen = true;
  b->frame_acks++;
 } else if (p[1] == 0x221008) {
  if (p[0] < 100 || p[0] > 128 || p[3] != 1 ||
      !sc_pool_output_tag_valid(p[21], SC_POOL_MODE(&b->core)) ||
      sc_pool_output_slot(p[21], SC_POOL_MODE(&b->core)) >= b->pool_count[1] ||
      !b->frame_continued || b->frame_output_seen || !b->frame_visible)
   goto bad;
  index = sc_pool_output_slot(p[21], SC_POOL_MODE(&b->core));
  if (b->core.sc8180x_recycle_output && p[21] != READ_ONCE(b->pool_output_tag[index]))
   goto bad;
  b->frame_output_slot = index;
  bit = BIT(index); index += SC_POOL_MAX;
  if (!b->pool[index].cpu || (b->pool_seen[1] & bit))
   goto bad;
  ret = sc_next_output(p, p[0], sid, lower_32_bits(b->pool[index].iova), b->pool[index].size, &b->format);
  if (ret == -EBADMSG) {
   b->frame_corruptions++;
   b->frame_corrupt_flags = p[8];
  }
  if (ret)
   goto bad;
  b->frame_picture = p[22];
  dma_rmb();
  sc_next_read_visible(b->frame_visible, b->pool[index].cpu, &b->format);
  b->pool_seen[1] |= bit;
  b->pool_verified++;
  if (b->core.sc8180x_recycle_output && p[21] >= 32)
   b->pool_reused_frames++;
  b->frame_output_seen = true;
  b->frame_outputs++;
  if (b->frame_picture == 1 || b->frame_picture == 8)
   b->frame_idr_outputs++;
  else
   b->frame_p_outputs++;
  complete(&b->frame_output_done);
 } else {
  goto bad;
 }
 return 0;
bad:
 dev_err(b->core.dev, "SC8180X frame reply rejected type=%#x bytes=%u sid=%u ret=%d; DMA held\n",
         p[1], p[0], sid, ret);
 print_hex_dump(KERN_ERR, "SC8180X frame: ", DUMP_PREFIX_NONE, 16, 4,
                p, min_t(u32, p[0], 192), false);
 return ret;
}

static int sc_check_pool_fbd(struct sc8180x_boot *b, const u32 *p)
{
	u32 stream, tag, slot, index, bit, alloc_len, expected;
	int ret = -EPROTO;
	if (p[0] < 100 || p[0] > 128)
		goto bad;
	stream = p[3];
	tag = p[21];
	if (stream > 1 || (stream == 0 && !b->single_stream_ubwc && tag < 32))
		goto bad;
	slot = (stream || b->single_stream_ubwc) ?
	       sc_pool_output_slot(tag, SC_POOL_MODE(&b->core)) : tag - 32;
	if (slot >= b->pool_count[stream] || slot >= SC_POOL_MAX)
		goto bad;
	if ((stream || b->single_stream_ubwc) && b->core.sc8180x_recycle_output &&
	    (!sc_pool_output_tag_valid(tag, SC_POOL_MODE(&b->core)) || tag != READ_ONCE(b->pool_output_tag[slot])))
		goto bad;
	index = stream * SC_POOL_MAX + slot;
	bit = BIT(slot);
	if (!b->pool[index].cpu || (b->pool_seen[stream] & bit))
		goto bad;
	expected = READ_ONCE(b->session_expected);
	alloc_len = b->pool[index].size;
	/* VP9 STOP can return an empty buffer with alloc_len set to zero.
	 * The queue tag and DMA address still identify the allocation.
	 */
	if (sc_codec_is_vpx(b->format.codec) && expected == HFI_MSG_SESSION_STOP &&
	    !p[12])
		alloc_len = 0;
	/* Observed coded STOP empty returns carry nonzero view metadata. Only
	 * ignore it after this fixture frame was verified and while STOP waits.
	 * Nonempty frame validation and every ownership/error field stay strict.
	 */
	ret = sc_pool_empty_reply_fields(p, p[0], READ_ONCE(b->session_owner_id), stream, tag,
				 lower_32_bits(b->pool[index].iova), alloc_len,
				 b->core.sc8180x_decode_test && SC_FRAME_DONE(b) &&
				 SC_FRAME_DONE(b) == READ_ONCE(b->frame_inputs) &&
				 (expected == HFI_MSG_SESSION_STOP ||
				  (b->core.sc8180x_eos_test && READ_ONCE(b->eos_armed))));
	if (ret)
		goto bad;
	b->pool_seen[stream] |= bit;
	b->pool_verified++;
	return 0;
bad:
	dev_err(b->core.dev, "SC8180X pool FBD rejected ret=%d size=%u; DMA retained\n", ret, p[0]);
	print_hex_dump(KERN_ERR, "SC8180X pool FBD: ", DUMP_PREFIX_NONE, 16, 4,
		       p, min_t(u32, p[0], 128), false);
	return ret;
}

/* Diagnostic copies only: no packet rejection, DMA ownership change or new
 * firmware command. Post-run userspace checks the exact saved reply fields.
 */
static void sc_cache_fbd(struct sc8180x_boot *b, const u32 *reply)
{
	u32 n, i;
	if (!b->capture_fbd)
		return;
	mutex_lock(&b->fbd_lock);
	n = b->fbd_count;
	if (n == ARRAY_SIZE(b->fbd)) {
		b->fbd_overflow = true;
		goto out;
	}
	b->fbd[n].owner = READ_ONCE(b->session_owner_id);
	b->fbd[n].bytes = reply[0];
	b->fbd[n].words = min_t(u32, reply[0] / sizeof(u32), ARRAY_SIZE(b->fbd[n].packet));
	for (i = 0; i < ARRAY_SIZE(b->output); i++) {
		if (b->core.sc8180x_fill_pool) {
			u32 base = i ? 0 : 32, slot = 0, index;

			if (i && b->core.sc8180x_recycle_output && reply[0] >= 100 &&
			    reply[3] == i && sc_pool_output_tag_valid(reply[21], SC_POOL_MODE(&b->core)))
				slot = sc_pool_output_slot(reply[21], SC_POOL_MODE(&b->core));
			else if (reply[0] >= 100 && reply[3] == i && reply[21] >= base &&
			    reply[21] - base < SC_POOL_MAX)
				slot = reply[21] - base;
			index = i * SC_POOL_MAX + slot;
			b->fbd[n].iovas[i] = lower_32_bits(READ_ONCE(b->pool[index].iova));
			b->fbd[n].sizes[i] = READ_ONCE(b->pool[index].size);
		} else {
			b->fbd[n].iovas[i] = lower_32_bits(READ_ONCE(b->output[i].iova));
			b->fbd[n].sizes[i] = READ_ONCE(b->output[i].size);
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
 struct iris_core *c=&b->core;
 u32 *reply=(u32 *)c->response_packet;
 bool sequence_change=reply[1]==HFI_MSG_EVENT_NOTIFY && reply[0]>=16 &&
                      reply[3]==HFI_EVENT_SESSION_SEQUENCE_CHANGED;
 bool release_ref = b->single_stream_ubwc && reply[1] == HFI_MSG_EVENT_NOTIFY &&
                    reply[0] >= 36 && reply[3] == 0x1000006;
 if(c->sc8180x_reorder && READ_ONCE(b->frame_armed) &&
    (sequence_change || release_ref || reply[1]==0x221007 || reply[1]==0x22100d ||
     (reply[1]==0x221008 && reply[0]>=100 && (reply[13] || (reply[8]&1) || (reply[8]&0x20000000))))) {
  int parsed=sc_async_message(b,reply);
  if(parsed)iris_sc_async_fault(READ_ONCE(b->active_session),parsed);
  iris_sc_async_wake(READ_ONCE(b->active_session));
  return parsed;
 }
	if (c->sc8180x_eos_test && READ_ONCE(b->eos_armed) &&
	    ((reply[1] == 0x221007 && reply[0] >= 36 && !reply[4]) ||
	     (reply[1] == 0x221008 && reply[0] >= 100 && (reply[8] & 1)))) {
		if (reply[1] == 0x221008) {
			b->session_fill_dones++;
			sc_cache_fbd(b, reply);
		}
		return sc_eos_message(b, reply);
	}
	if (c->sc8180x_decode_test &&
	    (sequence_change || reply[1] == 0x221007 || reply[1] == 0x22100d ||
	     (reply[1] == 0x221008 && reply[0] >= 100 && reply[13]))) {
		if (reply[1] == 0x221008) {
			b->session_fill_dones++;
			sc_cache_fbd(b, reply);
		}
		return sc_frame_message(b, reply);
	}
	if (reply[1] == 0x20001) {
		if (completion_done(&c->core_init_done) || reply[0] < 28 || reply[2] || !reply[3] ||
		    reply[4] != 0x1009 || !(reply[5] & BIT(1)))
			return -EPROTO;
		b->decode_codecs = reply[5];
	} else if (b->session_mode && (reply[1] == HFI_MSG_SYS_SESSION_INIT ||
				      reply[1] == HFI_MSG_SYS_SESSION_END)) {
		struct iris_inst *inst;
		u32 min_size = reply[1] == HFI_MSG_SYS_SESSION_INIT ? 20 : 16;
		if (reply[0] < min_size)
			return -EPROTO;
		/* Lookup under core->lock pairs with file release unlinking the
		 * instance. Existing IRQ users are waited out before host free;
		 * IRQs starting after unlink must never dereference a cached owner.
		 */
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		WRITE_ONCE(b->session_reply_error, reply[3]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    reply[1] != READ_ONCE(b->session_expected) ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
		if (reply[3])
			return -EREMOTEIO;
		iris_hfi_gen1_process_packet(c, c->response_packet);
		if (!completion_done(&inst->completion) || inst->state == IRIS_INST_ERROR)
			return -EPROTO;
		if (reply[1] == HFI_MSG_SYS_SESSION_INIT)
			b->session_opens++;
		else
			b->session_ends++;
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_PROPERTY_INFO) {
		struct iris_inst *inst;
		u32 output = 0, output2 = 0, persist = 0, scratch = 0, scratch1 = 0;
		u32 min_output = 0, min_output2 = 0;

		if (reply[0] < 52 || reply[0] > 1044 || (reply[0]/4-5)%8 || reply[3] != 1 || reply[4] != 0x202001)
			return -EPROTO;
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    READ_ONCE(b->session_expected) != HFI_MSG_SESSION_PROPERTY_INFO ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
        {
         u32 outputs[2],internals[5],counts[2];
         int parsed=sc_next_parse_requirements(reply,reply[0],&b->format,outputs,internals,counts);
         if(parsed)return parsed;
         /* Venus computes VP9 SCRATCH_1 (type 7) with 8-bit multipliers before
          * the first Profile 2 keyframe updates session bit_depth to 10 (+25..37.5%).
          * Headroom here keeps the keyframe sequence-change check sufficient so
          * firmware does not zero host OUTPUT/OUTPUT2 sizes before CONTINUE. */
         if (b->format.codec == SC_NEXT_VP9 && b->format.bit_depth == 10 &&
             internals[3]) {
          u32 padded = ALIGN(internals[3] * 2u, PAGE_SIZE);
          u32 limit = sc_internal_limit(&b->format, HFI_BUFFER_INTERNAL_SCRATCH_1);
          if (padded > internals[3] && padded <= limit)
           internals[3] = padded;
         }
         output=outputs[0];output2=outputs[1];persist=internals[1];scratch=internals[2];scratch1=internals[3];
         memcpy(c->sc_req_internal,internals,sizeof(internals));
         min_output=counts[0];min_output2=counts[1];
        }
		WRITE_ONCE(b->req_output, output);
		WRITE_ONCE(b->req_output2, output2);
		WRITE_ONCE(b->req_persist, persist);
		WRITE_ONCE(b->req_scratch, scratch);
		WRITE_ONCE(b->req_scratch1, scratch1);
		WRITE_ONCE(b->req_min_output, min_output);
		WRITE_ONCE(b->req_min_output2, min_output2);
		if (b->single_stream_ubwc) {
			u32 alloc_out = min_t(u32, max(min_output + 4u, 6u), SC_POOL_MAX);
			if (!min_output || min_output > SC_POOL_MAX || min_output2 || output2)
				return -EPROTO;
			WRITE_ONCE(b->req_min_output, alloc_out);
			min_output = alloc_out;
		} else if (c->sc8180x_fill_pool && (!min_output || min_output > SC_POOL_MAX ||
					   !min_output2 || min_output2 > SC_POOL_MAX)) {
			return -EPROTO;
		}
		c->sc_req_output[0]=output;c->sc_req_output[1]=output2;
 
 c->sc_req_count[0]=min_output;c->sc_req_count[1]=min_output2;
 b->session_queries++;
		complete(&inst->completion);
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_LOAD_RESOURCES) {
		struct iris_inst *inst;

		if (reply[0] < 16)
			return -EPROTO;
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		WRITE_ONCE(b->session_reply_error, reply[3]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    READ_ONCE(b->session_expected) != HFI_MSG_SESSION_LOAD_RESOURCES ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
		if (reply[3])
			return -EREMOTEIO;
		b->session_loads++;
		complete(&inst->completion);
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_START) {
		struct iris_inst *inst;

		if (reply[0] < 16)
			return -EPROTO;
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		WRITE_ONCE(b->session_reply_error, reply[3]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    READ_ONCE(b->session_expected) != HFI_MSG_SESSION_START ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
		if (reply[3])
			return -EREMOTEIO;
		b->session_starts++;
		complete(&inst->completion);
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_STOP) {
		struct iris_inst *inst;

		if (reply[0] < 16)
			return -EPROTO;
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		WRITE_ONCE(b->session_reply_error, reply[3]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    READ_ONCE(b->session_expected) != HFI_MSG_SESSION_STOP ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
		if (reply[3])
			return -EREMOTEIO;
		b->session_stops++;
		complete(&inst->completion);
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_RELEASE_RESOURCES) {
		struct iris_inst *inst;

		if (reply[0] < 16)
			return -EPROTO;
		inst = b->v4l2_mode ? iris_get_instance(c, reply[2]) : READ_ONCE(b->active_session);
		WRITE_ONCE(b->session_reply_type, reply[1]);
		WRITE_ONCE(b->session_reply_id, reply[2]);
		WRITE_ONCE(b->session_reply_error, reply[3]);
		if (!inst || inst != READ_ONCE(b->active_session) ||
		    READ_ONCE(b->session_expected) != HFI_MSG_SESSION_RELEASE_RESOURCES ||
		    reply[2] != inst->session_id || completion_done(&inst->completion))
			return -EPROTO;
		if (reply[3])
			return -EREMOTEIO;
		b->session_releases++;
		complete(&inst->completion);
		return 0;
	} else if (b->session_mode && reply[1] == HFI_MSG_SESSION_FILL_BUFFER) {
		if (!c->sc8180x_fill_buffers)
			return -EPROTO;
		if (reply[0] < 16)
			return -EPROTO;
		WRITE_ONCE(b->session_fill_dones, b->session_fill_dones + 1);
		sc_cache_fbd(b, reply);
		if (c->sc8180x_fill_pool)
			return sc_check_pool_fbd(b, reply);
		dev_info(c->dev,
			 "SC8180X session FILL_BUFFER_DONE size=%u sid=%#x dones=%u\n",
			 reply[0], reply[0] >= 12 ? reply[2] : 0, b->session_fill_dones);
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
			 "SC8180X session event id=%#x data=%#x,%#x ext=%#x size=%u events=%u\n",
			 event_id, data1, data2, ext, reply[0], b->session_events);
		if (!c->sc8180x_event_notify)
			return -EPROTO;
		if (event_id == HFI_EVENT_SYS_ERROR)
			return -EPROTO;
		if (event_id == HFI_EVENT_SESSION_ERROR) {
			u32 owner = READ_ONCE(b->session_owner_id);

			if (!owner || reply[2] != owner)
				return -EPROTO;
			return data1 == HFI_ERR_SESSION_UNSUPPORTED_PROPERTY ?
			       -EOPNOTSUPP : -EREMOTEIO;
		}
		return 0;
	} else if (b->session_mode) {
		/* These test instances have no vb2 context. Reject events and all
		 * unrelated replies before dispatch can enter streaming callbacks.
		 */
		dev_err(c->dev, "SC8180X session unexpected packet type=%#x size=%u w2=%#x w3=%#x w4=%#x\n",
			reply[1], reply[0], reply[0] >= 12 ? reply[2] : 0,
			reply[0] >= 16 ? reply[3] : 0, reply[0] >= 20 ? reply[4] : 0);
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
		for (i = 0; i < 50; i++) {
			ret = sc_consume_reply(b);
			if (ret == -ENODATA)
				break;
			if (ret)
				goto fault;
		}
		if (i == 50) {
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
	if (b->session_mode && READ_ONCE(b->session_expected) &&
	    b->packets != before && b->active_session &&
	    completion_done(&b->active_session->completion))
		complete(&b->session_done);
	return IRQ_HANDLED;
fault:
	WRITE_ONCE(b->irq_error, ret);
 if(c->sc8180x_reorder){
  complete(&b->frame_input_done);complete(&b->frame_sequence_done);
  iris_sc_async_fault(READ_ONCE(b->active_session),ret);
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

static int sc_session_command(struct sc8180x_boot *b, struct iris_inst *inst, bool open)
{
	struct iris_core *c = &b->core;
	int ret;
	if (READ_ONCE(b->irq_error) || c->state != IRIS_CORE_INIT)
		return -EIO;
	WRITE_ONCE(b->active_session, inst);
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, open ? HFI_MSG_SYS_SESSION_INIT : HFI_MSG_SYS_SESSION_END);
	dev_info(c->dev, "SC8180X session id=%u %s BEGIN; IRQ reply required\n",
		 inst->session_id, open ? "INIT" : "END");
	mutex_lock(&c->lock);
	ret = open ? iris_hfi_gen1_session_open_locked(inst) :
		     iris_hfi_gen1_session_close_locked(inst);
	mutex_unlock(&c->lock);
	if (ret)
		return ret;
	/* The IRQ dispatcher takes inst->lock. Preserve the caller's lock
	 * contract while allowing it to complete and drain this reply.
	 */
	mutex_unlock(&inst->lock);
	ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) || inst->state == IRIS_INST_ERROR ||
	    READ_ONCE(b->session_reply_type) != READ_ONCE(b->session_expected) ||
	    READ_ONCE(b->session_reply_id) != inst->session_id ||
	    READ_ONCE(b->session_reply_error))
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	ret = iris_inst_change_state(inst, open ? IRIS_INST_INIT : IRIS_INST_DEINIT);
	if (!ret)
		inst->hfi_session_opened = open;
	dev_info(c->dev, "SC8180X session id=%u %s END ret=%d; opens=%u ends=%u\n",
		 inst->session_id, open ? "INIT" : "END", ret, b->session_opens, b->session_ends);
	return ret;
}

static int sc_session_cycles(struct sc8180x_boot *b)
{
	struct iris_core *c = &b->core;
	u32 round;
	u64 count;
	int ret;
	b->irq_quiet = false;
	for (round = 0; round < ARRAY_SIZE(b->sessions); round++) {
		struct iris_inst *inst = c->iris_platform_data->get_instance();
		if (!inst)
			return -ENOMEM;
		/* Retain every instance, including uncertain/ended sessions, until
		 * reboot. IRQ lookup never observes freed or reused session memory.
		 */
		b->sessions[round] = inst;
		inst->core = c;
		inst->session_id = round + 1;
		inst->domain = DECODER;
		inst->codec = V4L2_PIX_FMT_H264;
		inst->state = IRIS_INST_DEINIT;
		mutex_init(&inst->lock);
		mutex_init(&inst->ctx_q_lock);
		init_completion(&inst->completion);
		init_completion(&inst->flush_completion);
		INIT_LIST_HEAD(&inst->list);
		mutex_lock(&c->lock);
		list_add_tail(&inst->list, &c->instances);
		mutex_unlock(&c->lock);
		mutex_lock(&inst->lock);
		ret = sc_session_command(b, inst, true);
		if (!ret)
			ret = sc_session_command(b, inst, false);
		mutex_unlock(&inst->lock);
		if (ret)
			return ret;
		b->session_rounds++;
	}
	count = READ_ONCE(b->irq_count);
	msleep(250);
	b->irq_quiet = count == READ_ONCE(b->irq_count) && !READ_ONCE(b->irq_error);
	return b->irq_quiet ? 0 : -EAGAIN;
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

static int sc_wait_config_queue(struct sc8180x_boot *b)
{
	struct iris_hfi_queue_header *qhdr = b->core.command_queue.qhdr;
	unsigned int tries;
	int ret;

	for (tries = 0; tries < 500; tries++) {
		ret = READ_ONCE(b->irq_error);
		if (ret)
			return ret;
		if (READ_ONCE(qhdr->read_idx) == READ_ONCE(qhdr->write_idx))
			return 0;
		msleep(10);
	}
	return -ETIMEDOUT;
}

static int sc_send_vpx_property(struct sc8180x_boot *b, u32 *words, u32 bytes)
{
	struct iris_core *c = &b->core;
	int ret = READ_ONCE(b->irq_error);

	if (ret)
		return ret;
	WRITE_ONCE(b->last_config_port, words[5]);
	WRITE_ONCE(b->last_config_property, words[4]);
	dev_info(c->dev, "SC8180X VPx config sid=%u property=%#x port=%u BEGIN\n",
		 words[2], words[4], words[5]);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, words, bytes);
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_config_queue(b);
	if (!ret) {
		/* SET_PROPERTY has no success reply. Leave time for a delayed
		 * session error before publishing the next property. */
		msleep(SC_VPX_PROPERTY_OBSERVE_MS);
		ret = READ_ONCE(b->irq_error);
	}
	dev_info(c->dev, "SC8180X VPx config sid=%u property=%#x port=%u ret=%d\n",
		 words[2], words[4], words[5], ret);
	return ret;
}

static int sc_sys_set_ubwc_config(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 hbb = READ_ONCE(sc_ubwc_hbb);
	u32 channels = READ_ONCE(sc_ubwc_channels);
	u32 mal = READ_ONCE(sc_ubwc_mal);
	u32 override = 0;
	u32 pkt[14] = { 56, 0x10005, 1, 0x8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	int ret;

	if (!hbb && !channels && !mal && (b->single_stream_ubwc || READ_ONCE(sc_test_ubwc_probe))) {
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
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = sc_wait_config_queue(b);
	mutex_lock(&inst->lock);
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

static int sc_session_config(struct sc8180x_boot *b, struct iris_inst *inst)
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
        {24, {24,0x11001,0,1,HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER,HFI_OUTPUT_ORDER_DECODE}},
	};
	/* VPx bring-up uses the firmware's normal display order. Keep the
	 * decode-order request for the existing H.264 and HEVC VA paths. */
	bool decode_order = sc_codec_uses_decode_order(b->format.codec);
	bool size_after_split = sc_codec_is_vpx(b->format.codec);
	unsigned int i, num_properties = ARRAY_SIZE(pkts) - !decode_order;
	int ret = 0;

	if (!c->sc8180x_session_config)
		return 0;
	if (c->sc8180x_present && decode_order &&
	    (!inst->display_delay_enable || inst->display_delay))
		return -EOPNOTSUPP;
	if (!qhdr)
		return -EIO;
	if (b->single_stream_ubwc) {
		struct {
			u32 bytes;
			u32 words[8];
		} upkts[] = {
			{32, {32, 0x11001, inst->session_id, 1, 0x1001, 1, b->format.width, b->format.height}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003, 2, SC_HFI_FORMAT_NV12_UBWC}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003001, 2, 1}},
			{28, {28, 0x11001, inst->session_id, 1, 0x1003001, 3, 0}},
			{24, {24, 0x11001, inst->session_id, 1, HFI_PROPERTY_PARAM_VDEC_OUTPUT_ORDER, HFI_OUTPUT_ORDER_DECODE}},
		};
		unsigned int ucount = ARRAY_SIZE(upkts) - !decode_order;

		mutex_unlock(&inst->lock);
		for (i = 0; i < ucount; i++) {
			ret = sc_send_vpx_property(b, upkts[i].words, upkts[i].bytes);
			if (ret)
				break;
		}
		mutex_lock(&inst->lock);
		if (!ret)
			ret = READ_ONCE(b->irq_error);
		if (!ret)
			WRITE_ONCE(b->session_configs, b->session_configs + 1);
		dev_info(c->dev,
			 "SC8180X session id=%u SET_PROPERTY ubwc config output_order=%s ret=%d configs=%u\n",
			 inst->session_id, decode_order ? "decode" : "default", ret, b->session_configs);
		return ret;
	}
	pkts[INPUT_SIZE].words[6] = pkts[OUTPUT2_SIZE].words[6] = b->format.width;
	pkts[INPUT_SIZE].words[7] = pkts[OUTPUT2_SIZE].words[7] = b->format.height;
	if (b->format.bit_depth == 10) {
		pkts[DPB_FORMAT].words[6] = SC_HFI_FORMAT_TP10_UBWC;
		pkts[OUTPUT2_FORMAT].words[6] = SC_HFI_FORMAT_P010;
		pkts[OUTPUT2_CONSTRAINTS].words[7] = 256;
		pkts[OUTPUT2_CONSTRAINTS].words[11] = 256;
	}
	for (i = 0; i < num_properties; i++)
		pkts[i].words[2] = inst->session_id;
	mutex_unlock(&inst->lock);
	if (!decode_order || b->format.bit_depth == 10) {
		for (i = 0; i < num_properties; i++) {
			if (size_after_split && i == OUTPUT2_SIZE)
				continue;
			ret = sc_send_vpx_property(b, pkts[i].words, pkts[i].bytes);
			if (ret)
				break;
		}
		/* The VP9 firmware rejected the early OUTPUT2 FRAME_SIZE.
		 * Try it after the same split-mode transition used by msm_vidc.
		 */
		if (!ret && size_after_split)
			ret = sc_send_vpx_property(b, pkts[OUTPUT2_SIZE].words,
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
		mutex_unlock(&c->lock);
		if (!ret)
			ret = sc_wait_config_queue(b);
	}
	mutex_lock(&inst->lock);
	if (!ret)
		ret = READ_ONCE(b->irq_error);
	if (!ret)
		WRITE_ONCE(b->session_configs, b->session_configs + 1);
	dev_info(c->dev,
		 "SC8180X session id=%u SET_PROPERTY split config output_order=%s ret=%d configs=%u\n",
		 inst->session_id, decode_order ? "decode" : "default", ret, b->session_configs);
	return ret;
}

static int sc_session_query(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {20, 0x211009, 0, 1, 0x202001};
	int ret;

	if (!c->sc8180x_buffer_query)
		return 0;
	ret = READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, HFI_MSG_SESSION_PROPERTY_INFO);
	dev_info(c->dev, "SC8180X session id=%u GET BUFFER_REQUIREMENTS BEGIN\n",
		 inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(b->session_reply_type) != HFI_MSG_SESSION_PROPERTY_INFO ||
	    READ_ONCE(b->session_reply_id) != inst->session_id)
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	dev_info(c->dev,
		 "SC8180X session id=%u GET BUFFER_REQUIREMENTS END output=%u output2=%u scratch=%u/%u/%u queries=%u\n",
		 inst->session_id, b->req_output, b->req_output2,
		 c->sc_req_internal[2], c->sc_req_internal[3], c->sc_req_internal[4],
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

static void sc_internal_free(struct sc8180x_boot *b)
{
	unsigned int i;
	/* A consumed command or a failed shutdown does not return DMA ownership. */
	if (b->dma_owned)
		return;

	if (b->frame_input)
		dma_free_coherent(b->core.dev, SC_FRAME_INPUT_SIZE, b->frame_input, b->frame_input_iova);
	b->frame_input = NULL;
 kvfree(b->frame_visible);b->frame_visible=NULL;
	b->frame_input_iova = 0;
	for (i = 0; i < ARRAY_SIZE(b->internal); i++) {
		if (b->internal[i].cpu)
			dma_free_coherent(b->core.dev, b->internal[i].size,
					  b->internal[i].cpu, b->internal[i].iova);
		b->internal[i].cpu = NULL;
		b->internal[i].iova = 0;
		b->internal[i].size = 0;
		b->internal[i].type = 0;
	}
	for (i = 0; i < ARRAY_SIZE(b->output); i++) {
		if (b->output[i].cpu)
			dma_free_coherent(b->core.dev, b->output[i].size,
					  b->output[i].cpu, b->output[i].iova);
		b->output[i].cpu = NULL;
		b->output[i].iova = 0;
		b->output[i].size = 0;
		b->output[i].type = 0;
	}
	for (i = 0; i < ARRAY_SIZE(b->pool); i++) {
		struct sc_pool_buffer *buf = &b->pool[i];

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

static int sc_session_internal(struct sc8180x_boot *b, struct iris_inst *inst)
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
	unsigned int i, tries, last=0;
	int ret = 0;

	if (!c->sc8180x_internal_buffers)
		return 0;
	if (!qhdr)
		return -EIO;
 memcpy(sizes,c->sc_req_internal,sizeof(sizes));
 for(i=0;i<ARRAY_SIZE(sizes);i++) {
  if(sizes[i]>sc_internal_limit(&b->format,types[i]))return -E2BIG;
  if(sizes[i])last=i;
 }
	if (b->dma_owned)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(b->internal); i++)
		if (b->internal[i].cpu)
			return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if(!sizes[i])continue;
        b->internal[i].type = types[i];
		b->internal[i].size = sizes[i];
		b->internal[i].cpu = dma_alloc_coherent(c->dev, sizes[i],
							&b->internal[i].iova, GFP_KERNEL);
		if (!b->internal[i].cpu || b->internal[i].iova > U32_MAX ||
		    !sc_next_dma_range(lower_32_bits(b->internal[i].iova), sizes[i],
				      sc_internal_limit(&b->format, types[i]))) {
			ret = -ENOMEM;
			goto out;
		}
	}
	WRITE_ONCE(b->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		if(!sizes[i])continue;
		u32 pkt[9] = {
			36, 0x11002, inst->session_id, types[i], sizes[i], 0, sizes[i], 1,
			(u32)b->internal[i].iova
		};

		if (i == last)
			ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		else
			ret = iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
	}
	mutex_unlock(&c->lock);
	if (!ret) {
		for (tries = 0; tries < 500; tries++) {
			if (READ_ONCE(qhdr->read_idx) == READ_ONCE(qhdr->write_idx))
				break;
			if (READ_ONCE(b->irq_error)) {
				ret = READ_ONCE(b->irq_error);
				break;
			}
			msleep(10);
		}
		if (!ret && READ_ONCE(qhdr->read_idx) != READ_ONCE(qhdr->write_idx))
			ret = -ETIMEDOUT;
	}
	mutex_lock(&inst->lock);
	if (!ret)
		WRITE_ONCE(b->session_internals, b->session_internals + 1);
out:
	if (ret)
		sc_internal_free(b);
	dev_info(c->dev, "SC8180X session id=%u SET_BUFFERS internal ret=%d internals=%u\n",
		 inst->session_id, ret, b->session_internals);
	return ret;
}

static int sc_session_output(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	static const u32 types[] = { HFI_BUFFER_OUTPUT, HFI_BUFFER_OUTPUT2 };
	u32 sizes[2];
	unsigned int i, tries;
	int ret = 0;

	if (!c->sc8180x_output_buffers)
		return 0;
	if (!qhdr)
		return -EIO;
	sizes[0] = READ_ONCE(b->req_output);
	sizes[1] = READ_ONCE(b->req_output2);
	if (!sizes[0] || sizes[0] > SC_NEXT_MAX_ALLOCATION || sizes[1] < sc_format_linear_bytes(&b->format) || sizes[1] > SC_NEXT_MAX_ALLOCATION)
		return -EPROTO;
	for (i = 0; i < ARRAY_SIZE(b->output); i++)
		if (b->output[i].cpu)
			return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		b->output[i].type = types[i];
		b->output[i].size = sizes[i];
		b->output[i].cpu = dma_alloc_coherent(c->dev, sizes[i],
						      &b->output[i].iova, GFP_KERNEL);
		if (!b->output[i].cpu || b->output[i].iova < 0x25800000 ||
		    b->output[i].iova >= 0xdf000000 || b->output[i].iova > U32_MAX) {
			ret = -ENOMEM;
			goto out;
		}
	}
	WRITE_ONCE(b->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		u32 pkt[10] = {
			40, 0x11002, inst->session_id, types[i], sizes[i], 0, sizes[i], 1,
			(u32)b->output[i].iova, 0
		};

		if (i + 1 == ARRAY_SIZE(types))
			ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		else
			ret = iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
	}
	mutex_unlock(&c->lock);
	if (!ret) {
		for (tries = 0; tries < 500; tries++) {
			if (READ_ONCE(qhdr->read_idx) == READ_ONCE(qhdr->write_idx))
				break;
			if (READ_ONCE(b->irq_error)) {
				ret = READ_ONCE(b->irq_error);
				break;
			}
			msleep(10);
		}
		if (!ret && READ_ONCE(qhdr->read_idx) != READ_ONCE(qhdr->write_idx))
			ret = -ETIMEDOUT;
	}
	mutex_lock(&inst->lock);
	if (!ret)
		WRITE_ONCE(b->session_outputs, b->session_outputs + 1);
out:
	if (ret)
		sc_internal_free(b);
	dev_info(c->dev, "SC8180X session id=%u SET_BUFFERS output ret=%d outputs=%u\n",
		 inst->session_id, ret, b->session_outputs);
	return ret;
}

static int sc_session_load(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {12, 0x211001, 0};
	int ret;

	if (!c->sc8180x_load_resources)
		return 0;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, HFI_MSG_SESSION_LOAD_RESOURCES);
	dev_info(c->dev, "SC8180X session id=%u LOAD_RESOURCES BEGIN\n", inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(b->session_reply_type) != HFI_MSG_SESSION_LOAD_RESOURCES ||
	    READ_ONCE(b->session_reply_id) != inst->session_id ||
	    READ_ONCE(b->session_reply_error))
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	dev_info(c->dev, "SC8180X session id=%u LOAD_RESOURCES END loads=%u\n",
		 inst->session_id, b->session_loads);
	return 0;
}

static int sc_session_start(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {12, 0x211002, 0};
	int ret;

	if (!c->sc8180x_session_start)
		return 0;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, HFI_MSG_SESSION_START);
	dev_info(c->dev, "SC8180X session id=%u START BEGIN\n", inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(b->session_reply_type) != HFI_MSG_SESSION_START ||
	    READ_ONCE(b->session_reply_id) != inst->session_id ||
	    READ_ONCE(b->session_reply_error))
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	dev_info(c->dev, "SC8180X session id=%u START END starts=%u\n",
		 inst->session_id, b->session_starts);
	return 0;
}

static int sc_session_stop(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {12, 0x211003, 0};
	int ret;

	if (!c->sc8180x_session_stop)
		return 0;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, HFI_MSG_SESSION_STOP);
	dev_info(c->dev, "SC8180X session id=%u STOP BEGIN\n", inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(b->session_reply_type) != HFI_MSG_SESSION_STOP ||
	    READ_ONCE(b->session_reply_id) != inst->session_id ||
	    READ_ONCE(b->session_reply_error))
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	dev_info(c->dev, "SC8180X session id=%u STOP END stops=%u\n",
		 inst->session_id, b->session_stops);
	return 0;
}

static int sc_session_release(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	u32 pkt[] = {12, 0x21100c, 0};
	int ret;

	if (!c->sc8180x_release_resources)
		return 0;
	pkt[2] = inst->session_id;
	reinit_completion(&inst->completion);
	reinit_completion(&b->session_done);
	WRITE_ONCE(b->session_expected, HFI_MSG_SESSION_RELEASE_RESOURCES);
	dev_info(c->dev, "SC8180X session id=%u RELEASE_RESOURCES BEGIN\n", inst->session_id);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
	mutex_unlock(&c->lock);
	if (!ret)
		ret = wait_for_completion_timeout(&b->session_done, msecs_to_jiffies(5000)) ?
		      0 : -ETIMEDOUT;
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		return READ_ONCE(b->irq_error);
	if (ret)
		return ret;
	if (!completion_done(&inst->completion) ||
	    READ_ONCE(b->session_reply_type) != HFI_MSG_SESSION_RELEASE_RESOURCES ||
	    READ_ONCE(b->session_reply_id) != inst->session_id ||
	    READ_ONCE(b->session_reply_error))
		return -EPROTO;
	WRITE_ONCE(b->session_expected, 0);
	dev_info(c->dev, "SC8180X session id=%u RELEASE_RESOURCES END releases=%u\n",
		 inst->session_id, b->session_releases);
	return 0;
}

/* Caller holds session_lock and inst->lock, after both EBD/FBD, SHA and the
 * CAPTURE copy. Temporarily quiesce the IRQ before updating its ownership map.
 * No core/instance mutex is held while disable_irq waits for the thread.
 */
static int sc_session_requeue_output(struct sc8180x_boot *b, struct iris_inst *inst)
{
 struct iris_core *c = &b->core;
 u32 slot = READ_ONCE(b->frame_output_slot), tag, index;
 u32 packet[11] = {44, 0x211005, inst->session_id, 1, 0, b->req_output2, 0, 0, 0, 0, 0};
 int ret;
 if (!c->sc8180x_recycle_output)
  return 0;
 if (!b->dma_owned || slot >= b->pool_count[1] || slot >= SC_POOL_MAX ||
     !b->frame_input_seen || !b->frame_output_seen || !b->frame_inputs ||
     SC_FRAME_DONE(b) != b->frame_inputs || !b->frame_session_inputs ||
     b->frame_session_inputs > (c->sc8180x_stream_test ? SC_STREAM_LIMIT(c) : 24u) || b->session_failed)
  return -EPROTO;
 index = SC_POOL_MAX + slot;
 mutex_unlock(&inst->lock);
 disable_irq(b->irq);
 ret = READ_ONCE(b->irq_error);
 if (!ret)ret = sc_pool_next_tag(b->pool_output_tag[slot],SC_POOL_MODE(c),&tag);
 if (!ret && (!(b->pool_seen[1] & BIT(slot)) || !b->pool[index].cpu ||
              b->pool[index].size != b->req_output2 ||
              !sc_pool_output_tag_valid(tag, SC_POOL_MODE(c))))
  ret = -EPROTO;
 if (!ret) {
  /* Never roll ownership back on a later publication error: retain DMA. */
  WRITE_ONCE(b->pool_output_tag[slot], tag);
  b->pool_seen[1] &= ~BIT(slot);
 }
 enable_irq(b->irq);
 if (!ret) {
  packet[7] = tag;
  packet[8] = lower_32_bits(b->pool[index].iova);
  mutex_lock(&c->lock);
  ret = iris_hfi_queue_cmd_write_locked(c, packet, sizeof(packet));
  mutex_unlock(&c->lock);
  if (!ret) {
   b->pool_submitted++;
   b->pool_requeues++;
   dev_info(c->dev, "SC8180X OUTPUT2 requeue slot=%u tag=%u iova=%#x total=%u reused_frames=%u\n",
            slot, tag, packet[8], b->pool_requeues, READ_ONCE(b->pool_reused_frames));
  }
 }
 mutex_lock(&inst->lock);
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 return ret;
}

static int sc_session_frame_preload(struct sc8180x_boot *b, struct iris_inst *inst)
{
 struct iris_core *c = &b->core;
 struct iris_hfi_queue_header *q = c->command_queue.qhdr;
 u32 packets[SC_FRAME_PRELOAD_WORDS], at, bytes, tries;
 int ret = 0;
 if (!c->sc8180x_decode_test)
  return 0;
 BUILD_BUG_ON(sizeof(diag_h264_color) != SC_FRAME_CODED_SIZE);
 if (!q || b->dma_owned || b->frame_input || !b->req_min_output || b->req_min_output > SC_POOL_MAX ||
     (!b->single_stream_ubwc && (!b->req_min_output2 || b->req_min_output2 > SC_POOL_MAX)))
  return -EPROTO;
 if (!b->frame_visible)
  b->frame_visible = kvzalloc(b->format.visible_size, GFP_KERNEL);
 if (!b->frame_visible)
  return -ENOMEM;
 b->frame_input = dma_alloc_coherent(c->dev, SC_FRAME_INPUT_SIZE, &b->frame_input_iova, GFP_KERNEL);
 if (!b->frame_input || b->frame_input_iova < 0x25800000 ||
     b->frame_input_iova > 0xdf000000 - SC_FRAME_INPUT_SIZE)
  return -ENOMEM;
 if (c->sc8180x_v4l2_bridge)
  memset(b->frame_input, 0, SC_FRAME_INPUT_SIZE);
 else
  memcpy(b->frame_input, diag_h264_color, sizeof(diag_h264_color));
 b->frame_armed = b->frame_sequence_seen = b->frame_input_seen = b->frame_output_seen = false;
 b->frame_continued = b->frame_ack_seen = false;
 b->frame_session_inputs = 0;
 b->imported_frames = b->handed_off = b->handed_back = b->output2_peak_pending = 0;
 memset(&b->times, 0, sizeof(b->times));
 memset(&b->pipe,0,sizeof(b->pipe));
 b->pipe_input_token=0;b->output_generation_highwater=0;
 b->host_drain_pending = false;
 b->host_drain_input = 0;
 b->eos_armed = b->eos_ebd_seen = b->eos_fbd_seen = false;
 b->frame_coded_bytes = SC_FRAME_CODED_SIZE;
 b->frame_picture = 1;
 b->frame_output_slot = SC_POOL_MAX;
 reinit_completion(&b->frame_sequence_done);
 reinit_completion(&b->frame_input_done);
 reinit_completion(&b->frame_output_done);
 {
  u32 total_words = SC_FRAME_PRELOAD_WORDS;
  if (b->single_stream_ubwc) {
   u32 up[29] = {
    24, 0x11001, inst->session_id, 1, 0x2002, 1,
    32, 0x11001, inst->session_id, 1, 0x201001, 1, 4, 4,
    32, 0x11001, inst->session_id, 1, 0x201001, 2, b->req_min_output, b->req_min_output,
    28, 0x11001, inst->session_id, 1, 0x20100c, 2, b->req_output,
   };
   memcpy(packets, up, sizeof(up));
   total_words = ARRAY_SIZE(up);
  } else {
   sc_frame_preload(packets, inst->session_id);
   packets[20]=packets[21]=b->req_min_output;
   packets[28]=packets[29]=b->req_min_output2;
   packets[36]=b->req_output;packets[43]=b->req_output2;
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
 }
 mutex_unlock(&c->lock);
 for (tries = 0; !ret && tries < 500; tries++) {
  if (READ_ONCE(b->irq_error)) {ret = READ_ONCE(b->irq_error); break;}
  if (READ_ONCE(q->read_idx) == READ_ONCE(q->write_idx))
   break;
  msleep(10);
 }
 if (!ret && READ_ONCE(q->read_idx) != READ_ONCE(q->write_idx))
  ret = -ETIMEDOUT;
 mutex_lock(&inst->lock);
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 if (!ret)
  b->frame_preloads++;
 return ret;
}

static int sc_session_frame(struct sc8180x_boot *b, struct iris_inst *inst)
{
 struct iris_core *c = &b->core;
 u32 packet[15], resume[3] = {12,0x21100d,inst->session_id};
 bool first = !READ_ONCE(b->frame_armed);
 int ret;
 if (!c->sc8180x_decode_test)
  return 0;
 if (!b->frame_input || !b->frame_visible || !b->dma_owned ||
     !b->pool_count[0] || !b->pool_count[1] || b->pool_count[0] > SC_POOL_MAX || b->pool_count[1] > SC_POOL_MAX ||
     b->frame_inputs != SC_FRAME_DONE(b) ||
     (!first && (!c->sc8180x_multi_frame ||
                 b->frame_session_inputs >= (c->sc8180x_stream_test ? SC_STREAM_LIMIT(c) : c->sc8180x_recycle_output ? 24u : 4u) ||
                 !b->frame_input_seen || !b->frame_output_seen)))
  return -EPROTO;
 if (!first) {
  b->frame_input_seen = b->frame_output_seen = false;
  b->frame_output_slot = SC_POOL_MAX;
  reinit_completion(&b->frame_input_done);
  reinit_completion(&b->frame_output_done);
 }
 if (!c->sc8180x_stream_test)
  b->frame_coded_bytes = sc_frame_coded_bytes(SC_FRAME_MODE(c), b->frame_session_inputs);
 b->frame_picture = c->sc8180x_ip_stream && b->frame_session_inputs ? 2 : 1;
 if (!b->frame_coded_bytes || b->frame_coded_bytes > SC_FRAME_INPUT_SIZE)
  return -EPROTO;
 sc_frame_empty(packet, inst->session_id, lower_32_bits(b->frame_input_iova));
 packet[10] = b->frame_coded_bytes;
 WRITE_ONCE(b->frame_armed, true);
 mutex_unlock(&inst->lock);
 mutex_lock(&c->lock);
 ret = iris_hfi_queue_cmd_write_locked(c, packet, sizeof(packet));
 mutex_unlock(&c->lock);
 if (!ret) {
  b->frame_inputs++;
  b->frame_session_inputs++;
 }
 if (!ret && first)
  ret = wait_for_completion_timeout(&b->frame_sequence_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 if (!ret && !READ_ONCE(b->frame_sequence_seen))
  ret = -EPROTO;
 if (!ret && first) {
  /* Identical subsequent IDRs must not change sequence or repeat CONTINUE. */
  WRITE_ONCE(b->frame_continued, true);
  mutex_lock(&c->lock);
  ret = iris_hfi_queue_cmd_write_locked(c, resume, sizeof(resume));
  mutex_unlock(&c->lock);
  if (!ret)
   b->frame_continues++;
 }
 if (!ret)
  ret = wait_for_completion_timeout(&b->frame_output_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
 if (!ret)
  ret = wait_for_completion_timeout(&b->frame_input_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 if (!ret && (!READ_ONCE(b->frame_input_seen) || !READ_ONCE(b->frame_output_seen)))
  ret = -EPROTO;
 if (!ret) {
  sha256(b->frame_visible, b->format.visible_size, b->frame_digest);
  if (!c->sc8180x_stream_test &&
      memcmp(b->frame_digest, sc_frame_reference_at(SC_FRAME_MODE(c), b->frame_session_inputs - 1), SHA256_DIGEST_SIZE))
   ret = -EBADMSG;
  else {
   b->frame_completed++;
   if (!c->sc8180x_stream_test)
    b->frame_verified++;
  }
 }
 mutex_lock(&inst->lock);
 b->frame_result = ret;
 dev_info(c->dev, "SC8180X frame id=%u ret=%d inputs=%u ebd=%u outputs=%u completed=%u verified=%u sha256=%*phN\n",
          inst->session_id, ret, b->frame_inputs, b->frame_ebds, b->frame_outputs,
          b->frame_completed, b->frame_verified, SHA256_DIGEST_SIZE, b->frame_digest);
 return ret;
}

/* Input and CAPTURE are host-owned coherent vb2 mappings. Firmware only sees
 * the tested private pools; never retain a vb2 pointer across a failed command.
 */
int iris_sc_v4l2_decode_buffer(struct iris_inst *inst, const void *input,
                             unsigned long input_size, void *capture, unsigned long capture_size)
{
 struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
 u8 expected[SHA256_DIGEST_SIZE];
 const struct sc_motion_reference *reference;
 int ret = 0;
 mutex_lock(&b->session_lock);
 mutex_lock(&inst->lock);
 b->bridge_jobs++;
 reference = sc_frame_test_reference(SC_FRAME_MODE(inst->core), b->frame_session_inputs);
 if (!inst->core->sc8180x_v4l2_bridge || !iris_sc_boot_ready(inst->core) ||
     (inst->core->sc8180x_host_drain && b->host_drain_pending) ||
     b->active_session != inst || !inst->hfi_session_opened || !b->frame_input ||
     !input || !capture || !input_size || input_size > SC_FRAME_INPUT_SIZE ||
     (inst->core->sc8180x_stream_test ? b->frame_session_inputs >= SC_STREAM_LIMIT(inst->core) :
      input_size != sc_frame_coded_bytes(SC_FRAME_MODE(inst->core), b->frame_session_inputs)) ||
     capture_size < b->format.capture_size) {
  ret = -EINVAL;
  goto out;
 }
 /* Validate the private snapshot that firmware will read, so a userspace
  * change to the queued MMAP buffer cannot race the fixture hash check.
  */
 memcpy(b->frame_input, input, input_size);
 sha256(b->frame_input, input_size, b->bridge_input_digest);
 if (!inst->core->sc8180x_stream_test) {
  if (reference)
   memcpy(expected, reference->input_sha, SHA256_DIGEST_SIZE);
  else
   sha256(diag_h264_color, sizeof(diag_h264_color), expected);
  if (memcmp(b->bridge_input_digest, expected, SHA256_DIGEST_SIZE)) {
   ret = -EINVAL;
   goto out;
  }
 }
 b->bridge_copied++;
 if (inst->core->sc8180x_stream_test)
  b->frame_coded_bytes = input_size;
 ret = sc_session_frame(b, inst);
 if (!ret) {
  inst->sc_format=b->format;
  sc_next_write_nv12(capture, b->frame_visible, &b->format);
  ret = sc_session_requeue_output(b, inst);
  if (!ret)
   b->bridge_completed++;
  inst->sc_frame_keyframe = b->frame_picture == 1 || b->frame_picture == 8;
 }
out:
 if (ret) {
  b->bridge_errors++;
  WRITE_ONCE(b->session_failed, true);
  WRITE_ONCE(b->session_result, ret);
 }
 mutex_unlock(&inst->lock);
 mutex_unlock(&b->session_lock);
 return ret;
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
	if (!sc_format_above_1080p(f))
		return false;
	if (f->bit_depth == 10)
		return f->codec == SC_NEXT_HEVC || f->codec == SC_NEXT_VP9;
	return f->bit_depth == 8 &&
	       (f->codec == SC_NEXT_H264 || f->codec == SC_NEXT_HEVC ||
		f->codec == SC_NEXT_VP9 || f->codec == SC_NEXT_VP8);
}

static int sc_session_fill_pool(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	u32 counts[2] = { b->req_min_output, b->req_min_output2 };
	u32 sizes[2] = { b->req_output, b->req_output2 };
	u32 stream, slot, index, sent = 0, total = counts[0] + counts[1], tries;
	bool try_cached = sc_cached_output2 && c->sc8180x_reorder &&
			  b->format.codec == SC_NEXT_VP9 && b->format.bit_depth == 8 &&
			  sc_format_above_1080p(&b->format);
	bool try_import = inst->sc_import_output2[0] != NULL;
	bool try_export = inst->sc_output2_export;
	bool ubwc = b->single_stream_ubwc;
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
	if (try_import && (ubwc || b->format.codec != SC_NEXT_VP9 || counts[1] != SC_IMPORT_COUNT))
		return -EOPNOTSUPP;
	if ((try_import || try_export) &&
	    ((ubwc ? counts[0] : counts[1]) < 2 ||
	     !sc_handoff_layout(&b->format, try_export, ubwc) ||
	     (try_import && sizes[1] != b->format.capture_size)))
		return -EOPNOTSUPP;
	if (!sizes[0] || sizes[0] > SC_NEXT_MAX_ALLOCATION ||
	    (!ubwc && (sizes[1] < sc_format_linear_bytes(&b->format) || sizes[1] > SC_NEXT_MAX_ALLOCATION)))
		return -EPROTO;
	if (!qhdr || !counts[0] || counts[0] > SC_POOL_MAX ||
	    (!ubwc && (!counts[1] || counts[1] > SC_POOL_MAX)))
		return -EPROTO;
	b->pool_count[0] = b->pool_count[1] = 0;
	b->pool_seen[0] = b->pool_seen[1] = 0;
	b->pool_user_mask = 0;
	for (stream = 0; stream < nstreams; stream++) {
		b->pool_count[stream] = counts[stream];
		b->pool_seen[stream] = 0;
		for (slot = 0; slot < counts[stream]; slot++) {
			struct sc_pool_buffer *buf = &b->pool[stream * SC_POOL_MAX + slot];

			if (stream || ubwc)
				b->pool_output_tag[slot] = slot;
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
			if ((stream || ubwc || (READ_ONCE(sc_test_ubwc_probe) && b->format.bit_depth == 8)) &&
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
	WRITE_ONCE(b->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (stream = 0; stream < nstreams && !ret; stream++) {
		for (slot = 0; slot < counts[stream]; slot++) {
			u32 p[11] = {44, 0x211005, inst->session_id, stream, 0, sizes[stream], 0,
				      slot + ((stream || ubwc) ? 0 : 32), 0, 0, 0};
			index = stream * SC_POOL_MAX + slot;
			p[8] = lower_32_bits(b->pool[index].iova);
			ret = sent + 1 == total ? iris_hfi_queue_cmd_write_locked(c, p, sizeof(p)) :
				iris_hfi_queue_cmd_enqueue_locked(c, p, sizeof(p));
			if (ret)
				break;
			sent++;
			b->pool_submitted++;
		}
	}
	mutex_unlock(&c->lock);
	if (!ret) {
		for (tries = 0; tries < 500; tries++) {
			if (READ_ONCE(qhdr->read_idx) == READ_ONCE(qhdr->write_idx))
				break;
			if (READ_ONCE(b->irq_error)) {
				ret = READ_ONCE(b->irq_error);
				break;
			}
			msleep(10);
		}
		if (!ret && READ_ONCE(qhdr->read_idx) != READ_ONCE(qhdr->write_idx))
			ret = -ETIMEDOUT;
	}
	mutex_lock(&inst->lock);
	if (READ_ONCE(b->irq_error))
		ret = READ_ONCE(b->irq_error);
	if (!ret)
		b->session_fills++;
	dev_info(c->dev, "SC8180X pool FILL id=%u counts=%u/%u sent=%u ret=%d\n",
		 inst->session_id, counts[0], counts[1], sent, ret);
	return ret;
}

static int sc_session_fill(struct sc8180x_boot *b, struct iris_inst *inst)
{
	struct iris_core *c = &b->core;
	struct iris_hfi_queue_header *qhdr = c->command_queue.qhdr;
	static const u32 types[] = { HFI_BUFFER_OUTPUT, HFI_BUFFER_OUTPUT2 };
	static const u32 streams[] = { 0, 1 };
	static const u32 tags[] = { 32, 0 };
	u32 sizes[2];
	unsigned int i, tries;
	int ret = 0;

	if (!c->sc8180x_fill_buffers)
		return 0;
	if (c->sc8180x_fill_pool)
		return sc_session_fill_pool(b, inst);
	if (!qhdr)
		return -EIO;
	sizes[0] = READ_ONCE(b->req_output);
	sizes[1] = READ_ONCE(b->req_output2);
	if (!sizes[0] || sizes[0] > SC_NEXT_MAX_ALLOCATION || sizes[1] < sc_format_linear_bytes(&b->format) || sizes[1] > SC_NEXT_MAX_ALLOCATION)
		return -EPROTO;
	for (i = 0; i < ARRAY_SIZE(b->output); i++)
		if (b->output[i].cpu)
			return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		b->output[i].type = types[i];
		b->output[i].size = sizes[i];
		b->output[i].cpu = dma_alloc_coherent(c->dev, sizes[i],
						      &b->output[i].iova, GFP_KERNEL);
		if (!b->output[i].cpu || b->output[i].iova < 0x25800000 ||
		    b->output[i].iova >= 0xdf000000 || b->output[i].iova > U32_MAX) {
			ret = -ENOMEM;
			goto out;
		}
	}
	WRITE_ONCE(b->dma_owned, true);
	mutex_unlock(&inst->lock);
	mutex_lock(&c->lock);
	for (i = 0; i < ARRAY_SIZE(types); i++) {
		u32 pkt[11] = {
			44, 0x211005, inst->session_id, streams[i], 0, sizes[i], 0,
			tags[i], (u32)b->output[i].iova, 0, 0
		};

		if (i + 1 == ARRAY_SIZE(types))
			ret = iris_hfi_queue_cmd_write_locked(c, pkt, sizeof(pkt));
		else
			ret = iris_hfi_queue_cmd_enqueue_locked(c, pkt, sizeof(pkt));
		if (ret)
			break;
	}
	mutex_unlock(&c->lock);
	if (!ret) {
		for (tries = 0; tries < 500; tries++) {
			if (READ_ONCE(qhdr->read_idx) == READ_ONCE(qhdr->write_idx))
				break;
			if (READ_ONCE(b->irq_error)) {
				ret = READ_ONCE(b->irq_error);
				break;
			}
			msleep(10);
		}
		if (!ret && READ_ONCE(qhdr->read_idx) != READ_ONCE(qhdr->write_idx))
			ret = -ETIMEDOUT;
	}
	mutex_lock(&inst->lock);
	if (!ret)
		WRITE_ONCE(b->session_fills, b->session_fills + 1);
out:
	if (ret)
		sc_internal_free(b);
	dev_info(c->dev, "SC8180X session id=%u FILL_BUFFER ret=%d fills=%u dones=%u\n",
		 inst->session_id, ret, b->session_fills, b->session_fill_dones);
	return ret;
}

static void sc_set_uhd_bw(struct sc8180x_boot *b, u32 kbps, bool peak)
{
	u32 avg = kbps ? min(kbps, 8000000u) : 200000u;
	u32 pk = (kbps && peak) ? avg : 0;
	bool high = kbps != 0;
	int ret;

	if (sc_test_perf_profile != 4 || (!high && !b->uhd_bw_active))
		return;
	ret = icc_set_bw(b->icc[1], avg, pk);
	if (ret) {
		dev_warn(b->core.dev, "video-mem vote %u/%u kB/s failed: %d\n", avg, pk, ret);
		return;
	}
	b->uhd_bw_active = high;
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
		} else if (b->single_stream_ubwc && uhd_kbps) {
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

/* V4L2 owns these instances; only the currently serialized INIT/END reply
 * may enter the Gen1 dispatcher. No generic PM/recovery or automatic END
 * after a failed/uncertain command. Published DMA survives failed shutdown.
 */
int iris_sc_v4l2_session_open(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	int ret = 0;
	/* Do not wait for another command while holding its IRQ's inst lock. */
	mutex_unlock(&inst->lock);
	mutex_lock(&b->session_lock);
	mutex_lock(&inst->lock);
	if (!b->v4l2_mode || !iris_sc_boot_ready(inst->core)) {
		ret = -EIO;
		goto out;
	}
	if (inst->hfi_session_opened)
		goto out;
	if (b->active_session && b->active_session != inst) {
		ret = -EBUSY;
		goto out;
	}
	if (!(b->decode_codecs & inst->sc_format.codec)) {ret=-EOPNOTSUPP;goto out;}
 b->format=inst->sc_format;
 inst->core->sc_format=b->format;
	b->single_stream_ubwc = inst->sc_ubwc_output && inst->sc_format.bit_depth == 8;
	b->pool_user_mask = 0;
	WRITE_ONCE(b->last_config_property, 0);
	WRITE_ONCE(b->last_config_port, 0);
	WRITE_ONCE(b->session_owner_id, inst->session_id);
	{
		unsigned long target_rate;
		u32 target_corner, bw_kbps;
		bool bw_peak;

		sc_select_session_perf(b, &inst->sc_format, &target_rate,
				       &target_corner, &bw_kbps, &bw_peak);
		sc_set_vpu_opp(b, target_rate, target_corner, "session-open");
		sc_set_uhd_bw(b, bw_kbps, bw_peak);
	}
	ret = sc_sys_set_ubwc_config(b, inst);
	if (!ret)
		ret = sc_session_command(b, inst, true);
	if (!ret)
		ret = sc_session_config(b, inst);
	if (!ret)
		ret = sc_session_query(b, inst);
	if (!ret)
		ret = sc_session_frame_preload(b, inst);
	if (!ret)
		ret = sc_session_internal(b, inst);
	if (!ret)
		ret = sc_session_load(b, inst);
	if (!ret)
		ret = sc_session_start(b, inst);
	if (!ret)
		ret = sc_session_output(b, inst);
	if (!ret)
		ret = sc_session_fill(b, inst);
	if (!ret && !inst->core->sc8180x_v4l2_bridge)
		ret = sc_session_frame(b, inst);
	WRITE_ONCE(b->session_result, ret);
	if (ret) {
		sc_set_uhd_bw(b, 0, false);
		sc_set_idle_opp(b, "open-err");
		WRITE_ONCE(b->session_failed, true);
	}
out:
	mutex_unlock(&b->session_lock);
	return ret;
}

static void sc_log_decode_times(struct sc8180x_boot *b, struct iris_inst *inst, int ret)
{
	const struct sc_decode_times *t = &b->times;

	dev_info(b->core.dev,
		 "SC8180X decode timing sid=%u codec=%#x %ux%u ret=%d "
		 "first_input_ns=%llu input=%u input_ns=%llu input_max_ns=%llu "
		 "capture=%u copy_ns=%llu copy_max_ns=%llu "
		 "recycle=%u recycle_ns=%llu recycle_max_ns=%llu\n",
		 inst->session_id, b->format.codec, b->format.width,
		 b->format.height, ret, t->first_input.ns, t->input.count,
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
	int ret = 0;
	mutex_unlock(&inst->lock);
	down_write(&b->output2_sync_rwsem);
	mutex_lock(&b->session_lock);
	mutex_lock(&inst->lock);
	if (!inst->hfi_session_opened)
		goto out;
	/* File release after failed setup must retain the first failure. */
	if (READ_ONCE(b->session_failed)) {
		ret = READ_ONCE(b->session_result);
		if (!ret)
			ret = -EIO;
		if (sc_decode_timing && b->active_session == inst)
			sc_log_decode_times(b, inst, ret);
		goto out;
	}
	if (!iris_sc_boot_ready(inst->core) || b->active_session != inst) {
		ret = -EIO;
	} else {
		ret = sc_session_stop(b, inst);
		if (!ret)
			ret = sc_session_release(b, inst);
		if (!ret)
			ret = sc_session_command(b, inst, false);
		if (!ret) {
			/* END is the ownership boundary, independent of pool audit success. */
			b->dma_release_ready = true;
			if (inst->core->sc8180x_fill_pool &&
			    (b->pool_seen[0] != BIT(b->pool_count[0]) - 1 ||
			     b->pool_seen[1] != BIT(b->pool_count[1]) - 1)) {
				ret = -EPROTO;
			} else {
				b->session_rounds++;
				if (inst->core->sc8180x_fill_pool)
					b->pool_cycles++;
			}
		}
		if (b->format.codec == SC_NEXT_VP9 && b->format.width == 3840 &&
		    b->format.height == 2160)
			dev_info(b->core.dev, "4K VP9 paired copies=%u before_ebd=%u\n",
				 b->times.paired, b->times.started_before_ebd);
		if (sc_decode_timing)
			sc_log_decode_times(b, inst, ret);
		if (inst->sc_import_output2[0])
			dev_info(b->core.dev, "SC8180X imported OUTPUT2 sid=%u frames=%u ret=%d\n",
				 inst->session_id, b->imported_frames, ret);
		if (inst->sc_output2_handoff)
			dev_info(b->core.dev,
				 "SC8180X OUTPUT2 handoff sid=%u delivered=%u returned=%u ret=%d\n",
				 inst->session_id, b->handed_off, b->handed_back, ret);
		if (sc_test_output2_backpressure && inst->sc_output2_export) {
			u32 pcnt = b->pool_count[b->single_stream_ubwc ? 0 : 1];
			dev_info(b->core.dev,
				 "SC8180X OUTPUT2 backpressure sid=%u peak_pending=%u limit=%u\n",
				 inst->session_id, b->output2_peak_pending, pcnt ? pcnt - 1 : 0);
		}
	}
	WRITE_ONCE(b->session_result, ret);
	if (ret)
		WRITE_ONCE(b->session_failed, true);
out:
	mutex_unlock(&b->session_lock);
	up_write(&b->output2_sync_rwsem);
	return ret;
}

void iris_sc_v4l2_session_detach(struct iris_inst *inst)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	bool owner;
	/* Caller has ended the firmware session or removed a closing instance,
	 * and released inst->lock. Wait for a handler that already found it.
	 */
	down_write(&b->output2_sync_rwsem);
	mutex_lock(&b->session_lock);
	owner = b->active_session == inst;
	if (owner) {
		sc_set_uhd_bw(b, 0, false);
		sc_set_idle_opp(b, "idle");
		WRITE_ONCE(b->active_session, NULL);
		WRITE_ONCE(b->session_owner_id, 0);
	}
	if (atomic_read_acquire(&b->state) == 2 && b->irq > 0)
		synchronize_irq(b->irq);
	if (owner && b->dma_release_ready) {
		b->dma_owned = false;
		sc_internal_free(b);
		b->dma_release_ready = false;
	}
	b->session_detaches++;
	mutex_unlock(&b->session_lock);
	up_write(&b->output2_sync_rwsem);
}

/* Resume an existing legacy session after its verified EOS. DPBs stay owned
 * by firmware; only the EOS-returned OUTPUT2 credit is resubmitted.
 */
static bool sc_host_drain_idle(struct sc8180x_boot *b)
{
 struct iris_core *c = &b->core;
 /* The strict serial path has already received one complete image and EBD
  * for every accepted AU. No delayed image or returned firmware credit may
  * be hidden behind a host LAST. This is not a general reordered drain.
  */
 return c->sc8180x_host_drain && c->sc8180x_stream_test && c->sc8180x_long_stream &&
        c->sc8180x_async_drain && c->sc8180x_resume &&
        !c->sc8180x_zero_alloc_eos && !c->sc8180x_iris1_eos &&
        b->frame_sequence_seen && b->frame_continued && b->frame_input_seen && b->frame_output_seen &&
        !b->eos_armed && !b->eos_requests &&
        b->frame_inputs == SC_FRAME_DONE(b) && b->frame_outputs == b->frame_inputs &&
        b->frame_ebds == b->frame_inputs && b->bridge_completed == SC_FRAME_DONE(b) &&
        b->pool_count[0] == 18 && b->pool_count[1] == 18 &&
        !b->pool_seen[0] && !b->pool_seen[1] && b->pool_submitted >= b->pool_verified &&
        b->pool_submitted - b->pool_verified == 36;
}

int iris_sc_v4l2_resume(struct iris_inst *inst)
{
 struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
 struct iris_core *c = &b->core;
 u32 slot, index, tag;
 u32 packet[11] = {44, 0x211005, inst->session_id, 1, 0, b->req_output2, 0, 0, 0, 0, 0};
 int ret = -EBUSY;
 mutex_lock(&b->session_lock);
 mutex_lock(&inst->lock);
 if (c->sc8180x_host_drain) {
  if (!iris_sc_boot_ready(c) || b->active_session != inst || !inst->hfi_session_opened ||
      b->session_failed || !b->dma_owned || !b->host_drain_pending ||
      b->frame_session_inputs >= SC_STREAM_LIMIT(c))
   goto out;
  ret = READ_ONCE(b->irq_error);
  if (!ret && (!sc_host_drain_idle(b) || b->host_drain_input != b->frame_session_inputs))
   ret = -EPROTO;
  if (ret)
   goto failed;
  b->host_drain_pending = false;
  b->host_resumes++;
  dev_info(c->dev, "SC8180X host resume complete input=%u resumes=%u; no HFI command or credit publication\n",
           b->host_drain_input, b->host_resumes);
  goto out; /* No EOS credit was consumed; publish no command or new tag. */
 }
 if (!c->sc8180x_resume || !iris_sc_boot_ready(c) || b->active_session != inst ||
     !inst->hfi_session_opened || b->session_failed || !b->dma_owned ||
     !b->eos_armed || !b->eos_ebd_seen || !b->eos_fbd_seen ||
     b->eos_completed != b->eos_requests || !b->eos_completed ||
     b->frame_inputs != SC_FRAME_DONE(b) || b->bridge_completed != SC_FRAME_DONE(b) ||
     b->frame_session_inputs >= SC_STREAM_LIMIT(c))
  goto out;
 slot = b->eos_output_slot;
 if (slot >= SC_POOL_MAX || slot >= b->pool_count[1] || b->pool_seen[0] ||
     b->pool_seen[1] != BIT(slot)) {
  ret = -EPROTO;
  goto failed;
 }
 index = SC_POOL_MAX + slot;
 mutex_unlock(&inst->lock);
 disable_irq(b->irq);
 ret = READ_ONCE(b->irq_error);
 if (!ret)ret = sc_pool_next_tag(b->pool_output_tag[slot],SC_POOL_MODE(c),&tag);
 if (!ret && (!b->pool[index].cpu || b->pool[index].size != b->req_output2 ||
              !sc_pool_output_tag_valid(tag, SC_POOL_MODE(c))))
  ret = -EPROTO;
 if (!ret) {
  WRITE_ONCE(b->pool_output_tag[slot], tag);
  b->pool_seen[1] &= ~BIT(slot);
  WRITE_ONCE(b->eos_armed, false);
  b->eos_ebd_seen = b->eos_fbd_seen = false;
  b->eos_output_slot = SC_POOL_MAX;
 }
 enable_irq(b->irq);
 if (!ret) {
  packet[7] = tag;
  packet[8] = lower_32_bits(b->pool[index].iova);
  mutex_lock(&c->lock);
  ret = iris_hfi_queue_cmd_write_locked(c, packet, sizeof(packet));
  mutex_unlock(&c->lock);
  if (!ret) {
   b->pool_submitted++;
   c->sc_resume_refills++;
  }
 }
 mutex_lock(&inst->lock);
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 if (!ret)
  goto out;
failed:
 WRITE_ONCE(b->session_failed, true);
 WRITE_ONCE(b->session_result, ret);
out:
 dev_info(c->dev, "SC8180X resume ret=%d refills=%u; DPB allocations retained; no CONTINUE/reset\n",
          ret, c->sc_resume_refills);
 mutex_unlock(&inst->lock);
 mutex_unlock(&b->session_lock);
 return ret;
}

/* One bounded drain after all submitted source/capture pairs have returned. */
int iris_sc_v4l2_drain(struct iris_inst *inst)
{
 struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
 struct iris_core *c = &b->core;
 u32 packet[15];
 int ret = -EBUSY;
 mutex_lock(&b->session_lock);
 mutex_lock(&inst->lock);
 if (!c->sc8180x_eos_test || !iris_sc_boot_ready(c) || b->active_session != inst ||
     (c->sc8180x_iris1_eos && !c->sc8180x_zero_alloc_eos) ||
     !inst->hfi_session_opened || b->session_failed || b->eos_armed || !b->dma_owned ||
     !b->frame_input || (c->sc8180x_stream_test ?
      (!b->frame_session_inputs || b->frame_session_inputs > SC_STREAM_LIMIT(c)) : b->frame_session_inputs != 24) ||
     b->frame_inputs != SC_FRAME_DONE(b) || b->bridge_completed != SC_FRAME_DONE(b) ||
     !b->frame_input_seen || !b->frame_output_seen)
  goto out;
 if (c->sc8180x_host_drain) {
  if (b->host_drain_pending || b->host_drain_input >= b->frame_session_inputs)
   goto out;
  ret = READ_ONCE(b->irq_error);
  if (!ret && !sc_host_drain_idle(b))
   ret = -EPROTO;
  if (ret) {
   WRITE_ONCE(b->session_failed, true);
   WRITE_ONCE(b->session_result, ret);
   goto out;
  }
  b->host_drain_input = b->frame_session_inputs;
  b->host_drain_pending = true;
  b->host_drains++;
  dev_info(c->dev, "SC8180X host drain complete input=%u images=%u; no firmware EOS or credit consumed\n",
           b->host_drain_input, b->frame_outputs);
  goto out;
 }
 reinit_completion(&b->eos_input_done);
 reinit_completion(&b->eos_output_done);
 b->eos_ebd_seen = b->eos_fbd_seen = false;
 WRITE_ONCE(b->eos_armed, true);
 sc_frame_eos(packet, inst->session_id, lower_32_bits(b->frame_input_iova));
 /* Stage89 tests alloc_len=0; Stage90 also uses Iris1's exact marker. */
 packet[9] = SC_FRAME_EOS_ALLOC(c);
 packet[12] = SC_FRAME_EOS_ADDR(c, lower_32_bits(b->frame_input_iova));
 dev_info(c->dev, "SC8180X EOS request flags=%#x alloc_len=%u filled_len=%u addr=%#x\n",
          packet[5], packet[9], packet[10], packet[12]);
 mutex_unlock(&inst->lock);
 mutex_lock(&c->lock);
 ret = iris_hfi_queue_cmd_write_locked(c, packet, sizeof(packet));
 mutex_unlock(&c->lock);
 if (!ret) {
  b->eos_requests++;
  ret = wait_for_completion_timeout(&b->eos_input_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
 }
 if (!ret)
  ret = wait_for_completion_timeout(&b->eos_output_done, msecs_to_jiffies(5000)) ? 0 : -ETIMEDOUT;
 if (READ_ONCE(b->irq_error))
  ret = READ_ONCE(b->irq_error);
 if (!ret && (!READ_ONCE(b->eos_ebd_seen) || !READ_ONCE(b->eos_fbd_seen)))
  ret = -EPROTO;
 mutex_lock(&inst->lock);
 if (!ret)
  b->eos_completed++;
out:
 if (ret && b->eos_armed) {
  WRITE_ONCE(b->session_failed, true);
  WRITE_ONCE(b->session_result, ret);
 }
 if (c->sc8180x_host_drain)
  dev_info(c->dev, "SC8180X host drain ret=%d count=%u pending=%u; firmware EOS disabled\n",
           ret, b->host_drains, b->host_drain_pending);
 else
  dev_info(c->dev, "SC8180X EOS ret=%d requests=%u ebd=%u fbd=%u completed=%u; DMA retained until END\n",
          ret, b->eos_requests, b->eos_ebds, b->eos_fbds, b->eos_completed);
 mutex_unlock(&inst->lock);
 mutex_unlock(&b->session_lock);
 return ret;
}

/* Async ownership is split: one reusable ETB allocation waits only for EBD;
 * each returned OUTPUT2 remains host-owned until CAPTURE copies it and FILL
 * publishes a new generation. IRQ callbacks never touch a vb2 pointer.
 */
void iris_sc_async_fault(struct iris_inst *inst,int error)
{
 struct sc8180x_boot *b;
 unsigned long flags;
 if(!inst || !inst->core->sc8180x_reorder || error>=0)return;
 b=container_of(inst->core,struct sc8180x_boot,core);
 spin_lock_irqsave(&b->pipe_lock,flags);
 if(!b->pipe.error)b->pipe.error=error;
 error=b->pipe.error;
 spin_unlock_irqrestore(&b->pipe_lock,flags);
 WRITE_ONCE(b->session_result,error);WRITE_ONCE(b->session_failed,true);
 iris_sc_async_wake(inst);
}

void iris_sc_async_progress(struct iris_inst *inst,struct sc_async_progress *out)
{
 struct sc8180x_boot *b=container_of(inst->core,struct sc8180x_boot,core);
 unsigned long flags;
 spin_lock_irqsave(&b->pipe_lock,flags);
 out->submitted=b->pipe.submitted;out->acked=b->pipe.acked;
 out->received=b->pipe.received;out->delivered=b->pipe.delivered;
 out->active=b->pipe.active;out->queued=b->pipe.queued;
 out->eos_sent=b->pipe.eos_sent;out->last_ready=sc_pipe_last_ready(&b->pipe);
 out->eos_replied=b->pipe.eos_ack && b->pipe.eos_marker;
 if (b->single_stream_ubwc) {
  u32 pcnt = READ_ONCE(b->pool_count[0]);
  u32 held = hweight32(READ_ONCE(b->pool_seen[0]));
  u32 user_held = hweight32(READ_ONCE(b->pool_user_mask));
  u32 in_fw = pcnt > held ? pcnt - held : 0;
  u32 inflight = (u32)(b->pipe.submitted - b->pipe.received);
  out->output2_input_paused = sc_test_output2_backpressure &&
      user_held > 0 && in_fw <= inflight + 1;
 } else {
  out->output2_input_paused = sc_test_output2_backpressure &&
      READ_ONCE(inst->sc_output2_export) &&
      !sc_pipe_output2_has_room(&b->pipe, READ_ONCE(b->handed_back), READ_ONCE(b->pool_count[1]));
 }
 /* The sole submitter owns one input DMA buffer. Only pair a completed
  * output with a new input when the previous input is acknowledged and
  * enough firmware slots remain to make progress without this output. */
 out->pair_ready = READ_ONCE(sc_uhd_overlap) && !inst->sc_output2_handoff &&
     b->format.codec == SC_NEXT_VP9 && b->format.bit_depth == 8 &&
     b->format.width == 3840 && b->format.height == 2160 &&
     b->pipe.queued && b->pipe.submitted == b->pipe.acked &&
     b->pipe.submitted - b->pipe.delivered + 1 < b->pool_count[1];
 out->error=b->pipe.error;
 spin_unlock_irqrestore(&b->pipe_lock,flags);
 out->sequence=READ_ONCE(b->frame_sequence_seen);
 if(READ_ONCE(b->irq_error))out->error=READ_ONCE(b->irq_error);
}

static int sc_async_publish_output_locked(struct sc8180x_boot *b, u32 sid,
					  u32 slot, u32 tag)
{
 u32 stream = b->single_stream_ubwc ? 0u : 1u;
 u32 index = (stream ? SC_POOL_MAX : 0u) + slot;
 u32 size = stream ? b->req_output2 : b->req_output;
 u32 packet[] = {44, 0x211005, sid, stream, 0, size, 0, tag,
                 lower_32_bits(b->pool[index].iova), 0, 0};
 int ret = iris_hfi_queue_cmd_write_locked(&b->core, packet, sizeof(packet));

 if (!ret) {
  b->pool_submitted++;
  b->pool_requeues++;
 }
 return ret;
}

/* The threaded IRQ owns the returned slot. The visible-frame worker
 * disables the IRQ while changing slot ownership, and both paths hold
 * core.lock when publishing a new FILL_BUFFER.
 */
static int sc_async_requeue_hidden(struct sc8180x_boot *b, u32 sid, u32 slot)
{
 u32 tag;
 int ret = 0;

 mutex_lock(&b->core.lock);
 if (READ_ONCE(b->session_expected) == HFI_MSG_SESSION_STOP) {
  b->pool_seen[b->single_stream_ubwc ? 0 : 1] |= BIT(slot);
 } else {
  ret = sc_pool_next_tag(b->pool_output_tag[slot], SC_POOL_MODE(&b->core), &tag);
  if (!ret) {
   WRITE_ONCE(b->pool_output_tag[slot], tag);
   if (tag / 32u > b->output_generation_highwater)
    b->output_generation_highwater = tag / 32u;
   ret = sc_async_publish_output_locked(b, sid, slot, tag);
  }
 }
 mutex_unlock(&b->core.lock);
 return ret;
}

#include "iris_sc8180x_async_rx.h"

static int sc_async_read_locked(struct iris_inst *inst,void *capture,u32 bytes,u64 *stamp,u32 *kind);

int iris_sc_async_submit(struct iris_inst *inst,const void *input,u32 bytes,u64 stamp,
                         struct sc_async_capture *previous)
{
 struct sc8180x_boot *b=container_of(inst->core,struct sc8180x_boot,core);
 struct iris_core *c=&b->core;
 unsigned long flags;
 u32 packet[15],token=0,resume[]={12,0x21100d,inst->session_id};
 u64 start = 0;
 bool first;
 int ret=-EINVAL;
 mutex_lock(&b->session_lock);
 if(!input || !bytes || bytes>SC_FRAME_INPUT_SIZE || b->session_failed ||
    b->active_session!=inst || !inst->hfi_session_opened || !b->frame_input ||
    !iris_sc_boot_ready(c))goto out;
 spin_lock_irqsave(&b->pipe_lock,flags);
 ret=sc_pipe_reserve(&b->pipe,stamp,&token);
 spin_unlock_irqrestore(&b->pipe_lock,flags);
 if(ret)goto out;
 if (sc_test_output2_backpressure && inst->sc_output2_export) {
  /* This worker is the sole submitter. At this point session_lock
   * excludes RETURN and nobody else increments pipe.submitted. */
  u32 pending = b->pipe.submitted - b->handed_back;

  if (pending > b->output2_peak_pending)
   b->output2_peak_pending = pending;
 }
 first=!READ_ONCE(b->frame_armed);
 memcpy(b->frame_input,input,bytes);dma_wmb();
 WRITE_ONCE(b->frame_coded_bytes,bytes);WRITE_ONCE(b->pipe_input_token,token);
 WRITE_ONCE(b->frame_input_seen,false);reinit_completion(&b->frame_input_done);
 sc_frame_empty(packet,inst->session_id,lower_32_bits(b->frame_input_iova));
 packet[4]=token;packet[10]=bytes;packet[11]=token;
 WRITE_ONCE(b->frame_armed,true);
 b->frame_inputs++;b->frame_session_inputs++;b->bridge_jobs++;
 if (sc_decode_timing)
  start = ktime_get_ns();
 mutex_lock(&c->lock);ret=iris_hfi_queue_cmd_write_locked(c,packet,sizeof(packet));mutex_unlock(&c->lock);
 mutex_unlock(&b->session_lock);
 /* Wait for sequence/EBD without holding session_lock so OUTPUT2 RETURN
  * cache maintenance and FILL_BUFFER run concurrently with VPU decode.
  * Teardown cancels sc_async_work before closing the session. */
 if(!ret && first) {
  ret=wait_for_completion_timeout(&b->frame_sequence_done,msecs_to_jiffies(5000))?0:-ETIMEDOUT;
  if(!ret && !READ_ONCE(b->frame_sequence_seen))ret=-EPROTO;
  if(!ret) {
   WRITE_ONCE(b->frame_continued,true);
   mutex_lock(&c->lock);ret=iris_hfi_queue_cmd_write_locked(c,resume,sizeof(resume));mutex_unlock(&c->lock);
   if(!ret) {
    mutex_lock(&b->session_lock);
    b->frame_continues++;
    mutex_unlock(&b->session_lock);
   }
  }
 }
 if (!ret && previous) {
  mutex_lock(&b->session_lock);
  b->times.paired++;
  if (!completion_done(&b->frame_input_done))
   b->times.started_before_ebd++;
  ret = sc_async_read_locked(inst, previous->data, previous->size,
                             &previous->stamp, &previous->kind);
  mutex_unlock(&b->session_lock);
 }
 if(!ret)ret=wait_for_completion_timeout(&b->frame_input_done,msecs_to_jiffies(5000))?0:-ETIMEDOUT;
 mutex_lock(&b->session_lock);
 if(!ret && !READ_ONCE(b->frame_input_seen))ret=-EPROTO;
 if(READ_ONCE(b->irq_error))ret=READ_ONCE(b->irq_error);
 if (sc_decode_timing)
  sc_timing_add(first ? &b->times.first_input : &b->times.input, start);
 if(!ret){inst->sc_format=b->format;b->bridge_copied++;}
 out:
 mutex_unlock(&b->session_lock);
 if(ret && ret!=-EAGAIN)iris_sc_async_fault(inst,ret);
 return ret;
}

int iris_sc_output2_export_fd(struct iris_inst *inst, struct iris_sc_output2_export_fd *req)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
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
	mutex_lock(&b->session_lock);
	if (!inst->sc_output2_export || !inst->hfi_session_opened ||
	    b->active_session != inst ||
	    req->slot >= b->pool_count[(ubwc_probe || b->single_stream_ubwc) ? 0 : 1])
		goto out;
	if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
	    READ_ONCE(b->session_failed)) {
		ret = -EIO;
		goto out;
	}

	if (ubwc_probe) {
		buf = &b->pool[req->slot];
		if (!buf->output2_export) {
			ret = -ENOENT;
			goto out;
		}
	} else {
		buf = &b->pool[(b->single_stream_ubwc ? 0u : SC_POOL_MAX) + req->slot];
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
	mutex_unlock(&b->session_lock);
	return ret;
}

/* session_lock serializes a consumer's lease with the worker and END. */
int iris_sc_output2_handoff(struct iris_inst *inst, struct iris_sc_output2_handoff *req)
{
	struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
	struct sc_pool_buffer *buf;
	unsigned int i;
	int ret = -EINVAL;
	bool fault = false;
	u32 tag;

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

	down_read(&b->output2_sync_rwsem);
	mutex_lock(&b->session_lock);
	if (!inst->sc_output2_handoff || !inst->hfi_session_opened ||
	    b->active_session != inst || !req->timestamp)
		goto out;
	if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
	    READ_ONCE(b->session_failed)) {
		ret = -EIO;
		goto out;
	}

	if (req->op == IRIS_SC_OUTPUT2_ACQUIRE) {
		u32 stream = b->single_stream_ubwc ? 0u : 1u;
		u32 base = stream ? SC_POOL_MAX : 0u;
		if (req->token || req->slot)
			goto out;
		ret = -ENOENT;
		for (i = 0; i < b->pool_count[stream]; i++) {
			buf = &b->pool[base + i];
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
		u32 stream = b->single_stream_ubwc ? 0u : 1u;
		u32 base = stream ? SC_POOL_MAX : 0u;
		bool defer_requeue = false;

		if (req->op != IRIS_SC_OUTPUT2_RETURN || req->slot >= b->pool_count[stream])
			goto out;
		buf = &b->pool[base + req->slot];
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
			if (!b->single_stream_ubwc) {
				mutex_unlock(&b->session_lock);
				if (import) {
					ret = dma_buf_end_cpu_access(import, DMA_FROM_DEVICE);
					if (ret) {
						mutex_lock(&b->session_lock);
						buf->lease_token = 0;
						fault = true;
						goto out;
					}
				}
				if (sc_decode_timing)
					sync_start = ktime_get_ns();
				flush_kernel_vmap_range(cpu, sync_size);
				sc_dma_sync_sgtable(b->core.dev, sgt, sync_size, DMA_FROM_DEVICE, false);
				mutex_lock(&b->session_lock);
				if (sc_decode_timing)
					sc_timing_add(&b->times.sync_dev, sync_start);
			}
			buf->lease_token = 0;
			if (READ_ONCE(inst->sc_drain_canceled) || READ_ONCE(b->irq_error) ||
			    READ_ONCE(b->session_failed) || !inst->hfi_session_opened ||
			    b->active_session != inst) {
				ret = -EIO;
				fault = true;
				goto out;
			}
		}

		/* Do not advance the tag or return ownership until the matching ACK. */
		disable_irq(b->irq);
		ret = READ_ONCE(b->irq_error);
		if (!ret && !(b->pool_seen[stream] & BIT(req->slot)))
			ret = -EPROTO;
		if (!ret && b->single_stream_ubwc) {
			unsigned long pflags;

			spin_lock_irqsave(&b->pipe_lock, pflags);
			b->pool_user_mask &= ~BIT(req->slot);
			spin_unlock_irqrestore(&b->pipe_lock, pflags);
		}
		if (!ret && b->single_stream_ubwc && buf->fw_readonly) {
			buf->user_returned = true;
			defer_requeue = true;
		} else if (!ret) {
			ret = sc_pool_next_tag(b->pool_output_tag[req->slot], SC_POOL_MODE(&b->core), &tag);
			if (!ret && !sc_pool_output_tag_valid(tag, SC_POOL_MODE(&b->core)))
				ret = -EPROTO;
			if (!ret) {
				b->pool_output_tag[req->slot] = tag;
				b->pool_seen[stream] &= ~BIT(req->slot);
				if (tag / 32u > b->output_generation_highwater)
					b->output_generation_highwater = tag / 32u;
			}
		}
		enable_irq(b->irq);
		if (!ret && !defer_requeue) {
			mutex_lock(&b->core.lock);
			ret = sc_async_publish_output_locked(b, inst->session_id, req->slot, tag);
			mutex_unlock(&b->core.lock);
		}
	}
	if (!ret)
		WRITE_ONCE(b->handed_back, b->handed_back + 1);
	fault = ret != 0;
out:
	mutex_unlock(&b->session_lock);
	up_read(&b->output2_sync_rwsem);
	if (fault)
		iris_sc_async_fault(inst, ret);
	else if (!ret && req->op == IRIS_SC_OUTPUT2_RETURN)
		iris_sc_async_wake(inst);
	return ret;
}

static int sc_async_read_locked(struct iris_inst *inst,void *capture,u32 bytes,u64 *stamp,u32 *kind)
{
 struct sc8180x_boot *b=container_of(inst->core,struct sc8180x_boot,core);
 struct sc_pipe_entry output;
 struct sc_pool_buffer *buf;
 unsigned long flags;
 u32 tag;
 u64 start = 0;
 int ret=-EINVAL;
 lockdep_assert_held(&b->session_lock);
 if(!capture || bytes<b->format.capture_size || b->session_failed)goto out;
 spin_lock_irqsave(&b->pipe_lock,flags);ret=sc_pipe_take(&b->pipe,&output);spin_unlock_irqrestore(&b->pipe_lock,flags);
 if(ret)goto out;
 buf = &b->pool[(b->single_stream_ubwc ? 0u : SC_POOL_MAX) + output.slot];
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
 if (buf->sgt && !b->single_stream_ubwc) {
  u64 sync_start = sc_decode_timing ? ktime_get_ns() : 0;
  size_t sync_size = PAGE_ALIGN(buf->size);

  invalidate_kernel_vmap_range(buf->cpu, sync_size);
  sc_dma_sync_sgtable(b->core.dev, buf->sgt, sync_size, DMA_FROM_DEVICE, true);
  if (sc_decode_timing)
   sc_timing_add(&b->times.sync_cpu, sync_start);
 }
 if (inst->sc_output2_handoff) {
  /* CAPTURE carries just the timestamp. Hold the FBD slot until RETURN,
   * including the CPU access transaction for a legacy MSM import. */

  spin_lock_irqsave(&b->pipe_lock, flags);
  ret = sc_pipe_deliver(&b->pipe, output.token);
  spin_unlock_irqrestore(&b->pipe_lock, flags);
  if (ret) {
   if (buf->import)
    dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
   goto out;
  }
  buf->lease_stamp = output.stamp;
  buf->lease_token = output.token;
  *stamp = output.stamp;
  *kind = output.kind;
  b->imported_frames++;
  b->handed_off++;
  b->frame_completed++;
  b->bridge_completed++;
  goto out;
 }
 sc_next_copy_capture(capture, buf->cpu, &b->format);
 if (buf->import) {
  ret = dma_buf_end_cpu_access(buf->import, DMA_FROM_DEVICE);
  if (ret)
   goto out;
  b->imported_frames++;
 }
 if (buf->sgt) {
  flush_kernel_vmap_range(buf->cpu, PAGE_ALIGN(buf->size));
  dma_sync_sgtable_for_device(b->core.dev, buf->sgt, DMA_FROM_DEVICE);
 }
 if (sc_decode_timing) {
  sc_timing_add(&b->times.copy, start);
  start = ktime_get_ns();
 }
 *stamp=output.stamp;*kind=output.kind;
 disable_irq(b->irq);
 ret=sc_pool_next_tag(b->pool_output_tag[output.slot],SC_POOL_MODE(&b->core),&tag);
 if(!ret)ret=!sc_pool_output_tag_valid(tag,SC_POOL_MODE(&b->core)) ||
     !(b->pool_seen[1]&BIT(output.slot))?-EPROTO:READ_ONCE(b->irq_error);
 if(!ret) {
  spin_lock_irqsave(&b->pipe_lock,flags);ret=sc_pipe_deliver(&b->pipe,output.token);spin_unlock_irqrestore(&b->pipe_lock,flags);
 }
 if(!ret) {
  b->pool_output_tag[output.slot]=tag;b->pool_seen[1]&=~BIT(output.slot);
  if(tag/32u>b->output_generation_highwater)b->output_generation_highwater=tag/32u;
  b->frame_completed++;b->bridge_completed++;
 }
 enable_irq(b->irq);
 if(!ret) {
  mutex_lock(&b->core.lock);
  ret = sc_async_publish_output_locked(b, inst->session_id, output.slot, tag);
  mutex_unlock(&b->core.lock);
 }
 if (sc_decode_timing)
  sc_timing_add(&b->times.recycle, start);
 out:
 return ret;
}

int iris_sc_async_read(struct iris_inst *inst,void *capture,u32 bytes,u64 *stamp,u32 *kind)
{
 struct sc8180x_boot *b = container_of(inst->core, struct sc8180x_boot, core);
 int ret;

 mutex_lock(&b->session_lock);
 ret = sc_async_read_locked(inst, capture, bytes, stamp, kind);
 mutex_unlock(&b->session_lock);
 if(ret && ret!=-EAGAIN)iris_sc_async_fault(inst,ret);
 return ret;
}

int iris_sc_async_eos(struct iris_inst *inst)
{
 struct sc8180x_boot *b=container_of(inst->core,struct sc8180x_boot,core);
 unsigned long flags;
 u32 packet[15];int ret;
 mutex_lock(&b->session_lock);
 spin_lock_irqsave(&b->pipe_lock,flags);ret=sc_pipe_eos(&b->pipe);spin_unlock_irqrestore(&b->pipe_lock,flags);
 if(!ret) {
  sc_frame_eos(packet,inst->session_id,lower_32_bits(b->frame_input_iova));
  if (sc_codec_is_vpx(b->format.codec)) {
   packet[9] = 0;
   packet[12] = SC_FRAME_EOS_DUMMY_ADDR;
  }
  WRITE_ONCE(b->eos_armed,true);b->eos_requests++;
  mutex_lock(&b->core.lock);ret=iris_hfi_queue_cmd_write_locked(&b->core,packet,sizeof(packet));mutex_unlock(&b->core.lock);
 }
 mutex_unlock(&b->session_lock);
 if(ret)iris_sc_async_fault(inst,ret);
 return ret;
}

int iris_sc_async_last(struct iris_inst *inst)
{
 struct sc8180x_boot *b=container_of(inst->core,struct sc8180x_boot,core);
 unsigned long flags;int ready;
 spin_lock_irqsave(&b->pipe_lock,flags);
 ready=sc_pipe_last_ready(&b->pipe);
 if(ready){b->pipe.last=1;b->eos_completed++;}
 spin_unlock_irqrestore(&b->pipe_lock,flags);
 return ready;
}
