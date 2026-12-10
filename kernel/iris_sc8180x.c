// SPDX-License-Identifier: GPL-2.0-only
/* SC8180X experimental H264/HEVC multi-format copied-buffer development.
 * Explicit bootstrap and pinned resources preserve the tested control path.
 * This uses the existing test DT and makes no persistent system changes.
 */
#include "iris_sc8180x.h"
#include "iris_sc8180x_boot.h"
#include "iris_core.h"
#include "iris_ctrls.h"
#include "iris_vidc.h"
#include <crypto/sha2.h>
#include <linux/clk.h>
#include <linux/interconnect.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/suspend.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>

static unsigned int sc_bringup = 115;
module_param(sc_bringup, uint, 0444);
MODULE_PARM_DESC(sc_bringup, "0=querycap only; 115=H.264/HEVC decode with on-demand firmware boot");

static bool sc_s2idle_test;
module_param(sc_s2idle_test, bool, 0444);
MODULE_PARM_DESC(sc_s2idle_test, "Allow one system s2idle attempt with the booted VPU idle");

static unsigned int sc_test_vpx;
module_param(sc_test_vpx, uint, 0444);
MODULE_PARM_DESC(sc_test_vpx, "Experimental V4L2 decode: 0=disabled, 8=VP8, 9=VP9, 10=VP8+VP9");

static bool sc_test_10bit = true;
module_param(sc_test_10bit, bool, 0444);
MODULE_PARM_DESC(sc_test_10bit, "Book S linear P010 CAPTURE (default on; 0 disables it)");

static bool sc_encoder = true;
module_param(sc_encoder, bool, 0444);
MODULE_PARM_DESC(sc_encoder, "Register the H.264/HEVC V4L2 encoder node when venus-sec-non-pixel is present (default on)");

static const u8 fw_hash[SHA256_DIGEST_SIZE] = {
    0xe6, 0xed, 0xa8, 0xbb, 0xdc, 0x50, 0x5d, 0x05, 0xa3, 0x32, 0x97, 0x64, 0x36, 0x57, 0xcc, 0x5a,
    0x8e, 0xc2, 0x22, 0xcd, 0x33, 0x32, 0xbe, 0xe0, 0x14, 0xc2, 0x78, 0x76, 0x5c, 0xe7, 0xfe, 0x9a,
};
static const char *const clocks[] = {
    "video_xo", "axic", "iface", "axi1", "core", "vcodec0_core", "cvp_core", "ahb",
};
static const char *const resets[] = {"bus", "core"};
static const char *const domains[] = {"mmcx", "venus", "vcodec0", "cvp"};
static const char *const paths[] = {"cpu-cfg", "video-mem"};
struct sc8180x_preflight {
	struct v4l2_device v4l2;
	struct video_device *video;
	struct video_device *video_enc;
	struct sc8180x_boot *boot;
	struct mutex boot_lock;
	struct mutex ioctl_lock;
	u32 iommu_mask;
	bool s2idle_attempted;
	bool s2idle_pending_resume;
};

bool iris_sc8180x_device(struct device *dev)
{
	return of_device_is_compatible(dev->of_node, "certe,sc8180x-vpu-diag");
}

static int sc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "sc8180x-iris-dev", sizeof(cap->driver));
	strscpy(cap->card, "SC8180X Iris preflight", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:aa00000.video-codec", sizeof(cap->bus_info));
	return 0;
}
static const struct v4l2_ioctl_ops sc_ioctl_ops = {
    .vidioc_querycap = sc_querycap,
};
static const struct v4l2_file_operations sc_file_ops = {
    .owner = THIS_MODULE,
    .unlocked_ioctl = video_ioctl2,
    .open = v4l2_fh_open,
    .release = v4l2_fh_release,
};

int iris_sc8180x_suspend(struct device *dev)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(dev);
	return sc && iris_sc_boot_attempted(sc->boot) ? -EBUSY : 0;
}

int iris_sc8180x_system_suspend(struct device *dev)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(dev);
	int ret;

	if (!sc || !iris_sc_boot_attempted(sc->boot))
		return 0;
	if (!sc_s2idle_test || sc->s2idle_attempted ||
	    pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return -EBUSY;
	if (!iris_sc_boot_suspend_idle(sc->boot)) {
		dev_warn(dev, "SC8180X s2idle test rejected: VPU not idle\n");
		return -EBUSY;
	}

	ret = iris_sc_boot_keep_domains(sc->boot);
	if (ret) {
		dev_warn(dev, "SC8180X s2idle test could not guard video domains: %pe\n",
			 ERR_PTR(ret));
		return ret;
	}

	sc->s2idle_attempted = true;
	sc->s2idle_pending_resume = true;
	dev_info(dev, "SC8180X s2idle test: idle VPU retained by driver\n");
	return 0;
}

void iris_sc8180x_system_resume(struct device *dev)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(dev);

	if (sc && sc->s2idle_pending_resume) {
		sc->s2idle_pending_resume = false;
		iris_sc_boot_release_domains(sc->boot);
		dev_info(dev, "SC8180X s2idle test: resume callback reached\n");
	}
}

static ssize_t firmware_boot_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(dev);
	if (sc_bringup != 115)
		return sysfs_emit(buf, "disabled\n");
	return iris_sc_boot_status(sc->boot, buf);
}
static DEVICE_ATTR_RO(firmware_boot);

int iris_sc8180x_boot_if_needed(struct iris_core *core)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(core->dev);
	int ret;

	if (iris_sc_boot_ready(core))
		return 0;

	ret = mutex_lock_interruptible(&sc->boot_lock);
	if (ret)
		return ret;
	if (iris_sc_boot_ready(core))
		ret = 0;
	else if (iris_sc_boot_attempted(sc->boot))
		ret = -EIO;
	else
		ret = iris_sc_boot_start(sc->boot, fw_hash, sc_bringup);
	mutex_unlock(&sc->boot_lock);
	return ret;
}

static ssize_t fill_replies_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct sc8180x_preflight *sc = dev_get_drvdata(dev);
 return iris_sc_fill_replies(sc->boot, buf);
}
static DEVICE_ATTR_RO(fill_replies);

static ssize_t preflight_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sc8180x_preflight *sc = dev_get_drvdata(dev);

	return sysfs_emit(buf,
			  "ready mode=%s firmware_ready=%u sid=0x2300 mask=%#x reqbufs_recycle=%u cpu_output2=%u hevc_cpu_output2=%u hevc_p010_output2=%u all_cpu_output2=%u ubwc_output=%u max_sessions=%u drc=1 enc=%u codecs=h264,hevc%s bit_depth=8 max_width=%u max_height=%u\n",
			  sc_bringup == 115 ? "decode" : "querycap-only",
			  iris_sc_boot_ready(iris_sc_boot_core(sc->boot)),
			  sc->iommu_mask ? sc->iommu_mask : 0x60u,
			  sc_bringup == 115,
			  sc_bringup == 115 && iris_sc_cpu_output2_supported(),
			  sc_bringup == 115 && iris_sc_cpu_output2_supported(),
			  sc_bringup == 115 && iris_sc_cpu_output2_supported(),
			  sc_bringup == 115 && iris_sc_cpu_output2_supported(),
			  sc_bringup == 115 && iris_sc_ubwc_output_supported(),
			  sc_bringup == 115 ? 16u : 1u,
			  sc_bringup == 115 && sc->video_enc != NULL,
			  sc_test_vpx == 8 ? ",vp8" : sc_test_vpx == 9 ? ",vp9" :
			  sc_test_vpx == 10 ? ",vp8,vp9" : "",
			  SC_NEXT_MAX_WIDTH, SC_NEXT_MAX_HEIGHT);
}
static ssize_t format_state_show(struct device *dev, struct device_attribute *attr,char *buf)
{
 struct sc8180x_preflight *sc=dev_get_drvdata(dev);
 return iris_sc_format_status(sc->boot,buf);
}
static DEVICE_ATTR_RO(format_state);
static DEVICE_ATTR_RO(preflight);
/* Cached first failure only; no MMIO or queue access on read. */
static ssize_t rx_reject_show(struct device *dev,struct device_attribute *attr,char *buf)
{
 struct sc8180x_preflight *sc=dev_get_drvdata(dev);
 return iris_sc_rx_reject(sc->boot,buf);
}
static DEVICE_ATTR_RO(rx_reject);
static struct attribute *sc_attrs[] = {&dev_attr_preflight.attr, &dev_attr_firmware_boot.attr, &dev_attr_fill_replies.attr, &dev_attr_format_state.attr, &dev_attr_rx_reject.attr, NULL};
ATTRIBUTE_GROUPS(sc);

static int sc_validate_dt(struct platform_device *pdev, u32 *out_mask)
{
	struct device *dev = &pdev->dev;
	struct of_phandle_args args;
	struct reserved_mem *rmem;
	struct device_node *node;
	struct resource *res;
	u32 interrupt[3];
	unsigned int i;
	int ret;
	if (!of_machine_is_compatible("xiaomi,book-12.4"))
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0xaa00000 || resource_size(res) != SZ_1M)
		return -EINVAL;
	ret = of_property_read_u32_array(dev->of_node, "interrupts", interrupt, 3);
	if (ret || interrupt[0] != 0 || interrupt[1] != 174 || interrupt[2] != 4)
		return -EINVAL;
	ret = of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 0, &args);
	if (ret)
		return ret;
	ret = args.args_count == 2 && args.args[0] == 0x2300 &&
		      (args.args[1] == 0x60 || args.args[1] == 0x64) &&
		      (of_device_is_compatible(args.np, "qcom,sc8180x-smmu-500") ||
		       of_device_is_compatible(args.np, "qcom,sm8150-smmu-500"))
		  ? 0
		  : -EINVAL;
	if (!ret && out_mask)
		*out_mask = args.args[1];
	of_node_put(args.np);
	if (ret)
		return ret;
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	if (!of_property_read_bool(node, "no-map")) {
		of_node_put(node);
		return -EINVAL;
	}
	rmem = of_reserved_mem_lookup(node);
	of_node_put(node);
	if (!rmem || rmem->base != 0x8bd80000 || rmem->size != 0x500000)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(domains); i++) {
		int index =
		    of_property_match_string(dev->of_node, "power-domain-names", domains[i]);
		if (index < 0)
			return index;
		ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
						 "#power-domain-cells", index, &args);
		if (ret)
			return ret;
		of_node_put(args.np);
	}
	return 0;
}

static void sc_v4l2_release(struct v4l2_device *v4l2)
{
	struct sc8180x_preflight *sc = container_of(v4l2, struct sc8180x_preflight, v4l2);
	kfree(sc);
}

int iris_sc8180x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sc8180x_preflight *sc;
	struct sc8180x_boot *boot;
	struct iris_core *core;
	u32 iommu_mask = 0x60;
	unsigned int i;
	int ret;
	if (sc_bringup != 0 && (sc_bringup != 115))
		return -EINVAL;
	if (sc_test_vpx && (sc_bringup != 115 ||
	    (sc_test_vpx != 8 && sc_test_vpx != 9 && sc_test_vpx != 10)))
		return -EINVAL;
	if (sc_test_10bit && sc_bringup != 115)
		return -EINVAL;
	boot = iris_sc_boot_alloc(dev);
	if (!boot)
		return -ENOMEM;
	core = iris_sc_boot_core(boot);
	if (sc_bringup == 115) {
		core->sc8180x_host_buffers = true;
		core->sc8180x_test_vpx = sc_test_vpx;
		core->sc8180x_test_10bit = sc_test_10bit;
        core->sc8180x_flexible = true;
        core->sc8180x_reorder = true;
        core->sc8180x_present = true;
		core->sc8180x_v4l2_sessions = sc_bringup >= 59;
		core->sc8180x_host_streaming = sc_bringup >= 60;
		core->sc8180x_session_config = sc_bringup >= 61;
		core->sc8180x_buffer_query = sc_bringup >= 62;
		core->sc8180x_internal_buffers = sc_bringup >= 63;
		core->sc8180x_load_resources = sc_bringup >= 64;
		core->sc8180x_release_resources = sc_bringup >= 65;
		core->sc8180x_session_start = sc_bringup >= 66;
		core->sc8180x_session_stop = sc_bringup >= 67;
		core->sc8180x_output_buffers = sc_bringup >= 68 && sc_bringup <= 71;
		core->sc8180x_event_notify = sc_bringup >= 69;
		core->sc8180x_fill_buffers = sc_bringup >= 72;
		core->sc8180x_fill_pool = sc_bringup >= 74;
		core->sc8180x_decode_test = sc_bringup >= 75;
		core->sc8180x_v4l2_bridge = sc_bringup >= 76;
		core->sc8180x_multi_frame = sc_bringup >= 77;
		core->sc8180x_recycle_output = sc_bringup >= 78;
		core->sc8180x_motion = sc_bringup >= 79;
		core->sc8180x_ip_stream = sc_bringup >= 80;
		core->sc8180x_eos_test = sc_bringup >= 81;
		core->sc8180x_stream_test = sc_bringup >= 82;
		core->sc8180x_async_drain = sc_bringup >= 84;
		core->sc8180x_long_stream = sc_bringup >= 85;
		core->sc8180x_resume = false;
		core->sc8180x_zero_alloc_eos = sc_bringup == 89 || sc_bringup == 90;
		core->sc8180x_iris1_eos = sc_bringup == 90;
		core->sc8180x_host_drain = false;
		core->sc8180x_source_change = sc_bringup >= 92;
		iris_init_ops(core);
		iris_session_init_caps(core);
	}
	ret = sc_validate_dt(pdev, &iommu_mask);
	if (ret)
		return dev_err_probe(dev, ret, "SC8180X diagnostic DT preflight\n");
	for (i = 0; i < ARRAY_SIZE(clocks); i++) {
		struct clk *clk = devm_clk_get(dev, clocks[i]);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk), "clock %s\n", clocks[i]);
		iris_sc_boot_clock(boot, i, clk);
	}
	for (i = 0; i < ARRAY_SIZE(resets); i++) {
		struct reset_control *rst = devm_reset_control_get_exclusive(dev, resets[i]);
		if (IS_ERR(rst))
			return dev_err_probe(dev, PTR_ERR(rst), "reset %s\n", resets[i]);
		iris_sc_boot_reset(boot, i, rst);
	}
	for (i = 0; i < ARRAY_SIZE(paths); i++) {
		struct icc_path *path = devm_of_icc_get(dev, paths[i]);
		if (IS_ERR_OR_NULL(path))
			return dev_err_probe(dev, path ? PTR_ERR(path) : -ENODEV,
					     "interconnect %s\n", paths[i]);
		iris_sc_boot_icc(boot, i, path);
	}
	sc = kzalloc(sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	sc->boot = boot;
	sc->iommu_mask = iommu_mask;
	mutex_init(&sc->boot_lock);
	sc->v4l2.release = sc_v4l2_release;
	ret = v4l2_device_register(dev, &sc->v4l2);
	if (ret) {
		kfree(sc);
		return ret;
	}
	sc->video = video_device_alloc();
	if (!sc->video) {
		ret = -ENOMEM;
		goto unregister_v4l2;
	}
	strscpy(sc->video->name, "sc8180x-iris-preflight", sizeof(sc->video->name));
	sc->video->v4l2_dev = &sc->v4l2;
	sc->video->fops = &sc_file_ops;
	sc->video->ioctl_ops = &sc_ioctl_ops;
	sc->video->release = video_device_release;
	sc->video->vfl_dir = VFL_DIR_M2M;
	sc->video->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE;
	if (sc_bringup == 115) {
		strscpy(sc->video->name, "qcom-iris-decoder", sizeof(sc->video->name));
		/* Use per-instance ctx_q_lock via m2m_ctx->q_lock so concurrent
		 * decode sessions never serialize on a single device ioctl mutex.
		 */
		sc->video->lock = NULL;
		core->vdev_dec = sc->video;
		video_set_drvdata(sc->video, core);
		sc->video->fops = core->iris_v4l2_file_ops;
		sc->video->ioctl_ops = iris_host_buffer_ioctl_ops(core->sc8180x_host_streaming);
		sc->video->device_caps |= V4L2_CAP_STREAMING;
	}
	platform_set_drvdata(pdev, sc);
	ret = device_add_groups(dev, sc_groups);
	if (ret)
		goto release_video;
	ret = video_register_device(sc->video, VFL_TYPE_VIDEO, -1);
	if (ret) {
		device_remove_groups(dev, sc_groups);
		goto release_video;
	}
	if (sc_bringup == 115 && sc_encoder) {
		struct device_node *sec_np =
			of_find_compatible_node(NULL, NULL, "certe,sc8180x-venus-sec-non-pixel");
		bool has_sec_np = sec_np && of_property_present(sec_np, "qcom,secure-vmid");

		of_node_put(sec_np);
		if (has_sec_np)
			sc->video_enc = video_device_alloc();
		if (sc->video_enc) {
			strscpy(sc->video_enc->name, "qcom-iris-encoder",
				sizeof(sc->video_enc->name));
			sc->video_enc->v4l2_dev = &sc->v4l2;
			sc->video_enc->lock = NULL;
			sc->video_enc->release = video_device_release;
			sc->video_enc->vfl_dir = VFL_DIR_M2M;
			sc->video_enc->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE |
						     V4L2_CAP_STREAMING;
			core->vdev_enc = sc->video_enc;
			video_set_drvdata(sc->video_enc, core);
			sc->video_enc->fops = core->iris_v4l2_file_ops;
			sc->video_enc->ioctl_ops = iris_host_enc_ioctl_ops();
			ret = video_register_device(sc->video_enc, VFL_TYPE_VIDEO, -1);
			if (ret) {
				dev_warn(dev, "SC8180X Iris encoder registration failed: %d\n", ret);
				core->vdev_enc = NULL;
				video_device_release(sc->video_enc);
				sc->video_enc = NULL;
			}
		}
	}
	dev_info(dev,
		 "SC8180X Iris registered: dec=%s enc=%s; sc_bringup=%u; %s\n",
		 video_device_node_name(sc->video),
		 sc->video_enc ? video_device_node_name(sc->video_enc) : "none",
		 sc_bringup,
		 sc_bringup == 115 ? "firmware starts on buffer allocation" :
		 "streaming disabled");
	return 0;
release_video:
	platform_set_drvdata(pdev, NULL);
	video_device_release(sc->video);
unregister_v4l2:
	v4l2_device_unregister(&sc->v4l2);
	v4l2_device_put(&sc->v4l2);
	return ret;
}

void iris_sc8180x_remove(struct platform_device *pdev)
{
	struct sc8180x_preflight *sc = platform_get_drvdata(pdev);

	device_remove_groups(&pdev->dev, sc_groups);
	if (sc->video_enc)
		video_unregister_device(sc->video_enc);
	video_unregister_device(sc->video);
	iris_sc_enc_cleanup_sec_np(sc->boot);
	v4l2_device_unregister(&sc->v4l2);
	v4l2_device_put(&sc->v4l2);
	platform_set_drvdata(pdev, NULL);
}
