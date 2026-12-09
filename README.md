# iris-vaapi-sc8180

Hardware video decoding stack (Linux kernel DKMS driver + libva VA-API backend + device tree overlay) for **Qualcomm SC8180X (Venus 5.10 / Adreno A680)** devices running mainline Linux in EL1, developed and hardware-verified on the **Xiaomi Book S 12.4** (`xiaomi,book-12.4`).

Based on upstream [CFM880/nabu-iris](https://github.com/CFM880/nabu-iris) (`6323e318`) and [CFM880/iris-vaapi](https://github.com/CFM880/iris-vaapi) (`98524792`).

---

## Capabilities (Hardware-Verified on SC8180X / Book S 12.4)

| Feature | Support | Notes |
|---|---|---|
| **H.264** (CBP / Main / High) | Up to **4096×4096** (4K60) | Single-stream `NV12_UBWC` + Turnip GPU copy |
| **HEVC Main** (8-bit) | Up to **4096×4096** (4K60) | Single-stream `NV12_UBWC` + Turnip GPU copy |
| **HEVC Main 10** (10-bit P010) | Up to **4096×4096** (4K60) | Exported linear `OUTPUT2` dmabuf (zero kernel copy) |
| **VP8** | Up to **4096×4096** | Single-stream `NV12_UBWC` + Turnip GPU copy |
| **VP9 Profile 0** (8-bit) | Up to **4096×4096** (4K60) | Single-stream `NV12_UBWC` + Turnip GPU copy (incl. alt-ref) |
| **VP9 Profile 2** (10-bit P010) | Up to **4096×4096** (4K30+) | Exported linear `OUTPUT2` dmabuf (incl. alt-ref) |
| **Concurrent sessions** | Up to **8 active sessions** | Per-session locking, IRQ routing, and fault isolation (`SC_MAX_SESSIONS=8`, 2400 MiB IOVA budget) |
| **Dynamic Resolution Change (DRC)** | **Mid-stream grow & shrink** | Full `SEQ_CHANGED` drain/flush/reallocate/continue (H.264/HEVC/VP8/VP9) + per-frame VP9 crop |
| **Dynamic VPU DVFS** | **240 / 338 / 365 / 444 / 533 MHz** | Multi-session aggregated clock, MMCX corner, and ICC bandwidth scaling; idles at 240 MHz / MMCX 64 |
| **VA-API integration** | `/usr/lib/dri/msm_drv_video.so` | Standard libva auto-discovery for DRM driver `msm` (FFmpeg, mpv, Chromium/Chrome) |

> **Known limitations**: Video encoding is not supported. Firmware runs in EL1 and blocks system `s2idle` after first decode until reboot (`sc_s2idle_test=1` permits a single test suspend). Requires the device's proprietary `qcvss8180.mbn` firmware in `/lib/firmware/qcom/sc8180x/`.

---

## Repository Layout

```
.
├── kernel/                 # Out-of-tree DKMS kernel module (qcom-iris-book-s.ko) + dkms.conf
├── vaapi/                  # libva VA-API driver (msm_drv_video.so) + unit tests
├── dts/                    # Device tree overlay for Xiaomi Book S 12.4 (book-s-iris.dtso)
├── modprobe.d/             # Default kernel module parameters (70-xiaomi-book-iris.conf)
├── scripts/                # Hardware verification scripts (multi-session + DRC)
├── LICENSES/               # GPL-2.0-only (kernel) and GPL-2.0-or-later (vaapi)
└── Makefile                # Convenience build targets
```

---

## Building & Testing

### Prerequisites

- Linux kernel headers for an EL1 SC8180X kernel (verified on Linux 7.3 `linux-mibook-mainline`)
- `libva`, `libdrm`, `mesa` (Turnip Vulkan ICD), `vulkan-icd-loader`, `vulkan-headers`, `libglvnd`, `dtc`, `dkms`
- Proprietary Venus 5.10 firmware `qcvss8180.mbn` installed under `/lib/firmware/qcom/sc8180x/`

### Build VA-API Driver & Run Unit Tests

```sh
make vaapi
make check
```

### Build Device Tree Overlay

```sh
make dtbo
```

### Build Kernel Module

```sh
make kernel KDIR=/usr/lib/modules/$(uname -r)/build
```

### Verify Installed Stack on Hardware

```sh
vainfo --display drm --device /dev/dri/renderD128
cat /sys/bus/platform/devices/aa00000.video-codec/preflight
python3 scripts/verify_ms_drc.py
```

---

## Adapting to Other SC8180X Devices

The kernel module (`kernel/`) and VA-API driver (`vaapi/`) target the SC8180X Venus 5.10 video block and Adreno A680 UBWC geometry (`channels=8, mal=32, hbb=15`) directly:

1. Provide the board's signed `qcvss8180.mbn` firmware.
2. Add a board-specific overlay under `dts/` (using `dts/book-s-iris.dtso` as a template to enable `&venus` with the matching compatible string and firmware path).
3. Update `BUILD_EXCLUSIVE_KERNEL` in `kernel/dkms.conf` if using a different kernel package name.

---

## Packaging

Arch Linux ARM packaging for Xiaomi Book S 12.4 lives in [CerteKim/zcc-aur](https://github.com/CerteKim/zcc-aur) (`packages/xiaomi-book-iris`).

---

## License

- `kernel/`: **GPL-2.0-only** (see `LICENSES/GPL-2.0-kernel`)
- `vaapi/`: **GPL-2.0-or-later** (see `LICENSES/GPL-2.0-vaapi`)
