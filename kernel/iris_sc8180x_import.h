/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_IMPORT_H
#define IRIS_SC8180X_IMPORT_H
#include <linux/types.h>
#include <linux/videodev2.h>
#define SC_IMPORT_COUNT 11
#define SC_IMPORT_BYTES 12533760u
struct iris_sc_import_output2 {
	__s32 fds[SC_IMPORT_COUNT];
};
#define VIDIOC_IRIS_SC_IMPORT_OUTPUT2 \
	_IOW('V', BASE_VIDIOC_PRIVATE + 1, struct iris_sc_import_output2)
struct iris_sc_output2_handoff {
	__u64 timestamp;
	__u32 op;
	__u32 slot;
	__u32 token;
	__u32 reserved;
};
#define IRIS_SC_OUTPUT2_ENABLE 1
#define IRIS_SC_OUTPUT2_ACQUIRE 2
#define IRIS_SC_OUTPUT2_RETURN 3
#define IRIS_SC_OUTPUT2_ENABLE_EXPORT 4
#define IRIS_SC_OUTPUT2_ENABLE_UBWC 5
#define VIDIOC_IRIS_SC_OUTPUT2_HANDOFF \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 2, struct iris_sc_output2_handoff)
struct iris_sc_output2_export_fd {
	__u64 timestamp;
	__u32 slot;
	__u32 token;
	__s32 fd;
	__u32 reserved;
};
#define VIDIOC_IRIS_SC_OUTPUT2_EXPORT \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 3, struct iris_sc_output2_export_fd)
#endif
