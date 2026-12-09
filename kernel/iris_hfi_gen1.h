/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#ifndef __IRIS_HFI_GEN1_H__
#define __IRIS_HFI_GEN1_H__

struct iris_core;
struct iris_inst;

void iris_hfi_gen1_command_ops_init(struct iris_core *core);
void iris_hfi_gen1_response_ops_init(struct iris_core *core);
struct iris_inst *iris_hfi_gen1_get_instance(void);
int iris_hfi_gen1_session_open_locked(struct iris_inst *inst);
int iris_hfi_gen1_session_close_locked(struct iris_inst *inst);

void iris_hfi_gen1_process_packet(struct iris_core *core, void *packet);

#endif
