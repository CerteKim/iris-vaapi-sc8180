/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_IRQ_PROGRESS_H
#define IRIS_SC8180X_IRQ_PROGRESS_H
#include <linux/errno.h>
/* Preserve the old stuck-source budget, but only consecutive IRQ callbacks
 * without an accepted HFI packet consume it. Productive IRQs reset it.
 * Finite per-IRQ drain/round limits and parser failure checks remain separate.
 */
#define SC_IRQ_NO_PROGRESS_LIMIT 65536u
struct sc_irq_progress { unsigned int empty; };
static inline int sc_irq_progress_record(struct sc_irq_progress *g,int progressed)
{
 if(progressed){g->empty=0;return 0;}
 if(g->empty>=SC_IRQ_NO_PROGRESS_LIMIT)return -ELOOP;
 g->empty++;return 0;
}
#endif
