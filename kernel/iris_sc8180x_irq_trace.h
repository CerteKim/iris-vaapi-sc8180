/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_IRQ_TRACE_H
#define IRIS_SC8180X_IRQ_TRACE_H
/* Retain boot handoff diagnostics. Normal ACK tracing is opt-in through
 * dynamic debug, so console/journal work does not run on every frame IRQ.
 * Register accesses, barriers, counters and error paths stay unchanged.
 */
#define sc_irq_trace(dev, prearm, ...) do { \
 if (prearm) dev_info(dev, __VA_ARGS__); \
 else dev_dbg(dev, __VA_ARGS__); \
} while (0)
#endif
