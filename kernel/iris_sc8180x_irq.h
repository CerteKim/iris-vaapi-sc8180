/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef IRIS_SC8180X_IRQ_H
#define IRIS_SC8180X_IRQ_H
#define SC_IRQ_MASK 0x1f6u
#define SC_IRQ_HFI_BIT 0x4u
#define SC_IRQ_HFI_MASK (SC_IRQ_MASK & ~SC_IRQ_HFI_BIT)
#define SC_IRQ_WINDOW 0x1ffu
#define SC_IRQ_LIMIT 32u
/* Windows 2025: 14003ca68 MVN(mask), 14003ca6c ANDS(status).
 * Boot mask 0x1f6 is retained until CTRL_STATUS is ready. Stage55 showed
 * bit2 pending but masked and no IRQ; Stage56 clears its mask like nabu VPU5.
 */
static inline unsigned int sc_irq_pending(unsigned int status, unsigned int mask)
{
 return status & ~mask;
}
static inline int sc_irq_values_valid(unsigned int status, unsigned int mask,
                                     unsigned int expected_mask)
{
 return (expected_mask == SC_IRQ_MASK || expected_mask == SC_IRQ_HFI_MASK) &&
        mask == expected_mask && !(sc_irq_pending(status, mask) & ~SC_IRQ_WINDOW);
}
#endif
