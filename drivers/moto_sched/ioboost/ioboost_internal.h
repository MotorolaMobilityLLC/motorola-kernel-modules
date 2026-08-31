/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Motorola Mobility LLC
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifndef _MOTO_IOBOOST_INTERNAL_H_
#define _MOTO_IOBOOST_INTERNAL_H_

#include <linux/preempt.h>
#include <linux/types.h>

#include "../msched_common.h"

enum moto_ioboost_source {
	MOTO_IOBOOST_NONE = 0,
	MOTO_IOBOOST_FS_VERITY,
	MOTO_IOBOOST_DM_VERITY,
};

/*
 * ioboost_context is set while a verity function queues its worker. It uses
 * the low two bits for the source and the remaining bits for IRQ nesting.
 *
 * android_rvh_try_to_wake_up() consumes this context synchronously when it
 * wakes the kworker. The kworker's UX_TYPE_IOBOOST is then cleared on its next
 * dequeue, so no per-worker timeout state is required.
 */
#define MOTO_IOBOOST_CTX_SOURCE_MASK	0x3U
#define MOTO_IOBOOST_CTX_SOURCE_BITS	2

static inline unsigned int moto_ioboost_irq_context(void)
{
	return preempt_count() & (SOFTIRQ_MASK | HARDIRQ_MASK | NMI_MASK);
}

static inline u32 moto_ioboost_make_ctx(enum moto_ioboost_source source)
{
	return (moto_ioboost_irq_context() << MOTO_IOBOOST_CTX_SOURCE_BITS) |
		(source & MOTO_IOBOOST_CTX_SOURCE_MASK);
}

static inline enum moto_ioboost_source moto_ioboost_ctx_source(u32 ctx)
{
	return (enum moto_ioboost_source)(ctx & MOTO_IOBOOST_CTX_SOURCE_MASK);
}

static inline unsigned int moto_ioboost_ctx_irq_context(u32 ctx)
{
	return ctx >> MOTO_IOBOOST_CTX_SOURCE_BITS;
}

static inline u32 moto_ioboost_get_context(struct moto_task_struct *mts)
{
	return READ_ONCE(mts->ioboost_context);
}

static inline u32 moto_ioboost_xchg_context(struct moto_task_struct *mts,
		u32 new_ctx)
{
	return xchg(&mts->ioboost_context, new_ctx);
}

struct moto_task_struct *moto_ioboost_task_data(struct task_struct *task);

int moto_ioboost_probe_init(void);
void moto_ioboost_probe_exit(void);

#endif /* _MOTO_IOBOOST_INTERNAL_H_ */
