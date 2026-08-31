// SPDX-License-Identifier: GPL-2.0-only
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

#define pr_fmt(fmt) "moto_ioboost: " fmt

#include <linux/interrupt.h>
#include <linux/sched.h>
#include <trace/hooks/sched.h>

#include "ioboost.h"
#include "ioboost_internal.h"
#include "ioboost_trace.h"

struct moto_task_struct *moto_ioboost_task_data(struct task_struct *task)
{
	if (!task)
		return NULL;

#if IS_ENABLED(CONFIG_MOTO_LOCKING_2)
	{
		struct moto_task_struct *mts;

		mts = (struct moto_task_struct *)READ_ONCE(task->android_oem_data1[0]);
		return IS_ERR_OR_NULL(mts) ? NULL : mts;
	}
#else
	return (struct moto_task_struct *)task->android_oem_data1;
#endif
}

static bool moto_ioboost_context_valid(struct moto_task_struct *mts,
		enum moto_ioboost_source *source)
{
	u32 ctx;

	ctx = moto_ioboost_get_context(mts);
	*source = moto_ioboost_ctx_source(ctx);
	if (*source == MOTO_IOBOOST_NONE)
		return false;

	/*
	 * Compare only hardirq/softirq/NMI nesting.  try_to_wake_up() adds its
	 * own preempt-disable/spinlock nesting, which must not invalidate the
	 * causal marker.  An unrelated interrupt preempting the marked task has
	 * different interrupt bits and is rejected.
	 */
	return moto_ioboost_ctx_irq_context(ctx) == moto_ioboost_irq_context();
}

static void moto_ioboost_try_to_wake_up(void *unused, struct task_struct *p)
{
	struct moto_task_struct *waker_mts, *worker_mts;
	enum moto_ioboost_source source;

	if (!is_enabled(UX_ENABLE_VERITY_KWORKER) || !in_interrupt() || !p ||
	    !(p->flags & PF_WQ_WORKER))
		return;

	waker_mts = moto_ioboost_task_data(current);
	if (!waker_mts || !moto_ioboost_context_valid(waker_mts, &source))
		return;

	worker_mts = moto_ioboost_task_data(p);
	if (!worker_mts)
		return;

	task_add_ux_type(p, UX_TYPE_IOBOOST);

	trace_msched_boost_verity_kworker(p, source, true);
}

static int moto_ioboost_register_hooks(void)
{
	int ret;

	ret = register_trace_android_rvh_try_to_wake_up(
		moto_ioboost_try_to_wake_up, NULL);
	if (ret)
		return ret;

	return 0;
}

int moto_ioboost_init(void)
{
	int ret;

	ret = moto_ioboost_probe_init();
	if (ret) {
		pr_info("disabled: no usable verity probe (%d)\n", ret);
		return ret;
	}

	ret = moto_ioboost_register_hooks();
	if (ret) {
		pr_err("failed to register hooks: %d\n", ret);
		moto_ioboost_probe_exit();
		return ret;
	}

	pr_info("enabled\n");
	return 0;
}
