/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2025 Moto. All rights reserved.
 */

#define pr_fmt(fmt) "moto_sched: binder_prio: " fmt

#include <linux/version.h>

#include "binder_prio_protect.h"

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0) && \
	LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0))
#include <linux/compiler.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <trace/hooks/binder.h>

#include "../msched_common.h"

#define CREATE_TRACE_POINTS
#include "binder_prio_trace.h"
#undef CREATE_TRACE_POINTS

#define BINDER_PRIO_INVALID_POLICY	(-1)
#define BINDER_PRIO_INVALID_VALUE	(-1)
#define BINDER_PRIO_INVALID_TXN		(-1)

enum binder_prio_protect_action {
	BINDER_PRIO_PROTECT_SKIP = 0,
	BINDER_PRIO_PROTECT_RESTORE_FIXUP,
	BINDER_PRIO_PROTECT_RESTORE_UNHANDLED,
};

static __always_inline bool
binder_is_prio_protected_task(struct task_struct *task)
{
	pid_t protected_tgid;

	if (unlikely(!task))
		return false;

	/*
	 * Keep task matching centralized so additional protected threads can be
	 * added without changing the Binder hook implementation.
	 */
	protected_tgid = READ_ONCE(global_sf_tgid);
	return protected_tgid > 0 &&
		task->pid == protected_tgid &&
		task->tgid == protected_tgid &&
		task_has_ux_type(task, UX_TYPE_SF);
}

static void probe_android_vh_binder_priority_skip(void *unused,
		struct task_struct *task, bool *skip)
{
	(void)unused;

	if (unlikely(!skip) || !binder_is_prio_protected_task(task))
		return;

	/* Binder must not overwrite the scheduling state of a protected task. */
	*skip = true;
	trace_binder_prio_protect(task, BINDER_PRIO_PROTECT_SKIP,
			BINDER_PRIO_INVALID_TXN,
			BINDER_PRIO_INVALID_POLICY,
			BINDER_PRIO_INVALID_VALUE);
}

static void probe_android_vh_binder_restore_priority(void *unused,
		struct binder_transaction *t, struct task_struct *task)
{
	unsigned int current_policy;
	int current_prio;
	int saved_policy;
	int saved_prio;

	(void)unused;

	if (!binder_is_prio_protected_task(task))
		return;

	/*
	 * A NULL transaction is the proc->default_priority restore path. The
	 * existing hook does not expose the desired priority, so it cannot be
	 * safely changed here. Keep a trace record for validation.
	 */
	if (unlikely(!t)) {
		trace_binder_prio_protect(task,
				BINDER_PRIO_PROTECT_RESTORE_UNHANDLED,
				BINDER_PRIO_INVALID_TXN,
				BINDER_PRIO_INVALID_POLICY,
				BINDER_PRIO_INVALID_VALUE);
		return;
	}

	if (unlikely(!READ_ONCE(t->set_priority_called)))
		return;

	saved_policy = (int)READ_ONCE(t->saved_priority.sched_policy);
	saved_prio = READ_ONCE(t->saved_priority.prio);

	/*
	 * On 6.1, binder_transaction_priority() calls priority_skip before it
	 * saves t->saved_priority. A skipped transaction therefore reaches the
	 * restore hook with the kzalloc() value { SCHED_NORMAL, 0 }.
	 *
	 * Only repair that invalid value. This avoids changing a transaction
	 * whose priority was saved normally before these hooks became active.
	 */
	if (saved_policy != SCHED_NORMAL || saved_prio != 0)
		return;

	current_policy = READ_ONCE(task->policy);
	current_prio = READ_ONCE(task->normal_prio);
	WRITE_ONCE(t->saved_priority.sched_policy, current_policy);
	WRITE_ONCE(t->saved_priority.prio, current_prio);

	trace_binder_prio_protect(task, BINDER_PRIO_PROTECT_RESTORE_FIXUP,
			t->debug_id, saved_policy, saved_prio);
}
#endif

void binder_prio_protect_init(void)
{
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0) && \
	LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0))
	int ret;
	int unregister_ret;

	/* Restore must be active before priority skipping is enabled. */
	ret = register_trace_android_vh_binder_restore_priority(
			probe_android_vh_binder_restore_priority, NULL);
	if (ret) {
		pr_err("failed to register restore hook: %d\n", ret);
		return;
	}

	ret = register_trace_android_vh_binder_priority_skip(
			probe_android_vh_binder_priority_skip, NULL);
	if (!ret)
		return;

	pr_err("failed to register skip hook: %d\n", ret);
	unregister_ret = unregister_trace_android_vh_binder_restore_priority(
			probe_android_vh_binder_restore_priority, NULL);
	if (unregister_ret)
		pr_err("failed to unregister restore hook: %d\n",
			unregister_ret);
#endif
}
