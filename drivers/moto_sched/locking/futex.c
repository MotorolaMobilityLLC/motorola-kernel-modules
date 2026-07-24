// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Moto. All rights reserved.
 */

#include <include/linux/sched.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 1, 0)
#include <linux/sched/cputime.h>
#endif
#include <kernel/sched/sched.h>
#include <include/linux/hrtimer.h>
#include <include/linux/futex.h>
#include <include/linux/sched/task.h>
#include <linux/pid.h>
#include <trace/hooks/futex.h>

#include "../msched_common.h"
#include "locking_main.h"

static bool is_target_ui_thread(struct task_struct *t)
{
	int len;
	char c;
	const char *comm;

	if (!t)
		return false;

	if (t->pid == t->tgid)
		return true;

	comm = t->comm;
	c = comm[0];

	if (c == 'U' && strncmp(comm, "Unity", 5) == 0)  // Game: Fast path to bypass non-'U' threads
		return true;

	if (c == '.' || (c >= '0' && c <= '9')) { // Flutter threads commonly start with '.' or a number
		len = strnlen(comm, TASK_COMM_LEN);
		if (len >= 3 && comm[len - 3] == '.' && comm[len - 2] == 'u' && comm[len - 1] == 'i') // Flutter: Precise index check to avoid full string comparison
			return true;
	}

	return false;
}

static void android_vh_futex_wake_this_handler(void *unused, int ret, int nr_wake, int target_nr,
		  struct task_struct *p)
{
	if (!p || !current)
		return;

	if (p->tgid != current->tgid)
		return;

	/* A genuine Graphics thread has the UX_TYPE_FG_UI flag and is never a UI thread itself.
	 * This breaks the propagation chain, preventing a boosted UI thread from acting as
	 * a source and causing excessive boosts. */
	bool current_is_fg = task_has_ux_type(current, UX_TYPE_FG_UI) && !task_has_ux_type(current, UX_TYPE_FG_UI_CHECKED);
	bool p_is_fg = task_has_ux_type(p, UX_TYPE_FG_UI) && !task_has_ux_type(p, UX_TYPE_FG_UI_CHECKED);

	if (!current_is_fg && p_is_fg) {
		if (unlikely(task_has_ux_type(current, UX_TYPE_FG_UI_CHECKED)))
			return;

		if (is_target_ui_thread(current)) {
			task_add_ux_type(current, UX_TYPE_FG_UI | UX_TYPE_FG_UI_CHECKED);
			if (unlikely(is_debuggable(DEBUG_BASE)))
				pr_info("FG_UI RT %s(pid=%d) is woken via futex by target %s(pid=%d), backwards marking as UX_TYPE_FG_UI\n",
					p->comm, p->pid, current->comm, current->pid);
		} else {
			task_add_ux_type(current, UX_TYPE_FG_UI_CHECKED);
		}
	}
}

void register_futex_vendor_hooks(void)
{
	register_trace_android_vh_futex_wake_this(
		android_vh_futex_wake_this_handler,
		NULL);
}

void unregister_futex_vendor_hooks(void)
{
	unregister_trace_android_vh_futex_wake_this(
		android_vh_futex_wake_this_handler,
		NULL);
}