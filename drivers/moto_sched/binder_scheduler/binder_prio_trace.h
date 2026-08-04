/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2025 Moto. All rights reserved.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM binder_scheduler

#if !defined(_TRACE_BINDER_PRIO_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_BINDER_PRIO_H

#include <linux/sched.h>
#include <linux/tracepoint.h>

TRACE_EVENT(binder_prio_protect,

	TP_PROTO(struct task_struct *task, int action, int transaction_id,
		 int saved_policy, int saved_prio),

	TP_ARGS(task, action, transaction_id, saved_policy, saved_prio),

	TP_STRUCT__entry(
		__field(pid_t, pid)
		__field(pid_t, tgid)
		__field(unsigned int, policy)
		__field(int, prio)
		__array(char, comm, TASK_COMM_LEN)
		__field(pid_t, caller_pid)
		__field(pid_t, caller_tgid)
		__array(char, caller_comm, TASK_COMM_LEN)
		__field(int, action)
		__field(int, transaction_id)
		__field(int, saved_policy)
		__field(int, saved_prio)
	),

	TP_fast_assign(
		__entry->pid = task->pid;
		__entry->tgid = task->tgid;
		__entry->policy = task->policy;
		__entry->prio = task->prio;
		memcpy(__entry->comm, task->comm, TASK_COMM_LEN);
		__entry->caller_pid = current->pid;
		__entry->caller_tgid = current->tgid;
		memcpy(__entry->caller_comm, current->comm, TASK_COMM_LEN);
		__entry->action = action;
		__entry->transaction_id = transaction_id;
		__entry->saved_policy = saved_policy;
		__entry->saved_prio = saved_prio;
	),

	TP_printk("task=%d/%d (%s) policy=%u prio=%d "
		  "caller=%d/%d (%s) action=%s transaction=%d "
		  "old_saved=[%d,%d]",
		__entry->pid, __entry->tgid, __entry->comm,
		__entry->policy, __entry->prio,
		__entry->caller_pid, __entry->caller_tgid,
		__entry->caller_comm,
		__print_symbolic(__entry->action,
			{ 0, "skip" },
			{ 1, "restore_fixup" },
			{ 2, "restore_unhandled" }),
		__entry->transaction_id, __entry->saved_policy,
		__entry->saved_prio)
);

#endif /* _TRACE_BINDER_PRIO_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH binder_scheduler
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE binder_prio_trace

#include <trace/define_trace.h>
