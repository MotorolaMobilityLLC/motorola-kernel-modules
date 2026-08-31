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

#undef TRACE_SYSTEM
#define TRACE_SYSTEM moto_ioboost

#if !defined(_TRACE_MOTO_IOBOOST_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_MOTO_IOBOOST_H

#include <linux/sched.h>
#include <linux/tracepoint.h>
#include <linux/workqueue.h>

#include "ioboost_internal.h"

TRACE_EVENT(msched_boost_verity_kworker,
	TP_PROTO(struct task_struct *worker, int source, bool boost),
	TP_ARGS(worker, source, boost),
	TP_STRUCT__entry(
		__field(pid_t, pid)
		__array(char, comm, TASK_COMM_LEN)
		__field(int, source)
		__field(bool, boost)
	),
	TP_fast_assign(
		__entry->pid = worker->pid;
		memcpy(__entry->comm, worker->comm, TASK_COMM_LEN);
		__entry->source = source;
		__entry->boost = boost;
	),
	TP_printk("kworker=%d comm=%s source=%s boost=%d",
		__entry->pid, __entry->comm,
		__entry->source == MOTO_IOBOOST_FS_VERITY ? "fs-verity" :
		__entry->source == MOTO_IOBOOST_DM_VERITY ? "dm-verity" : "none",
		__entry->boost)
);

#endif /* _TRACE_MOTO_IOBOOST_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH ioboost
#define TRACE_INCLUDE_FILE ioboost_trace

#include <trace/define_trace.h>
