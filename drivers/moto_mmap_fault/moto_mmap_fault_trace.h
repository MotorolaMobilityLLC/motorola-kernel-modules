/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Motorola Mobility LLC. All rights reserved.
 * Motorola Mobility Confidential Restricted.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM moto_mmap_fault

#if !defined(_TRACE_MMAP_FAULT_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_MMAP_FAULT_H

#include <linux/tracepoint.h>
#include <linux/sched.h>

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 8, 0)
#define __assign_str_compat(dst, src) __assign_str(dst)
#else
#define __assign_str_compat(dst, src) __assign_str(dst, src)
#endif

TRACE_EVENT(mmap_fault_throttle_bypass,
	TP_PROTO(struct task_struct *p, bool bypass, unsigned int reason),

	TP_ARGS(p, bypass, reason),

	TP_STRUCT__entry(
		__field(pid_t, pid)
		__array(char, comm, TASK_COMM_LEN)
		__field(bool, bypass)
		__field(unsigned int, reason)
	),

	TP_fast_assign(
		__entry->pid = p->pid;
		memcpy(__entry->comm, p->comm, TASK_COMM_LEN);
		__entry->bypass = bypass;
		__entry->reason = reason;
	),

	TP_printk("pid=%d comm=%s bypass=%d reason=0x%x", __entry->pid,
		__entry->comm, __entry->bypass, __entry->reason)
);

DECLARE_EVENT_CLASS(mm_page_cache_readahead,

	TP_PROTO(struct task_struct *task, struct file *file, pgoff_t pgoff, unsigned int size),

	TP_ARGS(task, file, pgoff, size),

	TP_STRUCT__entry(
		__field(pid_t, pid)
		__string(name, file && file->f_path.dentry ?
			(const char *)file->f_path.dentry->d_name.name : "NULL")
		__field(unsigned long, ino)
		__field(unsigned long, pgoff)
		__field(unsigned int, size)
	),

	TP_fast_assign(
		__entry->pid = task->pid;
		__assign_str_compat(name, file && file->f_path.dentry ?
			(const char *)file->f_path.dentry->d_name.name : "NULL");
		__entry->ino = file && file->f_inode ? file->f_inode->i_ino : 0;
		__entry->pgoff = pgoff;
		__entry->size = size;
	),

	TP_printk("task=%d file=%s ino=%lu pgoff=%lu size=%u",
		__entry->pid, __get_str(name), __entry->ino, __entry->pgoff,
		__entry->size)
);

DEFINE_EVENT(mm_page_cache_readahead, page_cache_readahead_sync_start,
	TP_PROTO(struct task_struct *task, struct file *file, pgoff_t pgoff, unsigned int size),
	TP_ARGS(task, file, pgoff, size)
);

DEFINE_EVENT(mm_page_cache_readahead, page_cache_readahead_async_start,
	TP_PROTO(struct task_struct *task, struct file *file, pgoff_t pgoff, unsigned int size),
	TP_ARGS(task, file, pgoff, size)
);
#endif /* _TRACE_MMAP_FAULT_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH ../../../motorola/kernel/modules/drivers/moto_mmap_fault
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE moto_mmap_fault_trace

#include <trace/define_trace.h>
