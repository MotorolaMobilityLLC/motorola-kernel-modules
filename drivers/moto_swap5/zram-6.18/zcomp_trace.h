/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Motorola Mobility LLC. All rights reserved.
 */

#undef TRACE_SYSTEM
#define TRACE_SYSTEM moto_swap5

#if !defined(_TRACE_ZCOMP_H) || defined(TRACE_HEADER_MULTI_READ)
#define _TRACE_ZCOMP_H

#include <linux/tracepoint.h>
#include <linux/version.h>

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 8, 0)
#define __assign_str_compat(dst, src) __assign_str(dst)
#else
#define __assign_str_compat(dst, src) __assign_str(dst, src)
#endif

TRACE_EVENT(zcomp_compress_latency,
	TP_PROTO(const char *alg, u64 latency_ns, unsigned int src_len, unsigned int dst_len, int ret),

	TP_ARGS(alg, latency_ns, src_len, dst_len, ret),

	TP_STRUCT__entry(
		__string(alg, alg)
		__field(u64, latency_ns)
		__field(unsigned int, src_len)
		__field(unsigned int, dst_len)
		__field(int, ret)
	),

	TP_fast_assign(
		__assign_str_compat(alg, alg);
		__entry->latency_ns = latency_ns;
		__entry->src_len = src_len;
		__entry->dst_len = dst_len;
		__entry->ret = ret;
	),

	TP_printk("alg=%s latency=%llu ns src_len=%u dst_len=%u ret=%d",
		  __get_str(alg), __entry->latency_ns, __entry->src_len, __entry->dst_len, __entry->ret)
);

TRACE_EVENT(zcomp_decompress_latency,
	TP_PROTO(const char *alg, u64 latency_ns, unsigned int src_len, unsigned int dst_len, int ret),

	TP_ARGS(alg, latency_ns, src_len, dst_len, ret),

	TP_STRUCT__entry(
		__string(alg, alg)
		__field(u64, latency_ns)
		__field(unsigned int, src_len)
		__field(unsigned int, dst_len)
		__field(int, ret)
	),

	TP_fast_assign(
		__assign_str_compat(alg, alg);
		__entry->latency_ns = latency_ns;
		__entry->src_len = src_len;
		__entry->dst_len = dst_len;
		__entry->ret = ret;
	),

	TP_printk("alg=%s latency=%llu ns src_len=%u dst_len=%u ret=%d",
		  __get_str(alg), __entry->latency_ns, __entry->src_len, __entry->dst_len, __entry->ret)
);

#endif /* _TRACE_ZCOMP_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH ../../../motorola/kernel/modules/drivers/moto_swap5/zram-6.18
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE zcomp_trace

#include <trace/define_trace.h>
