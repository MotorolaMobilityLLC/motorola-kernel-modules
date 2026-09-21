// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Motorola Mobility LLC. All rights reserved.
 */

#include <linux/sched.h>
#include <linux/version.h>
#include <linux/math64.h>
#include <linux/bitops.h>
#include <linux/sched/prio.h>
#include <kernel/sched/sched.h>

#include <trace/hooks/sched.h>
#include "msched_common.h"
#include "msched_fair.h"
#include "msched_trace.h"

#if IS_ENABLED(CONFIG_UX_VRUNTIME_RESTORE)

#ifdef CONFIG_64BIT
# define SCHED_FIXEDPOINT_SHIFT		10
# define scale_load_down(w) \
	({ \
		unsigned long __w = (w); \
		if (__w) \
			__w = max(2UL, __w >> SCHED_FIXEDPOINT_SHIFT); \
		__w; \
	})
#else
# define scale_load_down(w) (w)
#endif

#define WMULT_CONST	(~0U)
#define WMULT_SHIFT	32

static inline u64 msched_max_vruntime(u64 max_vruntime, u64 vruntime)
{
	s64 delta = (s64)(vruntime - max_vruntime);
	if (delta > 0)
		max_vruntime = vruntime;

	return max_vruntime;
}

static inline bool msched_protect_slice(struct sched_entity *se)
{
	return ((s64)(se->vprot - se->vruntime) > 0);
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 18, 0))
static inline s64 msched_entity_key(struct cfs_rq *cfs_rq, struct sched_entity *se)
{
	return (s64)(se->vruntime - cfs_rq->zero_vruntime);
}
#else
static inline s64 msched_entity_key(struct cfs_rq *cfs_rq, struct sched_entity *se)
{
	return (s64)(se->vruntime - cfs_rq->min_vruntime);
}
#endif

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 18, 0))
static u64 msched_avg_vruntime(struct cfs_rq *cfs_rq)
{
	struct sched_entity *curr = cfs_rq->curr;
	long weight = cfs_rq->sum_weight;
	s64 delta = 0;

	if (curr && !curr->on_rq)
		curr = NULL;

	if (weight) {
		s64 runtime = cfs_rq->sum_w_vruntime;

		if (curr) {
			unsigned long w = scale_load_down(curr->load.weight);

			runtime += msched_entity_key(cfs_rq, curr) * w;
			weight += w;
		}

		if (runtime < 0)
			runtime -= (weight - 1);

		delta = div_s64(runtime, weight);
	} else if (curr) {
		delta = curr->vruntime - cfs_rq->zero_vruntime;
	}

	return cfs_rq->zero_vruntime + delta;
}
#else
static u64 msched_avg_vruntime(struct cfs_rq *cfs_rq)
{
	struct sched_entity *curr = cfs_rq->curr;
	s64 avg = cfs_rq->avg_vruntime;
	long load = cfs_rq->avg_load;

	if (curr && curr->on_rq) {
		unsigned long weight = scale_load_down(curr->load.weight);

		avg += msched_entity_key(cfs_rq, curr) * weight;
		load += weight;
	}

	if (load) {
		if (avg < 0)
			avg -= (load - 1);
		avg = div_s64(avg, load);
	}

	return cfs_rq->min_vruntime + avg;
}
#endif

static void msched_update_inv_weight(struct load_weight *lw)
{
	unsigned long w;

	if (likely(lw->inv_weight))
		return;

	w = scale_load_down(lw->weight);

	if (BITS_PER_LONG > 32 && unlikely(w >= WMULT_CONST))
		lw->inv_weight = 1;
	else if (unlikely(!w))
		lw->inv_weight = WMULT_CONST;
	else
		lw->inv_weight = WMULT_CONST / w;
}

static u64 msched_calc_delta(u64 delta_exec, unsigned long weight, struct load_weight *lw)
{
	u64 fact = scale_load_down(weight);
	u32 fact_hi = (u32)(fact >> 32);
	int shift = WMULT_SHIFT;
	int fs;

	msched_update_inv_weight(lw);

	if (unlikely(fact_hi)) {
		fs = fls(fact_hi);
		shift -= fs;
		fact >>= fs;
	}

	fact = mul_u32_u32(fact, lw->inv_weight);

	fact_hi = (u32)(fact >> 32);
	if (fact_hi) {
		fs = fls(fact_hi);
		shift -= fs;
		fact >>= fs;
	}

	return mul_u64_u32_shr(delta_exec, fact, shift);
}

static inline u64 msched_calc_delta_fair(u64 delta, struct sched_entity *se)
{
	if (unlikely(se->load.weight != NICE_0_LOAD))
		delta = msched_calc_delta(delta, NICE_0_LOAD, &se->load);

	return delta;
}

void msched_exclude_ux_vruntime(struct task_struct *p)
{
	struct sched_entity *se = &p->se;
	struct cfs_rq *cfs_rq = cfs_rq_of(se);
	u64 avg_vrt;
	u64 b_vruntime;
	u64 b_deadline;
	s64 b_vlag;

	if (unlikely(!se || !cfs_rq))
		return;

	if (likely(!msched_protect_slice(se))) {
		if (trace_msched_exclude_ux_vruntime_enabled()) {
			b_vruntime = se->vruntime;
			b_deadline = se->deadline;
			b_vlag = se->vlag;
		}

		avg_vrt = msched_avg_vruntime(cfs_rq);
		se->vruntime = msched_max_vruntime(se->vprot, avg_vrt);

		if (se->vlag < 0)
			se->vlag = 0;

		if (unlikely(!se->slice))
			se->slice = sysctl_sched_base_slice;

		se->deadline = se->vruntime + msched_calc_delta_fair(se->slice, se);

		if (trace_msched_exclude_ux_vruntime_enabled()) {
			trace_msched_exclude_ux_vruntime(p, b_vruntime, b_deadline, b_vlag, avg_vrt, se->vruntime, se->deadline);
		}
	} else {
		trace_msched_vruntime_prot(p, se->vprot, se->vruntime);
	}
}
#endif

#if IS_ENABLED(CONFIG_UX_VRUNTIME_RESTORE)
void msched_android_rvh_enqueue_entity_handler(void *unused, struct cfs_rq *cfs_rq, struct sched_entity *se)
{
	if ((cfs_rq->curr == se) && entity_is_task(se)) {
		struct task_struct *tsk = task_of(se);
		if (task_is_important_ux(tsk)) {
			msched_exclude_ux_vruntime(tsk);
		}
	}
}

void register_fair_vendor_hooks(void)
{
	int ret = 0;

	ret = register_trace_android_rvh_enqueue_entity(msched_android_rvh_enqueue_entity_handler, NULL);
	if (ret)
		pr_info("register android_rvh_enqueue_entity failed, returned %d\n", ret);

}
#else
void register_fair_vendor_hooks(void) {}
#endif
