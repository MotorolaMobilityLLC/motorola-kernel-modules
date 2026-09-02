/*
 * Copyright (C) 2023 Motorola Mobility LLC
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


#ifndef _MOTO_SCHED_COMMON_H_
#define _MOTO_SCHED_COMMON_H_

#include <linux/sched.h>
#include <linux/list.h>
#include <linux/types.h>
#include <linux/atomic.h>
#include <linux/cgroup.h>
#include <linux/hashtable.h>
#if IS_ENABLED(CONFIG_SCHED_WALT)
#include <linux/sched/walt.h>
#endif
#include <drivers/android/binder_internal.h>

#define VERION 251105

#define cond_trace_printk(cond, fmt, ...)	\
do {										\
	if (cond)								\
		trace_printk(fmt, ##__VA_ARGS__);	\
} while (0)

#define sched_err(fmt, ...) \
		pr_err("[moto_sched][%s]"fmt, __func__, ##__VA_ARGS__)
#define sched_warn(fmt, ...) \
		pr_warn("[moto_sched][%s]"fmt, __func__, ##__VA_ARGS__)
#define sched_debug(fmt, ...) \
		pr_info("[moto_sched][%s]"fmt, __func__, ##__VA_ARGS__)

#define DEBUG_BASE					(1 << 0)
#define DEBUG_LOCK					(1 << 1)
#define DEBUG_BINDER				(1 << 2)
#define DEBUG_MDPF				(1 << 3)

#define UX_ENABLE_BASE				(1 << 0)
#define UX_ENABLE_INTERACTION		(1 << 1)
#define UX_ENABLE_LOCK				(1 << 2)
#define UX_ENABLE_BINDER			(1 << 3)
#define UX_ENABLE_AUDIO				(1 << 4)
#define UX_ENABLE_CAMERA			(1 << 5)
#define UX_ENABLE_KSWAPD			(1 << 6)
#define UX_ENABLE_BOOST				(1 << 7)
#define UX_ENABLE_KERNEL			(1 << 8)
#define UX_ENABLE_MDPF				(1 << 9)
#define UX_ENABLE_KWORKER                       (1 << 10)
#define UX_ENABLE_IRQWTH			(1 << 11)
#define UX_ENABLE_PERCPU_RWSEM			(1 << 12)
#define UX_ENABLE_BEST_BTHD			(1 << 13)
#define UX_ENABLE_VERITY_KWORKER		(1 << 14)

/* define for UX thread type, keep same as the define in java file */
#define UX_TYPE_PERF_DAEMON			(1 << 0)
#define UX_TYPE_AUDIO				(1 << 1)
#define UX_TYPE_INPUT				(1 << 2)
#define UX_TYPE_ANIMATOR			(1 << 3)
#define UX_TYPE_TOPAPP				(1 << 4)
#define UX_TYPE_TOPUI				(1 << 5)
#define UX_TYPE_LAUNCHER			(1 << 6)
#define UX_TYPE_KSWAPD				(1 << 7)
#define UX_TYPE_SYSTEM_LOCK			(1 << 8)
#define UX_TYPE_INHERIT_BINDER		(1 << 9)
#define UX_TYPE_LOW_LATENCY_BINDER	(1 << 10)
#define UX_TYPE_GESTURE_MONITOR		(1 << 11)
#define UX_TYPE_SF					(1 << 12)
#define UX_TYPE_AUDIOSERVICE		(1 << 13)
#define UX_TYPE_AUDIOAPP			(1 << 14)
#define UX_TYPE_NATIVESERVICE		(1 << 15)
#define UX_TYPE_CAMERASERVICE		(1 << 16)
#define UX_TYPE_SYSUI				(1 << 17)
#define UX_TYPE_SERVICEMANAGER		(1 << 18)
#define UX_TYPE_INHERIT_LOCK		(1 << 19)
#define UX_TYPE_CAMERAAPP			(1 << 20)
#define UX_TYPE_KERNEL				(1 << 21)
#define UX_TYPE_IO_PRIO_1			(1 << 22)
#define UX_TYPE_IO_PRIO_2			(1 << 23)
#define UX_TYPE_MDPF				(1 << 24)
#define UX_TYPE_FG_UI				(1 << 25)
#define UX_TYPE_SPECIFIC_ANIMATOR	(1 << 26)
#define UX_TYPE_FG_UI_CHECKED		(1 << 27)
#define UX_TYPE_IOBOOST			(1 << 28)

/* define for UX scene type, keep same as the define in java file */
#define UX_SCENE_LAUNCH				(1 << 0)
#define UX_SCENE_TOUCH				(1 << 1)
#define UX_SCENE_AUDIO				(1 << 2)
#define UX_SCENE_CAMERA				(1 << 3)
#define UX_SCENE_BOOST				(1 << 4)
#define UX_SCENE_INVALID			-1

/* define for MVP priority, the higher the better, should be in the range (11~100) */
#define UX_PRIO_HIGHEST		100

#define UX_PRIO_AUDIO		80
#define UX_PRIO_ANIMATOR	79
#define UX_PRIO_SYSTEM		78
#define UX_PRIO_MDPF		71 // must be aligned with walt.h!
#define UX_PRIO_TOPAPP		70 // must be aligned with walt.h!
#define UX_PRIO_CAMERA		69
#define UX_PRIO_KSWAPD		65 // must be aligned with walt.h!
#define UX_PRIO_OTHER		60

#define UX_PRIO_LOWEST		11
#define UX_PRIO_INVALID		-1

#define UX_DEPTH_MAX		5

enum {
	CGROUP_RESV = 0,
	CGROUP_DEFAULT = 1,         /* sys */
	CGROUP_FOREGROUND,
	CGROUP_BACKGROUND,
	CGROUP_TOP_APP,

	CGROUP_NRS,
};

/* Moto task struct */
struct moto_task_struct {
#if IS_ENABLED(CONFIG_MOTO_LOCKING_2)
	struct list_head owner_node;
	u64				owner;
	short			nice_backup;
	struct task_struct *task;
#endif

	u8				inherit_depth;
	u8				boost_kernel_lock_depth;
	char				cgr_type;
	u8				inherit_prio;
	int				ux_type;

	/* Verity enqueue context while queueing a worker. */
	u32				ioboost_context;

	u64				inherit_start;
	u64				boost_kernel_start;

	u16				uclamp[UCLAMP_CNT];
	u16				uclamp_pi[UCLAMP_CNT];
	bool				uclamp_active;
};

/* global vars and functions */
extern int __read_mostly moto_sched_enabled;
extern int __read_mostly moto_sched_debug;
extern int __read_mostly moto_sched_scene;
extern int __read_mostly moto_boost_prio;
extern int __read_mostly moto_boost_task_util;
extern pid_t __read_mostly global_systemserver_tgid;
extern pid_t __read_mostly global_launcher_tgid;
extern pid_t __read_mostly global_sysui_tgid;
extern pid_t __read_mostly global_sf_tgid;
extern pid_t __read_mostly global_audioapp_tgid;
extern pid_t __read_mostly global_camera_tgid;
extern atomic_t __read_mostly global_boost_pid;

extern void task_ux_type_set(int pid, int ux_type);
extern void task_ux_type_clear(int pid, int ux_type);
extern int task_get_origin_mvp_prio(struct task_struct *p, bool with_inherit);
extern int task_get_mvp_prio(struct task_struct *p, bool with_inherit);
extern unsigned int task_get_mvp_limit(struct task_struct *p, int mvp_prio);
#if IS_ENABLED(CONFIG_SCHED_MOTO_BINDERTRANS)
extern void binder_inherit_boost(void *bndrtrans, struct task_struct *task);
#else
extern void binder_inherit_ux_type(struct task_struct *task);
#endif
extern void binder_clear_inherited_ux_type(struct task_struct *task);
extern void binder_ux_type_set(struct task_struct *task);
extern void queue_ux_task(struct rq *rq, struct task_struct *task, int enqueue);
extern bool lock_inherit_ux_type(struct task_struct *owner, struct task_struct *waiter, char* lock_name);
extern bool lock_clear_inherited_ux_type(struct task_struct *waiter, char* lock_name);
extern void lock_protect_update_starttime(struct task_struct *tsk, unsigned long settime_jiffies, char* lock_name, void* pointer);
extern bool resched_task(struct task_struct *p, bool is_added_uxtype);
extern void register_vendor_comm_hooks(void);

static inline bool is_debuggable(int type) {
	return (moto_sched_debug & type) != 0;
}

static inline bool is_enabled(int type) {
	return (moto_sched_enabled & type) != 0;
}

static inline bool is_scene(int scene) {
	return (moto_sched_scene & scene) != 0;
}

static inline bool is_heavy_scene(void) {
	return (is_enabled(UX_ENABLE_INTERACTION) && is_scene(UX_SCENE_LAUNCH|UX_SCENE_TOUCH))
			|| (is_enabled(UX_ENABLE_BOOST) && is_scene(UX_SCENE_BOOST));
}

static inline unsigned long moto_task_util(struct task_struct *p)
{
#if IS_ENABLED(CONFIG_SCHED_WALT)
	struct walt_task_struct *wts = (struct walt_task_struct *)android_task_vendor_data(p);
	return wts->demand_scaled;
#else
	return READ_ONCE(p->se.avg.util_avg);
#endif
}

#if IS_ENABLED(CONFIG_MOTO_LOCKING_2)
static inline struct moto_task_struct *get_moto_task_struct(struct task_struct *t)
{
	struct moto_task_struct *mts = NULL;

	/* Skip idle thread */
	if (!t || !t->pid)
		return NULL;

	mts = (struct moto_task_struct *) READ_ONCE(t->android_oem_data1[0]);
	if (IS_ERR_OR_NULL(mts)) {
		pr_info("moto_task_struct not allocated for pid=%d, returning NULL.\n", t->pid);
		return NULL;
	}

	return mts;
}
#else
static inline struct moto_task_struct *get_moto_task_struct(struct task_struct *t)
{
	return (struct moto_task_struct *) t->android_oem_data1;
}
#endif

static inline int task_get_ux_type(struct task_struct *p)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	if (IS_ERR_OR_NULL(mts))
		return 0;
	return mts->ux_type;
}

static inline void task_add_ux_type(struct task_struct *p, int type)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	int old, new;
	if (IS_ERR_OR_NULL(mts))
		return;
	do {
		old = READ_ONCE(mts->ux_type);
		new = old | type;
	} while (cmpxchg(&mts->ux_type, old, new) != old);
}

static inline bool task_has_ux_type(struct task_struct *p, int type)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	if (IS_ERR_OR_NULL(mts))
		return false;
	return (mts->ux_type & type) != 0;
}

static inline void task_clr_ux_type(struct task_struct *p, int type)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	int old, new;
	if (IS_ERR_OR_NULL(mts))
		return;
	do {
		old = READ_ONCE(mts->ux_type);
		new = old & ~type;
	} while (cmpxchg(&mts->ux_type, old, new) != old);
}

static inline int get_task_cgroup_id(struct task_struct *task)
{
	struct cgroup_subsys_state *css = task_css(task, cpu_cgrp_id);
	return css ? css->id : -1;
}

static inline bool task_is_important_ux(struct task_struct *p)
{
	return task_get_mvp_prio(p, true) >= UX_PRIO_OTHER;
}

static inline bool current_is_important_ux(void)
{
	return task_get_mvp_prio(current, true) >= UX_PRIO_OTHER;
}

static inline bool is_pid_important_rt(int pid)
{
	return pid == global_sf_tgid;
}

static inline void task_set_lock_inherit_prio(struct task_struct *p, int depth, int prio)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	if (IS_ERR_OR_NULL(mts))
		return;
	mts->ux_type |= UX_TYPE_INHERIT_LOCK;
	mts->inherit_start = jiffies_to_nsecs(jiffies);
	mts->inherit_depth = depth;
	if (mts->inherit_prio < prio)
		mts->inherit_prio = prio;
}

static inline void task_set_binder_inherit_prio(struct task_struct *p, int prio)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	if (IS_ERR_OR_NULL(mts))
		return;
	mts->ux_type |= UX_TYPE_INHERIT_BINDER;
	if (mts->inherit_prio < prio)
		mts->inherit_prio = prio;
}

static inline int task_get_ux_depth(struct task_struct *t)
{
	struct moto_task_struct *mts = get_moto_task_struct(t);
	if (IS_ERR_OR_NULL(mts))
		return 0;

	return mts->inherit_depth;
}

static inline void task_clr_inherit_info(struct task_struct *p, int type)
{
	struct moto_task_struct *mts = get_moto_task_struct(p);
	if (IS_ERR_OR_NULL(mts))
		return;
	mts->ux_type &= ~type;
	if ((type & UX_TYPE_INHERIT_LOCK) && !(mts->ux_type & UX_TYPE_INHERIT_LOCK)) {
		mts->inherit_depth = 0;
		mts->inherit_start = 0;
	}
	if (!(mts->ux_type & (UX_TYPE_INHERIT_LOCK | UX_TYPE_INHERIT_BINDER)))
		mts->inherit_prio = 0;
}

/* msched_boost functions */
extern int moto_boost_init(void);
extern void moto_boost_exit(void);
struct file;
extern ssize_t moto_boost_proc_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos);
extern ssize_t moto_boost_proc_read(struct file *file, char __user *buf, size_t count, loff_t *ppos);
extern ssize_t moto_boost_time_proc_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos);
extern ssize_t moto_boost_time_proc_read(struct file *file, char __user *buf, size_t count, loff_t *ppos);
extern ssize_t moto_deboost_proc_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos);
extern ssize_t moto_deboost_proc_read(struct file *file, char __user *buf, size_t count, loff_t *ppos);

#endif /* _MOTO_SCHED_COMMON_H_ */
