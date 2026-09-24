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

#include <linux/module.h>
#include <trace/hooks/mm.h>
#include <linux/pagemap.h>
#include <linux/sched/rt.h>
#include <linux/version.h>
#include <linux/gfp.h>
#include <linux/cgroup.h>
#include <linux/jiffies.h>
#include <trace/hooks/cgroup.h>
#include <trace/hooks/iommu.h>
#include <trace/hooks/vmscan.h>
#include "../moto_sched/msched_common.h"

extern int __attribute__((weak)) task_get_mvp_prio(struct task_struct *p, bool with_inherit);
static int (* volatile safe_get_mvp_prio)(struct task_struct *, bool) = &task_get_mvp_prio;

#define CREATE_TRACE_POINTS
#include "moto_mmap_fault_trace.h"

#if IS_ENABLED(CONFIG_SCHED_WALT)
#include <linux/sched/walt.h>
#endif

static int ramsize_GB;
static int max_ra_pages = -1;
module_param(max_ra_pages, int, S_IRUGO | S_IWUSR);
MODULE_PARM_DESC(max_ra_pages, "Max read ahead pages");

#define LAUNCHER_TOP_BYPASS_MS 600

#define MMAP_FAULT_BYPASS_RT			BIT(0)
#define MMAP_FAULT_BYPASS_MVP_TOPAPP		BIT(1)
#define MMAP_FAULT_BYPASS_LAUNCHER_WINDOW	BIT(2)

static unsigned long launcher_top_bypass_deadline;

static inline bool task_in_top_app_group(struct task_struct *p)
{
#if IS_ENABLED(CONFIG_SCHED_WALT)
	struct walt_task_struct *wts = (struct walt_task_struct *)android_task_vendor_data(p);
	return (rcu_access_pointer(wts->grp) != NULL);
#else
	return get_task_cgroup_id(p) == CGROUP_TOP_APP;
#endif
}

#if defined(TUNE_DISABLE_BG_READAROUND)
static void __nocfi moto_vh_should_fault_around(void *unused, struct vm_fault *vmf, bool *should_around)
{
	if (ramsize_GB > 6 || task_in_top_app_group(current) || current->prio <= 120) {
		return;
	}

	*should_around = false;
	if (trace_mmap_disable_fault_around_enabled()) {
		trace_mmap_disable_fault_around(vmf->address, current->prio);
	}
}
#endif

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0)
static void __nocfi moto_vh_page_cache_readahead_start(void *unused, struct file *file, pgoff_t pgoff, unsigned int size, bool sync)
{
	if (sync) {
		trace_page_cache_readahead_sync_start(current, file, pgoff, size);

	} else {
		trace_page_cache_readahead_async_start(current, file, pgoff, size);
	}
}
#endif

#if LINUX_VERSION_CODE > KERNEL_VERSION(5, 15, 104) || (LINUX_VERSION_CODE > KERNEL_VERSION(5, 10, 177) && LINUX_VERSION_CODE < KERNEL_VERSION(5, 15, 0))
#ifndef TUNE_MMAP_READAROUND
#define TUNE_MMAP_READAROUND
#endif
#endif

/*
 * for __iommu_dma_alloc_pages, there is a loop to try to alloc pages from high-order to low-order fallback.
 * and this hook only change the high-order( > costly order) alloc behavior(which high probability will result more overhead than benifit).
 * which allow low order alloc to do reclaim behavior still, otherwise may end up with alloc fail.
 *
 * current value 9 is quite conservative - a more reasonable value might be around 5
 */
#define IOMMU_DMA_ALLOC_COSTLY_ORDER 9

#if defined(TUNE_MMAP_READAROUND)
static void __nocfi tune_mmap_readaround(void *p, unsigned int ra_pages, pgoff_t pgoff,
		pgoff_t *start, unsigned int *size, unsigned int *async_size)
{
	*start = max_t(long, 0, pgoff - max_ra_pages / 2);
	*size = max_ra_pages;
	*async_size = max_ra_pages / 4;
	return;
}
#else
static void __nocfi filemap_fault_get_page(void *p, struct vm_fault *vmf, struct page **page_out, bool *retry)
{
	struct file *file = vmf->vma->vm_file;
	pgoff_t offset = vmf->pgoff;
	struct page *page = NULL;
	struct file_ra_state *ra = NULL;
	struct address_space *mapping = NULL;
	unsigned int mmap_miss;
	unsigned int old_ra_pages = 0;

	if (!file)
		return;

	ra = &file->f_ra;
	if(!ra)
		return;

	mapping = file->f_mapping;
	page = find_get_page(mapping, offset);

	if (likely(page) && !(vmf->flags & FAULT_FLAG_TRIED)) {
		put_page(page);
    } else if (!page) {
		mmap_miss = READ_ONCE(ra->mmap_miss);
		if ((vmf->vma->vm_flags & VM_RAND_READ) ||
			(!ra->ra_pages) ||
			(vmf->vma->vm_flags & VM_SEQ_READ) ||
			mmap_miss > 100) {
			return;
		} else {
			old_ra_pages = ra->ra_pages;
			if (ra->ra_pages > max_ra_pages) {
				ra->ra_pages = max_ra_pages; // reduce the read ahead limit to 8 pages
				vmf->android_oem_data1[0] = old_ra_pages;
				vmf->android_oem_data1[1] = max_ra_pages;
			}
			return;
		}
	} else {
		put_page(page);
	}

	return;
}

static void __nocfi filemap_fault_cache_page(void *p, struct vm_fault *vmf, struct page *page)
{
	struct file *file = vmf->vma->vm_file;
	struct file_ra_state *ra = NULL;

	if (!file)
		return;

	ra = &file->f_ra;
	if(!ra)
		return;

	if ((ra->ra_pages == max_ra_pages) && (vmf->android_oem_data1[0] != 0)
			&& (vmf->android_oem_data1[1] == max_ra_pages)) {
			ra->ra_pages = (unsigned int)vmf->android_oem_data1[0]; //restore the old ra_pages
			vmf->android_oem_data1[0] = 0;
			vmf->android_oem_data1[1] = 0;
	}
}
#endif

static void adjust_alloc_flags(void *ignore,
				unsigned int order,
				gfp_t *alloc_flags)
{
	if (!alloc_flags) return;

	if (order >= IOMMU_DMA_ALLOC_COSTLY_ORDER) {
		pr_debug("adjust_alloc_flags, order=%d", order);
		if (*alloc_flags & __GFP_NOFAIL)
		    *alloc_flags &= ~__GFP_NOFAIL;

		*alloc_flags |= __GFP_NORETRY;
		*alloc_flags &= ~__GFP_RECLAIM;
	}
}

#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0))
static void moto_rvh_cpu_cgroup_attach(void *unused,
					struct cgroup_taskset *tset)
{
	struct task_struct *task;
	struct cgroup_subsys_state *css;
	pid_t launcher_tgid = READ_ONCE(global_launcher_tgid);

	(void)unused;
	if (launcher_tgid <= 0)
		return;

	cgroup_taskset_for_each(task, css, tset) {
		if (task->tgid != launcher_tgid)
			continue;

		if (css->id != CGROUP_TOP_APP)
			return;

		WRITE_ONCE(launcher_top_bypass_deadline,
			   jiffies + msecs_to_jiffies(LAUNCHER_TOP_BYPASS_MS));
		return;
	}
}

static bool launcher_top_bypass_active(void)
{
	unsigned long deadline = READ_ONCE(launcher_top_bypass_deadline);

	return deadline && time_before(jiffies, deadline);
}

static void throttle_direct_reclaim_bypass(void *ignore, bool *bypass)
{
	int prio = 0;
	unsigned int reason = 0;

	if (safe_get_mvp_prio) {
		prio = safe_get_mvp_prio(current, true);
	}

	if (rt_task(current))
		reason |= MMAP_FAULT_BYPASS_RT;
	if (prio >= UX_PRIO_TOPAPP)
		reason |= MMAP_FAULT_BYPASS_MVP_TOPAPP;
	/*
 	 * The launcher only triggers the launch bypass window. The window is
 	 * intentionally shared by whichever task is currently in the top-app
 	 * group, so the app being launched can benefit after it replaces the
 	 * launcher as top-app.
 	*/
	if (launcher_top_bypass_active() && task_in_top_app_group(current))
		reason |= MMAP_FAULT_BYPASS_LAUNCHER_WINDOW;

	if (reason) {
		*bypass = true;
		trace_mmap_fault_throttle_bypass(current, *bypass, reason);
	}
}
#endif

static int __nocfi __init moto_mmap_fault_init(void)
{
	int ret = 0;
	ramsize_GB = (totalram_pages() >> (30 - PAGE_SHIFT)) + 1;

	if (max_ra_pages == -1) {
		/* Set 8 pages for < 8G RAM and set 16 pages for >= 8G RAM */
		if (ramsize_GB < 8)
			max_ra_pages = 8;
		else
			max_ra_pages = 16;
	}
	register_trace_android_vh_adjust_alloc_flags(adjust_alloc_flags, NULL);
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0))
	register_trace_android_vh_throttle_direct_reclaim_bypass(throttle_direct_reclaim_bypass, NULL);
	register_trace_android_vh_page_cache_readahead_start(moto_vh_page_cache_readahead_start, NULL);
#endif

#if defined(TUNE_MMAP_READAROUND)
	pr_info("Using the new mmap fault driver, totalram size=%dGB", ramsize_GB);
	ret = register_trace_android_vh_tune_mmap_readaround(tune_mmap_readaround, NULL);
#else
	pr_info("Using the legacy mmap fault driver, totalram size=%dGB", ramsize_GB);
	ret = register_trace_android_vh_filemap_fault_get_page(filemap_fault_get_page, NULL) ?:
		register_trace_android_vh_filemap_fault_cache_page(filemap_fault_cache_page, NULL);
#endif
#if defined(TUNE_DISABLE_BG_READAROUND)
	ret = ret ?: register_trace_android_vh_should_fault_around(moto_vh_should_fault_around, NULL);
#endif
	if (ret != 0)
		return -ENXIO;
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0))
	/* Restricted vendor hooks (RVH) cannot be unregistered. */
	register_trace_android_rvh_cpu_cgroup_attach(moto_rvh_cpu_cgroup_attach, NULL);
#endif
	return 0;
}
static void __nocfi __exit moto_mmap_fault_exit(void)
{
#if (LINUX_VERSION_CODE >= KERNEL_VERSION(6, 6, 0))
	unregister_trace_android_vh_throttle_direct_reclaim_bypass(throttle_direct_reclaim_bypass, NULL);
	unregister_trace_android_vh_page_cache_readahead_start(moto_vh_page_cache_readahead_start, NULL);
#endif
	unregister_trace_android_vh_adjust_alloc_flags(adjust_alloc_flags, NULL);
#if defined(TUNE_MMAP_READAROUND)
	unregister_trace_android_vh_tune_mmap_readaround(tune_mmap_readaround, NULL);
#else
	unregister_trace_android_vh_filemap_fault_get_page(filemap_fault_get_page, NULL);
	unregister_trace_android_vh_filemap_fault_cache_page(filemap_fault_cache_page, NULL);
#endif
#if defined(TUNE_DISABLE_BG_READAROUND)
	unregister_trace_android_vh_should_fault_around(moto_vh_should_fault_around, NULL);
#endif
}

module_init(moto_mmap_fault_init);
module_exit(moto_mmap_fault_exit);
MODULE_DESCRIPTION("Motorola vendor mmap fault driver");
MODULE_LICENSE("GPL v2");
MODULE_SOFTDEP("pre: moto_sched");
