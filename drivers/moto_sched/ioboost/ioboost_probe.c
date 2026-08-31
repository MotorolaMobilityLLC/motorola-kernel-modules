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

#include <linux/bio.h>
#include <linux/errno.h>
#include <linux/kprobes.h>
#include <linux/ptrace.h>
#include <linux/sched.h>
#include <linux/workqueue.h>

#include "ioboost_internal.h"

#if IS_ENABLED(CONFIG_KPROBES) && IS_ENABLED(CONFIG_KRETPROBES)

struct moto_ioboost_probe_data {
	u32 prev_ctx;
};

static int moto_ioboost_push_context(struct kretprobe_instance *ri,
		enum moto_ioboost_source source)
{
	struct moto_ioboost_probe_data *data = (void *)ri->data;
	struct moto_task_struct *mts;
	u32 ctx;

	mts = moto_ioboost_task_data(current);
	if (!mts)
		return 1;

	ctx = moto_ioboost_make_ctx(source);
	data->prev_ctx = moto_ioboost_xchg_context(mts, ctx);
	return 0;
}

static int moto_ioboost_restore_context(struct kretprobe_instance *ri,
		struct pt_regs *regs)
{
	struct moto_ioboost_probe_data *data = (void *)ri->data;
	struct moto_task_struct *mts;

	mts = moto_ioboost_task_data(current);
	if (!mts)
		return 0;

	moto_ioboost_xchg_context(mts, data->prev_ctx);
	return 0;
}

/* Only saves an fs-verity context in the current task. */
static int moto_ioboost_fs_entry(struct kretprobe_instance *ri,
		struct pt_regs *regs)
{
	struct work_struct *work;

	if (!is_enabled(UX_ENABLE_VERITY_KWORKER))
		return 1;

	work = (struct work_struct *)regs_get_kernel_argument(regs, 0);
	if (!work)
		return 1;

	return moto_ioboost_push_context(ri, MOTO_IOBOOST_FS_VERITY);
}

/* Only saves a successful dm-verity context in the current task. */
static int moto_ioboost_dm_entry(struct kretprobe_instance *ri,
		struct pt_regs *regs)
{
	struct bio *bio;

	if (!is_enabled(UX_ENABLE_VERITY_KWORKER))
		return 1;

	bio = (struct bio *)regs_get_kernel_argument(regs, 0);
	if (!bio)
		return 1;

	/*
	 * Stay conservative on error/FEC paths.  The successful path is the
	 * foreground latency path and queues dm-verity verification work.  This
	 * avoids attributing early verity_finish_io()/bio_endio() wakeups to the
	 * workqueue enqueue operation.
	 */
	if (READ_ONCE(bio->bi_status) != BLK_STS_OK)
		return 1;

	return moto_ioboost_push_context(ri, MOTO_IOBOOST_DM_VERITY);
}

/*
 * Newer kernels may call verity_bh_work() synchronously from verity_end_io().
 * Temporarily suppress the outer DM context during that direct execution so
 * wakeups produced by the verification body itself are never mistaken for the
 * worker wake caused by queue_work().  If verity_bh_work is actually queued,
 * it runs after verity_end_io returned and this probe is naturally a no-op.
 */
/* Only suppresses the nested dm-verity context during direct BH work. */
static int moto_ioboost_dm_bh_entry(struct kretprobe_instance *ri,
		struct pt_regs *regs)
{
	struct moto_ioboost_probe_data *data = (void *)ri->data;
	struct moto_task_struct *mts;
	u32 ctx;

	if (!is_enabled(UX_ENABLE_VERITY_KWORKER))
		return 1;

	mts = moto_ioboost_task_data(current);
	if (!mts)
		return 1;

	ctx = moto_ioboost_get_context(mts);
	if (moto_ioboost_ctx_source(ctx) != MOTO_IOBOOST_DM_VERITY ||
	    moto_ioboost_ctx_irq_context(ctx) != moto_ioboost_irq_context())
		return 1;

	data->prev_ctx = moto_ioboost_xchg_context(mts, 0);
	return 0;
}

static struct kretprobe fsverity_enqueue_rp = {
	.kp.symbol_name = "fsverity_enqueue_verify_work",
	.entry_handler = moto_ioboost_fs_entry,
	.handler = moto_ioboost_restore_context,
	.data_size = sizeof(struct moto_ioboost_probe_data),
};

static struct kretprobe dm_verity_endio_rp = {
	.kp.symbol_name = "verity_end_io",
	.entry_handler = moto_ioboost_dm_entry,
	.handler = moto_ioboost_restore_context,
	.data_size = sizeof(struct moto_ioboost_probe_data),
};

static struct kretprobe dm_verity_bh_rp = {
	.kp.symbol_name = "verity_bh_work",
	.entry_handler = moto_ioboost_dm_bh_entry,
	.handler = moto_ioboost_restore_context,
	.data_size = sizeof(struct moto_ioboost_probe_data),
};

static bool fs_probe_registered;
static bool dm_probe_registered;
static bool dm_bh_probe_registered;

void moto_ioboost_probe_exit(void)
{
	if (dm_bh_probe_registered) {
		unregister_kretprobe(&dm_verity_bh_rp);
		dm_bh_probe_registered = false;
	}

	if (dm_probe_registered) {
		unregister_kretprobe(&dm_verity_endio_rp);
		dm_probe_registered = false;
	}

	if (fs_probe_registered) {
		unregister_kretprobe(&fsverity_enqueue_rp);
		fs_probe_registered = false;
	}
}

int moto_ioboost_probe_init(void)
{
	int ret;

	ret = register_kretprobe(&fsverity_enqueue_rp);
	if (!ret) {
		fs_probe_registered = true;
		pr_info("fs-verity enqueue probe enabled\n");
	} else {
		pr_info("fs-verity unavailable, probe ret=%d\n", ret);
	}

	ret = register_kretprobe(&dm_verity_endio_rp);
	if (!ret) {
		dm_probe_registered = true;
		pr_info("dm-verity end_io probe enabled\n");
	} else {
		pr_info("dm-verity unavailable, probe ret=%d\n", ret);
	}

	/* Optional compatibility guard for kernels with direct BH verification. */
	ret = register_kretprobe(&dm_verity_bh_rp);
	if (!ret)
		dm_bh_probe_registered = true;

	if (!fs_probe_registered && !dm_probe_registered) {
		moto_ioboost_probe_exit();
		return -ENODEV;
	}

	return 0;
}

#else /* kretprobes disabled */

int moto_ioboost_probe_init(void)
{
	return -EOPNOTSUPP;
}

void moto_ioboost_probe_exit(void)
{
}

#endif
