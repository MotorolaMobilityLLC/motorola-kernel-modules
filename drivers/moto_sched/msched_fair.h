/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Motorola Mobility LLC. All rights reserved.
 */

#ifndef _MSCHED_FAIR_H_
#define _MSCHED_FAIR_H_

#include <linux/sched.h>
#include <kernel/sched/sched.h>

#if IS_ENABLED(CONFIG_UX_VRUNTIME_RESTORE)
void msched_exclude_ux_vruntime(struct task_struct *p);
#endif

void register_fair_vendor_hooks(void);

#endif /* _MSCHED_FAIR_H_ */
