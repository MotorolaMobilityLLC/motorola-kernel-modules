// SPDX-License-Identifier: GPL-2.0-only
/* Align Android's sysfs wake reason with the vendor sysmonitor booking. */
#define pr_fmt(fmt) "sys_monitor: " fmt

#include <linux/kernel.h>
#include <linux/kprobes.h>
#include <linux/module.h>
#include <linux/ptrace.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "wakeup_reason.h"

/* Set to 0 in local_defines for products whose stock KMI disallows probes. */
#ifndef MOTO_SYSMONITOR_WAKEUP_ALIGNMENT
#define MOTO_SYSMONITOR_WAKEUP_ALIGNMENT 1
#endif

#if MOTO_SYSMONITOR_WAKEUP_ALIGNMENT && defined(CONFIG_ARM64) && \
	IS_ENABLED(CONFIG_KPROBES) && IS_ENABLED(CONFIG_KRETPROBES)

#define MONITOR_WAKEUP_REASON_LEN 128

static DEFINE_SPINLOCK(monitor_reason_lock);
static char monitor_reason[MONITOR_WAKEUP_REASON_LEN];
static u64 monitor_reason_generation;
static bool monitor_reason_ready;
static bool monitor_probe_registered;

struct monitor_reason_read {
	char *buf;
	u64 generation;
	size_t len;
	char reason[MONITOR_WAKEUP_REASON_LEN];
};

void monitor_wakeup_reason_reset(void)
{
	unsigned long flags;

	spin_lock_irqsave(&monitor_reason_lock, flags);
	monitor_reason_ready = false;
	monitor_reason[0] = '\0';
	monitor_reason_generation++;
	spin_unlock_irqrestore(&monitor_reason_lock, flags);
}

/* Reset before filesystem sync, which can abort before PM_SUSPEND_PREPARE. */
static int monitor_suspend_entry(struct kprobe *kp, struct pt_regs *regs)
{
	monitor_wakeup_reason_reset();
	monitor_wifi_wakeup_reset();
	return 0;
}
NOKPROBE_SYMBOL(monitor_suspend_entry);

static struct kprobe monitor_suspend_probe = {
	.symbol_name = "pm_suspend",
	.pre_handler = monitor_suspend_entry,
};

void monitor_wakeup_reason_publish(unsigned int source, const char *name,
				   bool qrtr)
{
	unsigned long flags;

	/* Zero is sysmonitor's unknown source, not an override. */
	if (!source || !name || !name[0])
		return;

	spin_lock_irqsave(&monitor_reason_lock, flags);
	if (qrtr)
		scnprintf(monitor_reason, sizeof(monitor_reason),
			  "-1 %s source=%u node=%u port=%u\n", name,
			  source, source >> 16, source & 0xffff);
	else
		scnprintf(monitor_reason, sizeof(monitor_reason),
			  "%u %s\n", source, name);
	monitor_reason_ready = true;
	spin_unlock_irqrestore(&monitor_reason_lock, flags);
}

/* Snapshot per invocation; concurrent sysfs readers must not share buf. */
static int monitor_reason_read_entry(struct kretprobe_instance *ri,
				     struct pt_regs *regs)
{
	struct monitor_reason_read *read = (void *)ri->data;
	unsigned long flags;

	/* last_resume_reason_show(kobj, attr, buf): buf is argument 2. */
	read->buf = (char *)regs_get_kernel_argument(regs, 2);
	if (!read->buf)
		return 1;

	spin_lock_irqsave(&monitor_reason_lock, flags);
	if (!monitor_reason_ready) {
		spin_unlock_irqrestore(&monitor_reason_lock, flags);
		return 1; /* Leave this invocation entirely on the legacy path. */
	}
	read->generation = monitor_reason_generation;
	read->len = strscpy(read->reason, monitor_reason,
			    sizeof(read->reason));
	spin_unlock_irqrestore(&monitor_reason_lock, flags);

	return 0;
}
NOKPROBE_SYMBOL(monitor_reason_read_entry);

static int monitor_reason_read_return(struct kretprobe_instance *ri,
				      struct pt_regs *regs)
{
	struct monitor_reason_read *read = (void *)ri->data;
	ssize_t legacy_len = (ssize_t)regs_return_value(regs);
	unsigned long flags;

	/* Keep errors and unexpected show results unchanged. */
	if (legacy_len < 0 || legacy_len >= PAGE_SIZE)
		return 0;

	spin_lock_irqsave(&monitor_reason_lock, flags);
	if (monitor_reason_ready &&
	    read->generation == monitor_reason_generation) {
		/* Original show has finished; its lock is no longer held. */
		memcpy(read->buf, read->reason, read->len + 1);
		regs_set_return_value(regs, read->len);
	}
	spin_unlock_irqrestore(&monitor_reason_lock, flags);

	return 0;
}
NOKPROBE_SYMBOL(monitor_reason_read_return);

static struct kretprobe monitor_reason_probe = {
	.kp.symbol_name = "last_resume_reason_show",
	.entry_handler = monitor_reason_read_entry,
	.handler = monitor_reason_read_return,
	.data_size = sizeof(struct monitor_reason_read),
	.maxactive = 32,
};

module_param_named(wakeup_reason_probe_missed, monitor_reason_probe.nmissed,
		   int, 0444);
MODULE_PARM_DESC(wakeup_reason_probe_missed,
		 "Reads missed by the wakeup reason return probe; legacy output used");
module_param_named(wakeup_reason_probe_active, monitor_probe_registered,
		   bool, 0444);
MODULE_PARM_DESC(wakeup_reason_probe_active,
		 "Whether sysmonitor wakeup reason alignment registered successfully");

void monitor_wakeup_reason_init(void)
{
	int ret;

	monitor_wakeup_reason_reset();
	ret = register_kprobe(&monitor_suspend_probe);
	if (ret) {
		pr_warn("wakeup reason reset hook unavailable (%d); using legacy Android reports\n",
			ret);
		return;
	}

	ret = register_kretprobe(&monitor_reason_probe);
	if (ret) {
		unregister_kprobe(&monitor_suspend_probe);
		pr_warn("wakeup reason probe unavailable (%d); using legacy Android reports\n",
			ret);
		return;
	}
	monitor_probe_registered = true;
	pr_info("Android wakeup reasons follow sysmonitor bookings\n");
}

void monitor_wakeup_reason_exit(void)
{
	/* Stop pending readers from applying a snapshot while detaching. */
	monitor_wakeup_reason_reset();
	if (monitor_probe_registered) {
		unregister_kretprobe(&monitor_reason_probe);
		unregister_kprobe(&monitor_suspend_probe);
		monitor_probe_registered = false;
	}
}

#else

void monitor_wakeup_reason_init(void)
{
	pr_info("wakeup reason probes disabled; using legacy Android reports\n");
}

void monitor_wakeup_reason_exit(void)
{
}
void monitor_wakeup_reason_reset(void)
{
}
void monitor_wakeup_reason_publish(unsigned int source, const char *name,
				   bool qrtr)
{
}

#endif
