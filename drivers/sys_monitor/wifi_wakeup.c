// SPDX-License-Identifier: GPL-2.0-only
/* Capture a WLAN wake IRQ omitted by pm_wakeup_irq(), without editing GKI. */
#define pr_fmt(fmt) "sys_monitor: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "wakeup_reason.h"

#ifndef MOTO_SYSMONITOR_WIFI_WAKEUP
#define MOTO_SYSMONITOR_WIFI_WAKEUP 1
#endif

#if MOTO_SYSMONITOR_WIFI_WAKEUP && IS_ENABLED(CONFIG_TRACEPOINTS)
#include <linux/interrupt.h>
#include <trace/events/irq.h>
#include <trace/events/power.h>

static DEFINE_SPINLOCK(wifi_wakeup_lock);
static unsigned int wifi_wakeup_irq;
static bool wifi_wakeup_attempt;
static bool wifi_wakeup_capture;
static bool wifi_wakeup_registered;

void monitor_wifi_wakeup_reset(void)
{
	unsigned long flags;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	wifi_wakeup_irq = 0;
	wifi_wakeup_attempt = false;
	wifi_wakeup_capture = false;
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
}

void monitor_wifi_wakeup_prepare(void)
{
	unsigned long flags;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	wifi_wakeup_irq = 0;
	wifi_wakeup_attempt = wifi_wakeup_registered;
	wifi_wakeup_capture = false;
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
}

void monitor_wifi_wakeup_complete(void)
{
	unsigned long flags;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	wifi_wakeup_attempt = false;
	wifi_wakeup_capture = false;
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
}

unsigned int monitor_wifi_wakeup_get_irq(void)
{
	unsigned long flags;
	unsigned int irq;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	irq = wifi_wakeup_irq;
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
	return irq;
}

/* Exclude runtime-PM IRQs before device suspend and during device resume. */
static void monitor_wifi_suspend_phase(void *data, const char *action, int val,
				       bool start)
{
	unsigned long flags;

	if (!start)
		return;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	if (wifi_wakeup_attempt) {
		if (!strcmp(action, "dpm_suspend"))
			wifi_wakeup_capture = true;
		else if (!strcmp(action, "dpm_resume_noirq") ||
			 !strcmp(action, "dpm_resume_early") ||
			 !strcmp(action, "dpm_resume") ||
			 !strcmp(action, "thaw_processes"))
			wifi_wakeup_capture = false;
	}
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
}

static void monitor_wifi_irq_entry(void *data, int irq, struct irqaction *action)
{
	unsigned long flags;

	/* Cheap fast exit: this callback sees all handled IRQs. */
	if (!READ_ONCE(wifi_wakeup_capture))
		return;
	if (irq <= 0 || !action || !action->name ||
	    strcmp(action->name, "wlan_wake_irq"))
		return;

	spin_lock_irqsave(&wifi_wakeup_lock, flags);
	if (wifi_wakeup_capture && !wifi_wakeup_irq)
		wifi_wakeup_irq = irq;
	spin_unlock_irqrestore(&wifi_wakeup_lock, flags);
}

module_param_named(wifi_wakeup_capture_active, wifi_wakeup_registered, bool, 0444);
MODULE_PARM_DESC(wifi_wakeup_capture_active,
		 "Whether WLAN wake IRQ capture hooks registered successfully");

void monitor_wifi_wakeup_init(void)
{
	int ret;

	monitor_wifi_wakeup_reset();
	ret = register_trace_suspend_resume(monitor_wifi_suspend_phase, NULL);
	if (ret) {
		pr_warn("Wi-Fi wake phase hook unavailable (%d); retaining existing sources\n",
			ret);
		return;
	}

	ret = register_trace_irq_handler_entry(monitor_wifi_irq_entry, NULL);
	if (ret) {
		unregister_trace_suspend_resume(monitor_wifi_suspend_phase, NULL);
		tracepoint_synchronize_unregister();
		pr_warn("Wi-Fi wake IRQ hook unavailable (%d); retaining existing sources\n",
			ret);
		return;
	}
	wifi_wakeup_registered = true;
	pr_info("WLAN wake IRQ capture enabled\n");
}

void monitor_wifi_wakeup_exit(void)
{
	monitor_wifi_wakeup_reset();
	if (wifi_wakeup_registered) {
		unregister_trace_irq_handler_entry(monitor_wifi_irq_entry, NULL);
		unregister_trace_suspend_resume(monitor_wifi_suspend_phase, NULL);
		tracepoint_synchronize_unregister();
		wifi_wakeup_registered = false;
	}
}

#else

void monitor_wifi_wakeup_init(void)
{
	pr_info("WLAN wake IRQ capture disabled; retaining existing sources\n");
}

void monitor_wifi_wakeup_exit(void)
{
}

void monitor_wifi_wakeup_reset(void)
{
}

void monitor_wifi_wakeup_prepare(void)
{
}

void monitor_wifi_wakeup_complete(void)
{
}

unsigned int monitor_wifi_wakeup_get_irq(void)
{
	return 0;
}

#endif
