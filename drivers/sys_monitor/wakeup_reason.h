/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MOTO_MONITOR_WAKEUP_REASON_H
#define _MOTO_MONITOR_WAKEUP_REASON_H

#include <linux/types.h>

void monitor_wakeup_reason_init(void);
void monitor_wakeup_reason_exit(void);
void monitor_wakeup_reason_reset(void);
void monitor_wakeup_reason_publish(unsigned int source, const char *name,
				   bool qrtr);

void monitor_wifi_wakeup_init(void);
void monitor_wifi_wakeup_exit(void);
void monitor_wifi_wakeup_reset(void);
void monitor_wifi_wakeup_prepare(void);
void monitor_wifi_wakeup_complete(void);
unsigned int monitor_wifi_wakeup_get_irq(void);

#endif
