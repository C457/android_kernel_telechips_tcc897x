/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_TCC_EARLY_PANIC_H
#define _LINUX_TCC_EARLY_PANIC_H

#include <linux/init.h>

#ifdef CONFIG_TCC_EARLY_PANIC_DISPLAY
void __init tcc_early_display_start(void);
void tcc_boot_stage(const char *name, unsigned int index, initcall_t fn);
void tcc_early_display_stop(void);
#else
static inline void tcc_early_display_start(void) {}
static inline void tcc_boot_stage(const char *name, unsigned int index,
				  initcall_t fn) {}
static inline void tcc_early_display_stop(void) {}
#endif

#endif
