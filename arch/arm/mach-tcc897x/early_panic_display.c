// SPDX-License-Identifier: GPL-2.0
/* Early D-Audio diagnostics on the splash buffer left running by LK. */
#include <linux/font.h>
#include <linux/io.h>
#include <linux/kdebug.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/stacktrace.h>
#include <linux/tcc_early_panic.h>
#include <soc/tcc/pmap.h>
#include <asm/ptrace.h>

/* LK places a 32-bit 1920x720 surface immediately below MEMBASE. */
#define WIDTH		1920
#define HEIGHT		720
#define LOGO_BYTES	(WIDTH * HEIGHT * sizeof(u32))
#define LOGO_RESERVED	ALIGN(LOGO_BYTES, SZ_1M)
#define LOGO_BASE	(0xa8000000 - LOGO_RESERVED)
#define COLS		108
#define ROWS		18
#define LEFT		96
#define TOP		24
#define LINE_HEIGHT	36

static u32 __iomem *logo;
static char stage[COLS + 1];

/* Double each pixel of the built-in 8x16 font. No allocation or console
 * locks are needed in either notifier.
 */
static void draw_line(unsigned int row, const char *text)
{
	const u8 *font = font_vga_8x16.data;
	unsigned int col, x, y;
	u32 fg = row ? 0xffffffff : 0xffffdd44;

	BUILD_BUG_ON(LEFT + COLS * 16 > WIDTH);
	BUILD_BUG_ON(TOP + ROWS * LINE_HEIGHT > HEIGHT);
	if (row >= ROWS)
		return;

	for (col = 0; col < COLS; col++) {
		u8 c = *text ? *text++ : ' ';

		for (y = 0; y < 32; y++) {
			u32 __iomem *p = logo + LEFT + col * 16 +
				(TOP + row * LINE_HEIGHT + y) * WIDTH;
			u8 bits = font[c * 16 + y / 2];

			for (x = 0; x < 16; x++)
				writel_relaxed(bits & (0x80 >> (x / 2)) ?
					       fg : 0xff111827, p + x);
		}
	}
	/* Order the relaxed pixel writes before continuing boot or reset. */
	wmb();
}

static int display_oops(struct notifier_block *nb, unsigned long event, void *arg)
{
	struct die_args *args = arg;
	struct pt_regs *regs = args->regs;
	unsigned long entries[11];
	struct stack_trace trace = {
		.entries = entries,
		.max_entries = ARRAY_SIZE(entries),
	};
	char line[COLS + 1];
	unsigned int i;

	if (event != DIE_OOPS || !regs)
		return NOTIFY_DONE;

	snprintf(line, sizeof(line), "ARM OOPS   PID %d   %s   %s",
		 current->pid, current->comm, args->str);
	draw_line(0, line);
	snprintf(line, sizeof(line), "PC  %08lx  %pS", regs->ARM_pc,
		 (void *)regs->ARM_pc);
	draw_line(1, line);
	snprintf(line, sizeof(line), "LR  %08lx  %pS", regs->ARM_lr,
		 (void *)regs->ARM_lr);
	draw_line(2, line);

	save_stack_trace_regs(regs, &trace);
	for (i = 0; i < trace.nr_entries && entries[i] != ULONG_MAX; i++) {
		snprintf(line, sizeof(line), "#%02u %08lx  %pS", i,
			 entries[i], (void *)entries[i]);
		draw_line(3 + i, line);
	}
	draw_line(15, stage);
	return NOTIFY_DONE;
}

static int display_panic(struct notifier_block *nb, unsigned long event, void *msg)
{
	char line[COLS + 1];

	draw_line(15, stage);
	snprintf(line, sizeof(line), "PANIC: %s", (char *)msg);
	draw_line(16, line);
	snprintf(line, sizeof(line), "Task: %s   PID: %d   CPU: %u   delay: %d s",
		 current->comm, current->pid, raw_smp_processor_id(), panic_timeout);
	draw_line(17, line);
	return NOTIFY_DONE;
}

static struct notifier_block oops_nb = { .notifier_call = display_oops };
static struct notifier_block panic_nb = { .notifier_call = display_panic };

void tcc_boot_stage(const char *name, unsigned int index, initcall_t fn)
{
	if (!logo)
		return;

	/* Record every call, but limit framebuffer traffic during boot. */
	if (fn)
		snprintf(stage, sizeof(stage), "Last stage: %s  index %u  %pS",
			 name, index, (void *)fn);
	else
		snprintf(stage, sizeof(stage), "Last stage: %s  %u", name, index);
	if (!fn || !(index % 16))
		draw_line(15, stage);
}

void __init tcc_early_display_start(void)
{
	pmap_t mem;

	if (!pmap_get_info("fb_wmixer", &mem) || mem.base != LOGO_BASE ||
	    mem.size != LOGO_RESERVED)
		return;

	logo = ioremap_nocache(mem.base, LOGO_BYTES);
	if (!logo)
		return;

	tcc_boot_stage("kernel_init", 0, NULL);
	if (register_die_notifier(&oops_nb))
		goto unmap;
	if (!atomic_notifier_chain_register(&panic_notifier_list, &panic_nb))
		return;
	unregister_die_notifier(&oops_nb);
unmap:
	iounmap(logo);
	logo = NULL;
}

/* Userspace and video drivers can reuse fb_wmixer after boot. */
void tcc_early_display_stop(void)
{
	if (!logo)
		return;
	atomic_notifier_chain_unregister(&panic_notifier_list, &panic_nb);
	unregister_die_notifier(&oops_nb);
	iounmap(logo);
	logo = NULL;
}
