// SPDX-License-Identifier: GPL-2.0+
/*
 * (C) Copyright 2013
 * David Feng <fenghua@phytium.com.cn>
 *
 * ZX279133 platform timer.
 *
 * The ARM generic timer is not enabled by the bootrom or the vendor
 * first stage (cntfrq_el0 reads 0 and the physical / virtual counters
 * do not advance).  An EL3 stage enables it before this code runs: under
 * the BL31 chain BL31 (TF-A) programs the counter block and cntfrq_el0
 * at EL3, and proper — entered at EL2 — skips those EL3-only writes (its
 * lowlevel_init runs the full EL3 sequence only when proper is itself the
 * EL3 stage, i.e. a direct boot0 -> proper chain).  By the time this code
 * runs the counters are guaranteed to advance.  The counter
 * is still probed once, lazily on first use:
 *
 *   1. cntpct_el0 advances  -> use the physical counter
 *   2. otherwise            -> use the virtual counter
 *
 * get_tbclk() reports the rate of the selected source so that
 * udelay() / get_timer() / sleep are correct.
 */

#include <bootstage.h>
#include <command.h>
#include <time.h>
#include <asm/global_data.h>
#include <asm/system.h>
#include <linux/bitops.h>

DECLARE_GLOBAL_DATA_PTR;

#define TS_NONE	0
#define TS_PCT	1
#define TS_VCT	2

/* Nominal rate of the ARM generic timer: SoC reference oscillator. */
#define ZX_CNTFRQ_HZ	25000000UL

static int timer_src = TS_NONE;

/* CPU-time gap consumed between the two probe reads of a counter. */
static void spin_loop(unsigned long iters)
{
	volatile unsigned long d;

	for (d = iters; d; d--)
		;
}

static unsigned long read_cntpct(void)
{
	unsigned long c;

	isb();
	asm volatile("mrs %0, cntpct_el0" : "=r" (c));
	return c;
}

static unsigned long read_cntvct(void)
{
	unsigned long c;

	isb();
	asm volatile("mrs %0, cntvct_el0" : "=r" (c));
	return c;
}

/*
 * One-time probe: read each counter twice with a CPU-time gap between
 * the reads; a counter that advances over the gap is usable.
 */
static void timer_detect(void)
{
	unsigned long a, b;

	a = read_cntpct();
	spin_loop(100000);
	b = read_cntpct();
	if (b != a) {
		timer_src = TS_PCT;
		return;
	}

	a = read_cntvct();
	spin_loop(100000);
	b = read_cntvct();
	/*
	 * Neither advancing cannot happen on this SoC once lowlevel_init
	 * has enabled the timer; keep the physical counter in that case
	 * (delays would spin forever rather than report wrong time).
	 */
	timer_src = (b != a) ? TS_VCT : TS_PCT;
}

unsigned long notrace get_tbclk(void)
{
	unsigned long cntfrq;

	if (timer_src == TS_NONE)
		timer_detect();

	isb();
	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));
	if (cntfrq == 0)
		return ZX_CNTFRQ_HZ;

	return cntfrq;
}

unsigned long notrace timer_read_counter(void)
{
	if (timer_src == TS_NONE)
		timer_detect();

	switch (timer_src) {
	case TS_VCT:
		return read_cntvct();
	default:
		return read_cntpct();
	}
}

uint64_t notrace get_ticks(void)
{
	unsigned long ticks = timer_read_counter();

	gd->arch.tbl = ticks;

	return ticks;
}

unsigned long usec2ticks(unsigned long usec)
{
	ulong ticks;

	if (usec < 1000)
		ticks = ((usec * (get_tbclk() / 1000)) + 500) / 1000;
	else
		ticks = ((usec / 10) * (get_tbclk() / 100000));

	return ticks;
}

ulong timer_get_boot_us(void)
{
	u64 val = get_ticks() * 1000000;

	return val / get_tbclk();
}

/*
 * Report the selected tick source and its rate (printed by
 * print_cpuinfo as the "Timer:" banner line).
 */
void timer_print_status(void)
{
	unsigned long cntfrq;

	if (timer_src == TS_NONE)
		timer_detect();

	isb();
	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));

	printf("Timer: src=%s cntfrq=%lu Hz tbclk=%lu Hz\n",
	       timer_src == TS_VCT ? "cntvct" : "cntpct",
	       cntfrq, get_tbclk());
}

#if CONFIG_IS_ENABLED(ARMV8_UDELAY_EVENT_STREAM)
void __udelay(unsigned long usec)
{
	u64 target = get_ticks() + usec_to_tick(usec);

	/* At EL2 or above, use the event stream to avoid polling CNTPCT_EL0 so often */
	if (current_el() >= 2) {
		u32 cnthctl_val;
		const u8 event_period = 0x7;

		asm volatile("mrs %0, cnthctl_el2" : "=r" (cnthctl_val));
		asm volatile("msr cnthctl_el2, %0" : : "r"
			(cnthctl_val | CNTHCTL_EL2_EVNT_EN | CNTHCTL_EL2_EVNT_I(event_period)));

		while (get_ticks() + (1ULL << event_period) <= target)
			wfe();

		/* Reset the event stream */
		asm volatile("msr cnthctl_el2, %0" : : "r" (cnthctl_val));
	}

	/* Fall back to polling CNTPCT_EL0 */
	while (get_ticks() <= target)
		;
}
#endif