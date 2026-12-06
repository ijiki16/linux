// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2012 Broadcom Corporation

#include "linux/clocksource.h"
#include "linux/sched_clock.h"
#include <linux/init.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/clockchips.h>
#include <linux/cpuhotplug.h>
#include <linux/types.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/percpu.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#include <linux/io.h>
#include <linux/iopoll.h>

#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>


#define KONA_GPTIMER_STCS_OFFSET			0x00000000
#define KONA_GPTIMER_STCLO_OFFSET			0x00000004
#define KONA_GPTIMER_STCHI_OFFSET			0x00000008
#define KONA_GPTIMER_STCM_OFFSET(ch)			(0x0000000C + 4 * (ch))

/*
 * STCS holds four bits for each of the four compare channels: the match
 * status (write 1 to clear), the compare enable, and two bits that show
 * whether a change of the compare enable or of the match register has
 * reached the 32 kHz timer clock domain yet.
 */
#define KONA_GPTIMER_STCS_TIMER_MATCH(ch)		BIT(ch)
#define KONA_GPTIMER_STCS_TIMER_MATCH_MASK		GENMASK(3, 0)
#define KONA_GPTIMER_STCS_COMPARE_ENABLE(ch)		BIT((ch) + 4)
#define KONA_GPTIMER_STCS_COMPARE_ENABLE_SYNC(ch)	BIT((ch) + 8)
#define KONA_GPTIMER_STCS_STCM_SYNC(ch)			BIT((ch) + 12)

#define KONA_TIMER_CHANNELS			4
/* Channel 0 is the global clock event device, CPU n uses channel 2 + n */
#define KONA_TIMER_GLOBAL_CHANNEL		0
#define KONA_TIMER_FIRST_LOCAL_CHANNEL		2

#define KONA_TIMER_MIN_DELTA			6
#define KONA_TIMER_MAX_DELTA			0x7fffffff
/* A change takes two or three 32 kHz cycles to sync */
#define KONA_TIMER_SYNC_TIMEOUT_US		1000

/*
 * On the BCM21664 the CHIPREG HUB_TIMER_WIDTH register sets how the channels
 * compare. In 64-bit mode, which the bootloader leaves on, channels 1 and 3
 * hold the upper words of channel 0's and 2's compares against STCHI and
 * never match themselves. In 32-bit mode each channel compares its own
 * match register with STCLO.
 */
#define BCM21664_CHIPREG_HUB_TIMER_WIDTH	0xe8
#define BCM21664_HUB_TIMER_64BIT_MODE		BIT(0)

struct kona_bcm_timers {
	int tmr_irq;
	void __iomem *tmr_regs;
	/* Each channel compares on its own (32-bit mode) */
	bool independent;
};

static struct kona_bcm_timers timers;

static u32 arch_timer_rate;

struct kona_timer_channel {
	struct clock_event_device evt;
	unsigned int ch;
};

/* The channels share STCS, so its read-modify-write cycles are serialized */
static DEFINE_RAW_SPINLOCK(kona_timer_lock);

/*
 * Wait until the last change of channel @ch's compare enable or match
 * register has reached the timer, as the hardware must not be given a new
 * one before that.
 */
static void kona_timer_sync(unsigned int ch)
{
	void __iomem *stcs = timers.tmr_regs + KONA_GPTIMER_STCS_OFFSET;
	u32 mask, want, reg;

	mask = KONA_GPTIMER_STCS_COMPARE_ENABLE_SYNC(ch);
	if (readl(stcs) & KONA_GPTIMER_STCS_COMPARE_ENABLE(ch)) {
		mask |= KONA_GPTIMER_STCS_STCM_SYNC(ch);
		want = KONA_GPTIMER_STCS_COMPARE_ENABLE_SYNC(ch);
	} else {
		want = 0;
	}

	if (readl_poll_timeout_atomic(stcs, reg, (reg & mask) == want, 1,
				      KONA_TIMER_SYNC_TIMEOUT_US))
		pr_warn_once("bcm_kona_timer: channel %u does not sync\n", ch);
}

/* Disable channel @ch and clear its match. Called with kona_timer_lock held. */
static void kona_timer_disable(unsigned int ch)
{
	void __iomem *stcs = timers.tmr_regs + KONA_GPTIMER_STCS_OFFSET;
	u32 reg;

	kona_timer_sync(ch);

	reg = readl(stcs);
	/* Writing 1 to a match bit clears it, so leave the other channels' at 0 */
	reg &= ~(KONA_GPTIMER_STCS_TIMER_MATCH_MASK |
		 KONA_GPTIMER_STCS_COMPARE_ENABLE(ch));
	reg |= KONA_GPTIMER_STCS_TIMER_MATCH(ch);
	writel(reg, stcs);
}

/* The counter runs from the 32 kHz clock: read it until two reads agree */
static u32 kona_timer_read_lo(void)
{
	void __iomem *stclo = timers.tmr_regs + KONA_GPTIMER_STCLO_OFFSET;
	u32 prev, lo = readl(stclo);
	int tries = 100;

	do {
		prev = lo;
		lo = readl(stclo);
	} while (lo != prev && --tries);

	return lo;
}

static int
kona_timer_get_counter(void __iomem *timer_base, uint32_t *msw, uint32_t *lsw)
{
	int loop_limit = 3;

	/*
	 * Read 64-bit free running counter
	 * 1. Read hi-word
	 * 2. Read low-word
	 * 3. Read hi-word again
	 * 4.1
	 *      if new hi-word is not equal to previously read hi-word, then
	 *      start from #1
	 * 4.2
	 *      if new hi-word is equal to previously read hi-word then stop.
	 */

	do {
		*msw = readl(timer_base + KONA_GPTIMER_STCHI_OFFSET);
		*lsw = readl(timer_base + KONA_GPTIMER_STCLO_OFFSET);
		if (*msw == readl(timer_base + KONA_GPTIMER_STCHI_OFFSET))
			break;
	} while (--loop_limit);
	if (!loop_limit) {
		pr_err("bcm_kona_timer: getting counter failed.\n");
		pr_err(" Timer will be impacted\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int kona_timer_set_next_event(unsigned long clc,
				  struct clock_event_device *evt)
{
	struct kona_timer_channel *chan =
		container_of(evt, struct kona_timer_channel, evt);
	void __iomem *stcs = timers.tmr_regs + KONA_GPTIMER_STCS_OFFSET;
	unsigned long flags;
	u32 reg;

	raw_spin_lock_irqsave(&kona_timer_lock, flags);

	/* The match register can only be loaded while the channel is off */
	kona_timer_disable(chan->ch);
	kona_timer_sync(chan->ch);

	writel(kona_timer_read_lo() + clc,
	       timers.tmr_regs + KONA_GPTIMER_STCM_OFFSET(chan->ch));

	reg = readl(stcs);
	reg &= ~KONA_GPTIMER_STCS_TIMER_MATCH_MASK;
	reg |= KONA_GPTIMER_STCS_COMPARE_ENABLE(chan->ch);
	writel(reg, stcs);

	raw_spin_unlock_irqrestore(&kona_timer_lock, flags);

	return 0;
}

static int kona_timer_shutdown(struct clock_event_device *evt)
{
	struct kona_timer_channel *chan =
		container_of(evt, struct kona_timer_channel, evt);
	unsigned long flags;

	raw_spin_lock_irqsave(&kona_timer_lock, flags);
	kona_timer_disable(chan->ch);
	raw_spin_unlock_irqrestore(&kona_timer_lock, flags);

	return 0;
}

static u64 notrace kona_timer_sched_clock_read(void)
{
	uint32_t lsw, msw;

	if (kona_timer_get_counter(timers.tmr_regs, &msw, &lsw))
		return 0;

	return ((u64)msw << 32) + (u64)lsw;
}

static u64 notrace kona_timer_clocksource_read(struct clocksource *cs)
{
	return kona_timer_sched_clock_read();
}

static struct kona_timer_channel kona_global_timer = {
	.evt = {
		.name = "timer 1",
		.features = CLOCK_EVT_FEAT_ONESHOT,
		.set_next_event = kona_timer_set_next_event,
		.set_state_shutdown = kona_timer_shutdown,
		.set_state_oneshot_stopped = kona_timer_shutdown,
		.tick_resume = kona_timer_shutdown,
	},
	.ch = KONA_TIMER_GLOBAL_CHANNEL,
};

static DEFINE_PER_CPU(struct kona_timer_channel, kona_local_timer);

static void __init kona_timer_clockevents_init(void)
{
	kona_global_timer.evt.cpumask = cpumask_of(0);
	clockevents_config_and_register(&kona_global_timer.evt, arch_timer_rate,
					KONA_TIMER_MIN_DELTA,
					KONA_TIMER_MAX_DELTA);
}

static struct clocksource kona_clocksource_timer = {
	.name = "Kona Clock Source",
	.rating = 200,
	.flags = CLOCK_SOURCE_IS_CONTINUOUS,
	.mask = CLOCKSOURCE_MASK(64),
	.read = kona_timer_clocksource_read,
};

static irqreturn_t kona_timer_interrupt(int irq, void *dev_id)
{
	struct kona_timer_channel *chan = dev_id;
	struct clock_event_device *evt = &chan->evt;
	bool fired;

	raw_spin_lock(&kona_timer_lock);
	/*
	 * A shutdown or a new event may have cleared the match while the
	 * interrupt was on its way.
	 */
	fired = readl(timers.tmr_regs + KONA_GPTIMER_STCS_OFFSET) &
		KONA_GPTIMER_STCS_TIMER_MATCH(chan->ch);
	if (fired)
		kona_timer_disable(chan->ch);
	raw_spin_unlock(&kona_timer_lock);

	if (!fired)
		return IRQ_NONE;

	evt->event_handler(evt);
	return IRQ_HANDLED;
}

static int kona_timer_starting_cpu(unsigned int cpu)
{
	struct clock_event_device *evt = &per_cpu_ptr(&kona_local_timer, cpu)->evt;

	evt->cpumask = cpumask_of(cpu);
	irq_force_affinity(evt->irq, evt->cpumask);
	clockevents_config_and_register(evt, arch_timer_rate,
					KONA_TIMER_MIN_DELTA,
					KONA_TIMER_MAX_DELTA);
	enable_irq(evt->irq);

	return 0;
}

static int kona_timer_dying_cpu(unsigned int cpu)
{
	struct clock_event_device *evt = &per_cpu_ptr(&kona_local_timer, cpu)->evt;

	disable_irq_nosync(evt->irq);
	kona_timer_shutdown(evt);

	return 0;
}

/*
 * Without a TWD or global timer, each CPU needs a clock event device of its
 * own, or dummy_timer takes over its tick and high resolution timers stay
 * off. The vendor kernel gives CPU n compare channel 2 + n for that, in
 * 32-bit mode: in 64-bit mode channel 3 matches nothing.
 */
static void __init kona_timer_local_init(struct device_node *node)
{
	int needed = KONA_TIMER_FIRST_LOCAL_CHANNEL + nr_cpu_ids;
	struct kona_timer_channel *chan;
	unsigned int cpu, irq;

	if (needed > KONA_TIMER_CHANNELS || of_irq_count(node) < needed)
		return;

	if (!timers.independent) {
		pr_warn("bcm_kona_timer: channels not in 32-bit mode, no local timers\n");
		return;
	}

	for_each_possible_cpu(cpu) {
		chan = per_cpu_ptr(&kona_local_timer, cpu);
		chan->ch = KONA_TIMER_FIRST_LOCAL_CHANNEL + cpu;
		chan->evt.name = "local_timer";
		chan->evt.features = CLOCK_EVT_FEAT_ONESHOT |
				     CLOCK_EVT_FEAT_PERCPU;
		chan->evt.rating = 250;
		chan->evt.set_next_event = kona_timer_set_next_event;
		chan->evt.set_state_shutdown = kona_timer_shutdown;
		chan->evt.set_state_oneshot_stopped = kona_timer_shutdown;
		chan->evt.tick_resume = kona_timer_shutdown;
		kona_timer_shutdown(&chan->evt);

		/* Enabled once the CPU is up and the interrupt routed to it */
		irq = irq_of_parse_and_map(node, chan->ch);
		if (irq)
			irq_set_status_flags(irq, IRQ_NOAUTOEN);
		if (!irq || request_irq(irq, kona_timer_interrupt,
					IRQF_TIMER | IRQF_NOBALANCING,
					"local_timer", chan)) {
			pr_err("bcm_kona_timer: no interrupt for channel %u\n",
			       chan->ch);
			goto err;
		}
		chan->evt.irq = irq;
	}

	if (!cpuhp_setup_state(CPUHP_AP_BCM_KONA_TIMER_STARTING,
			       "clockevents/bcm_kona/timer:starting",
			       kona_timer_starting_cpu, kona_timer_dying_cpu))
		return;

	pr_err("bcm_kona_timer: cannot set up local timers\n");
err:
	for_each_possible_cpu(cpu) {
		chan = per_cpu_ptr(&kona_local_timer, cpu);
		if (chan->evt.irq > 0)
			free_irq(chan->evt.irq, chan);
		chan->evt.irq = 0;
	}
}

/*
 * Puts the BCM21664 hub timer in 32-bit mode, so that each channel compares
 * on its own. Returns whether it is in that mode.
 */
static bool __init kona_timer_set_32bit_mode(struct device_node *node)
{
	struct regmap *chipreg;
	int ret;

	if (!of_device_is_compatible(node, "brcm,bcm21664-timer"))
		return false;

	chipreg = syscon_regmap_lookup_by_phandle(node, "brcm,chipreg");
	if (IS_ERR(chipreg)) {
		pr_err("bcm_kona_timer: no CHIPREG: %pe\n", chipreg);
		return false;
	}

	ret = regmap_clear_bits(chipreg, BCM21664_CHIPREG_HUB_TIMER_WIDTH,
				BCM21664_HUB_TIMER_64BIT_MODE);
	if (ret) {
		pr_err("bcm_kona_timer: cannot set 32-bit mode: %d\n", ret);
		return false;
	}

	return true;
}

static int __init kona_timer_init(struct device_node *node)
{
	u32 freq;
	struct clk *external_clk;

	external_clk = of_clk_get_by_name(node, NULL);

	if (!IS_ERR(external_clk)) {
		arch_timer_rate = clk_get_rate(external_clk);
		clk_prepare_enable(external_clk);
	} else if (!of_property_read_u32(node, "clock-frequency", &freq)) {
		arch_timer_rate = freq;
	} else {
		pr_err("Kona Timer v1 unable to determine clock-frequency\n");
		return -EINVAL;
	}

	/* Setup IRQ numbers */
	timers.tmr_irq = irq_of_parse_and_map(node, 0);

	/* Setup IO addresses */
	timers.tmr_regs = of_iomap(node, 0);

	timers.independent = kona_timer_set_32bit_mode(node);

	kona_timer_shutdown(&kona_global_timer.evt);

	kona_timer_clockevents_init();
	if (request_irq(timers.tmr_irq, kona_timer_interrupt, IRQF_TIMER,
			"Kona Timer Tick", &kona_global_timer))
		pr_err("%s: request_irq() failed\n", "Kona Timer Tick");
	kona_timer_set_next_event((arch_timer_rate / HZ),
				  &kona_global_timer.evt);

	/* Set up clocksource and sched clock */
	clocksource_register_hz(&kona_clocksource_timer, arch_timer_rate);
	sched_clock_register(kona_timer_sched_clock_read, 64, arch_timer_rate);

	kona_timer_local_init(node);

	return 0;
}

TIMER_OF_DECLARE(brcm_kona, "brcm,kona-timer", kona_timer_init);
/*
 * bcm,kona-timer is deprecated by brcm,kona-timer
 * being kept here for driver compatibility
 */
TIMER_OF_DECLARE(bcm_kona, "bcm,kona-timer", kona_timer_init);
