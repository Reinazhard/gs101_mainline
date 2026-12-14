// SPDX-License-Identifier: GPL-2.0
/*
 * Opt-in per-CPU hot-path performance statistics for S5300 CPIF.
 */

#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/irqflags.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/percpu.h>
#include <linux/sysfs.h>

#include "cpif_perf_stat.h"

struct cpif_perf_lat {
	u64 cnt;
	u64 sum_ns;
	u64 max_ns;
};

struct cpif_perf_pcpu {
	struct cpif_perf_lat lat[CPIF_LAT_MAX];
	u64 cnt[CPIF_CNT_MAX];
};

static DEFINE_PER_CPU(struct cpif_perf_pcpu, cpif_perf_pcpu);

static const char *const cpif_lat_names[CPIF_LAT_MAX] = {
	[CPIF_LAT_DB] = "db",
	[CPIF_LAT_PWR_ON] = "pwr_on",
	[CPIF_LAT_PWR_OFF] = "pwr_off",
	[CPIF_LAT_NAPI] = "napi",
	[CPIF_LAT_TX_PP] = "tx_pp",
	[CPIF_LAT_TX_TMR] = "tx_tmr",
	[CPIF_LAT_RX_REFILL] = "rx_refill",
};

static const char *const cpif_cnt_names[CPIF_CNT_MAX] = {
	[CPIF_CNT_DB_CFG_RD] = "db_cfg_rd",
	[CPIF_CNT_DB_RETRY] = "db_retry",
	[CPIF_CNT_EP_CFG_RD] = "ep_cfg_rd",
	[CPIF_CNT_L1SS_CALLS] = "l1ss_calls",
	[CPIF_CNT_GPIO_MDELAY] = "gpio_mdelay",
	[CPIF_CNT_GPIO_MDELAY_MS] = "gpio_mdelay_ms",
	[CPIF_CNT_POFF_SLEEP30] = "poff_sleep30",
	[CPIF_CNT_MSB_ALLOC] = "msb_alloc",
	[CPIF_CNT_LEG_RX_PKTS] = "leg_rx_pkts",
	[CPIF_CNT_LEG_RX_UNBOUNDED] = "leg_rx_unbounded",
	[CPIF_CNT_RX_WAKELOCK] = "rx_wakelock",
	[CPIF_CNT_TX_TRYLOCK_FAIL] = "tx_trylock_fail",
	[CPIF_CNT_TX_Q_STOP] = "tx_q_stop",
	[CPIF_CNT_TX_TMR_IDLE] = "tx_tmr_idle",
	[CPIF_CNT_RX_REFILL_LOCK] = "rx_refill_lock",
	[CPIF_CNT_RX_REFILL_DESC] = "rx_refill_desc",
	[CPIF_CNT_IRQ_PIN_CPU0] = "irq_pin_cpu0",
	[CPIF_CNT_NAPI_POLL] = "napi_poll",
};

void cpif_perf_lat_add(enum cpif_perf_lat_id id, u64 start_ns)
{
	u64 delta = ktime_get_ns() - start_ns;
	unsigned long flags;
	struct cpif_perf_lat *l;

	local_irq_save(flags);
	l = &this_cpu_ptr(&cpif_perf_pcpu)->lat[id];
	l->cnt++;
	l->sum_ns += delta;
	if (delta > l->max_ns)
		l->max_ns = delta;
	local_irq_restore(flags);
}

void cpif_perf_cnt_add(enum cpif_perf_cnt_id id, u64 delta)
{
	unsigned long flags;

	local_irq_save(flags);
	this_cpu_ptr(&cpif_perf_pcpu)->cnt[id] += delta;
	local_irq_restore(flags);
}

static ssize_t perf_stat_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct cpif_perf_lat tot_lat[CPIF_LAT_MAX] = {};
	u64 tot_cnt[CPIF_CNT_MAX] = {};
	int cpu, i, len = 0;

	for_each_possible_cpu(cpu) {
		const struct cpif_perf_pcpu *p = &per_cpu(cpif_perf_pcpu, cpu);

		for (i = 0; i < CPIF_LAT_MAX; i++) {
			u64 c = READ_ONCE(p->lat[i].cnt);
			u64 s = READ_ONCE(p->lat[i].sum_ns);
			u64 m = READ_ONCE(p->lat[i].max_ns);

			tot_lat[i].cnt += c;
			tot_lat[i].sum_ns += s;
			if (m > tot_lat[i].max_ns)
				tot_lat[i].max_ns = m;
		}
		for (i = 0; i < CPIF_CNT_MAX; i++)
			tot_cnt[i] += READ_ONCE(p->cnt[i]);
	}

	for (i = 0; i < CPIF_LAT_MAX; i++) {
		u64 avg = tot_lat[i].cnt ?
			div64_u64(tot_lat[i].sum_ns, tot_lat[i].cnt) : 0;

		len += sysfs_emit_at(buf, len,
				     "lat.%-10s cnt=%llu avg_ns=%llu max_ns=%llu\n",
				     cpif_lat_names[i], tot_lat[i].cnt,
				     avg, tot_lat[i].max_ns);
	}

	for (i = 0; i < CPIF_CNT_MAX; i++) {
		len += sysfs_emit_at(buf, len, "cnt.%-16s %llu\n",
				     cpif_cnt_names[i], tot_cnt[i]);
	}

	len += sysfs_emit_at(buf, len, "napi.cpus");
	for_each_possible_cpu(cpu) {
		const struct cpif_perf_pcpu *p = &per_cpu(cpif_perf_pcpu, cpu);

		len += sysfs_emit_at(buf, len, " cpu%d=%llu", cpu,
				     READ_ONCE(p->cnt[CPIF_CNT_NAPI_POLL]));
	}
	len += sysfs_emit_at(buf, len, "\n");

	return len;
}

static ssize_t perf_stat_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	int cpu;

	for_each_possible_cpu(cpu)
		memset(&per_cpu(cpif_perf_pcpu, cpu), 0,
		       sizeof(struct cpif_perf_pcpu));

	return count;
}

struct device_attribute cpif_dev_attr_perf_stat =
	__ATTR(perf_stat, 0644, perf_stat_show, perf_stat_store);
