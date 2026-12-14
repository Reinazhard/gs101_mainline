/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Opt-in per-CPU hot-path performance statistics for S5300 CPIF.
 */

#ifndef __CPIF_PERF_STAT_H__
#define __CPIF_PERF_STAT_H__

#include <linux/types.h>

enum cpif_perf_lat_id {
	CPIF_LAT_DB = 0,
	CPIF_LAT_PWR_ON,
	CPIF_LAT_PWR_OFF,
	CPIF_LAT_NAPI,
	CPIF_LAT_TX_PP,
	CPIF_LAT_TX_TMR,
	CPIF_LAT_RX_REFILL,
	CPIF_LAT_MAX,
};

enum cpif_perf_cnt_id {
	CPIF_CNT_DB_CFG_RD = 0,
	CPIF_CNT_DB_RETRY,
	CPIF_CNT_EP_CFG_RD,
	CPIF_CNT_L1SS_CALLS,
	CPIF_CNT_GPIO_MDELAY,
	CPIF_CNT_GPIO_MDELAY_MS,
	CPIF_CNT_POFF_SLEEP30,
	CPIF_CNT_MSB_ALLOC,
	CPIF_CNT_LEG_RX_PKTS,
	CPIF_CNT_LEG_RX_UNBOUNDED,
	CPIF_CNT_RX_WAKELOCK,
	CPIF_CNT_TX_TRYLOCK_FAIL,
	CPIF_CNT_TX_Q_STOP,
	CPIF_CNT_TX_TMR_IDLE,
	CPIF_CNT_RX_REFILL_LOCK,
	CPIF_CNT_RX_REFILL_DESC,
	CPIF_CNT_IRQ_PIN_CPU0,
	CPIF_CNT_NAPI_POLL,
	CPIF_CNT_MAX,
};

#if IS_ENABLED(CONFIG_CPIF_PERF_STAT)

#include <linux/device.h>
#include <linux/ktime.h>

extern struct device_attribute cpif_dev_attr_perf_stat;

void cpif_perf_lat_add(enum cpif_perf_lat_id id, u64 start_ns);
void cpif_perf_cnt_add(enum cpif_perf_cnt_id id, u64 delta);

static inline u64 cpif_perf_ts(void)
{
	return ktime_get_ns();
}

static inline void cpif_perf_cnt_inc(enum cpif_perf_cnt_id id)
{
	cpif_perf_cnt_add(id, 1);
}

#else /* !CONFIG_CPIF_PERF_STAT */

static inline u64 cpif_perf_ts(void)
{
	return 0;
}

static inline void cpif_perf_lat_add(enum cpif_perf_lat_id id, u64 start_ns)
{
}

static inline void cpif_perf_cnt_add(enum cpif_perf_cnt_id id, u64 delta)
{
}

static inline void cpif_perf_cnt_inc(enum cpif_perf_cnt_id id)
{
}

#endif /* CONFIG_CPIF_PERF_STAT */
#endif /* __CPIF_PERF_STAT_H__ */
