/* SPDX-License-Identifier: GPL-2.0-only */
//
// UFS Host Controller driver for Exynos specific extensions
//
// Copyright (C) 2013-2014 Samsung Electronics Co., Ltd.
//
// This program is free software; you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or
// (at your option) any later version.

#ifndef _UFS_EXYNOS_H_
#define _UFS_EXYNOS_H_

#include <soc/google/exynos_pm_qos.h>
#include "ufs-pixel.h"
#include "ufs-vs-mmio.h"
#include "ufs-vs-regs.h"
#include "ufs-cal-if.h"

#define UFS_VER_0004	4
#define UFS_VER_0005	5

enum {
	UFS_S_MON_LV1 = (1 << 0),
	UFS_S_MON_LV2 = (1 << 1),
};

struct ext_cxt {
	u32 offset;
	u32 mask;
	u32 val;
};

/*
 * H_UTP_BOOST and H_FATAL_ERR arn't in here because they were just
 * defined to enable some callback functions explanation.
 */
enum exynos_host_state {
	H_DISABLED = 0,
	H_RESET = 1,
	H_LINK_UP = 2,
	H_LINK_BOOST = 3,
	H_TM_BUSY = 4,
	H_REQ_BUSY = 5,
	H_HIBERN8 = 6,
	H_SUSPEND = 7,
};

enum exynos_clk_state {
	C_OFF = 0,
	C_ON,
};

enum exynos_ufs_ext_blks {
	EXT_SYSREG = 0,
	EXT_BLK_MAX,
#define EXT_BLK_MAX 1
};

enum exynos_ufs_param_id {
	UFS_SYSFS_EOM_VER = 0,
	UFS_SYSFS_EOM_SZ,
	UFS_SYSFS_EOM_OFS,
	UFS_SYSFS_EOM_LANE,
	UFS_SYSFS_H8_D_MS,
	UFS_SYSFS_MON,
	UFS_SYSFS_NUM,
};

struct exynos_ufs {
	struct device *dev;
	struct ufs_hba *hba;

	/*
	 * Do not change the order of iomem variables.
	 * Standard HCI regision is populated in core driver.
	 */
	void __iomem *reg_hci;			/* exynos-specific hci */
	void __iomem *reg_unipro;		/* unipro */
	void __iomem *reg_ufsp;			/* ufs protector */
	void __iomem *reg_phy;			/* phy */
	void __iomem *reg_cport;		/* cport */
#define NUM_OF_UFS_MMIO_REGIONS 5

	/*
	 * Do not change the order of remap variables.
	 */
	struct regmap *regmap_sys;		/* io coherency */
	struct ext_cxt cxt_phy_iso;
	struct ext_cxt cxt_iocc;

	/*
	 * Do not change the order of clock variables
	 */
	struct clk *clk_hci;
	struct clk *clk_unipro;

	/* exynos specific state */
	enum exynos_host_state h_state;
	enum exynos_host_state h_state_prev;
	enum exynos_clk_state c_state;

	u32 mclk_rate;
	u32 utrl_nexus_type;

	int num_lanes;

	struct uic_pwr_mode req_pmd_parm;
	struct uic_pwr_mode act_pmd_parm;

	int id;

	/* to prevent races to dump among threads */
	spinlock_t dbg_lock;
	int under_dump;

	/* Support system power mode */
	int idle_ip_index;

	/* PM QoS for stability, not for performance */
#if IS_ENABLED(CONFIG_EXYNOS_PM_QOS)
	struct exynos_pm_qos_request	pm_qos_int;
#endif
	s32			pm_qos_int_value;

	/* cal */
	struct ufs_cal_param	cal_param;

	/* performance */
	void *perf;
	struct ufs_vs_handle handle;

	u32 peer_available_lane_rx;
	u32 peer_available_lane_tx;
	u32 available_lane_rx;
	u32 available_lane_tx;

	/*
	 * This variable is to make UFS driver's operations change
	 * for specific purposes, e.g. unit test cases, or report
	 * some information to user land.
	 */
	u32 params[UFS_SYSFS_NUM];

	/* auto hibern8 */
	u32 ah8_ahit;

	struct pixel_ufs pixel_ufs;
};

static inline struct exynos_ufs *to_exynos_ufs(struct ufs_hba *hba)
{
	return dev_get_platdata(hba->dev);
}

int exynos_ufs_init_dbg(struct ufs_vs_handle *handle, struct device *dev);
int exynos_ufs_dbg_set_lanes(struct ufs_vs_handle *handle,
			     struct device *dev, u32 lane);
void exynos_ufs_dump_info(struct ufs_vs_handle *handle, struct device *dev);
void exynos_ufs_cmd_log_start(struct ufs_vs_handle *handle,
			      struct ufs_hba *hba, struct scsi_cmnd *cmd);
void exynos_ufs_cmd_log_end(struct ufs_vs_handle *handle,
			    struct ufs_hba *hba, int tag);

extern const struct pixel_crypto_ops exynos_crypto_ops;

#ifdef CONFIG_SCSI_UFS_EXYNOS_PERF_STAT
#include <linux/percpu.h>
#include <linux/sched/clock.h>
#define EXYNOS_UFS_PERF_BUCKETS	16

struct exynos_ufs_perf_cpu {
	u64 nexus_calls;
	u64 nexus_mmio_reads;
	u64 nexus_mmio_writes;
	u64 nexus_ns_sum;
	u64 nexus_ns_max;
	u64 nexus_hist[EXYNOS_UFS_PERF_BUCKETS];
	u64 compl_calls;
	u64 compl_work;
	u64 compl_ns_sum;
	u64 compl_ns_max;
	u64 compl_hist[EXYNOS_UFS_PERF_BUCKETS];
	u64 prdt_calls;
	u64 prdt_segs;
	u64 prdt_ns_sum;
	u64 prdt_ns_max;
	u64 prdt_hist[EXYNOS_UFS_PERF_BUCKETS];
};

DECLARE_PER_CPU(struct exynos_ufs_perf_cpu, exynos_ufs_perf);

static inline unsigned int exynos_ufs_perf_bucket(u64 ns)
{
	if (ns < 64)
		return 0;
	return min_t(unsigned int, fls64(ns >> 6), EXYNOS_UFS_PERF_BUCKETS - 1);
}

static inline u64 exynos_ufs_perf_now(void)
{
	return sched_clock();
}

static inline void exynos_ufs_perf_record_nexus(u64 ns, bool did_read,
						bool did_write)
{
	unsigned long flags;
	struct exynos_ufs_perf_cpu *p;

	local_irq_save(flags);
	p = this_cpu_ptr(&exynos_ufs_perf);
	p->nexus_calls++;
	if (did_read)
		p->nexus_mmio_reads++;
	if (did_write)
		p->nexus_mmio_writes++;
	p->nexus_ns_sum += ns;
	if (ns > p->nexus_ns_max)
		p->nexus_ns_max = ns;
	p->nexus_hist[exynos_ufs_perf_bucket(ns)]++;
	local_irq_restore(flags);
}

static inline void exynos_ufs_perf_record_compl(u64 ns, bool did_work)
{
	unsigned long flags;
	struct exynos_ufs_perf_cpu *p;

	local_irq_save(flags);
	p = this_cpu_ptr(&exynos_ufs_perf);
	p->compl_calls++;
	if (did_work)
		p->compl_work++;
	p->compl_ns_sum += ns;
	if (ns > p->compl_ns_max)
		p->compl_ns_max = ns;
	p->compl_hist[exynos_ufs_perf_bucket(ns)]++;
	local_irq_restore(flags);
}

static inline void exynos_ufs_perf_record_prdt(u64 ns, unsigned int segs)
{
	unsigned long flags;
	struct exynos_ufs_perf_cpu *p;

	local_irq_save(flags);
	p = this_cpu_ptr(&exynos_ufs_perf);
	p->prdt_calls++;
	p->prdt_segs += segs;
	p->prdt_ns_sum += ns;
	if (ns > p->prdt_ns_max)
		p->prdt_ns_max = ns;
	p->prdt_hist[exynos_ufs_perf_bucket(ns)]++;
	local_irq_restore(flags);
}
#else
static inline u64 exynos_ufs_perf_now(void) { return 0; }
static inline void exynos_ufs_perf_record_nexus(u64 ns, bool did_read,
						bool did_write) {}
static inline void exynos_ufs_perf_record_compl(u64 ns, bool did_work) {}
static inline void exynos_ufs_perf_record_prdt(u64 ns, unsigned int segs) {}
#endif

#endif /* _UFS_EXYNOS_H_ */
