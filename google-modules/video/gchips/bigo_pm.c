// SPDX-License-Identifier: GPL-2.0-only
/*
 * BigOcean power management
 *
 * Copyright 2020 Google LLC.
 *
 * Author: Vinay Kalia <vinaykalia@google.com>
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <soc/google/bts.h>

#include "bigo_pm.h"
#include "bigo_perf_stat.h"
#include "bigo_io.h"

static inline u32 bigo_get_total_load(struct bigo_core *core, bool use_bpp)
{
	struct bigo_inst *inst;
	u64 load = 0;

	if (list_empty(&core->instances) || !core->pm.max_load)
		return 0;

	list_for_each_entry(inst, &core->instances, list) {
		u64 curr_load;

		if (inst->idle)
			continue;
		curr_load = (u64)inst->width * inst->height * inst->fps / 1024;
		if (use_bpp)
			curr_load *= inst->bpp;
		if (curr_load >= core->pm.max_load - load) {
			load = core->pm.max_load;
			break;
		}
		load += curr_load;
	}
	/* 1 <= load <= core->pm.max_load */
	return clamp_t(u64, load, 1, core->pm.max_load);
}

static inline u32 bigo_get_target_freq(struct bigo_core *core, u32 load)
{
	struct bigo_opp *opp;

	if (list_empty(&core->pm.opps))
		return 0;

	list_for_each_entry(opp, &core->pm.opps, list) {
		if (opp->load_pps >= load)
			return opp->freq_khz;
	}
	return list_last_entry(&core->pm.opps, struct bigo_opp, list)->freq_khz;
}

static inline struct bigo_bw *bigo_get_target_bw(struct bigo_core *core, u32 load)
{
	struct bigo_bw *bw;

	if (list_empty(&core->pm.bw))
		return NULL;

	list_for_each_entry(bw, &core->pm.bw, list) {
		if (bw->load_pps >= load)
			return bw;
	}
	return list_last_entry(&core->pm.bw, struct bigo_bw, list);
}

#if IS_ENABLED(CONFIG_SOC_ZUMA)

#define BIGW_A0_CSR_PROG_FREQ 166000

static inline void bigo_set_freq(struct bigo_core *core, u32 freq)
{
	u32 override_freq = READ_ONCE(core->debugfs.set_freq);

	if (override_freq)
		freq = override_freq;

	/* HW bug workaround: see b/215390692 */
	if (core->ip_ver < 1 && freq > BIGW_A0_CSR_PROG_FREQ)
		freq = BIGW_A0_CSR_PROG_FREQ;

	if (!exynos_pm_qos_request_active(&core->pm.qos_bigo))
		exynos_pm_qos_add_request(&core->pm.qos_bigo, PM_QOS_BW_THROUGHPUT, freq);
	else
		exynos_pm_qos_update_request(&core->pm.qos_bigo, freq);
}

static void bigo_scale_freq(struct bigo_core *core)
{
	u32 load = bigo_get_total_load(core, true);
	u32 freq = bigo_get_target_freq(core, load);

	bigo_set_freq(core, freq);
}

static void bigo_get_bw(struct bigo_core *core, struct bts_bw *bw)
{
	u32 load = bigo_get_total_load(core, false);

	if (load) {
		struct bigo_bw *bandwidth = bigo_get_target_bw(core, load);
		struct bigo_inst *inst;
		bool afbc = true;
		bool is_decoder = true;

		if (!bandwidth)
			return;

		/* Use AFBC BW table when all active insts are AFBC */
		list_for_each_entry(inst, &core->instances, list) {
			if (inst->idle)
				continue;
			if (!inst->afbc) {
				afbc = false;
				is_decoder = inst->is_decoder_usage;
				break;
			}
		}
		if (afbc) {
			bw->read = bandwidth->rd_bw_afbc;
			bw->write = bandwidth->wr_bw_afbc;
			bw->peak = bandwidth->pk_bw_afbc;
		} else if (is_decoder) {
			bw->read = bandwidth->rd_bw;
			bw->write = bandwidth->wr_bw;
			bw->peak = bandwidth->pk_bw;
		} else {
			bw->read = bandwidth->rd_bw_enc;
			bw->write = bandwidth->wr_bw_enc;
			bw->peak = bandwidth->pk_bw_enc;
		}
	}
	pr_debug("BW: load: %u, rd: %u, wr: %u, pk: %u", load, bw->read, bw->write, bw->peak);
}

#else

#define LARGE_LOAD_MIF_FLOOR 1539000

static inline void update_mif_floor(struct bigo_core *core)
{
	struct bigo_inst *inst;
	u64 load = 0;

	if (!list_empty(&core->instances)) {
		list_for_each_entry(inst, &core->instances, list) {
			u64 curr_load;

			if (inst->idle)
				continue;
			curr_load = (u64)inst->width * inst->height * inst->fps * inst->bpp / 1024;
			if (curr_load > core->pm.max_load - load) {
				load = (u64)core->pm.max_load + 1;
				break;
			}
			load += curr_load;
		}
	}

	if (load > core->pm.max_load) {
		if (!exynos_pm_qos_request_active(&core->pm.qos_req_mif))
			exynos_pm_qos_add_request(&core->pm.qos_req_mif, PM_QOS_BUS_THROUGHPUT, LARGE_LOAD_MIF_FLOOR);
		else
			exynos_pm_qos_update_request(&core->pm.qos_req_mif, LARGE_LOAD_MIF_FLOOR);
	} else if (exynos_pm_qos_request_active(&core->pm.qos_req_mif)) {
		exynos_pm_qos_remove_request(&core->pm.qos_req_mif);
	}
}

static inline void bigo_set_freq(struct bigo_core *core, u32 freq)
{
	u32 override_freq = READ_ONCE(core->debugfs.set_freq);

	if (override_freq)
		freq = override_freq;

	if (core->pm.pm_applied && core->pm.cur_freq == freq)
		return;

	if (!exynos_pm_qos_request_active(&core->pm.qos_bigo))
		exynos_pm_qos_add_request(&core->pm.qos_bigo, PM_QOS_BW_THROUGHPUT, freq);
	else
		exynos_pm_qos_update_request(&core->pm.qos_bigo, freq);

	core->pm.cur_freq = freq;
}

static void bigo_update_qos_locked(struct bigo_core *core)
{
	struct bigo_inst *inst;
	struct bts_bw bw = { 0 };
	u64 raw_load = 0;
	u64 bpp_load = 0;
	u32 clamped_load = 0;
	u32 freq;
	bool need_mif;
	int rc;

	if (!list_empty(&core->instances) && core->pm.max_load) {
		u64 load_cap = (u64)core->pm.max_load + 1;

		list_for_each_entry(inst, &core->instances, list) {
			u64 px, curr_load, bpp_term;

			if (inst->idle)
				continue;
			if (check_mul_overflow((u64)inst->width, (u64)inst->height, &px) ||
			    check_mul_overflow(px, (u64)inst->fps, &curr_load)) {
				raw_load = load_cap;
				bpp_load = load_cap;
				break;
			}
			curr_load /= 1024;
			raw_load = min_t(u64, load_cap,
					 raw_load + min_t(u64, curr_load, load_cap));
			if (check_mul_overflow(curr_load, (u64)inst->bpp, &bpp_term))
				bpp_load = load_cap;
			else
				bpp_load = min_t(u64, load_cap,
						 bpp_load + min_t(u64, bpp_term, load_cap));
		}
		if (raw_load > 0)
			clamped_load = clamp_t(u64, raw_load, 1, core->pm.max_load);
	}

	if (clamped_load) {
		struct bigo_bw *bandwidth = bigo_get_target_bw(core, clamped_load);

		if (bandwidth) {
			bw.read = bandwidth->rd_bw;
			bw.write = bandwidth->wr_bw;
			bw.peak = bandwidth->pk_bw;
		}
	}

	if (!core->pm.pm_applied ||
	    memcmp(&core->pm.cur_bw, &bw, sizeof(bw)) != 0) {
		rc = bts_update_bw(core->pm.bwindex, bw);
		if (rc)
			pr_warn("%s: failed to scale bandwidth: %d\n", __func__, rc);
		else
			core->pm.cur_bw = bw;
	}

	need_mif = bpp_load > core->pm.max_load;
	if (need_mif) {
		if (!exynos_pm_qos_request_active(&core->pm.qos_req_mif))
			exynos_pm_qos_add_request(&core->pm.qos_req_mif,
						  PM_QOS_BUS_THROUGHPUT,
						  LARGE_LOAD_MIF_FLOOR);
		else if (!core->pm.cur_mif_active)
			exynos_pm_qos_update_request(&core->pm.qos_req_mif,
						     LARGE_LOAD_MIF_FLOOR);
		core->pm.cur_mif_active = true;
	} else if (exynos_pm_qos_request_active(&core->pm.qos_req_mif)) {
		exynos_pm_qos_remove_request(&core->pm.qos_req_mif);
		core->pm.cur_mif_active = false;
	}

	freq = bigo_get_target_freq(core, clamped_load);
	bigo_set_freq(core, freq);
	core->pm.pm_applied = true;
}
#endif

#if IS_ENABLED(CONFIG_SOC_ZUMA)
static int bigo_scale_bw(struct bigo_core *core)
{
	struct bts_bw bw = { 0 };

	bigo_get_bw(core, &bw);
	return bts_update_bw(core->pm.bwindex, bw);
}
#endif

void bigo_update_qos(struct bigo_core *core)
{
	if (!atomic_read(&core->qos_dirty))
		return;

	mutex_lock(&core->lock);
	if (atomic_xchg(&core->qos_dirty, 0)) {
		bigo_perf_cnt_inc(BIGO_CNT_QOS_UPDATE);
#if IS_ENABLED(CONFIG_SOC_ZUMA)
		int rc = bigo_scale_bw(core);

		if (rc)
			pr_warn("%s: failed to scale bandwidth: %d\n", __func__, rc);
		bigo_scale_freq(core);
#else
		bigo_update_qos_locked(core);
#endif
	}
	mutex_unlock(&core->lock);
}

void bigo_clocks_off(struct bigo_core *core)
{
	struct bts_bw bw = { 0 };

	mutex_lock(&core->lock);
	bts_update_bw(core->pm.bwindex, bw);
	core->pm.cur_bw = bw;
#if !IS_ENABLED(CONFIG_SOC_ZUMA)
	if (exynos_pm_qos_request_active(&core->pm.qos_req_mif))
		exynos_pm_qos_remove_request(&core->pm.qos_req_mif);
	core->pm.cur_mif_active = false;
#endif
	core->pm.pm_applied = false;
	bigo_set_freq(core, bigo_get_target_freq(core, 0));
	atomic_set(&core->qos_dirty, 1);
	mutex_unlock(&core->lock);
}

void bigo_pm_exit(struct bigo_core *core)
{
	if (!core)
		return;

	if (exynos_pm_qos_request_active(&core->pm.qos_bigo))
		exynos_pm_qos_remove_request(&core->pm.qos_bigo);
#if !IS_ENABLED(CONFIG_SOC_ZUMA)
	if (exynos_pm_qos_request_active(&core->pm.qos_req_mif))
		exynos_pm_qos_remove_request(&core->pm.qos_req_mif);
#endif
}

#if IS_ENABLED(CONFIG_PM)
int bigo_runtime_suspend(struct device *dev)
{
	return 0;
}

int bigo_runtime_resume(struct device *dev)
{
	return 0;
}
#endif

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Vinay Kalia <vinaykalia@google.com>");
