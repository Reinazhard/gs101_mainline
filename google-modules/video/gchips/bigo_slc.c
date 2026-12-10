// SPDX-License-Identifier: GPL-2.0-only
/*
 * SLC operations for BigOcean
 *
 * Copyright 2020 Google LLC.
 *
 * Author: Vinay Kalia <vinaykalia@google.com>
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/io.h>
#include <linux/module.h>

#include "bigo_slc.h"

#define RD_S1_RAW_PIX 1
#define RD_REF_CACHE 2
#define RD_S3_TEMPORAL 3
#define RD_S4_LEFT_COL_LF 5
#define RD_COMP_INFO 6
#define RD_S4_SECONDARY_COLBUF 19
#define RD_S4_COMP_TILE_COL 20
#define RD_S4_CDEF_TILE_COL 21
#define RD_S4_SUPERRES_TILE_COL 22
#define RD_S4_CTRL_INFO_TILE_COL 23
#define RD_S4_LR_PARAMS_TILE_COL 24
#define RD_S4_FILM_GRAIN_TILE_COL 25
#define RD_S4_CDEF_DIR_TILE_COL 26
#define WR_S4_RECON_PIX 3

void bigo_bypass_ssmt_pid(struct bigo_core *core, bool dec_mode)
{
	int sid;
	unsigned int offset;
	ptid_t pid;
	const int cache_off = 0x400;
	const int rd_alloc_off = 0x600;
	const int wr_alloc_off = 0x800;

	if (!core->slc.ssmt_pid_base || !core->slc.pt_hnd)
		return;

	pid = READ_ONCE(core->slc.pid);
	if (pid < 0)
		return;

	if (dec_mode) {
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S3_TEMPORAL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_LEFT_COL_LF);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_COMP_INFO);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_SECONDARY_COLBUF);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_COMP_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_CDEF_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_SUPERRES_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_CTRL_INFO_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_LR_PARAMS_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_FILM_GRAIN_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_CDEF_DIR_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_REF_CACHE);
		writel(pid, core->slc.ssmt_pid_base + 0x200 + 0x4 * WR_S4_RECON_PIX);
	} else {
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S1_RAW_PIX);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_REF_CACHE);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_COMP_INFO);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_CDEF_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S4_CDEF_DIR_TILE_COL);
		writel(pid, core->slc.ssmt_pid_base + 0x4 * RD_S3_TEMPORAL);
	}
	for (sid = 0; sid < 32; sid++) {
		offset = sid * 4;
		writel(0xe, core->slc.ssmt_pid_base + cache_off + offset);
		writel(0x80000000, core->slc.ssmt_pid_base + rd_alloc_off + offset);
		writel(0x80000000, core->slc.ssmt_pid_base + wr_alloc_off + offset);
	}
}

int bigo_pt_client_enable(struct bigo_core *core)
{
	ptid_t pid;
	size_t size = 0;

	if (!core->slc.pt_hnd)
		return 0;

	pid = pt_client_enable_size(core->slc.pt_hnd, 0, &size);
	WRITE_ONCE(core->slc.pid, pid);
	WRITE_ONCE(core->slc.size, size);
	if (pid < 0) {
		pr_warn("Failed to get BO pid\n");
		return pid;
	}
	return 0;
}

void bigo_pt_client_disable(struct bigo_core *core)
{
	if (core->slc.pt_hnd)
		pt_client_disable(core->slc.pt_hnd, 0);
}

void bigo_get_cache_info(struct bigo_core *core, struct bigo_cache_info *cinfo)
{
	cinfo->size = READ_ONCE(core->slc.size);
	cinfo->pid = READ_ONCE(core->slc.pid);
}

static void bigo_pt_resize_cb(void *data, int id, size_t size_allocated)
{
	struct bigo_core *core = (struct bigo_core *)data;

	pr_debug("Received SLC resize callback, id: %d, size: %zu\n", id, size_allocated);
	WRITE_ONCE(core->slc.size, size_allocated);
}

int bigo_pt_client_register(struct device_node *node, struct bigo_core *core)
{
	int rc = 0;
	core->slc.pt_hnd = pt_client_register(node, (void *)core, bigo_pt_resize_cb);
	if (IS_ERR(core->slc.pt_hnd)) {
		rc = PTR_ERR(core->slc.pt_hnd);
		core->slc.pt_hnd = NULL;
		pr_warn("Failed to register pt_client.\n");
		return rc;
	}
	return rc;
}

void bigo_pt_client_unregister(struct bigo_core *core)
{
	if (core->slc.pt_hnd) {
		pt_client_unregister(core->slc.pt_hnd);
		core->slc.pt_hnd = NULL;
	}
}

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Vinay Kalia <vinaykalia@google.com>");
