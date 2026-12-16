// SPDX-License-Identifier: GPL-2.0
/*
 * Shared-memory region parser and S2MPU window manager for Shannon S5123/S5300.
 */

#include <linux/cleanup.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "shannon.h"

#define SHANNON_MAX_RMEM	10

struct shannon_rmem_entry {
	phys_addr_t base;
	u32 size;
	bool valid;
};

static void *shannon_map_nc_region(phys_addr_t pbase, u32 size)
{
	unsigned int num_pages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	struct page **pages;
	void *vaddr;
	unsigned int i;

	pages = kvcalloc(num_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return NULL;

	for (i = 0; i < num_pages; i++)
		pages[i] = phys_to_page(pbase + ((phys_addr_t)i << PAGE_SHIFT));

	vaddr = vmap(pages, num_pages, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	kvfree(pages);
	return vaddr;
}

int shannon_shm_init(struct shannon_modem *mdm)
{
	struct shannon_rmem_entry rmems[SHANNON_MAX_RMEM] = {};
	struct device_node *shmem_np __free(device_node) = NULL;
	struct device_node *regions_np __free(device_node) = NULL;
	int i;

	shmem_np = of_find_compatible_node(NULL, NULL, "samsung,exynos-cp-shmem");
	if (!shmem_np) {
		dev_err(mdm->dev, "missing samsung,exynos-cp-shmem node\n");
		return -ENODEV;
	}

	for (i = 0; i < SHANNON_MAX_RMEM; i++) {
		struct device_node *rmem_np;
		struct reserved_mem *rmem;
		u32 rmem_idx;

		rmem_np = of_parse_phandle(shmem_np, "memory-region", i);
		if (!rmem_np)
			break;

		if (of_property_read_u32(rmem_np, "rmem_index", &rmem_idx) ||
		    rmem_idx >= SHANNON_MAX_RMEM) {
			dev_err(mdm->dev, "invalid rmem_index at slot %d\n", i);
			of_node_put(rmem_np);
			return -EINVAL;
		}

		rmem = of_reserved_mem_lookup(rmem_np);
		of_node_put(rmem_np);
		if (!rmem) {
			dev_err(mdm->dev, "reserved-memory lookup failed for idx %u\n",
				rmem_idx);
			return -ENODEV;
		}

		rmems[rmem_idx].base = rmem->base;
		rmems[rmem_idx].size = rmem->size;
		rmems[rmem_idx].valid = true;
	}

	regions_np = of_get_child_by_name(shmem_np, "regions");
	if (!regions_np) {
		dev_err(mdm->dev, "missing cp_shmem regions child node\n");
		return -EINVAL;
	}

	for_each_child_of_node_scoped(regions_np, child) {
		u32 idx, rmem_idx, offset, size, cached = 0;
		struct shannon_shm_region *reg;
		u32 end;

		if (of_property_read_u32(child, "region,index", &idx) ||
		    of_property_read_u32(child, "region,rmem", &rmem_idx) ||
		    of_property_read_u32(child, "region,offset", &offset) ||
		    of_property_read_u32(child, "region,size", &size))
			continue;

		if (idx >= MAX_CP_SHMEM || rmem_idx >= SHANNON_MAX_RMEM ||
		    !rmems[rmem_idx].valid) {
			dev_err(mdm->dev, "invalid shmem region idx=%u rmem=%u\n",
				idx, rmem_idx);
			return -EINVAL;
		}

		if (check_add_overflow(offset, size, &end) || end > rmems[rmem_idx].size) {
			dev_err(mdm->dev, "shmem region %u exceeds rmem %u bounds\n",
				idx, rmem_idx);
			return -EINVAL;
		}

		of_property_read_u32(child, "region,cached", &cached);

		reg = &mdm->shm[idx];
		reg->pbase = rmems[rmem_idx].base + offset;
		reg->size = size;
		reg->cached = (cached != 0) ||
			      idx == SHMEM_PKTPROC || idx == SHMEM_PKTPROC_UL;
		reg->valid = true;

		if (idx == SHMEM_MSI)
			continue;

		if (reg->cached) {
			reg->vbase = phys_to_virt(reg->pbase);
		} else {
			reg->vbase = shannon_map_nc_region(reg->pbase, reg->size);
			if (!reg->vbase) {
				shannon_shm_cleanup(mdm);
				return -ENOMEM;
			}
			reg->vmapped = true;
		}
	}

	if (!mdm->shm[SHMEM_IPC].valid || !mdm->shm[SHMEM_PKTPROC].valid ||
	    !mdm->shm[SHMEM_PKTPROC_UL].valid || !mdm->shm[SHMEM_MSI].valid) {
		dev_err(mdm->dev, "required SHMEM regions missing in DT\n");
		shannon_shm_cleanup(mdm);
		return -EINVAL;
	}

	mdm->ipc_base = mdm->shm[SHMEM_IPC].vbase;
	mdm->ipc_size = mdm->shm[SHMEM_IPC].size;
	return 0;
}

void shannon_shm_cleanup(struct shannon_modem *mdm)
{
	int i;

	for (i = 0; i < MAX_CP_SHMEM; i++) {
		if (mdm->shm[i].vmapped && mdm->shm[i].vbase) {
			vunmap(mdm->shm[i].vbase);
			mdm->shm[i].vbase = NULL;
			mdm->shm[i].vmapped = false;
		}
	}
}

int shannon_s2mpu_open_all(struct shannon_modem *mdm)
{
#if IS_ENABLED(CONFIG_GS_S2MPU)
	struct device_node *s2mpu_dn;
	int i, ret;

	if (mdm->s2mpu_opened)
		return 0;

	if (!mdm->s2mpu) {
		s2mpu_dn = of_parse_phandle(mdm->dev->of_node, "s2mpu", 0);
		if (!s2mpu_dn) {
			dev_err(mdm->dev, "missing s2mpu phandle in DT\n");
			return -ENODEV;
		}
		mdm->s2mpu = s2mpu_fwnode_to_info(of_fwnode_handle(s2mpu_dn));
		of_node_put(s2mpu_dn);
		if (!mdm->s2mpu) {
			dev_err(mdm->dev, "s2mpu device not ready\n");
			return -EPROBE_DEFER;
		}
	}

	/*
	 * Open S2MPU windows for all active shared-memory regions except
	 * SHMEM_MSI (intercepted inside the DWC PCIe RC before AXI/S2MPU).
	 */
	for (i = 0; i < MAX_CP_SHMEM; i++) {
		if (!mdm->shm[i].valid || i == SHMEM_MSI)
			continue;

		ret = s2mpu_open(mdm->s2mpu, mdm->shm[i].pbase,
				 mdm->shm[i].size, DMA_BIDIRECTIONAL);
		if (ret) {
			dev_err(mdm->dev, "s2mpu_open idx=%d failed: %d\n", i, ret);
			return ret;
		}
	}

	/* Open AoC PCIe DMA window required for voice calls. */
	ret = s2mpu_open(mdm->s2mpu, SHANNON_AOC_WIN_START,
			 SHANNON_AOC_WIN_SIZE, DMA_BIDIRECTIONAL);
	if (ret) {
		dev_err(mdm->dev, "s2mpu_open AoC window failed: %d\n", ret);
		return ret;
	}

	mdm->s2mpu_opened = true;
#endif
	return 0;
}

int shannon_s2mpu_restore(struct shannon_modem *mdm)
{
#if IS_ENABLED(CONFIG_GS_S2MPU)
	int ret;

	if (!mdm->s2mpu || !mdm->s2mpu_opened)
		return 0;

	ret = s2mpu_restore(mdm->s2mpu);
	if (ret) {
		dev_err(mdm->dev, "s2mpu_restore failed: %d\n", ret);
		return ret;
	}
#endif
	return 0;
}
