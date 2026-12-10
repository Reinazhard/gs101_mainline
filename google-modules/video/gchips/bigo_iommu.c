// SPDX-License-Identifier: GPL-2.0-only
/*
 * IOMMU operations for BigOcean
 *
 * Copyright 2020 Google LLC.
 *
 * Author: Vinay Kalia <vinaykalia@google.com>
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/module.h>
#include <linux/slab.h>
#include <uapi/linux/dma-buf.h>

#include "bigo_iommu.h"

static void bigo_unmap_one(struct bufinfo *binfo)
{
	dma_buf_unmap_attachment_unlocked(binfo->attachment, binfo->sgt,
					  DMA_BIDIRECTIONAL);
	dma_buf_detach(binfo->dmabuf, binfo->attachment);
	dma_buf_put(binfo->dmabuf);
}

void bigo_unmap_all(struct bigo_inst *inst)
{
	struct bufinfo *curr, *next;
	LIST_HEAD(unmap_list);

	mutex_lock(&inst->lock);
	list_splice_init(&inst->buffers, &unmap_list);
	mutex_unlock(&inst->lock);

	list_for_each_entry_safe(curr, next, &unmap_list, list) {
		list_del(&curr->list);
		bigo_unmap_one(curr);
		kfree(curr);
	}
}

static struct bufinfo *find_mapped_buf_locked(struct bigo_inst *inst,
					      struct dma_buf *dmabuf)
{
	struct bufinfo *binfo;

	list_for_each_entry(binfo, &inst->buffers, list) {
		if (binfo->dmabuf == dmabuf)
			return binfo;
	}

	return NULL;
}

int bigo_map(struct bigo_core *core, struct bigo_inst *inst,
	     struct bigo_ioc_mapping *mapping)
{
	struct bufinfo *binfo, *existing;
	struct dma_buf *dmabuf;
	struct scatterlist *sg;
	dma_addr_t next_iova;
	u64 total_len = 0;
	unsigned int i;
	int rc = 0;

	dmabuf = dma_buf_get(mapping->fd);
	if (IS_ERR(dmabuf)) {
		rc = PTR_ERR(dmabuf);
		pr_err("failed to get dma buf(%d): %d\n", mapping->fd, rc);
		return rc;
	}

	mutex_lock(&inst->lock);
	existing = find_mapped_buf_locked(inst, dmabuf);
	if (existing) {
		mapping->iova = existing->iova;
		mutex_unlock(&inst->lock);
		dma_buf_put(dmabuf);
		return 0;
	}
	mutex_unlock(&inst->lock);

	binfo = kzalloc(sizeof(*binfo), GFP_KERNEL);
	if (!binfo) {
		dma_buf_put(dmabuf);
		return -ENOMEM;
	}
	binfo->dmabuf = dmabuf;

	binfo->attachment = dma_buf_attach(binfo->dmabuf, core->dev);
	if (IS_ERR(binfo->attachment)) {
		rc = PTR_ERR(binfo->attachment);
		pr_err("failed to dma_buf_attach: %d\n", rc);
		goto fail_attach;
	}

#if IS_ENABLED(CONFIG_SOC_ZUMA)
	if (mapping->skip_cmo)
		binfo->attachment->dma_map_attrs |= DMA_ATTR_SKIP_CPU_SYNC;
#endif

	binfo->sgt = dma_buf_map_attachment_unlocked(binfo->attachment,
						     DMA_BIDIRECTIONAL);
	if (IS_ERR(binfo->sgt)) {
		rc = PTR_ERR(binfo->sgt);
		pr_err("failed to dma_buf_map_attachment_unlocked: %d\n", rc);
		goto fail_map_attachment;
	}
	if (!binfo->sgt->sgl || !binfo->sgt->nents) {
		pr_err("invalid scatterlist for dma buf(%d)\n", mapping->fd);
		rc = -EINVAL;
		goto fail_validate_sgt;
	}

	binfo->iova = sg_dma_address(binfo->sgt->sgl);
	next_iova = binfo->iova;
	for_each_sgtable_dma_sg(binfo->sgt, sg, i) {
		unsigned int seg_len = sg_dma_len(sg);

		if (sg_dma_address(sg) != next_iova) {
			pr_err("non-contiguous DMA sg for dma buf(%d)\n",
			       mapping->fd);
			rc = -EINVAL;
			goto fail_validate_sgt;
		}
		next_iova += seg_len;
		total_len += seg_len;
	}

	if (binfo->iova > U32_MAX ||
	    (total_len && total_len - 1 > U32_MAX - binfo->iova)) {
		pr_err("IOVA out of 32-bit range for dma buf(%d)\n",
		       mapping->fd);
		rc = -ERANGE;
		goto fail_validate_sgt;
	}

	binfo->fd = mapping->fd;

	mutex_lock(&inst->lock);
	existing = find_mapped_buf_locked(inst, dmabuf);
	if (existing) {
		mapping->iova = existing->iova;
		mutex_unlock(&inst->lock);
		bigo_unmap_one(binfo);
		kfree(binfo);
		return 0;
	}
	mapping->iova = binfo->iova;
	list_add_tail(&binfo->list, &inst->buffers);
	mutex_unlock(&inst->lock);
	return 0;

fail_validate_sgt:
	dma_buf_unmap_attachment_unlocked(binfo->attachment, binfo->sgt,
					  DMA_BIDIRECTIONAL);
fail_map_attachment:
	dma_buf_detach(binfo->dmabuf, binfo->attachment);
fail_attach:
	dma_buf_put(binfo->dmabuf);
	kfree(binfo);
	return rc;
}

int bigo_unmap(struct bigo_inst *inst, struct bigo_ioc_mapping *mapping)
{
	struct bufinfo *curr, *next;
	struct bufinfo *found = NULL;
	struct dma_buf *dmabuf;

	dmabuf = dma_buf_get(mapping->fd);
	mutex_lock(&inst->lock);
	list_for_each_entry_safe(curr, next, &inst->buffers, list) {
		if (!IS_ERR(dmabuf) ? curr->dmabuf == dmabuf :
				      curr->fd == mapping->fd) {
			list_del(&curr->list);
			found = curr;
			break;
		}
	}
	mutex_unlock(&inst->lock);
	if (!IS_ERR(dmabuf))
		dma_buf_put(dmabuf);

	if (!found)
		return -ENOENT;

	bigo_unmap_one(found);
	kfree(found);
	return 0;
}

int bigo_dma_sync(struct bigo_buf_sync *sync)
{
	int ret;
	struct dma_buf *dmabuf;
	enum dma_data_direction direction;
	u64 flags;
	u64 end;

	flags = sync->flags;
	if (flags & ~DMA_BUF_SYNC_VALID_FLAGS_MASK)
		return -EINVAL;

	switch (flags & DMA_BUF_SYNC_RW) {
	case DMA_BUF_SYNC_READ:
		direction = DMA_FROM_DEVICE;
		break;
	case DMA_BUF_SYNC_WRITE:
		direction = DMA_TO_DEVICE;
		break;
	case DMA_BUF_SYNC_RW:
		direction = DMA_BIDIRECTIONAL;
		break;
	default:
		return -EINVAL;
	}

	dmabuf = dma_buf_get(sync->fd);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		pr_err("failed to get dma buf(%d): %d\n", sync->fd, ret);
		return ret;
	}

	if (check_add_overflow((u64)sync->offset, (u64)sync->size, &end) ||
	    end > dmabuf->size) {
		dma_buf_put(dmabuf);
		return -EINVAL;
	}

	/* TODO: remove dependency on dmabuf internal API, see b/244200482 */
	if (flags & DMA_BUF_SYNC_END) {
		if (dmabuf->ops->end_cpu_access_partial)
			ret = dma_buf_end_cpu_access_partial(dmabuf, direction,
						sync->offset, sync->size);
		else
			ret = dma_buf_end_cpu_access(dmabuf, direction);
	} else {
		if (dmabuf->ops->begin_cpu_access_partial)
			ret = dma_buf_begin_cpu_access_partial(dmabuf, direction,
						sync->offset, sync->size);
		else
			ret = dma_buf_begin_cpu_access(dmabuf, direction);
	}
	dma_buf_put(dmabuf);

	return ret;
}


MODULE_LICENSE("GPL");
MODULE_AUTHOR("Vinay Kalia <vinaykalia@google.com>");
