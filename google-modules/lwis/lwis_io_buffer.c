// SPDX-License-Identifier: GPL-2.0-only
/*
 * LWIS Buffer I/O Implementation
 *
 * Copyright (c) 2024 Google LLC.
 */

#define pr_fmt(fmt) KBUILD_MODNAME "-io_buffer: " fmt

#include <linux/bitops.h>
#include <linux/dma-buf.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include "lwis_io_buffer.h"
#include "lwis_util.h"

struct pdma_buffer {
	struct iosys_map io_sys_map;
	struct dma_buf *dma_buf;
};

int lwis_io_buffer_map(struct lwis_device *lwis_dev, struct lwis_io_entry *entry)
{
	int ret;
	struct pdma_buffer *pdma_buffer;
	struct dma_buf *dma_buffer;
	uint8_t *k_data_to_write = NULL;
	size_t end;

	if (!entry->write_to_buffer.size_in_bytes)
		return -EINVAL;

	pdma_buffer = kmalloc_obj(*pdma_buffer, GFP_KERNEL);
	if (!pdma_buffer)
		return -ENOMEM;

	dma_buffer = dma_buf_get(entry->write_to_buffer.fd);
	if (IS_ERR(dma_buffer)) {
		dev_err(lwis_dev->dev, "PDMA buffer IO failed because dma_buf_get failed");
		ret = PTR_ERR(dma_buffer);
		goto err_free_pdma;
	}

	if (check_add_overflow(entry->write_to_buffer.offset,
			       (uint64_t)entry->write_to_buffer.size_in_bytes, &end) ||
	    end > dma_buffer->size) {
		dev_err(lwis_dev->dev, "PDMA buffer IO failed because write is out of bounds");
		ret = -EINVAL;
		goto err_dma_put;
	}

	k_data_to_write = kvmalloc(entry->write_to_buffer.size_in_bytes, GFP_KERNEL);
	if (!k_data_to_write) {
		ret = -ENOMEM;
		goto err_dma_put;
	}

	if (copy_from_user(k_data_to_write, (void __user *)(entry->write_to_buffer.bytes),
			   entry->write_to_buffer.size_in_bytes)) {
		dev_err(lwis_dev->dev,
			"PDMA buffer IO failed because bytes cannot be copied from user space");
		ret = -EFAULT;
		goto err_free_data;
	}

	ret = dma_buf_vmap_unlocked(dma_buffer, &pdma_buffer->io_sys_map);
	if (ret) {
		dev_err(lwis_dev->dev, "PDMA buffer IO failed because vmap failed");
		goto err_free_data;
	}

	pdma_buffer->dma_buf = dma_buffer;
	entry->write_to_buffer.buffer = pdma_buffer;
	entry->write_to_buffer.bytes = k_data_to_write;

	return 0;

err_free_data:
	kvfree(k_data_to_write);
err_dma_put:
	dma_buf_put(dma_buffer);
err_free_pdma:
	kfree(pdma_buffer);

	return ret;
}

void lwis_io_buffer_unmap(struct lwis_io_entry *entry)
{
	struct pdma_buffer *pdma_buffer = entry->write_to_buffer.buffer;

	if (!pdma_buffer)
		return;

	dma_buf_vunmap_unlocked(pdma_buffer->dma_buf, &pdma_buffer->io_sys_map);
	dma_buf_put(pdma_buffer->dma_buf);
	kvfree(entry->write_to_buffer.bytes);
	kfree(pdma_buffer);

	entry->write_to_buffer.bytes = NULL;
	entry->write_to_buffer.buffer = NULL;
}

int lwis_io_buffer_write(struct lwis_device *lwis_dev, struct lwis_io_entry *entry)
{
	struct pdma_buffer *pdma_buffer = entry->write_to_buffer.buffer;
	size_t size = entry->write_to_buffer.size_in_bytes;
	uint64_t offset = entry->write_to_buffer.offset;
	bool partial;
	size_t end;
	int ret;

	if (check_add_overflow(offset, (uint64_t)size, &end) ||
	    end > pdma_buffer->dma_buf->size) {
		dev_err(lwis_dev->dev, "PDMA buffer IO failed because write is out of bounds");
		return -EINVAL;
	}

	partial = offset <= UINT_MAX && size <= UINT_MAX;
	if (partial)
		ret = dma_buf_begin_cpu_access_partial(pdma_buffer->dma_buf, DMA_TO_DEVICE,
						       offset, size);
	else
		ret = dma_buf_begin_cpu_access(pdma_buffer->dma_buf, DMA_TO_DEVICE);
	if (ret) {
		dev_err(lwis_dev->dev,
			"PDMA buffer IO failed because CPU cannot have access to the buffer");
		return ret;
	}

	iosys_map_memcpy_to(&pdma_buffer->io_sys_map, offset, entry->write_to_buffer.bytes, size);

	if (partial)
		ret = dma_buf_end_cpu_access_partial(pdma_buffer->dma_buf, DMA_TO_DEVICE,
						     offset, size);
	else
		ret = dma_buf_end_cpu_access(pdma_buffer->dma_buf, DMA_TO_DEVICE);

	return ret;
}
