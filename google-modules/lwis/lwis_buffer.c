// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS DMA Buffer Utilities
 *
 * Copyright (c) 2018 Google, LLC
 */

#define pr_fmt(fmt) KBUILD_MODNAME "-buffer: " fmt

#include <linux/dma-buf.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/rculist.h>
#include <linux/rcupdate.h>
#include <soc/google/pt.h>

#include "lwis_buffer.h"
#include "lwis_commands.h"
#include "lwis_device.h"
#include "lwis_device_slc.h"
#include "lwis_platform_dma.h"
#include "lwis_trace.h"
#include "lwis_debug.h"

static struct lwis_buffer_enrollment_list *enrollment_list_find(struct lwis_client *client,
								dma_addr_t dma_vaddr)
{
	struct lwis_buffer_enrollment_list *list;

	hash_for_each_possible(client->enrolled_buffers, list, node, dma_vaddr) {
		if (list->vaddr == dma_vaddr)
			return list;
	}
	return NULL;
}

static void dump_total_enrolled_buffer_size(struct lwis_device *lwis_dev)
{
	struct lwis_client *client;
	unsigned long flags;
	int i;
	struct lwis_buffer_enrollment_list *enrollment_list;
	struct lwis_enrolled_buffer *buffer;
	size_t total_enrolled_size = 0;
	int num_enrolled_buffers = 0;

	rcu_read_lock();
	list_for_each_entry_rcu(client, &lwis_dev->clients, node) {
		spin_lock_irqsave(&client->buffer_lock, flags);
		if (hash_empty(client->enrolled_buffers)) {
			spin_unlock_irqrestore(&client->buffer_lock, flags);
			continue;
		}

		hash_for_each(client->enrolled_buffers, i, enrollment_list, node) {
			buffer = list_first_entry(&enrollment_list->list,
						  struct lwis_enrolled_buffer, list_node);
			total_enrolled_size += buffer->dma_buf->size;
			num_enrolled_buffers++;
		}
		spin_unlock_irqrestore(&client->buffer_lock, flags);
	}
	rcu_read_unlock();

	if (total_enrolled_size > 0) {
		pr_info("%-16s: %16d %16lu kB\n", lwis_dev->name, num_enrolled_buffers,
			total_enrolled_size / 1024);
	}
}

int lwis_buffer_alloc(struct lwis_client *lwis_client, struct lwis_alloc_buffer_info *alloc_info,
		      struct lwis_allocated_buffer *buffer)
{
	struct dma_buf *dma_buf;
	unsigned long flags;
	int ret = 0;

	if (!lwis_client) {
		pr_err("Alloc: LWIS client is NULL\n");
		return -ENODEV;
	}
	if (!alloc_info || !buffer) {
		pr_err("Alloc: alloc_info and/or buffer is NULL\n");
		return -EINVAL;
	}
	if (!alloc_info->size || PAGE_ALIGN(alloc_info->size) < alloc_info->size) {
		pr_err("Alloc: invalid buffer size %zu\n", alloc_info->size);
		return -EINVAL;
	}

	if (alloc_info->flags & LWIS_DMA_SYSTEM_CACHE_RESERVATION) {
		if (lwis_client->lwis_dev->type == DEVICE_TYPE_SLC) {
			ret = lwis_slc_buffer_alloc(lwis_client->lwis_dev, alloc_info);
			if (ret)
				return ret;

			dma_buf = NULL;
		} else {
			pr_err("Can't allocate system cache buffer on non-slc device\n");
			return -EINVAL;
		}
	} else {
		alloc_info->size = PAGE_ALIGN(alloc_info->size);
		dma_buf = lwis_platform_dma_buffer_alloc(alloc_info->size, alloc_info->flags);
		if (IS_ERR_OR_NULL(dma_buf)) {
			long err = dma_buf ? PTR_ERR(dma_buf) : -ENOMEM;

			pr_err("lwis_platform_dma_buffer_alloc failed (%ld)\n", err);
			return err;
		}

		/*
		 * Increment refcount of the fd to 1 first before dma_buf_fd()
		 * which is increment refcount of the fd to 2.
		 * Both userspace's close(fd) and kernel's lwis_buffer_free()
		 * will decrement the refcount by 1. Whoever reaches 0 refcount
		 * frees the buffer.
		 */
		get_dma_buf(dma_buf);

		alloc_info->dma_fd = dma_buf_fd(dma_buf, O_CLOEXEC);
		if (alloc_info->dma_fd < 0) {
			pr_err("dma_buf_fd failed (%d)\n", alloc_info->dma_fd);
			dma_buf_put(dma_buf);
			dma_buf_put(dma_buf);
			return alloc_info->dma_fd;
		}

		alloc_info->partition_id = PT_PTID_INVALID;
	}

	buffer->fd = alloc_info->dma_fd;
	buffer->size = alloc_info->size;
	buffer->dma_buf = dma_buf;
	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	hash_add(lwis_client->allocated_buffers, &buffer->node, buffer->fd);
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);

	return 0;
}

int lwis_buffer_free(struct lwis_client *lwis_client, struct lwis_allocated_buffer *buffer)
{
	unsigned long flags;

	if (!lwis_client) {
		pr_err("Free: LWIS client is NULL\n");
		return -ENODEV;
	}
	if (!buffer) {
		pr_err("Free: buffer is NULL\n");
		return -EINVAL;
	}

	if (buffer->dma_buf == NULL) {
		if (lwis_client->lwis_dev->type == DEVICE_TYPE_SLC) {
			lwis_slc_buffer_free(lwis_client->lwis_dev, buffer->fd);
		} else {
			pr_err("Unexpected NULL dma_buf\n");
			return -EINVAL;
		}
	} else {
		dma_buf_put(buffer->dma_buf);
	}
	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	hash_del(&buffer->node);
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
	return 0;
}

int lwis_buffer_enroll(struct lwis_client *lwis_client, struct lwis_enrolled_buffer *buffer)
{
	struct lwis_buffer_enrollment_list *enrollment_list;
	struct lwis_buffer_enrollment_list *spare_list;
	struct list_head *it_enrollment;
	struct lwis_enrolled_buffer *old_buffer;
	char trace_name[LWIS_MAX_NAME_STRING_LEN];
	unsigned long flags;

	if (!lwis_client) {
		pr_err("Enroll: LWIS client is NULL\n");
		return -ENODEV;
	}
	if (!buffer) {
		pr_err("Enroll: buffer is NULL\n");
		return -EINVAL;
	}

	if (buffer->info.dma_read && buffer->info.dma_write)
		buffer->dma_direction = DMA_BIDIRECTIONAL;
	else if (buffer->info.dma_read)
		buffer->dma_direction = DMA_TO_DEVICE;
	else if (buffer->info.dma_write)
		buffer->dma_direction = DMA_FROM_DEVICE;
	else
		buffer->dma_direction = DMA_NONE;

	if (!valid_dma_direction(buffer->dma_direction)) {
		dev_err(lwis_client->lwis_dev->dev, "Enroll: buffer->dma_direction is invalid\n");
		return -EINVAL;
	}

	buffer->dma_buf = dma_buf_get(buffer->info.fd);
	if (IS_ERR_OR_NULL(buffer->dma_buf)) {
		long err = buffer->dma_buf ? PTR_ERR(buffer->dma_buf) : -EINVAL;

		dev_err(lwis_client->lwis_dev->dev,
			"Could not get dma buffer for fd: %d (errno: %ld)", buffer->info.fd, err);
		return err;
	}

	buffer->dma_buf_attachment = dma_buf_attach(buffer->dma_buf, lwis_client->lwis_dev->k_dev);
	if (IS_ERR_OR_NULL(buffer->dma_buf_attachment)) {
		long err = buffer->dma_buf_attachment ? PTR_ERR(buffer->dma_buf_attachment) :
							-ENOMEM;

		dev_err(lwis_client->lwis_dev->dev,
			"Could not attach dma buffer for fd: %d (errno: %ld)", buffer->info.fd,
			err);
		dma_buf_put(buffer->dma_buf);
		return err;
	}

	lwis_perf_inc(LWIS_PERF_CNT_TRACE_SCNPRINTF);
	scnprintf(trace_name, LWIS_MAX_NAME_STRING_LEN, "lwis:buf_enroll_%s",
		  lwis_client->lwis_dev->name);
	LWIS_ATRACE_FUNC_BEGIN(lwis_client->lwis_dev, trace_name);
	{
		u64 perf_start = lwis_perf_now();

		buffer->sg_table =
			dma_buf_map_attachment(buffer->dma_buf_attachment, buffer->dma_direction);
		lwis_perf_record_lat(LWIS_PERF_LAT_BUF_ENROLL, lwis_perf_now() - perf_start);
	}
	LWIS_ATRACE_FUNC_END(lwis_client->lwis_dev, trace_name);
	if (IS_ERR_OR_NULL(buffer->sg_table)) {
		int ret = buffer->sg_table ? PTR_ERR(buffer->sg_table) : -ENOMEM;

		dev_err(lwis_client->lwis_dev->dev,
			"Could not map dma attachment for fd: %d (errno: %d)", buffer->info.fd,
			ret);
		if (ret == -ENOMEM) {
			lwis_device_info_dump("Enroll buffer sizes",
					      dump_total_enrolled_buffer_size);
		}
		dma_buf_detach(buffer->dma_buf, buffer->dma_buf_attachment);
		dma_buf_put(buffer->dma_buf);
		return ret;
	}

	buffer->info.dma_vaddr = sg_dma_address(buffer->sg_table->sgl);
	if (IS_ERR_OR_NULL((void *)buffer->info.dma_vaddr)) {
		dev_err(lwis_client->lwis_dev->dev, "Could not map dma vaddr for fd: %d",
			buffer->info.fd);
		goto err;
	}

	spare_list = kmalloc_obj(*spare_list, GFP_KERNEL);
	if (!spare_list)
		goto err;

	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	enrollment_list = enrollment_list_find(lwis_client, buffer->info.dma_vaddr);
	if (!enrollment_list) {
		enrollment_list = spare_list;
		spare_list = NULL;
		enrollment_list->vaddr = buffer->info.dma_vaddr;
		INIT_LIST_HEAD(&enrollment_list->list);
		hash_add(lwis_client->enrolled_buffers, &enrollment_list->node,
			 buffer->info.dma_vaddr);
	} else {
		/* Check if there was duplicated identical enrollment. */
		list_for_each(it_enrollment, &enrollment_list->list) {
			old_buffer =
				list_entry(it_enrollment, struct lwis_enrolled_buffer, list_node);
			if (old_buffer->info.fd == buffer->info.fd &&
			    old_buffer->info.dma_vaddr == buffer->info.dma_vaddr) {
				spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
				dev_err(lwis_client->lwis_dev->dev, "Duplicate vaddr %pad for fd %d",
					&buffer->info.dma_vaddr, buffer->info.fd);
				kfree(spare_list);
				goto err;
			}
		}
	}

	list_add_tail(&buffer->list_node, &enrollment_list->list);
	buffer->enrollment_list = enrollment_list;
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);

	kfree(spare_list);
	return 0;
err:
	dma_buf_unmap_attachment(buffer->dma_buf_attachment, buffer->sg_table,
				 buffer->dma_direction);
	dma_buf_detach(buffer->dma_buf, buffer->dma_buf_attachment);
	dma_buf_put(buffer->dma_buf);
	return -EINVAL;
}

int lwis_buffer_disenroll(struct lwis_client *lwis_client, struct lwis_enrolled_buffer *buffer)
{
	char trace_name[LWIS_MAX_NAME_STRING_LEN];
	unsigned long flags;

	if (!lwis_client) {
		pr_err("Disenroll: LWIS client is NULL\n");
		return -ENODEV;
	}
	if (!buffer) {
		pr_err("Disenroll: buffer is NULL\n");
		return -EINVAL;
	}

	/* Unlink before dropping dma_buf so concurrent readers cannot see a freed dma_buf. */
	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	list_del(&buffer->list_node);
	if (list_empty(&buffer->enrollment_list->list)) {
		hash_del(&buffer->enrollment_list->node);
		kfree(buffer->enrollment_list);
	}
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);

	lwis_perf_inc(LWIS_PERF_CNT_TRACE_SCNPRINTF);
	scnprintf(trace_name, LWIS_MAX_NAME_STRING_LEN, "lwis:buf_disenroll_%s",
		  lwis_client->lwis_dev->name);
	LWIS_ATRACE_FUNC_BEGIN(lwis_client->lwis_dev, trace_name);
	{
		u64 perf_start = lwis_perf_now();

		dma_buf_unmap_attachment(buffer->dma_buf_attachment, buffer->sg_table,
					 buffer->dma_direction);
		dma_buf_detach(buffer->dma_buf, buffer->dma_buf_attachment);
		dma_buf_put(buffer->dma_buf);
		lwis_perf_record_lat(LWIS_PERF_LAT_BUF_DISENROLL, lwis_perf_now() - perf_start);
	}
	LWIS_ATRACE_FUNC_END(lwis_client->lwis_dev, trace_name);
	return 0;
}

struct lwis_enrolled_buffer *lwis_client_enrolled_buffer_find(struct lwis_client *lwis_client,
							      int fd, dma_addr_t dma_vaddr)
{
	struct lwis_buffer_enrollment_list *enrollment_list;
	struct lwis_enrolled_buffer *buffer = NULL;
	struct list_head *it_enrollment;
	unsigned long flags;

	if (!lwis_client) {
		pr_err("%s: LWIS client is NULL\n", __func__);
		return NULL;
	}

	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	enrollment_list = enrollment_list_find(lwis_client, dma_vaddr);
	if (enrollment_list && !list_empty(&enrollment_list->list)) {
		list_for_each(it_enrollment, &enrollment_list->list) {
			struct lwis_enrolled_buffer *candidate = list_entry(
				it_enrollment, struct lwis_enrolled_buffer, list_node);

			if (candidate->info.fd == fd && candidate->info.dma_vaddr == dma_vaddr) {
				buffer = candidate;
				break;
			}
		}
	}
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);

	return buffer;
}

int lwis_buffer_cpu_access(struct lwis_client *lwis_client, struct lwis_buffer_cpu_access_op *op)
{
	struct dma_buf *dma_buf;
	enum dma_data_direction dma_direction;
	int ret = 0;

	if (!lwis_client) {
		pr_err("BufferCpuAccess: LWIS client is NULL\n");
		return -ENODEV;
	}

	if (op->read && op->write)
		dma_direction = DMA_BIDIRECTIONAL;
	else if (op->read)
		dma_direction = DMA_FROM_DEVICE;
	else if (op->write)
		dma_direction = DMA_TO_DEVICE;
	else
		dma_direction = DMA_NONE;

	if (!valid_dma_direction(dma_direction)) {
		dev_err(lwis_client->lwis_dev->dev, "BufferCpuAccess: dma_direction is invalid\n");
		return -EINVAL;
	}

	dma_buf = dma_buf_get(op->fd);
	if (IS_ERR_OR_NULL(dma_buf)) {
		pr_err("Could not get dma buffer for fd: %d", op->fd);
		return -EINVAL;
	}

	{
		u64 perf_start = lwis_perf_now();

		if (op->start)
			ret = dma_buf_begin_cpu_access_partial(dma_buf, dma_direction, op->offset,
							       op->len);
		else
			ret = dma_buf_end_cpu_access_partial(dma_buf, dma_direction, op->offset,
							     op->len);
		lwis_perf_record_lat(LWIS_PERF_LAT_BUF_CPU_ACC, lwis_perf_now() - perf_start);
	}

	dma_buf_put(dma_buf);
	return ret;
}

int lwis_client_enrolled_buffers_clear(struct lwis_client *lwis_client)
{
	struct lwis_buffer_enrollment_list *enrollment_list;
	struct lwis_enrolled_buffer *buffer;
	unsigned long flags;
	int i;

	if (!lwis_client) {
		pr_err("%s: LWIS client is NULL\n", __func__);
		return -ENODEV;
	}

	for (;;) {
		buffer = NULL;
		spin_lock_irqsave(&lwis_client->buffer_lock, flags);
		hash_for_each(lwis_client->enrolled_buffers, i, enrollment_list, node) {
			if (!list_empty(&enrollment_list->list)) {
				buffer = list_first_entry(&enrollment_list->list,
							  struct lwis_enrolled_buffer, list_node);
				break;
			}
		}
		spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
		if (!buffer)
			break;

		lwis_buffer_disenroll(lwis_client, buffer);
		kfree(buffer);
	}

	return 0;
}

struct lwis_allocated_buffer *lwis_client_allocated_buffer_find(struct lwis_client *lwis_client,
								int fd)
{
	struct lwis_allocated_buffer *p;
	struct lwis_allocated_buffer *found = NULL;
	unsigned long flags;

	if (!lwis_client) {
		pr_err("%s: LWIS client is NULL\n", __func__);
		return NULL;
	}

	spin_lock_irqsave(&lwis_client->buffer_lock, flags);
	hash_for_each_possible(lwis_client->allocated_buffers, p, node, fd) {
		if (p->fd == fd) {
			found = p;
			break;
		}
	}
	spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
	return found;
}

int lwis_client_allocated_buffers_clear(struct lwis_client *lwis_client)
{
	struct lwis_allocated_buffer *buffer;
	struct hlist_node *n;
	unsigned long flags;
	int i;

	if (!lwis_client) {
		pr_err("%s: LWIS client is NULL\n", __func__);
		return -ENODEV;
	}

	if (lwis_client->lwis_dev->type == DEVICE_TYPE_SLC) {
		spin_lock_irqsave(&lwis_client->buffer_lock, flags);
		hash_for_each_safe(lwis_client->allocated_buffers, i, n, buffer, node) {
			hash_del(&buffer->node);
			kfree(buffer);
		}
		spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
		return 0;
	}

	for (;;) {
		buffer = NULL;
		spin_lock_irqsave(&lwis_client->buffer_lock, flags);
		hash_for_each(lwis_client->allocated_buffers, i, buffer, node) {
			break;
		}
		spin_unlock_irqrestore(&lwis_client->buffer_lock, flags);
		if (!buffer)
			break;

		lwis_buffer_free(lwis_client, buffer);
		kfree(buffer);
	}
	return 0;
}
