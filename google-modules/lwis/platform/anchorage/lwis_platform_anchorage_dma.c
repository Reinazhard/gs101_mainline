// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS Anchorage Platform-Specific DMA Functions
 *
 * Copyright (c) 2020 Google, LLC
 */

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/mutex.h>
#include <linux/slab.h>

#include "lwis_commands.h"
#include "lwis_platform.h"
#include "lwis_platform_dma.h"

enum anchorage_dma_heap_id {
	ANCHORAGE_HEAP_SECURE,
	ANCHORAGE_HEAP_SYSTEM,
	ANCHORAGE_HEAP_SYSTEM_UNCACHED,
	ANCHORAGE_HEAP_COUNT,
};

static const char *const anchorage_heap_names[ANCHORAGE_HEAP_COUNT] = {
	[ANCHORAGE_HEAP_SECURE] = "farawimg-secure",
	[ANCHORAGE_HEAP_SYSTEM] = "system",
	[ANCHORAGE_HEAP_SYSTEM_UNCACHED] = "system-uncached",
};

static struct dma_heap *anchorage_dma_heaps[ANCHORAGE_HEAP_COUNT];
static DEFINE_MUTEX(anchorage_dma_heap_lock);

static struct dma_heap *anchorage_get_dma_heap(enum anchorage_dma_heap_id id)
{
	struct dma_heap *heap;

	/* Acquire pair with smp_store_release() after dma_heap_find(). */
	heap = smp_load_acquire(&anchorage_dma_heaps[id]);
	if (likely(heap))
		return heap;

	mutex_lock(&anchorage_dma_heap_lock);
	heap = anchorage_dma_heaps[id];
	if (!heap) {
		heap = dma_heap_find(anchorage_heap_names[id]);
		if (heap) {
			/* Pairs with smp_load_acquire() in fast lookup path. */
			smp_store_release(&anchorage_dma_heaps[id], heap);
		}
	}
	mutex_unlock(&anchorage_dma_heap_lock);

	return heap;
}

struct dma_buf *lwis_platform_dma_buffer_alloc(size_t len, unsigned int flags)
{
	enum anchorage_dma_heap_id id;
	struct dma_heap *heap;
	struct dma_buf *dmabuf;

	if ((flags & LWIS_DMA_BUFFER_SECURE) && IS_ENABLED(CONFIG_EXYNOS_CONTENT_PATH_PROTECTION))
		id = ANCHORAGE_HEAP_SECURE;
	else if (flags & LWIS_DMA_BUFFER_CACHED)
		id = ANCHORAGE_HEAP_SYSTEM;
	else
		id = ANCHORAGE_HEAP_SYSTEM_UNCACHED;

	heap = anchorage_get_dma_heap(id);
	if (!heap) {
		pr_err("Could not find %s DMA-BUF heap\n", anchorage_heap_names[id]);
		return ERR_PTR(-ENOENT);
	}

	dmabuf = dma_heap_buffer_alloc(heap, len, O_RDWR, 0);
	if (IS_ERR_OR_NULL(dmabuf)) {
		long err = dmabuf ? PTR_ERR(dmabuf) : -ENOMEM;

		pr_err("DMA-BUF heap failed to alloc %#zx bytes. Error code %ld\n", len, err);
		return ERR_PTR(err);
	}

	return dmabuf;
}

void lwis_platform_dma_cleanup(void)
{
	int i;

	mutex_lock(&anchorage_dma_heap_lock);
	for (i = 0; i < ANCHORAGE_HEAP_COUNT; i++) {
		if (anchorage_dma_heaps[i]) {
			dma_heap_put(anchorage_dma_heaps[i]);
			anchorage_dma_heaps[i] = NULL;
		}
	}
	mutex_unlock(&anchorage_dma_heap_lock);
}
