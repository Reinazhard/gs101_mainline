/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google LWIS Declarations of Platform-specific DMA Functions
 *
 * Copyright (c) 2018 Google, LLC
 */

#ifndef LWIS_PLATFORM_DMA_H_
#define LWIS_PLATFORM_DMA_H_

#include <linux/dma-buf.h>

/* Allocates a DMA buffer of size of PAGE_ALIGN(len) with allocation flags.
 * This returns dma_buf structure or an ERR_PTR on error.
 */
struct dma_buf *lwis_platform_dma_buffer_alloc(size_t len, unsigned int flags);

void lwis_platform_dma_cleanup(void);

#endif /* LWIS_PLATFORM_DMA_H_ */
