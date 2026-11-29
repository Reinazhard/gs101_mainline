// SPDX-License-Identifier: GPL-2.0 only
/*
 *  Emerald Hill compression engine driver internal header
 *
 *  Copyright (C) 2020 Google LLC
 *  Author: Petri Gynther <pgynther@google.com>
 */
#ifndef _EH_INTERNAL_H
#define _EH_INTERNAL_H

#include <linux/eh.h>
#include "eh_regs.h"
#include <linux/llist.h>
#include <linux/pm_qos.h>
#include <linux/spinlock_types.h>
#include <linux/wait.h>

/*
 * Compact per-slot completion metadata (16 bytes -> 4 slots per 64B cacheline).
 * Batch reaping and batch refilling walk consecutive slots sequentially on
 * eh_comp_thread, so packing 4 entries per cacheline cuts L1D misses 4x and
 * saves 192 KB compared to cacheline padding.
 */
struct eh_completion {
	void *priv;
	dma_addr_t src_dma;
};

#define EH_MAX_DCMD 8

#define EH_QUIRK_IGNORE_GCTRL_RESET BIT(0)

/*
 * Unbounded MPSC software overflow queue:
 * - Producers push locklessly onto @submit_list via llist_add().
 * - eh_comp_thread is the sole consumer; it detaches @submit_list in O(1) via
 *   llist_del_all(), reverses to FIFO order, and appends to its private
 *   [@head .. @tail] singly-linked queue without holding any lock.
 */
struct eh_sw_fifo {
	struct llist_head submit_list;
	struct llist_node *head;
	struct llist_node *tail;
	bool draining;
};

struct eh_device {
	struct list_head eh_dev_list;

	/* hardware characteristics */

	/* how many decompression command sets are implemented */
	unsigned int decompr_cmd_count;

	/* relating to the fifo and masks used to do related calculations */
	u32 fifo_size;
	u32 fifo_index_mask;
	u32 fifo_color_mask;

	/* cached copy of HW write index */
	unsigned int write_index;

	/* cached copy of HW complete index */
	unsigned int complete_index;

	__iomem unsigned char *regs;

	/* page-aligned compression command descriptor ring */
	struct page *fifo_page;
	dma_addr_t fifo_dma;
	unsigned int fifo_order;
	void *fifo;

	spinlock_t fifo_prod_lock;

	/* Array of completions to keep track of each ongoing compression */
	struct eh_completion *completions;

	/* Pre-allocated destination pages and DMA mappings for compression */
	struct page **compr_pages;
	dma_addr_t *compr_dma;

#ifdef CONFIG_GOOGLE_EH_DCMD_STATUS_IN_MEMORY
	unsigned long decompr_status[EH_MAX_DCMD] ____cacheline_aligned;
	dma_addr_t decompr_status_dma;
#endif
	/* Per-CPU bounce pages for unaligned/non-linear decompression input */
	struct page * __percpu *bounce_pages;

	unsigned long rd_dma_attrs;
	unsigned long wr_dma_attrs;
	unsigned long coh_dma_attrs;
	struct swait_queue_head cirq_wq;
	bool sync_comp_irq;
	int comp_irq;

	/*
	 * Set once eh_of_remove() has torn the hardware down. eh_create() and
	 * eh_destroy() must not hand out or re-publish a device whose buffers
	 * have been released.
	 */
	bool removed;

	/*
	 * Set while suspended or during eh_destroy() drain so new submissions
	 * are refused cleanly while in-flight work drains to zero.
	 */
	bool suspended;
	bool destroying;

	/* parent device */
	struct device *dev;

	/* EH clock */
	struct clk *clk;

	int error_irq;

	/*
	 * no interrupts, need to use a polling
	 * We use the polling for the HW validation testing .
	 */
#define EH_POLL_DELAY_MS 500

	unsigned short quirks;

	struct task_struct *comp_thread;
	wait_queue_head_t comp_wq;
	atomic_t nr_request;

	eh_cb_fn comp_callback;

	/*
	 * Every request the device has accepted and not yet fully completed:
	 * hardware ring + software FIFO + the in-callback window.
	 *
	 * nr_request covers only the ring, so it cannot answer "is the device
	 * idle" on its own. A request parked in the software FIFO in
	 * particular was invisible to eh_suspend() entirely, which is what let
	 * the clock be gated with work still outstanding and stranded the
	 * submitter's BIO reference forever.
	 *
	 * Incremented before the request becomes visible to the drain
	 * decision, and decremented only after the completion callback has
	 * released the BIO, so a non-zero value always means there is work
	 * that must not be abandoned.
	 *
	 * Also covers every synchronous decompression, from the admission test
	 * in eh_decompress_page() until its last status read. A decompression
	 * has no deferred completion and no drain callback, so the count is
	 * the only thing that keeps it out of eh_suspend()'s clock gate.
	 */
	atomic_t nr_inflight;
	wait_queue_head_t idle_wq;

	/*
	 * Called by eh_suspend() to flush requests the upper layer is still
	 * holding. Required because cookies batched on a block plug are
	 * released only when the owning task unplugs, and a task the freezer
	 * has already stopped will never unplug.
	 */
	eh_drain_fn drain_cb;
	void *drain_priv;

	/* keep pending request */
	struct eh_sw_fifo sw_fifo;
#ifdef CONFIG_SOC_ZUMA
	int ip_index;
#endif

	struct pm_qos_request pm_qos_req;
};
#endif
