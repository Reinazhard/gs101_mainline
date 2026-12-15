// SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note
/*
 *
 * (C) COPYRIGHT 2011-2023 ARM Limited. All rights reserved.
 *
 * This program is free software and is provided to you under the terms of the
 * GNU General Public License version 2 as published by the Free Software
 * Foundation, and any use by you of this program is subject to the terms
 * of such GNU license.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, you can access it online at
 * http://www.gnu.org/licenses/gpl-2.0.html.
 *
 */

#include <linux/atomic.h>
#include <linux/list.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <mali_kbase_fence.h>
#include <mali_kbase.h>

#include <linux/version_compat_defs.h>

static struct kmem_cache *kbase_fence_cache;

int __init kbase_fence_cache_init(void)
{
	kbase_fence_cache = kmem_cache_create("kbase_dma_fence",
					      sizeof(struct dma_fence), 0,
					      SLAB_HWCACHE_ALIGN, NULL);
	return kbase_fence_cache ? 0 : -ENOMEM;
}

void kbase_fence_cache_exit(void)
{
	rcu_barrier();
	kmem_cache_destroy(kbase_fence_cache);
	kbase_fence_cache = NULL;
}

struct dma_fence *kbase_fence_out_new(struct kbase_jd_atom *katom)
{
	struct dma_fence *fence;

	WARN_ON(katom->dma_fence.fence);

	fence = kmem_cache_zalloc(kbase_fence_cache, GFP_KERNEL);
	if (!fence)
		return NULL;

	dma_fence_init(fence, &kbase_fence_ops, NULL, katom->dma_fence.context,
		       (u64)atomic_inc_return(&katom->dma_fence.seqno));

	katom->dma_fence.fence = fence;

	return fence;
}
