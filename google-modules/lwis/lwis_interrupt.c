// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS Interrupt Handler
 *
 * Copyright (c) 2018 Google, LLC
 */

#define pr_fmt(fmt) KBUILD_MODNAME "-int: " fmt

#include "lwis_interrupt.h"

#include <linux/kernel.h>
#include <linux/rculist.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>

#include "lwis_device.h"
#include "lwis_device_ioreg.h"
#include "lwis_event.h"
#include "lwis_platform.h"
#include "lwis_transaction.h"
#include "lwis_util.h"
#include "lwis_debug.h"

struct lwis_single_event_info {
	/* Event ID of the event we can emit */
	int64_t event_id;
	/* Bit # in the status/reset/mask registers */
	int int_reg_bit;
	/* If critical, print during ISR */
	bool is_critical;
	/* Reference to the device event state */
	struct lwis_device_event_state *state;
	/* Node in the lwis_interrupt->event_infos hash table */
	struct hlist_node node;
	/* Node in the lwis_interrupt->enabled_event_infos list */
	struct list_head node_enabled;
};

static irqreturn_t lwis_interrupt_regular_isr(int irq_number, void *data);
static irqreturn_t lwis_interrupt_aggregate_isr(int irq_number, void *data);
static irqreturn_t lwis_interrupt_gpios_event_isr(int irq_number, void *data);

static void combine_mask_value(struct lwis_interrupt *irq, int int_reg_bit, bool is_set)
{
	if (int_reg_bit < 0 || int_reg_bit >= 64) {
		pr_err("Invalid IRQ register bit %d\n", int_reg_bit);
		return;
	}

	if (is_set) {
		irq->mask_set_bits |= BIT_ULL(int_reg_bit);
		irq->mask_clear_bits &= ~BIT_ULL(int_reg_bit);
	} else {
		irq->mask_clear_bits |= BIT_ULL(int_reg_bit);
		irq->mask_set_bits &= ~BIT_ULL(int_reg_bit);
	}
}

struct lwis_interrupt_list *lwis_interrupt_list_alloc(struct lwis_device *lwis_dev, int count)
{
	struct lwis_interrupt_list *list;

	/* No need to allocate if count is invalid */
	if (count <= 0)
		return ERR_PTR(-EINVAL);

	list = kzalloc_obj(*list, GFP_KERNEL);
	if (!list)
		return ERR_PTR(-ENOMEM);

	list->irq = kcalloc(count, sizeof(*list->irq), GFP_KERNEL);
	if (!list->irq) {
		kfree(list);
		return ERR_PTR(-ENOMEM);
	}

	list->count = count;
	list->lwis_dev = lwis_dev;

	for (int i = 0; i < count; i++) {
		spin_lock_init(&list->irq[i].lock);
		hash_init(list->irq[i].event_infos);
		INIT_LIST_HEAD(&list->irq[i].enabled_event_infos);
		INIT_LIST_HEAD(&list->irq[i].leaf_nodes);
	}

	return list;
}

static void lwis_interrupt_free_events(struct lwis_interrupt *irq)
{
	struct lwis_single_event_info *event;
	struct hlist_node *tmp;
	int bkt;

	if (!irq)
		return;

	hash_for_each_safe(irq->event_infos, bkt, tmp, event, node) {
		list_del_init(&event->node_enabled);
		hash_del(&event->node);
		kfree(event);
	}
}

void lwis_interrupt_free_leaves(struct lwis_interrupt *irq)
{
	struct lwis_interrupt_leaf_node *leaf_node;
	struct list_head *it_leaf, *it_tmp;

	if (!irq || irq->irq_type != AGGREGATE_INTERRUPT || list_empty(&irq->leaf_nodes)) {
		// Nothing to clean
		return;
	}

	list_for_each_safe(it_leaf, it_tmp, &irq->leaf_nodes) {
		leaf_node = list_entry(it_leaf, struct lwis_interrupt_leaf_node, node);
		list_del(&leaf_node->node);
		kfree(leaf_node->leaf_irq_indexes);
		kfree(leaf_node);
	}
}

void lwis_interrupt_list_free(struct lwis_interrupt_list *list)
{
	int i;
	unsigned long flags;

	if (!list)
		return;

	if (!list->irq) {
		kfree(list);
		return;
	}

	for (i = 0; i < list->count; ++i) {
		/*
		 * Free the Linux IRQ outside irq->lock because free_irq() waits
		 * for any in-flight ISR on synchronize_irq(), which takes the
		 * same lock.
		 */
		if (list->irq[i].irq_registered) {
			irq_set_affinity_and_hint(list->irq[i].irq, NULL);
			free_irq(list->irq[i].irq, &list->irq[i]);
			list->irq[i].irq_registered = false;
			list->irq[i].irq = 0;
		}
		spin_lock_irqsave(&list->irq[i].lock, flags);
		lwis_interrupt_free_leaves(&list->irq[i]);
		lwis_interrupt_free_events(&list->irq[i]);
		spin_unlock_irqrestore(&list->irq[i].lock, flags);
	}
	kfree(list->irq);
	kfree(list);
}

int lwis_interrupt_init(struct lwis_interrupt_list *list, int index, char *name)
{
	if (!list || index < 0 || index >= list->count)
		return -EINVAL;

	strscpy(list->irq[index].name, name, IRQ_FULL_NAME_LENGTH);
	snprintf(list->irq[index].full_name, IRQ_FULL_NAME_LENGTH, "lwis-%s:%s",
		 list->lwis_dev->name, name);
	list->irq[index].has_events = false;
	list->irq[index].lwis_dev = list->lwis_dev;
	return 0;
}

int lwis_interrupt_get(struct lwis_interrupt_list *list, int index,
		       struct platform_device *plat_dev)
{
	int irq;
	int ret = 0;
	unsigned long flags;
	irq_handler_t handler;

	if (!list || index < 0 || index >= list->count)
		return -EINVAL;

	if (list->irq[index].irq_type == AGGREGATE_INTERRUPT)
		handler = lwis_interrupt_aggregate_isr;
	else if (list->irq[index].irq_type == REGULAR_INTERRUPT)
		handler = lwis_interrupt_regular_isr;
	else
		return -EINVAL;

	irq = platform_get_irq(plat_dev, index);
	if (irq <= 0) {
		pr_err("Error retrieving interrupt %s at %d\n", list->irq[index].full_name, index);
		return -EINVAL;
	}

	spin_lock_irqsave(&list->irq[index].lock, flags);
	list->irq[index].irq = irq;
	list->irq[index].has_mask_update = false;
	list->irq[index].mask_set_bits = 0;
	list->irq[index].mask_clear_bits = 0;
	spin_unlock_irqrestore(&list->irq[index].lock, flags);

	ret = request_irq(irq, handler, IRQF_SHARED, list->irq[index].full_name, &list->irq[index]);
	if (ret) {
		dev_err(list->lwis_dev->dev, "Failed to request IRQ %d\n", irq);
		spin_lock_irqsave(&list->irq[index].lock, flags);
		list->irq[index].irq = 0;
		spin_unlock_irqrestore(&list->irq[index].lock, flags);
		return ret;
	}
	list->irq[index].irq_registered = true;

	if (lwis_plaform_set_default_irq_affinity(irq) != 0) {
		dev_warn(list->lwis_dev->dev, "Interrupt %s cannot set affinity.\n",
			 list->irq[index].full_name);
	}

	return 0;
}

int lwis_interrupt_get_gpio_irq(struct lwis_interrupt_list *list, int index, char *name,
				int gpio_irq, int32_t irq_gpios_types)
{
	int ret = 0;

	if (!list || index < 0 || index >= list->count || gpio_irq <= 0)
		return -EINVAL;

	list->irq[index].irq = gpio_irq;
	strscpy(list->irq[index].name, name, IRQ_FULL_NAME_LENGTH);
	snprintf(list->irq[index].full_name, IRQ_FULL_NAME_LENGTH, "lwis-%s:%s",
		 list->lwis_dev->name, name);
	list->irq[index].has_events = false;
	list->irq[index].lwis_dev = list->lwis_dev;
	list->irq[index].irq_gpios_types = irq_gpios_types;
	list->irq[index].irq_type = GPIO_HW_INTERRUPT;

	ret = request_irq(gpio_irq, lwis_interrupt_gpios_event_isr,
			  list->irq[index].irq_gpios_types, list->irq[index].full_name,
			  &list->irq[index]);
	if (ret) {
		dev_err(list->lwis_dev->dev, "Failed to request GPIO IRQ\n");
		list->irq[index].irq = 0;
		return ret;
	}
	list->irq[index].irq_registered = true;

	if (lwis_plaform_set_default_irq_affinity(list->irq[index].irq) != 0) {
		dev_warn(list->lwis_dev->dev, "Interrupt %s cannot set affinity.\n",
			 list->irq[index].full_name);
	}

	return 0;
}

static struct lwis_single_event_info *
interrupt_get_single_event_info_locked(struct lwis_interrupt *irq, int64_t event_id)
{
	/* Our hash iterator */
	struct lwis_single_event_info *p;

	if (!irq) {
		pr_err("irq is NULL.\n");
		return NULL;
	}

	/* Iterate through the hash bucket for this event_id */
	hash_for_each_possible(irq->event_infos, p, node, event_id) {
		/* If it's indeed the right one, return it */
		if (p->event_id == event_id)
			return p;
	}
	return NULL;
}

static int interrupt_set_mask(struct lwis_interrupt *irq, int int_reg_bit, bool is_set)
{
	int ret = 0;
	uint64_t mask_value = 0;

	if (!irq) {
		pr_err("irq is NULL.\n");
		return -EINVAL;
	}

	if (int_reg_bit < 0 || int_reg_bit >= 64) {
		pr_err("Invalid IRQ register bit %d\n", int_reg_bit);
		return -EINVAL;
	}

	/* Read the mask register */
	ret = lwis_device_single_register_read(irq->lwis_dev, irq->irq_reg_bid, irq->irq_mask_reg,
					       &mask_value, irq->irq_reg_access_size);
	if (ret) {
		pr_err("Failed to read IRQ mask register: %d\n", ret);
		return ret;
	}

	/* Unmask the interrupt */
	if (is_set)
		mask_value |= (1ULL << int_reg_bit);
	else
		mask_value &= ~(1ULL << int_reg_bit);

	/* Write the mask register */
	ret = lwis_device_single_register_write(irq->lwis_dev, irq->irq_reg_bid, irq->irq_mask_reg,
						mask_value, irq->irq_reg_access_size);
	if (ret) {
		pr_err("Failed to write IRQ mask register: %d\n", ret);
		return ret;
	}

	return ret;
}

static inline uint64_t irq_read_iomem(void __iomem *addr, int access_size)
{
	switch (access_size) {
	case 8:
		return readb_relaxed(addr);
	case 16:
		return readw_relaxed(addr);
	case 32:
		return readl_relaxed(addr);
	case 64:
		return readq_relaxed(addr);
	default:
		return 0;
	}
}

static inline void irq_write_iomem(void __iomem *addr, uint64_t val, int access_size)
{
	switch (access_size) {
	case 8:
		writeb_relaxed((u8)val, addr);
		break;
	case 16:
		writew_relaxed((u16)val, addr);
		break;
	case 32:
		writel_relaxed((u32)val, addr);
		break;
	case 64:
		writeq_relaxed(val, addr);
		break;
	default:
		break;
	}
}

void lwis_interrupt_resolve_iomem(struct lwis_interrupt_list *list)
{
	struct lwis_ioreg_device *ioreg_dev;
	int i;

	if (!list || !list->lwis_dev || list->lwis_dev->type != DEVICE_TYPE_IOREG)
		return;

	ioreg_dev = container_of(list->lwis_dev, struct lwis_ioreg_device, base_dev);

	for (i = 0; i < list->count; i++) {
		struct lwis_interrupt *irq = &list->irq[i];
		struct lwis_ioreg *block;
		int acc = irq->irq_reg_access_size;
		int acc_bytes;

		if (irq->irq_type == GPIO_HW_INTERRUPT || irq->irq_type == FAKEEVENT_INTERRUPT)
			continue;
		if (acc != ioreg_dev->base_dev.native_value_bitwidth)
			continue;
		if (acc != 8 && acc != 16 && acc != 32 && acc != 64)
			continue;
		if (irq->irq_reg_bid < 0 || irq->irq_reg_bid >= ioreg_dev->reg_list.count)
			continue;

		block = &ioreg_dev->reg_list.block[irq->irq_reg_bid];
		if (!block->base || block->size <= 0)
			continue;

		acc_bytes = acc / 8;
		if (irq->irq_src_reg < 0 || irq->irq_src_reg + acc_bytes > block->size)
			continue;
		if (irq->irq_reset_reg &&
		    (irq->irq_reset_reg < 0 || irq->irq_reset_reg + acc_bytes > block->size))
			continue;
		if (irq->irq_mask_reg &&
		    (irq->irq_mask_reg < 0 || irq->irq_mask_reg + acc_bytes > block->size))
			continue;
		if (irq->irq_overflow_reg &&
		    (irq->irq_overflow_reg < 0 || irq->irq_overflow_reg + acc_bytes > block->size))
			continue;

		irq->src_addr = block->base + irq->irq_src_reg;
		irq->reset_addr = irq->irq_reset_reg ? block->base + irq->irq_reset_reg : NULL;
		irq->mask_addr = irq->irq_mask_reg ? block->base + irq->irq_mask_reg : NULL;
		irq->overflow_addr =
			irq->irq_overflow_reg ? block->base + irq->irq_overflow_reg : NULL;
	}
}

static int interrupt_read_and_clear_src_reg(struct lwis_interrupt *irq, uint64_t *source_value,
					    uint64_t *overflow_value)
{
	int ret;
	u64 perf_start = lwis_perf_now();

	if (likely(irq->src_addr)) {
		*source_value = irq_read_iomem(irq->src_addr, irq->irq_reg_access_size);
		dma_rmb();
		if (*source_value == 0) {
			lwis_perf_inc(LWIS_PERF_CNT_IRQ_ZERO_SRC);
			lwis_perf_record_lat(LWIS_PERF_LAT_IRQ_MMIO, lwis_perf_now() - perf_start);
			return 0;
		}
		if (irq->reset_addr) {
			irq_write_iomem(irq->reset_addr, *source_value, irq->irq_reg_access_size);
			dma_wmb();
		}
		if (irq->overflow_addr) {
			*overflow_value =
				irq_read_iomem(irq->overflow_addr, irq->irq_reg_access_size);
			dma_rmb();
			if (unlikely(*overflow_value != 0)) {
				irq_write_iomem(irq->overflow_addr, *overflow_value,
						irq->irq_reg_access_size);
				dma_wmb();
			}
		}
		lwis_perf_record_lat(LWIS_PERF_LAT_IRQ_MMIO, lwis_perf_now() - perf_start);
		return 0;
	}

	/* Read IRQ status register */
	ret = lwis_device_single_register_read(irq->lwis_dev, irq->irq_reg_bid, irq->irq_src_reg,
					       source_value, irq->irq_reg_access_size);
	if (ret) {
		dev_err(irq->lwis_dev->dev, "%s: Failed to read IRQ status register: %d\n",
			irq->name, ret);
		return ret;
	}

	if (*source_value == 0) {
		lwis_perf_inc(LWIS_PERF_CNT_IRQ_ZERO_SRC);
		lwis_perf_record_lat(LWIS_PERF_LAT_IRQ_MMIO, lwis_perf_now() - perf_start);
		return 0;
	}

	if (irq->irq_reset_reg) {
		/* Write back to the reset register */
		ret = lwis_device_single_register_write(irq->lwis_dev, irq->irq_reg_bid,
							irq->irq_reset_reg, *source_value,
							irq->irq_reg_access_size);
		if (ret) {
			dev_err(irq->lwis_dev->dev, "%s: Failed to write IRQ reset register: %d\n",
				irq->name, ret);
			return ret;
		}
	}

	if (irq->irq_overflow_reg) {
		/* Read the overflow register */
		ret = lwis_device_single_register_read(irq->lwis_dev, irq->irq_reg_bid,
						       irq->irq_overflow_reg, overflow_value,
						       irq->irq_reg_access_size);
		if (ret) {
			dev_err(irq->lwis_dev->dev,
				"%s: Failed to read IRQ overflow register: %d\n", irq->name, ret);
			return ret;
		}

		/* Overflow is triggered */
		if (*overflow_value != 0) {
			/* Write back to the overflow register */
			ret = lwis_device_single_register_write(irq->lwis_dev, irq->irq_reg_bid,
								irq->irq_overflow_reg,
								*overflow_value,
								irq->irq_reg_access_size);
			if (ret) {
				dev_err(irq->lwis_dev->dev,
					"%s: Failed to write IRQ overflow register: %d\n",
					irq->name, ret);
				return ret;
			}
		}
	}

	lwis_perf_record_lat(LWIS_PERF_LAT_IRQ_MMIO, lwis_perf_now() - perf_start);
	return 0;
}

#define LWIS_IRQ_EVENT_SNAPSHOT_MAX 64

struct lwis_irq_event_snapshot {
	int64_t event_id;
	u8 int_reg_bit;
	bool is_critical;
	bool overflow;
};

static void interrupt_disable_once_bit(struct lwis_interrupt *irq,
				       struct lwis_single_event_info *event, unsigned int bit)
{
	unsigned long flags;

	if (irq->irq_type == GPIO_HW_INTERRUPT || !irq->irq_mask_reg)
		return;

	dev_info_ratelimited(irq->lwis_dev->dev, "IRQ(%s) event(0x%llx) enabled once\n",
			     irq->name, event->event_id);
	spin_lock_irqsave(&irq->lock, flags);
	/* Respect mask_toggled: toggled hardware disables when mask bit is 1. */
	interrupt_set_mask(irq, bit, irq->mask_toggled);
	WRITE_ONCE(irq->enabled_mask, irq->enabled_mask & ~BIT_ULL(bit));
	WRITE_ONCE(irq->enable_once_mask, irq->enable_once_mask & ~BIT_ULL(bit));
	irq->enable_once_cnt[bit] = 0;
	if (!list_empty(&event->node_enabled))
		list_del_init(&event->node_enabled);
	spin_unlock_irqrestore(&irq->lock, flags);
}

static void interrupt_emit_events(struct lwis_interrupt *irq, uint64_t source_value,
				  uint64_t overflow_value)
{
	uint64_t reset_value = 0;
#ifdef LWIS_INTERRUPT_DEBUG
	uint64_t mask_value;
#endif

	if (likely(!irq->has_shared_bits)) {
		unsigned long pending = (unsigned long)(source_value &
							READ_ONCE(irq->enabled_mask));
		unsigned long en_once = (unsigned long)READ_ONCE(irq->enable_once_mask);
		unsigned int bit;

		for_each_set_bit(bit, &pending, 64) {
			struct lwis_single_event_info *event = irq->bit_events[bit];

			if (unlikely(!event))
				continue;

			reset_value |= BIT_ULL(bit);
			lwis_device_event_emit(irq->lwis_dev, event->event_id, NULL, 0);
			if (unlikely((overflow_value >> bit) & 0x1)) {
				lwis_device_event_emit(
					irq->lwis_dev,
					event->event_id | LWIS_OVERFLOW_IRQ_EVENT_FLAG, NULL, 0);
			}
			if (unlikely(event->is_critical)) {
				dev_err_ratelimited(irq->lwis_dev->dev,
						    "Caught critical IRQ(%s) event(0x%llx)\n",
						    irq->name, event->event_id);
			}
			if (unlikely(en_once & BIT_ULL(bit)))
				interrupt_disable_once_bit(irq, event, bit);
		}
	} else {
		struct lwis_irq_event_snapshot snapshots[LWIS_IRQ_EVENT_SNAPSHOT_MAX];
		struct lwis_single_event_info *event;
		struct list_head *p;
		unsigned long flags;
		unsigned long en_once = (unsigned long)READ_ONCE(irq->enable_once_mask);
		size_t count = 0;
		size_t i;

		spin_lock_irqsave(&irq->lock, flags);
		list_for_each(p, &irq->enabled_event_infos) {
			event = list_entry(p, struct lwis_single_event_info, node_enabled);

			if (event->int_reg_bit < 0 || event->int_reg_bit >= 64)
				continue;

			if ((source_value >> event->int_reg_bit) & 0x1) {
				if (count >= ARRAY_SIZE(snapshots)) {
					dev_warn_ratelimited(irq->lwis_dev->dev,
							     "IRQ(%s) snapshot limit reached\n",
							     irq->name);
					break;
				}
				snapshots[count].event_id = event->event_id;
				snapshots[count].int_reg_bit = event->int_reg_bit;
				snapshots[count].is_critical = event->is_critical;
				snapshots[count].overflow =
					(overflow_value >> event->int_reg_bit) & 0x1;
				count++;
				reset_value |= (1ULL << event->int_reg_bit);
			}
			if (source_value == reset_value)
				break;
		}
		spin_unlock_irqrestore(&irq->lock, flags);

		for (i = 0; i < count; ++i) {
			lwis_device_event_emit(irq->lwis_dev, snapshots[i].event_id, NULL, 0);
			if (snapshots[i].overflow) {
				lwis_device_event_emit(
					irq->lwis_dev,
					snapshots[i].event_id | LWIS_OVERFLOW_IRQ_EVENT_FLAG,
					NULL, 0);
			}
			if (snapshots[i].is_critical) {
				dev_err_ratelimited(irq->lwis_dev->dev,
						    "Caught critical IRQ(%s) event(0x%llx)\n",
						    irq->name, snapshots[i].event_id);
			}
			if (unlikely(en_once & BIT_ULL(snapshots[i].int_reg_bit))) {
				spin_lock_irqsave(&irq->lock, flags);
				interrupt_set_mask(irq, snapshots[i].int_reg_bit,
						   irq->mask_toggled);
				WRITE_ONCE(irq->enable_once_mask,
					   irq->enable_once_mask &
						   ~BIT_ULL(snapshots[i].int_reg_bit));
				irq->enable_once_cnt[snapshots[i].int_reg_bit] = 0;
				spin_unlock_irqrestore(&irq->lock, flags);
			}
		}
	}

#ifdef LWIS_INTERRUPT_DEBUG
	/* Make sure the number of interrupts triggered matches the number of
	 * events processed
	 */
	if (source_value != reset_value) {
		lwis_device_single_register_read(irq->lwis_dev, irq->irq_reg_bid, irq->irq_mask_reg,
						 &mask_value, irq->irq_reg_access_size);

		/* This is to detect if there are extra bits set in the source
		 * than what we have enabled for (i.e. mask register)
		 * Currently these are set to debug logs as some hardware blocks might behave differently
		 * and trigger these, which would result in unintentional log spew in ISRs.
		 */
		if ((mask_value | source_value) != mask_value) {
			dev_dbg(irq->lwis_dev->dev,
				"%s: Spurious interrupt? mask 0x%llx src 0x%llx reset 0x%llx\n",
				irq->name, mask_value, source_value, reset_value);
		} else {
			dev_dbg(irq->lwis_dev->dev,
				"%s: Mismatched hw interrupt and LWIS event enable? mask 0x%llx src 0x%llx reset 0x%llx\n",
				irq->name, mask_value, source_value, reset_value);
		}
	}
#endif
}

static irqreturn_t lwis_interrupt_regular_isr(int irq_number, void *data)
{
	int ret;
	struct lwis_interrupt *irq = (struct lwis_interrupt *)data;
	uint64_t source_value = 0, overflow_value = 0;
	u64 perf_start = lwis_perf_now();

	ret = interrupt_read_and_clear_src_reg(irq, &source_value, &overflow_value);
	if (ret)
		goto error;

	/* Nothing is triggered, just return */
	if (source_value == 0)
		goto error;

	interrupt_emit_events(irq, source_value, overflow_value);
error:
	lwis_perf_record_lat(LWIS_PERF_LAT_IRQ, lwis_perf_now() - perf_start);
	return IRQ_HANDLED;
}

int lwis_fake_event_inject(void *data)
{
	struct lwis_interrupt *irq = (struct lwis_interrupt *)data;
	uint64_t source_value = 0x00000020ll, overflow_value = 0;

	interrupt_emit_events(irq, source_value, overflow_value);

	return irq->irq;
}

static int lwis_interrupt_handle_aggregation(struct lwis_interrupt *irq, uint64_t source_value)
{
	struct lwis_interrupt_leaf_node *leaf;
	struct lwis_interrupt *leaf_irq = NULL;
	int leaf_irq_index = 0;
	struct list_head *p;
	uint64_t reset_value = 0;
	struct lwis_device *lwis_dev = irq->lwis_dev;
	int i;

	list_for_each(p, &irq->leaf_nodes) {
		leaf = list_entry(p, struct lwis_interrupt_leaf_node, node);
		if (leaf->int_reg_bit >= 64)
			continue;
		/* Check if this leaf has signal */
		if ((source_value >> leaf->int_reg_bit) & 0x1) {
			for (i = 0; i < leaf->count; ++i) {
				unsigned long leaf_flags;
				bool has_enabled;

				leaf_irq_index = leaf->leaf_irq_indexes[i];
				if (leaf_irq_index < 0 || leaf_irq_index >= lwis_dev->irqs->count) {
					dev_err(lwis_dev->dev,
						"%s: Contain invalid leaf irq index: %d\n",
						irq->name, leaf_irq_index);
					return -EINVAL;
				}

				leaf_irq = &lwis_dev->irqs->irq[leaf_irq_index];
				if (leaf_irq->irq_type != LEAF_INTERRUPT) {
					dev_err(lwis_dev->dev,
						"%s: Contain leaf irq %s type is: %d, which is not LEAF\n",
						irq->name, leaf_irq->name, leaf_irq->irq_type);
					return -EINVAL;
				}

				/* Call the leaf-level handler if there's any event enabled */
				spin_lock_irqsave(&leaf_irq->lock, leaf_flags);
				has_enabled = !list_empty(&leaf_irq->enabled_event_infos);
				spin_unlock_irqrestore(&leaf_irq->lock, leaf_flags);
				if (has_enabled)
					lwis_interrupt_regular_isr(leaf_irq->irq, leaf_irq);
			}
			/* Clear this leaf */
			reset_value |= (1ULL << leaf->int_reg_bit);
		}

		/* All leaves are handled */
		if (source_value == reset_value)
			break;
	}
	return 0;
}

static irqreturn_t lwis_interrupt_aggregate_isr(int irq_number, void *data)
{
	int ret;
	struct lwis_interrupt *irq = (struct lwis_interrupt *)data;
	uint64_t source_value = 0, overflow_value = 0;

	ret = interrupt_read_and_clear_src_reg(irq, &source_value, &overflow_value);
	if (ret)
		goto error;

	/* Nothing is triggered, just return */
	if (source_value == 0)
		return IRQ_HANDLED;

	/* Handle leaf interrupt */
	ret = lwis_interrupt_handle_aggregation(irq, source_value);
	if (ret) {
		dev_warn(irq->lwis_dev->dev, "Aggregate IRQ(%s) fail to handle leaf nodes\n",
			 irq->name);
		goto error;
	}

	interrupt_emit_events(irq, source_value, overflow_value);
error:
	return IRQ_HANDLED;
}

static irqreturn_t lwis_interrupt_gpios_event_isr(int irq_number, void *data)
{
	int64_t event_ids[LWIS_IRQ_EVENT_SNAPSHOT_MAX];
	unsigned long flags;
	struct lwis_interrupt *irq = (struct lwis_interrupt *)data;
	struct lwis_single_event_info *event;
	struct list_head *p;
	size_t count = 0;
	size_t i;

	spin_lock_irqsave(&irq->lock, flags);
	list_for_each(p, &irq->enabled_event_infos) {
		if (count >= ARRAY_SIZE(event_ids)) {
			dev_warn_ratelimited(irq->lwis_dev->dev,
					     "GPIO IRQ(%s) snapshot limit reached\n", irq->name);
			break;
		}
		event = list_entry(p, struct lwis_single_event_info, node_enabled);
		event_ids[count++] = event->event_id;
	}
	spin_unlock_irqrestore(&irq->lock, flags);

	for (i = 0; i < count; ++i)
		lwis_device_event_emit(irq->lwis_dev, event_ids[i], NULL, 0);

	return IRQ_HANDLED;
}

void lwis_interrupt_set_basic_info(struct lwis_interrupt_list *list, int index,
				   const char *irq_reg_space, int irq_reg_bid, int64_t irq_src_reg,
				   int64_t irq_reset_reg, int64_t irq_mask_reg,
				   int64_t irq_overflow_reg, bool mask_toggled,
				   int irq_reg_access_size, int32_t irq_type)
{
	unsigned long flags;

	if (!list || index < 0 || index >= list->count)
		return;

	/* Protect the structure */
	spin_lock_irqsave(&list->irq[index].lock, flags);
	/* Set the fields */
	list->irq[index].irq_reg_bid = irq_reg_bid;
	list->irq[index].irq_src_reg = irq_src_reg;
	list->irq[index].irq_reset_reg = irq_reset_reg;
	list->irq[index].irq_mask_reg = irq_mask_reg;
	list->irq[index].irq_overflow_reg = irq_overflow_reg;
	list->irq[index].mask_toggled = mask_toggled;
	list->irq[index].irq_reg_access_size = irq_reg_access_size;
	list->irq[index].irq_type = irq_type;
	spin_unlock_irqrestore(&list->irq[index].lock, flags);
}

int lwis_interrupt_set_event_info(struct lwis_interrupt_list *list, int index, int64_t *irq_events,
				  size_t irq_events_num, uint32_t *int_reg_bits,
				  size_t int_reg_bits_num, int64_t *critical_events,
				  size_t critical_events_num)
{
	int i, j;
	unsigned long flags;
	bool is_critical = false;

	if (!list || index < 0 || index >= list->count)
		return -EINVAL;

	if (int_reg_bits_num != irq_events_num) {
		pr_err("reg bits num != irq event num.\n");
		return -EINVAL;
	}

	/* Build the hash table of events we can emit */
	for (i = 0; i < irq_events_num; i++) {
		struct lwis_single_event_info *new_event = kzalloc_obj(*new_event, GFP_KERNEL);

		if (!new_event)
			return -ENOMEM;

		/* Check to see if this event is considered critical */
		is_critical = false;
		for (j = 0; j < critical_events_num; j++) {
			if (critical_events[j] == irq_events[i]) {
				is_critical = true;
				break;
			}
		}

		/* Fill the device id info in event id bit[47..32] */
		irq_events[i] |= (int64_t)(list->lwis_dev->id & 0xFFFF) << 32;
		/* Grab the device state outside of the spinlock */
		new_event->state =
			lwis_device_event_state_find_or_create(list->lwis_dev, irq_events[i]);
		if (IS_ERR_OR_NULL(new_event->state)) {
			int err = new_event->state ? PTR_ERR(new_event->state) : -ENOMEM;

			kfree(new_event);
			return err;
		}
		new_event->event_id = irq_events[i];
		new_event->int_reg_bit = int_reg_bits[i];
		new_event->is_critical = is_critical;
		INIT_LIST_HEAD(&new_event->node_enabled);

		spin_lock_irqsave(&list->irq[index].lock, flags);
		/* Check for duplicate events */
		if (interrupt_get_single_event_info_locked(&list->irq[index],
							   new_event->event_id) != NULL) {
			spin_unlock_irqrestore(&list->irq[index].lock, flags);
			dev_err(list->lwis_dev->dev, "Duplicate event_id: %llx for IRQ: %s\n",
				new_event->event_id, list->irq[index].name);
			kfree(new_event);
			return -EINVAL;
		}
		/* Let's add the new state object */
		hash_add(list->irq[index].event_infos, &new_event->node, new_event->event_id);
		if (new_event->int_reg_bit >= 0 && new_event->int_reg_bit < 64) {
			if (list->irq[index].bit_events[new_event->int_reg_bit])
				list->irq[index].has_shared_bits = true;
			else
				list->irq[index].bit_events[new_event->int_reg_bit] = new_event;
		} else {
			list->irq[index].has_shared_bits = true;
		}

		spin_unlock_irqrestore(&list->irq[index].lock, flags);
	}
	/* It might make more sense to make has_events atomic_t instead of
	 * locking a spinlock to write a boolean, but then we might have to deal
	 * with barriers, etc.
	 */
	spin_lock_irqsave(&list->irq[index].lock, flags);
	/* Set flag that we have events */
	list->irq[index].has_events = true;
	spin_unlock_irqrestore(&list->irq[index].lock, flags);

	return 0;
}

int lwis_interrupt_add_leaf(struct lwis_interrupt_list *list, int index, uint32_t int_reg_bit,
			    int count, int32_t *leaf_indexes)
{
	struct lwis_interrupt_leaf_node *new_leaf_node;
	unsigned long flags;

	if (!list || index < 0 || index >= list->count)
		return -EINVAL;

	new_leaf_node = kmalloc_obj(*new_leaf_node, GFP_KERNEL);
	if (!new_leaf_node)
		return -ENOMEM;

	new_leaf_node->int_reg_bit = int_reg_bit;
	new_leaf_node->count = count;
	new_leaf_node->leaf_irq_indexes = leaf_indexes;
	spin_lock_irqsave(&list->irq[index].lock, flags);
	list_add(&new_leaf_node->node, &list->irq[index].leaf_nodes);
	spin_unlock_irqrestore(&list->irq[index].lock, flags);
	return 0;
}

int lwis_interrupt_set_gpios_event_info(struct lwis_interrupt_list *list, int index,
					int64_t irq_event)
{
	unsigned long flags;
	struct lwis_single_event_info *new_event;

	if (!list || index < 0 || index >= list->count)
		return -EINVAL;

	/* Build the hash table of events we can emit */

	new_event = kzalloc_obj(*new_event, GFP_KERNEL);
	if (!new_event)
		return -ENOMEM;

	/* Fill the device id info in event id bit[47..32] */
	irq_event |= (int64_t)(list->lwis_dev->id & 0xFFFF) << 32;
	/* Grab the device state outside of the spinlock */
	new_event->state = lwis_device_event_state_find_or_create(list->lwis_dev, irq_event);
	if (IS_ERR_OR_NULL(new_event->state)) {
		int err = new_event->state ? PTR_ERR(new_event->state) : -ENOMEM;

		kfree(new_event);
		return err;
	}
	new_event->event_id = irq_event;
	INIT_LIST_HEAD(&new_event->node_enabled);

	spin_lock_irqsave(&list->irq[index].lock, flags);
	/* Check for duplicate events */
	if (interrupt_get_single_event_info_locked(&list->irq[index], new_event->event_id) !=
	    NULL) {
		spin_unlock_irqrestore(&list->irq[index].lock, flags);
		dev_err(list->lwis_dev->dev, "Duplicate event_id: %llx for IRQ: %s\n",
			new_event->event_id, list->irq[index].name);
		kfree(new_event);
		return -EINVAL;
	}
	/* Let's add the new state object */
	hash_add(list->irq[index].event_infos, &new_event->node, new_event->event_id);
	spin_unlock_irqrestore(&list->irq[index].lock, flags);

	/* It might make more sense to make has_events atomic_t instead of
	 * locking a spinlock to write a boolean, but then we might have to deal
	 * with barriers, etc.
	 */
	spin_lock_irqsave(&list->irq[index].lock, flags);
	/* Set flag that we have events */
	list->irq[index].has_events = true;
	spin_unlock_irqrestore(&list->irq[index].lock, flags);

	return 0;
}

static int interrupt_single_event_enable_locked(struct lwis_interrupt *irq,
						struct lwis_single_event_info *event, bool enabled)
{
	int ret = 0;
	bool is_set;

	if (!irq) {
		pr_err("irq is NULL.\n");
		return -EINVAL;
	}

	if (!event) {
		pr_err("event is NULL.\n");
		return -EINVAL;
	}

	if (enabled) {
		if (list_empty(&event->node_enabled))
			list_add_tail(&event->node_enabled, &irq->enabled_event_infos);
		if (event->int_reg_bit >= 0 && event->int_reg_bit < 64)
			WRITE_ONCE(irq->enabled_mask,
				   irq->enabled_mask | BIT_ULL(event->int_reg_bit));
	} else {
		if (!list_empty(&event->node_enabled))
			list_del_init(&event->node_enabled);
		if (event->int_reg_bit >= 0 && event->int_reg_bit < 64)
			WRITE_ONCE(irq->enabled_mask,
				   irq->enabled_mask & ~BIT_ULL(event->int_reg_bit));
	}

	/* If mask_toggled is set, reverse the enable/disable logic. */
	is_set = (!irq->mask_toggled) ? enabled : !enabled;
	/* GPIO HW interrupt doesn't support to set interrupt mask */
	if (irq->irq_type != GPIO_HW_INTERRUPT)
		combine_mask_value(irq, event->int_reg_bit, is_set);

	return ret;
}

int lwis_interrupt_write_combined_mask_value(struct lwis_interrupt_list *list)
{
	int index, ret = 0;
	unsigned long flags;
	uint64_t base_mask = 0;

	if (!list)
		return -EINVAL;

	for (index = 0; index < list->count; ++index) {
		if (!READ_ONCE(list->irq[index].has_mask_update))
			continue;
		spin_lock_irqsave(&list->irq[index].lock, flags);
		/* GPIO HW interrupt doesn't support to set interrupt mask */
		if (list->irq[index].irq_type != GPIO_HW_INTERRUPT &&
		    list->irq[index].has_mask_update) {
			int err = 0;

			/* Make sure all the interrupt vectors involved are read once first. */
			err = lwis_device_single_register_read(
				list->irq[index].lwis_dev, list->irq[index].irq_reg_bid,
				list->irq[index].irq_mask_reg, &base_mask,
				list->irq[index].irq_reg_access_size);
			if (err) {
				dev_err(list->lwis_dev->dev,
					"Failed to read IRQ mask register(0x%llx): %d\n",
					list->irq[index].irq_mask_reg, err);
				if (!ret)
					ret = err;
			} else {
				base_mask |= list->irq[index].mask_set_bits;
				base_mask &= ~list->irq[index].mask_clear_bits;

				/* Write the mask register */
				err = lwis_device_single_register_write(
					list->irq[index].lwis_dev, list->irq[index].irq_reg_bid,
					list->irq[index].irq_mask_reg, base_mask,
					list->irq[index].irq_reg_access_size);
				if (err) {
					dev_err(list->lwis_dev->dev,
						"Failed to write IRQ mask register(0x%llx): %d\n",
						list->irq[index].irq_mask_reg, err);
					if (!ret)
						ret = err;
				}
			}
			list->irq[index].mask_set_bits = 0;
			list->irq[index].mask_clear_bits = 0;
			WRITE_ONCE(list->irq[index].has_mask_update, false);
		}
		spin_unlock_irqrestore(&list->irq[index].lock, flags);
	}

	return ret;
}

void lwis_interrupt_event_set_enable_once(struct lwis_interrupt_list *list, int64_t event_id,
					  bool enable_once)
{
	int index;
	unsigned long flags;
	struct lwis_single_event_info *event;

	if (!list)
		return;

	for (index = 0; index < list->count; index++) {
		struct lwis_interrupt *irq = &list->irq[index];

		spin_lock_irqsave(&irq->lock, flags);
		event = interrupt_get_single_event_info_locked(irq, event_id);
		if (event && event->int_reg_bit >= 0 && event->int_reg_bit < 64) {
			unsigned int bit = event->int_reg_bit;

			if (enable_once) {
				if (irq->enable_once_cnt[bit]++ == 0)
					WRITE_ONCE(irq->enable_once_mask,
						   irq->enable_once_mask | BIT_ULL(bit));
			} else if (irq->enable_once_cnt[bit] > 0) {
				if (--irq->enable_once_cnt[bit] == 0)
					WRITE_ONCE(irq->enable_once_mask,
						   irq->enable_once_mask & ~BIT_ULL(bit));
			}
		}
		spin_unlock_irqrestore(&irq->lock, flags);
	}
}

int lwis_interrupt_event_enable(struct lwis_interrupt_list *list, int64_t event_id, bool enabled)
{
	int index, ret = -EINVAL;
	unsigned long flags;
	struct lwis_single_event_info *event;

	if (!list) {
		pr_err("Interrupt list is NULL.\n");
		return -EINVAL;
	}

	for (index = 0; index < list->count; index++) {
		spin_lock_irqsave(&list->irq[index].lock, flags);
		event = interrupt_get_single_event_info_locked(&list->irq[index], event_id);
		if (event) {
			WRITE_ONCE(list->irq[index].has_mask_update, true);
			ret = interrupt_single_event_enable_locked(&list->irq[index], event,
								   enabled);
		}
		spin_unlock_irqrestore(&list->irq[index].lock, flags);
	}
	return ret;
}

void lwis_interrupt_print(struct lwis_interrupt_list *list)
{
	for (int i = 0; i < list->count; ++i)
		pr_info("%s: irq: %s\n", __func__, list->irq[i].name);
}
