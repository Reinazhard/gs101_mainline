// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google LWIS Event Utilities
 *
 * Copyright (c) 2018 Google, LLC
 */

#define pr_fmt(fmt) KBUILD_MODNAME "-event: " fmt

#include <linux/kernel.h>
#include <linux/irqflags.h>
#include <linux/overflow.h>
#include <linux/preempt.h>
#include <linux/rculist.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>

#include "lwis_device.h"
#include "lwis_device_top.h"
#include "lwis_event.h"
#include "lwis_transaction.h"
#include "lwis_util.h"
#include "lwis_debug.h"

/* Maximum number of pending events in the event queues */
#define MAX_NUM_PENDING_EVENTS 2048

/* Maximum chained pending event iterations before aborting a cycle */
#define MAX_PENDING_EVENT_EMIT_ITERS 1024

/* Exposes the device id embedded in the event id */
#define EVENT_OWNER_DEVICE_ID(x) ((x >> LWIS_EVENT_ID_EVENT_CODE_LEN) & 0xFFFF)

static struct kmem_cache *lwis_event_entry_cache;

int lwis_event_caches_init(void)
{
	lwis_event_entry_cache = KMEM_CACHE(lwis_event_entry, 0);
	if (!lwis_event_entry_cache)
		return -ENOMEM;

	return 0;
}

void lwis_event_caches_destroy(void)
{
	kmem_cache_destroy(lwis_event_entry_cache);
	lwis_event_entry_cache = NULL;
}

static struct lwis_event_entry *event_entry_alloc(int64_t event_id, int64_t event_counter,
						  int64_t timestamp, const void *payload,
						  size_t payload_size, gfp_t gfp)
{
	struct lwis_event_entry *event;

	if (payload_size > 0 && !payload)
		return NULL;

	if (payload_size == 0) {
		event = kmem_cache_alloc(lwis_event_entry_cache, gfp);
		if (!event)
			return NULL;
		event->event_info.payload_buffer = NULL;
	} else {
		event = kmalloc(size_add(sizeof(*event), payload_size), gfp);
		if (!event)
			return NULL;
		event->event_info.payload_buffer = (void *)((uint8_t *)event + sizeof(*event));
		memcpy(event->event_info.payload_buffer, payload, payload_size);
	}

	event->event_info.event_id = event_id;
	event->event_info.event_counter = event_counter;
	event->event_info.timestamp_ns = timestamp;
	event->event_info.payload_size = payload_size;
	INIT_LIST_HEAD(&event->node);

	return event;
}

static void event_entry_free(struct lwis_event_entry *event)
{
	if (!event)
		return;

	if (event->event_info.payload_size == 0)
		kmem_cache_free(lwis_event_entry_cache, event);
	else
		kfree(event);
}

/*
 * client_event_state_find_locked: Looks through the provided client's
 * event state list and tries to find a lwis_client_event_state object with the
 * matching event_id. If not found, returns NULL
 *
 * Assumes: lwis_client->event_lock is locked
 * Alloc: No
 * Returns: client event state object, if found, NULL otherwise
 */
static struct lwis_client_event_state *
client_event_state_find_locked(struct lwis_client *lwis_client, int64_t event_id)
{
	/* Our hash iterator */
	struct lwis_client_event_state *p;
	int64_t new_event_id;

	new_event_id = (event_id & LWIS_OVERFLOW_IRQ_EVENT_FLAG) ?
			       (event_id ^ LWIS_OVERFLOW_IRQ_EVENT_FLAG) :
			       event_id;
	/* Iterate through the hash bucket for this event_id */
	hash_for_each_possible(lwis_client->event_states, p, node, new_event_id) {
		/* If it's indeed the right one, return it */
		if (p->event_control.event_id == new_event_id)
			return p;
	}

	return NULL;
}

/*
 * client_event_state_find: Looks through the provided client's
 * event state list and tries to find a lwis_client_event_state object with the
 * matching event_id. If not found, returns NULL
 *
 * Locks: lwis_client->event_lock
 * Alloc: No
 * Returns: client event state object, if found, NULL otherwise
 */
static struct lwis_client_event_state *client_event_state_find(struct lwis_client *lwis_client,
							       int64_t event_id)
{
	/* Our return value  */
	struct lwis_client_event_state *state;
	/* Flags for IRQ disable */
	unsigned long flags;

	/* Lock and disable to prevent event_states from changing */
	spin_lock_irqsave(&lwis_client->event_lock, flags);
	state = client_event_state_find_locked(lwis_client, event_id);
	/* Unlock and restore */
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	return state;
}

/*
 * lwis_client_event_state_find_or_create: Looks through the provided client's
 * event state list and tries to find a lwis_client_event_state object with the
 * matching event_id. If not found, creates the object with 0 flags and adds it
 * to the list
 *
 * Locks: lwis_client->event_lock
 * Alloc: Maybe
 * Returns: client event state object on success, errno on error
 */
struct lwis_client_event_state *
lwis_client_event_state_find_or_create(struct lwis_client *lwis_client, int64_t event_id)
{
	struct lwis_client_event_state *new_state;
	/* Flags for IRQ disable */
	unsigned long flags;

	/* Try to find a state first, if it already exists */
	struct lwis_client_event_state *state = client_event_state_find(lwis_client, event_id);

	/* If it doesn't, we'll have to create one */
	if (unlikely(state == NULL)) {
		gfp_t gfp = (!in_interrupt() && preemptible() && !irqs_disabled()) ? GFP_KERNEL :
										     GFP_ATOMIC;

		/* Allocate a new state object */
		new_state = kmalloc_obj(*new_state, gfp);
		/* Oh no, ENOMEM */
		if (!new_state)
			return ERR_PTR(-ENOMEM);

		/* Set the event_id and initialize flags to 0 which pretty much
		 * means everything is disabled. Overall it's expected that
		 * having no client event state entry is equivalent to having
		 * one with flags == 0
		 */
		new_state->event_control.event_id = event_id;
		new_state->event_control.flags = 0;

		/* Critical section for adding to the hash table */
		spin_lock_irqsave(&lwis_client->event_lock, flags);
		/* Let's avoid the race condition in case somebody else beat us
		 * here, and verify that this event_id is still not in the hash
		 * table.
		 */
		state = client_event_state_find_locked(lwis_client, event_id);
		/* Ok, it's not there */
		if (state == NULL) {
			/* Let's add the new state object */
			hash_add(lwis_client->event_states, &new_state->node, event_id);
			state = new_state;
		} else {
			/* Ok, we now suddenly have a valid state so we need to
			 * free the one we allocated, and pretend like nothing
			 * bad happened.
			 */
			kfree(new_state);
		}

		/* End critical section */
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
	}
	return state;
}
/*
 * device_event_state_find_locked: Looks through the provided device's
 * event state list and tries to find a lwis_device_event_state object with the
 * matching event_id. If not found, returns NULL
 *
 * Assumes: lwis_dev->lock is locked
 * Alloc: No
 * Returns: device event state object, if found, NULL otherwise
 */
static struct lwis_device_event_state *device_event_state_find_locked(struct lwis_device *lwis_dev,
								      int64_t event_id)
{
	/* Our hash iterator */
	struct lwis_device_event_state *p;
	int64_t new_event_id;

	new_event_id = (event_id & LWIS_OVERFLOW_IRQ_EVENT_FLAG) ?
			       (event_id ^ LWIS_OVERFLOW_IRQ_EVENT_FLAG) :
			       event_id;
	/* Iterate through the hash bucket for this event_id */
	hash_for_each_possible(lwis_dev->event_states, p, node, new_event_id) {
		/* If it's indeed the right one, return it */
		if (p->event_id == new_event_id)
			return p;
	}

	return NULL;
}

/*
 * save_device_event_state_to_history_locked: Saves the emitted events in a
 * history buffer for better debugability.
 *
 * Assumes: lwis_dev->lock is locked
 * Alloc : No
 * Returns: None
 */
static void save_device_event_state_to_history_locked(struct lwis_device *lwis_dev,
						      struct lwis_device_event_state *state,
						      int64_t timestamp)
{
	lwis_dev->debug_info.event_hist[lwis_dev->debug_info.cur_event_hist_idx].state = *state;
	lwis_dev->debug_info.event_hist[lwis_dev->debug_info.cur_event_hist_idx].timestamp =
		timestamp;
	lwis_dev->debug_info.cur_event_hist_idx++;
	if (lwis_dev->debug_info.cur_event_hist_idx >= EVENT_DEBUG_HISTORY_SIZE)
		lwis_dev->debug_info.cur_event_hist_idx = 0;
}

/*
 * lwis_device_event_state_find: Looks through the provided device's
 * event state list and tries to find a lwis_device_event_state object with the
 * matching event_id. If not found, returns NULL
 *
 * Locks: lwis_dev->lock
 * Alloc: No
 * Returns: device event state object, if found, NULL otherwise
 */
struct lwis_device_event_state *lwis_device_event_state_find(struct lwis_device *lwis_dev,
							     int64_t event_id)
{
	/* Our return value  */
	struct lwis_device_event_state *state;
	/* Flags for IRQ disable */
	unsigned long flags;

	/* Lock and disable to prevent event_states from changing */
	spin_lock_irqsave(&lwis_dev->lock, flags);
	state = device_event_state_find_locked(lwis_dev, event_id);
	/* Unlock and restore */
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	return state;
}

int lwis_device_event_state_get_counter(struct lwis_device *lwis_dev, int64_t event_id,
					int64_t *counter)
{
	struct lwis_device_event_state *state;
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&lwis_dev->lock, flags);
	state = device_event_state_find_locked(lwis_dev, event_id);
	if (IS_ERR_OR_NULL(state))
		ret = -ENOENT;
	else
		*counter = state->event_counter;
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	return ret;
}

struct lwis_device_event_state *lwis_device_event_state_find_or_create(struct lwis_device *lwis_dev,
								       int64_t event_id)
{
	struct lwis_device_event_state *new_state;
	/* Flags for IRQ disable */
	unsigned long flags;
	struct lwis_device_event_state *state;

	if (unlikely(event_id == LWIS_EVENT_ID_NONE))
		return ERR_PTR(-EINVAL);

	/* Try to find a state first, if it already exists */
	state = lwis_device_event_state_find(lwis_dev, event_id);

	/* If it doesn't, we'll have to create one */
	if (unlikely(state == NULL)) {
		gfp_t gfp = (!in_interrupt() && preemptible() && !irqs_disabled()) ? GFP_KERNEL :
										     GFP_ATOMIC;

		/* Allocate a new state object */
		new_state = kmalloc_obj(*new_state, gfp);
		/* Oh no, ENOMEM */
		if (!new_state)
			return ERR_PTR(-ENOMEM);

		/* Set the event_id and initialize ref counter  to 0 which means
		 * off by default
		 */
		new_state->event_id = event_id;
		new_state->enable_counter = 0;
		new_state->event_counter = 0;
		new_state->has_subscriber = false;

		/* Critical section for adding to the hash table */
		spin_lock_irqsave(&lwis_dev->lock, flags);
		/* Let's avoid the race condition in case somebody else beat us
		 * here, and verify that this event_id is still not in the hash
		 * table.
		 */
		state = device_event_state_find_locked(lwis_dev, event_id);
		/* Ok, it's not there */
		if (state == NULL) {
			/* Let's add the new state object */
			hash_add(lwis_dev->event_states, &new_state->node, event_id);
			state = new_state;
		} else {
			/* Ok, we now suddenly have a valid state so we need to
			 * free the one we allocated, and pretend like nothing
			 * bad happened.
			 */
			kfree(new_state);
		}

		/* End critical section */
		spin_unlock_irqrestore(&lwis_dev->lock, flags);
	}
	return state;
}

static int client_event_subscribe(struct lwis_client *lwis_client, int64_t trigger_event_id)
{
	int ret = 0;
	struct lwis_device *lwis_dev = lwis_client->lwis_dev;
	struct lwis_device *trigger_device;
	struct lwis_top_device *top_dev;
	int trigger_device_id = EVENT_OWNER_DEVICE_ID(trigger_event_id);

	/* Check if top device probe failed */
	if (lwis_dev->top_dev == NULL) {
		dev_err(lwis_dev->dev, "Top device is null\n");
		return -EINVAL;
	}

	trigger_device = lwis_find_dev_by_id(trigger_device_id);
	if (!trigger_device) {
		dev_err(lwis_dev->dev, "Device id : %d doesn't match to any device\n",
			trigger_device_id);
		return -EINVAL;
	}

	/* Create event state to trigger/subscriber device
	 * Because of driver initialize in user space is sequential, it's
	 * possible that subscriber device subscribe an event before trigger
	 * device set it up
	 */
	if (IS_ERR_OR_NULL(lwis_device_event_state_find_or_create(lwis_dev, trigger_event_id)) ||
	    IS_ERR_OR_NULL(lwis_client_event_state_find_or_create(lwis_client, trigger_event_id)) ||
	    IS_ERR_OR_NULL(
		    lwis_device_event_state_find_or_create(trigger_device, trigger_event_id))) {
		dev_err(lwis_dev->dev,
			"Failed to add event id 0x%llx to trigger/subscriber device\n",
			trigger_event_id);

		return -EINVAL;
	}
	top_dev = container_of(lwis_dev->top_dev, struct lwis_top_device, base_dev);
	ret = top_dev->subscribe_ops.subscribe_event(lwis_dev->top_dev, trigger_event_id,
						     trigger_device->id, lwis_dev->id);
	if (ret < 0)
		dev_err(lwis_dev->dev, "Failed to subscribe event: 0x%llx\n", trigger_event_id);

	return ret;
}

static void client_event_queue_clear_by_id(struct lwis_client *lwis_client, int64_t event_id)
{
	struct list_head *it_event, *it_tmp;
	struct lwis_event_entry *event;
	unsigned long flags;

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	list_for_each_safe(it_event, it_tmp, &lwis_client->event_queue) {
		event = list_entry(it_event, struct lwis_event_entry, node);
		if (event->event_info.event_id == event_id) {
			list_del(&event->node);
			WRITE_ONCE(lwis_client->event_queue_size,
				   lwis_client->event_queue_size - 1);
			event_entry_free(event);
		}
	}
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);
}

static int client_event_unsubscribe(struct lwis_client *lwis_client, int64_t event_id)
{
	int ret = 0;
	struct lwis_device *lwis_dev = lwis_client->lwis_dev;
	struct lwis_device_event_state *event_state;
	struct lwis_top_device *top_dev;
	unsigned long flags;

	/* Check if top device probe failed */
	if (lwis_dev->top_dev == NULL) {
		dev_err(lwis_dev->dev, "Top device is null\n");
		return -EINVAL;
	}

	top_dev = container_of(lwis_dev->top_dev, struct lwis_top_device, base_dev);
	ret = top_dev->subscribe_ops.unsubscribe_event(lwis_dev->top_dev, event_id, lwis_dev->id);
	if (ret < 0)
		dev_err(lwis_dev->dev, "Failed to unsubscribe event: 0x%llx\n", event_id);

	/*
	 * Clear any pending events for this event ID from the queue. This is
	 * done after unsubscribing to prevent a race where a new event could
	 * be queued after clearing but before the unsubscription is complete.
	 */
	client_event_queue_clear_by_id(lwis_client, event_id);

	/* Reset event counter */
	spin_lock_irqsave(&lwis_dev->lock, flags);
	event_state = device_event_state_find_locked(lwis_dev, event_id);
	if (event_state)
		event_state->event_counter = 0;
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	return ret;
}

static int check_event_control_flags(struct lwis_client *lwis_client, int64_t event_id,
				     uint64_t old_flags, uint64_t new_flags)
{
	if (EVENT_OWNER_DEVICE_ID(event_id) == lwis_client->lwis_dev->id) {
		if (event_id & LWIS_HW_IRQ_EVENT_FLAG &&
		    (new_flags & LWIS_EVENT_CONTROL_FLAG_QUEUE_ENABLE) &&
		    !(new_flags & LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE) &&
		    !(new_flags & LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE_ONCE)) {
			dev_err(lwis_client->lwis_dev->dev,
				"QUEUE_ENABLE without IRQ_ENABLE is not allowed for HW event: 0x%llx\n",
				event_id);
			return -EINVAL;
		}
	} else {
		/* b/187758268 for fixing the hard LOCKUP when running LWIS cross-device tests. */
		if (lwis_client->lwis_dev->type == DEVICE_TYPE_TOP) {
			dev_err(lwis_client->lwis_dev->dev,
				"Disallow top device being the subscriber device\n");
			return -EPERM;
		}
	}
	return 0;
}

int lwis_client_event_control_set(struct lwis_client *lwis_client,
				  const struct lwis_event_control *control)
{
	int ret = 0;
	struct lwis_client_event_state *state;
	uint64_t old_flags;
	const uint64_t new_flags = control->flags;
	unsigned long flags;

	ret = check_event_control_flags(lwis_client, control->event_id, 0, new_flags);
	if (ret)
		return ret;

	/* Find, or create, a client event state object for this event_id */
	state = lwis_client_event_state_find_or_create(lwis_client, control->event_id);
	if (IS_ERR_OR_NULL(state)) {
		dev_err(lwis_client->lwis_dev->dev,
			"Failed to find or create new client event state\n");
		return -ENOMEM;
	}

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	/*
	 * Re-resolve the state under the lock.  The pointer returned by
	 * find_or_create() was unprotected the moment that call returned, and
	 * lwis_client_event_states_clear() unlinks and frees the object.
	 */
	state = client_event_state_find_locked(lwis_client, control->event_id);
	if (IS_ERR_OR_NULL(state)) {
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return -ENOENT;
	}
	old_flags = state->event_control.flags;
	if (old_flags == new_flags) {
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return 0;
	}
	state->event_control.flags = new_flags;
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	ret = lwis_device_event_flags_updated(lwis_client->lwis_dev, control->event_id, old_flags,
					      new_flags);
	if (ret) {
		dev_err(lwis_client->lwis_dev->dev, "Updating device flags failed: %d\n", ret);
		goto err_restore_flags;
	}

	if (EVENT_OWNER_DEVICE_ID(control->event_id) != lwis_client->lwis_dev->id) {
		if (new_flags != 0) {
			ret = client_event_subscribe(lwis_client, control->event_id);
			if (ret) {
				dev_err(lwis_client->lwis_dev->dev,
					"Subscribe event failed: %d\n", ret);
				lwis_device_event_flags_updated(lwis_client->lwis_dev,
								control->event_id, new_flags,
								old_flags);
				goto err_restore_flags;
			}
		} else {
			ret = client_event_unsubscribe(lwis_client, control->event_id);
			if (ret) {
				dev_err(lwis_client->lwis_dev->dev,
					"UnSubscribe event failed: %d\n", ret);
			}
		}
	}

	return ret;

err_restore_flags:
	spin_lock_irqsave(&lwis_client->event_lock, flags);
	state = client_event_state_find_locked(lwis_client, control->event_id);
	if (!IS_ERR_OR_NULL(state))
		state->event_control.flags = old_flags;
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);
	return ret;
}

int lwis_client_event_control_get(struct lwis_client *lwis_client, int64_t event_id,
				  struct lwis_event_control *control)
{
	struct lwis_client_event_state *state;
	unsigned long flags;

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	state = client_event_state_find_locked(lwis_client, event_id);
	control->flags = state ? state->event_control.flags : 0;
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	return 0;
}

static int event_queue_get_front(struct lwis_client *lwis_client, struct list_head *event_queue,
				 size_t *event_queue_size, bool should_remove_entry,
				 struct lwis_event_entry **event_out)
{
	/* Our client event object */
	struct lwis_event_entry *event;
	/* Flags for irqsave */
	unsigned long flags;

	/* Critical section while modifying event queue */
	spin_lock_irqsave(&lwis_client->event_lock, flags);
	if (list_empty(event_queue)) {
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return -ENOENT;
	}
	/* Get the front of the list */
	event = list_first_entry(event_queue, struct lwis_event_entry, node);
	if (should_remove_entry) {
		/* Delete from the queue */
		list_del(&event->node);
		WRITE_ONCE(*event_queue_size, *event_queue_size - 1);
	}
	if (event_out) {
		/* Copy it over */
		*event_out = event;
	} else if (should_remove_entry) {
		/* The caller did not request ownership of the event,
		 * and this is a "pop" operation, we can just free the
		 * event here.
		 */
		event_entry_free(event);
	}
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	return 0;
}

static void event_queue_clear(struct lwis_client *lwis_client, struct list_head *event_queue,
			      size_t *event_queue_size)
{
	struct list_head *it_event, *it_tmp;
	struct lwis_event_entry *event;
	unsigned long flags;

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	list_for_each_safe(it_event, it_tmp, event_queue) {
		event = list_entry(it_event, struct lwis_event_entry, node);
		list_del(&event->node);
		event_entry_free(event);
	}
	WRITE_ONCE(*event_queue_size, 0);
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);
}

int lwis_client_event_pop_front(struct lwis_client *lwis_client,
				struct lwis_event_entry **event_out)
{
	return event_queue_get_front(lwis_client, &lwis_client->event_queue,
				     &lwis_client->event_queue_size,
				     /*should_remove_entry=*/true, event_out);
}

int lwis_client_event_peek_front(struct lwis_client *lwis_client,
				 struct lwis_event_entry **event_out)
{
	return event_queue_get_front(lwis_client, &lwis_client->event_queue,
				     &lwis_client->event_queue_size,
				     /*should_remove_entry=*/false, event_out);
}

void lwis_client_event_queue_clear(struct lwis_client *lwis_client)
{
	event_queue_clear(lwis_client, &lwis_client->event_queue, &lwis_client->event_queue_size);
}

int lwis_client_error_event_pop_front(struct lwis_client *lwis_client,
				      struct lwis_event_entry **event_out)
{
	return event_queue_get_front(lwis_client, &lwis_client->error_event_queue,
				     &lwis_client->error_event_queue_size,
				     /*should_remove_entry=*/true, event_out);
}

int lwis_client_error_event_peek_front(struct lwis_client *lwis_client,
				       struct lwis_event_entry **event_out)
{
	return event_queue_get_front(lwis_client, &lwis_client->error_event_queue,
				     &lwis_client->error_event_queue_size,
				     /*should_remove_entry=*/false, event_out);
}

void lwis_client_error_event_queue_clear(struct lwis_client *lwis_client)
{
	event_queue_clear(lwis_client, &lwis_client->error_event_queue,
			  &lwis_client->error_event_queue_size);
}

int lwis_client_event_dequeue_one(struct lwis_client *lwis_client, size_t max_payload_size,
				  struct lwis_event_entry **event_out, size_t *needed_size)
{
	struct lwis_event_entry *event;
	struct list_head *queue;
	size_t *queue_size;
	unsigned long flags;

	if (!lwis_client || !event_out)
		return -EINVAL;

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	if (!list_empty(&lwis_client->error_event_queue)) {
		queue = &lwis_client->error_event_queue;
		queue_size = &lwis_client->error_event_queue_size;
	} else if (!list_empty(&lwis_client->event_queue)) {
		queue = &lwis_client->event_queue;
		queue_size = &lwis_client->event_queue_size;
	} else {
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return -ENOENT;
	}

	event = list_first_entry(queue, struct lwis_event_entry, node);
	if (event->event_info.payload_size > max_payload_size) {
		if (needed_size)
			*needed_size = event->event_info.payload_size;
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return -EAGAIN;
	}

	list_del(&event->node);
	WRITE_ONCE(*queue_size, *queue_size - 1);
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	*event_out = event;
	return 0;
}

void lwis_event_entry_free(struct lwis_event_entry *event)
{
	event_entry_free(event);
}

/*
 * client_emit_if_enabled: Checks QUEUE_ENABLE and enqueues the event under a
 * single event_lock acquisition. When allow_reuse is true and *reusable_event
 * is non-NULL, takes ownership of the already-allocated pending entry without
 * a second allocation or payload copy. Wakes readers only on the empty-to-
 * non-empty transition.
 */
static int client_emit_if_enabled(struct lwis_client *lwis_client, int64_t event_id,
				  int64_t event_counter, int64_t timestamp, const void *payload,
				  size_t payload_size, struct lwis_event_entry **reusable_event,
				  bool allow_reuse)
{
	struct lwis_client_event_state *client_event_state;
	struct lwis_event_entry *event;
	unsigned long flags;
	size_t prev_size;

	spin_lock_irqsave(&lwis_client->event_lock, flags);
	client_event_state = client_event_state_find_locked(lwis_client, event_id);
	if (IS_ERR_OR_NULL(client_event_state) ||
	    !(client_event_state->event_control.flags & LWIS_EVENT_CONTROL_FLAG_QUEUE_ENABLE)) {
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return 0;
	}

	if (unlikely(lwis_client->event_queue_size >= MAX_NUM_PENDING_EVENTS)) {
		struct lwis_event_entry *first_event =
			list_first_entry(&lwis_client->event_queue, struct lwis_event_entry, node);
		int64_t current_timestamp = lwis_get_time();
		int64_t timestamp_diff =
			ktime_sub(current_timestamp, first_event->event_info.timestamp_ns);

		dev_err_ratelimited(
			lwis_client->lwis_dev->dev,
			"First event in queue ID: 0x%llx, current timestamp %lld ns, diff: %lld ns\n",
			first_event->event_info.event_id, current_timestamp, timestamp_diff);
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		/* Send an error event to userspace to handle the overflow */
		lwis_device_error_event_emit(lwis_client->lwis_dev,
					     LWIS_ERROR_EVENT_ID_EVENT_QUEUE_OVERFLOW,
					     /*payload=*/NULL, /*payload_size=*/0);
		return -EOVERFLOW;
	}

	if (allow_reuse && reusable_event && *reusable_event) {
		event = *reusable_event;
		*reusable_event = NULL;
		event->event_info.event_id = event_id;
		event->event_info.event_counter = event_counter;
		event->event_info.timestamp_ns = timestamp;
		INIT_LIST_HEAD(&event->node);
	} else {
		event = event_entry_alloc(event_id, event_counter, timestamp, payload,
					  payload_size, GFP_ATOMIC);
		if (!event) {
			spin_unlock_irqrestore(&lwis_client->event_lock, flags);
			return -ENOMEM;
		}
	}

	prev_size = lwis_client->event_queue_size;
	list_add_tail(&event->node, &lwis_client->event_queue);
	WRITE_ONCE(lwis_client->event_queue_size, prev_size + 1);
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	if (prev_size == 0) {
		lwis_perf_inc(LWIS_PERF_CNT_EVT_WAKEUP_TOTAL);
		wake_up_interruptible(&lwis_client->event_wait_queue);
	}

	return 0;
}

static int client_error_event_push_back(struct lwis_client *lwis_client,
					struct lwis_event_entry *event)
{
	unsigned long flags;
	size_t prev_size;

	if (!event) {
		pr_err("NULL event provided\n");
		return -EINVAL;
	}

	spin_lock_irqsave(&lwis_client->event_lock, flags);

	if (lwis_client->error_event_queue_size >= MAX_NUM_PENDING_EVENTS) {
		dev_warn_ratelimited(
			lwis_client->lwis_dev->dev,
			"Failed to push to error event queue, exceeded size limit of %d\n",
			MAX_NUM_PENDING_EVENTS);
		spin_unlock_irqrestore(&lwis_client->event_lock, flags);
		return -EOVERFLOW;
	}

	prev_size = lwis_client->error_event_queue_size;
	list_add_tail(&event->node, &lwis_client->error_event_queue);
	WRITE_ONCE(lwis_client->error_event_queue_size, prev_size + 1);

	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	if (prev_size == 0)
		wake_up_interruptible(&lwis_client->event_wait_queue);

	return 0;
}

int lwis_client_event_states_clear(struct lwis_client *lwis_client)
{
	/* Our hash table iterator */
	struct lwis_client_event_state *state;
	/* Temporary vars for hash table traversal */
	struct hlist_node *n;
	int i;
	struct list_head *it_event, *it_tmp;
	/* Events to be cleared */
	struct list_head events_to_clear;
	/* Flags for irqsave */
	unsigned long flags;
	int ret;

	INIT_LIST_HEAD(&events_to_clear);
	/* Disable IRQs and lock the event lock */
	spin_lock_irqsave(&lwis_client->event_lock, flags);
	/* Iterate over the entire hash table */
	hash_for_each_safe(lwis_client->event_states, i, n, state, node) {
		/* Delete the node from the client's hash table */
		hash_del(&state->node);
		/* Add the node to to-clear events hash table */
		list_add_tail(&state->clearance_node, &events_to_clear);
	}
	/* Restore the lock */
	spin_unlock_irqrestore(&lwis_client->event_lock, flags);

	/* Clear the individual events */
	list_for_each_safe(it_event, it_tmp, &events_to_clear) {
		state = list_entry(it_event, struct lwis_client_event_state, clearance_node);
		list_del(&state->clearance_node);

		if (EVENT_OWNER_DEVICE_ID(state->event_control.event_id) !=
		    lwis_client->lwis_dev->id && state->event_control.flags) {
			client_event_unsubscribe(lwis_client, state->event_control.event_id);
		}

		/* Update the device state with zero flags */
		lwis_device_event_flags_updated(lwis_client->lwis_dev,
						state->event_control.event_id,
						state->event_control.flags, /*new_flags=*/0);
		/* Free the object */
		kfree(state);
	}

	if (lwis_client->lwis_dev->irqs) {
		ret = lwis_interrupt_write_combined_mask_value(lwis_client->lwis_dev->irqs);
		if (ret) {
			dev_err(lwis_client->lwis_dev->dev,
				"Failed to write combined mask value\n");
			return ret;
		}
	}

	return 0;
}

int lwis_device_event_states_clear(struct lwis_device *lwis_dev)
{
	struct lwis_device_event_state *state;
	struct hlist_node *n;
	int i;
	unsigned long flags;

	spin_lock_irqsave(&lwis_dev->lock, flags);
	hash_for_each_safe(lwis_dev->event_states, i, n, state, node) {
		hash_del(&state->node);
		kfree(state);
	}
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	return 0;
}

int lwis_device_event_flags_updated(struct lwis_device *lwis_dev, int64_t event_id,
				    uint64_t old_flags, uint64_t new_flags)
{
	struct lwis_device_event_state *state;
	int ret = 0;
	bool call_enable_cb = false, event_enabled = false;
	bool old_irq_enabled, new_irq_enabled;
	bool old_en_once, new_en_once;
	/* Flags for irqsave */
	unsigned long flags;
	/* Find our state */
	state = lwis_device_event_state_find_or_create(lwis_dev, event_id);
	/* Could not find or create one */
	if (IS_ERR_OR_NULL(state)) {
		dev_err(lwis_dev->dev, "Could not find or create device event state\n");
		return state ? PTR_ERR(state) : -ENOMEM;
	}

	old_irq_enabled = !!(old_flags & (LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE |
					  LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE_ONCE));
	new_irq_enabled = !!(new_flags & (LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE |
					  LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE_ONCE));
	old_en_once = !!(old_flags & LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE_ONCE);
	new_en_once = !!(new_flags & LWIS_EVENT_CONTROL_FLAG_IRQ_ENABLE_ONCE);

	/* Disable IRQs and lock the lock */
	spin_lock_irqsave(&lwis_dev->lock, flags);
	state = device_event_state_find_locked(lwis_dev, event_id);
	if (!state) {
		spin_unlock_irqrestore(&lwis_dev->lock, flags);
		return -ENOENT;
	}
	/* Are we turning on the event? */
	if (!old_irq_enabled && new_irq_enabled) {
		state->enable_counter++;
		event_enabled = true;
		call_enable_cb = (state->enable_counter == 1);
	} else if (old_irq_enabled && !new_irq_enabled) {
		if (state->enable_counter > 0) {
			state->enable_counter--;
			event_enabled = false;
			call_enable_cb = (state->enable_counter == 0);
		}
	}
	/* Restore the lock */
	spin_unlock_irqrestore(&lwis_dev->lock, flags);
	if (old_en_once != new_en_once && lwis_dev->irqs)
		lwis_interrupt_event_set_enable_once(lwis_dev->irqs, event_id, new_en_once);
	/* Handle event being enabled or disabled */
	if (call_enable_cb) {
		/* Call our handler dispatcher */
		ret = lwis_device_event_enable(lwis_dev, event_id, event_enabled);
		if (ret) {
			dev_err(lwis_dev->dev, "Failed to %s event: 0x%llx (err:%d)\n",
				event_enabled ? "enable" : "disable", event_id, ret);
			spin_lock_irqsave(&lwis_dev->lock, flags);
			state = device_event_state_find_locked(lwis_dev, event_id);
			if (state) {
				if (event_enabled && state->enable_counter > 0)
					state->enable_counter--;
				else if (!event_enabled)
					state->enable_counter++;
			}
			spin_unlock_irqrestore(&lwis_dev->lock, flags);
			return ret;
		}

		/* Reset hw event counter if hw event has been disabled */
		if (!event_enabled) {
			spin_lock_irqsave(&lwis_dev->lock, flags);
			state = device_event_state_find_locked(lwis_dev, event_id);
			if (state)
				state->event_counter = 0;
			spin_unlock_irqrestore(&lwis_dev->lock, flags);
		}
	}

	/* Reset sw event counter when it's going to disable */
	if ((event_id & LWIS_TRANSACTION_EVENT_FLAG ||
	     event_id & LWIS_TRANSACTION_FAILURE_EVENT_FLAG) &&
	    new_flags == 0) {
		spin_lock_irqsave(&lwis_dev->lock, flags);
		state = device_event_state_find_locked(lwis_dev, event_id);
		if (state)
			state->event_counter = 0;
		spin_unlock_irqrestore(&lwis_dev->lock, flags);
	}

	/* Check if our specialization cares about flags updates */
	if (lwis_dev->vops.event_flags_updated) {
		ret = lwis_dev->vops.event_flags_updated(lwis_dev, event_id, old_flags, new_flags);
		if (ret) {
			dev_err(lwis_dev->dev,
				"Failed updating flags:	%lld %llx -> %llx (err:%d)\n", event_id,
				old_flags, new_flags, ret);
		}
	}

	return ret;
}

int lwis_device_event_enable(struct lwis_device *lwis_dev, int64_t event_id, bool enabled)
{
	int ret = -EINVAL, err = 0;
	bool handled = false;
	/*
	 * The event_id includes 16 bits flags + 16 bits device id + 32 bits event code.
	 * For generic event, the flags will be 0. We do not care about the device id
	 * when we handle generic event. Use a mask here to filter out the device id.
	 */
	int64_t generic_event_id = event_id & 0xFFFF0000FFFFFFFFll;
	/* Generic events */
	if (generic_event_id < LWIS_EVENT_ID_START_OF_SPECIALIZED_RANGE) {
		ret = 0;
		handled = true;
		switch (generic_event_id) {
		case LWIS_EVENT_ID_HEARTBEAT: {
			if (enabled)
				mod_timer(&lwis_dev->heartbeat_timer, jiffies);
			else
				timer_delete(&lwis_dev->heartbeat_timer);
			break;
		}
		default: {
			/* We treat this as a real error because there really
			 * shouldn't be anything else handling generic events
			 */
			ret = err = -ENOENT;
			dev_err(lwis_dev->dev, "Unknown generic event: %lld\n", event_id);
		}
		};
		/* Non-transaction events */
	} else if ((event_id & LWIS_TRANSACTION_EVENT_FLAG) == 0) {
		if (lwis_dev->irqs) {
			ret = lwis_interrupt_event_enable(lwis_dev->irqs, event_id, enabled);
			if (ret == 0) {
				handled = true;
			} else if (ret != -EINVAL) {
				dev_err(lwis_dev->dev, "Failed to %s IRQ event: %lld (e:%d)\n",
					enabled ? "enable" : "disable", event_id, ret);
				err = ret;
			}
		}

		if (lwis_dev->irq_gpios_info.irq_list) {
			ret = lwis_interrupt_event_enable(lwis_dev->irq_gpios_info.irq_list,
							  event_id, enabled);
			if (ret == 0) {
				handled = true;
			} else if (ret != -EINVAL) {
				dev_err(lwis_dev->dev, "Failed to %s GPIO IRQ event: %lld (e:%d)\n",
					enabled ? "enable" : "disable", event_id, ret);
				err = ret;
			}
		}
	}
	/* Check if our specialization cares about event updates */
	if (!err && lwis_dev->vops.event_enable) {
		ret = lwis_dev->vops.event_enable(lwis_dev, event_id, enabled);
		if (ret == 0) {
			handled = true;
		} else if (ret != -EINVAL) {
			dev_err(lwis_dev->dev, "Failed to %s event: %lld (err:%d)\n",
				enabled ? "enable" : "disable", event_id, ret);
			err = ret;
		}
	}
	return err ? err : (handled ? 0 : ret);
}

static int device_event_emit_impl(struct lwis_device *lwis_dev, int64_t event_id, void *payload,
				  size_t payload_size, struct list_head *pending_events,
				  struct lwis_event_entry **reusable_event)
{
	struct lwis_device_event_state *device_event_state;
	struct lwis_client *lwis_client;
	struct lwis_top_device *top_dev;
	struct list_head *pos, *next;
	int64_t timestamp;
	int64_t event_counter;
	unsigned long flags;
	bool has_subscriber;
	bool payload_reusable;
	int err = 0;
	int ret;
	u64 perf_start = lwis_perf_now();

	/* Lock and disable to prevent event_states from changing */
	spin_lock_irqsave(&lwis_dev->lock, flags);

	device_event_state = device_event_state_find_locked(lwis_dev, event_id);
	if (IS_ERR_OR_NULL(device_event_state)) {
		dev_err(lwis_dev->dev, "Device event state not found 0x%llx\n", event_id);
		spin_unlock_irqrestore(&lwis_dev->lock, flags);
		return -EINVAL;
	}

	/* Increment the event counter */
	device_event_state->event_counter++;
	/* Save event counter to local variable */
	event_counter = device_event_state->event_counter;
	/* Latch timestamp */
	timestamp = ktime_to_ns(lwis_get_time());
	/* Saves this event to history buffer */
	save_device_event_state_to_history_locked(lwis_dev, device_event_state, timestamp);

	has_subscriber = device_event_state->has_subscriber;

	/* Unlock and restore device lock */
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	/* Emit event to subscriber via top device */
	if (has_subscriber && lwis_dev->top_dev) {
		top_dev = container_of(lwis_dev->top_dev, struct lwis_top_device, base_dev);
		top_dev->subscribe_ops.notify_event_subscriber(lwis_dev->top_dev, event_id,
							       event_counter, timestamp);
	}

	/* Run internal handler if any */
	if (lwis_dev->vops.event_emitted) {
		ret = lwis_dev->vops.event_emitted(lwis_dev, event_id, &payload, &payload_size);
		if (ret)
			dev_warn(lwis_dev->dev, "Warning: vops.event_emitted returned %d\n", ret);
	}

	payload_reusable = reusable_event && *reusable_event &&
			   payload == (*reusable_event)->event_info.payload_buffer &&
			   payload_size == (*reusable_event)->event_info.payload_size;

	rcu_read_lock();
	/*
	 * Walk with explicit lookahead so ownership of *reusable_event can be
	 * transferred safely on the last client without risking a dangling
	 * payload pointer for subsequent clients.
	 */
	for (pos = rcu_dereference(list_next_rcu(&lwis_dev->clients));
	     pos != &lwis_dev->clients; pos = next) {
		bool is_last;

		lwis_client = list_entry(pos, struct lwis_client, node);
		next = rcu_dereference(list_next_rcu(pos));
		is_last = (next == &lwis_dev->clients);

		ret = client_emit_if_enabled(lwis_client, event_id, event_counter, timestamp,
					     payload, payload_size, reusable_event,
					     payload_reusable && (payload_size == 0 || is_last));
		if (ret) {
			if (ret != -ENOMEM)
				dev_err_ratelimited(
					lwis_dev->dev,
					"Failed to push event to queue: ID 0x%llx Counter %lld\n",
					event_id, event_counter);
			if (!err)
				err = ret;
		}

		/* Trigger transactions, if there's any that matches this event
		 * ID and counter
		 */
		if (lwis_transaction_event_trigger(lwis_client, event_id, event_counter, timestamp,
						   pending_events)) {
			dev_warn(lwis_dev->dev,
				 "Failed to process transactions: Event ID: 0x%llx Counter: %lld\n",
				 event_id, event_counter);
		}
	}
	rcu_read_unlock();

	lwis_perf_record_lat(LWIS_PERF_LAT_EVT_EMIT, lwis_perf_now() - perf_start);
	return err;
}

int lwis_device_event_emit(struct lwis_device *lwis_dev, int64_t event_id, void *payload,
			   size_t payload_size)
{
	int ret, pending_ret;
	struct list_head pending_events;

	/* Container to store events that are triggered as a result of this event. */
	INIT_LIST_HEAD(&pending_events);

	/* Emit the original event */
	ret = device_event_emit_impl(lwis_dev, event_id, payload, payload_size, &pending_events,
				     NULL);
	if (ret) {
		dev_err_ratelimited(lwis_dev->dev,
				    "device_event_emit_impl failed: event ID 0x%llx\n", event_id);
	}

	/* Emit pending events even if original delivery failed for a client */
	pending_ret = lwis_pending_events_emit(lwis_dev, &pending_events);
	return ret ? ret : pending_ret;
}

int lwis_pending_event_push_gfp(struct list_head *pending_events, int64_t event_id, void *payload,
				size_t payload_size, gfp_t gfp)
{
	struct lwis_event_entry *event;

	lwis_perf_inc(LWIS_PERF_CNT_EVT_PEND_PUSH);
	event = event_entry_alloc(event_id, 0, 0, payload, payload_size, gfp);
	if (!event)
		return -ENOMEM;

	list_add_tail(&event->node, pending_events);

	return 0;
}

int lwis_pending_event_push(struct list_head *pending_events, int64_t event_id, void *payload,
			    size_t payload_size)
{
	return lwis_pending_event_push_gfp(pending_events, event_id, payload, payload_size,
					   GFP_ATOMIC);
}

int lwis_pending_events_emit(struct lwis_device *lwis_dev, struct list_head *pending_events)
{
	int return_val = 0, emit_result = 0;
	int iters = 0;
	struct lwis_event_entry *event, *tmp;

	while (!list_empty(pending_events)) {
		int64_t event_id;

		if (unlikely(++iters > MAX_PENDING_EVENT_EMIT_ITERS)) {
			dev_err_ratelimited(
				lwis_dev->dev,
				"Pending event chain exceeded %d iterations; aborting cycle\n",
				MAX_PENDING_EVENT_EMIT_ITERS);
			list_for_each_entry_safe(event, tmp, pending_events, node) {
				list_del(&event->node);
				event_entry_free(event);
			}
			return -ELOOP;
		}
		event = list_first_entry(pending_events, struct lwis_event_entry, node);
		event_id = event->event_info.event_id;
		list_del_init(&event->node);
		emit_result =
			device_event_emit_impl(lwis_dev, event_id,
					       event->event_info.payload_buffer,
					       event->event_info.payload_size, pending_events,
					       &event);
		if (emit_result) {
			return_val = emit_result;
			dev_warn_ratelimited(lwis_dev->dev,
					     "lwis_device_pending_event_emit error on ID 0x%llx\n",
					     event_id);
		}
		event_entry_free(event);
	}
	return return_val;
}

int lwis_device_event_update_subscriber(struct lwis_device *lwis_dev, int64_t event_id,
					bool has_subscriber)
{
	int ret = 0;
	unsigned long flags;
	struct lwis_device_event_state *event_state;

	spin_lock_irqsave(&lwis_dev->lock, flags);
	event_state = device_event_state_find_locked(lwis_dev, event_id);
	if (event_state == NULL) {
		dev_err(lwis_dev->dev, "Event not found in trigger device");
		ret = -EINVAL;
		goto out;
	}
	if (event_state->has_subscriber != has_subscriber) {
		event_state->has_subscriber = has_subscriber;
		dev_info(lwis_dev->dev, "Event: %llx, has subscriber: %d", event_id,
			 has_subscriber);
	}
out:
	spin_unlock_irqrestore(&lwis_dev->lock, flags);
	return ret;
}

void lwis_device_external_event_emit(struct lwis_device *lwis_dev, int64_t event_id,
				     int64_t event_counter, int64_t timestamp)
{
	struct lwis_device_event_state *device_event_state;
	struct lwis_client *lwis_client;
	struct list_head pending_events;
	unsigned long flags;
	int ret;

	INIT_LIST_HEAD(&pending_events);

	/*
	 * Look the state up under the device lock and write it before dropping
	 * that lock.  lwis_device_event_states_clear() does hash_del() followed
	 * by kfree() on the same hashtable under the same lock, so a pointer
	 * taken by lwis_device_event_state_find() - which drops the lock again
	 * before returning - can be freed by a concurrent DEVICE_DISABLE before
	 * the write lands.
	 */
	spin_lock_irqsave(&lwis_dev->lock, flags);

	device_event_state = device_event_state_find_locked(lwis_dev, event_id);
	if (IS_ERR_OR_NULL(device_event_state)) {
		spin_unlock_irqrestore(&lwis_dev->lock, flags);
		dev_err(lwis_dev->dev, "Device external event state not found %llx\n", event_id);
		return;
	}

	/* Update event counter */
	device_event_state->event_counter = event_counter;

	/* Unlock and restore device lock */
	spin_unlock_irqrestore(&lwis_dev->lock, flags);

	rcu_read_lock();
	/* Notify clients */
	list_for_each_entry_rcu(lwis_client, &lwis_dev->clients, node) {
		ret = client_emit_if_enabled(lwis_client, event_id, event_counter, timestamp,
					     NULL, 0, NULL, false);
		if (ret && ret != -ENOMEM) {
			dev_err_ratelimited(
				lwis_dev->dev,
				"Failed to push event to queue: ID 0x%llx Counter %lld\n",
				event_id, event_counter);
		}

		if (lwis_transaction_event_trigger(lwis_client, event_id, event_counter, timestamp,
						   &pending_events))
			dev_warn(
				lwis_dev->dev,
				"Failed to process transactions: external event ID: 0x%llx counter: %lld\n",
				event_id, event_counter);
	}
	rcu_read_unlock();
	lwis_pending_events_emit(lwis_dev, &pending_events);
}

void lwis_device_error_event_emit(struct lwis_device *lwis_dev, int64_t event_id, void *payload,
				  size_t payload_size)
{
	struct lwis_event_entry *event;
	/* Our iterators */
	struct lwis_client *lwis_client;
	int64_t timestamp;

	if (event_id < LWIS_EVENT_ID_START_OF_ERROR_RANGE ||
	    event_id >= LWIS_EVENT_ID_START_OF_SPECIALIZED_RANGE) {
		pr_err("Event ID %lld is not in the error event range\n", event_id);
		return;
	}

	/* Latch timestamp */
	timestamp = ktime_to_ns(lwis_get_time());

	rcu_read_lock();
	/* Notify clients */
	list_for_each_entry_rcu(lwis_client, &lwis_dev->clients, node) {
		event = event_entry_alloc(event_id, 0, timestamp, payload, payload_size,
					  GFP_ATOMIC);
		if (!event)
			continue;

		if (client_error_event_push_back(lwis_client, event)) {
			dev_err_ratelimited(lwis_dev->dev,
					    "Failed to push error event to queue: ID 0x%llx\n",
					    event_id);
			event_entry_free(event);
		}
	}
	rcu_read_unlock();
}
