// SPDX-License-Identifier: GPL-2.0
/*
 * Static HW IOCC PktProc DL v2 (sktbuf) and 2-queue PktProc UL engine
 * with adaptive low-latency TX doorbell coalescing for Shannon S5123.
 */

#include <linux/icmp.h>
#include <linux/icmpv6.h>
#include <linux/if_ether.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/prefetch.h>
#include <net/xfrm.h>

#include "shannon.h"

#define SHANNON_UL_FLUSH_BATCH		32U
#define SHANNON_UL_DEFAULT_COALESCE_US	200U

static inline bool shannon_dl_csum_ok(u8 status)
{
	const u8 req = PKTPROC_STATUS_IPCS | PKTPROC_STATUS_TCPC;
	const u8 bad = PKTPROC_STATUS_IPCSF | PKTPROC_STATUS_TCPCF;

	return !(status & PKTPROC_STATUS_IGNR) &&
	       (status & req) == req &&
	       !(status & bad);
}

static bool shannon_is_icmp_echo(const struct sk_buff *skb)
{
	if (skb->protocol == htons(ETH_P_IP)) {
		const struct iphdr *iph;
		unsigned int ihl;

		if (skb_headlen(skb) < sizeof(*iph))
			return false;
		iph = (const struct iphdr *)skb->data;
		if (iph->protocol != IPPROTO_ICMP || iph->ihl < 5)
			return false;
		ihl = iph->ihl << 2;
		if (skb_headlen(skb) < ihl + sizeof(struct icmphdr))
			return false;
		return ((const struct icmphdr *)(skb->data + ihl))->type == ICMP_ECHO;
	}

	if (skb->protocol == htons(ETH_P_IPV6)) {
		const struct ipv6hdr *ip6h;

		if (skb_headlen(skb) < sizeof(*ip6h) + sizeof(struct icmp6hdr))
			return false;
		ip6h = (const struct ipv6hdr *)skb->data;
		if (ip6h->nexthdr != IPPROTO_ICMPV6)
			return false;
		return ((const struct icmp6hdr *)(skb->data + sizeof(*ip6h)))->icmp6_type ==
		       ICMPV6_ECHO_REQUEST;
	}

	return false;
}

static u32 shannon_ul_publish_locked(struct shannon_modem *mdm,
				     struct shannon_ul_ring *ul,
				     struct shannon_ul_queue *ulq)
{
	u32 fore = READ_ONCE(ulq->q_info->fore_ptr);
	u32 done = ulq->done_ptr;
	u32 count = shannon_circ_usage(ulq->num_desc, done, fore);
	u32 new_fore;

	if (!count)
		return 0;

	new_fore = shannon_circ_adv(ulq->num_desc, fore, count);

	if (ul->end_bit_owner == PKTPROC_UL_END_BIT_AP) {
		u32 quota = ul->cp_quota ? ul->cp_quota : 1;
		u32 step = 0;

		while (step + quota <= count) {
			u32 idx = shannon_circ_adv(ulq->num_desc, fore,
						   step + quota - 1);
			ulq->desc[idx].last_desc = 1;
			step += quota;
		}
		ulq->desc[shannon_circ_adv(ulq->num_desc, new_fore,
					   ulq->num_desc - 1)].last_desc = 1;
	}

	dma_wmb();
	/* Order UL descriptor and payload writes before publishing fore_ptr. */
	smp_store_release(&ulq->q_info->fore_ptr, new_fore);
	if (ulq->tx_bytes) {
		atomic64_add((s64)ulq->tx_bytes, &mdm->bw_bytes);
		ulq->tx_bytes = 0;
	}
	return count;
}

static enum hrtimer_restart shannon_ul_timer_fn(struct hrtimer *timer)
{
	struct shannon_modem *mdm = container_of(timer, struct shannon_modem,
						 ul_timer);
	struct shannon_ul_ring *ul = &mdm->ul;
	u32 published = 0;
	bool still_busy = false;
	int i;

	if (!READ_ONCE(ul->active))
		return HRTIMER_NORESTART;

	for (i = 0; i < PKTPROC_UL_QUEUES; i++) {
		struct shannon_ul_queue *ulq = &ul->q[i];
		unsigned long flags;
		u32 rear, space;

		spin_lock_irqsave(&ulq->lock, flags);
		published += shannon_ul_publish_locked(mdm, ul, ulq);
		if (ulq->busy) {
			rear = READ_ONCE(ulq->q_info->rear_ptr);
			space = shannon_circ_space(ulq->num_desc, ulq->done_ptr,
						   rear);
			if (space >= 16) {
				ulq->busy = false;
				shannon_net_update_flowctrl(mdm,
							    i == PKTPROC_UL_Q_HIPRIO ?
							    SHANNON_TX_STOP_UL_Q0 :
							    SHANNON_TX_STOP_UL_Q1,
							    false);
			} else {
				still_busy = true;
			}
		}
		spin_unlock_irqrestore(&ulq->lock, flags);
	}

	if (published) {
		WRITE_ONCE(mdm->ul_last_flush_ns, ktime_get_ns());
		shannon_send_ap2cp_irq(mdm, SHM_DATA_MASK(SHM_MASK_SEND_DATA));
	}

	if (still_busy) {
		hrtimer_forward_now(timer, ns_to_ktime(250000));
		return HRTIMER_RESTART;
	}

	return HRTIMER_NORESTART;
}

int shannon_pktproc_setup(struct shannon_modem *mdm)
{
	struct shannon_dl_ring *dl = &mdm->dl;
	struct shannon_ul_ring *ul = &mdm->ul;
	struct shannon_shm_region *dl_shm = &mdm->shm[SHMEM_PKTPROC];
	struct shannon_shm_region *ul_shm = &mdm->shm[SHMEM_PKTPROC_UL];
	u64 ul_bias;
	u32 ul_info_rel, ul_desc_rel, ul_buff_rel;
	u32 q_buff_size, q_num_desc, q_desc_bytes;
	int i;

	BUILD_BUG_ON(sizeof(struct pktproc_dl_q_info) != 20);
	BUILD_BUG_ON(sizeof(struct pktproc_dl_info) != 84);
	BUILD_BUG_ON(sizeof(struct pktproc_dl_desc) != 16);
	BUILD_BUG_ON(sizeof(struct pktproc_ul_q_info) != 20);
	BUILD_BUG_ON(sizeof(struct pktproc_ul_info) != 48);
	BUILD_BUG_ON(sizeof(struct pktproc_ul_desc) != 32);

	/* PktProc DL v2 geometry */
	dl->max_pkt_size = mdm->dl_max_pkt_size;
	dl->num_desc = mdm->dl_buff_size / dl->max_pkt_size;
	if (!dl->num_desc ||
	    (u64)mdm->dl_buff_off + mdm->dl_buff_size > dl_shm->size ||
	    (u64)mdm->dl_desc_off + dl->num_desc * sizeof(*dl->desc) > mdm->dl_buff_off) {
		dev_err(mdm->dev, "invalid PktProc DL geometry\n");
		return -EINVAL;
	}

	dl->info = dl_shm->vbase + mdm->dl_info_off;
	dl->q_info = &dl->info->q_info[0];
	dl->desc = dl_shm->vbase + mdm->dl_desc_off;
	dl->buff = dl_shm->vbase + mdm->dl_buff_off;
	dl->cp_desc_pbase = (u32)(mdm->pktproc_cp_base + mdm->dl_desc_off);
	dl->cp_buff_pbase = (u32)(mdm->pktproc_cp_base + mdm->dl_buff_off);

	/*
	 * PktProc UL DT offsets carry a bias relative to SHMEM_PKTPROC base
	 * (0xE8000000 + 0x06000000 = 0xEE000000, CP base 0x26000000).
	 */
	if (ul_shm->pbase < dl_shm->pbase)
		return -EINVAL;
	ul_bias = (u64)(ul_shm->pbase - dl_shm->pbase);
	if (mdm->ul_info_off < ul_bias || mdm->ul_desc_off < ul_bias ||
	    mdm->ul_buff_off < ul_bias) {
		dev_err(mdm->dev, "PktProc UL offsets below SHMEM_PKTPROC_UL base\n");
		return -EINVAL;
	}

	ul_info_rel = mdm->ul_info_off - (u32)ul_bias;
	ul_desc_rel = mdm->ul_desc_off - (u32)ul_bias;
	ul_buff_rel = mdm->ul_buff_off - (u32)ul_bias;

	ul->max_pkt_size = mdm->ul_max_pkt_size;
	ul->pad_bytes = mdm->ul_pad_required ? PKTPROC_UL_EVT1_PAD : 0;
	q_buff_size = mdm->ul_buff_size / PKTPROC_UL_QUEUES;
	q_num_desc = q_buff_size / ul->max_pkt_size;
	q_desc_bytes = q_num_desc * sizeof(struct pktproc_ul_desc);

	if (!q_num_desc ||
	    (u64)ul_buff_rel + mdm->ul_buff_size > ul_shm->size ||
	    (u64)ul_desc_rel + (u64)q_desc_bytes * PKTPROC_UL_QUEUES > ul_buff_rel) {
		dev_err(mdm->dev, "invalid PktProc UL geometry\n");
		return -EINVAL;
	}

	ul->info = ul_shm->vbase + ul_info_rel;
	memset(ul->info, 0, sizeof(*ul->info));
	ul->info->num_queues = PKTPROC_UL_QUEUES;

	for (i = 0; i < PKTPROC_UL_QUEUES; i++) {
		struct shannon_ul_queue *ulq = &ul->q[i];

		ulq->q_info = &ul->info->q_info[i];
		ulq->desc = (struct pktproc_ul_desc *)(ul_shm->vbase + ul_desc_rel +
						       i * q_desc_bytes);
		ulq->buff = ul_shm->vbase + ul_buff_rel + i * q_buff_size;
		ulq->cp_desc_pbase = (u32)(mdm->pktproc_cp_base + mdm->ul_desc_off +
					   i * q_desc_bytes);
		ulq->cp_buff_pbase = (u32)(mdm->pktproc_cp_base + mdm->ul_buff_off +
					   i * q_buff_size);
		ulq->num_desc = q_num_desc;
		spin_lock_init(&ulq->lock);
	}

	mdm->ul_coalesce_us = SHANNON_UL_DEFAULT_COALESCE_US;
	hrtimer_setup(&mdm->ul_timer, shannon_ul_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	return 0;
}

void shannon_pktproc_cleanup(struct shannon_modem *mdm)
{
	shannon_pktproc_quiesce(mdm);
}

int shannon_pktproc_dl_init(struct shannon_modem *mdm)
{
	struct shannon_dl_ring *dl = &mdm->dl;
	u32 i;

	WRITE_ONCE(dl->active, false);

	memset(dl->info, 0, sizeof(*dl->info));
	dl->info->num_queues = 1;
	dl->info->desc_mode = 1; /* DESC_MODE_SKTBUF */
	dl->info->irq_mode = 0;
	dl->info->max_packet_size = dl->max_pkt_size;

	/*
	 * Populate all num_desc static HW IOCC descriptors once at init,
	 * including HEAD on 0 and RINGEND on num_desc - 1. Leave fore_ptr
	 * at num_desc - 1 so ring wraparound hits a valid descriptor.
	 */
	memset(dl->desc, 0, dl->num_desc * sizeof(*dl->desc));
	for (i = 0; i < dl->num_desc; i++) {
		dl->desc[i].cp_data_paddr = dl->cp_buff_pbase +
					    (u64)i * dl->max_pkt_size;
	}
	dl->desc[0].control = PKTPROC_DL_DESC_HEAD;
	dl->desc[dl->num_desc - 1].control = PKTPROC_DL_DESC_RINGEND;

	dl->q_info->cp_desc_pbase = dl->cp_desc_pbase;
	dl->q_info->num_desc = dl->num_desc;
	dl->q_info->cp_buff_pbase = dl->cp_buff_pbase;
	dl->q_info->fore_ptr = dl->num_desc - 1;
	dl->q_info->rear_ptr = 0;
	dl->done_ptr = 0;

	dma_wmb();
	WRITE_ONCE(dl->active, true);
	return 0;
}

int shannon_pktproc_ul_init(struct shannon_modem *mdm)
{
	struct shannon_ul_ring *ul = &mdm->ul;
	int i;

	WRITE_ONCE(ul->active, false);
	dma_rmb();

	ul->end_bit_owner = ul->info->end_bit_owner;
	ul->cp_quota = ul->info->cp_quota;
	if (ul->end_bit_owner == PKTPROC_UL_END_BIT_AP && !ul->cp_quota)
		ul->cp_quota = 1;

	for (i = 0; i < PKTPROC_UL_QUEUES; i++) {
		struct shannon_ul_queue *ulq = &ul->q[i];
		unsigned long flags;

		spin_lock_irqsave(&ulq->lock, flags);
		memset(ulq->desc, 0, ulq->num_desc * sizeof(*ulq->desc));
		ulq->q_info->cp_desc_pbase = ulq->cp_desc_pbase;
		ulq->q_info->num_desc = ulq->num_desc;
		ulq->q_info->cp_buff_pbase = ulq->cp_buff_pbase;
		ulq->q_info->fore_ptr = 0;
		ulq->q_info->rear_ptr = 0;
		ulq->done_ptr = 0;
		ulq->tx_bytes = 0;
		ulq->busy = false;
		spin_unlock_irqrestore(&ulq->lock, flags);
	}

	dma_wmb();
	WRITE_ONCE(ul->active, true);
	return 0;
}

void shannon_pktproc_quiesce(struct shannon_modem *mdm)
{
	WRITE_ONCE(mdm->ul.active, false);
	WRITE_ONCE(mdm->dl.active, false);
	hrtimer_cancel(&mdm->ul_timer);
}

bool shannon_pktproc_ul_pending(struct shannon_modem *mdm)
{
	struct shannon_ul_ring *ul = &mdm->ul;
	int i;

	if (!READ_ONCE(ul->active))
		return false;

	for (i = 0; i < PKTPROC_UL_QUEUES; i++) {
		struct shannon_ul_queue *ulq = &ul->q[i];

		if (READ_ONCE(ulq->done_ptr) != READ_ONCE(ulq->q_info->rear_ptr))
			return true;
	}
	return false;
}

int shannon_pktproc_dl_poll(struct shannon_modem *mdm, int budget)
{
	struct shannon_dl_ring *dl = &mdm->dl;
	u32 num_desc, fore, rear, done, usage, max_addr;
	u64 rx_bytes = 0;
	int rcvd = 0;

	if (!READ_ONCE(dl->active) || budget <= 0)
		return 0;

	num_desc = dl->num_desc;
	fore = READ_ONCE(dl->q_info->fore_ptr);
	rear = READ_ONCE(dl->q_info->rear_ptr);
	done = dl->done_ptr;

	if (unlikely(fore >= num_desc || rear >= num_desc || done >= num_desc)) {
		dev_err_ratelimited(mdm->dev,
				    "invalid PktProc DL ptrs f=%u r=%u d=%u n=%u\n",
				    fore, rear, done, num_desc);
		shannon_trigger_cp_crash(mdm, CRASH_REASON_MIF_RX_BAD_DATA,
					 "invalid PktProc DL pointers");
		return 0;
	}

	usage = shannon_circ_usage(num_desc, rear, done);
	if (!usage)
		return 0;

	dma_rmb();
	max_addr = dl->cp_buff_pbase + (num_desc - 1) * dl->max_pkt_size;

	while (rcvd < budget && usage--) {
		struct pktproc_dl_desc d = dl->desc[done];
		u32 next_idx = shannon_circ_adv(num_desc, done, 1);
		u64 cp_addr = d.cp_data_paddr;
		u16 len = d.length;
		u8 ch = d.channel_id;
		struct net_device *ndev;
		struct sk_buff *skb;
		const u8 *pkt;
		__be16 proto;
		bool use_gro = false;

		prefetch(&dl->desc[next_idx]);

		if (unlikely(!len || len > dl->max_pkt_size ||
			     cp_addr < dl->cp_buff_pbase || cp_addr > max_addr ||
			     ch == EXYNOS_CH_ID_MAX)) {
			dev_err_ratelimited(mdm->dev,
					    "invalid DL desc[%u] addr=0x%llx len=%u ch=%u\n",
					    done, cp_addr, len, ch);
			done = next_idx;
			rcvd++;
			shannon_trigger_cp_crash(mdm, CRASH_REASON_MIF_RX_BAD_DATA,
						 "invalid PktProc DL descriptor");
			break;
		}

		pkt = dl->buff + (cp_addr - dl->cp_buff_pbase);
		prefetch(dl->buff + (u64)next_idx * dl->max_pkt_size);

		if (likely(ch >= SHANNON_PDP_CH_BASE &&
			   ch < SHANNON_PDP_CH_BASE + SHANNON_PDP_CH_COUNT))
			ndev = mdm->pdp_ndevs[ch - SHANNON_PDP_CH_BASE];
		else
			ndev = NULL;

		if (unlikely(!ndev || !(ndev->flags & IFF_UP))) {
			done = next_idx;
			rcvd++;
			continue;
		}

		if ((pkt[0] >> 4) == 4 && len >= sizeof(struct iphdr)) {
			const struct iphdr *iph = (const struct iphdr *)pkt;

			proto = htons(ETH_P_IP);
			use_gro = iph->protocol == IPPROTO_TCP ||
				  iph->protocol == IPPROTO_UDP;
		} else if ((pkt[0] >> 4) == 6 && len >= sizeof(struct ipv6hdr)) {
			const struct ipv6hdr *ip6h = (const struct ipv6hdr *)pkt;

			proto = htons(ETH_P_IPV6);
			use_gro = ip6h->nexthdr == IPPROTO_TCP ||
				  ip6h->nexthdr == IPPROTO_UDP;
		} else {
			done = next_idx;
			rcvd++;
			continue;
		}

		skb = napi_alloc_skb(&mdm->napi, len);
		if (unlikely(!skb))
			break;

		skb_put_data(skb, pkt, len);
		skb->dev = ndev;
		skb->protocol = proto;
		skb_reset_network_header(skb);

		if (shannon_dl_csum_ok(d.status))
			skb->ip_summed = CHECKSUM_UNNECESSARY;

		if (unlikely(atomic_cmpxchg(&mdm->mark_skb_wakeup, 1, 0) == 1)) {
			skb->mark |= SHANNON_WAKEPKT_MARK;
			pm_wakeup_ws_event(mdm->rx_ws, 100, true);
		}

		dev_sw_netstats_rx_add(ndev, len);
		rx_bytes += len;
		if (use_gro)
			napi_gro_receive(&mdm->napi, skb);
		else
			netif_receive_skb(skb);

		done = next_idx;
		rcvd++;
	}

	dl->done_ptr = done;
	if (rcvd > 0) {
		u32 new_fore = shannon_circ_adv(num_desc, fore, rcvd);

		/* Order payload copies before returning static RX slots to CP. */
		smp_store_release(&dl->q_info->fore_ptr, new_fore);
		if (rx_bytes)
			shannon_bw_account(mdm, rx_bytes);
	}

	return rcvd;
}

netdev_tx_t shannon_pktproc_ul_xmit(struct shannon_modem *mdm,
				    struct net_device *ndev, u8 ch,
				    struct sk_buff *skb)
{
	struct shannon_ul_ring *ul = &mdm->ul;
	struct shannon_ul_queue *ulq;
	struct pktproc_ul_desc desc = {};
	struct sec_path *sp = skb_sec_path(skb);
	unsigned long flags;
	u32 pkt_len = skb->len;
	u32 total_len = pkt_len + ul->pad_bytes;
	u32 coalesce_us = READ_ONCE(mdm->ul_coalesce_us);
	u64 now_ns = coalesce_us ? ktime_get_ns() : 0;
	u32 q_idx, rear, done, pending;
	bool was_empty, flush_now;
	u8 *dst;

	if (unlikely(!READ_ONCE(ul->active) || total_len > ul->max_pkt_size)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* Keep IPsec traffic on Q1 to match S5123 firmware ordering (b/247006240). */
	if (skb->queue_mapping == 1 && !(sp && sp->len > 0))
		q_idx = PKTPROC_UL_Q_HIPRIO;
	else
		q_idx = PKTPROC_UL_Q_NORM;

	ulq = &ul->q[q_idx];

	spin_lock_irqsave(&ulq->lock, flags);
	done = ulq->done_ptr;
	rear = READ_ONCE(ulq->q_info->rear_ptr);
	if (unlikely(shannon_circ_space(ulq->num_desc, done, rear) < 1)) {
		ulq->busy = true;
		shannon_net_update_flowctrl(mdm,
					    q_idx == PKTPROC_UL_Q_HIPRIO ?
					    SHANNON_TX_STOP_UL_Q0 :
					    SHANNON_TX_STOP_UL_Q1,
					    true);
		if (!hrtimer_is_queued(&mdm->ul_timer))
			hrtimer_start(&mdm->ul_timer, ns_to_ktime(250000),
				      HRTIMER_MODE_REL);
		spin_unlock_irqrestore(&ulq->lock, flags);
		return NETDEV_TX_BUSY;
	}

	dst = ulq->buff + (u64)done * ul->max_pkt_size;
	if (likely(!skb_is_nonlinear(skb)))
		memcpy(dst, skb->data, pkt_len);
	else
		skb_copy_bits(skb, 0, dst, pkt_len);

	desc.data_size = total_len;
	desc.total_pkt_size = total_len;
	desc.sktbuf_point = ulq->cp_buff_pbase + (u64)done * ul->max_pkt_size;
	desc.lcid = ch;
	ulq->desc[done] = desc;

	was_empty = (done == READ_ONCE(ulq->q_info->fore_ptr)) &&
		    (!coalesce_us ||
		     (now_ns - READ_ONCE(mdm->ul_last_flush_ns)) >=
		     (u64)coalesce_us * NSEC_PER_USEC);
	ulq->done_ptr = shannon_circ_adv(ulq->num_desc, done, 1);
	ulq->tx_bytes += pkt_len;
	pending = shannon_circ_usage(ulq->num_desc, ulq->done_ptr,
				     READ_ONCE(ulq->q_info->fore_ptr));

	flush_now = (was_empty && READ_ONCE(mdm->link_up)) ||
		    coalesce_us == 0 || pending >= SHANNON_UL_FLUSH_BATCH ||
		    shannon_is_icmp_echo(skb);

	if (flush_now) {
		shannon_ul_publish_locked(mdm, ul, ulq);
		if (coalesce_us)
			WRITE_ONCE(mdm->ul_last_flush_ns, now_ns);
	} else if (!hrtimer_is_queued(&mdm->ul_timer)) {
		hrtimer_start(&mdm->ul_timer,
			      ns_to_ktime((u64)coalesce_us * NSEC_PER_USEC),
			      HRTIMER_MODE_REL);
	}
	spin_unlock_irqrestore(&ulq->lock, flags);

	if (flush_now)
		shannon_send_ap2cp_irq(mdm, SHM_DATA_MASK(SHM_MASK_SEND_DATA));

	dev_sw_netstats_tx_add(ndev, 1, pkt_len);
	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;
}
