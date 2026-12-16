// SPDX-License-Identifier: GPL-2.0
/*
 * Raw-IP rmnet network devices, 2-queue TCP pure-ACK prioritization,
 * TX flow control, and unified NAPI poll for Shannon S5123/S5300.
 */

#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/io.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/of.h>
#include <linux/tcp.h>
#include <net/tcp.h>

#include "shannon.h"

#define SHANNON_TX_STOP_OFFLINE		BIT(3)

static bool shannon_is_tcp_ack(struct sk_buff *skb)
{
	const struct tcphdr *th;
	unsigned int ip_hdr_len, th_off;
	u16 payload_len;

	if (skb_is_tcp_pure_ack(skb))
		return true;

	switch (skb->protocol) {
	case htons(ETH_P_IP): {
		const struct iphdr *iph;
		u16 tot_len;

		if (!pskb_network_may_pull(skb, sizeof(*iph)))
			return false;
		iph = ip_hdr(skb);
		if (iph->protocol != IPPROTO_TCP || iph->ihl < 5)
			return false;

		ip_hdr_len = iph->ihl << 2;
		tot_len = ntohs(iph->tot_len);
		if (tot_len < ip_hdr_len)
			return false;

		if (skb->network_header == skb->transport_header)
			skb->transport_header += ip_hdr_len;
		payload_len = tot_len - ip_hdr_len;
		break;
	}
	case htons(ETH_P_IPV6): {
		const struct ipv6hdr *ip6h;

		if (!pskb_network_may_pull(skb, sizeof(*ip6h)))
			return false;
		ip6h = ipv6_hdr(skb);
		if (ip6h->nexthdr != IPPROTO_TCP)
			return false;

		if (skb->network_header == skb->transport_header)
			skb->transport_header += sizeof(*ip6h);
		payload_len = ntohs(ip6h->payload_len);
		break;
	}
	default:
		return false;
	}

	if (payload_len < sizeof(*th))
		return false;

	th_off = skb_transport_offset(skb);
	if (skb_headlen(skb) < th_off + sizeof(*th))
		return false;

	th = tcp_hdr(skb);
	return payload_len == (th->doff << 2) &&
	       (tcp_flag_word(th) & cpu_to_be32(0x00FF0000)) == TCP_FLAG_ACK;
}

static u16 shannon_net_select_queue(struct net_device *dev,
				    struct sk_buff *skb,
				    struct net_device *sb_dev)
{
	if (skb && shannon_is_tcp_ack(skb))
		return 1;
	return 0;
}

static void shannon_net_apply_queues_locked(struct shannon_modem *mdm)
{
	struct shannon_net_priv *priv;
	bool stop_q0 = !!(mdm->tx_flow_flags &
			  (SHANNON_TX_STOP_CP_FLOW | SHANNON_TX_STOP_UL_Q1 |
			   SHANNON_TX_STOP_OFFLINE));
	bool stop_q1 = !!(mdm->tx_flow_flags &
			  (SHANNON_TX_STOP_CP_FLOW | SHANNON_TX_STOP_UL_Q0 |
			   SHANNON_TX_STOP_OFFLINE));

	list_for_each_entry(priv, &mdm->active_ndevs, active_node) {
		struct net_device *ndev = priv->ndev;

		if (stop_q0)
			netif_stop_subqueue(ndev, 0);
		else if (__netif_subqueue_stopped(ndev, 0))
			netif_wake_subqueue(ndev, 0);

		if (stop_q1)
			netif_stop_subqueue(ndev, 1);
		else if (__netif_subqueue_stopped(ndev, 1))
			netif_wake_subqueue(ndev, 1);
	}
}

void shannon_net_update_flowctrl(struct shannon_modem *mdm, unsigned long mask,
				 bool stop)
{
	unsigned long flags, old;

	spin_lock_irqsave(&mdm->active_ndevs_lock, flags);
	old = mdm->tx_flow_flags;
	if (stop)
		mdm->tx_flow_flags |= mask;
	else
		mdm->tx_flow_flags &= ~mask;

	if (mdm->tx_flow_flags != old)
		shannon_net_apply_queues_locked(mdm);
	spin_unlock_irqrestore(&mdm->active_ndevs_lock, flags);
}

void shannon_net_stop_all(struct shannon_modem *mdm)
{
	shannon_net_update_flowctrl(mdm, SHANNON_TX_STOP_OFFLINE, true);
}

static int shannon_net_open(struct net_device *ndev)
{
	struct shannon_net_priv *priv = netdev_priv(ndev);
	struct shannon_modem *mdm = priv->mdm;
	unsigned long flags;
	bool stop_q0, stop_q1;

	spin_lock_irqsave(&mdm->active_ndevs_lock, flags);
	if (!priv->active) {
		priv->active = true;
		list_add_tail(&priv->active_node, &mdm->active_ndevs);
	}
	if (READ_ONCE(mdm->ul.active))
		mdm->tx_flow_flags &= ~SHANNON_TX_STOP_OFFLINE;

	stop_q0 = !!(mdm->tx_flow_flags &
		     (SHANNON_TX_STOP_CP_FLOW | SHANNON_TX_STOP_UL_Q1 |
		      SHANNON_TX_STOP_OFFLINE));
	stop_q1 = !!(mdm->tx_flow_flags &
		     (SHANNON_TX_STOP_CP_FLOW | SHANNON_TX_STOP_UL_Q0 |
		      SHANNON_TX_STOP_OFFLINE));

	netif_tx_start_all_queues(ndev);
	if (stop_q0)
		netif_stop_subqueue(ndev, 0);
	if (stop_q1)
		netif_stop_subqueue(ndev, 1);
	spin_unlock_irqrestore(&mdm->active_ndevs_lock, flags);

	return 0;
}

static int shannon_net_stop(struct net_device *ndev)
{
	struct shannon_net_priv *priv = netdev_priv(ndev);
	struct shannon_modem *mdm = priv->mdm;
	unsigned long flags;

	netif_tx_stop_all_queues(ndev);

	spin_lock_irqsave(&mdm->active_ndevs_lock, flags);
	if (priv->active) {
		list_del_init(&priv->active_node);
		priv->active = false;
	}
	spin_unlock_irqrestore(&mdm->active_ndevs_lock, flags);

	return 0;
}

static netdev_tx_t shannon_net_xmit(struct sk_buff *skb,
				    struct net_device *ndev)
{
	struct shannon_net_priv *priv = netdev_priv(ndev);
	struct shannon_modem *mdm = priv->mdm;

	if (unlikely(READ_ONCE(mdm->state) != STATE_ONLINE)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	return shannon_pktproc_ul_xmit(mdm, ndev, priv->ch, skb);
}

static const struct net_device_ops shannon_net_ops = {
	.ndo_open = shannon_net_open,
	.ndo_stop = shannon_net_stop,
	.ndo_start_xmit = shannon_net_xmit,
	.ndo_select_queue = shannon_net_select_queue,
};

static void shannon_net_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &shannon_net_ops;
	ndev->type = ARPHRD_RAWIP;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP | IFF_MULTICAST;
	ndev->addr_len = 0;
	ndev->hard_header_len = 0;
	ndev->tx_queue_len = 1000;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = 68;
	ndev->watchdog_timeo = 5 * HZ;
	ndev->features |= NETIF_F_GRO | NETIF_F_GRO_UDP_FWD;
	ndev->hw_features |= NETIF_F_GRO | NETIF_F_GRO_UDP_FWD;
	ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
}

static bool shannon_rx_has_pending(struct shannon_modem *mdm)
{
	if (READ_ONCE(mdm->dl.active) &&
	    READ_ONCE(mdm->dl.q_info->rear_ptr) != mdm->dl.done_ptr)
		return true;

	if (READ_ONCE(*mdm->fmt_ring.rx_head) != READ_ONCE(*mdm->fmt_ring.rx_tail))
		return true;

	if (READ_ONCE(*mdm->raw_ring.rx_head) != READ_ONCE(*mdm->raw_ring.rx_tail))
		return true;

	return SHM_IS_CMD(shannon_ipc_read_cp2ap_msg(mdm));
}

int shannon_napi_poll(struct napi_struct *napi, int budget)
{
	struct shannon_modem *mdm = container_of(napi, struct shannon_modem,
						 napi);
	u16 intr = shannon_ipc_read_cp2ap_msg(mdm);
	int work_done;

	if (unlikely(SHM_IS_CMD(intr))) {
		u32 cmd = SHM_CMD_CODE(intr);

		writel(0, mdm->ipc_base + mdm->off_cp2ap_msg);
		if (cmd == SHM_CMD_PHONE_START)
			shannon_net_update_flowctrl(mdm,
						    SHANNON_TX_STOP_CP_FLOW |
						    SHANNON_TX_STOP_UL_Q0 |
						    SHANNON_TX_STOP_UL_Q1 |
						    SHANNON_TX_STOP_OFFLINE,
						    false);
		atomic_set(&mdm->pending_cmd, (int)cmd);
		queue_work(mdm->wq, &mdm->cmd_work);
	}

	work_done = shannon_pktproc_dl_poll(mdm, budget);
	if (work_done < budget)
		work_done += shannon_ipc_rx_poll(mdm, budget - work_done);

	if (work_done < budget) {
		if (napi_complete_done(napi, work_done) &&
		    shannon_rx_has_pending(mdm))
			napi_schedule(napi);
	}

	return min(work_done, budget);
}

static int shannon_add_one_netdev(struct shannon_modem *mdm, const char *name,
				  u8 ch)
{
	struct net_device *ndev;
	struct shannon_net_priv *priv;
	u32 idx;
	int ret;

	if (ch < SHANNON_PDP_CH_BASE ||
	    ch >= SHANNON_PDP_CH_BASE + SHANNON_PDP_CH_COUNT)
		return -EINVAL;

	idx = ch - SHANNON_PDP_CH_BASE;
	if (mdm->pdp_ndevs[idx])
		return -EEXIST;

	ndev = alloc_netdev_mqs(sizeof(*priv), name, NET_NAME_UNKNOWN,
				shannon_net_setup, PKTPROC_UL_QUEUES, 1);
	if (!ndev)
		return -ENOMEM;

	ndev->max_mtu = mdm->ul_max_pkt_size -
			(mdm->ul_pad_required ? PKTPROC_UL_EVT1_PAD : 0);

	priv = netdev_priv(ndev);
	priv->mdm = mdm;
	priv->ndev = ndev;
	priv->ch = ch;
	INIT_LIST_HEAD(&priv->active_node);

	ret = register_netdev(ndev);
	if (ret) {
		free_netdev(ndev);
		return ret;
	}

	mdm->pdp_ndevs[idx] = ndev;
	return 0;
}

int shannon_net_init(struct shannon_modem *mdm)
{
	struct device_node *iodevs_np __free(device_node) = NULL;
	int ret;

	INIT_LIST_HEAD(&mdm->active_ndevs);
	spin_lock_init(&mdm->active_ndevs_lock);

	mdm->dummy_ndev = alloc_netdev_dummy(0);
	if (!mdm->dummy_ndev)
		return -ENOMEM;

	netif_napi_add(mdm->dummy_ndev, &mdm->napi, shannon_napi_poll);
	mdm->napi_added = true;
	napi_enable(&mdm->napi);
	mdm->napi_enabled = true;

	iodevs_np = of_get_child_by_name(mdm->dev->of_node, "iodevs");
	if (!iodevs_np) {
		ret = -EINVAL;
		goto err_cleanup;
	}

	for_each_child_of_node_scoped(iodevs_np, child) {
		const char *base_name;
		u32 ch, io_type, attrs = 0, ch_count = 1;
		unsigned int k;

		if (of_property_read_string(child, "iod,name", &base_name) ||
		    of_property_read_u32(child, "iod,ch", &ch) ||
		    of_property_read_u32(child, "iod,io_type", &io_type))
			continue;

		if (io_type != IODEV_NET)
			continue;

		of_property_read_u32(child, "iod,attrs", &attrs);
		if (attrs & IO_ATTR_MULTI_CH)
			of_property_read_u32(child, "iod,ch_count", &ch_count);

		for (k = 0; k < ch_count; k++) {
			char dev_name[IFNAMSIZ];

			if (attrs & IO_ATTR_MULTI_CH)
				snprintf(dev_name, sizeof(dev_name), "%s%u",
					 base_name, k);
			else
				strscpy(dev_name, base_name, sizeof(dev_name));

			ret = shannon_add_one_netdev(mdm, dev_name,
						     (u8)(ch + k));
			if (ret)
				goto err_cleanup;
		}
	}

	return 0;

err_cleanup:
	shannon_net_cleanup(mdm);
	return ret;
}

void shannon_net_cleanup(struct shannon_modem *mdm)
{
	unsigned int i;

	if (mdm->napi_enabled) {
		mdm->napi_enabled = false;
		napi_disable(&mdm->napi);
	}
	if (mdm->napi_added) {
		netif_napi_del(&mdm->napi);
		mdm->napi_added = false;
	}
	if (mdm->dummy_ndev) {
		free_netdev(mdm->dummy_ndev);
		mdm->dummy_ndev = NULL;
	}

	for (i = 0; i < SHANNON_PDP_CH_COUNT; i++) {
		if (!mdm->pdp_ndevs[i])
			continue;
		unregister_netdev(mdm->pdp_ndevs[i]);
		free_netdev(mdm->pdp_ndevs[i]);
		mdm->pdp_ndevs[i] = NULL;
	}
}
