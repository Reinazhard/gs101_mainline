// SPDX-License-Identifier: GPL-2.0
/*
 * Legacy FMT/RAW shared-memory circular rings, SIT 12-byte framing,
 * multi-frame reassembly, and CP->AP control command handling.
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "shannon.h"

#define SHANNON_INIT_END_GRACE_MS	150U
#define SHANNON_BOOT_MAX_CHUNK		65516U
#define SHANNON_TX_SPACE_RETRIES	40

static void shannon_circ_read(const u8 *buf, u32 size, u32 tail, void *dst,
			      u32 len)
{
	u32 first = min(len, size - tail);

	memcpy(dst, buf + tail, first);
	if (len > first)
		memcpy((u8 *)dst + first, buf, len - first);
}

static void shannon_circ_write(u8 *buf, u32 size, u32 head, const void *src,
			       u32 len)
{
	u32 first = min(len, size - head);

	memcpy(buf + head, src, first);
	if (len > first)
		memcpy(buf, (const u8 *)src + first, len - first);
}

static void shannon_circ_zero(u8 *buf, u32 size, u32 head, u32 len)
{
	u32 first = min(len, size - head);

	memset(buf + head, 0, first);
	if (len > first)
		memset(buf, 0, len - first);
}

static inline bool shannon_ch_uses_fmt_ring(u8 ch)
{
	return ch == EXYNOS_CH_ID_FMT_0 || ch == EXYNOS_CH_ID_FMT_1 ||
	       (ch >= EXYNOS_CH_ID_OEM_0 && ch <= EXYNOS_CH_ID_OEM_7) ||
	       ch == EXYNOS_CH_ID_WFS_0;
}

int shannon_ipc_init(struct shannon_modem *mdm)
{
	struct device_node *np = mdm->dev->of_node;
	u32 fmt_ht_off = 0x08, fmt_buf_off = 0x1000;
	u32 fmt_tx_sz = 0x1000, fmt_rx_sz = 0x1000;
	u32 raw_ht_off = 0x18, raw_buf_off = 0x3000;
	u32 raw_tx_sz = 0x1FD000, raw_rx_sz = 0x200000;
	u8 *base = mdm->ipc_base;

	of_property_read_u32(np, "legacy_fmt_head_tail_offset", &fmt_ht_off);
	of_property_read_u32(np, "legacy_fmt_buffer_offset", &fmt_buf_off);
	of_property_read_u32(np, "legacy_fmt_txq_size", &fmt_tx_sz);
	of_property_read_u32(np, "legacy_fmt_rxq_size", &fmt_rx_sz);

	of_property_read_u32(np, "legacy_raw_head_tail_offset", &raw_ht_off);
	of_property_read_u32(np, "legacy_raw_buffer_offset", &raw_buf_off);
	of_property_read_u32(np, "legacy_raw_txq_size", &raw_tx_sz);
	of_property_read_u32(np, "legacy_raw_rxq_size", &raw_rx_sz);

	if ((u64)fmt_buf_off + fmt_tx_sz + fmt_rx_sz > mdm->ipc_size ||
	    (u64)raw_buf_off + raw_tx_sz + raw_rx_sz > mdm->ipc_size) {
		dev_err(mdm->dev, "legacy IPC rings exceed SHMEM_IPC size\n");
		return -EINVAL;
	}

	mdm->fmt_ring.tx_head = (u32 *)(base + fmt_ht_off);
	mdm->fmt_ring.tx_tail = (u32 *)(base + fmt_ht_off + 0x04);
	mdm->fmt_ring.rx_head = (u32 *)(base + fmt_ht_off + 0x08);
	mdm->fmt_ring.rx_tail = (u32 *)(base + fmt_ht_off + 0x0C);
	mdm->fmt_ring.tx_buf = base + fmt_buf_off;
	mdm->fmt_ring.tx_size = fmt_tx_sz;
	mdm->fmt_ring.rx_buf = base + fmt_buf_off + fmt_tx_sz;
	mdm->fmt_ring.rx_size = fmt_rx_sz;
	spin_lock_init(&mdm->fmt_ring.tx_lock);

	mdm->raw_ring.tx_head = (u32 *)(base + raw_ht_off);
	mdm->raw_ring.tx_tail = (u32 *)(base + raw_ht_off + 0x04);
	mdm->raw_ring.rx_head = (u32 *)(base + raw_ht_off + 0x08);
	mdm->raw_ring.rx_tail = (u32 *)(base + raw_ht_off + 0x0C);
	mdm->raw_ring.tx_buf = base + raw_buf_off;
	mdm->raw_ring.tx_size = raw_tx_sz;
	mdm->raw_ring.rx_buf = base + raw_buf_off + raw_tx_sz;
	mdm->raw_ring.rx_size = raw_rx_sz;
	spin_lock_init(&mdm->raw_ring.tx_lock);

	mutex_init(&mdm->ipc_tx_mutex);
	return 0;
}

void shannon_ipc_reset_rings(struct shannon_modem *mdm)
{
	WRITE_ONCE(*mdm->fmt_ring.tx_head, 0);
	WRITE_ONCE(*mdm->fmt_ring.tx_tail, 0);
	WRITE_ONCE(*mdm->fmt_ring.rx_head, 0);
	WRITE_ONCE(*mdm->fmt_ring.rx_tail, 0);

	WRITE_ONCE(*mdm->raw_ring.tx_head, 0);
	WRITE_ONCE(*mdm->raw_ring.tx_tail, 0);
	WRITE_ONCE(*mdm->raw_ring.rx_head, 0);
	WRITE_ONCE(*mdm->raw_ring.rx_tail, 0);
	dma_wmb();
}

void shannon_ipc_init_ctrl_msgs(struct shannon_modem *mdm)
{
	u32 ds_val = (u32)(clamp(mdm->ds_detect, 1, 2) - 1);
	u32 status;

	writel(mdm->srinfo_offset, mdm->ipc_base + mdm->offset_srinfo_ptr);
	writel(mdm->cap_offset, mdm->ipc_base + mdm->offset_cap_ptr);

	/* Clear AP and CP capability words before boot handshake. */
	writel(0, mdm->ipc_base + mdm->cap_offset);
	writel(0, mdm->ipc_base + mdm->cap_offset + 0x04);
	writel(0, mdm->ipc_base + mdm->cap_offset + 0x08);
	writel(0, mdm->ipc_base + mdm->cap_offset + 0x0C);

	status = (ds_val & mdm->sbi_ds_mask) << mdm->sbi_ds_pos;
	writel(status, mdm->ipc_base + mdm->off_ap2cp_status);
	writel(0, mdm->ipc_base + mdm->off_cp2ap_status);
	dma_wmb();
}

void shannon_ipc_set_magic(struct shannon_modem *mdm, u32 magic, u32 access)
{
	writel(magic, mdm->ipc_base);
	writel(access, mdm->ipc_base + 0x04);
	dma_wmb();
}

bool shannon_ipc_is_active(struct shannon_modem *mdm)
{
	return readl(mdm->ipc_base) == SHM_MAGIC_IPC &&
	       readl(mdm->ipc_base + 0x04) == 1;
}

bool shannon_ipc_tx_pending(struct shannon_modem *mdm)
{
	return READ_ONCE(*mdm->fmt_ring.tx_head) != READ_ONCE(*mdm->fmt_ring.tx_tail) ||
	       READ_ONCE(*mdm->raw_ring.tx_head) != READ_ONCE(*mdm->raw_ring.tx_tail);
}

void shannon_ipc_write_crash_type(struct shannon_modem *mdm, u32 type)
{
	u32 val = readl(mdm->ipc_base + mdm->off_ap2cp_status);

	val &= ~(mdm->sbi_crash_mask << mdm->sbi_crash_pos);
	val |= (type & mdm->sbi_crash_mask) << mdm->sbi_crash_pos;
	writel(val, mdm->ipc_base + mdm->off_ap2cp_status);
	dma_wmb();
}

u16 shannon_ipc_read_cp2ap_msg(struct shannon_modem *mdm)
{
	return (u16)readl_relaxed(mdm->ipc_base + mdm->off_cp2ap_msg);
}

u32 shannon_ipc_read_cp2ap_status(struct shannon_modem *mdm)
{
	return readl_relaxed(mdm->ipc_base + mdm->off_cp2ap_status);
}

void shannon_ipc_cmd_work(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 cmd_work);
	u32 cmd = (u32)atomic_xchg(&mdm->pending_cmd, 0);
	u32 ap_cap0, cp_cap0;
	int ret;

	if (!cmd)
		return;

	switch (cmd) {
	case SHM_CMD_INIT_START:
		dev_info(mdm->dev, "RX CMD_INIT_START\n");
		ret = shannon_pktproc_dl_init(mdm);
		if (ret) {
			dev_err(mdm->dev, "PktProc DL init failed: %d\n", ret);
			return;
		}
		writel(SHANNON_AP_CAP0_DEFAULT, mdm->ipc_base + mdm->cap_offset);
		writel(0, mdm->ipc_base + mdm->cap_offset + 0x08);
		dma_wmb();
		shannon_send_ap2cp_irq(mdm, SHM_CMD_MASK(SHM_CMD_PIF_INIT_DONE));
		break;

	case SHM_CMD_PHONE_START:
		if (READ_ONCE(mdm->init_end_sent)) {
			shannon_send_ap2cp_irq(mdm, SHM_CMD_MASK(SHM_CMD_INIT_END));
			break;
		}
		dev_info(mdm->dev, "RX CMD_PHONE_START\n");
		ap_cap0 = readl(mdm->ipc_base + mdm->cap_offset);
		cp_cap0 = readl(mdm->ipc_base + mdm->cap_offset + 0x04);
		if (((ap_cap0 ^ cp_cap0) & ap_cap0) != 0) {
			dev_err(mdm->dev,
				"CP capability mismatch ap=0x%08x cp=0x%08x\n",
				ap_cap0, cp_cap0);
			shannon_trigger_cp_crash(mdm, CRASH_REASON_MIF_FORCED,
						 "CP capability mismatch");
			return;
		}

		ret = shannon_pktproc_ul_init(mdm);
		if (ret) {
			dev_err(mdm->dev, "PktProc UL init failed: %d\n", ret);
			return;
		}

		shannon_ipc_reset_rings(mdm);
		shannon_ipc_set_magic(mdm, SHM_MAGIC_IPC, 1);
		mdm->init_end_jiffies = jiffies;
		WRITE_ONCE(mdm->init_end_sent, true);

		shannon_send_ap2cp_irq(mdm, SHM_CMD_MASK(SHM_CMD_INIT_END));
		complete_all(&mdm->init_cmpl);
		modem_notify_event(MODEM_EVENT_ONLINE, mdm);
		break;

	case SHM_CMD_CRASH_RESET:
	case SHM_CMD_CRASH_EXIT:
		dev_err(mdm->dev, "RX CP crash command 0x%02x\n", cmd);
		mdm->cp_reset_required =
			(gpio_get_value(mdm->gpios[SHANNON_GPIO_CP_ACTIVE]) != 0);
		shannon_handle_cp_crash(mdm,
					cmd == SHM_CMD_CRASH_RESET ?
					STATE_CRASH_RESET : STATE_CRASH_EXIT,
					CRASH_REASON_CP_ACT_CRASH,
					"CP crash command");
		break;

	default:
		dev_dbg(mdm->dev, "ignoring CP command 0x%02x\n", cmd);
		break;
	}
}

static int shannon_ring_write_frame(struct shannon_ipc_ring *ring,
				    const struct shannon_sit_hdr *hdr,
				    const u8 *payload, u32 payload_len,
				    u32 pad_len)
{
	u32 wire_len = SHANNON_SIT_HDR_SIZE + payload_len + pad_len;
	unsigned long flags;
	u32 head, tail, pos;
	int retries;

	for (retries = 0; retries < SHANNON_TX_SPACE_RETRIES; retries++) {
		spin_lock_irqsave(&ring->tx_lock, flags);
		head = READ_ONCE(*ring->tx_head);
		tail = READ_ONCE(*ring->tx_tail);
		if (head >= ring->tx_size || tail >= ring->tx_size) {
			spin_unlock_irqrestore(&ring->tx_lock, flags);
			return -EIO;
		}

		if (shannon_circ_space(ring->tx_size, head, tail) >= wire_len) {
			shannon_circ_write(ring->tx_buf, ring->tx_size, head,
					   hdr, SHANNON_SIT_HDR_SIZE);
			pos = shannon_circ_adv(ring->tx_size, head,
					       SHANNON_SIT_HDR_SIZE);
			if (payload_len) {
				shannon_circ_write(ring->tx_buf, ring->tx_size,
						   pos, payload, payload_len);
				pos = shannon_circ_adv(ring->tx_size, pos,
						       payload_len);
			}
			if (pad_len) {
				shannon_circ_zero(ring->tx_buf, ring->tx_size,
						  pos, pad_len);
				pos = shannon_circ_adv(ring->tx_size, pos,
						       pad_len);
			}
			dma_wmb();
			/* Order ring payload writes before publishing tx_head to CP. */
			smp_store_release(ring->tx_head, pos);
			spin_unlock_irqrestore(&ring->tx_lock, flags);
			return 0;
		}

		spin_unlock_irqrestore(&ring->tx_lock, flags);
		msleep(25);
	}

	return -ENOSPC;
}

ssize_t shannon_ipc_write_user(struct shannon_cdev *sc, const char __user *buf,
			       size_t count, bool is_bootdump)
{
	struct shannon_modem *mdm = sc->mdm;
	struct shannon_ipc_ring *ring;
	bool is_fmt;
	u32 max_payload, nframes, frame_idx;
	u8 pkt_id = 0;
	size_t copied = 0;
	u8 *kbuf = NULL;
	int ret = 0;

	if (!count)
		return 0;

	if (!is_bootdump) {
		unsigned long grace_end;

		if (unlikely(READ_ONCE(mdm->state) != STATE_ONLINE ||
			     !shannon_ipc_is_active(mdm)))
			return -EPERM;

		if (unlikely(!READ_ONCE(mdm->init_end_sent)))
			return -EAGAIN;

		grace_end = mdm->init_end_jiffies +
			    msecs_to_jiffies(SHANNON_INIT_END_GRACE_MS);
		if (unlikely(time_before(jiffies, grace_end)))
			msleep(jiffies_to_msecs(grace_end - jiffies));
	}

	is_fmt = !is_bootdump && shannon_ch_uses_fmt_ring(sc->ch);
	ring = is_fmt ? &mdm->fmt_ring : &mdm->raw_ring;
	max_payload = is_bootdump ? SHANNON_BOOT_MAX_CHUNK : SHANNON_SIT_MAX_PAYLOAD;

	if (is_bootdump && count > SHANNON_SIT_MAX_PAYLOAD) {
		kbuf = kvmalloc(min_t(size_t, count, max_payload), GFP_KERNEL);
		if (!kbuf)
			return -ENOMEM;
	}

	mutex_lock(&mdm->ipc_tx_mutex);
	if (!kbuf)
		kbuf = mdm->ipc_tx_bounce;

	nframes = is_bootdump ? 1 : DIV_ROUND_UP(count, max_payload);
	if (!is_bootdump && nframes > 1)
		pkt_id = (++sc->pkt_id) & SHANNON_SIT_PKT_ID_MASK;

	frame_idx = 0;
	while (copied < count) {
		struct shannon_sit_hdr hdr;
		u32 chunk = (u32)min_t(size_t, count - copied, max_payload);
		u32 raw_len = SHANNON_SIT_HDR_SIZE + chunk;
		u32 pad_len = ALIGN(raw_len, 8) - raw_len;
		u16 cfg;

		if (copy_from_user(kbuf, buf + copied, chunk)) {
			ret = -EFAULT;
			break;
		}

		if (is_bootdump || nframes == 1) {
			cfg = SHANNON_SIT_CFG_SINGLE;
		} else if (frame_idx < nframes - 1) {
			cfg = ((SHANNON_SIT_START_BIT | pkt_id) << 8) |
			      ((nframes - 1 - frame_idx) & 0xFFU);
		} else {
			cfg = (SHANNON_SIT_LAST_BIT | pkt_id) << 8;
		}

		hdr.sync = cpu_to_le16(SHANNON_SIT_SYNC);
		hdr.seq = cpu_to_le16(++sc->frame_seq);
		hdr.cfg = cpu_to_le16(cfg);
		hdr.len = cpu_to_le16((u16)raw_len);
		hdr.ch_id = sc->ch;
		hdr.ch_seq = ++sc->ch_seq;
		hdr.reserved = 0;

		ret = shannon_ring_write_frame(ring, &hdr, kbuf, chunk, pad_len);
		if (ret)
			break;

		copied += chunk;
		frame_idx++;
	}

	mutex_unlock(&mdm->ipc_tx_mutex);

	if (kbuf != mdm->ipc_tx_bounce)
		kvfree(kbuf);

	if (ret)
		return ret;

	/* Boot/dump frames on ch 241/242 are polled by CP without a doorbell. */
	if (!is_bootdump)
		shannon_send_ap2cp_irq(mdm, SHM_DATA_MASK(is_fmt ?
							  SHM_MASK_SEND_FMT :
							  SHM_MASK_SEND_RAW));

	return (ssize_t)count;
}

static void shannon_ipc_reassemble(struct shannon_cdev *sc,
				   struct sk_buff *skb, u16 cfg)
{
	u8 ctrl = (u8)(cfg >> 8);
	u8 pkt_id = ctrl & SHANNON_SIT_PKT_ID_MASK;
	struct sk_buff_head *fqs, *fq;
	struct sk_buff *assembled, *frag;
	u32 total_len = 0;

	if ((ctrl & (SHANNON_SIT_START_BIT | SHANNON_SIT_LAST_BIT)) ==
	    (SHANNON_SIT_START_BIT | SHANNON_SIT_LAST_BIT)) {
		shannon_cdev_deliver_skb(sc, skb);
		return;
	}

	fqs = READ_ONCE(sc->frag_q);
	if (unlikely(!fqs)) {
		unsigned int i;

		fqs = devm_kcalloc(sc->mdm->dev, SHANNON_SIT_MAX_FRAG_IDS,
				   sizeof(*fqs), GFP_ATOMIC);
		if (!fqs) {
			dev_kfree_skb_any(skb);
			return;
		}
		for (i = 0; i < SHANNON_SIT_MAX_FRAG_IDS; i++)
			skb_queue_head_init(&fqs[i]);
		/* Order queue initialization before publishing frag_q. */
		smp_store_release(&sc->frag_q, fqs);
	}
	fq = &fqs[pkt_id];

	if (skb_queue_len(fq) >= SHANNON_SIT_MAX_FRAG_QLEN) {
		skb_queue_purge(fq);
		dev_kfree_skb_any(skb);
		return;
	}

	skb_queue_tail(fq, skb);
	if (!(ctrl & SHANNON_SIT_LAST_BIT))
		return;

	skb_queue_walk(fq, frag)
		total_len += frag->len;

	assembled = alloc_skb(total_len, GFP_ATOMIC);
	if (!assembled) {
		skb_queue_purge(fq);
		return;
	}

	while ((frag = skb_dequeue(fq)) != NULL) {
		skb_put_data(assembled, frag->data, frag->len);
		dev_consume_skb_any(frag);
	}

	shannon_cdev_deliver_skb(sc, assembled);
}

static int shannon_ipc_drain_ring(struct shannon_modem *mdm,
				  struct shannon_ipc_ring *ring, int budget)
{
	u32 head, tail, usage;
	int rcvd = 0;

	head = READ_ONCE(*ring->rx_head);
	tail = READ_ONCE(*ring->rx_tail);
	if (head == tail)
		return 0;

	if (unlikely(head >= ring->rx_size || tail >= ring->rx_size)) {
		dev_err_ratelimited(mdm->dev, "invalid IPC RX ptrs h=%u t=%u sz=%u\n",
				    head, tail, ring->rx_size);
		return 0;
	}

	dma_rmb();

	while (rcvd < budget) {
		struct shannon_sit_hdr hdr;
		struct shannon_cdev *sc;
		struct sk_buff *skb;
		u16 sync, cfg, len;
		u32 wire_len, payload_len, payload_off;

		usage = shannon_circ_usage(ring->rx_size, head, tail);
		if (usage < SHANNON_SIT_HDR_SIZE)
			break;

		shannon_circ_read(ring->rx_buf, ring->rx_size, tail, &hdr,
				  SHANNON_SIT_HDR_SIZE);
		sync = le16_to_cpu(hdr.sync);
		cfg = le16_to_cpu(hdr.cfg);
		len = le16_to_cpu(hdr.len);
		wire_len = ALIGN(len, 8);

		if (unlikely(sync != SHANNON_SIT_SYNC ||
			     len < SHANNON_SIT_HDR_SIZE ||
			     wire_len > usage)) {
			dev_err_ratelimited(mdm->dev,
					    "corrupt SIT frame sync=0x%04x len=%u usage=%u\n",
					    sync, len, usage);
			tail = head;
			break;
		}

		payload_len = len - SHANNON_SIT_HDR_SIZE;
		payload_off = shannon_circ_adv(ring->rx_size, tail,
					       SHANNON_SIT_HDR_SIZE);

		sc = mdm->ch_to_cdev[hdr.ch_id];
		if (!sc && hdr.ch_id == EXYNOS_CH_ID_DUMP)
			sc = mdm->boot_cdev;

		if (sc && payload_len) {
			skb = napi_alloc_skb(&mdm->napi, payload_len);
			if (unlikely(!skb))
				break;

			shannon_circ_read(ring->rx_buf, ring->rx_size,
					  payload_off,
					  skb_put(skb, payload_len),
					  payload_len);

			if (atomic_cmpxchg(&mdm->mark_skb_wakeup, 1, 0) == 1)
				pm_wakeup_ws_event(mdm->rx_ws, 100, true);

			if (shannon_ch_uses_fmt_ring(hdr.ch_id))
				shannon_ipc_reassemble(sc, skb, cfg);
			else
				shannon_cdev_deliver_skb(sc, skb);
		}

		tail = shannon_circ_adv(ring->rx_size, tail, wire_len);
		rcvd++;
	}

	if (tail != READ_ONCE(*ring->rx_tail)) {
		/* Order payload reads before releasing rx_tail space to CP. */
		smp_store_release(ring->rx_tail, tail);
	}

	return rcvd;
}

int shannon_ipc_rx_poll(struct shannon_modem *mdm, int budget)
{
	int work_done = 0;

	if (budget <= 0)
		return 0;

	work_done += shannon_ipc_drain_ring(mdm, &mdm->fmt_ring, budget);
	if (work_done < budget)
		work_done += shannon_ipc_drain_ring(mdm, &mdm->raw_ring,
						    budget - work_done);

	return work_done;
}
