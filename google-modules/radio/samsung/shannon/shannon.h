/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Core definitions for the clean-slate Samsung Shannon S5123/S5300 modem
 * driver on Google GS101 platforms.
 */

#ifndef __SHANNON_H__
#define __SHANNON_H__

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/notifier.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <dt-bindings/soc/google/exynos-cpif.h>
#include <linux/exynos-pci-ctrl.h>
#include <linux/exynos-pci-noti.h>
#include <soc/google/modem_notifier.h>
#if IS_ENABLED(CONFIG_GS_S2MPU)
#include <soc/google/s2mpu.h>
#endif

#include "shannon_uapi.h"

/* External Exynos PCIe RC driver APIs */
extern int exynos_pcie_register_event(struct exynos_pcie_register_event *reg);
extern int exynos_pcie_deregister_event(struct exynos_pcie_register_event *reg);
extern void exynos_pcie_rc_dump_all_status(int ch_num);
extern bool exynos_pcie_rc_get_cpl_timeout_state(int ch_num);
extern void exynos_pcie_rc_set_cpl_timeout_state(int ch_num, bool recovery);
extern bool exynos_pcie_rc_get_sudden_linkdown_state(int ch_num);
extern void exynos_pcie_rc_set_sudden_linkdown_state(int ch_num, bool recovery);
extern void exynos_pcie_rc_force_linkdown_work(int ch_num);
extern int exynos_pcie_rc_chk_link_status(int ch_num);
extern int exynos_pcie_poweron(int ch_num, int spd, int width);
extern int exynos_pcie_poweroff(int ch_num);
extern void exynos_pcie_set_perst_gpio(int ch_num, bool on);
extern void exynos_pcie_set_ready_cto_recovery(int ch_num);
extern int exynos_pcie_set_msi_ctrl_addr(int num, u64 msi_ctrl_addr);
extern int exynos_pcie_rc_change_link_speed(int ch_num, int target_speed);

/* AoC voice-call PCIe DMA window (4K aligned) */
#define SHANNON_AOC_WIN_START		0x195FD000UL
#define SHANNON_AOC_WIN_SIZE		0x3000U

/* SHMEM_IPC magic values (PROTOCOL_SIT) */
#define SHM_MAGIC_OFF			0x00000000U
#define SHM_MAGIC_BOOT			0x0000BDBDU
#define SHM_MAGIC_DUMP			0x0000BDBDU
#define SHM_MAGIC_IPC			0x000000AAU

/* SHMEM_IPC bootlog region */
#define SHM_BOOTLOG_OFFSET		0x0C00U
#define SHM_BOOTLOG_SIZE		0x01FFU
#define SHM_BOOTLOG_HDR_SIZE		4U

/* AP capability word 0 bits */
#define SHANNON_AP_CAP0_PKTPROC_UL	BIT(0)
#define SHANNON_AP_CAP0_CH_EXT		BIT(1)
#define SHANNON_AP_CAP0_DEFAULT		(SHANNON_AP_CAP0_PKTPROC_UL | \
					 SHANNON_AP_CAP0_CH_EXT)

/* 16-bit ap2cp_msg / cp2ap_msg encoding */
#define SHM_INT_VALID			0x0080U
#define SHM_CMD_VALID			0x0040U
#define SHM_MASK_SEND_RAW		0x0001U
#define SHM_MASK_SEND_DATA		0x0001U
#define SHM_MASK_SEND_FMT		0x0002U
#define SHM_MASK_RES_ACK_RAW		0x0004U
#define SHM_MASK_RES_ACK_FMT		0x0008U
#define SHM_MASK_REQ_ACK_RAW		0x0010U
#define SHM_MASK_REQ_ACK_FMT		0x0020U

#define SHM_CMD_INIT_START		0x01U
#define SHM_CMD_INIT_END		0x02U
#define SHM_CMD_KERNEL_PANIC		0x06U
#define SHM_CMD_CRASH_RESET		0x07U
#define SHM_CMD_PHONE_START		0x08U
#define SHM_CMD_CRASH_EXIT		0x09U
#define SHM_CMD_PIF_INIT_DONE		0x0DU

#define SHM_CMD_MASK(c)			(SHM_INT_VALID | SHM_CMD_VALID | ((c) & 0x3FU))
#define SHM_DATA_MASK(m)		(SHM_INT_VALID | ((m) & 0x3FU))
#define SHM_IS_VALID(v)			(((v) & SHM_INT_VALID) != 0)
#define SHM_IS_CMD(v)			(((v) & (SHM_INT_VALID | SHM_CMD_VALID)) == \
					 (SHM_INT_VALID | SHM_CMD_VALID))
#define SHM_CMD_CODE(v)			((v) & 0x3FU)

/* Raw cp2ap_united_status flow-control bit on PCIe MSI vector 1 */
#define SHM_FLOWCTL_BIT			BIT(2)

/* PCIe BAR0 doorbell vector encoding */
#define SHANNON_DB_VEC(x)		((x) | 0x10000U)
#define SHANNON_MSI_COUNT		4

/* SIT 12-byte wire header */
#define SHANNON_SIT_SYNC		0xABCDU
#define SHANNON_SIT_HDR_SIZE		12U
#define SHANNON_SIT_MAX_FRAME		SZ_2K
#define SHANNON_SIT_MAX_PAYLOAD		(SHANNON_SIT_MAX_FRAME - SHANNON_SIT_HDR_SIZE)
#define SHANNON_SIT_CFG_SINGLE		0xC000U
#define SHANNON_SIT_START_BIT		0x80U
#define SHANNON_SIT_LAST_BIT		0x40U
#define SHANNON_SIT_PKT_ID_MASK		0x3FU
#define SHANNON_SIT_MAX_FRAG_IDS	64U
#define SHANNON_SIT_MAX_FRAG_QLEN	64U
#define SHANNON_MAX_CDEV_RXQ		2048U

struct shannon_sit_hdr {
	__le16 sync;
	__le16 seq;
	__le16 cfg;
	__le16 len;
	u8 ch_id;
	u8 ch_seq;
	__le16 reserved;
} __packed;

/* PktProc DL v2 structures (static HW IOCC sktbuf mode) */
#define PKTPROC_DL_MAX_QUEUES		4
#define PKTPROC_DL_DESC_HEAD		BIT(7)
#define PKTPROC_DL_DESC_RINGEND		BIT(3)
#define PKTPROC_STATUS_DONE		BIT(0)
#define PKTPROC_STATUS_TCPCF		BIT(2)
#define PKTPROC_STATUS_IPCSF		BIT(3)
#define PKTPROC_STATUS_IGNR		BIT(4)
#define PKTPROC_STATUS_TCPC		BIT(5)
#define PKTPROC_STATUS_IPCS		BIT(6)

struct pktproc_dl_q_info {
	u32 cp_desc_pbase;
	u32 num_desc;
	u32 cp_buff_pbase;
	u32 fore_ptr;
	u32 rear_ptr;
} __packed;

struct pktproc_dl_info {
	u32 num_queues:4,
	    desc_mode:2,
	    irq_mode:2,
	    max_packet_size:16,
	    reserved:8;
	struct pktproc_dl_q_info q_info[PKTPROC_DL_MAX_QUEUES];
} __packed;

struct pktproc_dl_desc {
	u64 cp_data_paddr:36,
	    reserved0:4,
	    control:8,
	    status:8,
	    lro:5,
	    clat:2,
	    reserved1:1;
	u16 length;
	u16 filter_result;
	u16 information;
	u8 channel_id;
	u8 reserved2:4,
	   itg:2,
	   reserved3:2;
} __packed;

/* PktProc UL 2-queue structures (static HW IOCC + S5123 EVT1 +76B pad) */
#define PKTPROC_UL_QUEUES		2
#define PKTPROC_UL_Q_HIPRIO		0
#define PKTPROC_UL_Q_NORM		1
#define PKTPROC_UL_END_BIT_AP		0
#define PKTPROC_UL_EVT1_PAD		76U

struct pktproc_ul_q_info {
	u32 cp_desc_pbase;
	u32 num_desc;
	u32 cp_buff_pbase;
	u32 fore_ptr;
	u32 rear_ptr;
} __packed;

struct pktproc_ul_info {
	u32 num_queues:4,
	    mode:4,
	    max_packet_size:16,
	    end_bit_owner:1,
	    reserved1:7;
	u32 cp_quota:16,
	    reserved2:16;
	struct pktproc_ul_q_info q_info[PKTPROC_UL_QUEUES];
} __packed;

struct pktproc_ul_desc {
	u32 data_size:20,
	    reserved1:12;
	u32 total_pkt_size:20,
	    reserved2:12;
	u64 sktbuf_point:36,
	    reserved3:12,
	    ap2cp_pbp_info:16;
	u32 last_desc:1,
	    reserved4:31;
	u32 hw_set:1,
	    seg_on:1,
	    reserved5:2,
	    segment:2,
	    reserved6:2,
	    lcid:8,
	    ap2cp_info_pp:16;
	u32 reserved7;
	u32 reserved8;
} __packed;

/* Active GS101 GPIOs (CONFIG_CP_WRESET_WA always active on GS101) */
enum shannon_gpio_id {
	SHANNON_GPIO_CP_PWR		= 0,
	SHANNON_GPIO_NRESET		= 1,
	SHANNON_GPIO_AP2CP_WAKEUP	= 2,
	SHANNON_GPIO_DUMP_NOTI		= 3,
	SHANNON_GPIO_AP_ACTIVE		= 4,
	SHANNON_GPIO_PS_HOLD		= 5,
	SHANNON_GPIO_CP2AP_WAKEUP	= 6,
	SHANNON_GPIO_CP_ACTIVE		= 7,
	SHANNON_GPIO_MAX,
};

struct shannon_shm_region {
	phys_addr_t pbase;
	u32 size;
	void *vbase;
	bool cached;
	bool valid;
	bool vmapped;
};

struct shannon_ipc_ring {
	u32 *tx_head;
	u32 *tx_tail;
	u32 *rx_head;
	u32 *rx_tail;
	u8 *tx_buf;
	u8 *rx_buf;
	u32 tx_size;
	u32 rx_size;
	spinlock_t tx_lock;
};

struct shannon_dl_ring {
	struct pktproc_dl_info *info;
	struct pktproc_dl_q_info *q_info;
	struct pktproc_dl_desc *desc;
	u8 *buff;
	u32 cp_desc_pbase;
	u32 cp_buff_pbase;
	u32 num_desc;
	u32 max_pkt_size;
	u32 done_ptr;
	bool active;
};

struct shannon_ul_queue {
	struct pktproc_ul_q_info *q_info;
	struct pktproc_ul_desc *desc;
	u8 *buff;
	u32 cp_desc_pbase;
	u32 cp_buff_pbase;
	u32 num_desc;
	u32 done_ptr;
	u64 tx_bytes;
	bool busy;
	spinlock_t lock;
};

struct shannon_ul_ring {
	struct pktproc_ul_info *info;
	struct shannon_ul_queue q[PKTPROC_UL_QUEUES];
	u32 max_pkt_size;
	u32 pad_bytes;
	u32 end_bit_owner;
	u32 cp_quota;
	bool active;
};

struct shannon_dump_cursor {
	const u8 *base;
	u32 size;
	u32 pos;
	bool active;
};

struct shannon_modem;

struct shannon_cdev {
	struct shannon_modem *mdm;
	char name[32];
	u8 ch;
	u32 format;
	u32 io_type;
	u32 attrs;
	struct cdev cdev;
	struct device *dev;
	atomic_t opened;
	wait_queue_head_t wq;
	struct sk_buff_head rx_q;
	struct sk_buff_head *frag_q;
	struct mutex read_lock;
	struct shannon_dump_cursor dump;
	u16 frame_seq;
	u8 ch_seq;
	u8 pkt_id;
};

struct shannon_net_priv {
	struct shannon_modem *mdm;
	struct net_device *ndev;
	u8 ch;
	bool active;
	struct list_head active_node;
};

struct shannon_power_stats {
	u64 count;
	u64 duration_usec;
	u64 last_entry_usec;
	u64 last_exit_usec;
	bool suspended;
};

#define SHANNON_PCIE_HIST_LEN		10
#define SHANNON_MAX_CDEVS		32
#define SHANNON_PDP_CH_BASE		EXYNOS_CH_EX_ID_PDP_0
#define SHANNON_PDP_CH_COUNT		31

/* TX flow-control stop reasons */
#define SHANNON_TX_STOP_CP_FLOW		BIT(0)
#define SHANNON_TX_STOP_UL_Q0		BIT(1)
#define SHANNON_TX_STOP_UL_Q1		BIT(2)

struct shannon_modem {
	struct device *dev;
	const char *name;

	/* Shared memory & S2MPU */
	struct shannon_shm_region shm[MAX_CP_SHMEM];
	u8 *ipc_base;
	u32 ipc_size;
#if IS_ENABLED(CONFIG_GS_S2MPU)
	struct s2mpu_info *s2mpu;
#endif
	bool s2mpu_opened;

	/* DT configuration */
	int pcie_ch_num;
	u32 pci_db_addr;
	int spi_bus_num;
	bool cp2ap_active_not_alive;
	u32 int_ap2cp_msg;
	u32 int_ap2cp_link_ack;
	u32 offset_srinfo_ptr;
	u32 offset_cap_ptr;
	u32 offset_boot_ind;
	u32 srinfo_offset;
	u32 srinfo_size;
	u32 cap_offset;
	u32 off_ap2cp_msg;
	u32 off_cp2ap_msg;
	u32 off_ap2cp_status;
	u32 off_cp2ap_status;
	u32 off_kerneltime;
	u32 off_handover;
	u32 sbi_crash_mask;
	u32 sbi_crash_pos;
	u32 sbi_ds_mask;
	u32 sbi_ds_pos;
	u32 sbi_kt_sec_mask;
	u32 sbi_kt_sec_pos;
	u32 sbi_kt_usec_mask;
	u32 sbi_kt_usec_pos;
	u64 pktproc_cp_base;
	u32 dl_info_off;
	u32 dl_desc_off;
	u32 dl_buff_off;
	u32 dl_buff_size;
	u32 dl_max_pkt_size;
	u32 ul_info_off;
	u32 ul_desc_off;
	u32 ul_buff_off;
	u32 ul_buff_size;
	u32 ul_max_pkt_size;
	bool ul_pad_required;

	/* Unified lifecycle & link synchronization */
	struct mutex state_mutex;
	spinlock_t doorbell_lock;
	spinlock_t pm_lock;
	spinlock_t stats_lock;
	enum modem_state state;
	bool link_up;
	bool link_transitioning;
	bool doorbell_pending;
	u16 pending_msg_mask;
	bool pcie_registered;
	bool cp_reset_required;
	bool voice_call_on;
	bool device_reboot;
	bool pm_suspended;
	bool pm_resume_pending;
	int pm_resume_gpio_val;
	atomic_t dump_toggle_issued;
	atomic_t forced_crash;
	atomic_t mark_skb_wakeup;
	unsigned long init_end_jiffies;
	bool init_end_sent;

	/* GPIOs & IRQs */
	int gpios[SHANNON_GPIO_MAX];
	int wakeup_irq;
	int active_irq;
	bool wakeup_irq_requested;
	bool active_irq_requested;
	bool wakeup_irq_enabled;
	bool active_irq_enabled;
	struct irq_chip *wakeup_irq_chip;

	/* PCIe endpoint & MSI state */
	struct pci_driver pci_drv;
	struct pci_dev *pdev;
	void __iomem *doorbell_addr;
	u32 db_bar0_val;
	struct pci_saved_state *pci_saved;
	bool pci_rtos_saved;
	struct exynos_pcie_register_event pcie_event;
	int msi_irq_base;
	bool msi_requested;
	bool msi_enabled;
	u32 linkdown_cnt_all;
	u32 cto_cnt_all;
	u32 linkdown_retry;
	u32 cto_retry;
	u32 linkdown_hist[SHANNON_PCIE_HIST_LEN];
	u32 linkdown_hist_cnt;
	u32 cto_hist[SHANNON_PCIE_HIST_LEN];
	u32 cto_hist_cnt;

	/* Workqueues, timers, completions, wakeup sources */
	struct workqueue_struct *wq;
	struct work_struct wakeup_work;
	struct work_struct sleep_work;
	struct work_struct cmd_work;
	struct work_struct crash_work;
	struct work_struct voice_on_work;
	struct work_struct voice_off_work;
	struct work_struct pcie_speed_work;
	struct timer_list crash_ack_timer;
	struct hrtimer ul_timer;
	struct completion init_cmpl;
	struct wakeup_source *pcie_ws;
	struct wakeup_source *wrst_ws;
	struct wakeup_source *rx_ws;
	u64 ul_last_flush_ns;
	u32 ul_coalesce_us;
	atomic64_t bw_bytes;
	unsigned long bw_sample_jiffies;
	u8 bw_low_ticks;
	bool pcie_high_perf;
	int ds_detect;

	/* Pending CP->AP command mailbox */
	atomic_t pending_cmd;

	/* Crash reason & power stats */
	struct crash_reason crash_reason;
	struct shannon_power_stats pwr_stats;

	/* Notifiers */
	struct notifier_block pm_nb;
	struct notifier_block reboot_nb;
	struct notifier_block panic_nb;
	struct notifier_block voice_nb;
	struct notifier_block force_crash_nb;

	/* Legacy IPC & PktProc rings */
	struct shannon_ipc_ring fmt_ring;
	struct shannon_ipc_ring raw_ring;
	struct shannon_dl_ring dl;
	struct shannon_ul_ring ul;
	u8 ipc_tx_bounce[SHANNON_SIT_MAX_FRAME];
	struct mutex ipc_tx_mutex;

	/* NAPI & netdevs */
	struct net_device *dummy_ndev;
	struct napi_struct napi;
	bool napi_added;
	bool napi_enabled;
	struct net_device *pdp_ndevs[SHANNON_PDP_CH_COUNT];
	struct list_head active_ndevs;
	spinlock_t active_ndevs_lock;
	unsigned long tx_flow_flags;

	/* Character devices */
	dev_t chrdev_base;
	struct class *chrdev_class;
	struct shannon_cdev *cdevs[SHANNON_MAX_CDEVS];
	unsigned int num_cdevs;
	struct shannon_cdev *ch_to_cdev[IOD_CH_ID_MAX];
	struct shannon_cdev *boot_cdev;

	/* TOE stub */
	struct miscdevice toe_misc;
	bool toe_registered;
	bool clat_hal_ready;
	u32 clat_ifaces_num;
};

/* Circular buffer helpers */
static inline u32 shannon_circ_usage(u32 size, u32 head, u32 tail)
{
	return (head >= tail) ? (head - tail) : (size - tail + head);
}

static inline u32 shannon_circ_space(u32 size, u32 head, u32 tail)
{
	return (head < tail) ? (tail - head - 1) : (size + tail - head - 1);
}

static inline u32 shannon_circ_adv(u32 size, u32 ptr, u32 delta)
{
	u32 next = ptr + delta;

	while (next >= size)
		next -= size;
	return next;
}

static inline const char *shannon_state_str(enum modem_state st)
{
	static const char * const names[] = {
		[STATE_OFFLINE]		= "OFFLINE",
		[STATE_CRASH_RESET]	= "CRASH_RESET",
		[STATE_CRASH_EXIT]	= "CRASH_EXIT",
		[STATE_BOOTING]		= "BOOTING",
		[STATE_ONLINE]		= "ONLINE",
		[STATE_NV_REBUILDING]	= "NV_REBUILDING",
		[STATE_LOADER_DONE]	= "LOADER_DONE",
		[STATE_SIM_ATTACH]	= "SIM_ATTACH",
		[STATE_SIM_DETACH]	= "SIM_DETACH",
		[STATE_CRASH_WATCHDOG]	= "WDT_RESET",
		[STATE_RESET]		= "RESET",
	};

	if ((unsigned int)st >= ARRAY_SIZE(names))
		return "UNKNOWN";
	return names[st];
}

/* SHM & S2MPU (shannon_shm.c) */
int shannon_shm_init(struct shannon_modem *mdm);
void shannon_shm_cleanup(struct shannon_modem *mdm);
int shannon_s2mpu_open_all(struct shannon_modem *mdm);
int shannon_s2mpu_restore(struct shannon_modem *mdm);

/* SPI9 bootloader (shannon_spi.c) */
int shannon_spi_register(void);
void shannon_spi_unregister(void);
int shannon_spi_load_image(struct shannon_modem *mdm, unsigned long user_arg);

/* PCIe Ch0 endpoint, BAR0 doorbell, MSI (shannon_pcie.c) */
int shannon_pcie_register_ep(struct shannon_modem *mdm);
void shannon_pcie_unregister_ep(struct shannon_modem *mdm);
int shannon_pcie_request_msis(struct shannon_modem *mdm);
void shannon_pcie_free_msis(struct shannon_modem *mdm);
void shannon_pcie_set_msi_irq(struct shannon_modem *mdm, bool enable);
void shannon_pcie_first_save_state(struct shannon_modem *mdm);
void shannon_pcie_save_state(struct shannon_modem *mdm);
void shannon_pcie_restore_state(struct shannon_modem *mdm, bool boot_on);
void shannon_pcie_l1ss_ctrl(struct shannon_modem *mdm, bool enable);
int shannon_pcie_ring_doorbell(struct shannon_modem *mdm, u32 int_num, bool verify);

/* Unified PM, GPIO, lifecycle state machine (shannon_pm.c) */
int shannon_pm_init(struct shannon_modem *mdm);
void shannon_pm_cleanup(struct shannon_modem *mdm);
int shannon_send_ap2cp_irq(struct shannon_modem *mdm, u16 mask);
int shannon_power_on(struct shannon_modem *mdm);
int shannon_power_off(struct shannon_modem *mdm);
int shannon_power_reset(struct shannon_modem *mdm);
int shannon_power_reset_dump(struct shannon_modem *mdm, bool silent);
int shannon_silent_reset(struct shannon_modem *mdm);
int shannon_start_normal_boot(struct shannon_modem *mdm);
int shannon_complete_normal_boot(struct shannon_modem *mdm);
int shannon_start_dump_boot(struct shannon_modem *mdm);
int shannon_trigger_cp_crash(struct shannon_modem *mdm, u32 reason, const char *msg);
void shannon_handle_cp_crash(struct shannon_modem *mdm, enum modem_state new_state,
			     u32 reason, const char *msg);
void shannon_set_state(struct shannon_modem *mdm, enum modem_state new_state);
void shannon_set_kerneltime(struct shannon_modem *mdm);
void shannon_bw_account(struct shannon_modem *mdm, u64 bytes);
int shannon_suspend_noirq(struct device *dev);
int shannon_resume_noirq(struct device *dev);

/* Legacy IPC & SIT framing (shannon_ipc.c) */
int shannon_ipc_init(struct shannon_modem *mdm);
void shannon_ipc_reset_rings(struct shannon_modem *mdm);
void shannon_ipc_init_ctrl_msgs(struct shannon_modem *mdm);
void shannon_ipc_set_magic(struct shannon_modem *mdm, u32 magic, u32 access);
bool shannon_ipc_is_active(struct shannon_modem *mdm);
bool shannon_ipc_tx_pending(struct shannon_modem *mdm);
void shannon_ipc_write_crash_type(struct shannon_modem *mdm, u32 type);
u16 shannon_ipc_read_cp2ap_msg(struct shannon_modem *mdm);
u32 shannon_ipc_read_cp2ap_status(struct shannon_modem *mdm);
void shannon_ipc_cmd_work(struct work_struct *work);
ssize_t shannon_ipc_write_user(struct shannon_cdev *sc, const char __user *buf,
			       size_t count, bool is_bootdump);
int shannon_ipc_rx_poll(struct shannon_modem *mdm, int budget);

/* Character devices & TOE (shannon_cdev.c) */
int shannon_cdevs_init(struct shannon_modem *mdm);
void shannon_cdevs_cleanup(struct shannon_modem *mdm);
void shannon_cdevs_wake_all(struct shannon_modem *mdm);
void shannon_cdevs_purge_all(struct shannon_modem *mdm);
void shannon_cdev_deliver_skb(struct shannon_cdev *sc, struct sk_buff *skb);

/* PktProc DL v2 & UL 2Q (shannon_pktproc.c) */
int shannon_pktproc_setup(struct shannon_modem *mdm);
void shannon_pktproc_cleanup(struct shannon_modem *mdm);
int shannon_pktproc_dl_init(struct shannon_modem *mdm);
int shannon_pktproc_ul_init(struct shannon_modem *mdm);
void shannon_pktproc_quiesce(struct shannon_modem *mdm);
bool shannon_pktproc_ul_pending(struct shannon_modem *mdm);
int shannon_pktproc_dl_poll(struct shannon_modem *mdm, int budget);
netdev_tx_t shannon_pktproc_ul_xmit(struct shannon_modem *mdm,
				    struct net_device *ndev, u8 ch,
				    struct sk_buff *skb);

/* Network devices & NAPI (shannon_net.c) */
int shannon_net_init(struct shannon_modem *mdm);
void shannon_net_cleanup(struct shannon_modem *mdm);
void shannon_net_update_flowctrl(struct shannon_modem *mdm, unsigned long bit, bool stop);
void shannon_net_stop_all(struct shannon_modem *mdm);
int shannon_napi_poll(struct napi_struct *napi, int budget);

#endif /* __SHANNON_H__ */
