/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Userspace ABI definitions for the Samsung Shannon S5123/S5300 modem driver.
 * Preserves binary compatibility with stock Pixel GS101 cbd, sitril, and
 * shared_modem_platform daemons.
 */

#ifndef __SHANNON_UAPI_H__
#define __SHANNON_UAPI_H__

#include <linux/ioctl.h>
#include <linux/types.h>

#define SHANNON_CPIF_VERSION_STR	"CPIF-20220408R1"
#define SHANNON_WAKEPKT_MARK		0x80000000U

#define IOCTL_MAGIC			'o'

#define IOCTL_POWER_ON			_IO(IOCTL_MAGIC, 0x19)
#define IOCTL_POWER_OFF			_IO(IOCTL_MAGIC, 0x20)

enum cp_boot_mode {
	CP_BOOT_MODE_NORMAL		= 0,
	CP_BOOT_MODE_DUMP		= 1,
	CP_BOOT_RE_INIT			= 2,
	CP_BOOT_MODE_SILENT		= 3,
	CP_BOOT_REQ_CP_RAM_LOGGING	= 5,
	CP_BOOT_MODE_MANUAL		= 7,
	CP_BOOT_EXT_BAAW		= 11,
	MAX_CP_BOOT_MODE,
};

struct boot_mode {
	enum cp_boot_mode idx;
};

#define IOCTL_POWER_RESET		_IOW(IOCTL_MAGIC, 0x21, struct boot_mode)
#define IOCTL_START_CP_BOOTLOADER	_IOW(IOCTL_MAGIC, 0x22, struct boot_mode)
#define IOCTL_COMPLETE_NORMAL_BOOTUP	_IO(IOCTL_MAGIC, 0x23)
#define IOCTL_GET_CP_STATUS		_IO(IOCTL_MAGIC, 0x27)
#define IOCTL_START_CP_DUMP		_IO(IOCTL_MAGIC, 0x32)
#define IOCTL_TRIGGER_CP_CRASH		_IO(IOCTL_MAGIC, 0x34)
#define IOCTL_TRIGGER_KERNEL_PANIC	_IO(IOCTL_MAGIC, 0x35)

struct cp_image {
	unsigned long long binary;
	u32 size;
	u32 m_offset;
	u32 b_offset;
	u32 mode;
	u32 len;
} __packed;

#define IOCTL_LOAD_CP_IMAGE		_IOW(IOCTL_MAGIC, 0x40, struct cp_image)

struct gnss_image {
	u32 firmware_size;
	u32 offset;
	char __user *firmware_bin;
} __packed;

#define IOCTL_LOAD_GNSS_IMAGE		_IOW(IOCTL_MAGIC, 0x41, struct gnss_image)
#define IOCTL_READ_GNSS_IMAGE		_IOR(IOCTL_MAGIC, 0x42, struct gnss_image)

#define IOCTL_GET_SRINFO		_IO(IOCTL_MAGIC, 0x45)
#define IOCTL_SET_SRINFO		_IO(IOCTL_MAGIC, 0x46)
#define IOCTL_GET_CP_BOOTLOG		_IO(IOCTL_MAGIC, 0x47)
#define IOCTL_CLR_CP_BOOTLOG		_IO(IOCTL_MAGIC, 0x48)

#define IOCTL_MIF_LOG_DUMP		_IO(IOCTL_MAGIC, 0x51)

enum cp_log_dump_index {
	LOG_IDX_SHMEM			= 0,
	LOG_IDX_VSS			= 1,
	LOG_IDX_ACPM			= 2,
	LOG_IDX_CP_BTL			= 3,
	LOG_IDX_DATABUF_DL		= 4,
	LOG_IDX_DATABUF_UL		= 5,
	LOG_IDX_L2B			= 6,
	LOG_IDX_DDM			= 7,
	MAX_LOG_DUMP_IDX,
};

struct cp_log_dump {
	char name[32];
	enum cp_log_dump_index idx;
	u32 size;
} __packed;

#define IOCTL_GET_LOG_DUMP		_IOWR(IOCTL_MAGIC, 0x52, struct cp_log_dump)

struct modem_sec_req {
	u32 mode;
	u32 param2;
	u32 param3;
	u32 param4;
} __packed;

#define IOCTL_REQ_SECURITY		_IOW(IOCTL_MAGIC, 0x53, struct modem_sec_req)

#define CP_CRASH_INFO_SIZE		512
#define CP_CRASH_TAG			"CP Crash "

enum crash_type {
	CRASH_REASON_CP_ACT_CRASH			= 0,
	CRASH_REASON_RIL_MNR				= 1,
	CRASH_REASON_RIL_REQ_FULL			= 2,
	CRASH_REASON_RIL_PHONE_DIE			= 3,
	CRASH_REASON_RIL_RSV_MAX			= 4,
	CRASH_REASON_USER				= 5,
	CRASH_REASON_MIF_TX_ERR				= 6,
	CRASH_REASON_MIF_RIL_BAD_CH			= 7,
	CRASH_REASON_MIF_RX_BAD_DATA			= 8,
	CRASH_REASON_RIL_TRIGGER_CP_CRASH		= 9,
	CRASH_REASON_MIF_FORCED				= 10,
	CRASH_REASON_CP_WDOG_CRASH			= 11,
	CRASH_REASON_MIF_RSV_MAX			= 12,
	CRASH_REASON_CP_SRST				= 13,
	CRASH_REASON_CP_RSV_0				= 14,
	CRASH_REASON_CP_RSV_MAX				= 15,
	CRASH_REASON_CLD				= 16,
	CRASH_REASON_PCIE_DOORBELL_FAILURE_AP2CP_IRQ	= 17,
	CRASH_REASON_PCIE_LINKDOWN_ERROR		= 18,
	CRASH_REASON_PCIE_CPL_TIMEOUT_ERROR		= 19,
	CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON	= 20,
	CRASH_REASON_PCIE_DOORBELL_FAILURE_POWEROFF	= 21,
	CRASH_REASON_PCIE_LINKDOWN_RECOVERY_FAILURE	= 22,
	CRASH_REASON_NONE				= 0xFFFF,
};

struct crash_reason {
	u32 type;
	char string[CP_CRASH_INFO_SIZE];
} __packed;

#define IOCTL_GET_CP_CRASH_REASON	_IOR(IOCTL_MAGIC, 0x55, struct crash_reason)

#define CPIF_VERSION_SIZE		20

struct cpif_version {
	char string[CPIF_VERSION_SIZE];
} __packed;

#define IOCTL_GET_CPIF_VERSION		_IOR('o', 0x56, struct cpif_version)

#define CPID_LEN			15
#define CPSIG_LEN			64

struct t_handover_block_info {
	u32 version;
	u32 project_id;
	u32 revision;
	u32 major_id;
	u32 minor_id;
	u32 modem_sku;
	u32 modem_hw;
	u32 cpinfo0;
	u32 cpinfo1;
	u32 cpinfo2;
	u32 rf_sub;
	u32 rf_config;
	u32 reserved[4];
	char cpid[2][CPID_LEN + 1];
	char cpsig[CPSIG_LEN + 1];
} __packed;

#define IOCTL_HANDOVER_BLOCK_INFO	_IO('o', 0x57)
#define IOCTL_SET_SPI_BOOT_MODE		_IO('o', 0x58)
#define IOCTL_GET_OPENED_STATUS		_IOR(IOCTL_MAGIC, 0x59, int)
#define IOCTL_SILENT_RESET		_IO(IOCTL_MAGIC, 0x60)

struct shmem_srinfo {
	unsigned int size;
	char buf[];
};

/* TOE (/dev/umts_toe0) ABI */
#define IOCTL_TOE_MAGIC			'T'
#define IOCTL_TOE_SET_CLAT_READY	_IOW(IOCTL_TOE_MAGIC, 0x00, u32)
#define IOCTL_TOE_SET_CLAT_IFACES_NUM	_IOW(IOCTL_TOE_MAGIC, 0x01, u32)
#define IOCTL_TOE_SET_CLAT_INFO		_IOW(IOCTL_TOE_MAGIC, 0x02, struct shannon_clat_info)

struct shannon_clat_info {
	u32 clat_index;
	char ipv6_iface[16];
	char ipv4_iface[16];
	u32 ipv4_local_subnet;
	u32 ipv6_local_subnet[4];
	u32 plat_subnet[4];
};

/* Modem lifecycle states returned verbatim by IOCTL_GET_CP_STATUS */
enum modem_state {
	STATE_OFFLINE		= 0,
	STATE_CRASH_RESET	= 1,
	STATE_CRASH_EXIT	= 2,
	STATE_BOOTING		= 3,
	STATE_ONLINE		= 4,
	STATE_NV_REBUILDING	= 5,
	STATE_LOADER_DONE	= 6,
	STATE_SIM_ATTACH	= 7,
	STATE_SIM_DETACH	= 8,
	STATE_CRASH_WATCHDOG	= 9,
	/* Internal reset transition state (reported as STATE_OFFLINE) */
	STATE_RESET		= 10,
};

#endif /* __SHANNON_UAPI_H__ */
