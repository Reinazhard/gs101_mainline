// SPDX-License-Identifier: GPL-2.0
/*
 * Unified CP lifecycle, GPIO, PCIe link power, voice-call, and system PM
 * state machine for Samsung Shannon S5123/S5300 on GS101.
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/of_gpio.h>
#include <linux/panic_notifier.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <linux/time.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>

#include "shannon.h"

#define SHANNON_BOOT_CMPL_TIMEOUT	(15 * HZ)
#define SHANNON_CRASH_ACK_TIMEOUT	(5 * HZ)
#define SHANNON_CP_WAKE_RETRIES		200
#define SHANNON_PCIE_UPSHIFT_BPS	(5ULL * SZ_1M)
#define SHANNON_PCIE_DOWNSHIFT_BPS	(2ULL * SZ_1M)
#define SHANNON_PCIE_DOWNSHIFT_TICKS	3U

static const struct {
	const char *prop;
	const char *label;
	bool output;
} shannon_gpio_cfg[SHANNON_GPIO_MAX] = {
	[SHANNON_GPIO_CP_PWR]		= { "gpio_ap2cp_cp_pwr_on",  "AP2CP_CP_PWR",    true },
	[SHANNON_GPIO_NRESET]		= { "gpio_ap2cp_nreset_n",   "AP2CP_NRESET",    true },
	[SHANNON_GPIO_AP2CP_WAKEUP]	= { "gpio_ap2cp_wake_up",    "AP2CP_WAKEUP",    true },
	[SHANNON_GPIO_DUMP_NOTI]	= { "gpio_ap2cp_dump_noti",  "AP2CP_DUMP_NOTI", true },
	[SHANNON_GPIO_AP_ACTIVE]	= { "gpio_ap2cp_pda_active", "AP2CP_AP_ACTIVE", true },
	[SHANNON_GPIO_PS_HOLD]		= { "gpio_cp2ap_cp_ps_hold", "CP2AP_PS_HOLD",   false },
	[SHANNON_GPIO_CP2AP_WAKEUP]	= { "gpio_cp2ap_wake_up",    "CP2AP_WAKEUP",    false },
	[SHANNON_GPIO_CP_ACTIVE]	= { "gpio_cp2ap_phone_active", "CP2AP_CP_ACTIVE", false },
};

static inline int shannon_gpio_get(struct shannon_modem *mdm, enum shannon_gpio_id id)
{
	return gpio_get_value(mdm->gpios[id]);
}

/* Returns true if the GPIO changed state. */
static bool shannon_gpio_set(struct shannon_modem *mdm, enum shannon_gpio_id id,
			     int val, unsigned int delay_ms)
{
	int cur = gpio_get_value(mdm->gpios[id]);

	if (cur == val)
		return false;

	gpio_set_value(mdm->gpios[id], val);
	if (delay_ms >= 20)
		msleep(delay_ms);
	else if (delay_ms > 0)
		usleep_range(delay_ms * 1000, delay_ms * 1000 + 500);
	return true;
}

static void shannon_gpio_toggle(struct shannon_modem *mdm, enum shannon_gpio_id id,
				unsigned int pulse_ms)
{
	int cur = gpio_get_value(mdm->gpios[id]);

	gpio_set_value(mdm->gpios[id], !cur);
	msleep(pulse_ms);
	gpio_set_value(mdm->gpios[id], cur);
}

static void shannon_gpio_dump_noti_pulse(struct shannon_modem *mdm)
{
	/*
	 * LINK_DEVICE_PCIE_GPIO_WA: AP2CP_DUMP_NOTI is a level strap on GS101;
	 * toggle AP2CP_AP_ACTIVE for 50 ms on the 0->1 edge so CP latches it.
	 */
	if (shannon_gpio_set(mdm, SHANNON_GPIO_DUMP_NOTI, 1, 10))
		shannon_gpio_toggle(mdm, SHANNON_GPIO_AP_ACTIVE, 50);
}

static void shannon_gpio_power_off(struct shannon_modem *mdm)
{
	shannon_gpio_set(mdm, SHANNON_GPIO_NRESET, 0, 50);
	shannon_gpio_set(mdm, SHANNON_GPIO_CP_PWR, 0, 0);
}

static void shannon_gpio_power_cycle(struct shannon_modem *mdm)
{
	shannon_gpio_power_off(mdm);
	udelay(50);
	shannon_gpio_set(mdm, SHANNON_GPIO_CP_PWR, 1, 50);
	shannon_gpio_set(mdm, SHANNON_GPIO_NRESET, 1, 50);
}

static void shannon_set_wakeup_irq(struct shannon_modem *mdm, bool enable)
{
	if (!mdm->wakeup_irq_requested)
		return;

	if (enable && !mdm->wakeup_irq_enabled) {
		enable_irq(mdm->wakeup_irq);
		enable_irq_wake(mdm->wakeup_irq);
		mdm->wakeup_irq_enabled = true;
	} else if (!enable && mdm->wakeup_irq_enabled) {
		disable_irq_wake(mdm->wakeup_irq);
		disable_irq_nosync(mdm->wakeup_irq);
		mdm->wakeup_irq_enabled = false;
	}
}

static void shannon_set_active_irq(struct shannon_modem *mdm, bool enable)
{
	if (!mdm->active_irq_requested)
		return;

	if (enable && !mdm->active_irq_enabled) {
		enable_irq(mdm->active_irq);
		if (!mdm->cp2ap_active_not_alive)
			enable_irq_wake(mdm->active_irq);
		mdm->active_irq_enabled = true;
	} else if (!enable && mdm->active_irq_enabled) {
		if (!mdm->cp2ap_active_not_alive)
			disable_irq_wake(mdm->active_irq);
		disable_irq_nosync(mdm->active_irq);
		mdm->active_irq_enabled = false;
	}
}

static void shannon_try_gpio_cp_wakeup_locked(struct shannon_modem *mdm)
{
	if (shannon_gpio_get(mdm, SHANNON_GPIO_AP2CP_WAKEUP) == 0 &&
	    shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 0 &&
	    exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) == 0)
		gpio_set_value(mdm->gpios[SHANNON_GPIO_AP2CP_WAKEUP], 1);
}

int shannon_send_ap2cp_irq(struct shannon_modem *mdm, u16 mask)
{
	unsigned long flags;
	u16 merged = mask;
	int ret = 0;

	spin_lock_irqsave(&mdm->doorbell_lock, flags);

	if (mdm->doorbell_pending && !SHM_IS_CMD(mask) &&
	    !SHM_IS_CMD(mdm->pending_msg_mask))
		merged = mdm->pending_msg_mask | mask;

	mdm->pending_msg_mask = merged;
	writel(merged, mdm->ipc_base + mdm->off_ap2cp_msg);

	if (mdm->link_transitioning) {
		mdm->doorbell_pending = true;
		spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
		return 0;
	}

	if (!mdm->link_up) {
		mdm->doorbell_pending = true;
		shannon_try_gpio_cp_wakeup_locked(mdm);
		spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
		return 0;
	}

	mdm->doorbell_pending = false;
	ret = shannon_pcie_ring_doorbell(mdm, SHANNON_DB_VEC(mdm->int_ap2cp_msg),
					 false);
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
	return ret;
}

void shannon_set_state(struct shannon_modem *mdm, enum modem_state new_state)
{
	enum modem_state old_state = READ_ONCE(mdm->state);

	if (old_state == new_state)
		return;

	WRITE_ONCE(mdm->state, new_state);
	dev_info(mdm->dev, "state: %s -> %s\n",
		 shannon_state_str(old_state), shannon_state_str(new_state));
	shannon_cdevs_wake_all(mdm);
}

void shannon_set_kerneltime(struct shannon_modem *mdm)
{
	struct timespec64 ts;
	struct tm tm;
	u32 sec_in_hr, val;

	ktime_get_real_ts64(&ts);
	ts.tv_sec -= (time64_t)sys_tz.tz_minuteswest * 60;
	time64_to_tm(ts.tv_sec, 0, &tm);

	sec_in_hr = (u32)(tm.tm_min * 60 + tm.tm_sec);
	val = ((sec_in_hr & mdm->sbi_kt_sec_mask) << mdm->sbi_kt_sec_pos) |
	      (((u32)(ts.tv_nsec / NSEC_PER_USEC) & mdm->sbi_kt_usec_mask) <<
	       mdm->sbi_kt_usec_pos);

	writel(val, mdm->ipc_base + mdm->off_kerneltime);
}

static bool shannon_wait_cp_wakeup(struct shannon_modem *mdm, unsigned int tries)
{
	unsigned int i;

	for (i = 0; i < tries; i++) {
		if (shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)
			return true;
		msleep(20);
	}
	return false;
}

void shannon_bw_account(struct shannon_modem *mdm, u64 bytes)
{
	unsigned long next, now, elapsed_ms;
	u64 total, rate_bps;

	if (bytes)
		atomic64_add((s64)bytes, &mdm->bw_bytes);

	now = jiffies;
	next = READ_ONCE(mdm->bw_sample_jiffies);
	if (time_before(now, next))
		return;

	if (cmpxchg(&mdm->bw_sample_jiffies, next, now + HZ) != next)
		return;

	total = (u64)atomic64_xchg(&mdm->bw_bytes, 0);
	elapsed_ms = jiffies_to_msecs(now - (next - HZ));
	if (!elapsed_ms)
		elapsed_ms = 1;
	rate_bps = div64_u64(total * MSEC_PER_SEC, elapsed_ms);

	if (rate_bps >= SHANNON_PCIE_UPSHIFT_BPS) {
		mdm->bw_low_ticks = 0;
		if (!READ_ONCE(mdm->pcie_high_perf)) {
			WRITE_ONCE(mdm->pcie_high_perf, true);
			if (READ_ONCE(mdm->link_up) &&
			    READ_ONCE(mdm->state) == STATE_ONLINE)
				queue_work(mdm->wq, &mdm->pcie_speed_work);
		}
	} else if (rate_bps < SHANNON_PCIE_DOWNSHIFT_BPS) {
		if (READ_ONCE(mdm->pcie_high_perf)) {
			unsigned long ticks = max_t(unsigned long, 1,
						    elapsed_ms / MSEC_PER_SEC);

			if (mdm->bw_low_ticks + ticks >=
			    SHANNON_PCIE_DOWNSHIFT_TICKS) {
				mdm->bw_low_ticks = 0;
				WRITE_ONCE(mdm->pcie_high_perf, false);
			} else {
				mdm->bw_low_ticks += (u8)ticks;
			}
		}
	} else {
		mdm->bw_low_ticks = 0;
	}
}

static int shannon_pcie_poweron_locked(struct shannon_modem *mdm, bool boot_on)
{
	int ch = mdm->pcie_ch_num;
	unsigned long flags;
	bool send_pending = false;
	int spd, width, ret;

	if (READ_ONCE(mdm->device_reboot))
		return -ESHUTDOWN;

	if (mdm->link_up && exynos_pcie_rc_chk_link_status(ch) != 0)
		return 0;

	if (!boot_on && shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 0)
		return 0;

	__pm_stay_awake(mdm->pcie_ws);

	spin_lock_irqsave(&mdm->doorbell_lock, flags);
	mdm->link_transitioning = true;
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);

	if (shannon_gpio_set(mdm, SHANNON_GPIO_AP2CP_WAKEUP, 1, 0))
		usleep_range(1000, 1500);

	if (exynos_pcie_rc_get_cpl_timeout_state(ch) ||
	    exynos_pcie_rc_get_sudden_linkdown_state(ch))
		exynos_pcie_set_ready_cto_recovery(ch);

	exynos_pcie_set_msi_ctrl_addr(ch, mdm->shm[SHMEM_MSI].pbase);
	if (!boot_on && mdm->pcie_registered &&
	    READ_ONCE(mdm->state) == STATE_ONLINE) {
		shannon_bw_account(mdm, 0);
		spd = READ_ONCE(mdm->pcie_high_perf) ? 3 : 1;
		width = 2;
	} else {
		spd = boot_on ? 1 : 3;
		width = boot_on ? 1 : 2;
	}
	ret = exynos_pcie_poweron(ch, spd, width);
	if (ret && spd == 1 && !boot_on) {
		dev_warn(mdm->dev, "PCIe Gen1 x2 failed (%d), falling back to Gen3 x2\n",
			 ret);
		WRITE_ONCE(mdm->pcie_high_perf, true);
		ret = exynos_pcie_poweron(ch, 3, 2);
	}
	if (ret) {
		dev_err(mdm->dev, "exynos_pcie_poweron failed: %d\n", ret);
		spin_lock_irqsave(&mdm->doorbell_lock, flags);
		mdm->link_transitioning = false;
		spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
		__pm_relax(mdm->pcie_ws);
		return ret;
	}

	if (mdm->pcie_registered) {
		shannon_pcie_restore_state(mdm, boot_on);
		shannon_pcie_set_msi_irq(mdm, true);
		if (READ_ONCE(mdm->state) != STATE_CRASH_EXIT) {
			ret = shannon_pcie_ring_doorbell(mdm,
					SHANNON_DB_VEC(mdm->int_ap2cp_link_ack),
					true);
			if (ret) {
				dev_err(mdm->dev, "link_ack doorbell failed: %d\n", ret);
				spin_lock_irqsave(&mdm->doorbell_lock, flags);
				mdm->link_transitioning = false;
				spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
				shannon_trigger_cp_crash(mdm,
						CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON,
						"PCIe poweron doorbell failure");
				return ret;
			}
		}
	}

	spin_lock_irqsave(&mdm->doorbell_lock, flags);
	WRITE_ONCE(mdm->link_up, true);
	mdm->link_transitioning = false;
	if (mdm->doorbell_pending) {
		mdm->doorbell_pending = false;
		send_pending = true;
	}
	if (send_pending)
		shannon_pcie_ring_doorbell(mdm,
					   SHANNON_DB_VEC(mdm->int_ap2cp_msg),
					   false);
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);

	if (mdm->voice_call_on && READ_ONCE(mdm->state) != STATE_CRASH_EXIT)
		__pm_relax(mdm->pcie_ws);

	return 0;
}

static int shannon_pcie_poweroff_locked(struct shannon_modem *mdm, bool force)
{
	int ch = mdm->pcie_ch_num;
	unsigned long flags;
	bool in_recovery = false;
	enum modem_state st;
	int i;

	if (!mdm->link_up)
		return 0;

	if (!force) {
		if (shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)
			return 0;

		/*
		 * Only wait if CP has not yet drained the last TX ring entry;
		 * poll at 1 ms granularity so PCIe powers off immediately once
		 * rings empty instead of burning a coarse 5 ms sleep.
		 */
		for (i = 0; i < 15; i++) {
			if (!shannon_ipc_tx_pending(mdm) &&
			    !shannon_pktproc_ul_pending(mdm))
				break;
			if (shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)
				return 0;
			usleep_range(900, 1200);
		}
		if (shannon_ipc_tx_pending(mdm) || shannon_pktproc_ul_pending(mdm) ||
		    shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)
			return 0;
	}

	spin_lock_irqsave(&mdm->doorbell_lock, flags);
	mdm->link_transitioning = true;
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);

	if (!force && (shannon_ipc_tx_pending(mdm) ||
		       shannon_pktproc_ul_pending(mdm) ||
		       shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)) {
		spin_lock_irqsave(&mdm->doorbell_lock, flags);
		mdm->link_transitioning = false;
		spin_unlock_irqrestore(&mdm->doorbell_lock, flags);
		return 0;
	}

	shannon_pcie_set_msi_irq(mdm, false);

	if (mdm->linkdown_retry) {
		mdm->linkdown_hist[mdm->linkdown_hist_cnt++ % SHANNON_PCIE_HIST_LEN] =
			mdm->linkdown_retry;
		mdm->linkdown_retry = 0;
	}
	if (mdm->cto_retry) {
		mdm->cto_hist[mdm->cto_hist_cnt++ % SHANNON_PCIE_HIST_LEN] =
			mdm->cto_retry;
		mdm->cto_retry = 0;
	}

	if (exynos_pcie_rc_get_sudden_linkdown_state(ch)) {
		exynos_pcie_rc_set_sudden_linkdown_state(ch, false);
		in_recovery = true;
	}
	if (exynos_pcie_rc_get_cpl_timeout_state(ch)) {
		exynos_pcie_rc_set_cpl_timeout_state(ch, false);
		in_recovery = true;
	}

	spin_lock_irqsave(&mdm->doorbell_lock, flags);
	WRITE_ONCE(mdm->link_up, false);
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);

	st = READ_ONCE(mdm->state);
	if (mdm->pcie_registered && (st == STATE_ONLINE || st == STATE_BOOTING))
		shannon_pcie_save_state(mdm);

	if (shannon_gpio_set(mdm, SHANNON_GPIO_AP2CP_WAKEUP, 0, 0))
		usleep_range(1000, 1500);

	exynos_pcie_poweroff(ch);
	__pm_relax(mdm->pcie_ws);

	spin_lock_irqsave(&mdm->doorbell_lock, flags);
	mdm->link_transitioning = false;
	if (!force) {
		if (in_recovery && (shannon_ipc_tx_pending(mdm) ||
				    shannon_pktproc_ul_pending(mdm)))
			mdm->doorbell_pending = true;
		if (mdm->doorbell_pending)
			shannon_try_gpio_cp_wakeup_locked(mdm);
	} else {
		mdm->doorbell_pending = false;
	}
	spin_unlock_irqrestore(&mdm->doorbell_lock, flags);

	return 0;
}

static void shannon_pcie_dislink_locked(struct shannon_modem *mdm)
{
	shannon_pktproc_quiesce(mdm);
	shannon_net_stop_all(mdm);
	shannon_pcie_poweroff_locked(mdm, true);
}

static int shannon_register_pcie_locked(struct shannon_modem *mdm)
{
	int ret;

	ret = shannon_s2mpu_open_all(mdm);
	if (ret)
		return ret;

	msleep(200);

	ret = shannon_pcie_poweron_locked(mdm, false);
	if (ret)
		return ret;

	if (!mdm->pcie_registered) {
		ret = shannon_pcie_register_ep(mdm);
		if (ret) {
			dev_err(mdm->dev, "PCIe EP registration failed: %d\n", ret);
			return ret;
		}
		ret = shannon_pcie_request_msis(mdm);
		if (ret) {
			dev_err(mdm->dev, "PCIe MSI setup failed: %d\n", ret);
			return ret;
		}
		shannon_pcie_first_save_state(mdm);
		mdm->pcie_registered = true;
		ret = shannon_pcie_ring_doorbell(mdm,
				SHANNON_DB_VEC(mdm->int_ap2cp_link_ack), true);
		if (ret) {
			dev_err(mdm->dev, "initial link_ack doorbell failed: %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static void shannon_wakeup_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 wakeup_work);
	unsigned long flags;
	u64 now_usec;

	if (READ_ONCE(mdm->state) == STATE_CRASH_EXIT)
		return;

	now_usec = ktime_to_us(ktime_get_boottime());
	spin_lock_irqsave(&mdm->stats_lock, flags);
	if (mdm->pwr_stats.suspended) {
		mdm->pwr_stats.last_exit_usec = now_usec;
		if (now_usec >= mdm->pwr_stats.last_entry_usec)
			mdm->pwr_stats.duration_usec +=
				now_usec - mdm->pwr_stats.last_entry_usec;
		mdm->pwr_stats.suspended = false;
	}
	spin_unlock_irqrestore(&mdm->stats_lock, flags);

	mutex_lock(&mdm->state_mutex);
	shannon_pcie_poweron_locked(mdm, false);
	mutex_unlock(&mdm->state_mutex);
}

static void shannon_sleep_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 sleep_work);
	unsigned long flags;
	u64 now_usec;

	if (READ_ONCE(mdm->state) == STATE_CRASH_EXIT)
		return;

	now_usec = ktime_to_us(ktime_get_boottime());
	spin_lock_irqsave(&mdm->stats_lock, flags);
	if (!mdm->pwr_stats.suspended) {
		mdm->pwr_stats.last_entry_usec = now_usec;
		mdm->pwr_stats.count++;
		mdm->pwr_stats.suspended = true;
	}
	spin_unlock_irqrestore(&mdm->stats_lock, flags);

	mutex_lock(&mdm->state_mutex);
	shannon_pcie_poweroff_locked(mdm, false);
	mutex_unlock(&mdm->state_mutex);
}

static void shannon_voice_on_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 voice_on_work);

	mutex_lock(&mdm->state_mutex);
	if (mdm->voice_call_on && mdm->link_up &&
	    exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) != 0)
		__pm_relax(mdm->pcie_ws);
	mutex_unlock(&mdm->state_mutex);
}

static void shannon_voice_off_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 voice_off_work);

	mutex_lock(&mdm->state_mutex);
	if (!mdm->voice_call_on && mdm->link_up &&
	    exynos_pcie_rc_chk_link_status(mdm->pcie_ch_num) != 0)
		__pm_stay_awake(mdm->pcie_ws);
	mutex_unlock(&mdm->state_mutex);
}

static void shannon_pcie_speed_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 pcie_speed_work);

	mutex_lock(&mdm->state_mutex);
	if (mdm->link_up && READ_ONCE(mdm->state) == STATE_ONLINE &&
	    READ_ONCE(mdm->pcie_high_perf))
		exynos_pcie_rc_change_link_speed(mdm->pcie_ch_num, 3);
	mutex_unlock(&mdm->state_mutex);
}

static void shannon_crash_ack_timer_fn(struct timer_list *t)
{
	struct shannon_modem *mdm = timer_container_of(mdm, t, crash_ack_timer);
	int cp_active = shannon_gpio_get(mdm, SHANNON_GPIO_CP_ACTIVE);

	dev_err(mdm->dev, "CP crash ACK timeout (cp_active=%d)\n", cp_active);
	mdm->cp_reset_required = (cp_active != 0);
	shannon_handle_cp_crash(mdm, STATE_CRASH_EXIT,
				mdm->crash_reason.type, NULL);
}

static void shannon_crash_work_fn(struct work_struct *work)
{
	struct shannon_modem *mdm = container_of(work, struct shannon_modem,
						 crash_work);

	if (shannon_gpio_get(mdm, SHANNON_GPIO_CP_ACTIVE) == 1 &&
	    atomic_cmpxchg(&mdm->dump_toggle_issued, 0, 1) == 0)
		shannon_gpio_dump_noti_pulse(mdm);

	mod_timer(&mdm->crash_ack_timer, jiffies + SHANNON_CRASH_ACK_TIMEOUT);
}

void shannon_handle_cp_crash(struct shannon_modem *mdm, enum modem_state new_state,
			     u32 reason, const char *msg)
{
	enum modem_state old_state = READ_ONCE(mdm->state);

	timer_delete(&mdm->crash_ack_timer);
	shannon_ipc_set_magic(mdm, SHM_MAGIC_DUMP, 0);
	shannon_net_stop_all(mdm);

	if (mdm->crash_reason.type == CRASH_REASON_NONE) {
		mdm->crash_reason.type = reason;
		if (msg)
			strscpy(mdm->crash_reason.string, msg,
				sizeof(mdm->crash_reason.string));
	}

	if (old_state == STATE_ONLINE)
		modem_notify_event(MODEM_EVENT_EXIT, mdm);

	shannon_set_state(mdm, new_state);
	atomic_set(&mdm->forced_crash, 0);
}

int shannon_trigger_cp_crash(struct shannon_modem *mdm, u32 reason, const char *msg)
{
	if (atomic_cmpxchg(&mdm->forced_crash, 0, 1) != 0)
		return 0;

	mdm->crash_reason.type = reason;
	if (msg)
		strscpy(mdm->crash_reason.string, msg, sizeof(mdm->crash_reason.string));

	dev_err(mdm->dev, "triggering CP crash (reason=%u: %s)\n",
		reason, mdm->crash_reason.string);

	shannon_ipc_set_magic(mdm, SHM_MAGIC_DUMP, 0);
	shannon_ipc_write_crash_type(mdm, reason);
	shannon_net_stop_all(mdm);
	queue_work(mdm->wq, &mdm->crash_work);
	return 0;
}

static irqreturn_t shannon_cp2ap_wakeup_irq(int irq, void *data)
{
	struct shannon_modem *mdm = data;
	int val = shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP);
	unsigned long flags;

	disable_irq_nosync(mdm->wakeup_irq);
	mdm->wakeup_irq_enabled = false;

	if (READ_ONCE(mdm->device_reboot))
		return IRQ_HANDLED;

	spin_lock_irqsave(&mdm->pm_lock, flags);
	if (mdm->pm_suspended) {
		if (val == 1)
			__pm_stay_awake(mdm->pcie_ws);
		mdm->pm_resume_pending = true;
		mdm->pm_resume_gpio_val = val;
		spin_unlock_irqrestore(&mdm->pm_lock, flags);
		return IRQ_HANDLED;
	}
	spin_unlock_irqrestore(&mdm->pm_lock, flags);

	if (mdm->wakeup_irq_chip && mdm->wakeup_irq_chip->irq_set_type)
		mdm->wakeup_irq_chip->irq_set_type(irq_get_irq_data(mdm->wakeup_irq),
						   val ? IRQF_TRIGGER_LOW :
						   IRQF_TRIGGER_HIGH);
	enable_irq(mdm->wakeup_irq);
	mdm->wakeup_irq_enabled = true;

	queue_work(mdm->wq, val ? &mdm->wakeup_work : &mdm->sleep_work);
	return IRQ_HANDLED;
}

static irqreturn_t shannon_cp_active_irq(int irq, void *data)
{
	struct shannon_modem *mdm = data;
	int val = shannon_gpio_get(mdm, SHANNON_GPIO_CP_ACTIVE);

	disable_irq_nosync(mdm->active_irq);
	mdm->active_irq_enabled = false;

	if (READ_ONCE(mdm->state) != STATE_ONLINE)
		return IRQ_HANDLED;

	dev_err(mdm->dev, "PHONE_ACTIVE fell (cp_active=%d)\n", val);
	mdm->cp_reset_required = false;
	shannon_handle_cp_crash(mdm, STATE_CRASH_EXIT,
				CRASH_REASON_CP_ACT_CRASH,
				"CP PHONE_ACTIVE dropped");
	return IRQ_HANDLED;
}

static int shannon_arm_gpio_irqs(struct shannon_modem *mdm)
{
	int ret;

	if (!mdm->active_irq_requested) {
		ret = request_irq(mdm->active_irq, shannon_cp_active_irq,
				  IRQF_TRIGGER_LOW, "phone_active", mdm);
		if (ret) {
			dev_err(mdm->dev, "request_irq(phone_active) failed: %d\n", ret);
			return ret;
		}
		mdm->active_irq_requested = true;
		mdm->active_irq_enabled = true;
		if (!mdm->cp2ap_active_not_alive)
			enable_irq_wake(mdm->active_irq);
	} else {
		shannon_set_active_irq(mdm, true);
	}

	if (!mdm->wakeup_irq_requested) {
		ret = request_irq(mdm->wakeup_irq, shannon_cp2ap_wakeup_irq,
				  IRQF_TRIGGER_LOW, "cp2ap_wakeup", mdm);
		if (ret) {
			dev_err(mdm->dev, "request_irq(cp2ap_wakeup) failed: %d\n", ret);
			return ret;
		}
		mdm->wakeup_irq_requested = true;
		mdm->wakeup_irq_enabled = true;
		enable_irq_wake(mdm->wakeup_irq);
	} else {
		if (mdm->wakeup_irq_chip && mdm->wakeup_irq_chip->irq_set_type)
			mdm->wakeup_irq_chip->irq_set_type(
				irq_get_irq_data(mdm->wakeup_irq),
				IRQF_TRIGGER_LOW);
		shannon_set_wakeup_irq(mdm, true);
	}

	return 0;
}

int shannon_power_on(struct shannon_modem *mdm)
{
	mutex_lock(&mdm->state_mutex);

	shannon_set_active_irq(mdm, false);
	shannon_set_wakeup_irq(mdm, false);
	timer_delete_sync(&mdm->crash_ack_timer);

	mutex_unlock(&mdm->state_mutex);
	flush_workqueue(mdm->wq);
	mutex_lock(&mdm->state_mutex);

	__pm_stay_awake(mdm->pcie_ws);

	if (READ_ONCE(mdm->state) != STATE_OFFLINE) {
		shannon_set_state(mdm, STATE_RESET);
		msleep(200);
		shannon_set_state(mdm, STATE_OFFLINE);
	}

	shannon_pcie_dislink_locked(mdm);
	shannon_cdevs_purge_all(mdm);

	mdm->crash_reason.type = CRASH_REASON_NONE;
	mdm->crash_reason.string[0] = '\0';
	atomic_set(&mdm->dump_toggle_issued, 0);
	atomic_set(&mdm->forced_crash, 0);
	mdm->init_end_sent = false;
	mdm->pci_rtos_saved = false;
	WRITE_ONCE(mdm->pcie_high_perf, false);
	mdm->bw_low_ticks = 0;
	atomic64_set(&mdm->bw_bytes, 0);
	WRITE_ONCE(mdm->bw_sample_jiffies, jiffies + HZ);

	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 1, 0);
	shannon_gpio_set(mdm, SHANNON_GPIO_DUMP_NOTI, 0, 0);
	writel(0, mdm->ipc_base + mdm->off_ap2cp_msg);
	writel(0, mdm->ipc_base + mdm->off_cp2ap_msg);

	shannon_gpio_power_cycle(mdm);

	mutex_unlock(&mdm->state_mutex);
	return 0;
}

int shannon_power_off(struct shannon_modem *mdm)
{
	mutex_lock(&mdm->state_mutex);

	shannon_set_active_irq(mdm, false);
	shannon_set_wakeup_irq(mdm, false);
	timer_delete_sync(&mdm->crash_ack_timer);

	shannon_set_state(mdm, STATE_OFFLINE);
	modem_notify_event(MODEM_EVENT_OFFLINE, mdm);
	shannon_pcie_dislink_locked(mdm);
	shannon_gpio_power_off(mdm);

	mutex_unlock(&mdm->state_mutex);
	return 0;
}

int shannon_power_reset(struct shannon_modem *mdm)
{
	return shannon_power_on(mdm);
}

int shannon_power_reset_dump(struct shannon_modem *mdm, bool silent)
{
	mutex_lock(&mdm->state_mutex);

	shannon_set_active_irq(mdm, false);
	shannon_set_wakeup_irq(mdm, false);
	timer_delete_sync(&mdm->crash_ack_timer);

	shannon_pcie_dislink_locked(mdm);
	shannon_gpio_dump_noti_pulse(mdm);

	if (mdm->cp_reset_required) {
		dev_info(mdm->dev, "cold-cycling CP for dump/silent reset\n");
		shannon_gpio_power_cycle(mdm);
		mdm->cp_reset_required = false;
	}

	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 1, 0);
	mutex_unlock(&mdm->state_mutex);
	return 0;
}

int shannon_silent_reset(struct shannon_modem *mdm)
{
	mutex_lock(&mdm->state_mutex);

	shannon_gpio_set(mdm, SHANNON_GPIO_DUMP_NOTI, 0, 0);
	atomic_set(&mdm->dump_toggle_issued, 0);
	atomic_set(&mdm->forced_crash, 0);
	writel(0, mdm->ipc_base + mdm->off_ap2cp_msg);
	writel(0, mdm->ipc_base + mdm->off_cp2ap_msg);
	shannon_ipc_init_ctrl_msgs(mdm);
	shannon_ipc_set_magic(mdm, SHM_MAGIC_BOOT, 1);

	mutex_unlock(&mdm->state_mutex);
	return 0;
}

int shannon_start_normal_boot(struct shannon_modem *mdm)
{
	int ret;

	mutex_lock(&mdm->state_mutex);

	reinit_completion(&mdm->init_cmpl);
	shannon_ipc_init_ctrl_msgs(mdm);
	shannon_ipc_reset_rings(mdm);
	shannon_ipc_set_magic(mdm, SHM_MAGIC_BOOT, 1);
	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 1, 0);
	shannon_set_state(mdm, STATE_BOOTING);

	if (!shannon_wait_cp_wakeup(mdm, SHANNON_CP_WAKE_RETRIES)) {
		dev_err(mdm->dev, "timed out waiting for CP2AP_WAKEUP on normal boot\n");
		mutex_unlock(&mdm->state_mutex);
		return -ETIMEDOUT;
	}

	ret = shannon_register_pcie_locked(mdm);
	mutex_unlock(&mdm->state_mutex);
	return ret;
}

int shannon_complete_normal_boot(struct shannon_modem *mdm)
{
	unsigned long rem;
	int ret;

	rem = wait_for_completion_timeout(&mdm->init_cmpl,
					  SHANNON_BOOT_CMPL_TIMEOUT);
	if (!rem) {
		dev_err(mdm->dev, "timed out waiting for CMD_PHONE_START\n");
		return -ETIMEDOUT;
	}

	mutex_lock(&mdm->state_mutex);
	shannon_pcie_l1ss_ctrl(mdm, true);
	ret = shannon_arm_gpio_irqs(mdm);
	if (!ret)
		shannon_set_state(mdm, STATE_ONLINE);
	mutex_unlock(&mdm->state_mutex);
	return ret;
}

int shannon_start_dump_boot(struct shannon_modem *mdm)
{
	int ret;

	mutex_lock(&mdm->state_mutex);

	shannon_set_wakeup_irq(mdm, false);
	shannon_ipc_reset_rings(mdm);
	shannon_ipc_set_magic(mdm, SHM_MAGIC_DUMP, 1);
	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 1, 0);

	if (!shannon_wait_cp_wakeup(mdm, SHANNON_CP_WAKE_RETRIES)) {
		dev_err(mdm->dev, "timed out waiting for CP2AP_WAKEUP on dump boot\n");
		mutex_unlock(&mdm->state_mutex);
		return -ETIMEDOUT;
	}

	ret = shannon_register_pcie_locked(mdm);
	mutex_unlock(&mdm->state_mutex);
	return ret;
}

static int shannon_pm_notifier(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	struct shannon_modem *mdm = container_of(nb, struct shannon_modem, pm_nb);
	unsigned long flags;
	bool resume_pending;
	int gpio_val;

	switch (action) {
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&mdm->pm_lock, flags);
		mdm->pm_suspended = true;
		spin_unlock_irqrestore(&mdm->pm_lock, flags);
		break;

	case PM_POST_SUSPEND:
		spin_lock_irqsave(&mdm->pm_lock, flags);
		mdm->pm_suspended = false;
		resume_pending = mdm->pm_resume_pending;
		gpio_val = mdm->pm_resume_gpio_val;
		mdm->pm_resume_pending = false;
		spin_unlock_irqrestore(&mdm->pm_lock, flags);

		if (resume_pending && mdm->wakeup_irq_requested) {
			if (mdm->wakeup_irq_chip && mdm->wakeup_irq_chip->irq_set_type)
				mdm->wakeup_irq_chip->irq_set_type(
					irq_get_irq_data(mdm->wakeup_irq),
					gpio_val ? IRQF_TRIGGER_LOW :
					IRQF_TRIGGER_HIGH);
			enable_irq(mdm->wakeup_irq);
			mdm->wakeup_irq_enabled = true;
			queue_work(mdm->wq,
				   gpio_val ? &mdm->wakeup_work : &mdm->sleep_work);
		}
		break;

	default:
		break;
	}

	return NOTIFY_DONE;
}

int shannon_suspend_noirq(struct device *dev)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);

	if (!mdm)
		return 0;

	if (!mdm->voice_call_on &&
	    shannon_gpio_get(mdm, SHANNON_GPIO_CP2AP_WAKEUP) == 1)
		return -EBUSY;

	shannon_set_kerneltime(mdm);
	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 0, 0);
	atomic_set(&mdm->mark_skb_wakeup, 1);
	return 0;
}

int shannon_resume_noirq(struct device *dev)
{
	struct shannon_modem *mdm = dev_get_drvdata(dev);
	int ret;

	if (!mdm)
		return 0;

	ret = shannon_s2mpu_restore(mdm);
	if (ret)
		return ret;

	if (mdm->pdev) {
		/*
		 * exynos-pcie-rc clears ep_pci_dev->dev.power.must_resume so
		 * pci_pm_resume_noirq() skips the endpoint. Clear state_saved
		 * before dpm_resume() so pci_pm_resume() does not call
		 * pci_restore_standard_config() on a powered-off link.
		 */
		mdm->pdev->state_saved = false;
		if (READ_ONCE(mdm->link_up))
			mdm->pdev->current_state = PCI_D0;
	}

	shannon_set_kerneltime(mdm);
	shannon_gpio_set(mdm, SHANNON_GPIO_AP_ACTIVE, 1, 0);
	return 0;
}

static int shannon_voice_call_notifier(struct notifier_block *nb,
				       unsigned long action, void *data)
{
	struct shannon_modem *mdm = container_of(nb, struct shannon_modem,
						 voice_nb);

	if (action == MODEM_VOICE_CALL_ON) {
		mdm->voice_call_on = true;
		queue_work(mdm->wq, &mdm->voice_on_work);
	} else if (action == MODEM_VOICE_CALL_OFF) {
		mdm->voice_call_on = false;
		queue_work(mdm->wq, &mdm->voice_off_work);
	}
	return NOTIFY_DONE;
}

static int shannon_force_crash_notifier(struct notifier_block *nb,
					unsigned long action, void *data)
{
	struct shannon_modem *mdm = container_of(nb, struct shannon_modem,
						 force_crash_nb);
	const char *msg = data ? (const char *)data : "external forced crash";

	shannon_trigger_cp_crash(mdm, CRASH_REASON_MIF_FORCED, msg);
	return NOTIFY_DONE;
}

static int shannon_panic_notifier(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct shannon_modem *mdm = container_of(nb, struct shannon_modem,
						 panic_nb);

	if (READ_ONCE(mdm->link_up))
		shannon_send_ap2cp_irq(mdm, SHM_CMD_MASK(SHM_CMD_KERNEL_PANIC));
	return NOTIFY_DONE;
}

static int shannon_reboot_notifier(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct shannon_modem *mdm = container_of(nb, struct shannon_modem,
						 reboot_nb);

	WRITE_ONCE(mdm->device_reboot, true);
	return NOTIFY_DONE;
}

int shannon_pm_init(struct shannon_modem *mdm)
{
	struct device_node *np = mdm->dev->of_node;
	int i, ret;

	mutex_init(&mdm->state_mutex);
	spin_lock_init(&mdm->doorbell_lock);
	spin_lock_init(&mdm->pm_lock);
	spin_lock_init(&mdm->stats_lock);
	init_completion(&mdm->init_cmpl);
	timer_setup(&mdm->crash_ack_timer, shannon_crash_ack_timer_fn, 0);

	mdm->state = STATE_OFFLINE;
	mdm->crash_reason.type = CRASH_REASON_NONE;
	mdm->ds_detect = 2;
	atomic64_set(&mdm->bw_bytes, 0);
	mdm->bw_sample_jiffies = jiffies + HZ;

	for (i = 0; i < SHANNON_GPIO_MAX; i++) {
		int gpio = of_get_named_gpio(np, shannon_gpio_cfg[i].prop, 0);

		if (!gpio_is_valid(gpio)) {
			dev_err(mdm->dev, "missing GPIO %s\n",
				shannon_gpio_cfg[i].prop);
			ret = -EINVAL;
			goto err_gpios;
		}
		ret = devm_gpio_request_one(mdm->dev, gpio,
					    shannon_gpio_cfg[i].output ?
					    GPIOF_OUT_INIT_LOW : GPIOF_IN,
					    shannon_gpio_cfg[i].label);
		if (ret) {
			dev_err(mdm->dev, "failed to request GPIO %s: %d\n",
				shannon_gpio_cfg[i].label, ret);
			goto err_gpios;
		}
		mdm->gpios[i] = gpio;
	}

	mdm->wakeup_irq = gpio_to_irq(mdm->gpios[SHANNON_GPIO_CP2AP_WAKEUP]);
	mdm->active_irq = gpio_to_irq(mdm->gpios[SHANNON_GPIO_CP_ACTIVE]);
	mdm->wakeup_irq_chip = irq_get_chip(mdm->wakeup_irq);

	mdm->wq = alloc_ordered_workqueue("shannon_pm_wq", 0);
	if (!mdm->wq)
		return -ENOMEM;

	INIT_WORK(&mdm->wakeup_work, shannon_wakeup_work_fn);
	INIT_WORK(&mdm->sleep_work, shannon_sleep_work_fn);
	INIT_WORK(&mdm->cmd_work, shannon_ipc_cmd_work);
	INIT_WORK(&mdm->crash_work, shannon_crash_work_fn);
	INIT_WORK(&mdm->voice_on_work, shannon_voice_on_work_fn);
	INIT_WORK(&mdm->voice_off_work, shannon_voice_off_work_fn);
	INIT_WORK(&mdm->pcie_speed_work, shannon_pcie_speed_work_fn);

	mdm->pcie_ws = wakeup_source_register(mdm->dev, "shannon_pcie_ws");
	mdm->wrst_ws = wakeup_source_register(mdm->dev, "shannon_wrst_ws");
	mdm->rx_ws = wakeup_source_register(mdm->dev, "shannon_rx_ws");
	if (!mdm->pcie_ws || !mdm->wrst_ws || !mdm->rx_ws) {
		ret = -ENOMEM;
		goto err_ws;
	}

	mdm->pm_nb.notifier_call = shannon_pm_notifier;
	register_pm_notifier(&mdm->pm_nb);

	mdm->reboot_nb.notifier_call = shannon_reboot_notifier;
	register_reboot_notifier(&mdm->reboot_nb);

	mdm->panic_nb.notifier_call = shannon_panic_notifier;
	atomic_notifier_chain_register(&panic_notifier_list, &mdm->panic_nb);

	mdm->voice_nb.notifier_call = shannon_voice_call_notifier;
	register_modem_voice_call_event_notifier(&mdm->voice_nb);

	mdm->force_crash_nb.notifier_call = shannon_force_crash_notifier;
	register_modem_force_crash_handler(&mdm->force_crash_nb);

	return 0;

err_ws:
	wakeup_source_unregister(mdm->rx_ws);
	wakeup_source_unregister(mdm->wrst_ws);
	wakeup_source_unregister(mdm->pcie_ws);
	destroy_workqueue(mdm->wq);
err_gpios:
	return ret;
}

void shannon_pm_cleanup(struct shannon_modem *mdm)
{
	unregister_modem_force_crash_handler(&mdm->force_crash_nb);
	unregister_modem_voice_call_event_notifier(&mdm->voice_nb);
	atomic_notifier_chain_unregister(&panic_notifier_list, &mdm->panic_nb);
	unregister_reboot_notifier(&mdm->reboot_nb);
	unregister_pm_notifier(&mdm->pm_nb);

	timer_delete_sync(&mdm->crash_ack_timer);
	shannon_set_active_irq(mdm, false);
	shannon_set_wakeup_irq(mdm, false);
	if (mdm->active_irq_requested)
		free_irq(mdm->active_irq, mdm);
	if (mdm->wakeup_irq_requested)
		free_irq(mdm->wakeup_irq, mdm);

	if (mdm->wq)
		destroy_workqueue(mdm->wq);

	wakeup_source_unregister(mdm->rx_ws);
	wakeup_source_unregister(mdm->wrst_ws);
	wakeup_source_unregister(mdm->pcie_ws);
}
