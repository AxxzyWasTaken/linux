// SPDX-License-Identifier: GPL-2.0-only
/* CLPC, thermal zones, fans and CPU frequency floors. */

#include <linux/atomic.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hrtimer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/lockdep.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>
#include <linux/soc/apple/clpc.h>
#include <linux/soc/apple/pmgr-misc.h>

#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
#include <kunit/test.h>
#endif

#include "shim_internal.h"

#define AURORA_CLPC_IDLE_MS 50
#define AURORA_CLPC_EFFORT_IDLE_MS 2
#define AURORA_CLPC_EFFORT_FULL 0x10000U
#define AURORA_CLPC_EFFORT_TABLE_MAX 16U
#define AURORA_CLPC_EFFORT_LIGHT_ENTER 160U
#define AURORA_CLPC_EFFORT_LIGHT_EXIT 180U
/*
 * Frequency-invariant continuous GPU effort controller (T6041 Balanced):
 *   work_norm = exec_permille * eff_win / 0x10000
 *   req_util  = ceil(exec_permille * eff_win * headroom_pct / 100000) (default 1.40x)
 *   req_frame = ceil(max_run_us * eff_win / frame_budget_us)          (default 6.2 ms)
 * Instant UP to smallest OPP >= max(req_util, req_frame); opp01 (338 MHz) is
 * bounded to <110/120 permille predicted duty and <3500/4000 us predicted run
 * (enter/stay) so high-fps light loads stay above FeedDetector's gap/duty gate.
 * Light loads (work_norm < 160 permille) descend immediately to max(down, 1)
 * and then to opp01 on the next window (400 ms total); moderate loads use
 * damped midpoint decay with 8% deadband and 1-window hold; FeedDetector
 * force_full from a sub-full rung snaps to FULL and holds 4 windows (~800 ms).
 * In-flight wall-time lift guards: 5.0 ms at opp01, 6.5 ms at opp02..sub-full.
 */
#define AURORA_CLPC_HEADROOM_PCT_DEFAULT 140U
#define AURORA_CLPC_HEADROOM_PCT_MIN 100U
#define AURORA_CLPC_HEADROOM_PCT_MAX 200U
#define AURORA_CLPC_FRAME_BUDGET_ORIG_US 4500U
#define AURORA_CLPC_FRAME_BUDGET_DEFAULT_US 6200U
#define AURORA_CLPC_FRAME_BUDGET_MIN_US 2000U
#define AURORA_CLPC_FRAME_BUDGET_MAX_US 16000U
#define AURORA_CLPC_FRAME_FULL_US 8000U
#define AURORA_CLPC_SAT_PERMILLE 850U
#define AURORA_CLPC_OPP01_ENTER_DUTY_PERMILLE 110U
#define AURORA_CLPC_OPP01_STAY_DUTY_PERMILLE 120U
#define AURORA_CLPC_OPP01_NOFEED_ENTER_DUTY_PERMILLE 220U
#define AURORA_CLPC_OPP01_NOFEED_STAY_DUTY_PERMILLE 240U
#define AURORA_CLPC_OPP01_ENTER_RUN_US 3500U
#define AURORA_CLPC_OPP01_STAY_RUN_US 4000U
#define AURORA_CLPC_DOWN_DEADBAND_PCT 8U
#define AURORA_CLPC_DOWN_HOLD_WINDOWS 1U
#define AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS 4U
#define AURORA_CLPC_FORCE_FULL_HOLD_MAX 30U
#define AURORA_CLPC_FEED_FORCE_FULL_DEFAULT 2U
#define AURORA_CLPC_FEED_FORCE_FULL_MAX 3U
#define AURORA_CLPC_LIFT_OPP01_US 5000U
#define AURORA_CLPC_LIFT_SUBFULL_US 6500U
#define AURORA_CLPC_LIFT_SUBFULL_MIN_US 2000U
#define AURORA_CLPC_LIFT_SUBFULL_MAX_US 16000U
#define AURORA_CLPC_MAX_EFFORT_MIN_PCT 20U
#define AURORA_CLPC_LIFT_OPP01_NS \
	((u64)AURORA_CLPC_LIFT_OPP01_US * NSEC_PER_USEC)
#define AURORA_CLPC_LIFT_SUBFULL_NS \
	((u64)AURORA_CLPC_LIFT_SUBFULL_US * NSEC_PER_USEC)
#define AURORA_CLPC_PROFILE_BALANCED	0U
#define AURORA_CLPC_PROFILE_LOW_POWER	1U
#define AURORA_CLPC_PROFILE_PERFORMANCE	2U

static unsigned int clpc_frame_budget_us = AURORA_CLPC_FRAME_BUDGET_DEFAULT_US;
static unsigned int clpc_headroom_pct = AURORA_CLPC_HEADROOM_PCT_DEFAULT;
static unsigned int clpc_lift_subfull_us = AURORA_CLPC_LIFT_SUBFULL_US;
static unsigned int clpc_force_full_hold_windows = AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS;
static unsigned int clpc_feed_force_full = AURORA_CLPC_FEED_FORCE_FULL_DEFAULT;
static int clpc_feed_floor_pct = -1;
static unsigned int clpc_max_effort_pct = 100U;

static int aurora_clpc_param_set_budget(const char *val,
					const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v != 0 && (v < AURORA_CLPC_FRAME_BUDGET_MIN_US ||
		       v > AURORA_CLPC_FRAME_BUDGET_MAX_US))
		return -EINVAL;
	WRITE_ONCE(clpc_frame_budget_us, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_budget_ops = {
	.set = aurora_clpc_param_set_budget,
	.get = param_get_uint,
};

module_param_cb(clpc_frame_budget_us, &aurora_clpc_budget_ops,
		&clpc_frame_budget_us, 0644);
MODULE_PARM_DESC(clpc_frame_budget_us,
		 "Continuous CLPC target max frame run time in us (2000..16000, 0=legacy 4500, default 6200)");

static int aurora_clpc_param_set_headroom(const char *val,
					  const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v < AURORA_CLPC_HEADROOM_PCT_MIN || v > AURORA_CLPC_HEADROOM_PCT_MAX)
		return -EINVAL;
	WRITE_ONCE(clpc_headroom_pct, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_headroom_ops = {
	.set = aurora_clpc_param_set_headroom,
	.get = param_get_uint,
};

module_param_cb(clpc_headroom_pct, &aurora_clpc_headroom_ops,
		&clpc_headroom_pct, 0644);
MODULE_PARM_DESC(clpc_headroom_pct,
		 "Continuous CLPC utilization headroom percent (100..200, default 140)");

static int aurora_clpc_param_set_lift(const char *val,
				      const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v < AURORA_CLPC_LIFT_SUBFULL_MIN_US ||
	    v > AURORA_CLPC_LIFT_SUBFULL_MAX_US)
		return -EINVAL;
	WRITE_ONCE(clpc_lift_subfull_us, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_lift_ops = {
	.set = aurora_clpc_param_set_lift,
	.get = param_get_uint,
};

module_param_cb(clpc_lift_subfull_us, &aurora_clpc_lift_ops,
		&clpc_lift_subfull_us, 0644);
MODULE_PARM_DESC(clpc_lift_subfull_us,
		 "Continuous CLPC sub-full in-flight lift threshold in us (2000..16000, default 6500)");

static int aurora_clpc_param_set_hold(const char *val,
				      const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v > AURORA_CLPC_FORCE_FULL_HOLD_MAX)
		return -EINVAL;
	WRITE_ONCE(clpc_force_full_hold_windows, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_hold_ops = {
	.set = aurora_clpc_param_set_hold,
	.get = param_get_uint,
};

module_param_cb(clpc_force_full_hold_windows, &aurora_clpc_hold_ops,
		&clpc_force_full_hold_windows, 0644);
MODULE_PARM_DESC(clpc_force_full_hold_windows,
		 "Continuous CLPC 200 ms hold windows after FeedDetector force_full (0..30, default 4)");

static int aurora_clpc_param_set_feed_force_full(const char *val,
						 const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v > AURORA_CLPC_FEED_FORCE_FULL_MAX)
		return -EINVAL;
	WRITE_ONCE(clpc_feed_force_full, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_feed_force_full_ops = {
	.set = aurora_clpc_param_set_feed_force_full,
	.get = param_get_uint,
};

module_param_cb(clpc_feed_force_full, &aurora_clpc_feed_force_full_ops,
		&clpc_feed_force_full, 0644);
MODULE_PARM_DESC(clpc_feed_force_full,
		 "FeedDetector CLPC force_full mode (0=off, 1=gpu-bound only, 2=all feed/sustained [default], 3=bound or wanted)");

static int aurora_clpc_param_set_feed_floor(const char *val,
					    const struct kernel_param *kp)
{
	int v;
	int ret = kstrtoint(val, 0, &v);

	if (ret)
		return ret;
	if (v < -1 || v > 100)
		return -EINVAL;
	WRITE_ONCE(clpc_feed_floor_pct, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_feed_floor_ops = {
	.set = aurora_clpc_param_set_feed_floor,
	.get = param_get_int,
};

module_param_cb(clpc_feed_floor_pct, &aurora_clpc_feed_floor_ops,
		&clpc_feed_floor_pct, 0644);
MODULE_PARM_DESC(clpc_feed_floor_pct,
		 "CPU feed-boost min-frequency floor percent (-1=chip default, 0=off, 1..100=override)");

static int aurora_clpc_param_set_max_effort(const char *val,
					    const struct kernel_param *kp)
{
	unsigned int v;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v < AURORA_CLPC_MAX_EFFORT_MIN_PCT || v > 100U)
		return -EINVAL;
	WRITE_ONCE(clpc_max_effort_pct, v);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_max_effort_ops = {
	.set = aurora_clpc_param_set_max_effort,
	.get = param_get_uint,
};

module_param_cb(clpc_max_effort_pct, &aurora_clpc_max_effort_ops,
		&clpc_max_effort_pct, 0644);
MODULE_PARM_DESC(clpc_max_effort_pct,
		 "Hard ceiling on CLPC GPU effort percent (20..100, default 100; snapped to OPP table entry >= opp01 when effort_table is present, ignored on M5 demand_effort)");

static DEFINE_SPINLOCK(aurora_v26_budget_lock);
static void *aurora_v26_rc_budget_ptr;
static void *aurora_v26_ps_budget_ptr;
static u32 aurora_v26_max_power_mw;
static unsigned int clpc_gpu_budget_mw;

static void aurora_v26_apply_budget_locked(void)
{
	u32 max_mw = aurora_v26_max_power_mw;
	u32 req = READ_ONCE(clpc_gpu_budget_mw);
	u32 mw;

	lockdep_assert_held(&aurora_v26_budget_lock);
	if (!max_mw)
		return;
	mw = (req && req < max_mw) ? req : max_mw;
	if (aurora_v26_rc_budget_ptr) {
		WRITE_ONCE(*(u32 *)aurora_v26_rc_budget_ptr, cpu_to_le32(mw));
		aurora_clean_range(aurora_v26_rc_budget_ptr, 4);
	}
	if (aurora_v26_ps_budget_ptr) {
		WRITE_ONCE(*(u32 *)aurora_v26_ps_budget_ptr, cpu_to_le32(mw));
		aurora_clean_range(aurora_v26_ps_budget_ptr, 4);
	}
	aurora_dsb_sy();
}

static int aurora_clpc_param_set_gpu_budget_mw(const char *val,
					       const struct kernel_param *kp)
{
	unsigned int v;
	unsigned long flags;
	int ret = kstrtouint(val, 0, &v);

	if (ret)
		return ret;
	if (v != 0 && (v < 5000U || v > 200000U))
		return -EINVAL;
	WRITE_ONCE(clpc_gpu_budget_mw, v);
	spin_lock_irqsave(&aurora_v26_budget_lock, flags);
	aurora_v26_apply_budget_locked();
	spin_unlock_irqrestore(&aurora_v26_budget_lock, flags);
	return 0;
}

static const struct kernel_param_ops aurora_clpc_gpu_budget_ops = {
	.set = aurora_clpc_param_set_gpu_budget_mw,
	.get = param_get_uint,
};

module_param_cb(clpc_gpu_budget_mw, &aurora_clpc_gpu_budget_ops,
		&clpc_gpu_budget_mw, 0644);
MODULE_PARM_DESC(clpc_gpu_budget_mw,
		 "Live T604x v26b123 GPU power budget cap in mW written to RegionC+0x88 and power_state+0x12c (0=calibrated max, 5000..200000)");

void aurora_shim_clpc_set_v26_budget(void *region_c_budget_ptr,
				     void *power_state_budget_ptr,
				     u32 max_power_mw)
{
	unsigned long flags;

	spin_lock_irqsave(&aurora_v26_budget_lock, flags);
	aurora_v26_rc_budget_ptr = region_c_budget_ptr;
	aurora_v26_ps_budget_ptr = power_state_budget_ptr;
	aurora_v26_max_power_mw = max_power_mw;
	if (max_power_mw && (region_c_budget_ptr || power_state_budget_ptr))
		aurora_v26_apply_budget_locked();
	spin_unlock_irqrestore(&aurora_v26_budget_lock, flags);
}

static u32 aurora_clpc_frame_budget_us_val(void)
{
	u32 v = READ_ONCE(clpc_frame_budget_us);

	if (!v)
		return AURORA_CLPC_FRAME_BUDGET_ORIG_US;
	return clamp(v, AURORA_CLPC_FRAME_BUDGET_MIN_US,
		     AURORA_CLPC_FRAME_BUDGET_MAX_US);
}

static u32 aurora_clpc_headroom_pct_val(void)
{
	return clamp(READ_ONCE(clpc_headroom_pct),
		     AURORA_CLPC_HEADROOM_PCT_MIN,
		     AURORA_CLPC_HEADROOM_PCT_MAX);
}

static u32 aurora_clpc_lift_subfull_us_val(void)
{
	return clamp(READ_ONCE(clpc_lift_subfull_us),
		     AURORA_CLPC_LIFT_SUBFULL_MIN_US,
		     AURORA_CLPC_LIFT_SUBFULL_MAX_US);
}

static u8 aurora_clpc_force_full_hold_windows_val(void)
{
	return (u8)min(READ_ONCE(clpc_force_full_hold_windows),
		       AURORA_CLPC_FORCE_FULL_HOLD_MAX);
}

static u32 aurora_clpc_max_effort_raw(void)
{
	u32 pct = clamp(READ_ONCE(clpc_max_effort_pct),
			AURORA_CLPC_MAX_EFFORT_MIN_PCT, 100U);

	if (pct >= 100U)
		return AURORA_CLPC_EFFORT_FULL;
	return (u32)DIV_ROUND_CLOSEST_ULL((u64)AURORA_CLPC_EFFORT_FULL * pct,
					  100ULL);
}

u32 aurora_shim_clpc_feed_force_full_mode(void)
{
	return min(READ_ONCE(clpc_feed_force_full),
		   AURORA_CLPC_FEED_FORCE_FULL_MAX);
}

struct aurora_clpc_ctx {
	struct apple_clpc_gpu *gpu;
	void *effort_ptr;
	aurora_clpc_in_flight_fn in_flight_fn;
	void *in_flight_arg;
	struct mutex lock;
	/* Serializes active transitions and effort writes, inside lock when both are held. */
	spinlock_t state_lock;
	atomic64_t poke_seq;
	struct work_struct wake_work;
	struct delayed_work idle_work;
	struct hrtimer effort_timer;
	struct hrtimer lift_timer;
	atomic_t active;
	atomic_t effort_held;
	atomic_t effort_value;
	atomic_t dying;
	u64 drain_seq;
	u64 busy_start_ns;
	u32 effort_table[AURORA_CLPC_EFFORT_TABLE_MAX];
	u32 effort_table_len;
	u32 effort_idx;
	u32 window_effort;
	u32 work_norm;
	u8 down_hold;
	bool force_full_hold;
	bool gpu_busy;
	bool busy_valid;
	bool effort_light;
	bool force_full;
	bool boost_busy;
	bool clpc_busy_scaled;
	u32 busy_permille;
	u32 busy_exec_permille;
	bool pmgr_tracked;
	bool pmgr_busy;
	bool demand_effort;
	bool split_effort;
	u32 demand_target;
	unsigned long last_poke_jiffies;
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	atomic_t kunit_active_calls;
	atomic_t kunit_inactive_calls;
	atomic_t kunit_clear_busy_calls;
	bool kunit_clpc_busy_valid;
	u32 kunit_last_clpc_busy;
	bool kunit_has_profile_override;
	u32 kunit_profile_override;
#endif
};

/*
 * Active demand-effort M5 context for immediate host-waiter lift from
 * aurora_out_enable_signaling().
 * Lock order: ctx->lock -> aurora_m5_effort_lock -> ctx->state_lock;
 *             dma_fence->lock -> aurora_m5_effort_lock -> ctx->state_lock.
 */
static DEFINE_SPINLOCK(aurora_m5_effort_lock);
static struct aurora_clpc_ctx *aurora_m5_effort_ctx;
atomic_t aurora_m5_below_full = ATOMIC_INIT(0);

static inline void aurora_clpc_write_effort(void *ptr, u32 val)
{
	u32 *p = ptr;

	if (!p)
		return;
	WRITE_ONCE(p[1], 0);
	WRITE_ONCE(p[0], val);
	aurora_clean_range(p, 64);
	aurora_dsb_sy();
}

static inline void aurora_m5_sync_below_full(const struct aurora_clpc_ctx *ctx)
{
	bool below = ctx->demand_effort && ctx->effort_ptr &&
		     !atomic_read(&ctx->dying) && atomic_read(&ctx->active) &&
		     (u32)atomic_read(&ctx->effort_value) < AURORA_CLPC_EFFORT_FULL;

	if (ctx->demand_effort)
		atomic_set(&aurora_m5_below_full, below ? 1 : 0);
}

/* aurora_clpc_boost_for_waiter() after it found the effort below full. */
void __aurora_clpc_boost_for_waiter(void)
{
	struct aurora_clpc_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&aurora_m5_effort_lock, flags);
	ctx = aurora_m5_effort_ctx;
	if (ctx) {
		spin_lock(&ctx->state_lock);
		if (!atomic_read(&ctx->dying) && atomic_read(&ctx->active) &&
		    ctx->demand_effort && ctx->effort_ptr &&
		    (u32)atomic_read(&ctx->effort_value) < AURORA_CLPC_EFFORT_FULL) {
			hrtimer_try_to_cancel(&ctx->effort_timer);
			ctx->demand_target = AURORA_CLPC_EFFORT_FULL;
			atomic_set(&ctx->effort_held, 1);
			atomic_set(&ctx->effort_value, AURORA_CLPC_EFFORT_FULL);
			aurora_clpc_write_effort(ctx->effort_ptr,
						 AURORA_CLPC_EFFORT_FULL);
			atomic_set(&aurora_m5_below_full, 0);
		}
		spin_unlock(&ctx->state_lock);
	}
	spin_unlock_irqrestore(&aurora_m5_effort_lock, flags);
}

static bool aurora_clpc_is_perf_profile(const struct aurora_clpc_ctx *ctx)
{
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	if (READ_ONCE(ctx->kunit_has_profile_override))
		return READ_ONCE(ctx->kunit_profile_override) ==
		       AURORA_CLPC_PROFILE_PERFORMANCE;
#endif
	if (!ctx->gpu)
		return false;
	return apple_clpc_gpu_profile(ctx->gpu) == PLATFORM_PROFILE_PERFORMANCE;
}

static void aurora_clpc_reset_continuous_locked(struct aurora_clpc_ctx *ctx)
{
	lockdep_assert_held(&ctx->state_lock);
	if (ctx->effort_table_len >= 2)
		WRITE_ONCE(ctx->effort_idx, ctx->effort_table_len - 1);
	else
		WRITE_ONCE(ctx->effort_idx, 0);
	ctx->window_effort = AURORA_CLPC_EFFORT_FULL;
	ctx->work_norm = 0;
	ctx->down_hold = 0;
	ctx->force_full_hold = false;
	WRITE_ONCE(ctx->effort_light, false);
}

static bool aurora_clpc_effort_light_locked(const struct aurora_clpc_ctx *ctx)
{
	if (!ctx->busy_valid || !ctx->effort_light)
		return false;
	if (!ctx->demand_effort && ctx->effort_table_len >= 2 &&
	    (ctx->force_full || aurora_clpc_is_perf_profile(ctx) ||
	     ctx->effort_idx + 1 >= ctx->effort_table_len))
		return false;
	return true;
}

static u32 aurora_clpc_snapped_cap_raw(const struct aurora_clpc_ctx *ctx)
{
	u32 raw_cap = aurora_clpc_max_effort_raw();
	u32 len = smp_load_acquire(&ctx->effort_table_len);
	u32 snapped, i;

	if (raw_cap >= AURORA_CLPC_EFFORT_FULL)
		return AURORA_CLPC_EFFORT_FULL;
	if (len < 2 || len > AURORA_CLPC_EFFORT_TABLE_MAX)
		return raw_cap;
	snapped = READ_ONCE(ctx->effort_table[0]);
	if (!snapped)
		return raw_cap;
	for (i = 1; i < len; i++) {
		u32 entry = READ_ONCE(ctx->effort_table[i]);

		if (entry && entry <= raw_cap)
			snapped = entry;
		else
			break;
	}
	return snapped;
}

static u32 aurora_clpc_max_effort_idx_locked(const struct aurora_clpc_ctx *ctx)
{
	u32 raw_cap = aurora_clpc_max_effort_raw();
	u32 i, idx = 0;

	if (ctx->effort_table_len < 2)
		return 0;
	if (raw_cap >= AURORA_CLPC_EFFORT_FULL)
		return ctx->effort_table_len - 1;
	for (i = 0; i < ctx->effort_table_len; i++) {
		if (ctx->effort_table[i] <= raw_cap)
			idx = i;
		else
			break;
	}
	return idx;
}

static u32 aurora_clpc_cap_effort_locked(const struct aurora_clpc_ctx *ctx,
					 u32 effort)
{
	if (ctx->demand_effort)
		return effort;
	return min(effort, aurora_clpc_snapped_cap_raw(ctx));
}

static u32 aurora_clpc_effort_target_locked(const struct aurora_clpc_ctx *ctx)
{
	u32 target;

	if (ctx->demand_effort)
		return ctx->demand_target;
	if (ctx->effort_table_len < 2)
		return aurora_clpc_max_effort_raw();
	if (!ctx->busy_valid || ctx->force_full ||
	    aurora_clpc_is_perf_profile(ctx))
		target = AURORA_CLPC_EFFORT_FULL;
	else
		target = ctx->effort_table[min(ctx->effort_idx,
					       ctx->effort_table_len - 1)];
	return min(target,
		   ctx->effort_table[aurora_clpc_max_effort_idx_locked(ctx)]);
}

static u32 aurora_clpc_scale_busy(u32 permille, u32 effort)
{
	return (u32)(((u64)permille * effort + (AURORA_CLPC_EFFORT_FULL >> 1)) /
		     AURORA_CLPC_EFFORT_FULL);
}

static u32 aurora_clpc_reported_busy_locked(const struct aurora_clpc_ctx *ctx,
					    bool *scaled)
{
	u32 target;

	if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
	    ctx->boost_busy) {
		*scaled = false;
		return 1000U;
	}
	target = aurora_clpc_effort_target_locked(ctx);
	if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
	    target < AURORA_CLPC_EFFORT_FULL) {
		*scaled = true;
		return ctx->work_norm;
	}
	*scaled = false;
	return ctx->busy_permille;
}

static void aurora_clpc_push_busy_locked(struct aurora_clpc_ctx *ctx,
					 u32 reported, bool scaled)
{
	lockdep_assert_held(&ctx->state_lock);
	WRITE_ONCE(ctx->clpc_busy_scaled, scaled);
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	WRITE_ONCE(ctx->kunit_last_clpc_busy, reported);
	WRITE_ONCE(ctx->kunit_clpc_busy_valid, true);
#endif
	if (ctx->gpu)
		apple_clpc_gpu_set_busy(ctx->gpu, reported);
}

static void aurora_clpc_clear_busy_locked(struct aurora_clpc_ctx *ctx)
{
	lockdep_assert_held(&ctx->state_lock);
	WRITE_ONCE(ctx->clpc_busy_scaled, false);
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	WRITE_ONCE(ctx->kunit_clpc_busy_valid, false);
	atomic_inc(&ctx->kunit_clear_busy_calls);
#endif
	if (ctx->gpu)
		apple_clpc_gpu_clear_busy(ctx->gpu);
}

static void aurora_clpc_gpu_set_inactive(struct aurora_clpc_ctx *ctx)
{
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	atomic_inc(&ctx->kunit_inactive_calls);
#endif
	if (ctx->gpu)
		apple_clpc_gpu_set_active(ctx->gpu, false);
}

static void aurora_clpc_restore_unscaled_busy_locked(struct aurora_clpc_ctx *ctx)
{
	if (ctx->clpc_busy_scaled && ctx->busy_valid) {
		u32 reported = (ctx->effort_table_len >= 2 &&
				!ctx->demand_effort && ctx->boost_busy) ?
			       1000U : ctx->busy_permille;

		aurora_clpc_push_busy_locked(ctx, reported, false);
	}
}

static bool aurora_clpc_need_effort_update(const struct aurora_clpc_ctx *ctx,
					   bool has_demand_val, u32 effort)
{
	u32 cur, max_raw;

	if (!atomic_read(&ctx->effort_held))
		return true;
	cur = (u32)atomic_read(&ctx->effort_value);
	if (READ_ONCE(ctx->demand_effort))
		return has_demand_val && cur != effort;
	if (!cur)
		return true;
	max_raw = aurora_clpc_snapped_cap_raw(ctx);
	if (smp_load_acquire(&ctx->effort_table_len) < 2)
		return cur != max_raw;
	if (cur > max_raw)
		return true;
	if ((cur < max_raw ||
	     (max_raw == AURORA_CLPC_EFFORT_FULL &&
	      READ_ONCE(ctx->clpc_busy_scaled))) &&
	    (READ_ONCE(ctx->force_full) || aurora_clpc_is_perf_profile(ctx)))
		return true;
	return false;
}

static bool aurora_clpc_effort_try_clear_locked(struct aurora_clpc_ctx *ctx)
{
	if (atomic_read(&ctx->dying) || !atomic_read(&ctx->effort_held))
		return false;
	if (ctx->gpu_busy || (u64)atomic64_read(&ctx->poke_seq) != ctx->drain_seq)
		return false;
	if (!ctx->split_effort || !aurora_clpc_effort_light_locked(ctx))
		return false;
	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	aurora_m5_sync_below_full(ctx);
	return true;
}

static enum hrtimer_restart aurora_clpc_effort_timer_fn(struct hrtimer *timer)
{
	struct aurora_clpc_ctx *ctx =
		container_of(timer, struct aurora_clpc_ctx, effort_timer);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	aurora_clpc_effort_try_clear_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	return HRTIMER_NORESTART;
}

static u64 aurora_clpc_lift_ns_locked(const struct aurora_clpc_ctx *ctx)
{
	u32 subfull_us = aurora_clpc_lift_subfull_us_val();
	u32 opp01_us = min(AURORA_CLPC_LIFT_OPP01_US, subfull_us);

	return (u64)(ctx->effort_idx == 0 ? opp01_us : subfull_us) *
	       NSEC_PER_USEC;
}

static void aurora_clpc_sync_lift_locked(struct aurora_clpc_ctx *ctx)
{
	u64 now_ns, elapsed_ns, lift_ns, rem_ns;
	u32 cap_idx, cap_effort;

	lockdep_assert_held(&ctx->state_lock);
	if (atomic_read(&ctx->dying) || !ctx->gpu_busy ||
	    !atomic_read(&ctx->active) || ctx->demand_effort ||
	    ctx->effort_table_len < 2) {
		hrtimer_try_to_cancel(&ctx->lift_timer);
		return;
	}
	cap_idx = aurora_clpc_max_effort_idx_locked(ctx);
	cap_effort = ctx->effort_table[cap_idx];
	if (aurora_clpc_effort_target_locked(ctx) >= cap_effort) {
		hrtimer_try_to_cancel(&ctx->lift_timer);
		return;
	}
	now_ns = ktime_get_ns();
	if (!ctx->busy_start_ns || now_ns < ctx->busy_start_ns)
		ctx->busy_start_ns = now_ns;
	lift_ns = aurora_clpc_lift_ns_locked(ctx);
	elapsed_ns = now_ns - ctx->busy_start_ns;
	if (elapsed_ns >= lift_ns) {
		WRITE_ONCE(ctx->effort_idx, cap_idx);
		ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
		ctx->force_full_hold = false;
		ctx->window_effort = cap_effort;
		hrtimer_try_to_cancel(&ctx->lift_timer);
		return;
	}
	rem_ns = lift_ns - elapsed_ns;
	hrtimer_start(&ctx->lift_timer, ns_to_ktime(rem_ns),
		      HRTIMER_MODE_REL_SOFT);
}

static bool aurora_clpc_lift_try_locked(struct aurora_clpc_ctx *ctx)
{
	u64 now_ns, lift_ns;
	u32 cap_idx, cap_effort;

	lockdep_assert_held(&ctx->state_lock);
	if (atomic_read(&ctx->dying) || !ctx->gpu_busy ||
	    !atomic_read(&ctx->active) || ctx->demand_effort ||
	    ctx->effort_table_len < 2)
		return false;
	cap_idx = aurora_clpc_max_effort_idx_locked(ctx);
	cap_effort = ctx->effort_table[cap_idx];
	if (aurora_clpc_effort_target_locked(ctx) >= cap_effort)
		return false;
	if (!ctx->busy_start_ns)
		return false;
	now_ns = ktime_get_ns();
	lift_ns = aurora_clpc_lift_ns_locked(ctx);
	if (now_ns < ctx->busy_start_ns ||
	    now_ns - ctx->busy_start_ns < lift_ns)
		return false;
	WRITE_ONCE(ctx->effort_idx, cap_idx);
	ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
	ctx->force_full_hold = false;
	ctx->window_effort = cap_effort;
	if (ctx->effort_ptr &&
	    (u32)atomic_read(&ctx->effort_value) != cap_effort) {
		atomic_set(&ctx->effort_held, 1);
		atomic_set(&ctx->effort_value, cap_effort);
		aurora_clpc_write_effort(ctx->effort_ptr, cap_effort);
	}
	if (cap_effort == AURORA_CLPC_EFFORT_FULL)
		aurora_clpc_restore_unscaled_busy_locked(ctx);
	return true;
}

static enum hrtimer_restart aurora_clpc_lift_timer_fn(struct hrtimer *timer)
{
	struct aurora_clpc_ctx *ctx =
		container_of(timer, struct aurora_clpc_ctx, lift_timer);
	unsigned long flags;

	spin_lock_irqsave(&ctx->state_lock, flags);
	aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	return HRTIMER_NORESTART;
}

static void aurora_clpc_step_continuous_locked(struct aurora_clpc_ctx *ctx,
					       u32 clamped_exec,
					       u32 max_run_us,
					       bool forced_now)
{
	u32 n = ctx->effort_table_len;
	u32 top_idx = n - 1;
	u32 cap_idx = aurora_clpc_max_effort_idx_locked(ctx);
	u32 cap_effort = ctx->effort_table[cap_idx];
	u32 cur_idx = min(ctx->effort_idx, top_idx);
	u32 eff_win = forced_now ? cap_effort : ctx->window_effort;
	u32 eff0 = ctx->effort_table[0];
	u32 budget_us = aurora_clpc_frame_budget_us_val();
	u32 headroom_pct = aurora_clpc_headroom_pct_val();
	u32 lift_subfull_us = aurora_clpc_lift_subfull_us_val();
	u32 frame_full_us = max3(AURORA_CLPC_FRAME_FULL_US, lift_subfull_us,
				 budget_us + 1200U);
	u32 work_norm, min_idx, up_idx, next_idx, i;
	u64 pred_duty_0, pred_run_0, req_util, req_frame, req;
	bool opp01_ok;

	lockdep_assert_held(&ctx->state_lock);
	if (!eff_win || eff_win > AURORA_CLPC_EFFORT_FULL)
		eff_win = AURORA_CLPC_EFFORT_FULL;

	work_norm = aurora_clpc_scale_busy(clamped_exec, eff_win);
	ctx->work_norm = work_norm;

	if (work_norm < AURORA_CLPC_EFFORT_LIGHT_ENTER)
		WRITE_ONCE(ctx->effort_light, true);
	else if (work_norm >= AURORA_CLPC_EFFORT_LIGHT_EXIT)
		WRITE_ONCE(ctx->effort_light, false);

	if (forced_now) {
		WRITE_ONCE(ctx->effort_idx, cap_idx);
		if (ctx->down_hold < AURORA_CLPC_DOWN_HOLD_WINDOWS)
			ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
		ctx->window_effort = cap_effort;
		return;
	}

	pred_duty_0 = DIV_ROUND_UP_ULL((u64)clamped_exec * eff_win, eff0);
	pred_run_0 = DIV_ROUND_UP_ULL((u64)max_run_us * eff_win, eff0);
	if (cur_idx == 0) {
		u32 stay_duty = READ_ONCE(clpc_feed_force_full) == 0 ?
				AURORA_CLPC_OPP01_NOFEED_STAY_DUTY_PERMILLE :
				AURORA_CLPC_OPP01_STAY_DUTY_PERMILLE;

		opp01_ok = pred_duty_0 < stay_duty &&
			   pred_run_0 < AURORA_CLPC_OPP01_STAY_RUN_US;
	} else {
		u32 enter_duty = READ_ONCE(clpc_feed_force_full) == 0 ?
				 AURORA_CLPC_OPP01_NOFEED_ENTER_DUTY_PERMILLE :
				 AURORA_CLPC_OPP01_ENTER_DUTY_PERMILLE;

		opp01_ok = pred_duty_0 < enter_duty &&
			   pred_run_0 < AURORA_CLPC_OPP01_ENTER_RUN_US;
	}
	min_idx = opp01_ok ? 0U : min(1U, cap_idx);

	if (clamped_exec >= AURORA_CLPC_SAT_PERMILLE ||
	    max_run_us >= frame_full_us) {
		req = cap_effort;
	} else {
		req_util = DIV_ROUND_UP_ULL((u64)clamped_exec * eff_win *
					    headroom_pct,
					    100000ULL);
		req_frame = DIV_ROUND_UP_ULL((u64)max_run_us * eff_win,
					     budget_us);
		req = min_t(u64, cap_effort,
			    max(req_util, req_frame));
	}

	up_idx = cap_idx;
	for (i = min_idx; i <= cap_idx; i++) {
		if (ctx->effort_table[i] >= req) {
			up_idx = i;
			break;
		}
	}

	next_idx = cur_idx;
	if (up_idx > cur_idx) {
		next_idx = up_idx;
		ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
		ctx->force_full_hold = false;
	} else if (up_idx == cur_idx) {
		if (!ctx->force_full_hold)
			ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
	} else {
		u32 down_idx = cur_idx;

		for (i = min_idx; i < cur_idx; i++) {
			if (req * 100ULL <= (u64)ctx->effort_table[i] *
			    (100U - AURORA_CLPC_DOWN_DEADBAND_PCT)) {
				down_idx = i;
				break;
			}
		}
		if (down_idx < cur_idx) {
			if (ctx->force_full_hold && ctx->down_hold > 0) {
				ctx->down_hold--;
				if (!ctx->down_hold)
					ctx->force_full_hold = false;
			} else if (work_norm < AURORA_CLPC_EFFORT_LIGHT_ENTER) {
				next_idx = cur_idx > 1 ? max(down_idx, 1U) : 0U;
				ctx->down_hold = 0;
			} else if (ctx->down_hold > 0) {
				ctx->down_hold--;
			} else {
				next_idx = (cur_idx + down_idx) / 2;
			}
		} else if (!ctx->force_full_hold) {
			ctx->down_hold = AURORA_CLPC_DOWN_HOLD_WINDOWS;
		}
	}

	next_idx = min(next_idx, cap_idx);
	WRITE_ONCE(ctx->effort_idx, next_idx);
	ctx->window_effort = ctx->effort_table[next_idx];
}

static void aurora_clpc_wake_fn(struct work_struct *work)
{
	struct aurora_clpc_ctx *ctx =
		container_of(work, struct aurora_clpc_ctx, wake_work);

	mutex_lock(&ctx->lock);
	if (!atomic_read(&ctx->dying) && atomic_read(&ctx->active)) {
		if (ctx->pmgr_tracked && !ctx->pmgr_busy &&
		    apple_pmgr_gpu_busy_get() == 0)
			smp_store_release(&ctx->pmgr_busy, true);
		if (ctx->gpu)
			apple_clpc_gpu_set_active(ctx->gpu, true);
	}
	mutex_unlock(&ctx->lock);
}

void aurora_shim_clpc_quiesce(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;
	bool put_pmgr;

	if (!ctx)
		return;
	cancel_delayed_work_sync(&ctx->idle_work);
	cancel_work_sync(&ctx->wake_work);
	mutex_lock(&ctx->lock);
	spin_lock_irqsave(&ctx->state_lock, flags);
	atomic_set(&ctx->active, 0);
	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
	WRITE_ONCE(ctx->gpu_busy, false);
	ctx->busy_start_ns = 0;
	WRITE_ONCE(ctx->busy_valid, false);
	aurora_clpc_reset_continuous_locked(ctx);
	WRITE_ONCE(ctx->force_full, false);
	WRITE_ONCE(ctx->boost_busy, false);
	ctx->busy_permille = 0;
	ctx->busy_exec_permille = 0;
	ctx->demand_target = 0;
	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	aurora_m5_sync_below_full(ctx);
	aurora_clpc_clear_busy_locked(ctx);
	put_pmgr = ctx->pmgr_busy;
	WRITE_ONCE(ctx->pmgr_busy, false);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	hrtimer_cancel(&ctx->effort_timer);
	hrtimer_cancel(&ctx->lift_timer);
	aurora_clpc_gpu_set_inactive(ctx);
	if (put_pmgr)
		apple_pmgr_gpu_busy_put();
	mutex_unlock(&ctx->lock);
}

static void aurora_clpc_idle_fn(struct work_struct *work)
{
	struct aurora_clpc_ctx *ctx =
		container_of(to_delayed_work(work), struct aurora_clpc_ctx, idle_work);
	unsigned long idle_jiffies = msecs_to_jiffies(AURORA_CLPC_IDLE_MS);
	u64 seq = atomic64_read(&ctx->poke_seq);
	unsigned long flags, last, elapsed;
	bool put_pmgr;

	/* Sample the sequence before testing the idle interval. */
	smp_rmb();
	last = READ_ONCE(ctx->last_poke_jiffies);
	elapsed = jiffies - last;

	if (atomic_read(&ctx->dying))
		return;

	if (elapsed < idle_jiffies) {
		mod_delayed_work(system_dfl_wq, &ctx->idle_work,
				 max_t(unsigned long, 1, idle_jiffies - elapsed));
		return;
	}

	mutex_lock(&ctx->lock);
	if (atomic_read(&ctx->dying)) {
		mutex_unlock(&ctx->lock);
		return;
	}
	if (ctx->in_flight_fn && ctx->in_flight_fn(ctx->in_flight_arg)) {
		mutex_unlock(&ctx->lock);
		mod_delayed_work(system_dfl_wq, &ctx->idle_work, idle_jiffies);
		return;
	}
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (atomic_read(&ctx->dying)) {
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		mutex_unlock(&ctx->lock);
		return;
	}
	atomic_set(&ctx->active, 0);
	smp_mb();
	if (atomic64_read(&ctx->poke_seq) != seq || READ_ONCE(ctx->last_poke_jiffies) != last) {
		u32 eff;

		atomic_set(&ctx->active, 1);
		WRITE_ONCE(ctx->gpu_busy, true);
		if (!ctx->busy_start_ns)
			ctx->busy_start_ns = ktime_get_ns();
		hrtimer_try_to_cancel(&ctx->effort_timer);
		if (ctx->demand_effort) {
			hrtimer_try_to_cancel(&ctx->lift_timer);
			eff = ctx->demand_target;
			ctx->window_effort = AURORA_CLPC_EFFORT_FULL;
		} else if (ctx->effort_table_len >= 2 && ctx->busy_valid &&
			   !ctx->force_full && !aurora_clpc_is_perf_profile(ctx)) {
			aurora_clpc_sync_lift_locked(ctx);
			eff = aurora_clpc_effort_target_locked(ctx);
			if (eff > ctx->window_effort)
				ctx->window_effort = eff;
		} else {
			hrtimer_try_to_cancel(&ctx->lift_timer);
			eff = aurora_clpc_cap_effort_locked(ctx, AURORA_CLPC_EFFORT_FULL);
			ctx->window_effort = eff;
		}
		atomic_set(&ctx->effort_held, 1);
		atomic_set(&ctx->effort_value, eff);
		aurora_clpc_write_effort(ctx->effort_ptr, eff);
		aurora_m5_sync_below_full(ctx);
		if (!ctx->demand_effort && eff == AURORA_CLPC_EFFORT_FULL)
			aurora_clpc_restore_unscaled_busy_locked(ctx);
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		mutex_unlock(&ctx->lock);
		if (ctx->gpu)
			queue_work(system_dfl_wq, &ctx->wake_work);
		mod_delayed_work(system_dfl_wq, &ctx->idle_work, idle_jiffies);
		return;
	}

	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
	WRITE_ONCE(ctx->gpu_busy, false);
	ctx->busy_start_ns = 0;
	if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
	    !aurora_clpc_is_perf_profile(ctx) && ctx->busy_valid &&
	    ctx->effort_light && ctx->effort_idx <= 1) {
		/*
		 * Preserve light effort_idx across brief 50 ms inter-frame
		 * gaps (24/30 fps video jitter) instead of slamming back to
		 * 0x10000 FULL; a cold heavy burst still lifts in 5 ms via
		 * lift_timer and true 100 ms idle still calls idle_reset().
		 */
		ctx->work_norm = 0;
		ctx->down_hold = 0;
		ctx->force_full_hold = false;
	} else {
		aurora_clpc_reset_continuous_locked(ctx);
	}
	WRITE_ONCE(ctx->force_full, false);
	WRITE_ONCE(ctx->boost_busy, false);
	ctx->busy_permille = 0;
	ctx->busy_exec_permille = 0;
	ctx->demand_target = 0;
	hrtimer_try_to_cancel(&ctx->effort_timer);
	hrtimer_try_to_cancel(&ctx->lift_timer);
	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	aurora_m5_sync_below_full(ctx);
	if (ctx->effort_table_len < 2 || ctx->demand_effort ||
	    aurora_clpc_is_perf_profile(ctx) || !ctx->busy_valid) {
		WRITE_ONCE(ctx->busy_valid, false);
		aurora_clpc_clear_busy_locked(ctx);
	} else {
		/*
		 * Keep busy_valid=true at 0 permille across Balanced/Low-Power
		 * lulls on continuous-table chips so the next light frame wakes
		 * at level 0 instead of slamming CLPC's unknown/top DCS 5
		 * column for 400 ms, while resetting effort_idx to FULL keeps
		 * cold heavy bursts at full 0x10000 effort until a fresh window
		 * is measured.
		 */
		aurora_clpc_push_busy_locked(ctx, 0, false);
	}
	put_pmgr = ctx->pmgr_busy;
	WRITE_ONCE(ctx->pmgr_busy, false);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_clpc_gpu_set_inactive(ctx);
	if (put_pmgr)
		apple_pmgr_gpu_busy_put();
	mutex_unlock(&ctx->lock);
}

static void aurora_clpc_ctx_init(struct aurora_clpc_ctx *ctx,
				 struct apple_clpc_gpu *gpu)
{
	ctx->gpu = gpu;
	mutex_init(&ctx->lock);
	spin_lock_init(&ctx->state_lock);
	atomic64_set(&ctx->poke_seq, 0);
	INIT_WORK(&ctx->wake_work, aurora_clpc_wake_fn);
	INIT_DELAYED_WORK(&ctx->idle_work, aurora_clpc_idle_fn);
	hrtimer_setup(&ctx->effort_timer, aurora_clpc_effort_timer_fn,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	hrtimer_setup(&ctx->lift_timer, aurora_clpc_lift_timer_fn,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL_SOFT);
	ctx->window_effort = AURORA_CLPC_EFFORT_FULL;
	ctx->down_hold = 0;
	ctx->force_full_hold = false;
	atomic_set(&ctx->active, 0);
	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
}

int aurora_shim_clpc_get(struct device *dev, struct aurora_clpc_ctx **out)
{
	struct apple_clpc_gpu *gpu = NULL;
	struct aurora_clpc_ctx *ctx;
	int ret;

	*out = NULL;
	if (!dev)
		return 0;

	ret = apple_clpc_gpu_get(dev, &gpu);
	if (ret == -EPROBE_DEFER || ret == -ENOMEM)
		return ret;
	if (ret)
		gpu = NULL;

	if (!gpu && !IS_ENABLED(CONFIG_APPLE_PMGR_MISC))
		return 0;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		if (gpu)
			apple_clpc_gpu_put(gpu);
		return -ENOMEM;
	}
	aurora_clpc_ctx_init(ctx, gpu);
	/* Only track PMGR GPU busy directly on chips without a CLPC GPU input. */
	if (!apple_clpc_gpu_has_demand(gpu) && IS_ENABLED(CONFIG_APPLE_PMGR_MISC)) {
		apple_pmgr_gpu_tracking_start();
		ctx->pmgr_tracked = true;
	}
	*out = ctx;
	return 0;
}

bool aurora_shim_clpc_has_gpu(const struct aurora_clpc_ctx *ctx)
{
	return ctx && ctx->gpu;
}

u32 aurora_shim_clpc_power_cap_level(const struct aurora_clpc_ctx *ctx,
				     u32 *max_level)
{
	unsigned int max_lvl = 0;
	unsigned int lvl = 0;

	if (ctx && ctx->gpu)
		lvl = apple_clpc_gpu_power_cap_level(ctx->gpu, &max_lvl);
	if (max_level)
		*max_level = max_lvl;
	return lvl;
}

void aurora_shim_clpc_set_in_flight_cb(struct aurora_clpc_ctx *ctx,
				       aurora_clpc_in_flight_fn fn, void *arg)
{
	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	ctx->in_flight_fn = fn;
	ctx->in_flight_arg = arg;
	mutex_unlock(&ctx->lock);
}

void aurora_shim_clpc_set_effort_table(struct aurora_clpc_ctx *ctx,
				       const u32 *efforts, u32 count)
{
	u32 valid_table[AURORA_CLPC_EFFORT_TABLE_MAX];
	u32 valid_count = 0, i;
	unsigned long flags;

	if (!ctx)
		return;
	if (efforts && count >= 2 && count <= AURORA_CLPC_EFFORT_TABLE_MAX) {
		bool ok = true;
		u32 prev = 0;

		for (i = 0; i < count; i++) {
			u32 val = efforts[i];

			if (!val || val <= prev || val > AURORA_CLPC_EFFORT_FULL) {
				ok = false;
				break;
			}
			valid_table[i] = val;
			prev = val;
		}
		if (ok && valid_table[count - 1] == AURORA_CLPC_EFFORT_FULL)
			valid_count = count;
	}

	mutex_lock(&ctx->lock);
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (valid_count >= 2) {
		u32 old_target = aurora_clpc_effort_target_locked(ctx);
		u32 old_len = ctx->effort_table_len;
		u32 new_idx = valid_count - 1;

		for (i = 0; i < valid_count; i++)
			WRITE_ONCE(ctx->effort_table[i], valid_table[i]);
		smp_store_release(&ctx->effort_table_len, valid_count);
		if (old_len >= 2) {
			for (i = 0; i < valid_count; i++) {
				if (ctx->effort_table[i] >= old_target) {
					new_idx = i;
					break;
				}
			}
			WRITE_ONCE(ctx->effort_idx, new_idx);
			if (ctx->window_effort < ctx->effort_table[new_idx])
				ctx->window_effort = ctx->effort_table[new_idx];
		} else {
			WRITE_ONCE(ctx->effort_idx, valid_count - 1);
			ctx->window_effort = AURORA_CLPC_EFFORT_FULL;
			ctx->down_hold = 0;
			ctx->force_full_hold = false;
		}
	} else {
		smp_store_release(&ctx->effort_table_len, 0);
		WRITE_ONCE(ctx->effort_idx, 0);
		ctx->window_effort = AURORA_CLPC_EFFORT_FULL;
		ctx->down_hold = 0;
		ctx->force_full_hold = false;
	}
	if (!atomic_read(&ctx->dying) && !ctx->demand_effort) {
		u32 target;

		aurora_clpc_sync_lift_locked(ctx);
		target = aurora_clpc_effort_target_locked(ctx);

		if (ctx->effort_ptr && atomic_read(&ctx->active) &&
		    atomic_read(&ctx->effort_held) &&
		    (u32)atomic_read(&ctx->effort_value) != target) {
			atomic_set(&ctx->effort_value, target);
			aurora_clpc_write_effort(ctx->effort_ptr, target);
		}
		if (target == AURORA_CLPC_EFFORT_FULL) {
			aurora_clpc_restore_unscaled_busy_locked(ctx);
		} else if (ctx->busy_valid && ctx->clpc_busy_scaled) {
			bool scaled = false;
			u32 reported =
				aurora_clpc_reported_busy_locked(ctx, &scaled);

			aurora_clpc_push_busy_locked(ctx, reported, scaled);
		}
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	mutex_unlock(&ctx->lock);
}

void aurora_shim_clpc_set_force_full(struct aurora_clpc_ctx *ctx,
				     bool force_full, bool boost_busy)
{
	unsigned long flags;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	if (READ_ONCE(ctx->force_full) == force_full &&
	    READ_ONCE(ctx->boost_busy) == boost_busy)
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (!atomic_read(&ctx->dying) &&
	    (ctx->force_full != force_full || ctx->boost_busy != boost_busy)) {
		bool force_changed = ctx->force_full != force_full;
		bool boost_changed = ctx->boost_busy != boost_busy;
		bool boost_rising = boost_busy && !ctx->boost_busy;
		u32 cap_idx = ctx->effort_table_len >= 2 ?
			      aurora_clpc_max_effort_idx_locked(ctx) : 0;
		u32 cap_effort = aurora_clpc_cap_effort_locked(ctx,
							       AURORA_CLPC_EFFORT_FULL);

		if (ctx->force_full || force_full)
			ctx->window_effort = cap_effort;
		WRITE_ONCE(ctx->force_full, force_full);
		WRITE_ONCE(ctx->boost_busy, boost_busy);
		if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
		    boost_rising &&
		    (ctx->effort_idx < cap_idx || ctx->force_full_hold)) {
			u8 hold_wins = aurora_clpc_force_full_hold_windows_val();

			WRITE_ONCE(ctx->effort_idx, cap_idx);
			ctx->down_hold = hold_wins;
			ctx->force_full_hold = hold_wins > 0;
		}
		if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
		    force_changed) {
			aurora_clpc_sync_lift_locked(ctx);
			if (force_full) {
				hrtimer_try_to_cancel(&ctx->effort_timer);
				if (ctx->effort_ptr && atomic_read(&ctx->active) &&
				    (READ_ONCE(ctx->gpu_busy) ||
				     atomic_read(&ctx->effort_held)) &&
				    (u32)atomic_read(&ctx->effort_value) !=
				    cap_effort) {
					atomic_set(&ctx->effort_held, 1);
					atomic_set(&ctx->effort_value,
						   cap_effort);
					aurora_clpc_write_effort(ctx->effort_ptr,
								 cap_effort);
				}
			} else if (ctx->effort_ptr && atomic_read(&ctx->active) &&
				   atomic_read(&ctx->effort_held)) {
				u32 target = aurora_clpc_effort_target_locked(ctx);

				if ((u32)atomic_read(&ctx->effort_value) != target) {
					atomic_set(&ctx->effort_value, target);
					aurora_clpc_write_effort(ctx->effort_ptr, target);
				}
			}
		}
		if (ctx->effort_table_len >= 2 && !ctx->demand_effort &&
		    ctx->busy_valid && (boost_changed || force_changed)) {
			bool scaled = false;
			u32 reported =
				aurora_clpc_reported_busy_locked(ctx, &scaled);

			aurora_clpc_push_busy_locked(ctx, reported, scaled);
		}
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void aurora_shim_clpc_set_effort(struct aurora_clpc_ctx *ctx, void *effort_ptr,
				 bool demand_effort, bool split_effort)
{
	unsigned long flags;

	if (!ctx)
		return;
	mutex_lock(&ctx->lock);
	spin_lock_irqsave(&aurora_m5_effort_lock, flags);
	spin_lock(&ctx->state_lock);
	ctx->effort_ptr = effort_ptr;
	WRITE_ONCE(ctx->demand_effort, demand_effort);
	WRITE_ONCE(ctx->split_effort, effort_ptr && split_effort);
	if (effort_ptr && demand_effort && !atomic_read(&ctx->dying)) {
		aurora_m5_effort_ctx = ctx;
	} else if (aurora_m5_effort_ctx == ctx) {
		aurora_m5_effort_ctx = NULL;
		atomic_set(&aurora_m5_below_full, 0);
	}
	if (!effort_ptr) {
		atomic_set(&ctx->effort_held, 0);
		atomic_set(&ctx->effort_value, 0);
	} else if (atomic_read(&ctx->effort_held) && !atomic_read(&ctx->dying)) {
		u32 target;

		if (!ctx->demand_effort)
			aurora_clpc_sync_lift_locked(ctx);
		target = aurora_clpc_effort_target_locked(ctx);
		atomic_set(&ctx->effort_value, target);
		aurora_clpc_write_effort(effort_ptr, target);
		if (!ctx->demand_effort && target == AURORA_CLPC_EFFORT_FULL)
			aurora_clpc_restore_unscaled_busy_locked(ctx);
	}
	aurora_m5_sync_below_full(ctx);
	spin_unlock(&ctx->state_lock);
	spin_unlock_irqrestore(&aurora_m5_effort_lock, flags);
	if (!effort_ptr || !split_effort)
		hrtimer_cancel(&ctx->effort_timer);
	if (!effort_ptr)
		hrtimer_cancel(&ctx->lift_timer);
	mutex_unlock(&ctx->lock);
}

void aurora_shim_clpc_poke_effort(struct aurora_clpc_ctx *ctx, u32 effort,
				  u64 seen_waits)
{
	unsigned long flags, now_jiffies;
	bool need_wake = false;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	atomic64_inc(&ctx->poke_seq);
	now_jiffies = jiffies;
	if (READ_ONCE(ctx->last_poke_jiffies) != now_jiffies)
		WRITE_ONCE(ctx->last_poke_jiffies, now_jiffies);
	/* Pair with the idle worker's and drain handler's barriers. */
	smp_mb();
	if (unlikely(!atomic_read(&ctx->active) ||
		     aurora_clpc_need_effort_update(ctx, true, effort) ||
		     !READ_ONCE(ctx->gpu_busy))) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		if (!atomic_read(&ctx->dying)) {
			bool was_active = atomic_read(&ctx->active) != 0;
			bool was_held = atomic_read(&ctx->effort_held) != 0;
			u32 target;

			if (ctx->force_full || aurora_clpc_is_perf_profile(ctx))
				ctx->window_effort =
					aurora_clpc_cap_effort_locked(ctx,
								      AURORA_CLPC_EFFORT_FULL);
			if (!ctx->gpu_busy) {
				WRITE_ONCE(ctx->gpu_busy, true);
				ctx->busy_start_ns = ktime_get_ns();
			}
			hrtimer_try_to_cancel(&ctx->effort_timer);
			if (!was_active) {
				atomic_set(&ctx->active, 1);
				need_wake = true;
			}
			if (ctx->demand_effort) {
				if (effort < AURORA_CLPC_EFFORT_FULL &&
				    ctx->effort_ptr) {
					atomic_set(&aurora_m5_below_full, 1);
					/*
					 * Dekker pairing with aurora_out_enable_signaling():
					 * order below_full=1 before reading waiter counters.
					 */
					smp_mb();
					if (atomic_read(&aurora_out_waiters) > 0 ||
					    (u64)atomic64_read(&aurora_out_waits) != seen_waits)
						effort = AURORA_CLPC_EFFORT_FULL;
				}
				ctx->demand_target = effort;
				target = effort;
			} else {
				aurora_clpc_sync_lift_locked(ctx);
				target = aurora_clpc_effort_target_locked(ctx);
				if (target > ctx->window_effort)
					ctx->window_effort = target;
			}
			if (!was_active || !was_held ||
			    (u32)atomic_read(&ctx->effort_value) != target) {
				atomic_set(&ctx->effort_held, 1);
				atomic_set(&ctx->effort_value, target);
				aurora_clpc_write_effort(ctx->effort_ptr, target);
			}
			aurora_m5_sync_below_full(ctx);
			if (!ctx->demand_effort &&
			    target == AURORA_CLPC_EFFORT_FULL)
				aurora_clpc_restore_unscaled_busy_locked(ctx);
		}
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		if (need_wake) {
			if (ctx->gpu)
				queue_work(system_dfl_wq, &ctx->wake_work);
			mod_delayed_work(system_dfl_wq, &ctx->idle_work,
					 msecs_to_jiffies(AURORA_CLPC_IDLE_MS));
		}
	}
	if (ctx->gpu)
		apple_clpc_gpu_poke(ctx->gpu, 1);
#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
	atomic_inc(&ctx->kunit_active_calls);
#endif

	/*
	 * On chips without a CLPC GPU input, confirm apple-pmgr-misc fabric,
	 * DCS, and display rails synchronously before ringing the GPU doorbell
	 * and retry on the next poke if a prior call raced suspend (-EAGAIN).
	 * Checking need_wake || !smp_load_acquire(&ctx->pmgr_busy) serializes
	 * behind any in-progress idle/quiesce clear_active() under ctx->lock.
	 */
	if (ctx->pmgr_tracked &&
	    unlikely(need_wake || !smp_load_acquire(&ctx->pmgr_busy))) {
		mutex_lock(&ctx->lock);
		if (!atomic_read(&ctx->dying) && atomic_read(&ctx->active) &&
		    !ctx->pmgr_busy && apple_pmgr_gpu_busy_get() == 0) {
			smp_store_release(&ctx->pmgr_busy, true);
			mod_delayed_work(system_dfl_wq, &ctx->idle_work,
					 msecs_to_jiffies(AURORA_CLPC_IDLE_MS));
		}
		mutex_unlock(&ctx->lock);
	}
}

void aurora_shim_clpc_repoke_effort(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags, now_jiffies;
	bool need_wake = false;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	atomic64_inc(&ctx->poke_seq);
	now_jiffies = jiffies;
	if (READ_ONCE(ctx->last_poke_jiffies) != now_jiffies)
		WRITE_ONCE(ctx->last_poke_jiffies, now_jiffies);
	/* Pair with the idle worker's and drain handler's barriers. */
	smp_mb();
	if (unlikely(!atomic_read(&ctx->active) ||
		     aurora_clpc_need_effort_update(ctx, false, 0) ||
		     !READ_ONCE(ctx->gpu_busy))) {
		spin_lock_irqsave(&ctx->state_lock, flags);
		if (!atomic_read(&ctx->dying)) {
			bool was_active = atomic_read(&ctx->active) != 0;
			bool was_held = atomic_read(&ctx->effort_held) != 0;
			u32 target;

			if (ctx->force_full || aurora_clpc_is_perf_profile(ctx))
				ctx->window_effort =
					aurora_clpc_cap_effort_locked(ctx,
								      AURORA_CLPC_EFFORT_FULL);
			if (!ctx->gpu_busy) {
				WRITE_ONCE(ctx->gpu_busy, true);
				ctx->busy_start_ns = ktime_get_ns();
			}
			hrtimer_try_to_cancel(&ctx->effort_timer);
			if (!was_active) {
				atomic_set(&ctx->active, 1);
				need_wake = true;
			}
			if (!ctx->demand_effort)
				aurora_clpc_sync_lift_locked(ctx);
			target = aurora_clpc_effort_target_locked(ctx);
			if (!ctx->demand_effort && target > ctx->window_effort)
				ctx->window_effort = target;
			if (!was_active || !was_held ||
			    (u32)atomic_read(&ctx->effort_value) != target) {
				atomic_set(&ctx->effort_held, 1);
				atomic_set(&ctx->effort_value, target);
				aurora_clpc_write_effort(ctx->effort_ptr, target);
			}
			aurora_m5_sync_below_full(ctx);
			if (!ctx->demand_effort &&
			    target == AURORA_CLPC_EFFORT_FULL)
				aurora_clpc_restore_unscaled_busy_locked(ctx);
		}
		spin_unlock_irqrestore(&ctx->state_lock, flags);
		if (need_wake) {
			if (ctx->gpu)
				apple_clpc_gpu_set_active(ctx->gpu, true);
			if (ctx->gpu || ctx->pmgr_tracked)
				queue_work(system_dfl_wq, &ctx->wake_work);
			mod_delayed_work(system_dfl_wq, &ctx->idle_work,
					 msecs_to_jiffies(AURORA_CLPC_IDLE_MS));
		}
	}
}

bool aurora_shim_clpc_is_ultra_light(const struct aurora_clpc_ctx *ctx)
{
	if (!ctx || atomic_read(&ctx->dying))
		return false;
	return !READ_ONCE(ctx->demand_effort) &&
	       READ_ONCE(ctx->effort_table_len) >= 2 &&
	       READ_ONCE(ctx->busy_valid) &&
	       READ_ONCE(ctx->effort_idx) == 0 &&
	       !READ_ONCE(ctx->force_full) &&
	       !aurora_clpc_is_perf_profile(ctx);
}

u64 aurora_shim_clpc_poke_seq(const struct aurora_clpc_ctx *ctx)
{
	u64 seq;

	if (!ctx)
		return 0;
	seq = (u64)atomic64_read(&ctx->poke_seq);
	/* Order the snapshot before the caller's in-flight slot check. */
	smp_mb();
	return seq;
}

void aurora_shim_clpc_drained(struct aurora_clpc_ctx *ctx, u64 poke_seq)
{
	unsigned long flags;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (!atomic_read(&ctx->dying) && ctx->gpu_busy) {
		if (ctx->force_full || aurora_clpc_is_perf_profile(ctx))
			ctx->window_effort =
				aurora_clpc_cap_effort_locked(ctx,
							      AURORA_CLPC_EFFORT_FULL);
		WRITE_ONCE(ctx->gpu_busy, false);
		/* Pair with poke()'s barrier after incrementing poke_seq. */
		smp_mb();
		if ((u64)atomic64_read(&ctx->poke_seq) != poke_seq) {
			WRITE_ONCE(ctx->gpu_busy, true);
			ctx->busy_start_ns = ktime_get_ns();
			aurora_clpc_sync_lift_locked(ctx);
			spin_unlock_irqrestore(&ctx->state_lock, flags);
			return;
		}
		ctx->busy_start_ns = 0;
		hrtimer_try_to_cancel(&ctx->lift_timer);
		ctx->drain_seq = poke_seq;
		if (ctx->effort_ptr && ctx->split_effort &&
		    atomic_read(&ctx->active) &&
		    atomic_read(&ctx->effort_held) &&
		    atomic_read(&ctx->effort_value) &&
		    aurora_clpc_effort_light_locked(ctx))
			hrtimer_start(&ctx->effort_timer,
				      ms_to_ktime(AURORA_CLPC_EFFORT_IDLE_MS),
				      HRTIMER_MODE_REL_SOFT);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void aurora_shim_clpc_note_submissions(struct aurora_clpc_ctx *ctx, u32 count)
{
	if (!ctx || !ctx->gpu || !count || atomic_read(&ctx->dying))
		return;
	apple_clpc_gpu_note_submissions(ctx->gpu, count);
}

void aurora_shim_clpc_set_power_mw(struct aurora_clpc_ctx *ctx, u32 power_mw)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return;
	apple_clpc_gpu_set_power_mw(ctx->gpu, power_mw);
}

void aurora_shim_clpc_set_busy_exec(struct aurora_clpc_ctx *ctx,
				    u32 permille, u32 exec_permille,
				    u32 max_run_us)
{
	unsigned long flags;
	u32 clamped, clamped_exec;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	clamped = min(permille, 1000U);
	clamped_exec = min(exec_permille, 1000U);
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (!atomic_read(&ctx->dying)) {
		u32 target, cur, reported;
		bool scaled = false;

		ctx->busy_permille = clamped;
		ctx->busy_exec_permille = clamped_exec;
		WRITE_ONCE(ctx->busy_valid, true);
		if (ctx->effort_table_len >= 2 && !ctx->demand_effort) {
			bool forced_now = ctx->force_full ||
					  aurora_clpc_is_perf_profile(ctx);

			aurora_clpc_step_continuous_locked(ctx, clamped_exec,
							   max_run_us,
							   forced_now);
		} else {
			if (clamped < AURORA_CLPC_EFFORT_LIGHT_ENTER)
				WRITE_ONCE(ctx->effort_light, true);
			else if (clamped >= AURORA_CLPC_EFFORT_LIGHT_EXIT)
				WRITE_ONCE(ctx->effort_light, false);
			ctx->work_norm = clamped_exec;
		}
		aurora_clpc_sync_lift_locked(ctx);
		target = aurora_clpc_effort_target_locked(ctx);
		cur = (u32)atomic_read(&ctx->effort_value);
		if (!aurora_clpc_effort_light_locked(ctx)) {
			hrtimer_try_to_cancel(&ctx->effort_timer);
			if (ctx->effort_ptr && atomic_read(&ctx->active) &&
			    (READ_ONCE(ctx->gpu_busy) ||
			     atomic_read(&ctx->effort_held)) &&
			    (!atomic_read(&ctx->effort_held) || cur != target)) {
				atomic_set(&ctx->effort_held, 1);
				atomic_set(&ctx->effort_value, target);
				aurora_clpc_write_effort(ctx->effort_ptr, target);
				aurora_m5_sync_below_full(ctx);
			}
		} else if (ctx->effort_ptr && atomic_read(&ctx->active) &&
			   atomic_read(&ctx->effort_held) && cur != target) {
			atomic_set(&ctx->effort_value, target);
			aurora_clpc_write_effort(ctx->effort_ptr, target);
			aurora_m5_sync_below_full(ctx);
		}
		reported = aurora_clpc_reported_busy_locked(ctx, &scaled);
		aurora_clpc_push_busy_locked(ctx, reported, scaled);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void aurora_shim_clpc_set_busy(struct aurora_clpc_ctx *ctx, u32 permille)
{
	aurora_shim_clpc_set_busy_exec(ctx, permille, permille, 0);
}

void aurora_shim_clpc_idle_reset(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (!atomic_read(&ctx->dying)) {
		u32 cur = (u32)atomic_read(&ctx->effort_value);
		u32 target;

		aurora_clpc_reset_continuous_locked(ctx);
		ctx->busy_permille = 0;
		ctx->busy_exec_permille = 0;
		hrtimer_try_to_cancel(&ctx->effort_timer);
		hrtimer_try_to_cancel(&ctx->lift_timer);
		target = aurora_clpc_effort_target_locked(ctx);
		if (ctx->effort_ptr && atomic_read(&ctx->active) &&
		    (READ_ONCE(ctx->gpu_busy) ||
		     atomic_read(&ctx->effort_held)) &&
		    (!atomic_read(&ctx->effort_held) || cur != target)) {
			atomic_set(&ctx->effort_held, 1);
			atomic_set(&ctx->effort_value, target);
			aurora_clpc_write_effort(ctx->effort_ptr, target);
			aurora_m5_sync_below_full(ctx);
		}
		if (ctx->effort_table_len < 2 || ctx->demand_effort ||
		    aurora_clpc_is_perf_profile(ctx)) {
			WRITE_ONCE(ctx->busy_valid, false);
			aurora_clpc_clear_busy_locked(ctx);
		} else {
			bool scaled = false;
			u32 reported;

			WRITE_ONCE(ctx->busy_valid, true);
			reported = aurora_clpc_reported_busy_locked(ctx, &scaled);
			aurora_clpc_push_busy_locked(ctx, reported, scaled);
		}
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

void aurora_shim_clpc_clear_busy(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx || atomic_read(&ctx->dying))
		return;
	spin_lock_irqsave(&ctx->state_lock, flags);
	if (!atomic_read(&ctx->dying)) {
		u32 cur = (u32)atomic_read(&ctx->effort_value);
		u32 target;

		WRITE_ONCE(ctx->busy_valid, false);
		aurora_clpc_reset_continuous_locked(ctx);
		ctx->busy_permille = 0;
		ctx->busy_exec_permille = 0;
		hrtimer_try_to_cancel(&ctx->effort_timer);
		hrtimer_try_to_cancel(&ctx->lift_timer);
		target = aurora_clpc_effort_target_locked(ctx);
		if (ctx->effort_ptr && atomic_read(&ctx->active) &&
		    (READ_ONCE(ctx->gpu_busy) ||
		     atomic_read(&ctx->effort_held)) &&
		    (!atomic_read(&ctx->effort_held) || cur != target)) {
			atomic_set(&ctx->effort_held, 1);
			atomic_set(&ctx->effort_value, target);
			aurora_clpc_write_effort(ctx->effort_ptr, target);
			aurora_m5_sync_below_full(ctx);
		}
		aurora_clpc_clear_busy_locked(ctx);
	}
	spin_unlock_irqrestore(&ctx->state_lock, flags);
}

u32 aurora_shim_clpc_power_cap(struct aurora_clpc_ctx *ctx)
{
	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return 0;
	return apple_clpc_gpu_power_cap(ctx->gpu);
}

u32 aurora_shim_clpc_profile(const struct aurora_clpc_ctx *ctx)
{
	enum platform_profile_option prof;

	if (!ctx || !ctx->gpu || atomic_read(&ctx->dying))
		return AURORA_CLPC_PROFILE_BALANCED;
	prof = apple_clpc_gpu_profile(ctx->gpu);
	switch (prof) {
	case PLATFORM_PROFILE_LOW_POWER:
		return AURORA_CLPC_PROFILE_LOW_POWER;
	case PLATFORM_PROFILE_PERFORMANCE:
		return AURORA_CLPC_PROFILE_PERFORMANCE;
	default:
		return AURORA_CLPC_PROFILE_BALANCED;
	}
}

static struct device *aurora_macsmc_hwmon_lock(void)
{
	struct device *dev;

	dev = bus_find_device(&platform_bus_type, NULL, "macsmc-hwmon",
			      device_match_name);
	if (!dev)
		return NULL;
	device_lock(dev);
	if (!dev->driver) {
		device_unlock(dev);
		put_device(dev);
		return NULL;
	}
	return dev;
}

static void aurora_macsmc_hwmon_unlock(struct device *dev)
{
	device_unlock(dev);
	put_device(dev);
}

#if IS_ENABLED(CONFIG_THERMAL)
static int aurora_zone_passive_trip(struct thermal_trip *trip, void *data)
{
	int *temp = data;

	if (trip->type == THERMAL_TRIP_PASSIVE &&
	    (*temp == THERMAL_TEMP_INVALID || trip->temperature < *temp))
		*temp = trip->temperature;
	return 0;
}

static int aurora_zone_read(const char *name, int *temp, bool passive_trip)
{
	struct device *hwmon;
	struct thermal_zone_device *zone;
	int ret;

	if (!name || !temp)
		return -EINVAL;
	hwmon = aurora_macsmc_hwmon_lock();
	if (!hwmon)
		return -ENODEV;
	zone = thermal_zone_get_zone_by_name(name);
	if (IS_ERR_OR_NULL(zone)) {
		ret = zone ? PTR_ERR(zone) : -ENODEV;
	} else if (!passive_trip) {
		ret = thermal_zone_get_temp(zone, temp);
	} else {
		int passive = THERMAL_TEMP_INVALID;

		thermal_zone_for_each_trip(zone, aurora_zone_passive_trip, &passive);
		ret = passive == THERMAL_TEMP_INVALID ? -ENODATA : (*temp = passive, 0);
	}
	aurora_macsmc_hwmon_unlock(hwmon);
	return ret;
}

int aurora_shim_zone_temp(const char *name, int *temp)
{
	return aurora_zone_read(name, temp, false);
}

int aurora_shim_zone_passive(const char *name, int *temp)
{
	return aurora_zone_read(name, temp, true);
}
#else
int aurora_shim_zone_temp(const char *name, int *temp) { return -ENODEV; }
int aurora_shim_zone_passive(const char *name, int *temp) { return -ENODEV; }
#endif

int aurora_shim_fans_request(struct device *dev, unsigned int permille,
			     unsigned int min_step_rpm)
{
	struct device *hwmon = dev;
	int ret;

	if (!hwmon) {
		hwmon = aurora_macsmc_hwmon_lock();
		if (!hwmon)
			return permille ? -ENODEV : 0;
	}
	ret = macsmc_hwmon_fans_request(hwmon, permille, min_step_rpm);
	if (!dev)
		aurora_macsmc_hwmon_unlock(hwmon);
	return ret;
}

void aurora_shim_clpc_put(struct aurora_clpc_ctx *ctx)
{
	unsigned long flags;

	if (!ctx)
		return;
	spin_lock_irqsave(&aurora_m5_effort_lock, flags);
	spin_lock(&ctx->state_lock);
	atomic_set(&ctx->dying, 1);
	atomic_set(&ctx->active, 0);
	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
	WRITE_ONCE(ctx->gpu_busy, false);
	ctx->busy_start_ns = 0;
	WRITE_ONCE(ctx->busy_valid, false);
	aurora_clpc_reset_continuous_locked(ctx);
	WRITE_ONCE(ctx->force_full, false);
	WRITE_ONCE(ctx->boost_busy, false);
	WRITE_ONCE(ctx->clpc_busy_scaled, false);
	ctx->busy_permille = 0;
	ctx->busy_exec_permille = 0;
	ctx->demand_target = 0;
	if (aurora_m5_effort_ctx == ctx) {
		aurora_m5_effort_ctx = NULL;
		atomic_set(&aurora_m5_below_full, 0);
	}
	spin_unlock(&ctx->state_lock);
	spin_unlock_irqrestore(&aurora_m5_effort_lock, flags);
	hrtimer_cancel(&ctx->effort_timer);
	hrtimer_cancel(&ctx->lift_timer);
	/* Disable idle_work BEFORE wake_work because idle_work can re-queue wake_work. */
	disable_delayed_work_sync(&ctx->idle_work);
	disable_work_sync(&ctx->wake_work);
	aurora_clpc_write_effort(READ_ONCE(ctx->effort_ptr), 0);
	WRITE_ONCE(ctx->effort_ptr, NULL);
	if (ctx->gpu) {
		apple_clpc_gpu_set_active(ctx->gpu, false);
		apple_clpc_gpu_clear_busy(ctx->gpu);
		apple_clpc_gpu_put(ctx->gpu);
	}
	if (READ_ONCE(ctx->pmgr_busy)) {
		apple_pmgr_gpu_busy_put();
		WRITE_ONCE(ctx->pmgr_busy, false);
	}
	if (ctx->pmgr_tracked) {
		apple_pmgr_gpu_tracking_stop();
		ctx->pmgr_tracked = false;
	}
	kfree(ctx);
}

#if IS_ENABLED(CONFIG_CPU_FREQ) || IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
static unsigned int aurora_feed_effective_floor_pct(unsigned int default_pct)
{
	int ov = READ_ONCE(clpc_feed_floor_pct);

	if (ov >= 0 && ov <= 100)
		return (unsigned int)ov;
	return min(default_pct, 100U);
}

static u32 aurora_feed_target_floor(u32 maximum, unsigned int floor_pct, bool enabled)
{
	if (enabled && floor_pct > 0)
		return (u32)(((u64)maximum * floor_pct) / 100ULL);
	return FREQ_QOS_MIN_DEFAULT_VALUE;
}
#endif

#if IS_ENABLED(CONFIG_DRM_AURORA_KUNIT_TEST)
static u32 aurora_clpc_read_effort(const u32 *effort)
{
	return READ_ONCE(effort[0]);
}

static void aurora_clpc_kunit_poke(struct aurora_clpc_ctx *ctx)
{
	aurora_shim_clpc_poke_effort(ctx, 0x10000U, 0);
}

static void aurora_clpc_kunit_quiesce_action(void *data)
{
	struct aurora_clpc_ctx *ctx = data;

	aurora_shim_clpc_set_in_flight_cb(ctx, NULL, NULL);
	aurora_shim_clpc_quiesce(ctx);
}

static struct aurora_clpc_ctx *aurora_clpc_kunit_new_ctx(struct kunit *test,
							 u32 **effort_out)
{
	struct aurora_clpc_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	u32 *effort = kunit_kzalloc(test, 64, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, effort);
	aurora_clpc_ctx_init(ctx, NULL);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, aurora_clpc_kunit_quiesce_action, ctx),
			0);
	*effort_out = effort;
	return ctx;
}

static void aurora_clpc_effort_light_drain_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);

	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_shim_clpc_set_busy(ctx, 20);
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);

	/* While work is still running (not drained), effort stays at full. */
	usleep_range(5000, 6000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * Once a light (<160 permille) frame drains, effort drops after the
	 * 2 ms drain delay while ctx->active keeps its 50 ms hold.
	 */
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);

	/* Next paced 60 Hz frame restores full effort immediately on poke. */
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_held), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
}

static void aurora_clpc_effort_heavy_and_unknown_hold_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	unsigned long flags;
	bool cleared;

	aurora_shim_clpc_set_effort(ctx, effort, false, true);

	/* Unknown busy share fails safe and holds full effort across drain. */
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	usleep_range(5000, 6000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* Heavy busy share (>=160 permille from unknown) keeps the full 50 ms hold. */
	aurora_shim_clpc_set_busy(ctx, AURORA_CLPC_EFFORT_LIGHT_ENTER);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	usleep_range(5000, 6000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * Rising busy share above the exit threshold exits light mode so a
	 * timer callback racing with set_busy() cannot clear effort.
	 */
	aurora_shim_clpc_set_busy(ctx, 20);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_set_busy(ctx, AURORA_CLPC_EFFORT_LIGHT_EXIT);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	cleared = aurora_clpc_effort_try_clear_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* Clearing busy share back to unknown also prevents light-drain clear. */
	aurora_shim_clpc_set_busy(ctx, 20);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_clear_busy(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	cleared = aurora_clpc_effort_try_clear_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0x10000U);

	/*
	 * Chips with split_effort disabled (MacBook Neo / A18 Pro) keep the
	 * full 50 ms effort hold even in a light busy window.
	 */
	aurora_shim_clpc_set_effort(ctx, effort, false, false);
	aurora_shim_clpc_set_busy(ctx, 20);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	cleared = aurora_clpc_effort_try_clear_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0x10000U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_held), 1);
}

static void aurora_clpc_effort_hysteresis_and_restore_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	unsigned long flags;

	aurora_shim_clpc_set_effort(ctx, effort, false, true);

	/* 150 permille (<160) enters light mode and drops effort after drain. */
	aurora_shim_clpc_set_busy(ctx, 150);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);

	/* 170 permille stays in light mode without thrashing across 160..180 (light_effort=0). */
	aurora_shim_clpc_set_busy(ctx, 170);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);

	/* 185 permille (>=180) exits light mode when light_effort=0 and holds effort. */
	aurora_shim_clpc_set_busy(ctx, 185);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* Dropping back to 170 permille holds heavy mode without thrashing. */
	aurora_shim_clpc_set_busy(ctx, 170);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* Rising to >=180 permille while work is busy restores effort if cleared. */
	aurora_shim_clpc_set_busy(ctx, 150);
	aurora_clpc_kunit_poke(ctx);
	spin_lock_irqsave(&ctx->state_lock, flags);
	atomic_set(&ctx->effort_held, 0);
	atomic_set(&ctx->effort_value, 0);
	aurora_clpc_write_effort(ctx->effort_ptr, 0);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_shim_clpc_set_busy(ctx, 185);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_held), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);

	/* force_full and Performance profile are no-ops when light_effort == 0. */
	aurora_shim_clpc_set_busy(ctx, 100);
	aurora_shim_clpc_set_force_full(ctx, true, false);
	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_PERFORMANCE);
	WRITE_ONCE(ctx->kunit_has_profile_override, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
	WRITE_ONCE(ctx->kunit_has_profile_override, false);
	aurora_shim_clpc_set_force_full(ctx, false, false);
}

static const u32 aurora_clpc_kunit_t6041_efforts[10] = {
	0x36d5U, 0x6443U, 0x8123U, 0x95e7U, 0xab51U,
	0xbfc2U, 0xd4d9U, 0xdfe1U, 0xee7bU, 0x10000U,
};

static const u32 aurora_clpc_kunit_t6041_mhz[10] = {
	338U, 618U, 796U, 924U, 1056U, 1182U, 1312U, 1380U, 1470U, 1578U,
};

static void aurora_clpc_kunit_detach_timers(struct aurora_clpc_ctx *ctx)
{
	cancel_delayed_work_sync(&ctx->idle_work);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	hrtimer_cancel(&ctx->effort_timer);
	hrtimer_cancel(&ctx->lift_timer);
}

static u32 aurora_clpc_kunit_freq_for_effort(u32 effort)
{
	u32 i;

	if (!effort || effort >= AURORA_CLPC_EFFORT_FULL)
		return 1578U;
	for (i = 0; i < ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts); i++) {
		if (effort <= aurora_clpc_kunit_t6041_efforts[i])
			return aurora_clpc_kunit_t6041_mhz[i];
	}
	return 1578U;
}

/*
 * Closed-loop frequency-scaled GPU model:
 *   scale(f, alpha) = alpha * (1578 / f) + (1 - alpha)
 * where alpha_pct is 100 for pure compute-bound and 50 for memory-bound.
 */
static u32 aurora_clpc_kunit_model_step(struct aurora_clpc_ctx *ctx,
					const u32 *effort, u32 work_at_full,
					u32 frame_us_at_full, u32 alpha_pct)
{
	u32 freq_mhz = aurora_clpc_kunit_freq_for_effort(aurora_clpc_read_effort(effort));
	u64 num_scale = (u64)alpha_pct * 1578U + (u64)(100U - alpha_pct) * freq_mhz;
	u64 den_scale = 100ULL * freq_mhz;
	u32 exec_permille = min_t(u64, 1000U,
				  DIV_ROUND_CLOSEST_ULL((u64)work_at_full * num_scale,
							den_scale));
	u32 max_run_us = (u32)DIV_ROUND_CLOSEST_ULL((u64)frame_us_at_full * num_scale,
						    den_scale);

	aurora_shim_clpc_set_busy_exec(ctx, exec_permille, exec_permille, max_run_us);
	return aurora_clpc_read_effort(effort);
}

static void aurora_clpc_effort_continuous_ramp_and_decay_test(struct kunit *test)
{
	u32 *effort, *plain_effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	struct aurora_clpc_ctx *plain = aurora_clpc_kunit_new_ctx(test, &plain_effort);
	static const u32 bad_nonmono[3] = { 0x6443U, 0x36d5U, 0x10000U };
	static const u32 bad_top[3] = { 0x36d5U, 0x6443U, 0xee7bU };
	static const u32 bad_zero[2] = { 0U, 0x10000U };
	static const u32 short_tbl[1] = { 0x10000U };
	const u32 opp01 = aurora_clpc_kunit_t6041_efforts[0];
	const u32 opp02 = aurora_clpc_kunit_t6041_efforts[1];
	const u32 opp03 = aurora_clpc_kunit_t6041_efforts[2];
	const u32 opp05 = aurora_clpc_kunit_t6041_efforts[4];
	const u32 opp06 = aurora_clpc_kunit_t6041_efforts[5];
	const u32 opp07 = aurora_clpc_kunit_t6041_efforts[6];
	int calls_before;
	u64 seq_before;
	int w;

	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);

	/* Cold start with no valid busy share must poke full 0x10000. */
	aurora_clpc_kunit_poke(ctx);
	aurora_clpc_kunit_detach_timers(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * Fast desktop descent: cold-start FULL (idx 9) on light video
	 * (10 permille @ 1578 MHz, 300 us) drops FULL -> opp02 in 1 window
	 * (200 ms) and opp02 -> opp01 on window 2 (400 ms total).
	 */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 10, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 10U);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 10, 300, 100),
			opp01);
	KUNIT_EXPECT_TRUE(test, aurora_shim_clpc_is_ultra_light(ctx));
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 10U);

	/* 2 ms drain clears to 0 at opp01; poke and repoke restore 0x36d5. */
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	calls_before = atomic_read(&ctx->kunit_active_calls);
	seq_before = aurora_shim_clpc_poke_seq(ctx);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	aurora_shim_clpc_repoke_effort(ctx);
	aurora_clpc_kunit_detach_timers(ctx);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_active_calls),
			calls_before + 1);
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_poke_seq(ctx), seq_before + 2);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);

	/* Instant UP across intermediate OPPs on rising load (zero lag). */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 400, 1000, 100),
			AURORA_CLPC_EFFORT_FULL); /* saturated >= 850pm at 338 MHz */
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));

	/* Drop to opp01 via ultra-light 15 permille, then instant UP to opp02/FULL/opp06/opp08. */
	for (w = 0; w < 2; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	/* 166 permille @ 1578 = 775 permille @ 338 MHz (< 850 sat): jumps straight to opp02. */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 166, 1500, 100),
			opp02);
	/* 420 permille @ 1578 = 1000 @ 618 MHz (sat): jumps straight to FULL. */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 420, 1000, 100),
			AURORA_CLPC_EFFORT_FULL);
	/* Damped midpoint decay on moderate 307 permille (9 -> 5 -> 3 -> 2), then instant UP. */
	for (w = 0; w < 5; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 307, 2560, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp03);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 420, 1000, 100),
			opp05);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 480, 1000, 100),
			opp06);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 550, 1000, 100),
			opp07);

	/*
	 * 1-window dip protection: steady opp03 (307 permille) holds opp03
	 * through a single moderate 200 ms dip (180 permille >= LIGHT_ENTER)
	 * without dropping clock.
	 */
	for (w = 0; w < 5; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 307, 2560, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp03);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 180, 1500, 100),
			opp03);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 307, 2560, 100),
			opp03);

	/* Deadband anti-churn: +/-3% jitter around opp04/opp05 edge never thrashes. */
	for (w = 0; w < 10; w++) {
		u32 u = (w & 1) ? 355U : 375U;

		aurora_clpc_kunit_model_step(ctx, effort, u, 1000, 100);
	}
	{
		u32 settled = aurora_clpc_read_effort(effort);

		for (w = 0; w < 10; w++) {
			u32 u = (w & 1) ? 355U : 375U;

			KUNIT_EXPECT_EQ(test,
					aurora_clpc_kunit_model_step(ctx, effort, u,
								     1000, 100),
					settled);
		}
	}

	/*
	 * Performance profile forces FULL and unscaled CLPC busy immediately
	 * on poke; switching back to Balanced mid-window keeps window_effort=FULL
	 * so a full-clock light sample cannot under-normalize straight to opp01.
	 */
	for (w = 0; w < 6; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 10, 300, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_PERFORMANCE);
	WRITE_ONCE(ctx->kunit_has_profile_override, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_clpc_kunit_detach_timers(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->window_effort, AURORA_CLPC_EFFORT_FULL);
	aurora_shim_clpc_set_busy_exec(ctx, 20, 20, 300);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 20U);

	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_BALANCED);
	/* First moderate Balanced window after Performance holds 1 window at FULL. */
	aurora_shim_clpc_set_busy_exec(ctx, 307, 307, 2560);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	/* Light Balanced windows drop fast: FULL -> opp02 -> opp01 (400 ms). */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 20, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 20, 300, 100),
			opp01);

	/*
	 * FeedDetector boost (boost_busy=true) from a sub-full rung snaps
	 * effort_idx to top (FULL) and sets a force_full hold (default 4
	 * windows, ~800 ms) so releasing force_full never drops back into
	 * the low rung that triggered FeedDetector.
	 */
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, ctx->effort_table_len - 1);
	KUNIT_EXPECT_EQ(test, ctx->down_hold,
			(u8)AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS);
	KUNIT_EXPECT_TRUE(test, ctx->force_full_hold);
	KUNIT_EXPECT_EQ(test, ctx->window_effort, AURORA_CLPC_EFFORT_FULL);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	for (w = 0; w < AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS; w++) {
		KUNIT_EXPECT_EQ(test,
				aurora_clpc_kunit_model_step(ctx, effort, 15,
							     300, 100),
				AURORA_CLPC_EFFORT_FULL);
	}
	/* After the force_full hold expires, light descent resumes: opp02 -> opp01. */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp01);

	/*
	 * Standalone compute-only linger (force_full=true, boost_busy=false)
	 * from opp02 raises effective effort to FULL without arming the
	 * force_full hold; releasing it returns immediately to opp02 and the
	 * next light window drops straight to opp01.
	 */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 166, 1500, 100),
			opp02);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, 1U);
	aurora_shim_clpc_set_force_full(ctx, true, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, 1U);
	KUNIT_EXPECT_EQ(test, ctx->down_hold,
			(u8)AURORA_CLPC_DOWN_HOLD_WINDOWS);
	KUNIT_EXPECT_FALSE(test, ctx->force_full_hold);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, 1U);
	KUNIT_EXPECT_EQ(test, ctx->down_hold,
			(u8)AURORA_CLPC_DOWN_HOLD_WINDOWS);
	KUNIT_EXPECT_FALSE(test, ctx->force_full_hold);
	/*
	 * Mixed window still has window_effort=FULL (keeps opp02), then the
	 * following light window drops straight to opp01 (no force_full hold).
	 */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp01);

	/*
	 * A FeedDetector boost starting while a compute-only linger is already
	 * active (force_full already true, boost_busy rising false -> true)
	 * still snaps effort_idx to top and arms the force_full hold.
	 */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 166, 1500, 100),
			opp02);
	aurora_shim_clpc_set_force_full(ctx, true, false);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, 1U);
	KUNIT_EXPECT_FALSE(test, ctx->force_full_hold);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, ctx->effort_table_len - 1);
	KUNIT_EXPECT_EQ(test, ctx->down_hold,
			(u8)AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS);
	KUNIT_EXPECT_TRUE(test, ctx->force_full_hold);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	for (w = 0; w < AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS; w++) {
		KUNIT_EXPECT_EQ(test,
				aurora_clpc_kunit_model_step(ctx, effort, 15,
							     300, 100),
				AURORA_CLPC_EFFORT_FULL);
	}
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp01);

	/* Low-Power profile preserves continuous scaling. */
	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_LOW_POWER);
	for (w = 0; w < 2; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 10, 300, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	WRITE_ONCE(ctx->kunit_has_profile_override, false);

	/* Invalid tables and count=0 disable continuous mode (non-T6041 bypass). */
	aurora_shim_clpc_set_effort(plain, plain_effort, false, true);
	aurora_clpc_kunit_poke(plain);
	aurora_clpc_kunit_detach_timers(plain);
	aurora_shim_clpc_set_effort_table(plain, bad_nonmono, ARRAY_SIZE(bad_nonmono));
	KUNIT_EXPECT_EQ(test, plain->effort_table_len, 0U);
	aurora_shim_clpc_set_effort_table(plain, bad_top, ARRAY_SIZE(bad_top));
	KUNIT_EXPECT_EQ(test, plain->effort_table_len, 0U);
	aurora_shim_clpc_set_effort_table(plain, bad_zero, ARRAY_SIZE(bad_zero));
	KUNIT_EXPECT_EQ(test, plain->effort_table_len, 0U);
	aurora_shim_clpc_set_effort_table(plain, short_tbl, ARRAY_SIZE(short_tbl));
	KUNIT_EXPECT_EQ(test, plain->effort_table_len, 0U);
	aurora_shim_clpc_set_busy_exec(plain, 10, 10, 300);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(plain_effort),
			AURORA_CLPC_EFFORT_FULL);
}

static void aurora_clpc_effort_closed_loop_stability_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	static const u32 sweep_loads[] = {
		10, 68, 120, 166, 240, 307, 400, 480, 550, 650, 850,
	};
	static const u32 alphas[] = { 100, 50 };
	const u32 opp01 = aurora_clpc_kunit_t6041_efforts[0];
	const u32 opp02 = aurora_clpc_kunit_t6041_efforts[1];
	const u32 opp03 = aurora_clpc_kunit_t6041_efforts[2];
	const u32 opp06 = aurora_clpc_kunit_t6041_efforts[5];
	u32 ai, li;
	int w;

	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_clpc_kunit_detach_timers(ctx);

	/*
	 * Closed-loop non-oscillation across BOTH compute-bound (alpha=100%)
	 * and memory-bound (alpha=50%) scaling over the full 0..1000pm range.
	 */
	for (ai = 0; ai < ARRAY_SIZE(alphas); ai++) {
		u32 alpha = alphas[ai];

		for (li = 0; li < ARRAY_SIZE(sweep_loads); li++) {
			u32 u1 = sweep_loads[li];
			u32 f1 = DIV_ROUND_CLOSEST(u1 * 8333U, 1000U);
			u32 settled;

			aurora_shim_clpc_idle_reset(ctx);
			for (w = 0; w < 10; w++)
				aurora_clpc_kunit_model_step(ctx, effort, u1, f1, alpha);
			settled = aurora_clpc_read_effort(effort);
			for (w = 0; w < 10; w++) {
				KUNIT_EXPECT_EQ(test,
						aurora_clpc_kunit_model_step(ctx, effort, u1,
									     f1, alpha),
						settled);
			}
		}
	}

	/*
	 * Representative workloads:
	 * 0) Ultra-light video (20pm @ 1578, 300 us) -> opp01 (338 MHz),
	 *    with stay/exit hysteresis at <120 permille / <4000 us.
	 */
	aurora_shim_clpc_idle_reset(ctx);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 20, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 20, 300, 100),
			opp01);
	KUNIT_EXPECT_TRUE(test, aurora_shim_clpc_is_ultra_light(ctx));
	/* Stay at opp01 up to 115 permille / 3900 us, exit immediately at 120 permille. */
	aurora_shim_clpc_set_busy_exec(ctx, 115, 115, 3900);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	aurora_shim_clpc_set_busy_exec(ctx, 120, 120, 1000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));

	/*
	 * 1) 120 fps light scroll (68pm @ 1578, 570 us): predicted duty at
	 *    opp01 is 318pm (>= 110pm enter cap and >= 200pm FeedDetector gate),
	 *    so it settles at opp02 (618 MHz) with 2 ms drain ON.
	 */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 6; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 68, 570, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 68U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->effort_light));
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));

	/*
	 * 1b) 240 fps light load (0.5 ms @ 1578 MHz = 120pm): stays at opp02
	 *     (618 MHz, 1.28 ms run, 2.89 ms gap > 2 ms) for both compute-bound
	 *     and memory-bound scaling, never dropping to opp01 (gap < 2 ms).
	 */
	for (ai = 0; ai < ARRAY_SIZE(alphas); ai++) {
		aurora_shim_clpc_idle_reset(ctx);
		for (w = 0; w < 8; w++) {
			u32 got = aurora_clpc_kunit_model_step(ctx, effort,
							       120, 500,
							       alphas[ai]);

			KUNIT_EXPECT_GE(test, got, opp02);
		}
		KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
		KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));
	}

	/* 2) Bursty 120 fps scroll (68pm @ 1578, 1100 us peak) -> opp02 (618 MHz). */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 6; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 68, 1100, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 68U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->effort_light));

	/* 3) Alternating calm/spike scroll (37pm / 166pm peak 1500 us) stays <= opp02. */
	for (w = 0; w < 12; w++) {
		u32 u = (w % 4 == 2) ? 166U : 37U;
		u32 f = (w % 4 == 2) ? 1500U : 500U;
		u32 got = aurora_clpc_kunit_model_step(ctx, effort, u, f, 100);

		KUNIT_EXPECT_LE(test, got, opp02);
	}

	/*
	 * 4) 120 fps paced workload (307pm @ 1578, 2560 us):
	 *    - Compute-bound (alpha=100%): settles at opp03 (796 MHz, 5.08 ms frame),
	 *      2 ms drain clear OFF (preserves inter-frame wake latency), CLPC 307pm.
	 *    - Memory-bound (alpha=50%): converges lower to opp02 (618 MHz, 4.55 ms frame).
	 */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 307, 2560, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp03);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 307U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->effort_light));

	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 10; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 307, 2560, 50);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);

	/* 4b) 120 fps moderate-heavy (480pm @ 1578, 4000 us): settles at opp06 (1182 MHz). */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 480, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);

	/* 5) Heavy 3D (850pm @ 1578, 7080 us): stays locked at FULL (1578 MHz). */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 6; w++) {
		KUNIT_EXPECT_EQ(test,
				aurora_clpc_kunit_model_step(ctx, effort, 850, 7080, 100),
				AURORA_CLPC_EFFORT_FULL);
	}
}

static void aurora_clpc_effort_120hz_frame_and_lift_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	const u32 opp01 = aurora_clpc_kunit_t6041_efforts[0];
	const u32 opp02 = aurora_clpc_kunit_t6041_efforts[1];
	const u32 opp06 = aurora_clpc_kunit_t6041_efforts[5];
	static const u32 spike_bases_us[] = {
		2000U, 2560U, 3000U, 3500U, 4000U, 4500U,
	};
	u32 worst_opp01_us, worst_opp02_us;
	unsigned long flags;
	bool lifted;
	u32 i;
	int w;

	KUNIT_EXPECT_EQ(test, AURORA_CLPC_LIFT_OPP01_US, 5000U);
	KUNIT_EXPECT_EQ(test, AURORA_CLPC_LIFT_SUBFULL_US, 6500U);

	/*
	 * Worst-case 120 Hz frame (8333 us at 618 MHz) runs LIFT_OPP01_US
	 * (5.0 ms) at 338 MHz or LIFT_SUBFULL_US (6.5 ms) at 618 MHz and
	 * finishes at 1578 MHz: both must remain strictly under 8333 us.
	 */
	worst_opp01_us = AURORA_CLPC_LIFT_OPP01_US +
			 DIV_ROUND_UP(8333U * 618U -
				      AURORA_CLPC_LIFT_OPP01_US * 338U,
				      1578U);
	worst_opp02_us = AURORA_CLPC_LIFT_SUBFULL_US +
			 DIV_ROUND_UP(8333U * 618U -
				      AURORA_CLPC_LIFT_SUBFULL_US * 618U,
				      1578U);
	KUNIT_EXPECT_LT(test, worst_opp01_us, 8333U);
	KUNIT_EXPECT_LT(test, worst_opp02_us, 8333U);

	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_clpc_kunit_detach_timers(ctx);

	/*
	 * 120 Hz spike tolerance from settled OPPs: for steady loads from
	 * 2.0 ms to 4.5 ms at 1578 MHz, a sudden +1900 us single-frame spike
	 * (even with 900 us submission overhead before GPU execution starts)
	 * lifted at LIFT_SUBFULL_US (6.5 ms) must finish strictly under 8333 us.
	 */
	for (i = 0; i < ARRAY_SIZE(spike_bases_us); i++) {
		u32 base_us = spike_bases_us[i];
		u32 base_pm = DIV_ROUND_CLOSEST(base_us * 1000U, 8333U);
		u32 spike_us = base_us + 1900U;
		u32 ov_us = 900U;
		u32 settled_mhz, run_at_settled_us, total_us;

		aurora_shim_clpc_idle_reset(ctx);
		for (w = 0; w < 10; w++)
			aurora_clpc_kunit_model_step(ctx, effort, base_pm,
						     base_us, 100);
		settled_mhz = aurora_clpc_kunit_freq_for_effort(
			aurora_clpc_read_effort(effort));
		run_at_settled_us = DIV_ROUND_UP(spike_us * 1578U, settled_mhz);
		if (ov_us + run_at_settled_us < AURORA_CLPC_LIFT_SUBFULL_US) {
			total_us = ov_us + run_at_settled_us;
		} else {
			u32 pre_us = AURORA_CLPC_LIFT_SUBFULL_US - ov_us;
			u32 done_at_full = (pre_us * settled_mhz) / 1578U;
			u32 rem_at_full = spike_us > done_at_full ?
					  spike_us - done_at_full : 0U;

			total_us = AURORA_CLPC_LIFT_SUBFULL_US + rem_at_full;
		}
		KUNIT_EXPECT_LT(test, total_us, 8333U);
	}

	/*
	 * Single-frame max_run_us guard (<= 6200 us): a low-average (50pm)
	 * bursty stream with one 4000 us @ 1578 MHz frame stays at opp06
	 * (5.34 ms <= 6.2 ms), never dropping to opp01.
	 */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 50, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));

	/* >= 8000 us single frame jumps straight to FULL from any OPP. */
	aurora_shim_clpc_set_busy_exec(ctx, 40, 40, AURORA_CLPC_FRAME_FULL_US);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * Two-tier in-flight lift guard:
	 * At opp06 (1182 MHz, idx >= 1), 5.5 ms wall must NOT trip the 6.5 ms
	 * lift timer; a 6.5 ms wall spike DOES lift to FULL.
	 */
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 480, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_TRUE(test, hrtimer_active(&ctx->lift_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - 5500U * NSEC_PER_USEC;
	lifted = aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, lifted);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);

	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - AURORA_CLPC_LIFT_SUBFULL_NS;
	lifted = aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_TRUE(test, lifted);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->window_effort, AURORA_CLPC_EFFORT_FULL);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	hrtimer_cancel(&ctx->effort_timer);
	hrtimer_cancel(&ctx->lift_timer);

	/*
	 * After a lift, fast desktop descent drops straight to opp02 on
	 * window 1 and opp01 on window 2 (400 ms, no hold), and opp01 uses
	 * the 5.0 ms lift threshold (4.0 ms stays, real >5 ms timer lifts).
	 */
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp01);
	KUNIT_EXPECT_TRUE(test, aurora_shim_clpc_is_ultra_light(ctx));
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_TRUE(test, hrtimer_active(&ctx->lift_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - 4000U * NSEC_PER_USEC;
	lifted = aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, lifted);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	hrtimer_cancel(&ctx->effort_timer);
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->lift_timer));

	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	msleep(AURORA_CLPC_LIFT_OPP01_US / 1000U + 10);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));
}

static void aurora_clpc_effort_poke_race_and_teardown_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	unsigned long flags;
	bool cleared;
	u64 seq_n, seq_m;

	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_shim_clpc_set_busy(ctx, 20);

	/*
	 * Overlapping job race: poke(N) -> snapshot seq_N -> poke(N+1) ->
	 * drained(N, seq_N) must leave gpu_busy set, must not arm the timer,
	 * and must keep effort at 0x10000 while job N+1 is in flight.
	 */
	aurora_clpc_kunit_poke(ctx);
	seq_n = aurora_shim_clpc_poke_seq(ctx);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, seq_n);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->gpu_busy));
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * Out-of-order stale drained(seq1) after drained(seq2) must not flip
	 * gpu_busy back to true or defeat the 2 ms clear timer.
	 */
	aurora_clpc_kunit_poke(ctx);
	seq_n = aurora_shim_clpc_poke_seq(ctx);
	aurora_clpc_kunit_poke(ctx);
	seq_m = aurora_shim_clpc_poke_seq(ctx);
	aurora_shim_clpc_drained(ctx, seq_m);
	aurora_shim_clpc_drained(ctx, seq_n);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->gpu_busy));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_held), 0);

	/* A new submit arriving during the 2 ms clear window keeps effort at full. */
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	aurora_clpc_kunit_poke(ctx);
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);

	/* A stale timer callback racing with a newer poke_seq must not clear effort. */
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	hrtimer_cancel(&ctx->effort_timer);
	atomic64_inc(&ctx->poke_seq);
	spin_lock_irqsave(&ctx->state_lock, flags);
	cleared = aurora_clpc_effort_try_clear_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, cleared);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/*
	 * A submission's poke() + post-publish repoke_effort() must notify
	 * CLPC active state exactly once (avoiding double-counting submissions),
	 * advance poke_seq by 2, and still recover from a concurrent drain.
	 */
	{
		int calls_before = atomic_read(&ctx->kunit_active_calls);
		u64 seq_before = aurora_shim_clpc_poke_seq(ctx);

		aurora_clpc_kunit_poke(ctx);
		aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
		aurora_shim_clpc_repoke_effort(ctx);
		KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_active_calls),
				calls_before + 1);
		KUNIT_EXPECT_EQ(test, aurora_shim_clpc_poke_seq(ctx),
				seq_before + 2);
		KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->gpu_busy));
		usleep_range(6000, 8000);
		KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
				AURORA_CLPC_EFFORT_FULL);
		KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
				AURORA_CLPC_EFFORT_FULL);
	}

	/*
	 * set_effort() lifting via sync_lift must immediately restore
	 * unscaled CLPC busy just like poke/lift_timer; drain racing a newer
	 * poke must reset busy_start_ns and re-arm lift_timer so the new run
	 * does not inherit an old start timestamp.
	 */
	aurora_clpc_kunit_detach_timers(ctx);
	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_shim_clpc_set_busy_exec(ctx, 100, 100, 500);
	aurora_shim_clpc_set_busy_exec(ctx, 300, 250, 1000);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->clpc_busy_scaled));
	KUNIT_EXPECT_LT(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - AURORA_CLPC_LIFT_SUBFULL_NS -
			     NSEC_PER_MSEC;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->clpc_busy_scaled));
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 300U);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	hrtimer_cancel(&ctx->effort_timer);
	hrtimer_cancel(&ctx->lift_timer);

	/* Drain-vs-poke race resets busy_start_ns and re-arms lift_timer. */
	aurora_shim_clpc_set_busy_exec(ctx, 100, 100, 500);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_LT(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	seq_n = aurora_shim_clpc_poke_seq(ctx);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - 6000U * NSEC_PER_USEC;
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, seq_n);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->gpu_busy));
	KUNIT_EXPECT_TRUE(test, hrtimer_active(&ctx->lift_timer));
	spin_lock_irqsave(&ctx->state_lock, flags);
	KUNIT_EXPECT_LT(test, ktime_get_ns() - ctx->busy_start_ns,
			2000U * NSEC_PER_USEC);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_lift_try_locked(ctx));
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	aurora_clpc_kunit_detach_timers(ctx);
	aurora_shim_clpc_set_effort_table(ctx, NULL, 0);

	/* Detaching effort_ptr and quiesce cancel the timer and clear effort. */
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	aurora_shim_clpc_set_effort(ctx, NULL, false, false);
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);

	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	aurora_shim_clpc_quiesce(ctx);
	KUNIT_EXPECT_FALSE(test, hrtimer_active(&ctx->effort_timer));
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
}

struct aurora_clpc_kunit_flight {
	atomic_t busy;
	atomic_t calls;
};

static bool aurora_clpc_kunit_in_flight(void *arg)
{
	struct aurora_clpc_kunit_flight *f = arg;

	atomic_inc(&f->calls);
	return atomic_read(&f->busy) != 0;
}

static void aurora_clpc_effort_long_run_and_repoke_idle_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	struct aurora_clpc_kunit_flight flight = {
		.busy = ATOMIC_INIT(1),
		.calls = ATOMIC_INIT(0),
	};

	aurora_shim_clpc_set_in_flight_cb(ctx, aurora_clpc_kunit_in_flight, &flight);
	aurora_shim_clpc_set_effort(ctx, effort, false, true);

	/*
	 * A lone job running past AURORA_CLPC_IDLE_MS (50 ms) with no new
	 * submissions must NOT be cleared to effort 0 mid-execution: idle_fn
	 * must observe in-flight work and re-arm idle_work instead.
	 */
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	msleep(AURORA_CLPC_IDLE_MS + 40);
	KUNIT_EXPECT_GT(test, atomic_read(&flight.calls), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&ctx->idle_work));

	/* Once in-flight work completes, idle_fn clears active and effort cleanly. */
	atomic_set(&flight.busy, 0);
	msleep(AURORA_CLPC_IDLE_MS + 40);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);

	/* Sub-full continuous job running >50 ms lifts to FULL at the lift guard and stays non-zero. */
	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_busy(ctx, 80);
	atomic_set(&flight.busy, 1);
	atomic_set(&flight.calls, 0);
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_LT(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	msleep(AURORA_CLPC_IDLE_MS + 40);
	KUNIT_EXPECT_GT(test, atomic_read(&flight.calls), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	atomic_set(&flight.busy, 0);
	msleep(AURORA_CLPC_IDLE_MS + 40);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);

	/*
	 * If idle_fn clears active during a >50 ms gap between poke and commit,
	 * repoke_effort must restore active and re-arm idle_work so effort
	 * does not stay stuck non-zero when idle.
	 */
	aurora_shim_clpc_set_effort_table(ctx, NULL, 0);
	aurora_shim_clpc_repoke_effort(ctx);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
	KUNIT_EXPECT_EQ(test, (u32)atomic_read(&ctx->effort_value),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_TRUE(test, delayed_work_pending(&ctx->idle_work));

	msleep(AURORA_CLPC_IDLE_MS + 40);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
}

static void aurora_clpc_idle_reset_and_boost_separation_test(struct kunit *test)
{
	u32 *effort, *plain_effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	struct aurora_clpc_ctx *plain = aurora_clpc_kunit_new_ctx(test, &plain_effort);
	const u32 opp02 = aurora_clpc_kunit_t6041_efforts[1];
	int clears_before, inactive_before;

	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_shim_clpc_set_effort(plain, plain_effort, false, true);

	/*
	 * 2 ms light drain clears effort only and must NOT release CLPC active
	 * (active stays held until the 50 ms idle_fn to avoid per-frame CLPC
	 * wake-edge sampling and T8140 dense-sequence double-counting).
	 */
	aurora_shim_clpc_set_busy(ctx, 40);
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	usleep_range(6000, 8000);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_inactive_calls), 0);

	/*
	 * 50 ms idle_fn releases CLPC active once, preserves busy_valid=true
	 * at 0 permille (no 400 ms DCS 5 slam on the next desktop frame), and
	 * preserves light effort_idx (<= opp02) across 24/30 fps inter-frame
	 * lulls while 100 ms idle_reset() resets effort_idx to FULL (0x10000).
	 */
	clears_before = atomic_read(&ctx->kunit_clear_busy_calls);
	inactive_before = atomic_read(&ctx->kunit_inactive_calls);
	WRITE_ONCE(ctx->last_poke_jiffies,
		   jiffies - msecs_to_jiffies(AURORA_CLPC_IDLE_MS + 10));
	aurora_clpc_idle_fn(&ctx->idle_work.work);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->active), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_inactive_calls),
			inactive_before + 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_clear_busy_calls),
			clears_before);
	KUNIT_EXPECT_TRUE(test, ctx->busy_valid);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 0U);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, 1U);

	/* Next video/desktop frame after 50 ms lull resumes at light opp02 + DCS 0. */
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 0U);
	aurora_shim_clpc_drained(ctx, aurora_shim_clpc_poke_seq(ctx));
	KUNIT_EXPECT_TRUE(test, hrtimer_active(&ctx->effort_timer));
	hrtimer_cancel(&ctx->effort_timer);

	/*
	 * ClpcBusyAction::IdleReset (100 ms idle or stale on_publish) also
	 * keeps busy_valid=true at 0 permille while resetting effort_idx to
	 * top (FULL) and lifting active effort back to full 0x10000.
	 */
	aurora_shim_clpc_set_busy(ctx, 80);
	aurora_clpc_kunit_poke(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 80U);
	clears_before = atomic_read(&ctx->kunit_clear_busy_calls);
	aurora_shim_clpc_idle_reset(ctx);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_clear_busy_calls),
			clears_before);
	KUNIT_EXPECT_TRUE(test, ctx->busy_valid);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 0U);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, ctx->effort_table_len - 1);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* FeedDetector boost on top of IdleReset lifts CLPC busy to 1000 and restores 0. */
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 1000U);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 0U);

	/*
	 * Small periodic compute-only VM (20 permille) gets full 0x10000 effort
	 * with its measured unscaled share (never 1000), whereas FeedDetector
	 * sustained/wanted/bound lifts to 1000 permille; firing force_full from
	 * a sub-full rung snaps effort_idx to top with a force_full hold.
	 */
	aurora_shim_clpc_set_busy(ctx, 20);
	aurora_shim_clpc_set_busy(ctx, 51); /* at opp02 -> work_norm = 20 */
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 20U);
	aurora_shim_clpc_set_force_full(ctx, true, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 51U);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 1000U);
	aurora_shim_clpc_set_force_full(ctx, true, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 51U);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 51U);

	/* FeedDetector boost from sub-full snaps to FULL; release drops 1000 -> unscaled busy. */
	aurora_shim_clpc_idle_reset(ctx);
	aurora_shim_clpc_set_busy_exec(ctx, 120, 120, 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	aurora_shim_clpc_set_busy_exec(ctx, 575, 306, 0);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 120U);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 1000U);
	KUNIT_EXPECT_EQ(test, ctx->effort_idx, ctx->effort_table_len - 1);
	KUNIT_EXPECT_EQ(test, ctx->down_hold,
			(u8)AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 575U);

	/* Performance profile clears busy_valid on both IdleReset and 50 ms idle. */
	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_PERFORMANCE);
	WRITE_ONCE(ctx->kunit_has_profile_override, true);
	clears_before = atomic_read(&ctx->kunit_clear_busy_calls);
	aurora_shim_clpc_idle_reset(ctx);
	KUNIT_EXPECT_FALSE(test, ctx->busy_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_clear_busy_calls),
			clears_before + 1);
	aurora_shim_clpc_set_busy(ctx, 80);
	clears_before = atomic_read(&ctx->kunit_clear_busy_calls);
	WRITE_ONCE(ctx->last_poke_jiffies,
		   jiffies - msecs_to_jiffies(AURORA_CLPC_IDLE_MS + 10));
	aurora_clpc_idle_fn(&ctx->idle_work.work);
	KUNIT_EXPECT_FALSE(test, ctx->busy_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->kunit_clear_busy_calls),
			clears_before + 1);

	/*
	 * Non-table chips (effort_table_len == 0: M4, M4 Pro, M5) stay untouched:
	 * IdleReset and 50 ms idle always call clear_busy() (even after a valid
	 * window), and boost_busy does not override CLPC busy to 1000 permille.
	 */
	aurora_shim_clpc_idle_reset(plain);
	KUNIT_EXPECT_FALSE(test, plain->busy_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(plain->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, atomic_read(&plain->kunit_clear_busy_calls), 1);

	aurora_shim_clpc_set_busy(plain, 80);
	aurora_clpc_kunit_poke(plain);
	aurora_shim_clpc_set_force_full(plain, true, true);
	KUNIT_EXPECT_EQ(test, READ_ONCE(plain->kunit_last_clpc_busy), 80U);
	aurora_shim_clpc_set_force_full(plain, false, false);
	KUNIT_EXPECT_EQ(test, READ_ONCE(plain->kunit_last_clpc_busy), 80U);

	aurora_shim_clpc_idle_reset(plain);
	KUNIT_EXPECT_FALSE(test, plain->busy_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(plain->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, atomic_read(&plain->kunit_clear_busy_calls), 2);

	aurora_shim_clpc_set_busy(plain, 80);
	WRITE_ONCE(plain->last_poke_jiffies,
		   jiffies - msecs_to_jiffies(AURORA_CLPC_IDLE_MS + 10));
	aurora_clpc_idle_fn(&plain->idle_work.work);
	KUNIT_EXPECT_FALSE(test, plain->busy_valid);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(plain->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, atomic_read(&plain->kunit_clear_busy_calls), 3);

	/* Continuous-table chip on Balanced enters DCS 0 on IdleReset while keeping full effort. */
	aurora_shim_clpc_set_effort_table(plain, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_idle_reset(plain);
	KUNIT_EXPECT_TRUE(test, plain->busy_valid);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(plain->kunit_clpc_busy_valid));
	KUNIT_EXPECT_EQ(test, READ_ONCE(plain->kunit_last_clpc_busy), 0U);
	KUNIT_EXPECT_EQ(test, plain->effort_idx, plain->effort_table_len - 1);
}

static void aurora_clpc_effort_m5_demand_effort_test(struct kunit *test)
{
	u32 *effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	u64 waits = (u64)atomic64_read(&aurora_out_waits);

	KUNIT_ASSERT_EQ(test, atomic_read(&aurora_out_waiters), 0);

	/*
	 * M5 family (demand_effort == true, effort_table_len == 0): poking with
	 * effort 0 and no waiters must keep Region C effort at 0 (never forced
	 * to 0x10000) and arm aurora_m5_below_full for immediate waiter lift.
	 */
	aurora_shim_clpc_set_effort(ctx, effort, true, true);
	aurora_shim_clpc_poke_effort(ctx, 0U, waits);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_held), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->effort_value), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 1);
	KUNIT_EXPECT_FALSE(test, aurora_shim_clpc_is_ultra_light(ctx));

	/* Second poke at 0, repoke, busy updates, idle_reset, and clear_busy keep 0. */
	aurora_shim_clpc_poke_effort(ctx, 0U, waits);
	aurora_shim_clpc_repoke_effort(ctx);
	aurora_shim_clpc_set_busy(ctx, 40);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 40U);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, READ_ONCE(ctx->kunit_last_clpc_busy), 40U);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	aurora_shim_clpc_set_busy(ctx, 500);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 1);

	aurora_shim_clpc_idle_reset(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->kunit_clpc_busy_valid));
	aurora_shim_clpc_clear_busy(ctx);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	aurora_shim_clpc_set_effort(ctx, effort, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);

	/* Host waiter lift raises effort to 0x10000 immediately and clears below_full. */
	aurora_clpc_boost_for_waiter();
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 0);

	/*
	 * Attempting to drop from 0x10000 to 0 with stale seen_waits stays at
	 * 0x10000 via the Dekker waiter check; matching waits drops cleanly to 0.
	 */
	aurora_shim_clpc_poke_effort(ctx, 0U, waits - 1);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 0);
	aurora_shim_clpc_poke_effort(ctx, 0U, waits);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 1);

	/* Detaching M5 effort_ptr clears global waiter-boost hook cleanly. */
	aurora_shim_clpc_set_effort(ctx, NULL, false, false);
	KUNIT_EXPECT_EQ(test, atomic_read(&aurora_m5_below_full), 0);
}

static void aurora_clpc_kunit_restore_params(void *data)
{
	WRITE_ONCE(clpc_frame_budget_us, AURORA_CLPC_FRAME_BUDGET_DEFAULT_US);
	WRITE_ONCE(clpc_headroom_pct, AURORA_CLPC_HEADROOM_PCT_DEFAULT);
	WRITE_ONCE(clpc_lift_subfull_us, AURORA_CLPC_LIFT_SUBFULL_US);
	WRITE_ONCE(clpc_force_full_hold_windows, AURORA_CLPC_FORCE_FULL_HOLD_WINDOWS);
	WRITE_ONCE(clpc_feed_force_full, AURORA_CLPC_FEED_FORCE_FULL_DEFAULT);
	WRITE_ONCE(clpc_feed_floor_pct, -1);
	WRITE_ONCE(clpc_max_effort_pct, 100U);
}

static void aurora_clpc_effort_tunables_test(struct kunit *test)
{
	u32 *effort, *m5_effort;
	struct aurora_clpc_ctx *ctx = aurora_clpc_kunit_new_ctx(test, &effort);
	struct aurora_clpc_ctx *m5 = aurora_clpc_kunit_new_ctx(test, &m5_effort);
	const u32 opp01 = aurora_clpc_kunit_t6041_efforts[0];
	const u32 opp02 = aurora_clpc_kunit_t6041_efforts[1];
	const u32 opp05 = aurora_clpc_kunit_t6041_efforts[4];
	const u32 opp06 = aurora_clpc_kunit_t6041_efforts[5];
	u64 waits = (u64)atomic64_read(&aurora_out_waits);
	unsigned long flags;
	bool lifted;
	int w;

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  aurora_clpc_kunit_restore_params,
						  NULL),
			0);
	aurora_shim_clpc_set_effort_table(ctx, aurora_clpc_kunit_t6041_efforts,
					  ARRAY_SIZE(aurora_clpc_kunit_t6041_efforts));
	aurora_shim_clpc_set_effort(ctx, effort, false, true);
	aurora_clpc_kunit_poke(ctx);
	aurora_clpc_kunit_detach_timers(ctx);

	/* clpc_feed_force_full defaults to 2 (full stock) and supports modes 0..3. */
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_feed_force_full_mode(), 2U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_force_full("0", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_feed_force_full_mode(), 0U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_force_full("1", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_feed_force_full_mode(), 1U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_force_full("3", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_feed_force_full_mode(), 3U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_force_full("2", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_shim_clpc_feed_force_full_mode(), 2U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_force_full("4", NULL), -EINVAL);

	/* clpc_feed_floor_pct: -1 uses chip default, 0 disables, 1..100 overrides. */
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(100U), 100U);
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(50U), 50U);
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(0U), 0U);
	KUNIT_EXPECT_EQ(test, aurora_feed_target_floor(4500000U, 100U, true), 4500000U);
	KUNIT_EXPECT_EQ(test, aurora_feed_target_floor(4500000U, 100U, false),
			(u32)FREQ_QOS_MIN_DEFAULT_VALUE);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_floor("0", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(100U), 0U);
	KUNIT_EXPECT_EQ(test, aurora_feed_target_floor(4500000U, 0U, true),
			(u32)FREQ_QOS_MIN_DEFAULT_VALUE);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_floor("50", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(100U), 50U);
	KUNIT_EXPECT_EQ(test, aurora_feed_effective_floor_pct(0U), 50U);
	KUNIT_EXPECT_EQ(test, aurora_feed_target_floor(4500000U, 50U, true), 2250000U);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_floor("-2", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_floor("101", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_feed_floor("-1", NULL), 0);

	/* hold=0: force_full still snaps to FULL, then drops on the very next light window. */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_hold("0", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_hold("31", NULL), -EINVAL);
	for (w = 0; w < 2; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_EQ(test, ctx->down_hold, 0);
	KUNIT_EXPECT_FALSE(test, ctx->force_full_hold);
	aurora_shim_clpc_set_force_full(ctx, false, false);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp02);
	KUNIT_EXPECT_EQ(test,
			aurora_clpc_kunit_model_step(ctx, effort, 15, 300, 100),
			opp01);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_hold("4", NULL), 0);

	/* Custom frame_budget_us: 0=legacy 4500, 3000 raises 240/2000 from opp02 to opp06. */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_budget("1999", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_budget("16001", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_budget("0", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_headroom("160", NULL), 0);
	for (w = 0; w < 6; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 480, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);

	/* Restoring defaults (6200 us / 140%) drops 480pm/4000us cleanly to opp06 (1182 MHz). */
	WRITE_ONCE(clpc_frame_budget_us, AURORA_CLPC_FRAME_BUDGET_DEFAULT_US);
	WRITE_ONCE(clpc_headroom_pct, AURORA_CLPC_HEADROOM_PCT_DEFAULT);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 480, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);

	/* Tighter custom budget (3000 us) lifts 240pm/2000us from opp02 to opp06. */
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 240, 2000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp02);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_budget("3000", NULL), 0);
	aurora_clpc_kunit_model_step(ctx, effort, 240, 2000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);
	WRITE_ONCE(clpc_frame_budget_us, AURORA_CLPC_FRAME_BUDGET_DEFAULT_US);

	/* Custom lift_subfull_us (2000..16000): 3500 us lifts at 3.5 ms, not 3.0 ms. */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_lift("1999", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_lift("16001", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_lift("2000", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_lift("3500", NULL), 0);
	aurora_shim_clpc_idle_reset(ctx);
	for (w = 0; w < 8; w++)
		aurora_clpc_kunit_model_step(ctx, effort, 480, 4000, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp06);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - 3000U * NSEC_PER_USEC;
	lifted = aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_FALSE(test, lifted);
	spin_lock_irqsave(&ctx->state_lock, flags);
	ctx->busy_start_ns = ktime_get_ns() - 3500U * NSEC_PER_USEC;
	lifted = aurora_clpc_lift_try_locked(ctx);
	spin_unlock_irqrestore(&ctx->state_lock, flags);
	KUNIT_EXPECT_TRUE(test, lifted);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	aurora_clpc_kunit_detach_timers(ctx);
	WRITE_ONCE(clpc_lift_subfull_us, AURORA_CLPC_LIFT_SUBFULL_US);

	/*
	 * clpc_max_effort_pct=20 (below opp01's 21.4%): snaps cleanly to opp01
	 * and matches the lockless fast path (need_effort_update == false)
	 * under Balanced, force_full, and Performance profile.
	 */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("19", NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("20", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_snapped_cap_raw(ctx), opp01);
	aurora_clpc_kunit_model_step(ctx, effort, 950, 8200, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));
	aurora_shim_clpc_set_force_full(ctx, false, false);
	WRITE_ONCE(ctx->kunit_profile_override, AURORA_CLPC_PROFILE_PERFORMANCE);
	WRITE_ONCE(ctx->kunit_has_profile_override, true);
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));

	/*
	 * clpc_max_effort_pct=67 snaps to opp05 (0xab51) and keeps the
	 * lockless fast path under heavy load, force_full, and Performance.
	 */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("67", NULL), 0);
	KUNIT_EXPECT_EQ(test, aurora_clpc_snapped_cap_raw(ctx), opp05);
	KUNIT_EXPECT_TRUE(test, aurora_clpc_need_effort_update(ctx, true,
							       AURORA_CLPC_EFFORT_FULL));
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp05);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));
	WRITE_ONCE(ctx->kunit_has_profile_override, false);
	aurora_clpc_kunit_model_step(ctx, effort, 950, 8200, 100);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp05);
	aurora_shim_clpc_set_force_full(ctx, true, true);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp05);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));

	/*
	 * Live cap change during a poke: raising 67 -> 100 while force_full
	 * immediately lifts to FULL and clears scaled busy on poke; lowering
	 * 100 -> 67 -> 20 immediately clamps on poke without waiting for a
	 * 200 ms window.
	 */
	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("100", NULL), 0);
	KUNIT_EXPECT_TRUE(test, aurora_clpc_need_effort_update(ctx, true,
							       AURORA_CLPC_EFFORT_FULL));
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort),
			AURORA_CLPC_EFFORT_FULL);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(ctx->clpc_busy_scaled));
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));
	aurora_shim_clpc_set_force_full(ctx, false, false);

	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("67", NULL), 0);
	KUNIT_EXPECT_TRUE(test, aurora_clpc_need_effort_update(ctx, true,
							       AURORA_CLPC_EFFORT_FULL));
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp05);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));

	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("20", NULL), 0);
	KUNIT_EXPECT_TRUE(test, aurora_clpc_need_effort_update(ctx, true,
							       AURORA_CLPC_EFFORT_FULL));
	aurora_clpc_kunit_poke(ctx);
	cancel_delayed_work_sync(&ctx->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(effort), opp01);
	KUNIT_EXPECT_FALSE(test, aurora_clpc_need_effort_update(ctx, true,
								AURORA_CLPC_EFFORT_FULL));

	/* M5 demand_effort ignores clpc_max_effort_pct. */
	aurora_shim_clpc_set_effort(m5, m5_effort, true, true);
	aurora_shim_clpc_poke_effort(m5, AURORA_CLPC_EFFORT_FULL, waits);
	cancel_delayed_work_sync(&m5->idle_work);
	KUNIT_EXPECT_EQ(test, aurora_clpc_read_effort(m5_effort),
			AURORA_CLPC_EFFORT_FULL);
	aurora_shim_clpc_set_effort(m5, NULL, false, false);

	KUNIT_EXPECT_EQ(test, aurora_clpc_param_set_max_effort("100", NULL), 0);
	aurora_clpc_kunit_detach_timers(ctx);
}

static struct kunit_case aurora_clpc_effort_cases[] = {
	KUNIT_CASE(aurora_clpc_effort_light_drain_test),
	KUNIT_CASE(aurora_clpc_effort_heavy_and_unknown_hold_test),
	KUNIT_CASE(aurora_clpc_effort_hysteresis_and_restore_test),
	KUNIT_CASE(aurora_clpc_effort_continuous_ramp_and_decay_test),
	KUNIT_CASE(aurora_clpc_effort_closed_loop_stability_test),
	KUNIT_CASE(aurora_clpc_effort_120hz_frame_and_lift_test),
	KUNIT_CASE(aurora_clpc_effort_m5_demand_effort_test),
	KUNIT_CASE(aurora_clpc_effort_poke_race_and_teardown_test),
	KUNIT_CASE(aurora_clpc_effort_long_run_and_repoke_idle_test),
	KUNIT_CASE(aurora_clpc_idle_reset_and_boost_separation_test),
	KUNIT_CASE(aurora_clpc_effort_tunables_test),
	{}
};

static struct kunit_suite aurora_clpc_effort_suite = {
	.name = "aurora_clpc_effort",
	.test_cases = aurora_clpc_effort_cases,
};

kunit_test_suite(aurora_clpc_effort_suite);
#endif

#if IS_ENABLED(CONFIG_CPU_FREQ)
#define AURORA_FEED_MAX_POLICIES 8

struct aurora_feed_qos {
	struct mutex lock;
	struct notifier_block nb;
	struct cpufreq_policy *policies[AURORA_FEED_MAX_POLICIES];
	struct freq_qos_request reqs[AURORA_FEED_MAX_POLICIES];
	u32 maxima[AURORA_FEED_MAX_POLICIES];
	u32 applied[AURORA_FEED_MAX_POLICIES];
	unsigned int floor_pct;
	bool registered;
	bool wanted;
	atomic_t stopping;
};

static bool aurora_feed_apply_locked(struct aurora_feed_qos *q, bool enabled)
{
	bool active = enabled && !atomic_read(&q->stopping);
	unsigned int floor_pct = aurora_feed_effective_floor_pct(q->floor_pct);
	bool applied_any = false;
	int i;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		u32 value;

		if (!q->policies[i])
			continue;
		value = aurora_feed_target_floor(q->maxima[i], floor_pct, active);
		if (q->applied[i] != value) {
			if (freq_qos_update_request(&q->reqs[i], (s32)value) >= 0)
				q->applied[i] = value;
		}
		if (q->applied[i] != FREQ_QOS_MIN_DEFAULT_VALUE)
			applied_any = true;
	}
	return applied_any;
}

static void aurora_feed_add_locked(struct aurora_feed_qos *q,
				   struct cpufreq_policy *policy)
{
	int i, slot = -1;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i] == policy)
			return;
		if (slot < 0 && !q->policies[i])
			slot = i;
	}
	if (slot < 0)
		return;
	if (freq_qos_add_request(&policy->constraints, &q->reqs[slot],
				 FREQ_QOS_MIN, FREQ_QOS_MIN_DEFAULT_VALUE) < 0)
		return;
	kobject_get(&policy->kobj);
	q->policies[slot] = policy;
	q->maxima[slot] = policy->cpuinfo.max_freq;
	q->applied[slot] = FREQ_QOS_MIN_DEFAULT_VALUE;
}

static void aurora_feed_remove_locked(struct aurora_feed_qos *q,
				      struct cpufreq_policy *policy)
{
	int i;

	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i] != policy)
			continue;
		freq_qos_remove_request(&q->reqs[i]);
		cpufreq_cpu_put(policy);
		q->policies[i] = NULL;
		q->maxima[i] = 0;
		q->applied[i] = FREQ_QOS_MIN_DEFAULT_VALUE;
		return;
	}
}

static int aurora_feed_policy_cb(struct notifier_block *nb,
				 unsigned long event, void *data)
{
	struct aurora_feed_qos *q = container_of(nb, struct aurora_feed_qos, nb);
	struct cpufreq_policy *policy = data;

	mutex_lock(&q->lock);
	if (event == CPUFREQ_REMOVE_POLICY) {
		aurora_feed_remove_locked(q, policy);
	} else if (event == CPUFREQ_CREATE_POLICY && !atomic_read(&q->stopping)) {
		aurora_feed_add_locked(q, policy);
	} else {
		mutex_unlock(&q->lock);
		return NOTIFY_DONE;
	}
	aurora_feed_apply_locked(q, q->wanted);
	mutex_unlock(&q->lock);
	return NOTIFY_OK;
}

void *aurora_shim_feed_qos_alloc(unsigned int floor_pct)
{
	struct aurora_feed_qos *q;
	unsigned int cpu;

	if (floor_pct > 100)
		return NULL;
	q = kzalloc(sizeof(*q), GFP_KERNEL);
	if (!q)
		return NULL;
	mutex_init(&q->lock);
	q->floor_pct = floor_pct;
	q->nb.notifier_call = aurora_feed_policy_cb;

	if (cpufreq_register_notifier(&q->nb, CPUFREQ_POLICY_NOTIFIER) < 0) {
		kfree(q);
		return NULL;
	}
	q->registered = true;

	for (cpu = 0; cpu < nr_cpu_ids; cpu++) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);
		struct cpufreq_policy *current_pol;

		if (!policy)
			continue;
		down_read(&policy->rwsem);
		mutex_lock(&q->lock);
		current_pol = cpufreq_cpu_get(cpu);
		if (current_pol == policy && policy->max_freq_req.qos)
			aurora_feed_add_locked(q, policy);
		if (current_pol)
			cpufreq_cpu_put(current_pol);
		mutex_unlock(&q->lock);
		up_read(&policy->rwsem);
		cpufreq_cpu_put(policy);
	}
	return q;
}

bool aurora_shim_feed_qos_apply(void *ctx, bool enabled)
{
	struct aurora_feed_qos *q = ctx;
	bool applied;

	if (!q)
		return false;
	mutex_lock(&q->lock);
	q->wanted = enabled;
	applied = aurora_feed_apply_locked(q, enabled);
	mutex_unlock(&q->lock);
	return applied;
}

void aurora_shim_feed_qos_begin_stop(void *ctx)
{
	struct aurora_feed_qos *q = ctx;

	if (q)
		atomic_set(&q->stopping, 1);
}

void aurora_shim_feed_qos_destroy(void *ctx)
{
	struct aurora_feed_qos *q = ctx;
	int i;

	if (!q)
		return;
	atomic_set(&q->stopping, 1);
	if (q->registered) {
		cpufreq_unregister_notifier(&q->nb, CPUFREQ_POLICY_NOTIFIER);
		q->registered = false;
	}
	mutex_lock(&q->lock);
	for (i = 0; i < AURORA_FEED_MAX_POLICIES; i++) {
		if (q->policies[i])
			aurora_feed_remove_locked(q, q->policies[i]);
	}
	mutex_unlock(&q->lock);
	kfree(q);
}
#else
void *aurora_shim_feed_qos_alloc(unsigned int floor_pct)
{
	return NULL;
}

bool aurora_shim_feed_qos_apply(void *ctx, bool enabled)
{
	return false;
}

void aurora_shim_feed_qos_begin_stop(void *ctx)
{
}

void aurora_shim_feed_qos_destroy(void *ctx)
{
}
#endif
