/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/mspm0_clock_control.h>
#include <zephyr/dt-bindings/clock/mspm0_clock.h>
#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/clock_monitor.h>
#include <zephyr/dt-bindings/clock-monitor/mspm0-fcc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <soc_sysctl.h>

#define SYSCTL_BASE DT_REG_ADDR(DT_NODELABEL(sysctl))

#define GENCLKEN_EXCLKEN          BIT(0)
#define GENCLKCFG_EXCLKSRC        GENMASK(2, 0)
#define GENCLKCFG_EXCLKSRC_SYSOSC 0U
#define GENCLKCFG_EXCLKDIVVAL     GENMASK(6, 4)
#define GENCLKCFG_EXCLKDIVEN      BIT(7)

#define SYSOSC_HZ   DT_PROP(DT_NODELABEL(sysosc), clock_frequency)
#define HFCLK_IN_HZ DT_PROP(DT_NODELABEL(hfclk_in), clock_frequency)
#define CLKOUT_DIV  (SYSOSC_HZ / HFCLK_IN_HZ)

static const struct device *ckm = DEVICE_DT_GET(DT_NODELABEL(ckm));

/* EXCLKDIVVAL encodes divide by 2, 4, ... 16 */
BUILD_ASSERT((SYSOSC_HZ % HFCLK_IN_HZ) == 0 && CLKOUT_DIV >= 2 && CLKOUT_DIV <= 16 &&
		     (CLKOUT_DIV % 2) == 0,
	     "hfclk_in frequency must be SYSOSC divided by an even value in 2..16");
BUILD_ASSERT(DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(hfclk_in)), "hfclk_in not enabled");

#define EARLY_INIT_PRIORITY 20
BUILD_ASSERT(EARLY_INIT_PRIORITY < CONFIG_CLOCK_CONTROL_INIT_PRIORITY,
	     "CLK_OUT must start before the clock control driver");

PINCTRL_DT_DEFINE(DT_PATH(zephyr_user));

static int clkout_start(void)
{
	struct mspm0_sys_clock mclk = {.clk = MSPM0_CLOCK_MCLK};
	enum mspm0_clock_source sysosc = MSPM0_CLOCK_SRC_SYSOSC;
	uint32_t val;
	int ret;

	ret = pinctrl_apply_state(PINCTRL_DT_DEV_CONFIG_GET(DT_PATH(zephyr_user)),
				  PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		return ret;
	}

	/*
	 * Warm reset may leave CPUCLK on HFCLK_IN, so disabling CLK_OUT will cut source to CPUCLK,
	 * so switch to SYSOSC for now, clock_control will later switch to HFCLK anyway
	 */
	clock_control_configure(ckm, (clock_control_subsys_t)&mclk, &sysosc);

	/* Divider and source must be set while CLK_OUT is disabled */
	sys_clear_bits(SYSCTL_BASE + SYSCTL_GENCLKEN_OFFSET, GENCLKEN_EXCLKEN);

	val = sys_read32(SYSCTL_BASE + SYSCTL_GENCLKCFG_OFFSET);
	val &= ~(GENCLKCFG_EXCLKSRC | GENCLKCFG_EXCLKDIVVAL | GENCLKCFG_EXCLKDIVEN);
	val |= FIELD_PREP(GENCLKCFG_EXCLKSRC, GENCLKCFG_EXCLKSRC_SYSOSC) |
	       FIELD_PREP(GENCLKCFG_EXCLKDIVVAL, CLKOUT_DIV / 2U - 1U) | GENCLKCFG_EXCLKDIVEN;
	sys_write32(val, SYSCTL_BASE + SYSCTL_GENCLKCFG_OFFSET);

	sys_set_bits(SYSCTL_BASE + SYSCTL_GENCLKEN_OFFSET, GENCLKEN_EXCLKEN);

	return 0;
}

/* initialize just before clock control */
#define CLKOUT_START_PRIORITY UTIL_DEC(CONFIG_CLOCK_CONTROL_INIT_PRIORITY)

SYS_INIT(clkout_start, PRE_KERNEL_1, CLKOUT_START_PRIORITY);

/* FCC measures against LFCLK, so use the longest window it supports (32 periods) */
#define FCC_WINDOW_NS 976000U

static K_SEM_DEFINE(fcc_done, 0, 1);

static void fcc_cb(const struct device *dev, const struct clock_monitor_event_data *evt,
		   void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	k_sem_give(&fcc_done);
}

static int fcc_measure(const struct device *fcc, uint32_t target, uint32_t *hz)
{
	int ret = clock_monitor_set_source(fcc, MSPM0_FCC_SOURCE_UNCHANGED, target);

	if (ret < 0) {
		return ret;
	}

	k_sem_reset(&fcc_done);
	ret = clock_monitor_start(fcc);
	if (ret < 0) {
		return ret;
	}
	if (k_sem_take(&fcc_done, K_MSEC(50)) != 0) {
		(void)clock_monitor_stop(fcc);
		return -EAGAIN;
	}

	return clock_monitor_get_rate(fcc, hz);
}

int main(void)
{
	const struct device *fcc = DEVICE_DT_GET(DT_ALIAS(clock_meter));
	struct clock_monitor_config fcc_cfg = {
		.mode = CLOCK_MONITOR_MODE_MEASURE,
		.measure = {.window_ns = FCC_WINDOW_NS},
		.callback = fcc_cb,
	};
	uint32_t sysosc_hz = 0U;
	uint32_t hfclk_hz = 0U;
	uint32_t clkout_hz = 0U;
	uint32_t mclk4_hz = 0U;
	int err;

	err = device_is_ready(fcc) ? clock_monitor_configure(fcc, &fcc_cfg) : -ENODEV;
	if (err == 0) {
		err = fcc_measure(fcc, MSPM0_FCC_TARGET_SYSOSC, &sysosc_hz);
	}
	if (err == 0) {
		err = fcc_measure(fcc, MSPM0_FCC_TARGET_HFCLK, &hfclk_hz);
	}
	if (err == 0) {
		err = fcc_measure(fcc, MSPM0_FCC_TARGET_CLK_OUT, &clkout_hz);
	}
	if (err == 0) {
		err = fcc_measure(fcc, MSPM0_FCC_TARGET_MCLK_DIV4, &mclk4_hz);
	}
	if (err != 0) {
		printk("FCC measurement failed: %d\n", err);
		return err;
	}

	printk("SYSOSC  %u Hz\n", sysosc_hz);
	printk("HFCLK   %u Hz\n", hfclk_hz);
	printk("CLK_OUT %u Hz\n", clkout_hz);
	printk("MCLK    %u Hz\n", mclk4_hz * 4U);

	return 0;
}
