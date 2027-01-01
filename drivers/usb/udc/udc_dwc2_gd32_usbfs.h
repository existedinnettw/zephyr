/*
 * GigaDevice GD32 USBFS: a DWC2 core with an embedded full-speed PHY.
 *
 * Differences from a stock DWC2 core that the driver has to be told about:
 *   - GSNPSID and GHWCFG1-4 are not implemented (read 0): the devicetree
 *     carries their values (ghwcfg1-4, see gd,gd32-usbfs.yaml);
 *   - the PHY is powered through GCCFG (offset 0x38, GGPIO in the DWC2 map):
 *     PWRON, and VBUSIG to ignore VBUS (no VBUS sensing pin). The VBUS
 *     comparators have to be on all the same: without them the core never
 *     connects its pull-up (seen on a GD32F527);
 *   - DIEPINTF.IEPNE (INEPNAKEFF) is read-only and stays set as long as the
 *     endpoint NAKs: as an interrupt it never ends. The driver polls it when
 *     it disables an endpoint (UDC_DWC2_INEPNAKEFF_READ_ONLY);
 *   - GDFIFOCFG is not implemented either (reads 0): the driver takes the FIFO
 *     memory size from ghwcfg3;
 *   - the USB turnaround time is set as in the vendor library, 5 PHY clocks at
 *     full speed.
 *
 * The 48 MHz clock (CK48M) comes from PLL48M (PLLQ or PLLSAIP) or the
 * IRC48M; the board's clock tree sets it up. The quirk only checks that it is
 * 48 MHz from a PLL: the untrimmed IRC48M is not accurate enough for full
 * speed, and the GD32F527's CTC cannot trim it from the USB SOF.
 *
 * Copyright (c) 2026 silensol contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_USB_UDC_DWC2_GD32_USBFS_H
#define ZEPHYR_DRIVERS_USB_UDC_DWC2_GD32_USBFS_H

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/gd32.h>
#include <zephyr/drivers/reset.h>
#include <zephyr/sys/sys_io.h>
#include <usb_dwc2_hw.h>

#include <soc.h>

/* GD32 USBFS_GCCFG bits */
#define GD32_USBFS_GCCFG_PWRON    BIT(16)
#define GD32_USBFS_GCCFG_VBUSACEN BIT(18)
#define GD32_USBFS_GCCFG_VBUSBCEN BIT(19)
#define GD32_USBFS_GCCFG_VBUSIG   BIT(21)

/* GUSBCS.UTT at full speed, as in the vendor library */
#define GD32_USBFS_GUSBCS_UTT_MASK GENMASK(13, 10)
#define GD32_USBFS_GUSBCS_UTT_FS   5U

#if DT_NODE_HAS_PROP(DT_NODELABEL(hxtal), clock_frequency)
#define GD32_USBFS_HXTAL_HZ DT_PROP(DT_NODELABEL(hxtal), clock_frequency)
#else
#define GD32_USBFS_HXTAL_HZ HXTAL_VALUE
#endif

struct gd32_usbfs_quirk_cfg {
	uint16_t clkid;
	struct reset_dt_spec reset;
};

#if defined(CONFIG_SOC_SERIES_GD32F527) || defined(CONFIG_SOC_SERIES_GD32F4XX)
/* CK48M in Hz as the RCU is set up, 0 if it comes from the IRC48M */
static inline uint32_t gd32_usbfs_ck48m_hz(void)
{
	uint32_t pll = RCU_PLL;
	uint32_t in = (pll & RCU_PLL_PLLSEL) ? GD32_USBFS_HXTAL_HZ : IRC16M_VALUE;
	uint32_t psc = pll & RCU_PLL_PLLPSC;
	uint32_t vco_in;

	if ((RCU_ADDCTL & RCU_ADDCTL_CK48MSEL) != 0U || psc == 0U) {
		return 0U;
	}
	vco_in = in / psc;

	if ((RCU_ADDCTL & RCU_ADDCTL_PLL48MSEL) != 0U) {
		/* PLLSAIP: VCO / (2, 4, 6, 8) */
		uint32_t sai = RCU_PLLSAI;
		uint32_t n = (sai & RCU_PLLSAI_PLLSAIN) >> 6;
		uint32_t p = 2U * (((sai & RCU_PLLSAI_PLLSAIP) >> 16) + 1U);

		if ((RCU_CTL & RCU_CTL_PLLSAISTB) == 0U) {
			return 0U;
		}
		return vco_in * n / p;
	}

	/* PLLQ: VCO / Q */
	uint32_t n = (pll & RCU_PLL_PLLN) >> 6;
	uint32_t q = (pll & RCU_PLL_PLLQ) >> 24;

	if (q < 2U || (RCU_CTL & RCU_CTL_PLLSTB) == 0U) {
		return 0U;
	}
	return vco_in * n / q;
}
#endif

static inline int gd32_usbfs_enable_clk(const struct gd32_usbfs_quirk_cfg *cfg)
{
#if defined(CONFIG_SOC_SERIES_GD32F527) || defined(CONFIG_SOC_SERIES_GD32F4XX)
	uint32_t ck48m = gd32_usbfs_ck48m_hz();

	/* full speed: 48 MHz within 0.25 % */
	if (ck48m < 47880000U || ck48m > 48120000U) {
		return -ENOTSUP;
	}
#endif
	(void)clock_control_on(GD32_CLOCK_CONTROLLER, (clock_control_subsys_t)&cfg->clkid);
	(void)reset_line_toggle_dt(&cfg->reset);

	return 0;
}

static inline int gd32_usbfs_enable_phy(const struct device *dev)
{
	struct usb_dwc2_reg *const base = dwc2_get_base(dev);
	mem_addr_t gccfg_reg = (mem_addr_t)&base->ggpio;
	mem_addr_t gusbcs_reg = (mem_addr_t)&base->gusbcfg;
	uint32_t gusbcs = sys_read32(gusbcs_reg) & ~GD32_USBFS_GUSBCS_UTT_MASK;

	sys_write32(gusbcs | FIELD_PREP(GD32_USBFS_GUSBCS_UTT_MASK, GD32_USBFS_GUSBCS_UTT_FS),
		    gusbcs_reg);
	sys_set_bits(gccfg_reg, GD32_USBFS_GCCFG_PWRON | GD32_USBFS_GCCFG_VBUSIG |
				GD32_USBFS_GCCFG_VBUSACEN | GD32_USBFS_GCCFG_VBUSBCEN);
	/* the vendor library waits 20 ms for the transceiver */
	k_msleep(20);

	return 0;
}

static inline int gd32_usbfs_disable_phy(const struct device *dev)
{
	struct usb_dwc2_reg *const base = dwc2_get_base(dev);
	mem_addr_t gccfg_reg = (mem_addr_t)&base->ggpio;

	sys_clear_bits(gccfg_reg, GD32_USBFS_GCCFG_PWRON | GD32_USBFS_GCCFG_VBUSIG |
				  GD32_USBFS_GCCFG_VBUSACEN | GD32_USBFS_GCCFG_VBUSBCEN);

	return 0;
}

#define QUIRK_GD32_USBFS_DEFINE(n)						\
	static const struct gd32_usbfs_quirk_cfg gd32_usbfs_cfg_##n = {		\
		.clkid = DT_INST_CLOCKS_CELL(n, id),				\
		.reset = RESET_DT_SPEC_INST_GET(n),				\
	};									\
										\
	static int gd32_usbfs_enable_clk_##n(const struct device *dev)		\
	{									\
		ARG_UNUSED(dev);						\
		return gd32_usbfs_enable_clk(&gd32_usbfs_cfg_##n);		\
	}									\
										\
	const struct dwc2_vendor_quirks dwc2_vendor_quirks_##n = {		\
		.pre_enable = gd32_usbfs_enable_clk_##n,			\
		.post_enable = gd32_usbfs_enable_phy,				\
		.disable = gd32_usbfs_disable_phy,				\
	};

DT_INST_FOREACH_STATUS_OKAY(QUIRK_GD32_USBFS_DEFINE)

#endif /* ZEPHYR_DRIVERS_USB_UDC_DWC2_GD32_USBFS_H */
