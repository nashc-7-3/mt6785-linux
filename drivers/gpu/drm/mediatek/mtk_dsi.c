// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/units.h>

#include <video/mipi_display.h>
#include <video/videomode.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DSI_START		0x00
#define VM_CMD_START			BIT(16)

#define DSI_INTEN		0x08

#define DSI_INTSTA		0x0c
#define LPRX_RD_RDY_INT_FLAG		BIT(0)
#define CMD_DONE_INT_FLAG		BIT(1)
#define TE_RDY_INT_FLAG			BIT(2)
#define VM_DONE_INT_FLAG		BIT(3)
#define EXT_TE_RDY_INT_FLAG		BIT(4)
#define VM_CMD_DONE_INT_FLAG		BIT(5)
#define FRAME_DONE_INT_FLAG		BIT(4)	/* same bit as EXT_TE_RDY_INT_FLAG */
#define TE_TIMEOUT_INT_FLAG		BIT(7)
#define VM_VBP_STR_INT_FLAG		BIT(8)
#define VM_VACT_STR_INT_FLAG		BIT(9)
#define VM_VFP_STR_INT_FLAG		BIT(10)
/*
 * The running video frame's own events, named as the vendor names them in
 * ddp_reg_dsi.h:102-120: FRAME_DONE (4), TE_TIMEOUT (7), VM_VBP_STR (8),
 * VM_VACT_STR (9) and VM_VFP_STR (10). Trial 18 finds exactly these five set
 * (0x790) while the engine is still sending the frame it was on when the DSI was
 * put into command mode.
 */
#define MT6785_FRAME_DRAIN		(FRAME_DONE_INT_FLAG | TE_TIMEOUT_INT_FLAG | \
					 VM_VBP_STR_INT_FLAG | VM_VACT_STR_INT_FLAG | \
					 VM_VFP_STR_INT_FLAG)
#define BUFFER_UNDERRUN_INT_FLAG	BIT(12)
#define INP_UNFINISH_INT_FLAG		BIT(14)
#define DSI_BUSY			BIT(31)
/* every event bit of DSI_INTSTA, the BUSY bit left out */
#define DSI_INT_STATUS_MASK		GENMASK(15, 0)


#define DSI_CON_CTRL		0x10
#define DSI_RESET			BIT(0)
#define DSI_EN				BIT(1)
#define DPHY_RESET			BIT(2)

#define DSI_MODE_CTRL		0x14
#define MODE				(3)
#define CMD_MODE			0
#define SYNC_PULSE_MODE			1
#define SYNC_EVENT_MODE			2
#define BURST_MODE			3
#define FRM_MODE			BIT(16)
#define MIX_MODE			BIT(17)

#define DSI_TXRX_CTRL		0x18
#define VC_NUM				BIT(1)
#define LANE_NUM			GENMASK(5, 2)
#define DIS_EOT				BIT(6)
#define NULL_EN				BIT(7)
#define TE_FREERUN			BIT(8)
#define EXT_TE_EN			BIT(9)
#define EXT_TE_EDGE			BIT(10)
#define MAX_RTN_SIZE			GENMASK(15, 12)
#define HSTX_CKLP_EN			BIT(16)

#define DSI_PSCTRL		0x1c
#define DSI_PS_WC			GENMASK(13, 0)
#define DSI_PS_SEL			GENMASK(17, 16)
#define PACKED_PS_16BIT_RGB565		0
#define PACKED_PS_18BIT_RGB666		1
#define LOOSELY_PS_24BIT_RGB666		2
#define PACKED_PS_24BIT_RGB888		3

#define DSI_VSA_NL		0x20
#define DSI_VBP_NL		0x24
#define DSI_VFP_NL		0x28
#define DSI_VACT_NL		0x2C
#define VACT_NL				GENMASK(14, 0)
#define DSI_SIZE_CON		0x38
#define DSI_HEIGHT				GENMASK(30, 16)
#define DSI_WIDTH				GENMASK(14, 0)
#define DSI_HSA_WC		0x50
#define DSI_HBP_WC		0x54
#define DSI_HFP_WC		0x58
#define HFP_HS_VB_PS_WC		GENMASK(30, 16)
#define HFP_HS_EN			BIT(31)

#define DSI_CMDQ_SIZE		0x60
#define CMDQ_SIZE			0x3f
#define CMDQ_SIZE_SEL		BIT(15)

#define DSI_HSTX_CKL_WC		0x64
#define HSTX_CKL_WC			GENMASK(15, 2)
/*
 * Let the engine work out the clock low-power word count per line itself and
 * leave the result in DSI_HSTX_CKL_WC_AUTO_RESULT (0x68). This is how the MT6785
 * loader runs: 0x64 = 0x00010000, i.e. only this bit, with 0x68 = 0x1cf holding
 * the value it computed (poco-m5s/evidence/disp-trial8/regs-loader.txt).
 */
#define HSTX_CKL_WC_AUTO		BIT(16)

#define DSI_RX_DATA0		0x74
#define DSI_RX_DATA1		0x78
#define DSI_RX_DATA2		0x7c
#define DSI_RX_DATA3		0x80

#define DSI_RACK		0x84
#define RACK				BIT(0)

/*
 * DSI_MEM_CONTI: how the host walks its own memory while writing a command out
 * of the command queue. The vendor's MT6785 header fixes it at 0x3c for writes
 * (DSI_WMEM_CONTI in ddp_dsi.h) and its DSI_TXRX_Control() programs it next to
 * DSI_TXRX_CTRL on every mode change.
 */
#define DSI_MEM_CONTI		0x90
#define RWMEM_CONTI		0x3c

#define DSI_VM_CMD_CON		0x130	/* the mt8183 and mt6785 offset */
#define DSI_STATE_DBG0		0x148	/* 0x148..0x168: engine state read-backs */

#define DSI_PHY_LCCON		0x104
#define LC_HS_TX_EN			BIT(0)
#define LC_ULPM_EN			BIT(1)
#define LC_WAKEUP_EN			BIT(2)

#define DSI_PHY_LD0CON		0x108
#define LD0_HS_TX_EN			BIT(0)
#define LD0_ULPM_EN			BIT(1)
#define LD0_WAKEUP_EN			BIT(2)

#define DSI_PHY_TIMECON0	0x110
#define LPX				GENMASK(7, 0)
#define HS_PREP				GENMASK(15, 8)
#define HS_ZERO				GENMASK(23, 16)
#define HS_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON1	0x114
#define TA_GO				GENMASK(7, 0)
#define TA_SURE				GENMASK(15, 8)
#define TA_GET				GENMASK(23, 16)
#define DA_HS_EXIT			GENMASK(31, 24)

#define DSI_PHY_TIMECON2	0x118
#define CONT_DET			GENMASK(7, 0)
#define DA_HS_SYNC			GENMASK(15, 8)
#define CLK_ZERO			GENMASK(23, 16)
#define CLK_TRAIL			GENMASK(31, 24)

#define DSI_PHY_TIMECON3	0x11c
#define CLK_HS_PREP			GENMASK(7, 0)
#define CLK_HS_POST			GENMASK(15, 8)
#define CLK_HS_EXIT			GENMASK(23, 16)

/* DSI_VM_CMD_CON */
#define VM_CMD_EN			BIT(0)
#define VM_CMD_LONG_PKT			BIT(1)
#define TS_VFP_EN			BIT(5)
#define VM_CMD_DATA_ID			GENMASK(15, 8)
#define VM_CMD_DATA_0			GENMASK(23, 16)
#define VM_CMD_DATA_1			GENMASK(31, 24)

/*
 * Payload of a long VM command: three windows, DSI_VM_CMD_DATA0 (0x134),
 * DATA10 (0x180) and DATA20 (0x1a0) in the vendor's MT6785 ddp_reg_dsi.h,
 * 16 + 16 + 32 bytes. The panel took 22-byte gamma table writes through
 * them on the phone (poco-m5s/evidence/disp-trial8).
 */
static const struct {
	u16 off;
	u8 len;
} mtk_dsi_vm_cmd_data[] = { { 0x134, 16 }, { 0x180, 16 }, { 0x1a0, 32 } };
#define VM_CMD_MAX_PAYLOAD		64

/* DSI_SHADOW_DEBUG */
#define FORCE_COMMIT			BIT(0)
#define BYPASS_SHADOW			BIT(1)

/* CMDQ related bits */
#define CONFIG				GENMASK(7, 0)
#define SHORT_PACKET			0
#define LONG_PACKET			2
#define BTA				BIT(2)
#define HSTX				BIT(3)
#define DATA_ID				GENMASK(15, 8)
#define DATA_0				GENMASK(23, 16)
#define DATA_1				GENMASK(31, 24)

#define NS_TO_CYCLE(n, c)    ((n) / (c) + (((n) % (c)) ? 1 : 0))

#define MTK_DSI_HOST_IS_READ(type) \
	((type == MIPI_DSI_GENERIC_READ_REQUEST_0_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_1_PARAM) || \
	(type == MIPI_DSI_GENERIC_READ_REQUEST_2_PARAM) || \
	(type == MIPI_DSI_DCS_READ))

struct mtk_phy_timing {
	u32 lpx;
	u32 da_hs_prepare;
	u32 da_hs_zero;
	u32 da_hs_trail;

	u32 ta_go;
	u32 ta_sure;
	u32 ta_get;
	u32 da_hs_exit;

	u32 clk_hs_zero;
	u32 clk_hs_trail;

	u32 clk_hs_prepare;
	u32 clk_hs_post;
	u32 clk_hs_exit;
};

struct phy;

struct mtk_dsi_driver_data {
	const u32 reg_cmdq_off;
	const u32 reg_vm_cmd_off;
	const u32 reg_shadow_dbg_off;
	bool has_shadow_ctl;
	bool has_size_ctl;
	bool cmdq_long_packet_ctl;
	bool support_per_frame_lp;
	bool needs_mem_conti;
	bool has_hstx_cklp_auto;
	bool vm_cmd_writes;
	bool poll_completion;
};

struct mtk_dsi {
	struct device *dev;
	struct mipi_dsi_host host;

	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;
	struct drm_connector *connector;
	struct phy *phy;

	void __iomem *regs;

	struct clk *engine_clk;
	struct clk *digital_clk;
	struct clk *hs_clk;

	u32 data_rate;

	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;
	unsigned int lanes;
	struct videomode vm;
	struct mtk_phy_timing phy_timing;
	int refcount;
	bool enabled;
	bool lanes_ready;
	bool keep_boot_video;
	u32 irq_data;
	unsigned int irq_count;
	wait_queue_head_t irq_wait_queue;
	/*
	 * Owns the engine: one DCS transfer at a time, and none while the bridge
	 * powers the engine or switches it between command and video mode. The
	 * transfer path leaves video mode, fills the command queue, starts the
	 * engine and polls INTSTA, and clears INTSTA and irq_data on the way out;
	 * two callers interleaving there take or wipe each other's completion and
	 * one of them waits out its whole second. That is what the panel's
	 * backlight did to the panel's own init on 20.11: systemd-backlight
	 * restored the brightness 1 ms after the DRM device came up, both waits
	 * timed out together and the panel stayed dark (prepare failed, -ETIME);
	 * an unblank with brightness writes running beside it fails the same way
	 * (poco-m5s/evidence/comb64-boot-a/blrace-c65-dmesg.txt).
	 */
	struct mutex lock;
	const struct mtk_dsi_driver_data *driver_data;
};

static inline struct mtk_dsi *bridge_to_dsi(struct drm_bridge *b)
{
	return container_of(b, struct mtk_dsi, bridge);
}

static inline struct mtk_dsi *host_to_dsi(struct mipi_dsi_host *h)
{
	return container_of(h, struct mtk_dsi, host);
}

static void mtk_dsi_mask(struct mtk_dsi *dsi, u32 offset, u32 mask, u32 data)
{
	u32 temp = readl(dsi->regs + offset);

	writel((temp & ~mask) | (data & mask), dsi->regs + offset);
}

static void mtk_dsi_phy_timconfig(struct mtk_dsi *dsi)
{
	u32 timcon0, timcon1, timcon2, timcon3;
	u32 data_rate_mhz = DIV_ROUND_UP(dsi->data_rate, HZ_PER_MHZ);
	struct mtk_phy_timing *timing = &dsi->phy_timing;

	timing->lpx = (60 * data_rate_mhz / (8 * 1000)) + 1;
	timing->da_hs_prepare = (80 * data_rate_mhz + 4 * 1000) / 8000;
	timing->da_hs_zero = (170 * data_rate_mhz + 10 * 1000) / 8000 + 1 -
			     timing->da_hs_prepare;
	timing->da_hs_trail = timing->da_hs_prepare + 1;

	timing->ta_go = 4 * timing->lpx - 2;
	timing->ta_sure = timing->lpx + 2;
	timing->ta_get = 4 * timing->lpx;
	timing->da_hs_exit = 2 * timing->lpx + 1;

	timing->clk_hs_prepare = 70 * data_rate_mhz / (8 * 1000);
	timing->clk_hs_post = timing->clk_hs_prepare + 8;
	timing->clk_hs_trail = timing->clk_hs_prepare;
	timing->clk_hs_zero = timing->clk_hs_trail * 4;
	timing->clk_hs_exit = 2 * timing->clk_hs_trail;

	timcon0 = FIELD_PREP(LPX, timing->lpx) |
		  FIELD_PREP(HS_PREP, timing->da_hs_prepare) |
		  FIELD_PREP(HS_ZERO, timing->da_hs_zero) |
		  FIELD_PREP(HS_TRAIL, timing->da_hs_trail);

	timcon1 = FIELD_PREP(TA_GO, timing->ta_go) |
		  FIELD_PREP(TA_SURE, timing->ta_sure) |
		  FIELD_PREP(TA_GET, timing->ta_get) |
		  FIELD_PREP(DA_HS_EXIT, timing->da_hs_exit);

	timcon2 = FIELD_PREP(DA_HS_SYNC, 1) |
		  FIELD_PREP(CLK_ZERO, timing->clk_hs_zero) |
		  FIELD_PREP(CLK_TRAIL, timing->clk_hs_trail);

	timcon3 = FIELD_PREP(CLK_HS_PREP, timing->clk_hs_prepare) |
		  FIELD_PREP(CLK_HS_POST, timing->clk_hs_post) |
		  FIELD_PREP(CLK_HS_EXIT, timing->clk_hs_exit);

	writel(timcon0, dsi->regs + DSI_PHY_TIMECON0);
	writel(timcon1, dsi->regs + DSI_PHY_TIMECON1);
	writel(timcon2, dsi->regs + DSI_PHY_TIMECON2);
	writel(timcon3, dsi->regs + DSI_PHY_TIMECON3);
}

static void mtk_dsi_enable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, DSI_EN);
}

static void mtk_dsi_disable(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_EN, 0);
}

static void mtk_dsi_reset_engine(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, DSI_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DSI_RESET, 0);
}

static void mtk_dsi_reset_dphy(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, DPHY_RESET);
	mtk_dsi_mask(dsi, DSI_CON_CTRL, DPHY_RESET, 0);
}

static void mtk_dsi_clk_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
}

static void mtk_dsi_clk_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, LC_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_WAKEUP_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_enter(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_HS_TX_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
}

static void mtk_dsi_lane0_ulp_mode_leave(struct mtk_dsi *dsi)
{
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_ULPM_EN, 0);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, LD0_WAKEUP_EN);
	mtk_dsi_mask(dsi, DSI_PHY_LD0CON, LD0_WAKEUP_EN, 0);
}

static bool mtk_dsi_clk_hs_state(struct mtk_dsi *dsi)
{
	return readl(dsi->regs + DSI_PHY_LCCON) & LC_HS_TX_EN;
}

static void mtk_dsi_clk_hs_mode(struct mtk_dsi *dsi, bool enter)
{
	if (enter && !mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, LC_HS_TX_EN);
	else if (!enter && mtk_dsi_clk_hs_state(dsi))
		mtk_dsi_mask(dsi, DSI_PHY_LCCON, LC_HS_TX_EN, 0);
}

static void mtk_dsi_set_vm_cmd(struct mtk_dsi *dsi, bool enable);

static void mtk_dsi_set_mode(struct mtk_dsi *dsi)
{
	u32 vid_mode = CMD_MODE;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO) {
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST)
			vid_mode = BURST_MODE;
		else if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
			vid_mode = SYNC_PULSE_MODE;
		else
			vid_mode = SYNC_EVENT_MODE;
	}

	writel(vid_mode, dsi->regs + DSI_MODE_CTRL);

	/*
	 * The VM command bits belong to video mode: they let the engine inject a
	 * queued command at the video front porch. The vendor driver arms them
	 * only when it switches to video (ddp_dsi.c, the C2V path) and never in
	 * command mode, where the command queue itself carries the packet.
	 */
	if (vid_mode == CMD_MODE)
		mtk_dsi_set_vm_cmd(dsi, false);
	else
		mtk_dsi_set_vm_cmd(dsi, true);
}

static void mtk_dsi_set_vm_cmd(struct mtk_dsi *dsi, bool enable)
{
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, VM_CMD_EN,
		     enable ? VM_CMD_EN : 0);
	mtk_dsi_mask(dsi, dsi->driver_data->reg_vm_cmd_off, TS_VFP_EN,
		     enable ? TS_VFP_EN : 0);
}

static void mtk_dsi_rxtx_control(struct mtk_dsi *dsi)
{
	u32 regval, tmp_reg = 0;
	u8 i;

	/* Number of DSI lanes (max 4 lanes), each bit enables one DSI lane. */
	for (i = 0; i < dsi->lanes; i++)
		tmp_reg |= BIT(i);

	regval = FIELD_PREP(LANE_NUM, tmp_reg);

	if (dsi->mode_flags & MIPI_DSI_CLOCK_NON_CONTINUOUS)
		regval |= HSTX_CKLP_EN;

	if (dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET)
		regval |= DIS_EOT;

	writel(regval, dsi->regs + DSI_TXRX_CTRL);

	if (dsi->driver_data->needs_mem_conti)
		writel(RWMEM_CONTI, dsi->regs + DSI_MEM_CONTI);
}

static void mtk_dsi_ps_control(struct mtk_dsi *dsi, bool config_vact)
{
	u32 dsi_buf_bpp, ps_val, ps_wc, vact_nl;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_buf_bpp = 2;
	else
		dsi_buf_bpp = 3;

	/* Word count */
	ps_wc = FIELD_PREP(DSI_PS_WC, dsi->vm.hactive * dsi_buf_bpp);
	ps_val = ps_wc;

	/* Pixel Stream type */
	switch (dsi->format) {
	default:
		fallthrough;
	case MIPI_DSI_FMT_RGB888:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_24BIT_RGB888);
		break;
	case MIPI_DSI_FMT_RGB666:
		ps_val |= FIELD_PREP(DSI_PS_SEL, LOOSELY_PS_24BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB666_PACKED:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_18BIT_RGB666);
		break;
	case MIPI_DSI_FMT_RGB565:
		ps_val |= FIELD_PREP(DSI_PS_SEL, PACKED_PS_16BIT_RGB565);
		break;
	}

	if (config_vact) {
		vact_nl = FIELD_PREP(VACT_NL, dsi->vm.vactive);
		writel(vact_nl, dsi->regs + DSI_VACT_NL);
		if (!dsi->driver_data->has_hstx_cklp_auto)
			writel(ps_wc, dsi->regs + DSI_HSTX_CKL_WC);
	}
	writel(ps_val, dsi->regs + DSI_PSCTRL);
}

static void mtk_dsi_config_vdo_timing_per_frame_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 hfp_byte_adjust, v_active_adjust;
	u32 cklp_wc_min_adjust, cklp_wc_max_adjust;
	u32 dsi_tmp_buf_bpp;
	unsigned int da_hs_trail;
	unsigned int ps_wc, hs_vb_ps_wc;
	u32 v_active_roundup, hstx_cklp_wc;
	u32 hstx_cklp_wc_max, hstx_cklp_wc_min;
	struct videomode *vm = &dsi->vm;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	da_hs_trail = dsi->phy_timing.da_hs_trail;
	ps_wc = vm->hactive * dsi_tmp_buf_bpp;

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) {
		horizontal_sync_active_byte =
			vm->hsync_len * dsi_tmp_buf_bpp - 10;
		horizontal_backporch_byte =
			vm->hback_porch * dsi_tmp_buf_bpp - 10;
		hfp_byte_adjust = 12;
		v_active_adjust = 32 + horizontal_sync_active_byte;
		cklp_wc_min_adjust = 12 + 2 + 4 + horizontal_sync_active_byte;
		cklp_wc_max_adjust = 20 + 6 + 4 + horizontal_sync_active_byte;
	} else {
		horizontal_sync_active_byte = vm->hsync_len * dsi_tmp_buf_bpp - 4;
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
			dsi_tmp_buf_bpp - 10;
		cklp_wc_min_adjust = 4;
		cklp_wc_max_adjust = 12 + 4 + 4;
		if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST) {
			hfp_byte_adjust = 18;
			v_active_adjust = 28;
		} else {
			hfp_byte_adjust = 12;
			v_active_adjust = 22;
		}
	}
	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp - hfp_byte_adjust;
	v_active_roundup = (v_active_adjust + horizontal_backporch_byte + ps_wc +
			   horizontal_frontporch_byte) % dsi->lanes;
	if (v_active_roundup)
		horizontal_backporch_byte += dsi->lanes - v_active_roundup;
	hstx_cklp_wc_min = (DIV_ROUND_UP(cklp_wc_min_adjust, dsi->lanes) + da_hs_trail + 1)
			   * dsi->lanes / 6 - 1;
	hstx_cklp_wc_max = (DIV_ROUND_UP((cklp_wc_max_adjust + horizontal_backporch_byte +
			   ps_wc), dsi->lanes) + da_hs_trail + 1) * dsi->lanes / 6 - 1;

	if (dsi->driver_data->has_hstx_cklp_auto) {
		/*
		 * The engine computes the window from the timings above and
		 * reports it in DSI_HSTX_CKL_WC_AUTO_RESULT (0x68), the way the
		 * MT6785 loader runs it.
		 */
		writel(HSTX_CKL_WC_AUTO, dsi->regs + DSI_HSTX_CKL_WC);
	} else {
		hstx_cklp_wc = FIELD_PREP(HSTX_CKL_WC,
					  (hstx_cklp_wc_min + hstx_cklp_wc_max) / 2);
		writel(hstx_cklp_wc, dsi->regs + DSI_HSTX_CKL_WC);
	}

	hs_vb_ps_wc = ps_wc - (dsi->phy_timing.lpx + dsi->phy_timing.da_hs_exit +
		      dsi->phy_timing.da_hs_prepare + dsi->phy_timing.da_hs_zero + 2) * dsi->lanes;
	horizontal_frontporch_byte |= FIELD_PREP(HFP_HS_EN, 1) |
				      FIELD_PREP(HFP_HS_VB_PS_WC, hs_vb_ps_wc);

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static void mtk_dsi_config_vdo_timing_per_line_lp(struct mtk_dsi *dsi)
{
	u32 horizontal_sync_active_byte;
	u32 horizontal_backporch_byte;
	u32 horizontal_frontporch_byte;
	u32 horizontal_front_back_byte;
	u32 data_phy_cycles_byte;
	u32 dsi_tmp_buf_bpp, data_phy_cycles;
	u32 delta;
	struct mtk_phy_timing *timing = &dsi->phy_timing;
	struct videomode *vm = &dsi->vm;
	struct drm_device *drm = dsi->bridge.dev;

	if (dsi->format == MIPI_DSI_FMT_RGB565)
		dsi_tmp_buf_bpp = 2;
	else
		dsi_tmp_buf_bpp = 3;

	horizontal_sync_active_byte = (vm->hsync_len * dsi_tmp_buf_bpp - 10);

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
		horizontal_backporch_byte = vm->hback_porch * dsi_tmp_buf_bpp - 10;
	else
		horizontal_backporch_byte = (vm->hback_porch + vm->hsync_len) *
					    dsi_tmp_buf_bpp - 10;

	data_phy_cycles = timing->lpx + timing->da_hs_prepare +
			  timing->da_hs_zero + timing->da_hs_exit + 3;

	delta = dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST ? 18 : 12;
	delta += dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET ? 0 : 2;

	horizontal_frontporch_byte = vm->hfront_porch * dsi_tmp_buf_bpp;
	horizontal_front_back_byte = horizontal_frontporch_byte + horizontal_backporch_byte;
	data_phy_cycles_byte = data_phy_cycles * dsi->lanes + delta;

	if (horizontal_front_back_byte > data_phy_cycles_byte) {
		horizontal_frontporch_byte -= data_phy_cycles_byte *
					      horizontal_frontporch_byte /
					      horizontal_front_back_byte;

		horizontal_backporch_byte -= data_phy_cycles_byte *
					     horizontal_backporch_byte /
					     horizontal_front_back_byte;
	} else {
		drm_warn(drm, "HFP + HBP less than d-phy, FPS will under 60Hz\n");
	}

	if ((dsi->mode_flags & MIPI_DSI_HS_PKT_END_ALIGNED) &&
	    (dsi->lanes == 4)) {
		horizontal_sync_active_byte =
			roundup(horizontal_sync_active_byte, dsi->lanes) - 2;
		horizontal_frontporch_byte =
			roundup(horizontal_frontporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte =
			roundup(horizontal_backporch_byte, dsi->lanes) - 2;
		horizontal_backporch_byte -=
			(vm->hactive * dsi_tmp_buf_bpp + 2) % dsi->lanes;
	}

	writel(horizontal_sync_active_byte, dsi->regs + DSI_HSA_WC);
	writel(horizontal_backporch_byte, dsi->regs + DSI_HBP_WC);
	writel(horizontal_frontporch_byte, dsi->regs + DSI_HFP_WC);
}

static void mtk_dsi_config_vdo_timing(struct mtk_dsi *dsi)
{
	struct videomode *vm = &dsi->vm;

	writel(vm->vsync_len, dsi->regs + DSI_VSA_NL);
	writel(vm->vback_porch, dsi->regs + DSI_VBP_NL);
	writel(vm->vfront_porch, dsi->regs + DSI_VFP_NL);
	writel(vm->vactive, dsi->regs + DSI_VACT_NL);

	if (dsi->driver_data->has_size_ctl)
		writel(FIELD_PREP(DSI_HEIGHT, vm->vactive) |
			FIELD_PREP(DSI_WIDTH, vm->hactive), dsi->regs + DSI_SIZE_CON);

	if (dsi->driver_data->support_per_frame_lp)
		mtk_dsi_config_vdo_timing_per_frame_lp(dsi);
	else
		mtk_dsi_config_vdo_timing_per_line_lp(dsi);

	mtk_dsi_ps_control(dsi, false);
}

static void mtk_dsi_start(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
	writel(1, dsi->regs + DSI_START);
}

static void mtk_dsi_stop(struct mtk_dsi *dsi)
{
	writel(0, dsi->regs + DSI_START);
}

static void mtk_dsi_set_cmd_mode(struct mtk_dsi *dsi)
{
	writel(CMD_MODE, dsi->regs + DSI_MODE_CTRL);
	mtk_dsi_set_vm_cmd(dsi, false);
}

static void mtk_dsi_set_interrupt_enable(struct mtk_dsi *dsi)
{
	u32 inten = LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG;

	writel(inten, dsi->regs + DSI_INTEN);
}

static void mtk_dsi_irq_data_set(struct mtk_dsi *dsi, u32 irq_bit)
{
	dsi->irq_data |= irq_bit;
}

static void mtk_dsi_irq_data_clear(struct mtk_dsi *dsi, u32 irq_bit)
{
	dsi->irq_data &= ~irq_bit;
}

/*
 * Printed on every IRQ wait timeout. Right now unconditionally (dev_info),
 * because a trial that dies before userspace cannot switch on dynamic debug;
 * it goes back to dev_dbg once the display path is proven. Temporary on purpose.
 */
static void mtk_dsi_dump_state(struct mtk_dsi *dsi)
{
	static const struct {
		u16 off;
		const char *name;
	} regs[] = {
		{ DSI_START, "DSI_START" },
		{ DSI_INTEN, "DSI_INTEN" },
		{ DSI_INTSTA, "DSI_INTSTA" },
		{ DSI_CON_CTRL, "DSI_CON_CTRL" },
		{ DSI_MODE_CTRL, "DSI_MODE_CTRL" },
		{ DSI_TXRX_CTRL, "DSI_TXRX_CTRL" },
		{ DSI_PSCTRL, "DSI_PSCTRL" },
		{ DSI_CMDQ_SIZE, "DSI_CMDQ_SIZE" },
		{ DSI_MEM_CONTI, "DSI_MEM_CONTI" },
		{ DSI_PHY_LCCON, "DSI_PHY_LCCON" },
		{ DSI_PHY_LD0CON, "DSI_PHY_LD0CON" },
		{ DSI_PHY_TIMECON0, "DSI_PHY_TIMECON0" },
		{ DSI_PHY_TIMECON1, "DSI_PHY_TIMECON1" },
		{ DSI_PHY_TIMECON2, "DSI_PHY_TIMECON2" },
		{ DSI_PHY_TIMECON3, "DSI_PHY_TIMECON3" },
		{ DSI_VM_CMD_CON, "DSI_VM_CMD_CON" },
	};
	int i;

	dev_info(dsi->host.dev, "dsi timed out, engine state:\n");

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		dev_info(dsi->host.dev, "  %-16s 0x%08x\n", regs[i].name,
			 readl(dsi->regs + regs[i].off));

	/* the engine's own read-back of what it is doing */
	for (i = 0; i < 9; i++)
		dev_info(dsi->host.dev, "  STATE_DBG%d      0x%08x\n", i,
			 readl(dsi->regs + DSI_STATE_DBG0 + 4 * i));

	/* the packet the engine was handed, as it sits in the command queue */
	for (i = 0; i < 4; i++)
		dev_info(dsi->host.dev, "  CMDQ[%d]          0x%08x\n", i,
			 readl(dsi->regs + dsi->driver_data->reg_cmdq_off + 4 * i));
}

/* a completion bit, whether still in the register or already taken by mtk_dsi_irq() */
static u32 mtk_dsi_done_bits(struct mtk_dsi *dsi, u32 irq_flag)
{
	return (readl(dsi->regs + DSI_INTSTA) | READ_ONCE(dsi->irq_data)) &
	       irq_flag;
}

static s32 mtk_dsi_wait_for_irq_done(struct mtk_dsi *dsi, u32 irq_flag,
				     unsigned int timeout)
{
	struct drm_device *drm = dsi->bridge.dev;
	unsigned int waited = 0;
	u32 status;

	if (dsi->driver_data->poll_completion) {
		/*
		 * The MT6785 DSI does not raise its interrupt for CMD_DONE: trial
		 * 10 counted the line's interrupts and every one of them came from
		 * BUFFER_UNDERRUN or INP_UNFINISH. The vendor polls the status
		 * register for exactly this reason - DSI_POLLREG32(cmdq_handle,
		 * &DSI_REG[i]->DSI_INTSTA, 0x2, 0x2) after every command
		 * (ddp_dsi.c:6693; macro at ddp_dsi.c:65, which is
		 * DISP_REG_CMDQ_POLLING, ddp_reg.h:242, and runs as cmdqRecPoll
		 * with the command queue's own timeout), 0x20 for VM_CMD_DONE
		 * (ddp_dsi.c:6575). The same register, same mask, polled from the
		 * CPU with the command queue's one-second budget.
		 */
		/*
		 * The interrupt handler stays registered and CMD_DONE stays enabled,
		 * and once the line does fire (after a blank/unblank it does) the
		 * handler acknowledges INTSTA and records the bit in irq_data before
		 * this loop reads it. Polling INTSTA alone then waits out the whole
		 * second for a flag that was already taken: 20.11, EXIT_SLEEP_MODE
		 * on unblank failed with -ETIME on every kernel from 05017eba5 on,
		 * and passed on the interrupt-plus-register wait before it. So the
		 * completion counts from either owner.
		 */
		if (!read_poll_timeout(mtk_dsi_done_bits, status, status, 10,
				       1000000, false, dsi, irq_flag)) {
			mtk_dsi_mask(dsi, DSI_INTSTA, status, 0);
			mtk_dsi_irq_data_clear(dsi, status);
			return 1;
		}

		drm_warn(drm, "Wait DSI IRQ(0x%08x) Timeout\n", irq_flag);
		mtk_dsi_dump_state(dsi);
		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);

		return 0;
	}

	for (;;) {
		if (wait_event_interruptible_timeout(dsi->irq_wait_queue,
						     dsi->irq_data & irq_flag,
						     msecs_to_jiffies(10)) > 0)
			return 1;

		/*
		 * The engine reports the same completion in DSI_INTSTA whether or
		 * not its interrupt reaches us, and on this SoC it does not: trial 5
		 * timed out waiting for CMD_DONE with INTSTA bit 1 already set and
		 * INTEN bit 1 enabled, the packet sitting in the queue and the panel
		 * answering. The vendor never depends on that interrupt for command
		 * completion - ddp_dsi.c polls the register instead
		 * (DSI_POLLREG32(cmdq, &DSI_REG[i]->DSI_INTSTA, 0x2, 0x2) after every
		 * command, and the VM command path polls 0x20). So read the register
		 * and treat a set completion bit as done.
		 */
		status = readl(dsi->regs + DSI_INTSTA);
		if (status & irq_flag) {
			dev_warn_once(dsi->host.dev,
				      "dsi completion 0x%08x seen in INTSTA without an interrupt (irq count %u, INTEN 0x%08x)\n",
				      status & irq_flag, dsi->irq_count,
				      readl(dsi->regs + DSI_INTEN));
			mtk_dsi_mask(dsi, DSI_INTSTA, status & irq_flag, 0);
			return 1;
		}

		waited += 10;
		if (waited >= timeout)
			break;
	}

	drm_warn(drm, "Wait DSI IRQ(0x%08x) Timeout\n", irq_flag);

	mtk_dsi_dump_state(dsi);

	mtk_dsi_enable(dsi);
	mtk_dsi_reset_engine(dsi);

	return 0;
}

static irqreturn_t mtk_dsi_irq(int irq, void *dev_id)
{
	struct mtk_dsi *dsi = dev_id;
	u32 status, tmp = 0;
	u32 flag = LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG | VM_DONE_INT_FLAG;
	unsigned int i;

	dsi->irq_count++;
	/*
	 * Read every event bit, not just the ones we wait on: with the vendor's
	 * wider enable set an unhandled bit would keep a level-triggered line
	 * asserted and the interrupt would storm. Wake on our own flags only.
	 */
	status = readl(dsi->regs + DSI_INTSTA) & DSI_INT_STATUS_MASK;

	if (status) {
		/*
		 * Acknowledge the read until the engine is idle again. This used to
		 * be an unbounded `do { } while (tmp & DSI_BUSY)`, which hangs the
		 * whole machine in interrupt context when the engine never goes
		 * idle: trial 4 (poco-m5s/evidence/disp-trial4/pstore-console.txt)
		 * died there with DSI_INTSTA 0x80001790, BUSY still set, and no
		 * oops or lockup report before the hardware watchdog. Bound it and
		 * say so instead.
		 */
		for (i = 0; i < 1000; i++) {
			mtk_dsi_mask(dsi, DSI_RACK, RACK, RACK);
			tmp = readl(dsi->regs + DSI_INTSTA);
			if (!(tmp & DSI_BUSY))
				break;
			udelay(4);
		}

		if (tmp & DSI_BUSY)
			dev_warn_ratelimited(dsi->host.dev,
					     "dsi engine still busy after rack, INTSTA 0x%08x\n",
					     tmp);

		mtk_dsi_mask(dsi, DSI_INTSTA, status, 0);
		mtk_dsi_irq_data_set(dsi, status & flag);
		wake_up_interruptible(&dsi->irq_wait_queue);
	}

	return IRQ_HANDLED;
}

static s32 mtk_dsi_switch_to_cmd_mode(struct mtk_dsi *dsi, u8 irq_flag, u32 t)
{
	struct drm_device *drm = dsi->bridge.dev;
	u32 status;
	int ret;

	mtk_dsi_irq_data_clear(dsi, irq_flag);
	mtk_dsi_stop(dsi);
	mtk_dsi_set_cmd_mode(dsi);

	/*
	 * Leaving video mode is not enough on MT6785, and neither is waiting for BUSY:
	 * trial 18 varies only the pause after the mode write on the working hand
	 * sequence - 20 ms and more read the panel, 10 ms and less loses every packet,
	 * and in the losing case INTSTA reads 0x790, i.e. FRAME_DONE (4) |
	 * TE_TIMEOUT (7) | VM_VBP_STR (8) | VM_VACT_STR (9) | VM_VFP_STR (10)
	 * (ddp_reg_dsi.h:102-120) with BUSY *clear*. The engine is still sending the
	 * frame it was on when MODE_CTRL went to 0 and drops commands written meanwhile,
	 * so the wait is for that frame's events to drain - the end of the frame is
	 * observable, nothing sleeps a fixed time. Two frames at 60 Hz is the bound.
	 */
	if (dsi->driver_data->poll_completion) {
		ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
					 !(status & (MT6785_FRAME_DRAIN | DSI_BUSY)),
					 100, 2 * 16700);
		if (ret) {
			drm_err(drm, "the video frame did not finish: INTSTA 0x%08x\n",
				status);
			mtk_dsi_dump_state(dsi);
			mtk_dsi_reset_engine(dsi);
			return -ETIME;
		}

		mtk_dsi_mask(dsi, DSI_INTSTA, MT6785_FRAME_DRAIN, 0);

		return 0;
	}

	if (!mtk_dsi_wait_for_irq_done(dsi, irq_flag, t)) {
		drm_err(drm, "failed to switch cmd mode\n");
		return -ETIME;
	} else {
		return 0;
	}
}

static void mtk_dsi_lane_ready(struct mtk_dsi *dsi)
{
	if (!dsi->lanes_ready) {
		dsi->lanes_ready = true;
		mtk_dsi_rxtx_control(dsi);
		usleep_range(30, 100);
		mtk_dsi_reset_dphy(dsi);
		mtk_dsi_clk_ulp_mode_leave(dsi);
		mtk_dsi_lane0_ulp_mode_leave(dsi);
		mtk_dsi_clk_hs_mode(dsi, 0);
		usleep_range(1000, 3000);
		/* The reaction time after pulling up the mipi signal for dsi_rx */
	}
}

static int mtk_dsi_poweron(struct mtk_dsi *dsi)
{
	struct device *dev = dsi->host.dev;
	int ret;
	u32 bit_per_pixel;

	if (++dsi->refcount != 1)
		return 0;

	ret = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (ret < 0) {
		dev_err(dev, "Unknown MIPI DSI format %d\n", dsi->format);
		return ret;
	}
	bit_per_pixel = ret;

	dsi->data_rate = DIV_ROUND_UP_ULL(dsi->vm.pixelclock * bit_per_pixel,
					  dsi->lanes);

	ret = clk_set_rate(dsi->hs_clk, dsi->data_rate);
	if (ret < 0) {
		dev_err(dev, "Failed to set data rate: %d\n", ret);
		goto err_refcount;
	}

	phy_power_on(dsi->phy);

	ret = clk_prepare_enable(dsi->engine_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable engine clock: %d\n", ret);
		goto err_phy_power_off;
	}

	ret = clk_prepare_enable(dsi->digital_clk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable digital clock: %d\n", ret);
		goto err_disable_engine_clk;
	}

	mtk_dsi_enable(dsi);

	if (dsi->driver_data->has_shadow_ctl)
		writel(FORCE_COMMIT | BYPASS_SHADOW, dsi->regs + dsi->driver_data->reg_shadow_dbg_off);

	mtk_dsi_reset_engine(dsi);
	mtk_dsi_phy_timconfig(dsi);

	mtk_dsi_ps_control(dsi, true);
	mtk_dsi_config_vdo_timing(dsi);
	mtk_dsi_set_interrupt_enable(dsi);

	return 0;
err_disable_engine_clk:
	clk_disable_unprepare(dsi->engine_clk);
err_phy_power_off:
	phy_power_off(dsi->phy);
err_refcount:
	dsi->refcount--;
	return ret;
}

static void mtk_dsi_poweroff(struct mtk_dsi *dsi)
{
	if (WARN_ON(dsi->refcount == 0))
		return;

	if (--dsi->refcount != 0)
		return;

	/*
	 * mtk_dsi_stop() and mtk_dsi_start() is asymmetric, since
	 * mtk_dsi_stop() should be called after mtk_crtc_atomic_disable(),
	 * which needs irq for vblank, and mtk_dsi_stop() will disable irq.
	 * mtk_dsi_start() needs to be called in mtk_output_dsi_enable(),
	 * after dsi is fully set.
	 */
	mtk_dsi_stop(dsi);

	mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
	mtk_dsi_reset_engine(dsi);
	mtk_dsi_lane0_ulp_mode_enter(dsi);
	mtk_dsi_clk_ulp_mode_enter(dsi);
	/* set the lane number as 0 to pull down mipi */
	writel(0, dsi->regs + DSI_TXRX_CTRL);

	mtk_dsi_disable(dsi);

	clk_disable_unprepare(dsi->engine_clk);
	clk_disable_unprepare(dsi->digital_clk);

	phy_power_off(dsi->phy);

	dsi->lanes_ready = false;
}

static void mtk_output_dsi_enable(struct mtk_dsi *dsi)
{
	if (dsi->enabled)
		return;

	mtk_dsi_set_mode(dsi);
	mtk_dsi_start(dsi);

	dsi->enabled = true;
}

static void mtk_output_dsi_disable(struct mtk_dsi *dsi)
{
	if (!dsi->enabled)
		return;

	dsi->enabled = false;
}

static int mtk_dsi_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	/* Attach the panel or bridge to the dsi bridge */
	return drm_bridge_attach(encoder, dsi->next_bridge,
				 &dsi->bridge, flags);
}

static void mtk_dsi_bridge_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	drm_display_mode_to_videomode(adjusted, &dsi->vm);
}

static void mtk_dsi_bridge_atomic_disable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	guard(mutex)(&dsi->lock);
	mtk_output_dsi_disable(dsi);
}

static void mtk_dsi_bridge_atomic_enable(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	guard(mutex)(&dsi->lock);

	if (dsi->refcount == 0)
		return;

	mtk_output_dsi_enable(dsi);
}

static void mtk_dsi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	struct drm_device *drm = bridge->dev;
	int ret;

	guard(mutex)(&dsi->lock);

	ret = mtk_dsi_poweron(dsi);
	if (ret < 0)
		drm_err(drm, "failed to power on dsi\n");

	mtk_dsi_lane_ready(dsi);
	mtk_dsi_clk_hs_mode(dsi, 1);
}

static void mtk_dsi_bridge_atomic_post_disable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);

	guard(mutex)(&dsi->lock);
	mtk_dsi_poweroff(dsi);
}

static enum drm_mode_status
mtk_dsi_bridge_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	struct mtk_dsi *dsi = bridge_to_dsi(bridge);
	int bpp;

	bpp = mipi_dsi_pixel_format_to_bpp(dsi->format);
	if (bpp < 0)
		return MODE_ERROR;

	if (mode->clock * bpp / dsi->lanes > 1500000)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static const struct drm_bridge_funcs mtk_dsi_bridge_funcs = {
	.attach = mtk_dsi_bridge_attach,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_disable = mtk_dsi_bridge_atomic_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_enable = mtk_dsi_bridge_atomic_enable,
	.atomic_pre_enable = mtk_dsi_bridge_atomic_pre_enable,
	.atomic_post_disable = mtk_dsi_bridge_atomic_post_disable,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.mode_valid = mtk_dsi_bridge_mode_valid,
	.mode_set = mtk_dsi_bridge_mode_set,
};

void mtk_dsi_ddp_start(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	guard(mutex)(&dsi->lock);
	mtk_dsi_poweron(dsi);
}

void mtk_dsi_ddp_stop(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	guard(mutex)(&dsi->lock);
	mtk_dsi_poweroff(dsi);
}

static int mtk_dsi_encoder_init(struct drm_device *drm, struct mtk_dsi *dsi)
{
	int ret;

	ret = drm_simple_encoder_init(drm, &dsi->encoder,
				      DRM_MODE_ENCODER_DSI);
	if (ret) {
		drm_err(drm, "Failed to encoder init to drm\n");
		return ret;
	}

	ret = mtk_find_possible_crtcs(drm, dsi->host.dev);
	if (ret < 0)
		goto err_cleanup_encoder;
	dsi->encoder.possible_crtcs = ret;

	ret = drm_bridge_attach(&dsi->encoder, &dsi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		goto err_cleanup_encoder;

	dsi->connector = drm_bridge_connector_init(drm, &dsi->encoder);
	if (IS_ERR(dsi->connector)) {
		drm_err(drm, "Unable to create bridge connector\n");
		ret = PTR_ERR(dsi->connector);
		goto err_cleanup_encoder;
	}

	return 0;

err_cleanup_encoder:
	drm_encoder_cleanup(&dsi->encoder);
	return ret;
}

unsigned int mtk_dsi_encoder_index(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);
	unsigned int encoder_index = drm_encoder_index(&dsi->encoder);

	dev_dbg(dev, "encoder index:%d\n", encoder_index);
	return encoder_index;
}

static int mtk_dsi_bind(struct device *dev, struct device *master, void *data)
{
	int ret;
	struct drm_device *drm = data;
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	ret = mtk_dsi_encoder_init(drm, dsi);
	if (ret)
		return ret;

	return device_reset_optional(dev);
}

static void mtk_dsi_unbind(struct device *dev, struct device *master,
			   void *data)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	drm_encoder_cleanup(&dsi->encoder);
}

static const struct component_ops mtk_dsi_component_ops = {
	.bind = mtk_dsi_bind,
	.unbind = mtk_dsi_unbind,
};

static int mtk_dsi_host_attach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct device *dev = host->dev;
	struct drm_device *drm = dsi->bridge.dev;
	int ret;

	dsi->lanes = device->lanes;
	dsi->format = device->format;
	dsi->mode_flags = device->mode_flags;
	if (dsi->keep_boot_video)
		return device->channel ? -EINVAL : 0;

	dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 1, 0);
	if (IS_ERR(dsi->next_bridge)) {
		ret = PTR_ERR(dsi->next_bridge);
		if (ret == -EPROBE_DEFER)
			return ret;

		/* Old devicetree has only one endpoint */
		dsi->next_bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
		if (IS_ERR(dsi->next_bridge))
			return PTR_ERR(dsi->next_bridge);
	}

	drm_bridge_add(&dsi->bridge);

	ret = component_add(host->dev, &mtk_dsi_component_ops);
	if (ret) {
		drm_err(drm, "failed to add dsi_host component: %d\n", ret);
		drm_bridge_remove(&dsi->bridge);
		return ret;
	}

	return 0;
}

static int mtk_dsi_host_detach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mtk_dsi *dsi = host_to_dsi(host);

	if (dsi->keep_boot_video)
		return 0;

	component_del(host->dev, &mtk_dsi_component_ops);
	drm_bridge_remove(&dsi->bridge);
	return 0;
}

static void mtk_dsi_wait_for_idle(struct mtk_dsi *dsi)
{
	int ret;
	u32 val;
	struct drm_device *drm = dsi->bridge.dev;

	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, val, !(val & DSI_BUSY),
				 4, 2000000);
	if (ret) {
		drm_warn(drm, "polling dsi wait not busy timeout!\n");

		mtk_dsi_enable(dsi);
		mtk_dsi_reset_engine(dsi);
	}
}

static u32 mtk_dsi_recv_cnt(u8 type, u8 *read_data)
{
	switch (type) {
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
		return 1;
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		return 2;
	case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		return read_data[1] + read_data[2] * 16;
	case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
		DRM_INFO("type is 0x02, try again\n");
		break;
	default:
		DRM_INFO("type(0x%x) not recognized\n", type);
		break;
	}

	return 0;
}

static void mtk_dsi_cmdq(struct mtk_dsi *dsi, const struct mipi_dsi_msg *msg)
{
	const char *tx_buf = msg->tx_buf;
	u8 config, cmdq_size, cmdq_off, type = msg->type;
	u32 reg_val, cmdq_mask, i;
	u32 reg_cmdq_off = dsi->driver_data->reg_cmdq_off;

	if (MTK_DSI_HOST_IS_READ(type))
		config = BTA;
	else
		config = (msg->tx_len > 2) ? LONG_PACKET : SHORT_PACKET;

	if (!(msg->flags & MIPI_DSI_MSG_USE_LPM))
		config |= HSTX;

	if (msg->tx_len > 2) {
		cmdq_size = 1 + (msg->tx_len + 3) / 4;
		cmdq_off = 4;
		cmdq_mask = CONFIG | DATA_ID | DATA_0 | DATA_1;
		reg_val = (msg->tx_len << 16) | (type << 8) | config;
	} else {
		cmdq_size = 1;
		cmdq_off = 2;
		cmdq_mask = CONFIG | DATA_ID;
		reg_val = (type << 8) | config;
	}

	for (i = 0; i < msg->tx_len; i++)
		mtk_dsi_mask(dsi, (reg_cmdq_off + cmdq_off + i) & (~0x3U),
			     (0xffUL << (((i + cmdq_off) & 3U) * 8U)),
			     tx_buf[i] << (((i + cmdq_off) & 3U) * 8U));

	mtk_dsi_mask(dsi, reg_cmdq_off, cmdq_mask, reg_val);
	mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE, cmdq_size);
	if (dsi->driver_data->cmdq_long_packet_ctl) {
		/* Disable setting cmdq_size automatically for long packets */
		mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE_SEL, CMDQ_SIZE_SEL);
	}
}

static ssize_t mtk_dsi_host_send_cmd(struct mtk_dsi *dsi,
				     const struct mipi_dsi_msg *msg, u8 flag)
{
	mtk_dsi_wait_for_idle(dsi);
	mtk_dsi_irq_data_clear(dsi, flag);
	/*
	 * Start from a clean status word and a known enable mask, the way the
	 * vendor does before every command (ddp_dsi.c, check_rdrdy_cmddone_irq():
	 * it re-enables RD_RDY and CMD_DONE when they read back as 0, and warns
	 * "Last DSI Read Why not clear irq???" when the status bits are still
	 * set). DSI_INTSTA is sticky and nothing in this driver cleared it since
	 * the loader left it, so a leftover bit could be read as this command's
	 * completion.
	 */
	mtk_dsi_mask(dsi, DSI_INTSTA, flag, 0);
	mtk_dsi_set_interrupt_enable(dsi);
	mtk_dsi_cmdq(dsi, msg);
	mtk_dsi_start(dsi);

	if (!mtk_dsi_wait_for_irq_done(dsi, flag, 2000))
		return -ETIME;
	else
		return 0;
}

/*
 * Send a write while the engine stays in video mode: the VM command engine
 * puts the packet into the vertical front porch (TS_VFP_EN, set with VM_CMD_EN
 * by mtk_dsi_set_vm_cmd() on the switch to video). This is how the MT6785
 * vendor driver sends every command in video mode (ddp_dsi.c DSI_set_cmdq_V2()
 * -> DSI_send_vm_cmd(), DSI_EnableVM_CMD() polls INTSTA bit 5), and how the
 * phone's loader sets the brightness.
 *
 * It is needed, not only nicer: on MT6785 a long packet sent from the command
 * queue right before the switch back to video leaves the engine adding four
 * zero bytes to every long packet of the video stream (the pixel lines and the
 * HSA blanking packet), so the panel shows each line shifted by 4/3 pixel and
 * its colours rotated. Measured on the phone with the DSI packet checksum
 * (DSI 0x144 with CHKSUM_REC_EN): a black line checks as 3244 zero bytes
 * instead of 3240, a white one as 3240 x 0xff followed by four zeros. Any long
 * command-queue packet (2 to 8 bytes tried, LP or HS) does it, a short packet
 * sent after it undoes it, a DSI engine or D-PHY reset does not, and a VM
 * command does not cause it. Mainline's path stops the video, sends the
 * backlight's two-byte brightness as a long DCS write and restarts the video,
 * which is exactly that order.
 */
static bool mtk_dsi_vm_cmd_can_send(struct mtk_dsi *dsi,
				    const struct mipi_dsi_msg *msg)
{
	return dsi->driver_data->vm_cmd_writes &&
	       !MTK_DSI_HOST_IS_READ(msg->type) &&
	       msg->tx_len <= VM_CMD_MAX_PAYLOAD;
}

static ssize_t mtk_dsi_vm_cmd_send(struct mtk_dsi *dsi,
				   const struct mipi_dsi_msg *msg)
{
	const u8 *tx_buf = msg->tx_buf;
	u32 con = VM_CMD_EN | TS_VFP_EN | FIELD_PREP(VM_CMD_DATA_ID, msg->type);
	unsigned int w = 0, start = 0;
	size_t i, j;
	u32 val;
	int ret;

	if (mipi_dsi_packet_format_is_long(msg->type)) {
		con |= VM_CMD_LONG_PKT |
		       FIELD_PREP(VM_CMD_DATA_0, msg->tx_len & 0xff) |
		       FIELD_PREP(VM_CMD_DATA_1, msg->tx_len >> 8);
		for (i = 0; i < msg->tx_len; i += 4) {
			if (i - start >= mtk_dsi_vm_cmd_data[w].len)
				start += mtk_dsi_vm_cmd_data[w++].len;
			val = 0;
			for (j = 0; j < 4 && i + j < msg->tx_len; j++)
				val |= tx_buf[i + j] << (j * 8);
			writel(val, dsi->regs + mtk_dsi_vm_cmd_data[w].off + i - start);
		}
	} else {
		if (msg->tx_len > 0)
			con |= FIELD_PREP(VM_CMD_DATA_0, tx_buf[0]);
		if (msg->tx_len > 1)
			con |= FIELD_PREP(VM_CMD_DATA_1, tx_buf[1]);
	}

	writel(con, dsi->regs + dsi->driver_data->reg_vm_cmd_off);
	mtk_dsi_mask(dsi, DSI_INTSTA, VM_CMD_DONE_INT_FLAG, 0);
	mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, 0);
	mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, VM_CMD_START);

	/* sent in the next front porch; a frame is 16.7 ms at 60 Hz */
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, val,
				 val & VM_CMD_DONE_INT_FLAG, 100,
				 100 * USEC_PER_MSEC);

	mtk_dsi_mask(dsi, DSI_START, VM_CMD_START, 0);
	mtk_dsi_mask(dsi, DSI_INTSTA, VM_CMD_DONE_INT_FLAG, 0);

	if (ret) {
		dev_err(dsi->dev, "VM command 0x%02x not sent: %d\n", msg->type, ret);
		return ret;
	}

	return msg->tx_len;
}

/*
 * Read a panel register with the sequence measured to work on this phone
 * (poco-m5s/evidence/disp-trial9/dcsread.py, and the vendor's
 * DSI_dcs_read_lcm_reg_v2(), ddp_dsi.c:4487): the maximum-return-size packet on its
 * own with its own start, then the read with BTA in low power, then RD_RDY, the RX
 * registers, RACK and an idle engine.
 *
 * Two things of the vendor's three-entry queue (DSI_send_read_cmd(), ddp_dsi.c:4014)
 * are deliberately not used here: its first entry, a DCS 0x15 write of 0xB0 (the
 * manufacturer global-parameter offset register, which nothing proves for this
 * s6e8fc0 panel), and its HSTX config bit. Trial 17 shows why the queue as a whole
 * cannot be a starting point: with the three entries and HSTX the engine never ran at
 * all - INTSTA stayed 0x0 with DSI_START 0x1 and CMDQ_SIZE 3 - while the hand
 * sequence, one entry per start and no HSTX, reads the panel correctly on the same
 * kernel. So each step waits for a bit that measurment shows: the engine going idle
 * (BUSY clear) after the size packet, and RD_RDY for the read.
 */
static ssize_t mtk_dsi_read_lcm_reg(struct mtk_dsi *dsi,
				    const struct mipi_dsi_msg *msg)
{
	struct drm_device *drm = dsi->bridge.dev;
	u32 reg_cmdq_off = dsi->driver_data->reg_cmdq_off;
	u32 size = min_t(u32, msg->rx_len, 10);
	u8 read_data[16], cmd = *((u8 *)msg->tx_buf);
	void *src_addr;
	ssize_t recv_cnt;
	u32 status;
	int ret, i;

	if (!msg->rx_buf)
		return -EINVAL;

	/* nothing may be queued while the engine still works */
	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 !(status & DSI_BUSY), 100, 1000000);
	if (ret) {
		drm_err(drm, "engine busy before the read\n");
		return -ETIME;
	}

	mtk_dsi_irq_data_clear(dsi, LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG);

	/* 1. the maximum return size: its own packet, its own start */
	writel((0x37 << 8) | (size << 16), dsi->regs + reg_cmdq_off);
	mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE, 1);
	mtk_dsi_start(dsi);

	ret = readl_poll_timeout(dsi->regs + DSI_INTSTA, status,
				 !(status & DSI_BUSY), 100, 300000);
	if (ret) {
		drm_err(drm, "engine still busy after the size packet\n");
		mtk_dsi_dump_state(dsi);
		mtk_dsi_reset_engine(dsi);
		return -ETIME;
	}

	/* 2. the read itself: BTA, low power, one entry, one start */
	mtk_dsi_irq_data_clear(dsi, LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG);
	writel((msg->type << 8) | (cmd << 16) | BTA, dsi->regs + reg_cmdq_off);
	mtk_dsi_mask(dsi, DSI_CMDQ_SIZE, CMDQ_SIZE, 1);
	mtk_dsi_start(dsi);

	/*
	 * The read-ready comes from the interrupt and only from it: mtk_dsi_irq()
	 * acknowledges the read (RACK), clears the status word and wakes this queue,
	 * so there is exactly one owner of DSI_INTSTA and this path must not poll
	 * the flag the handler has already cleared. Trial 22 measured the race in
	 * its DIAG trace: RD_RDY set (INTSTA 0x80000001), then "R 0x084 = 0,
	 * W 0x084 = 1, R 0x00c, W 0x00c" - the handler's ack - and then 346 polls of
	 * a register that no longer carried the flag, so the RX data was never read.
	 */
	ret = wait_event_interruptible_timeout(dsi->irq_wait_queue,
					       dsi->irq_data & LPRX_RD_RDY_INT_FLAG,
					       msecs_to_jiffies(300));
	mtk_dsi_irq_data_clear(dsi, LPRX_RD_RDY_INT_FLAG | CMD_DONE_INT_FLAG);
	if (ret <= 0) {
		drm_err(drm, "no read-ready from the panel\n");
		mtk_dsi_dump_state(dsi);
		mtk_dsi_reset_engine(dsi);
		return -ETIME;
	}

	/* the handler stopped the engine and acknowledged before waking us */
	for (i = 0; i < 16; i++)
		read_data[i] = readb(dsi->regs + DSI_RX_DATA0 + i);

	recv_cnt = mtk_dsi_recv_cnt(read_data[0], read_data);

	if (recv_cnt > 2)
		src_addr = &read_data[4];
	else
		src_addr = &read_data[1];

	recv_cnt = min_t(ssize_t, recv_cnt, 10);
	recv_cnt = min_t(ssize_t, recv_cnt, msg->rx_len);
	if (recv_cnt > 0)
		memcpy(msg->rx_buf, src_addr, recv_cnt);

	return recv_cnt;
}

static ssize_t mtk_dsi_host_transfer_locked(struct mipi_dsi_host *host,
					    const struct mipi_dsi_msg *msg)
{
	struct mtk_dsi *dsi = host_to_dsi(host);
	struct drm_device *drm = dsi->bridge.dev;
	ssize_t recv_cnt;
	u8 read_data[16];
	void *src_addr;
	u8 irq_flag = CMD_DONE_INT_FLAG;
	u32 dsi_mode;
	int ret, i;

	dsi_mode = readl(dsi->regs + DSI_MODE_CTRL);
	if (dsi->keep_boot_video) {
		u32 start = readl(dsi->regs + DSI_START);
		u32 ctrl = readl(dsi->regs + DSI_CON_CTRL);

		/* MT6785 ddp_reg_dsi.h reserves COM_CTRL[1] (DSI_EN on
		 * other hosts), and DSI_START[0] is a command trigger rather
		 * than a persistent video-running flag. Never switch modes on
		 * the firmware pipeline; issue bounded VM commands while video
		 * mode is selected and neither reset is asserted.
		 */
		if (!(dsi_mode & MODE) || (ctrl & (DSI_RESET | DPHY_RESET)) ||
		    !mtk_dsi_vm_cmd_can_send(dsi, msg)) {
			dev_warn_ratelimited(dsi->dev,
				"boot DSI rejected mode=%#x start=%#x ctrl=%#x type=%#x len=%zu\n",
				dsi_mode, start, ctrl, msg->type, msg->tx_len);
			return -EOPNOTSUPP;
		}
	}

	if ((dsi_mode & MODE) && mtk_dsi_vm_cmd_can_send(dsi, msg))
		return mtk_dsi_vm_cmd_send(dsi, msg);

	if (dsi_mode & MODE) {
		mtk_dsi_stop(dsi);
		ret = mtk_dsi_switch_to_cmd_mode(dsi, VM_DONE_INT_FLAG, 500);
		if (ret)
			goto restore_dsi_mode;
	}

	/*
	 * The MT6785 read has its own sequence (see mtk_dsi_read_lcm_reg): the size
	 * packet, then the read with BTA, each with its own start.
	 */
	if (MTK_DSI_HOST_IS_READ(msg->type) && dsi->driver_data->poll_completion) {
		ssize_t cnt = mtk_dsi_read_lcm_reg(dsi, msg);

		ret = (cnt < 0) ? (int)cnt : 0;
		recv_cnt = cnt;
		goto restore_dsi_mode;
	}

	if (MTK_DSI_HOST_IS_READ(msg->type))
		irq_flag |= LPRX_RD_RDY_INT_FLAG;

	mtk_dsi_lane_ready(dsi);

	ret = mtk_dsi_host_send_cmd(dsi, msg, irq_flag);
	if (ret)
		goto restore_dsi_mode;

	if (!MTK_DSI_HOST_IS_READ(msg->type)) {
		recv_cnt = 0;
		goto restore_dsi_mode;
	}

	if (!msg->rx_buf) {
		drm_err(drm, "dsi receive buffer size may be NULL\n");
		ret = -EINVAL;
		goto restore_dsi_mode;
	}

	for (i = 0; i < 16; i++)
		*(read_data + i) = readb(dsi->regs + DSI_RX_DATA0 + i);

	recv_cnt = mtk_dsi_recv_cnt(read_data[0], read_data);

	if (recv_cnt > 2)
		src_addr = &read_data[4];
	else
		src_addr = &read_data[1];

	if (recv_cnt > 10)
		recv_cnt = 10;

	if (recv_cnt > msg->rx_len)
		recv_cnt = msg->rx_len;

	if (recv_cnt)
		memcpy(msg->rx_buf, src_addr, recv_cnt);

	drm_info(drm, "dsi get %zd byte data from the panel address(0x%x)\n",
		 recv_cnt, *((u8 *)(msg->tx_buf)));

restore_dsi_mode:
	if (dsi_mode & MODE) {
		mtk_dsi_set_mode(dsi);
		mtk_dsi_start(dsi);
	}

	return ret < 0 ? ret : recv_cnt;
}

static ssize_t mtk_dsi_host_transfer(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct mtk_dsi *dsi = host_to_dsi(host);

	guard(mutex)(&dsi->lock);

	return mtk_dsi_host_transfer_locked(host, msg);
}

static const struct mipi_dsi_host_ops mtk_dsi_ops = {
	.attach = mtk_dsi_host_attach,
	.detach = mtk_dsi_host_detach,
	.transfer = mtk_dsi_host_transfer,
};

static void mtk_dsi_put_smi_common(void *data)
{
	struct platform_device *smi_pdev = data;

	pm_runtime_put_sync(&smi_pdev->dev);
	put_device(&smi_pdev->dev);
}

static int mtk_dsi_probe(struct platform_device *pdev)
{
	struct mtk_dsi *dsi;
	struct device *dev = &pdev->dev;
	int irq_num;
	int ret;

	dsi = devm_drm_bridge_alloc(dev, struct mtk_dsi, bridge,
				    &mtk_dsi_bridge_funcs);
	if (IS_ERR(dsi))
		return PTR_ERR(dsi);

	dsi->dev = dev;
	dsi->driver_data = of_device_get_match_data(dev);
	/*
	 * LK keeps scanning out the simple framebuffer. Only the video-mode
	 * packet engine is available to the panel, with polled completion.
	 * Leave the D-PHY, IRQ and componentised DRM path alone.
	 */
	if (dsi->driver_data->vm_cmd_writes &&
	    of_property_read_bool(dev->of_node, "mediatek,keep-boot-video")) {
		struct device_node *smi_node;

		smi_node = of_find_compatible_node(NULL, NULL,
						   "mediatek,mt6785-smi-common");
		if (smi_node && of_device_is_available(smi_node)) {
			struct platform_device *smi_pdev;

			smi_pdev = of_find_device_by_node(smi_node);
			of_node_put(smi_node);
			if (!smi_pdev)
				return -EPROBE_DEFER;
			if (!platform_get_drvdata(smi_pdev)) {
				put_device(&smi_pdev->dev);
				return -EPROBE_DEFER;
			}
			ret = pm_runtime_resume_and_get(&smi_pdev->dev);
			if (ret < 0) {
				put_device(&smi_pdev->dev);
				return dev_err_probe(dev, ret,
						     "failed to resume smi-common\n");
			}
			ret = devm_add_action_or_reset(dev,
						       mtk_dsi_put_smi_common,
						       smi_pdev);
			if (ret)
				return ret;
		} else {
			of_node_put(smi_node);
		}

		dsi->keep_boot_video = true;
		dsi->engine_clk = devm_clk_get_enabled(dev, "engine");
		if (IS_ERR(dsi->engine_clk))
			return dev_err_probe(dev, PTR_ERR(dsi->engine_clk), "engine clock\n");
		dsi->digital_clk = devm_clk_get_enabled(dev, "digital");
		if (IS_ERR(dsi->digital_clk))
			return dev_err_probe(dev, PTR_ERR(dsi->digital_clk), "digital clock\n");
		dsi->regs = devm_platform_ioremap_resource(pdev, 0);
		if (IS_ERR(dsi->regs))
			return PTR_ERR(dsi->regs);
		ret = devm_mutex_init(dev, &dsi->lock);
		if (ret)
			return ret;
		dsi->host.ops = &mtk_dsi_ops;
		dsi->host.dev = dev;
		platform_set_drvdata(pdev, dsi);
		return mipi_dsi_host_register(&dsi->host);
	}

	dsi->engine_clk = devm_clk_get(dev, "engine");
	if (IS_ERR(dsi->engine_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->engine_clk),
				     "Failed to get engine clock\n");


	dsi->digital_clk = devm_clk_get(dev, "digital");
	if (IS_ERR(dsi->digital_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->digital_clk),
				     "Failed to get digital clock\n");

	dsi->hs_clk = devm_clk_get(dev, "hs");
	if (IS_ERR(dsi->hs_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->hs_clk), "Failed to get hs clock\n");

	dsi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsi->regs))
		return dev_err_probe(dev, PTR_ERR(dsi->regs), "Failed to ioremap memory\n");

	dsi->phy = devm_phy_get(dev, "dphy");
	if (IS_ERR(dsi->phy))
		return dev_err_probe(dev, PTR_ERR(dsi->phy), "Failed to get MIPI-DPHY\n");

	irq_num = platform_get_irq(pdev, 0);
	if (irq_num < 0)
		return irq_num;

	dsi->host.ops = &mtk_dsi_ops;
	dsi->host.dev = dev;

	init_waitqueue_head(&dsi->irq_wait_queue);

	ret = devm_mutex_init(dev, &dsi->lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dsi);

	ret = mipi_dsi_host_register(&dsi->host);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to register DSI host\n");

	writel(0, dsi->regs + DSI_INTSTA);
	ret = devm_request_irq(&pdev->dev, irq_num, mtk_dsi_irq,
			       IRQF_TRIGGER_NONE, dev_name(&pdev->dev), dsi);
	if (ret) {
		mipi_dsi_host_unregister(&dsi->host);
		return dev_err_probe(&pdev->dev, ret, "Failed to request DSI irq\n");
	}


	dsi->bridge.of_node = dev->of_node;
	dsi->bridge.type = DRM_MODE_CONNECTOR_DSI;

	return 0;
}

static void mtk_dsi_remove(struct platform_device *pdev)
{
	struct mtk_dsi *dsi = platform_get_drvdata(pdev);

	if (!dsi->keep_boot_video)
		mtk_output_dsi_disable(dsi);
	mipi_dsi_host_unregister(&dsi->host);
}

static const struct mtk_dsi_driver_data mt8173_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt2701_dsi_driver_data = {
	.reg_cmdq_off = 0x180,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190
};

static const struct mtk_dsi_driver_data mt8183_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

/*
 * MT6785 has the MT8183 register layout - command queue at 0x200, VM command at
 * 0x130, shadow control at 0x190, all confirmed in the vendor's mt6785 ddp_reg_dsi.h
 * - but it also needs DSI_MEM_CONTI on every lane configuration, which the MT8183
 * path never writes. Without it the host does not walk its memory while sending
 * a command from the command queue, so a DCS write never completes: trial 2
 * timed out on CMD_DONE for EXIT_SLEEP_MODE with DSI_MEM_CONTI (0x090) reading 0
 * while the working loader state has 0x3c
 * (poco-m5s/evidence/disp-trial2/dsi-mipitx-regs{-loader,}.txt).
 */
static const struct mtk_dsi_driver_data mt6785_dsi_driver_data = {
	.reg_cmdq_off = 0x200,
	.reg_vm_cmd_off = 0x130,
	.reg_shadow_dbg_off = 0x190,
	/*
	 * No shadow control, because the vendor only touches it under
	 * DISP_OPT_SHADOW_REGISTER and this phone runs with that off: its
	 * _ddp_dsi_start() writes DSI_SHADOW_DEBUG only inside that option
	 * (ddp_dsi.c:6321-6346), and the loader's working state reads
	 * 0x190 = 0x00000000 (poco-m5s/evidence/disp-trial8/regs-loader.txt).
	 *
	 * Mainline writes FORCE_COMMIT | BYPASS_SHADOW there for every SoC whose
	 * data says has_shadow_ctl, which is mt8183 and later; for mt6785 that
	 * bypasses the DSI's shadow registers, so a timing register write takes
	 * effect the moment it lands instead of at a frame boundary.
	 */
	.has_shadow_ctl = false,
	.has_size_ctl = true,
	.needs_mem_conti = true,
	.has_hstx_cklp_auto = true,
	.vm_cmd_writes = true,
	.poll_completion = true,
};

static const struct mtk_dsi_driver_data mt8186_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
};

static const struct mtk_dsi_driver_data mt8188_dsi_driver_data = {
	.reg_cmdq_off = 0xd00,
	.reg_vm_cmd_off = 0x200,
	.reg_shadow_dbg_off = 0xc00,
	.has_shadow_ctl = true,
	.has_size_ctl = true,
	.cmdq_long_packet_ctl = true,
	.support_per_frame_lp = true,
};

static const struct of_device_id mtk_dsi_of_match[] = {
	{ .compatible = "mediatek,mt2701-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt8167-dsi", .data = &mt2701_dsi_driver_data },
	{ .compatible = "mediatek,mt8173-dsi", .data = &mt8173_dsi_driver_data },
	{ .compatible = "mediatek,mt6785-dsi", .data = &mt6785_dsi_driver_data },
	{ .compatible = "mediatek,mt8183-dsi", .data = &mt8183_dsi_driver_data },
	{ .compatible = "mediatek,mt8186-dsi", .data = &mt8186_dsi_driver_data },
	{ .compatible = "mediatek,mt8188-dsi", .data = &mt8188_dsi_driver_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dsi_of_match);

struct platform_driver mtk_dsi_driver = {
	.probe = mtk_dsi_probe,
	.remove = mtk_dsi_remove,
	.driver = {
		.name = "mtk-dsi",
		.of_match_table = mtk_dsi_of_match,
	},
};
