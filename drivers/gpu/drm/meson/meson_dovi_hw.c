// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic G12A/G12B Dolby Vision Core 1A / Core 2A / Core 3 hardware
 * programming and lifecycle management for drm/meson.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "meson_dovi.h"
#include "meson_drv.h"
#include "meson_encoder_hdmi.h"
#include "meson_registers.h"

static inline u32 dovi_rd(struct meson_drm *priv, u32 reg)
{
	return readl_relaxed(priv->io_base + _REG(reg));
}

static inline void dovi_wr(struct meson_drm *priv, u32 reg, u32 val)
{
	writel_relaxed(val, priv->io_base + _REG(reg));
}

static s32 dovi_scale_q12(s16 val, u32 scale)
{
	if (scale > 12u) {
		u32 sh = scale - 12u;
		s32 rnd = 1 << (sh - 1u);

		return ((s32)val + rnd) >> sh;
	}
	if (scale < 12u)
		return (s32)val << (12u - scale);
	return (s32)val;
}

static void dovi_save_and_enter_vpp(struct meson_drm *priv,
				    struct meson_dovi_ctx *ctx)
{
	if (!ctx->vpp_saved) {
		ctx->saved_dolby_ctrl = dovi_rd(priv, VPP_DOLBY_CTRL);
		ctx->saved_clip_misc0 = dovi_rd(priv, VPP_CLIP_MISC0);
		ctx->saved_clip_misc1 = dovi_rd(priv, VPP_CLIP_MISC1);
		ctx->saved_vd1_hdr2_ctrl = dovi_rd(priv, VD1_HDR2_CTRL);
		ctx->saved_vd2_hdr2_ctrl = dovi_rd(priv, VD2_HDR2_CTRL);
		ctx->saved_osd1_hdr2_ctrl = dovi_rd(priv, OSD1_HDR2_CTRL);
		ctx->saved_osd1_mtx_en = dovi_rd(priv, VPP_WRAP_OSD1_MATRIX_EN_CTRL);
		ctx->saved_post_blend_dummy = dovi_rd(priv, VPP_POST_BLEND_BLEND_DUMMY_DATA);
		ctx->saved_vpp_dummy1 = dovi_rd(priv, VPP_DUMMY_DATA1);
		ctx->saved_vadj_ctrl = dovi_rd(priv, VPP_VADJ_CTRL);
		ctx->saved_vadj1_misc = dovi_rd(priv, VPP_VADJ1_MISC);
		ctx->saved_gainoff_ctrl0 = dovi_rd(priv, VPP_GAINOFF_CTRL0);
		ctx->saved_matrix_ctrl = dovi_rd(priv, VPP_MATRIX_CTRL);
		ctx->saved_matrix_clip = dovi_rd(priv, VPP_MATRIX_CLIP);
		ctx->vpp_saved = true;
	}

	/* Feed raw sRGB from OSD1 into Core 2A, set G12B IPT neutral black */
	dovi_wr(priv, VPP_WRAP_OSD1_MATRIX_EN_CTRL, 0);
	dovi_wr(priv, VPP_POST_BLEND_BLEND_DUMMY_DATA, 0x00008080u);
	dovi_wr(priv, VPP_DUMMY_DATA1, 0x00080200u);
	dovi_wr(priv, VPP_VADJ_CTRL, 0);
	dovi_wr(priv, VPP_VADJ1_MISC, 0);
	dovi_wr(priv, VPP_GAINOFF_CTRL0, 0);

	/*
	 * Put VD1/VD2/OSD1 HDR2 blocks in REG_ONLY_MAT bypass (0x0001c040,
	 * matching vendor hdr_vd1_off/hdr_osd_off) so U-Boot sub-enables do
	 * not corrupt 12-bit IPT.
	 */
	dovi_wr(priv, VD1_HDR2_CTRL, 0x0001c040u);
	dovi_wr(priv, VD1_HDR2_MATRIXI_EN_CTRL, 0);
	dovi_wr(priv, VD1_HDR2_MATRIXO_EN_CTRL, 0);
	dovi_wr(priv, VD2_HDR2_CTRL, 0x0001c040u);
	dovi_wr(priv, VD2_HDR2_MATRIXI_EN_CTRL, 0);
	dovi_wr(priv, VD2_HDR2_MATRIXO_EN_CTRL, 0);
	dovi_wr(priv, OSD1_HDR2_CTRL, 0x0001c040u);
	dovi_wr(priv, OSD1_HDR2_MATRIXI_EN_CTRL, 0);
	dovi_wr(priv, OSD1_HDR2_MATRIXO_EN_CTRL, 0);
}

static void dovi_setup_vpp_post_matrix(struct meson_drm *priv,
				       const struct meson_dovi_dm_reg3 *dm3)
{
	u32 scale = (dm3->rgb2yuv_coeff_reg5 >> 16) & 0x0fu;
	s16 raw[9];
	s32 v[9];
	s32 c00, c01, c02, c10, c11, c12, c20, c21, c22;
	u32 clip, off0;
	int i;

	raw[0] = (s16)(dm3->rgb2yuv_coeff_reg1 & 0xffffu);
	raw[1] = (s16)(dm3->rgb2yuv_coeff_reg1 >> 16);
	raw[2] = (s16)(dm3->rgb2yuv_coeff_reg2 & 0xffffu);
	raw[3] = (s16)(dm3->rgb2yuv_coeff_reg2 >> 16);
	raw[4] = (s16)(dm3->rgb2yuv_coeff_reg3 & 0xffffu);
	raw[5] = (s16)(dm3->rgb2yuv_coeff_reg3 >> 16);
	raw[6] = (s16)(dm3->rgb2yuv_coeff_reg4 & 0xffffu);
	raw[7] = (s16)(dm3->rgb2yuv_coeff_reg4 >> 16);
	raw[8] = (s16)(dm3->rgb2yuv_coeff_reg5 & 0xffffu);

	for (i = 0; i < 9; i++)
		v[i] = dovi_scale_q12(raw[i], scale);

	/* Core 3 LLDV diag bus outputs (G, B, R) on VPP (ch0, ch1, ch2) */
	c00 = v[1];
	c01 = v[2];
	c02 = ((c00 + c01 + v[0]) & ~1) - c00 - c01;
	c10 = v[4];
	c11 = v[5];
	c12 = -c10 - c11;
	c20 = v[7];
	c21 = v[8];
	c22 = -c20 - c21;

	/* Select POST matrix bank (bits [10:8] = 0) before writing coeffs */
	dovi_wr(priv, VPP_MATRIX_CTRL, 0);

	dovi_wr(priv, VPP_MATRIX_PRE_OFFSET0_1, 0);
	dovi_wr(priv, VPP_MATRIX_PRE_OFFSET2, 0);
	dovi_wr(priv, VPP_MATRIX_COEF00_01,
		(((u32)c00 & 0x1fffu) << 16) | ((u32)c01 & 0x1fffu));
	dovi_wr(priv, VPP_MATRIX_COEF02_10,
		(((u32)c02 & 0x1fffu) << 16) | ((u32)c10 & 0x1fffu));
	dovi_wr(priv, VPP_MATRIX_COEF11_12,
		(((u32)c11 & 0x1fffu) << 16) | ((u32)c12 & 0x1fffu));
	dovi_wr(priv, VPP_MATRIX_COEF20_21,
		(((u32)c20 & 0x1fffu) << 16) | ((u32)c21 & 0x1fffu));
	dovi_wr(priv, VPP_MATRIX_COEF22, (u32)c22 & 0x1fffu);

	off0 = (u32)((s32)dm3->rgb2yuv_off0 -
		     ((0x1000 - (c00 + c01 + c02)) >> 1)) & 0xfffu;
	dovi_wr(priv, VPP_MATRIX_OFFSET0_1, off0 << 16);
	dovi_wr(priv, VPP_MATRIX_OFFSET2, 0);

	/* Right-shift 12 (bits [7:5] = 2), clip mode 0 (bits [4:3] = 0) */
	clip = dovi_rd(priv, VPP_MATRIX_CLIP);
	dovi_wr(priv, VPP_MATRIX_CLIP, (clip & ~0xf8u) | (2u << 5));
	dovi_wr(priv, VPP_MATRIX_CTRL, BIT(0));
}

static void dovi_write_lut(struct meson_drm *priv, u32 dma_ctrl_reg,
			   u32 dma_port_reg, const struct meson_dovi_dm_lut *lut)
{
	const u32 *words = (const u32 *)lut;
	unsigned int i;

	/* Program 1,280 words (5 x 256) in 4-word reverse-endian groups */
	dovi_wr(priv, dma_ctrl_reg, 0x1401);
	for (i = 0; i < 256 * 5; i += 4) {
		dovi_wr(priv, dma_port_reg, words[i + 3]);
		dovi_wr(priv, dma_port_reg, words[i + 2]);
		dovi_wr(priv, dma_port_reg, words[i + 1]);
		dovi_wr(priv, dma_port_reg, words[i + 0]);
	}
}

static void dovi_commit_core1a(struct meson_drm *priv,
			       const struct meson_dovi_ctrl_output *st,
			       bool reset, bool load_lut)
{
	const u32 *dm_words = (const u32 *)&st->dm_reg1;
	const u32 *comp_words = (const u32 *)&st->comp_reg;
	u32 bl_w = st->bl_width ? st->bl_width : st->width;
	u32 bl_h = st->bl_height ? st->bl_height : st->height;
	u32 bypass_flag = 0, swap0;
	unsigned int i;

	if (reset) {
		/* Pulse G12A/G12B Core 1A soft reset (BIT(1)) via RMW */
		writel_bits_relaxed(BIT(1), BIT(1),
				    priv->io_base + _REG(VIU_SW_RESET));
		writel_bits_relaxed(BIT(1), 0,
				    priv->io_base + _REG(VIU_SW_RESET));
	}

	dovi_wr(priv, DOLBY_CORE1A_CLKGATE_CTRL, 0);
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL1,
		((bl_w + 0x80) << 16) | (bl_h + 0x40));
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL3, (0x08 << 16) | 0x08);
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL4, (0x08 << 16) | 0x10);
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL2, (bl_w << 16) | bl_h);
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL5, 0xa);
	dovi_wr(priv, DOLBY_CORE1A_REG_START + 4, 4);
	dovi_wr(priv, DOLBY_CORE1A_REG_START + 2, 1);

	if (!st->has_comp)
		bypass_flag |= BIT(0);
	if (st->core1_bypass_imap)
		bypass_flag |= BIT(1) | BIT(2);
	if (st->el_active && st->el_halfsize)
		bypass_flag |= BIT(3);

	/* Duplicate control write preserves observed G12A/G12B timing delay */
	dovi_wr(priv, DOLBY_CORE1A_REG_START + 1, 0x70 | bypass_flag);
	dovi_wr(priv, DOLBY_CORE1A_REG_START + 1, 0x70 | bypass_flag);

	for (i = 0; i < 27; i++)
		dovi_wr(priv, DOLBY_CORE1A_REG_START + 6 + i, dm_words[i]);
	for (i = 0; i < 173; i++)
		dovi_wr(priv, DOLBY_CORE1A_REG_START + 6 + 44 + i, comp_words[i]);

	/* Program-done latch precedes LUT DMA stream */
	dovi_wr(priv, DOLBY_CORE1A_REG_START + 3, 1);

	if (load_lut)
		dovi_write_lut(priv, DOLBY_CORE1A_DMA_CTRL,
			       DOLBY_CORE1A_DMA_PORT, &st->dm_lut1);

	swap0 = BIT(0);
	if (st->el_active) {
		swap0 |= BIT(1);
		if (st->el_halfsize)
			swap0 |= BIT(2) | (0x3u << 4);
	}
	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL0, swap0);
}

static void dovi_commit_core2a(struct meson_drm *priv,
			       const struct meson_dovi_ctrl_output *st,
			       bool reset, bool load_lut)
{
	const u32 *dm_words = (const u32 *)&st->dm_reg2;
	u32 gw = st->osd_width ? st->osd_width : st->width;
	u32 gh = st->osd_height ? st->osd_height : st->height;
	unsigned int i;

	if (gw < 1920u && gh < 1080u) {
		gw = 1920u;
		gh = 1080u;
	}

	if (reset) {
		/* Pulse G12A/G12B Core 2A soft reset (BIT(2)) via RMW */
		writel_bits_relaxed(BIT(2), BIT(2),
				    priv->io_base + _REG(VIU_SW_RESET));
		writel_bits_relaxed(BIT(2), 0,
				    priv->io_base + _REG(VIU_SW_RESET));
	}

	dovi_wr(priv, DOLBY_CORE2A_CLKGATE_CTRL, 0);
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL0, 0);
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL1,
		((gw + 0x40) << 16) | (gh + 0x80));
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL2, (gw << 16) | gh);
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL3, (0x10 << 16) | 0x18);
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL4,
		(0x10 << 16) | ((gh > 1440u) ? 0x10u : 0x20u));
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL5, 0xa8000000u);

	/*
	 * Preserve exact G12A/G12B Core 2A control sequence: duplicate start,
	 * duplicate mode write, then duplicate zero write to aliased +1 ctrl.
	 */
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 2, 1);
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 2, 1);
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 1, 2);
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 1, 2);
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 1, 0);
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 1, 0);

	for (i = 0; i < 24; i++)
		dovi_wr(priv, DOLBY_CORE2A_REG_START + 6 + i, dm_words[i]);

	/* Program-done latch precedes LUT DMA stream */
	dovi_wr(priv, DOLBY_CORE2A_REG_START + 3, 1);

	if (load_lut)
		dovi_write_lut(priv, DOLBY_CORE2A_DMA_CTRL,
			       DOLBY_CORE2A_DMA_PORT, &st->dm_lut2);

	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL0, BIT(0));
}

static inline bool dovi_is_tunnel_mode(enum meson_dovi_core3_op_mode op_mode)
{
	return op_mode == MESON_DOVI_CORE3_YCC_TUNNEL_RGB8 ||
	       op_mode == MESON_DOVI_CORE3_IPT_TUNNEL_RGB8;
}

static void dovi_rearm_core3_md(struct meson_drm *priv,
				struct meson_dovi_ctx *ctx,
				const struct meson_dovi_ctrl_output *st)
{
	unsigned int i, md_words = 0;

	dovi_wr(priv, DOLBY_CORE3_CLKGATE_CTRL, 0);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 5, 7);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 4, 4);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 4, 2);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 2, 1);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 1, st->core3_op_mode);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 1, st->core3_op_mode);

	if (st->md_reg3.size > 0 &&
	    st->md_reg3.size <= MESON_DOVI_MAX_CORE3_MD_WORDS) {
		md_words = st->md_reg3.size;
		for (i = 0; i < md_words; i++)
			dovi_wr(priv, DOLBY_CORE3_REG_START + 0x24 + i,
				st->md_reg3.raw_metadata[i]);
		for (; i < ctx->prev_core3_md_words; i++)
			dovi_wr(priv, DOLBY_CORE3_REG_START + 0x24 + i, 0);
	}

	dovi_wr(priv, DOLBY_CORE3_REG_START + 3, 1);
	dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL0, BIT(0));
	ctx->prev_core3_md_words = md_words;
}

static void dovi_commit_core3(struct meson_drm *priv,
			      struct meson_dovi_ctx *ctx,
			      const struct meson_dovi_ctrl_output *st)
{
	const u32 *dm_words = (const u32 *)&st->dm_reg3;
	const u32 *prev_dm_words = (const u32 *)&ctx->last_dm_reg3;
	bool tunnel = dovi_is_tunnel_mode(st->core3_op_mode);
	bool core3_reconfig = !ctx->core3_configured ||
			      ctx->last_core3_op_mode != st->core3_op_mode ||
			      ctx->last_core3_w != st->width ||
			      ctx->last_core3_h != st->height;
	u32 htotal_add = (st->width > 1920u) ? 0xc0u : 0x140u;
	unsigned int i, md_words = 0, zero_end;

	dovi_wr(priv, DOLBY_CORE3_CLKGATE_CTRL, 0);
	if (core3_reconfig) {
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL1,
			((st->width + htotal_add) << 16) | (st->height + 0x60));
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL2,
			(st->width << 16) | st->height);
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL3, (0x80 << 16) | 0x10);
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL4, (0x04 << 16) | 0x10);
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL5, 0);
		dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL6,
			tunnel ? 0x10000000u : 0u);
	}

	/*
	 * Always execute the full Core 3 control transaction (+5=7, +4=4->2,
	 * +2=1 md_program_start) before writing DM/MD registers and +3=1
	 * (md_program_done); skipping +4/+2 leaves CORE3_REG4 stuck at 0x6.
	 */
	dovi_wr(priv, DOLBY_CORE3_REG_START + 5, 7);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 4, 4);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 4, 2);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 2, 1);

	dovi_wr(priv, DOLBY_CORE3_REG_START + 1, st->core3_op_mode);
	dovi_wr(priv, DOLBY_CORE3_REG_START + 1, st->core3_op_mode);

	for (i = 0; i < 26; i++) {
		if (core3_reconfig || dm_words[i] != prev_dm_words[i])
			dovi_wr(priv, DOLBY_CORE3_REG_START + 6 + i,
				dm_words[i]);
	}

	if (tunnel && st->md_reg3.size > 0 &&
	    st->md_reg3.size <= MESON_DOVI_MAX_CORE3_MD_WORDS) {
		md_words = st->md_reg3.size;
		zero_end = core3_reconfig ? MESON_DOVI_MIN_CORE3_ZERO_FILL :
					    ctx->prev_core3_md_words;
		for (i = 0; i < md_words; i++)
			dovi_wr(priv, DOLBY_CORE3_REG_START + 0x24 + i,
				st->md_reg3.raw_metadata[i]);
		for (; i < zero_end; i++)
			dovi_wr(priv, DOLBY_CORE3_REG_START + 0x24 + i, 0);
	}

	dovi_wr(priv, DOLBY_CORE3_REG_START + 3, 1);
	dovi_wr(priv, DOLBY_CORE3_DIAG_CTRL, st->core3_diag_ctrl);
	dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL0, BIT(0));

	ctx->core3_configured = true;
	ctx->last_core3_op_mode = st->core3_op_mode;
	ctx->last_core3_w = st->width;
	ctx->last_core3_h = st->height;
	ctx->last_dm_reg3 = st->dm_reg3;
	ctx->prev_core3_md_words = md_words;
}

static void dovi_hw_bypass(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx = priv->dovi;

	dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL0, 0);
	dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL0, 0);
	dovi_wr(priv, DOLBY_CORE3_SWAP_CTRL0, 0);
	dovi_wr(priv, DOLBY_CORE3_DIAG_CTRL, 0);
	writel_bits_relaxed(DOLBY_BYPASS_EN(0xf), DOLBY_BYPASS_EN(0xf),
			    priv->io_base + _REG(DOLBY_PATH_CTRL));
	if (ctx) {
		ctx->core3_configured = false;
		ctx->prev_core3_md_words = 0;
	}
	if (ctx && ctx->vpp_saved) {
		u32 post_dummy = ctx->saved_post_blend_dummy;
		u32 vpp_dummy1 = ctx->saved_vpp_dummy1;

		/* Never clear BIT(14) (cut low 2 bits) on VPP_DOLBY_CTRL */
		dovi_wr(priv, VPP_DOLBY_CTRL,
			(ctx->saved_dolby_ctrl & ~0xffu) | BIT(14));
		dovi_wr(priv, VPP_CLIP_MISC0, ctx->saved_clip_misc0);
		dovi_wr(priv, VPP_CLIP_MISC1, ctx->saved_clip_misc1);
		dovi_wr(priv, VD1_HDR2_CTRL, ctx->saved_vd1_hdr2_ctrl);
		dovi_wr(priv, VD2_HDR2_CTRL, ctx->saved_vd2_hdr2_ctrl);
		dovi_wr(priv, OSD1_HDR2_CTRL, ctx->saved_osd1_hdr2_ctrl);
		dovi_wr(priv, VPP_MATRIX_CTRL, ctx->saved_matrix_ctrl);
		dovi_wr(priv, VPP_MATRIX_CLIP, ctx->saved_matrix_clip);
		dovi_wr(priv, VPP_GAINOFF_CTRL0, ctx->saved_gainoff_ctrl0);
		dovi_wr(priv, VPP_VADJ1_MISC, ctx->saved_vadj1_misc);
		dovi_wr(priv, VPP_VADJ_CTRL,
			ctx->saved_vadj_ctrl | VPP_MINUS_BLACK_LVL_VADJ1_ENABLE);
		/*
		 * VPP_DUMMY_DATA1 is 3x10-bit [29:20]=Y, [19:10]=Cb, [9:0]=Cr
		 * (SDR YUV black = 0x04080200); VPP_POST_BLEND_BLEND_DUMMY_DATA
		 * is 3x8-bit (SDR YUV black = 0x00108080). Fall back to SDR black
		 * if pre-DV readback was zero or stale DV-active IPT black.
		 */
		if (!vpp_dummy1 || vpp_dummy1 == 0x00080200u)
			vpp_dummy1 = 0x04080200u;
		if (!post_dummy || post_dummy == 0x00008080u)
			post_dummy = 0x00108080u;
		dovi_wr(priv, VPP_DUMMY_DATA1, vpp_dummy1);
		dovi_wr(priv, VPP_POST_BLEND_BLEND_DUMMY_DATA, post_dummy);
		/*
		 * VPP_WRAP_OSD1_MATRIX_EN_CTRL reads back 0 on G12B; always
		 * re-enable BIT(0) for the HDMI YUV VPP pipeline on DV exit.
		 */
		dovi_wr(priv, VPP_WRAP_OSD1_MATRIX_EN_CTRL,
			ctx->saved_osd1_mtx_en | BIT(0));
		ctx->vpp_saved = false;
	} else {
		dovi_wr(priv, VPP_DOLBY_CTRL,
			(dovi_rd(priv, VPP_DOLBY_CTRL) & ~0xffu) | BIT(14));
		dovi_wr(priv, VPP_MATRIX_CTRL, 0);
	}
}

int meson_dovi_init(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx;

	if (!meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
		return 0;

	ctx = kvzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mutex_init(&ctx->state_lock);
	spin_lock_init(&ctx->commit_lock);
	ctx->mode = MESON_DOVI_MODE_OFF;
	meson_dovi_hdr10plus_ctx_init(&ctx->hdr10plus_ctx);
	priv->dovi = ctx;
	return 0;
}

void meson_dovi_fini(struct meson_drm *priv)
{
	if (!priv->dovi)
		return;

	kvfree(priv->dovi);
	priv->dovi = NULL;
}

/* Scan CTA-861 extension blocks for Dolby Vision VSVDB (OUI 0x00D046) */
static size_t extract_edid_vsvdb(const u8 *edid, size_t edid_len,
				 u8 *out, size_t out_cap)
{
	size_t blk;

	if (!edid || edid_len < 256 || !out)
		return 0;

	for (blk = 128; blk + 128 <= edid_len; blk += 128) {
		const u8 *ext = edid + blk;
		u8 dtd_off;
		size_t pos = 4;

		if (ext[0] != 0x02) /* CTA-861 extension */
			continue;
		dtd_off = ext[2];
		if (dtd_off < 4 || dtd_off > 127)
			continue;

		while (pos < dtd_off) {
			u8 hdr = ext[pos];
			u8 tag = (hdr >> 5) & 0x07u;
			u8 dlen = hdr & 0x1fu;
			size_t total = (size_t)dlen + 1;

			if (pos + total > dtd_off)
				break;
			if (tag == 7 && total >= 12 &&
			    ext[pos + 1] == 0x01 &&
			    ext[pos + 2] == 0x46 &&
			    ext[pos + 3] == 0xd0 &&
			    ext[pos + 4] == 0x00) {
				if (total <= out_cap) {
					memcpy(out, ext + pos, total);
					return total;
				}
				return 0;
			}
			pos += total;
		}
	}

	return 0;
}

void meson_dovi_update_edid(struct meson_drm *priv, const u8 *edid,
			    size_t edid_len)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	u8 vsvdb[32];
	size_t vlen;

	if (!ctx)
		return;

	mutex_lock(&ctx->state_lock);
	/* Force VSIF re-emission on HPD disconnect or reconnect */
	ctx->vsi_sent = false;
	ctx->last_vsi_len = 0;
	vlen = extract_edid_vsvdb(edid, edid_len, vsvdb, sizeof(vsvdb));
	if (vlen > 0) {
		memcpy(ctx->vsvdb_raw, vsvdb, vlen);
		ctx->vsvdb_len = vlen;
		meson_dovi_parse_vsvdb(ctx->vsvdb_raw, ctx->vsvdb_len, &ctx->vsvdb);
		dev_dbg(priv->dev,
			"dovi: VSVDB v%u DMv%u std=%u ll=%u maxPQ=%u\n",
			ctx->vsvdb.version, ctx->vsvdb.dm_version,
			ctx->vsvdb.std_mode, ctx->vsvdb.low_latency,
			ctx->vsvdb.t_max_pq);
	} else {
		ctx->vsvdb_len = 0;
		memset(&ctx->vsvdb, 0, sizeof(ctx->vsvdb));
		if (!edid || !edid_len)
			ctx->hdr10_if_sent = false;
	}
	mutex_unlock(&ctx->state_lock);
}

enum meson_dovi_output_mode meson_dovi_select_auto_mode(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	enum meson_dovi_output_mode mode = MESON_DOVI_MODE_OFF;

	if (!ctx)
		return MESON_DOVI_MODE_OFF;

	mutex_lock(&ctx->state_lock);
	if (ctx->vsvdb.valid) {
		if (ctx->vsvdb.std_mode)
			mode = MESON_DOVI_MODE_TV_LED;
		else if (ctx->vsvdb.low_latency)
			mode = MESON_DOVI_MODE_LLDV_YUV422;
	}
	mutex_unlock(&ctx->state_lock);
	return mode;
}

static void meson_dovi_fill_ctrl_input(const struct meson_dovi_ctx *ctx,
				       const struct meson_dovi_rpu_parsed *rpu,
				       enum meson_dovi_output_mode mode,
				       u32 bl_width, u32 bl_height,
				       u32 osd_width, u32 osd_height,
				       bool el_enabled, bool el_halfsize,
				       struct meson_dovi_ctrl_input *cin)
{
	if (osd_width < 1920u && osd_height < 1080u) {
		osd_width = 1920u;
		osd_height = 1080u;
	}

	memset(cin, 0, sizeof(*cin));
	cin->src_format = MESON_DOVI_FMT_DOVI;
	cin->video_width = bl_width;
	cin->video_height = bl_height;
	cin->osd_width = osd_width;
	cin->osd_height = osd_height;
	cin->el_enabled = el_enabled;
	cin->el_halfsize = el_halfsize;
	cin->rpu = rpu;
	cin->vsvdb = ctx->vsvdb_len ? ctx->vsvdb_raw : NULL;
	cin->vsvdb_len = ctx->vsvdb_len;

	switch (mode) {
	case MESON_DOVI_MODE_TV_LED:
		cin->dst_format = MESON_DOVI_FMT_DOVI;
		cin->use_ll_flag = false;
		break;
	case MESON_DOVI_MODE_LLDV_YUV422:
		cin->dst_format = MESON_DOVI_FMT_DOVI_LL;
		cin->use_ll_flag = true;
		cin->ll_rgb_desired = false;
		break;
	case MESON_DOVI_MODE_LLDV_RGB444:
		cin->dst_format = MESON_DOVI_FMT_DOVI_LL;
		cin->use_ll_flag = true;
		cin->ll_rgb_desired = true;
		break;
	case MESON_DOVI_MODE_HDR10:
	default:
		cin->dst_format = MESON_DOVI_FMT_HDR10;
		break;
	}
}

int meson_dovi_validate_state(struct meson_drm *priv,
			      enum meson_dovi_output_mode mode,
			      const u8 *rpu_buf, size_t rpu_len)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	int ret = 0;

	if ((unsigned int)mode > MESON_DOVI_MODE_HDR10)
		return -EINVAL;
	if (mode == MESON_DOVI_MODE_OFF)
		return 0;
	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->state_lock);
	if (ctx->vsvdb.valid) {
		if (mode == MESON_DOVI_MODE_TV_LED && !ctx->vsvdb.std_mode) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}
		if ((mode == MESON_DOVI_MODE_LLDV_YUV422 ||
		     mode == MESON_DOVI_MODE_LLDV_RGB444) &&
		    !ctx->vsvdb.low_latency) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}
		if (mode == MESON_DOVI_MODE_LLDV_RGB444 &&
		    ctx->vsvdb.version == 2 && !ctx->vsvdb.supports_10b_12b_444) {
			ret = -EOPNOTSUPP;
			goto out_unlock;
		}
	}

	if (rpu_buf && rpu_len > 0) {
		struct meson_dovi_ctrl_output *scratch_out;
		struct meson_dovi_ctrl_input cin;

		/* Snapshot parser cache into validation scratch for pure TEST_ONLY */
		memcpy(ctx->val_parser.slot_valid, ctx->parser.slot_valid,
		       sizeof(ctx->val_parser.slot_valid));
		memcpy(ctx->val_parser.slot_mapping, ctx->parser.slot_mapping,
		       sizeof(ctx->val_parser.slot_mapping));

		ret = meson_dovi_rpu_validate(&ctx->val_parser, rpu_buf, rpu_len,
					      true, true, &ctx->val_parsed);
		if (ret)
			goto out_unlock;

		scratch_out = kvzalloc_obj(*scratch_out);
		if (!scratch_out) {
			ret = -ENOMEM;
			goto out_unlock;
		}

		meson_dovi_fill_ctrl_input(ctx, &ctx->val_parsed, mode,
					   3840, 2160, 3840, 2160,
					   false, false, &cin);
		ret = meson_dovi_control_path(&cin, &ctx->val_comp_scratch,
					      scratch_out);
		kvfree(scratch_out);
	}

out_unlock:
	mutex_unlock(&ctx->state_lock);
	return ret;
}

static bool dovi_ctrl_output_equal(const struct meson_dovi_ctrl_output *a,
				   const struct meson_dovi_ctrl_output *b)
{
	if (a->width != b->width || a->height != b->height ||
	    a->bl_width != b->bl_width || a->bl_height != b->bl_height ||
	    a->osd_width != b->osd_width || a->osd_height != b->osd_height ||
	    a->core3_op_mode != b->core3_op_mode ||
	    a->core3_diag_ctrl != b->core3_diag_ctrl ||
	    a->el_active != b->el_active ||
	    a->el_halfsize != b->el_halfsize ||
	    a->has_comp != b->has_comp ||
	    a->core1_bypass_imap != b->core1_bypass_imap ||
	    a->core3_bypass_omap != b->core3_bypass_omap ||
	    a->md_reg3.size != b->md_reg3.size)
		return false;

	if (memcmp(&a->dm_reg1, &b->dm_reg1, sizeof(a->dm_reg1)) != 0 ||
	    memcmp(&a->dm_reg2, &b->dm_reg2, sizeof(a->dm_reg2)) != 0 ||
	    memcmp(&a->dm_reg3, &b->dm_reg3, sizeof(a->dm_reg3)) != 0 ||
	    memcmp(&a->comp_reg, &b->comp_reg, sizeof(a->comp_reg)) != 0)
		return false;

	if (a->md_reg3.size > 0 &&
	    a->md_reg3.size <= ARRAY_SIZE(a->md_reg3.raw_metadata) &&
	    memcmp(a->md_reg3.raw_metadata, b->md_reg3.raw_metadata,
		   a->md_reg3.size * sizeof(a->md_reg3.raw_metadata[0])) != 0)
		return false;

	return true;
}

int meson_dovi_prepare_frame(struct meson_drm *priv,
			     enum meson_dovi_output_mode mode,
			     const u8 *rpu_buf, size_t rpu_len,
			     u32 width, u32 height,
			     bool el_enabled, bool el_halfsize,
			     u8 *vsif_out, size_t *vsif_len,
			     bool *needs_vsync)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	struct meson_dovi_ctrl_input cin;
	struct meson_dovi_ctrl_output *dst;
	unsigned long flags;
	bool luts_changed = true, state_same = false, skip_commit = false;
	bool vd1_en = priv->viu.vd1_enabled;
	bool osd1_en = priv->viu.osd1_enabled;
	u32 bl_w, bl_h, osd_w, osd_h;
	u8 next, in_use_a, in_use_s;
	int ret;

	if (vsif_len)
		*vsif_len = 0;
	if (needs_vsync)
		*needs_vsync = false;
	if (!ctx)
		return -ENODEV;

	mutex_lock(&ctx->state_lock);
	ctx->mode = mode;

	if (mode == MESON_DOVI_MODE_OFF || !rpu_buf || rpu_len == 0) {
		bool queued_disable = false;

		if (ctx->hdr10_if_sent) {
			meson_encoder_hdmi_update_dovi_hdr(priv, NULL, 0);
			ctx->hdr10_if_sent = false;
		}
		memset(ctx->parser.slot_valid, 0, sizeof(ctx->parser.slot_valid));
		meson_dovi_hdr10plus_ctx_init(&ctx->hdr10plus_ctx);
		ctx->last_prepared_valid = false;
		spin_lock_irqsave(&ctx->commit_lock, flags);
		ctx->pending_commit = false;
		if (ctx->hw_enabled) {
			ctx->pending_disable = true;
			queued_disable = true;
		}
		spin_unlock_irqrestore(&ctx->commit_lock, flags);
		if (needs_vsync)
			*needs_vsync = queued_disable;
		mutex_unlock(&ctx->state_lock);
		return 0;
	}

	ret = meson_dovi_rpu_parse(&ctx->parser, rpu_buf, rpu_len,
				   true, true, &ctx->parsed);
	if (ret) {
		mutex_unlock(&ctx->state_lock);
		return ret;
	}

	bl_w = (priv->viu.vd1_enabled && priv->viu.vpp_line_in_length) ?
	       priv->viu.vpp_line_in_length : width;
	bl_h = (priv->viu.vd1_enabled && priv->viu.vpp_pic_in_height) ?
	       priv->viu.vpp_pic_in_height : height;
	osd_w = (priv->viu.osd1_enabled && priv->viu.osb_blend0_size) ?
		(priv->viu.osb_blend0_size & 0xffffu) : width;
	osd_h = (priv->viu.osd1_enabled && priv->viu.osb_blend0_size) ?
		(priv->viu.osb_blend0_size >> 16) : height;

	meson_dovi_fill_ctrl_input(ctx, &ctx->parsed, mode,
				   bl_w, bl_h, osd_w, osd_h,
				   el_enabled, el_halfsize, &cin);

	/* Pick a free triple-buffer slot not owned by VSYNC IRQ or staged */
	spin_lock_irqsave(&ctx->commit_lock, flags);
	in_use_a = ctx->active_slot;
	in_use_s = ctx->pending_commit ? ctx->staged_slot : in_use_a;
	spin_unlock_irqrestore(&ctx->commit_lock, flags);

	for (next = 0; next < ARRAY_SIZE(ctx->slots); next++) {
		if (next != in_use_a && next != in_use_s)
			break;
	}
	dst = &ctx->slots[next];

	ret = meson_dovi_control_path(&cin, &ctx->comp_cfg_scratch, dst);
	if (ret) {
		mutex_unlock(&ctx->state_lock);
		return ret;
	}
	dst->width = width;
	dst->height = height;
	dst->bl_width = bl_w;
	dst->bl_height = bl_h;

	if (ctx->last_prepared_valid) {
		const struct meson_dovi_ctrl_output *prev =
			&ctx->slots[ctx->last_prepared_slot];

		luts_changed = memcmp(&dst->dm_lut1, &prev->dm_lut1,
				      sizeof(dst->dm_lut1)) != 0 ||
			       memcmp(&dst->dm_lut2, &prev->dm_lut2,
				      sizeof(dst->dm_lut2)) != 0;
		state_same = !luts_changed && dovi_ctrl_output_equal(dst, prev);
	}

	if (vsif_out && vsif_len && dst->vsif_len > 0) {
		memcpy(vsif_out, dst->vsif_buf, dst->vsif_len);
		*vsif_len = dst->vsif_len;
	}

	if (mode == MESON_DOVI_MODE_HDR10 && dst->hdr10_if_len > 0) {
		meson_encoder_hdmi_update_dovi_hdr(priv, dst->hdr10_if_buf,
						   dst->hdr10_if_len);
		ctx->hdr10_if_sent = true;
	} else if (ctx->hdr10_if_sent) {
		meson_encoder_hdmi_update_dovi_hdr(priv, NULL, 0);
		ctx->hdr10_if_sent = false;
	}

	spin_lock_irqsave(&ctx->commit_lock, flags);
	if (state_same && ctx->hw_enabled && !ctx->lut_dirty &&
	    !ctx->pending_commit && !ctx->pending_disable &&
	    (!vd1_en || ctx->core1a_reconfig_cnt >= 2u) &&
	    (!osd1_en || ctx->core2a_reconfig_cnt >= 2u) &&
	    ctx->last_vd1_en == vd1_en && ctx->last_osd1_en == osd1_en) {
		skip_commit = true;
	} else {
		ctx->staged_slot = next;
		if (luts_changed)
			ctx->lut_dirty = true;
		ctx->pending_disable = false;
		ctx->pending_commit = true;
	}
	spin_unlock_irqrestore(&ctx->commit_lock, flags);

	if (!skip_commit) {
		ctx->last_prepared_slot = next;
		ctx->last_prepared_valid = true;
		if (needs_vsync)
			*needs_vsync = true;
	}
	mutex_unlock(&ctx->state_lock);
	return 0;
}

bool meson_dovi_needs_vsync_rearm(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	unsigned long flags;
	bool keep;

	if (!ctx)
		return false;

	spin_lock_irqsave(&ctx->commit_lock, flags);
	keep = ctx->pending_commit || ctx->pending_disable ||
	       (ctx->hw_enabled && ctx->tunnel_active);
	spin_unlock_irqrestore(&ctx->commit_lock, flags);
	return keep;
}

void meson_dovi_hw_commit_vsync(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	const struct meson_dovi_ctrl_output *st;
	unsigned long flags;
	bool do_commit, do_disable, rearm_tunnel, load_lut;
	bool core1a_reconfig, core2a_reconfig, load_core1a_lut, load_core2a_lut;
	bool vd1_en, osd1_en, core3_first;
	u8 slot = 0;

	if (!ctx)
		return;

	vd1_en = priv->viu.vd1_enabled;
	osd1_en = priv->viu.osd1_enabled;

	spin_lock_irqsave(&ctx->commit_lock, flags);
	do_commit = ctx->pending_commit;
	do_disable = ctx->pending_disable;
	rearm_tunnel = !do_commit && !do_disable &&
		       ctx->hw_enabled && ctx->tunnel_active;
	slot = ctx->active_slot;
	load_lut = ctx->lut_dirty || !ctx->hw_enabled;
	core1a_reconfig = ctx->core1a_reconfig_cnt < 2u;
	core2a_reconfig = ctx->core2a_reconfig_cnt < 2u;
	load_core1a_lut = load_lut || core1a_reconfig;
	load_core2a_lut = load_lut || core2a_reconfig;
	ctx->pending_commit = false;
	ctx->pending_disable = false;
	if (do_disable) {
		ctx->hw_enabled = false;
		ctx->tunnel_active = false;
		ctx->lut_dirty = true;
		ctx->core1a_reconfig_cnt = 0;
		ctx->core2a_reconfig_cnt = 0;
		ctx->last_vd1_en = false;
		ctx->last_osd1_en = false;
	} else if (do_commit) {
		ctx->active_slot = ctx->staged_slot;
		slot = ctx->active_slot;
		ctx->lut_dirty = false;
		ctx->hw_enabled = true;
		ctx->tunnel_active =
			dovi_is_tunnel_mode(ctx->slots[slot].core3_op_mode);
		ctx->last_vd1_en = vd1_en;
		ctx->last_osd1_en = osd1_en;
		if (!vd1_en)
			ctx->core1a_reconfig_cnt = 0;
		else if (ctx->core1a_reconfig_cnt < 2u)
			ctx->core1a_reconfig_cnt++;
		if (!osd1_en)
			ctx->core2a_reconfig_cnt = 0;
		else if (ctx->core2a_reconfig_cnt < 2u)
			ctx->core2a_reconfig_cnt++;
	}
	spin_unlock_irqrestore(&ctx->commit_lock, flags);

	if (do_disable) {
		dovi_hw_bypass(priv);
		return;
	}

	if (rearm_tunnel) {
		dovi_rearm_core3_md(priv, ctx, &ctx->slots[slot]);
		return;
	}

	if (!do_commit)
		return;

	st = &ctx->slots[slot];
	dovi_save_and_enter_vpp(priv, ctx);

	/*
	 * Unbypass active Dolby paths BEFORE Core 1A/2A reset and LUT DMA so
	 * G12A/G12B latches the 1st-frame LUT stream (matching vendor
	 * amdv_hw.c). DOLBY_PATH_CTRL[3:0] (1 = bypass, 0 = active):
	 *   bit 0: BL / Core 1A
	 *   bit 1: EL (VD2) / Core 1A composer
	 *   bit 2: OSD1 / Core 2A
	 *   bit 3: unused Core 1B (always bypassed on G12A/G12B)
	 */
	{
		u32 bypass_mask = BIT(3);

		if (!vd1_en)
			bypass_mask |= BIT(0) | BIT(1);
		else if (!st->el_active)
			bypass_mask |= BIT(1);
		if (!osd1_en)
			bypass_mask |= BIT(2);

		writel_bits_relaxed(DOLBY_BYPASS_EN(0xf),
				    DOLBY_BYPASS_EN(bypass_mask),
				    priv->io_base + _REG(DOLBY_PATH_CTRL));
	}

	core3_first = (!vd1_en || !load_core1a_lut) &&
		      (!osd1_en || !load_core2a_lut);
	if (core3_first)
		dovi_commit_core3(priv, ctx, st);

	if (vd1_en) {
		if (!priv->viu.vd1_afbc)
			writel_bits_relaxed(GENMASK(9, 8), 0,
					    priv->io_base + _REG(G12_VD1_IF0_GEN_REG3));
		if (st->el_active && !priv->viu.vd2_afbc)
			writel_bits_relaxed(GENMASK(9, 8), 0,
					    priv->io_base + _REG(G12_VD2_IF0_GEN_REG3));
		dovi_commit_core1a(priv, st, core1a_reconfig, load_core1a_lut);
	} else {
		dovi_wr(priv, DOLBY_CORE1A_SWAP_CTRL0, 0);
	}
	if (osd1_en)
		dovi_commit_core2a(priv, st, core2a_reconfig, load_core2a_lut);
	else
		dovi_wr(priv, DOLBY_CORE2A_SWAP_CTRL0, 0);
	if (!core3_first)
		dovi_commit_core3(priv, ctx, st);

	/*
	 * Program G12B VPP clip bounds (0x1dd9/0x1dda) and VPP_DOLBY_CTRL so
	 * Core 3 output is never clamped to zero and BIT(14)=1 ("cut low 2
	 * bits" on U12->U10) stays asserted.
	 */
	{
		bool tunnel = dovi_is_tunnel_mode(st->core3_op_mode);
		u32 dolby_ctrl = dovi_rd(priv, VPP_DOLBY_CTRL) & ~0xceu;

		dovi_wr(priv, VPP_CLIP_MISC0, 0x3fffffffu);
		dovi_wr(priv, VPP_CLIP_MISC1, 0);

		if (tunnel) {
			dovi_wr(priv, VPP_MATRIX_CTRL, 0);
			dovi_wr(priv, VPP_DOLBY_CTRL, 0x0000f818u);
		} else if (st->core3_diag_ctrl == 0x20u) {
			dovi_setup_vpp_post_matrix(priv, &st->dm_reg3);
			dovi_wr(priv, VPP_DOLBY_CTRL,
				dolby_ctrl | BIT(3) | BIT(1) | (3u << 6) | BIT(14));
		} else {
			dovi_wr(priv, VPP_MATRIX_CTRL, 0);
			dovi_wr(priv, VPP_DOLBY_CTRL,
				dolby_ctrl | BIT(3) | BIT(14));
		}
	}
}

void meson_dovi_hw_disable(struct meson_drm *priv)
{
	struct meson_dovi_ctx *ctx = priv->dovi;
	unsigned long flags;

	if (!ctx)
		return;

	mutex_lock(&ctx->state_lock);
	memset(ctx->parser.slot_valid, 0, sizeof(ctx->parser.slot_valid));
	ctx->last_prepared_valid = false;
	ctx->last_vsi_len = 0;

	spin_lock_irqsave(&ctx->commit_lock, flags);
	ctx->pending_commit = false;
	ctx->pending_disable = false;
	ctx->lut_dirty = true;
	ctx->core1a_reconfig_cnt = 0;
	ctx->core2a_reconfig_cnt = 0;
	ctx->last_vd1_en = false;
	ctx->last_osd1_en = false;
	ctx->tunnel_active = false;
	ctx->hw_enabled = false;
	spin_unlock_irqrestore(&ctx->commit_lock, flags);

	/* Ensure any in-flight VSYNC IRQ finishes before bypassing HW */
	if (priv->vsync_irq > 0)
		synchronize_irq(priv->vsync_irq);
	dovi_hw_bypass(priv);
	if (ctx->hdr10_if_sent) {
		meson_encoder_hdmi_update_dovi_hdr(priv, NULL, 0);
		ctx->hdr10_if_sent = false;
	}
	mutex_unlock(&ctx->state_lock);
}
