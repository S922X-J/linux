// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#include <media/cec-notifier.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_edid.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/bridge/dw_hdmi.h>
#include <drm/display/drm_hdmi_helper.h>

#include <linux/media-bus-format.h>
#include <linux/videodev2.h>

#include "meson_crtc.h"
#include "meson_dovi.h"
#include "meson_drv.h"
#include "meson_registers.h"
#include "meson_vclk.h"
#include "meson_venc.h"
#include "meson_encoder_hdmi.h"

static bool scrambled_deep = true;
module_param(scrambled_deep, bool, 0644);
MODULE_PARM_DESC(scrambled_deep,
		 "Offer deep color above 340 MHz TMDS (default Y; N restricts to the unscrambled domain)");

static bool deep_422;
module_param(deep_422, bool, 0644);
MODULE_PARM_DESC(deep_422,
		 "Offer YUV422 above 8 bits (default N; it bypasses the deep-color clock gate)");

struct meson_encoder_hdmi {
	struct drm_encoder encoder;
	struct drm_bridge bridge;
	struct drm_connector *connector;
	struct meson_drm *priv;
	unsigned long output_bus_fmt;
	struct cec_notifier *cec_notifier;
	bool hdr10plus_supported;
	u8 hdr10plus_app_version;
};

#define bridge_to_meson_encoder_hdmi(x) \
	container_of(x, struct meson_encoder_hdmi, bridge)

static int meson_encoder_hdmi_attach(struct drm_bridge *bridge,
				     struct drm_encoder *encoder,
				     enum drm_bridge_attach_flags flags)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	return drm_bridge_attach(encoder, encoder_hdmi->bridge.next_bridge,
				 &encoder_hdmi->bridge, flags);
}

static void meson_encoder_hdmi_detach(struct drm_bridge *bridge)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	cec_notifier_conn_unregister(encoder_hdmi->cec_notifier);
	encoder_hdmi->cec_notifier = NULL;
}

static bool meson_encoder_hdmi_fmt_is_420(u32 fmt)
{
	return fmt == MEDIA_BUS_FMT_UYYVYY8_0_5X24 ||
	       fmt == MEDIA_BUS_FMT_UYYVYY10_0_5X30 ||
	       fmt == MEDIA_BUS_FMT_UYYVYY12_0_5X36;
}

static bool meson_encoder_hdmi_fmt_is_rgb(u32 fmt)
{
	return fmt == MEDIA_BUS_FMT_RGB888_1X24 ||
	       fmt == MEDIA_BUS_FMT_RGB101010_1X30 ||
	       fmt == MEDIA_BUS_FMT_RGB121212_1X36;
}

static bool meson_encoder_hdmi_fmt_is_422(u32 fmt)
{
	return fmt == MEDIA_BUS_FMT_UYVY8_1X16 ||
	       fmt == MEDIA_BUS_FMT_UYVY10_1X20 ||
	       fmt == MEDIA_BUS_FMT_UYVY12_1X24;
}

static unsigned int meson_encoder_hdmi_fmt_depth(u32 fmt)
{
	switch (fmt) {
	case MEDIA_BUS_FMT_RGB101010_1X30:
	case MEDIA_BUS_FMT_YUV10_1X30:
	case MEDIA_BUS_FMT_UYVY10_1X20:
	case MEDIA_BUS_FMT_UYYVYY10_0_5X30:
		return 10;
	case MEDIA_BUS_FMT_RGB121212_1X36:
	case MEDIA_BUS_FMT_YUV12_1X36:
	case MEDIA_BUS_FMT_UYVY12_1X24:
	case MEDIA_BUS_FMT_UYYVYY12_0_5X36:
		return 12;
	default:
		return 8;
	}
}

static unsigned long long
meson_encoder_hdmi_phy_freq(unsigned long long vclk_freq, u32 fmt)
{
	unsigned int depth = meson_encoder_hdmi_fmt_depth(fmt);

	if (meson_encoder_hdmi_fmt_is_422(fmt) || depth == 8)
		return vclk_freq * 10;

	return DIV_ROUND_CLOSEST_ULL(vclk_freq * 10 * depth, 8);
}

static void meson_encoder_hdmi_set_vclk(struct meson_encoder_hdmi *encoder_hdmi,
					const struct drm_display_mode *mode)
{
	struct meson_drm *priv = encoder_hdmi->priv;
	int vic = drm_match_cea_mode(mode);
	unsigned long long phy_freq;
	unsigned long long vclk_freq;
	unsigned long long venc_freq;
	unsigned long long hdmi_freq;

	vclk_freq = mode->clock * 1000ULL;

	/* For 420, pixel clock is half unlike venc clock */
	if (meson_encoder_hdmi_fmt_is_420(encoder_hdmi->output_bus_fmt))
		vclk_freq /= 2;

	/* TMDS clock is pixel_clock * 10 (* depth/8 for deep color) */
	phy_freq = meson_encoder_hdmi_phy_freq(vclk_freq,
					       encoder_hdmi->output_bus_fmt);

	if (!vic) {
		meson_vclk_setup(priv, MESON_VCLK_TARGET_DMT, phy_freq,
				 vclk_freq, vclk_freq, vclk_freq, false);
		return;
	}

	/* 480i/576i needs global pixel doubling */
	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		vclk_freq *= 2;

	venc_freq = vclk_freq;
	hdmi_freq = vclk_freq;

	/* VENC double pixels for 1080i, 720p and YUV420 modes */
	if (meson_venc_hdmi_venc_repeat(vic) ||
	    meson_encoder_hdmi_fmt_is_420(encoder_hdmi->output_bus_fmt))
		venc_freq *= 2;

	vclk_freq = max(venc_freq, hdmi_freq);

	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		venc_freq /= 2;

	dev_dbg(priv->dev,
		"phy:%lluHz vclk=%lluHz venc=%lluHz hdmi=%lluHz enci=%d\n",
		phy_freq, vclk_freq, venc_freq, hdmi_freq,
		priv->venc.hdmi_use_enci);

	meson_vclk_setup(priv, MESON_VCLK_TARGET_HDMI, phy_freq, vclk_freq,
			 venc_freq, hdmi_freq, priv->venc.hdmi_use_enci);
}

static enum drm_mode_status meson_encoder_hdmi_mode_valid(struct drm_bridge *bridge,
					const struct drm_display_info *display_info,
					const struct drm_display_mode *mode)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	struct meson_drm *priv = encoder_hdmi->priv;
	bool is_hdmi2_sink = display_info->hdmi.scdc.supported;
	unsigned long long clock = mode->clock * 1000ULL;
	unsigned long long phy_freq;
	unsigned long long vclk_freq;
	unsigned long long venc_freq;
	unsigned long long hdmi_freq;
	int vic = drm_match_cea_mode(mode);
	enum drm_mode_status status;

	dev_dbg(priv->dev, "Modeline " DRM_MODE_FMT "\n", DRM_MODE_ARG(mode));

	/* If sink does not support 540MHz, reject the non-420 HDMI2 modes */
	if (display_info->max_tmds_clock &&
	    mode->clock > display_info->max_tmds_clock &&
	    !drm_mode_is_420_only(display_info, mode) &&
	    !drm_mode_is_420_also(display_info, mode))
		return MODE_BAD;

	/* 8-bit YUV420 still has to fit within the sink's TMDS limit. */
	if (display_info->max_tmds_clock > 0 &&
	    (drm_mode_is_420_only(display_info, mode) ||
	     drm_mode_is_420_also(display_info, mode)) &&
	    clock > display_info->max_tmds_clock * 2000ULL)
		return MODE_CLOCK_HIGH;

	/* Check against non-VIC supported modes */
	if (!vic) {
		status = meson_venc_hdmi_supported_mode(mode);
		if (status != MODE_OK)
			return status;

		return meson_vclk_dmt_supported_freq(priv, clock);
	/* Check against supported VIC modes */
	} else if (!meson_venc_hdmi_supported_vic(vic))
		return MODE_BAD;

	vclk_freq = clock;

	/* For 420, pixel clock is half unlike venc clock */
	if (drm_mode_is_420_only(display_info, mode) ||
	    (!is_hdmi2_sink &&
	     drm_mode_is_420_also(display_info, mode)))
		vclk_freq /= 2;

	/* TMDS clock is pixel_clock * 10 */
	phy_freq = vclk_freq * 10;

	/* 480i/576i needs global pixel doubling */
	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		vclk_freq *= 2;

	venc_freq = vclk_freq;
	hdmi_freq = vclk_freq;

	/* VENC double pixels for 1080i, 720p and YUV420 modes */
	if (meson_venc_hdmi_venc_repeat(vic) ||
	    drm_mode_is_420_only(display_info, mode) ||
	    (!is_hdmi2_sink &&
	     drm_mode_is_420_also(display_info, mode)))
		venc_freq *= 2;

	vclk_freq = max(venc_freq, hdmi_freq);

	if (mode->flags & DRM_MODE_FLAG_DBLCLK)
		venc_freq /= 2;

	dev_dbg(priv->dev,
		"%s: vclk:%lluHz phy=%lluHz venc=%lluHz hdmi=%lluHz\n",
		__func__, phy_freq, vclk_freq, venc_freq, hdmi_freq);

	return meson_vclk_vic_supported_freq(priv, phy_freq, vclk_freq);
}

static void meson_encoder_hdmi_atomic_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	unsigned int ycrcb_map = VPU_HDMI_OUTPUT_CBYCR;
	struct meson_drm *priv = encoder_hdmi->priv;
	struct drm_connector_state *conn_state;
	const struct drm_bridge_state *bridge_state;
	const struct drm_display_mode *mode;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;
	bool yuv420_mode = false;
	unsigned int depth;
	u32 fmt, hs_flag;
	int vic;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	bridge_state = drm_atomic_get_new_bridge_state(state, bridge);
	if (WARN_ON(!bridge_state))
		return;

	conn_state = drm_atomic_get_new_connector_state(state, connector);
	if (WARN_ON(!conn_state))
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (WARN_ON(!crtc_state))
		return;

	encoder_hdmi->output_bus_fmt = bridge_state->output_bus_cfg.format;

	mode = &crtc_state->adjusted_mode;

	vic = drm_match_cea_mode(mode);

	dev_dbg(priv->dev, "\"%s\" vic %d\n", mode->name, vic);

	if (meson_encoder_hdmi_fmt_is_420(encoder_hdmi->output_bus_fmt)) {
		ycrcb_map = VPU_HDMI_OUTPUT_CRYCB;
		yuv420_mode = true;
	} else if (meson_encoder_hdmi_fmt_is_422(encoder_hdmi->output_bus_fmt)) {
		ycrcb_map = VPU_HDMI_OUTPUT_CRYCB;
	}

	/* VENC + VENC-DVI Mode setup */
	meson_venc_hdmi_mode_set(priv, vic, ycrcb_map, yuv420_mode, mode);

	/* VCLK Set clock */
	meson_encoder_hdmi_set_vclk(encoder_hdmi, mode);

	/*
	 * VPU_HDMI_FMT_CTRL: [1:0] chroma format (0 = 444, 1 = 422, 2 = 420),
	 * [3:2] chroma downsampling (2 = average), [4] 12 to 10-bit dither,
	 * [10] 12 to 10-bit rounding.
	 * VPU_HDMI_DITH_CNTL: [4] 10 to 8-bit dither, [3:2] sync flags.
	 */
	depth = meson_encoder_hdmi_fmt_depth(encoder_hdmi->output_bus_fmt);

	if (meson_encoder_hdmi_fmt_is_420(encoder_hdmi->output_bus_fmt))
		fmt = 2;
	else if (meson_encoder_hdmi_fmt_is_422(encoder_hdmi->output_bus_fmt))
		fmt = 1;
	else
		fmt = 0;

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		/*
		 * Deep color (>8b) bypasses 12->10 rounding and 10->8 dithering
		 * and moves sync flags to VPU_HDMI_DITH_CNTL[3:2]. 8-bit TV-LED
		 * Dolby Vision stays on the 8-bit path (VPU_HDMI_DITH_CNTL
		 * BIT(4)=1, VPU_HDMI_FMT_CTRL BIT(10)=1, VPU_HDMI_SETTING
		 * sync flags intact) because Core 3 OPMODE=5 places each 8-bit
		 * tunnel byte in bits [11:4] with [3:0]=0, making rounding and
		 * 2x2 dither an identity shift onto 8-bit TX_INVID0 pins.
		 */
		if (depth > 8) {
			writel_relaxed(fmt | (2 << 2),
				       priv->io_base + _REG(VPU_HDMI_FMT_CTRL));
			hs_flag = (readl_relaxed(priv->io_base +
						 _REG(VPU_HDMI_SETTING)) >> 2) & 0x3;
			writel_bits_relaxed(0x3 << 2, 0,
					    priv->io_base + _REG(VPU_HDMI_SETTING));
			writel_bits_relaxed(BIT(4) | (0x3 << 2), hs_flag << 2,
					    priv->io_base + _REG(VPU_HDMI_DITH_CNTL));
		} else {
			writel_relaxed(fmt | (2 << 2) | BIT(10),
				       priv->io_base + _REG(VPU_HDMI_FMT_CTRL));
			writel_bits_relaxed(BIT(4) | (0x3 << 2), BIT(4),
					    priv->io_base + _REG(VPU_HDMI_DITH_CNTL));
		}
	} else {
		writel_relaxed(fmt ? (fmt | (2 << 2)) : 0,
			       priv->io_base + _REG(VPU_HDMI_FMT_CTRL));
	}

	dev_dbg(priv->dev, "%s\n", priv->venc.hdmi_use_enci ? "VENCI" : "VENCP");

	if (priv->venc.hdmi_use_enci)
		writel_relaxed(1, priv->io_base + _REG(ENCI_VIDEO_EN));
	else
		writel_relaxed(1, priv->io_base + _REG(ENCP_VIDEO_EN));
}

static void meson_encoder_hdmi_atomic_disable(struct drm_bridge *bridge,
					      struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	struct meson_drm *priv = encoder_hdmi->priv;

	writel_bits_relaxed(0x3, 0,
			    priv->io_base + _REG(VPU_HDMI_SETTING));

	writel_relaxed(0, priv->io_base + _REG(ENCI_VIDEO_EN));
	writel_relaxed(0, priv->io_base + _REG(ENCP_VIDEO_EN));
}

static const u32 meson_encoder_hdmi_out_bus_fmts[] = {
	MEDIA_BUS_FMT_RGB888_1X24,
	MEDIA_BUS_FMT_RGB101010_1X30,
	MEDIA_BUS_FMT_RGB121212_1X36,
	MEDIA_BUS_FMT_YUV8_1X24,
	MEDIA_BUS_FMT_UYVY8_1X16,
	MEDIA_BUS_FMT_UYYVYY8_0_5X24,
	MEDIA_BUS_FMT_YUV10_1X30,
	MEDIA_BUS_FMT_UYVY10_1X20,
	MEDIA_BUS_FMT_UYYVYY10_0_5X30,
	MEDIA_BUS_FMT_YUV12_1X36,
	MEDIA_BUS_FMT_UYVY12_1X24,
	MEDIA_BUS_FMT_UYYVYY12_0_5X36,
};

static u32 *
meson_encoder_hdmi_get_inp_bus_fmts(struct drm_bridge *bridge,
					struct drm_bridge_state *bridge_state,
					struct drm_crtc_state *crtc_state,
					struct drm_connector_state *conn_state,
					u32 output_fmt,
					unsigned int *num_input_fmts)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	enum meson_dovi_output_mode dovi_mode = meson_crtc_get_dovi_mode(crtc_state);
	u32 *input_fmts = NULL;
	int i;

	*num_input_fmts = 0;

	if (dovi_mode == MESON_DOVI_MODE_TV_LED) {
		/* TV-LED RGB tunnel requires 8-bit RGB 4:4:4 with zero CSC */
		if (output_fmt != MEDIA_BUS_FMT_RGB888_1X24)
			return NULL;
	} else if (dovi_mode == MESON_DOVI_MODE_LLDV_YUV422) {
		/* HDMI 2.0 LLDV standard transport is 12-bit YCbCr 4:2:2 */
		if (output_fmt != MEDIA_BUS_FMT_UYVY12_1X24)
			return NULL;
	} else if (dovi_mode == MESON_DOVI_MODE_LLDV_RGB444) {
		if (!meson_encoder_hdmi_fmt_is_rgb(output_fmt))
			return NULL;
	} else {
		/* Preserve existing YUV-only VPU output for non-DV modes */
		if (meson_encoder_hdmi_fmt_is_rgb(output_fmt))
			return NULL;
		if (meson_encoder_hdmi_fmt_is_422(output_fmt) &&
		    meson_encoder_hdmi_fmt_depth(output_fmt) > 8 && !deep_422)
			return NULL;
	}

	if (meson_encoder_hdmi_fmt_depth(output_fmt) > 8 &&
	    !meson_vpu_is_compatible(encoder_hdmi->priv, VPU_COMPATIBLE_G12A) &&
	    !meson_vpu_is_compatible(encoder_hdmi->priv, VPU_COMPATIBLE_GXM))
		return NULL;

	if (meson_encoder_hdmi_fmt_depth(output_fmt) > 10 &&
	    !meson_vpu_is_compatible(encoder_hdmi->priv, VPU_COMPATIBLE_G12A))
		return NULL;

	if (meson_encoder_hdmi_fmt_depth(output_fmt) > 8) {
		const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
		const struct drm_display_info *info =
			&conn_state->connector->display_info;
		unsigned long long vclk_freq = mode->clock * 1000ULL;
		unsigned long long phy_freq, venc_freq, hdmi_freq;
		unsigned long long tmds_khz;
		unsigned int max_tmds_khz =
			(scrambled_deep && info->hdmi.scdc.scrambling.supported) ?
			600000 : 340000;
		int vic = drm_match_cea_mode(mode);

		if (!vic)
			return NULL;

		/* For 420, pixel clock is half unlike venc clock */
		if (meson_encoder_hdmi_fmt_is_420(output_fmt))
			vclk_freq /= 2;

		phy_freq = meson_encoder_hdmi_phy_freq(vclk_freq, output_fmt);

		tmds_khz = div_u64(phy_freq, 10000);
		if (info->max_tmds_clock &&
		    info->max_tmds_clock < max_tmds_khz)
			max_tmds_khz = info->max_tmds_clock;
		if (tmds_khz > max_tmds_khz)
			return NULL;

		/* 480i/576i needs global pixel doubling */
		if (mode->flags & DRM_MODE_FLAG_DBLCLK)
			vclk_freq *= 2;

		venc_freq = vclk_freq;
		hdmi_freq = vclk_freq;

		/* VENC double pixels for 1080i, 720p and YUV420 modes */
		if (meson_venc_hdmi_venc_repeat(vic) ||
		    meson_encoder_hdmi_fmt_is_420(output_fmt))
			venc_freq *= 2;

		vclk_freq = max(venc_freq, hdmi_freq);

		if (!meson_encoder_hdmi_fmt_is_422(output_fmt) &&
		    meson_vclk_vic_supported_freq(encoder_hdmi->priv,
						  phy_freq,
						  vclk_freq) != MODE_OK)
			return NULL;
	}

	for (i = 0 ; i < ARRAY_SIZE(meson_encoder_hdmi_out_bus_fmts) ; ++i) {
		if (output_fmt == meson_encoder_hdmi_out_bus_fmts[i]) {
			*num_input_fmts = 1;
			input_fmts = kcalloc(*num_input_fmts,
					     sizeof(*input_fmts),
					     GFP_KERNEL);
			if (!input_fmts)
				return NULL;

			input_fmts[0] = output_fmt;

			break;
		}
	}

	return input_fmts;
}

static int meson_encoder_hdmi_atomic_check(struct drm_bridge *bridge,
					struct drm_bridge_state *bridge_state,
					struct drm_crtc_state *crtc_state,
					struct drm_connector_state *conn_state)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);
	struct drm_connector_state *old_conn_state =
		drm_atomic_get_old_connector_state(conn_state->state, conn_state->connector);
	struct meson_drm *priv = encoder_hdmi->priv;

	dev_dbg(priv->dev, "output_bus_fmt %x\n", bridge_state->output_bus_cfg.format);

	if (old_conn_state->colorspace != conn_state->colorspace ||
	    (!drm_connector_atomic_hdr_metadata_equal(old_conn_state, conn_state) &&
	     (!encoder_hdmi->bridge.next_bridge ||
	      !(encoder_hdmi->bridge.next_bridge->ops &
		DRM_BRIDGE_OP_HDMI_HDR_DRM_INFOFRAME))))
		crtc_state->mode_changed = true;

	return 0;
}

static void
meson_encoder_hdmi_parse_hdr10plus_edid(struct meson_encoder_hdmi *encoder_hdmi,
					const u8 *edid, size_t edid_len)
{
	size_t blk;

	encoder_hdmi->hdr10plus_supported = false;
	encoder_hdmi->hdr10plus_app_version = 0;

	if (!edid || edid_len < 256)
		return;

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

			/*
			 * CTA-861 Extended Tag 0x01 (VSVDB) with HDR10+ IEEE
			 * OUI 0x90848b (LSB first: 0x8b, 0x84, 0x90).
			 */
			if (tag == 7 && dlen >= 5 &&
			    ext[pos + 1] == 0x01 &&
			    ext[pos + 2] == 0x8b &&
			    ext[pos + 3] == 0x84 &&
			    ext[pos + 4] == 0x90) {
				encoder_hdmi->hdr10plus_supported = true;
				encoder_hdmi->hdr10plus_app_version =
					ext[pos + 5] & 0x03;
				dev_dbg(encoder_hdmi->priv->dev,
					"HDMI sink supports HDR10+ app_ver=%u\n",
					encoder_hdmi->hdr10plus_app_version);
				return;
			}
			pos += total;
		}
	}
}

static void meson_encoder_hdmi_hpd_notify(struct drm_bridge *bridge,
					  struct drm_connector *connector,
					  enum drm_connector_status status)
{
	struct meson_encoder_hdmi *encoder_hdmi = bridge_to_meson_encoder_hdmi(bridge);

	if (status == connector_status_connected) {
		const struct drm_edid *drm_edid;
		const struct edid *edid;

		drm_edid = drm_bridge_edid_read(encoder_hdmi->bridge.next_bridge,
						encoder_hdmi->connector);
		if (!drm_edid) {
			encoder_hdmi->hdr10plus_supported = false;
			encoder_hdmi->hdr10plus_app_version = 0;
			return;
		}

		/*
		 * FIXME: The CEC physical address should be set using
		 * cec_notifier_set_phys_addr(encoder_hdmi->cec_notifier,
		 * connector->display_info.source_physical_address) from a path
		 * that has read the EDID and called
		 * drm_edid_connector_update().
		 */
		edid = drm_edid_raw(drm_edid);
		if (edid && drm_edid_valid(drm_edid)) {
			size_t edid_len = (size_t)(1 + edid->extensions) * 128;

			meson_dovi_update_edid(encoder_hdmi->priv,
					       (const u8 *)edid, edid_len);
			meson_encoder_hdmi_parse_hdr10plus_edid(encoder_hdmi,
								(const u8 *)edid,
								edid_len);
		} else {
			encoder_hdmi->hdr10plus_supported = false;
			encoder_hdmi->hdr10plus_app_version = 0;
		}

		if (encoder_hdmi->cec_notifier)
			cec_notifier_set_phys_addr_from_edid(encoder_hdmi->cec_notifier,
							     edid);

		drm_edid_free(drm_edid);
	} else {
		encoder_hdmi->hdr10plus_supported = false;
		encoder_hdmi->hdr10plus_app_version = 0;
		encoder_hdmi->priv->hdr10plus_vsi_sent = false;
		meson_dovi_update_edid(encoder_hdmi->priv, NULL, 0);
		if (encoder_hdmi->bridge.next_bridge)
			dw_hdmi_bridge_clear_vsi_infoframe(encoder_hdmi->bridge.next_bridge);
		if (encoder_hdmi->cec_notifier)
			cec_notifier_phys_addr_invalidate(encoder_hdmi->cec_notifier);
	}
}

static const struct drm_bridge_funcs meson_encoder_hdmi_bridge_funcs = {
	.attach = meson_encoder_hdmi_attach,
	.detach = meson_encoder_hdmi_detach,
	.mode_valid = meson_encoder_hdmi_mode_valid,
	.hpd_notify = meson_encoder_hdmi_hpd_notify,
	.atomic_enable = meson_encoder_hdmi_atomic_enable,
	.atomic_disable = meson_encoder_hdmi_atomic_disable,
	.atomic_get_input_bus_fmts = meson_encoder_hdmi_get_inp_bus_fmts,
	.atomic_check = meson_encoder_hdmi_atomic_check,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_reset = drm_atomic_helper_bridge_reset,
};

int meson_encoder_hdmi_probe(struct meson_drm *priv)
{
	struct meson_encoder_hdmi *meson_encoder_hdmi;
	struct platform_device *pdev;
	struct device_node *remote;
	int ret;

	meson_encoder_hdmi = devm_drm_bridge_alloc(priv->dev,
						   struct meson_encoder_hdmi,
						   bridge,
						   &meson_encoder_hdmi_bridge_funcs);
	if (IS_ERR(meson_encoder_hdmi))
		return PTR_ERR(meson_encoder_hdmi);

	/* HDMI Transceiver Bridge */
	remote = of_graph_get_remote_node(priv->dev->of_node, 1, 0);
	if (!remote) {
		dev_err(priv->dev, "HDMI transceiver device is disabled");
		return 0;
	}

	meson_encoder_hdmi->bridge.next_bridge = of_drm_find_and_get_bridge(remote);
	if (!meson_encoder_hdmi->bridge.next_bridge) {
		ret = dev_err_probe(priv->dev, -EPROBE_DEFER,
				    "Failed to find HDMI transceiver bridge\n");
		goto err_put_node;
	}

	/* HDMI Encoder Bridge */
	meson_encoder_hdmi->bridge.of_node = priv->dev->of_node;
	meson_encoder_hdmi->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	meson_encoder_hdmi->bridge.interlace_allowed = true;

	drm_bridge_add(&meson_encoder_hdmi->bridge);

	meson_encoder_hdmi->priv = priv;

	/* Encoder */
	ret = drm_simple_encoder_init(priv->drm, &meson_encoder_hdmi->encoder,
				      DRM_MODE_ENCODER_TMDS);
	if (ret) {
		dev_err_probe(priv->dev, ret, "Failed to init HDMI encoder\n");
		goto err_put_node;
	}

	meson_encoder_hdmi->encoder.possible_crtcs = BIT(0);

	/* Attach HDMI Encoder Bridge to Encoder */
	ret = drm_bridge_attach(&meson_encoder_hdmi->encoder, &meson_encoder_hdmi->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret) {
		dev_err_probe(priv->dev, ret, "Failed to attach bridge\n");
		goto err_put_node;
	}

	/* Initialize & attach Bridge Connector */
	meson_encoder_hdmi->connector = drm_bridge_connector_init(priv->drm,
							&meson_encoder_hdmi->encoder);
	if (IS_ERR(meson_encoder_hdmi->connector)) {
		ret = dev_err_probe(priv->dev,
				    PTR_ERR(meson_encoder_hdmi->connector),
				    "Unable to create HDMI bridge connector\n");
		goto err_put_node;
	}

	/*
	 * We should have now in place:
	 * encoder->[hdmi encoder bridge]->[dw-hdmi bridge]->[display connector bridge]->[display connector]
	 */

	/*
	 * drm_connector_attach_max_bpc_property() requires the
	 * connector to have a state.
	 */
	drm_atomic_helper_connector_reset(meson_encoder_hdmi->connector);

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXL) ||
	    meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM) ||
	    meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		drm_connector_attach_hdr_output_metadata_property(meson_encoder_hdmi->connector);

		if (!drm_mode_create_hdmi_colorspace_property(meson_encoder_hdmi->connector,
							      BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
							      BIT(DRM_MODE_COLORIMETRY_BT2020_YCC)))
			drm_connector_attach_colorspace_property(meson_encoder_hdmi->connector);
	}

	drm_connector_attach_max_bpc_property(meson_encoder_hdmi->connector, 8,
					      meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A) ? 12 :
					      meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM) ? 10 : 8);

	/* Handle this here until handled by drm_bridge_connector_init() */
	meson_encoder_hdmi->connector->ycbcr_420_allowed = true;

	pdev = of_find_device_by_node(remote);
	of_node_put(remote);
	if (pdev) {
		struct cec_connector_info conn_info;
		struct cec_notifier *notifier;

		cec_fill_conn_info_from_drm(&conn_info, meson_encoder_hdmi->connector);

		notifier = cec_notifier_conn_register(&pdev->dev, NULL, &conn_info);
		if (!notifier) {
			put_device(&pdev->dev);
			return -ENOMEM;
		}

		meson_encoder_hdmi->cec_notifier = notifier;
	}

	priv->encoders[MESON_ENC_HDMI] = meson_encoder_hdmi;

	dev_dbg(priv->dev, "HDMI encoder initialized\n");

	return 0;

err_put_node:
	of_node_put(remote);
	return ret;
}

void meson_encoder_hdmi_update_hdr(struct meson_drm *priv,
				   struct drm_atomic_commit *state)
{
	struct meson_encoder_hdmi *encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
	struct drm_connector_state *old_conn_state, *new_conn_state;
	u8 buffer[HDMI_INFOFRAME_SIZE(DRM)];
	struct drm_crtc_state *crtc_state;
	struct hdmi_drm_infoframe frame;
	struct drm_bridge *next_bridge;
	ssize_t len;

	if (!encoder_hdmi)
		return;

	next_bridge = encoder_hdmi->bridge.next_bridge;
	if (!next_bridge || !(next_bridge->ops & DRM_BRIDGE_OP_HDMI_HDR_DRM_INFOFRAME))
		return;

	new_conn_state = drm_atomic_get_new_connector_state(state,
							    encoder_hdmi->connector);
	if (!new_conn_state || !new_conn_state->crtc)
		return;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_conn_state->crtc);
	if (!crtc_state || !crtc_state->active ||
	    drm_atomic_crtc_needs_modeset(crtc_state))
		return;

	old_conn_state = drm_atomic_get_old_connector_state(state,
							    encoder_hdmi->connector);
	if (drm_connector_atomic_hdr_metadata_equal(old_conn_state, new_conn_state))
		return;

	if (drm_hdmi_infoframe_set_hdr_metadata(&frame, new_conn_state) < 0) {
		next_bridge->funcs->hdmi_clear_hdr_drm_infoframe(next_bridge);
		return;
	}

	len = hdmi_drm_infoframe_pack(&frame, buffer, sizeof(buffer));
	if (len < 0) {
		next_bridge->funcs->hdmi_clear_hdr_drm_infoframe(next_bridge);
		return;
	}

	next_bridge->funcs->hdmi_write_hdr_drm_infoframe(next_bridge, buffer, len);
}

void meson_encoder_hdmi_update_vsi(struct meson_drm *priv,
				   const u8 *vsif, size_t len)
{
	struct meson_encoder_hdmi *encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
	struct drm_bridge *next_bridge;

	if (!encoder_hdmi || !encoder_hdmi->bridge.next_bridge)
		return;

	next_bridge = encoder_hdmi->bridge.next_bridge;
	if (vsif && len >= 7) {
		/* Do not emit HDR10+ VSIF (OUI 0x90848b) to an unsupported sink */
		if (vsif[4] == 0x8b && vsif[5] == 0x84 && vsif[6] == 0x90 &&
		    !encoder_hdmi->hdr10plus_supported) {
			dw_hdmi_bridge_clear_vsi_infoframe(next_bridge);
			return;
		}
		dw_hdmi_bridge_write_vsi_infoframe(next_bridge, vsif, len);
	} else {
		dw_hdmi_bridge_clear_vsi_infoframe(next_bridge);
	}
}

bool meson_encoder_hdmi_supports_hdr10plus(struct meson_drm *priv)
{
	struct meson_encoder_hdmi *encoder_hdmi = priv->encoders[MESON_ENC_HDMI];

	return encoder_hdmi && encoder_hdmi->hdr10plus_supported;
}

void meson_encoder_hdmi_remove(struct meson_drm *priv)
{
	struct meson_encoder_hdmi *meson_encoder_hdmi;

	if (priv->encoders[MESON_ENC_HDMI]) {
		meson_encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
		drm_bridge_remove(&meson_encoder_hdmi->bridge);
	}
}

void meson_encoder_hdmi_update_dovi_hdr(struct meson_drm *priv,
					const u8 *hdr_if, size_t len)
{
	struct meson_encoder_hdmi *encoder_hdmi = priv->encoders[MESON_ENC_HDMI];
	struct drm_bridge *next_bridge;

	if (!encoder_hdmi || !encoder_hdmi->connector)
		return;

	next_bridge = encoder_hdmi->bridge.next_bridge;
	if (!next_bridge || !(next_bridge->ops & DRM_BRIDGE_OP_HDMI_HDR_DRM_INFOFRAME))
		return;

	/* Never override userspace-provided connector HDR_OUTPUT_METADATA */
	if (encoder_hdmi->connector->state &&
	    encoder_hdmi->connector->state->hdr_output_metadata)
		return;

	if (hdr_if && len == HDMI_INFOFRAME_SIZE(DRM))
		next_bridge->funcs->hdmi_write_hdr_drm_infoframe(next_bridge,
								 hdr_if, len);
	else
		next_bridge->funcs->hdmi_clear_hdr_drm_infoframe(next_bridge);
}
