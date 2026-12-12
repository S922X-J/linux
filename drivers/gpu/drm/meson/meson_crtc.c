// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 * Copyright (C) 2014 Endless Mobile
 *
 * Written by:
 *     Jasper St. Pierre <jstpierre@mecheye.net>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/hdmi.h>
#include <linux/moduleparam.h>
#include <linux/soc/amlogic/meson-canvas.h>
#include <linux/soc/amlogic/meson-vdec-sideband.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "meson_crtc.h"
#include "meson_dovi.h"
#include "meson_encoder_hdmi.h"
#include "meson_overlay.h"
#include "meson_plane.h"
#include "meson_registers.h"
#include "meson_venc.h"
#include "meson_viu.h"
#include "meson_rdma.h"
#include "meson_vpp.h"
#include "meson_osd_afbcd.h"

#define MESON_G12A_VIU_OFFSET		0x5ec0
#define MESON_HDR10PLUS_PAYLOAD_LEN	27
#define MESON_HDR10PLUS_VSIF_LEN	31
#define MESON_AUTO_DOVI_MISS_LIMIT	3

static bool auto_dovi = true;
module_param(auto_dovi, bool, 0644);
MODULE_PARM_DESC(auto_dovi,
		 "Automatically enable Dolby Vision and HDR10+ from VDEC sideband metadata (default: Y)");

static bool hdr10plus_prefer_dv;
module_param(hdr10plus_prefer_dv, bool, 0644);
MODULE_PARM_DESC(hdr10plus_prefer_dv,
		 "Convert HDR10+ to Dolby Vision Profile 8.1 even on HDR10+ sinks (default: N)");

/* CRTC definition */

struct meson_crtc_state {
	struct drm_crtc_state base;
	enum meson_dovi_output_mode dovi_mode;
	enum meson_dovi_output_mode effective_dovi_mode;
	bool auto_dovi_active;
	u8 auto_dovi_miss_cnt;
	struct drm_property_blob *dovi_rpu;
	struct drm_property_blob *hdr10plus_meta;
};

#define to_meson_crtc_state(x) container_of(x, struct meson_crtc_state, base)

enum meson_dovi_output_mode
meson_crtc_get_dovi_mode(const struct drm_crtc_state *state)
{
	if (!IS_ENABLED(CONFIG_DRM_MESON_DOVI) || !state)
		return MESON_DOVI_MODE_OFF;

	return to_meson_crtc_state(state)->effective_dovi_mode;
}

bool meson_crtc_is_auto_dovi(const struct drm_crtc_state *state)
{
	if (!IS_ENABLED(CONFIG_DRM_MESON_DOVI) || !state)
		return false;

	return to_meson_crtc_state(state)->auto_dovi_active;
}

struct meson_crtc {
	struct drm_crtc base;
	struct drm_pending_vblank_event *event;
	struct meson_drm *priv;
	struct drm_property *dovi_mode_prop;
	struct drm_property *dovi_rpu_prop;
	struct drm_property *hdr10plus_meta_prop;
	void (*enable_osd1)(struct meson_drm *priv);
	void (*enable_vd1)(struct meson_drm *priv);
	void (*enable_osd1_afbc)(struct meson_drm *priv);
	void (*disable_osd1_afbc)(struct meson_drm *priv);
	unsigned int viu_offset;
	bool vsync_forced;
	bool vsync_disabled;
	bool dovi_vblank_ref;
};
#define to_meson_crtc(x) container_of(x, struct meson_crtc, base)

static const struct drm_prop_enum_list meson_dovi_mode_enum_list[] = {
	{ MESON_DOVI_MODE_OFF, "off" },
	{ MESON_DOVI_MODE_TV_LED, "tv-led" },
	{ MESON_DOVI_MODE_LLDV_YUV422, "lldv-yuv422" },
	{ MESON_DOVI_MODE_LLDV_RGB444, "lldv-rgb444" },
	{ MESON_DOVI_MODE_HDR10, "hdr10" },
};

/* CRTC */

static int meson_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;

	meson_crtc->vsync_disabled = false;
	meson_venc_enable_vsync(priv);

	return 0;
}

static void meson_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;

	if (!meson_crtc->vsync_forced) {
		meson_crtc->vsync_disabled = true;
		meson_venc_disable_vsync(priv);
	}
}

static void meson_crtc_reset(struct drm_crtc *crtc)
{
	struct meson_crtc_state *state;

	if (crtc->state) {
		state = to_meson_crtc_state(crtc->state);
		drm_property_blob_put(state->dovi_rpu);
		drm_property_blob_put(state->hdr10plus_meta);
		__drm_atomic_helper_crtc_destroy_state(crtc->state);
		kfree(state);
		crtc->state = NULL;
	}

	state = kzalloc_obj(*state);
	if (!state)
		return;

	__drm_atomic_helper_crtc_reset(crtc, &state->base);
}

static struct drm_crtc_state *meson_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct meson_crtc_state *old, *copy;

	if (WARN_ON(!crtc->state))
		return NULL;

	old = to_meson_crtc_state(crtc->state);
	copy = kzalloc_obj(*copy);
	if (!copy)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &copy->base);
	copy->dovi_mode = old->dovi_mode;
	copy->effective_dovi_mode = old->effective_dovi_mode;
	copy->auto_dovi_active = old->auto_dovi_active;
	copy->auto_dovi_miss_cnt = old->auto_dovi_miss_cnt;
	copy->dovi_rpu = old->dovi_rpu ? drm_property_blob_get(old->dovi_rpu) : NULL;
	copy->hdr10plus_meta = old->hdr10plus_meta ?
			       drm_property_blob_get(old->hdr10plus_meta) : NULL;
	return &copy->base;
}

static void meson_crtc_destroy_state(struct drm_crtc *crtc,
				     struct drm_crtc_state *s)
{
	struct meson_crtc_state *state = to_meson_crtc_state(s);

	drm_property_blob_put(state->dovi_rpu);
	drm_property_blob_put(state->hdr10plus_meta);
	__drm_atomic_helper_crtc_destroy_state(s);
	kfree(state);
}

static int meson_crtc_atomic_set_property(struct drm_crtc *crtc,
					  struct drm_crtc_state *s,
					  struct drm_property *property,
					  uint64_t val)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_crtc_state *state = to_meson_crtc_state(s);
	bool replaced = false;

	if (property == meson_crtc->dovi_mode_prop) {
		state->dovi_mode = (enum meson_dovi_output_mode)val;
		return 0;
	}
	if (property == meson_crtc->dovi_rpu_prop)
		return drm_property_replace_blob_from_id(crtc->dev,
							 &state->dovi_rpu,
							 val,
							 MESON_DOVI_WORK_BUF_SIZE,
							 -1, 1, &replaced);
	if (property == meson_crtc->hdr10plus_meta_prop)
		return drm_property_replace_blob_from_id(crtc->dev,
							 &state->hdr10plus_meta,
							 val,
							 MESON_HDR10PLUS_PAYLOAD_LEN,
							 MESON_HDR10PLUS_PAYLOAD_LEN,
							 1, &replaced);
	return -EINVAL;
}

static int meson_crtc_atomic_get_property(struct drm_crtc *crtc,
					  const struct drm_crtc_state *s,
					  struct drm_property *property,
					  uint64_t *val)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	const struct meson_crtc_state *state = to_meson_crtc_state(s);

	if (property == meson_crtc->dovi_mode_prop) {
		*val = state->dovi_mode;
		return 0;
	}
	if (property == meson_crtc->dovi_rpu_prop) {
		*val = state->dovi_rpu ? state->dovi_rpu->base.id : 0;
		return 0;
	}
	if (property == meson_crtc->hdr10plus_meta_prop) {
		*val = state->hdr10plus_meta ? state->hdr10plus_meta->base.id : 0;
		return 0;
	}
	return -EINVAL;
}

static const struct drm_crtc_funcs meson_crtc_funcs = {
	.atomic_destroy_state	= meson_crtc_destroy_state,
	.atomic_duplicate_state = meson_crtc_duplicate_state,
	.atomic_set_property	= meson_crtc_atomic_set_property,
	.atomic_get_property	= meson_crtc_atomic_get_property,
	.destroy		= drm_crtc_cleanup,
	.page_flip		= drm_atomic_helper_page_flip,
	.reset			= meson_crtc_reset,
	.set_config             = drm_atomic_helper_set_config,
	.enable_vblank		= meson_crtc_enable_vblank,
	.disable_vblank		= meson_crtc_disable_vblank,
};

static void meson_g12a_crtc_atomic_enable(struct drm_crtc *crtc,
					  struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct drm_crtc_state *crtc_state = crtc->state;
	struct meson_drm *priv = meson_crtc->priv;

	DRM_DEBUG_DRIVER("\n");

	if (!crtc_state) {
		DRM_ERROR("Invalid crtc_state\n");
		return;
	}

	/* VD1 Preblend vertical start/end */
	writel(FIELD_PREP(GENMASK(11, 0), 2303),
	       priv->io_base + _REG(VPP_PREBLEND_VD1_V_START_END));

	/* Setup Blender */
	writel(crtc_state->mode.hdisplay |
	       crtc_state->mode.vdisplay << 16,
	       priv->io_base + _REG(VPP_POSTBLEND_H_SIZE));

	writel_relaxed(0 << 16 |
			(crtc_state->mode.hdisplay - 1),
			priv->io_base + _REG(VPP_OSD1_BLD_H_SCOPE));
	writel_relaxed(0 << 16 |
			(crtc_state->mode.vdisplay - 1),
			priv->io_base + _REG(VPP_OSD1_BLD_V_SCOPE));
	writel_relaxed(crtc_state->mode.hdisplay << 16 |
			crtc_state->mode.vdisplay,
			priv->io_base + _REG(VPP_OUT_H_V_SIZE));

	drm_crtc_vblank_on(crtc);
}

static void meson_crtc_atomic_enable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct drm_crtc_state *crtc_state = crtc->state;
	struct meson_drm *priv = meson_crtc->priv;

	DRM_DEBUG_DRIVER("\n");

	if (!crtc_state) {
		DRM_ERROR("Invalid crtc_state\n");
		return;
	}

	/* Enable VPP Postblend */
	writel(crtc_state->mode.hdisplay,
	       priv->io_base + _REG(VPP_POSTBLEND_H_SIZE));

	/* VD1 Preblend vertical start/end */
	writel(FIELD_PREP(GENMASK(11, 0), 2303),
			priv->io_base + _REG(VPP_PREBLEND_VD1_V_START_END));

	writel_bits_relaxed(VPP_POSTBLEND_ENABLE, VPP_POSTBLEND_ENABLE,
			    priv->io_base + _REG(VPP_MISC));

	drm_crtc_vblank_on(crtc);
}

static void meson_g12a_crtc_atomic_disable(struct drm_crtc *crtc,
					   struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;
	unsigned long flags;

	DRM_DEBUG_DRIVER("\n");

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (meson_crtc->dovi_vblank_ref) {
		meson_crtc->dovi_vblank_ref = false;
		drm_crtc_vblank_put(crtc);
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	drm_crtc_vblank_off(crtc);

	priv->viu.osd1_enabled = false;
	priv->viu.osd1_commit = false;

	priv->viu.vd1_enabled = false;
	priv->viu.vd1_commit = false;
	priv->viu.vd1_afbc = false;
	writel_relaxed(0, priv->io_base + _REG(AFBC_ENABLE));
	writel_relaxed(0, priv->io_base + _REG(VD1_AFBCD0_MISC_CTRL));

	priv->viu.vd2_enabled = false;
	priv->viu.vd2_commit = false;
	priv->viu.vd2_afbc = false;
	priv->viu.vd2_auto_el = false;
	priv->viu.vd2_disable_pending = false;
	if (priv->has_vd2_canvas) {
		writel_relaxed(0, priv->io_base + _REG(VD2_BLEND_SRC_CTRL));
		writel_relaxed(0, priv->io_base + _REG(VD2_IF0_GEN_REG + 0x17b0));
		writel_relaxed(0, priv->io_base + _REG(VD2_AFBC_ENABLE));
		writel_relaxed(0, priv->io_base + _REG(VD2_AFBCD1_MISC_CTRL));
	}

	if (priv->dovi) {
		meson_dovi_hw_disable(priv);
		if (priv->dovi->vsi_sent) {
			meson_encoder_hdmi_update_vsi(priv, NULL, 0);
			priv->dovi->vsi_sent = false;
			priv->dovi->last_vsi_len = 0;
		}
	}

	if (priv->hdr10plus_vsi_sent) {
		meson_encoder_hdmi_update_vsi(priv, NULL, 0);
		priv->hdr10plus_vsi_sent = false;
	}

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		spin_unlock_irq(&crtc->dev->event_lock);

		crtc->state->event = NULL;
	}
}

static void meson_crtc_atomic_disable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;

	DRM_DEBUG_DRIVER("\n");

	drm_crtc_vblank_off(crtc);

	priv->viu.osd1_enabled = false;
	priv->viu.osd1_commit = false;

	priv->viu.vd1_enabled = false;
	priv->viu.vd1_commit = false;
	priv->viu.vd1_afbc = false;
	writel_relaxed(0, priv->io_base + _REG(AFBC_ENABLE));
	writel_bits_relaxed(VIU_CTRL0_AFBC_TO_VD1, 0,
			    priv->io_base + _REG(VIU_MISC_CTRL0));

	/* Disable VPP Postblend */
	writel_bits_relaxed(VPP_OSD1_POSTBLEND | VPP_VD1_POSTBLEND |
			    VPP_VD1_PREBLEND | VPP_POSTBLEND_ENABLE, 0,
			    priv->io_base + _REG(VPP_MISC));

	if (priv->hdr10plus_vsi_sent) {
		meson_encoder_hdmi_update_vsi(priv, NULL, 0);
		priv->hdr10plus_vsi_sent = false;
	}

	if (crtc->state->event && !crtc->state->active) {
		spin_lock_irq(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		spin_unlock_irq(&crtc->dev->event_lock);

		crtc->state->event = NULL;
	}
}

static void meson_crtc_atomic_begin(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	unsigned long flags;

	if (crtc->state->event) {
		WARN_ON(drm_crtc_vblank_get(crtc) != 0);

		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		meson_crtc->event = crtc->state->event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
		crtc->state->event = NULL;
	}
}

static void meson_crtc_pack_hdr10plus_vsif(const u8 *payload,
					   u8 vsif[MESON_HDR10PLUS_VSIF_LEN])
{
	u8 sum = 0;
	size_t i;

	vsif[0] = HDMI_INFOFRAME_TYPE_VENDOR;
	vsif[1] = 0x01;
	vsif[2] = MESON_HDR10PLUS_PAYLOAD_LEN;
	vsif[3] = 0;
	memcpy(&vsif[4], payload, MESON_HDR10PLUS_PAYLOAD_LEN);

	for (i = 0; i < MESON_HDR10PLUS_VSIF_LEN; i++)
		sum += vsif[i];
	vsif[3] = (u8)(-sum);
}

void meson_crtc_resolve_auto_dovi(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state,
				  struct drm_crtc_state *old_crtc_state,
				  struct drm_crtc_state *new_crtc_state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;
	struct meson_crtc_state *old_m = to_meson_crtc_state(old_crtc_state);
	struct meson_crtc_state *new_m = to_meson_crtc_state(new_crtc_state);
	struct drm_plane_state *new_vd1 = NULL;
	const struct drm_plane_state *vd1_state = NULL;
	const struct meson_vdec_frame_meta *meta = NULL;
	enum meson_dovi_output_mode auto_dv_mode;
	bool sink_hdr10plus;
	bool vd1_active;

	if (!IS_ENABLED(CONFIG_DRM_MESON_DOVI)) {
		new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
		new_m->auto_dovi_active = false;
		new_m->auto_dovi_miss_cnt = 0;
		return;
	}

	/* Explicit UAPI DOVI_MODE always takes precedence */
	if (new_m->dovi_mode != MESON_DOVI_MODE_OFF) {
		new_m->effective_dovi_mode = new_m->dovi_mode;
		new_m->auto_dovi_active = false;
		new_m->auto_dovi_miss_cnt = 0;
		return;
	}

	if (!auto_dovi || !new_crtc_state->active || !priv->dovi) {
		new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
		new_m->auto_dovi_active = false;
		new_m->auto_dovi_miss_cnt = 0;
		return;
	}

	auto_dv_mode = meson_dovi_select_auto_mode(priv);
	sink_hdr10plus = meson_encoder_hdmi_supports_hdr10plus(priv);

	/* Explicit 27-byte HDR10PLUS_METADATA auto-promotes on DV-only sinks */
	if (new_m->hdr10plus_meta) {
		if (auto_dv_mode != MESON_DOVI_MODE_OFF &&
		    (!sink_hdr10plus || hdr10plus_prefer_dv)) {
			new_m->effective_dovi_mode = auto_dv_mode;
			new_m->auto_dovi_active = true;
			new_m->auto_dovi_miss_cnt = 0;
		} else {
			new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
			new_m->auto_dovi_active = false;
			new_m->auto_dovi_miss_cnt = 0;
		}
		return;
	}

	if (priv->overlay_plane) {
		new_vd1 = drm_atomic_get_new_plane_state(state,
							 priv->overlay_plane);
		vd1_state = new_vd1 ? new_vd1 : priv->overlay_plane->state;
	}

	vd1_active = vd1_state && vd1_state->crtc == crtc && vd1_state->fb;
	if (!vd1_active) {
		new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
		new_m->auto_dovi_active = false;
		new_m->auto_dovi_miss_cnt = 0;
		return;
	}

	meta = meson_overlay_get_sideband(vd1_state);
	if (meta && meta->hdr_kind == MESON_VDEC_HDR_DOVI_RPU) {
		new_m->effective_dovi_mode = auto_dv_mode;
		new_m->auto_dovi_active = (auto_dv_mode != MESON_DOVI_MODE_OFF);
		new_m->auto_dovi_miss_cnt = 0;
		return;
	}

	if (meta && meta->hdr_kind == MESON_VDEC_HDR_HDR10PLUS_T35) {
		if (auto_dv_mode != MESON_DOVI_MODE_OFF &&
		    (!sink_hdr10plus || hdr10plus_prefer_dv)) {
			new_m->effective_dovi_mode = auto_dv_mode;
			new_m->auto_dovi_active = true;
			new_m->auto_dovi_miss_cnt = 0;
		} else {
			new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
			new_m->auto_dovi_active = false;
			new_m->auto_dovi_miss_cnt = 0;
		}
		return;
	}

	/*
	 * Hold auto-DV across transient SEI-less seek frames (3-frame
	 * hysteresis) and across non-VD1 commits (e.g. OSD updates while
	 * paused) to prevent HDMI modeset bounces.
	 */
	if (old_m->auto_dovi_active && auto_dv_mode != MESON_DOVI_MODE_OFF) {
		if (!new_vd1) {
			new_m->effective_dovi_mode = old_m->effective_dovi_mode;
			new_m->auto_dovi_active = true;
			new_m->auto_dovi_miss_cnt = old_m->auto_dovi_miss_cnt;
			return;
		}
		if (old_m->auto_dovi_miss_cnt < MESON_AUTO_DOVI_MISS_LIMIT) {
			new_m->effective_dovi_mode = old_m->effective_dovi_mode;
			new_m->auto_dovi_active = true;
			new_m->auto_dovi_miss_cnt =
				old_m->auto_dovi_miss_cnt + 1;
			return;
		}
	}

	new_m->effective_dovi_mode = MESON_DOVI_MODE_OFF;
	new_m->auto_dovi_active = false;
	new_m->auto_dovi_miss_cnt = 0;
}

static bool meson_crtc_build_auto_rpu(struct meson_drm *priv,
				      const struct meson_crtc_state *mstate,
				      const struct meson_vdec_frame_meta *vd1_meta,
				      const u8 **rpu_out, size_t *rpu_len_out)
{
	struct meson_dovi_ctx *dovi = priv->dovi;
	struct meson_dovi_hdr10plus_md *md = &dovi->hdr10plus_md;
	const u8 *t35;
	int rlen;

	if (mstate->hdr10plus_meta) {
		rlen = meson_dovi_hdr10plus_vsif27_to_rpu(&dovi->hdr10plus_ctx,
							  mstate->hdr10plus_meta->data,
							  dovi->hdr10plus_rpu,
							  sizeof(dovi->hdr10plus_rpu));
		if (rlen > 0) {
			*rpu_out = dovi->hdr10plus_rpu;
			*rpu_len_out = (size_t)rlen;
		}
		return false;
	}

	if (vd1_meta && vd1_meta->hdr_kind == MESON_VDEC_HDR_DOVI_RPU) {
		*rpu_out = meson_vdec_frame_meta_payload(vd1_meta);
		*rpu_len_out = vd1_meta->payload_len;
		return false;
	}

	if (vd1_meta && vd1_meta->hdr_kind == MESON_VDEC_HDR_HDR10PLUS_T35) {
		t35 = meson_vdec_frame_meta_payload(vd1_meta);
		if (!meson_dovi_hdr10plus_parse_t35(t35, vd1_meta->payload_len,
						    md)) {
			md->has_mdcv = vd1_meta->has_mdcv;
			md->min_lum_10000 = vd1_meta->min_lum_10000;
			md->max_lum = vd1_meta->max_lum;
			md->source_min_pq = vd1_meta->source_min_pq;
			md->source_max_pq = vd1_meta->source_max_pq;
			md->has_cll = vd1_meta->has_cll;
			md->max_cll = vd1_meta->max_cll;
			md->max_fall = vd1_meta->max_fall;

			rlen = meson_dovi_hdr10plus_to_rpu(&dovi->hdr10plus_ctx,
							   md,
							   dovi->hdr10plus_rpu,
							   sizeof(dovi->hdr10plus_rpu));
			if (rlen > 0) {
				*rpu_out = dovi->hdr10plus_rpu;
				*rpu_len_out = (size_t)rlen;
			}
		}
		return false;
	}

	/* Hysteresis hold frame: keep previous DV state latched */
	return true;
}

static void meson_crtc_atomic_flush(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct meson_drm *priv = meson_crtc->priv;
	const struct meson_vdec_frame_meta *vd1_meta = NULL;

	priv->viu.osd1_commit = true;
	priv->viu.vd1_commit = true;
	priv->viu.vd2_commit = true;

	if (priv->overlay_plane && priv->overlay_plane->state &&
	    priv->overlay_plane->state->crtc == crtc &&
	    priv->overlay_plane->state->fb)
		vd1_meta = meson_overlay_get_sideband(priv->overlay_plane->state);

	if (priv->dovi && crtc->state) {
		struct meson_crtc_state *mstate = to_meson_crtc_state(crtc->state);
		enum meson_dovi_output_mode eff_mode = mstate->effective_dovi_mode;
		const u8 *rpu = NULL;
		size_t rpu_len = 0;
		bool hold_auto_frame = false;

		if (mstate->dovi_rpu) {
			rpu = mstate->dovi_rpu->data;
			rpu_len = mstate->dovi_rpu->length;
		} else if (eff_mode != MESON_DOVI_MODE_OFF &&
			   mstate->auto_dovi_active) {
			hold_auto_frame = meson_crtc_build_auto_rpu(priv,
								    mstate,
								    vd1_meta,
								    &rpu,
								    &rpu_len);
		}

		if (!hold_auto_frame) {
			u32 disp_w = crtc->state->mode.hdisplay;
			u32 disp_h = crtc->state->mode.vdisplay;
			u32 bl_w = (priv->viu.vd1_enabled &&
				    priv->viu.vpp_line_in_length) ?
				   priv->viu.vpp_line_in_length : disp_w;
			u32 bl_h = (priv->viu.vd1_enabled &&
				    priv->viu.vpp_pic_in_height) ?
				   priv->viu.vpp_pic_in_height : disp_h;
			bool el_en = priv->viu.vd2_enabled;
			bool el_half = el_en &&
				(priv->viu.vd2_width * 2 <= bl_w ||
				 priv->viu.vd2_height * 2 <= bl_h);
			u8 vsif[32];
			size_t vsif_len = 0;
			bool needs_vsync = false;
			int ret;

			ret = meson_dovi_prepare_frame(priv, eff_mode,
						       rpu, rpu_len,
						       disp_w, disp_h,
						       el_en, el_half,
						       vsif, &vsif_len,
						       &needs_vsync);
			if (ret) {
				dev_warn_ratelimited(priv->dev,
						     "dovi: prepare_frame failed (%d)\n",
						     ret);
			} else {
				if (vsif_len > 0 &&
				    vsif_len <= sizeof(priv->dovi->last_vsi)) {
					if (!priv->dovi->vsi_sent ||
					    priv->dovi->last_vsi_len != vsif_len ||
					    memcmp(priv->dovi->last_vsi, vsif,
						   vsif_len) != 0) {
						meson_encoder_hdmi_update_vsi(priv,
									      vsif,
									      vsif_len);
						memcpy(priv->dovi->last_vsi, vsif,
						       vsif_len);
						priv->dovi->last_vsi_len = vsif_len;
						priv->dovi->vsi_sent = true;
					}
					priv->hdr10plus_vsi_sent = false;
				} else if (priv->dovi->vsi_sent) {
					if (!mstate->hdr10plus_meta)
						meson_encoder_hdmi_update_vsi(priv,
									      NULL, 0);
					priv->dovi->vsi_sent = false;
					priv->dovi->last_vsi_len = 0;
				}

				if (needs_vsync && drm_crtc_vblank_get(crtc) == 0) {
					unsigned long flags;
					bool dup;

					spin_lock_irqsave(&crtc->dev->event_lock,
							  flags);
					dup = meson_crtc->dovi_vblank_ref;
					meson_crtc->dovi_vblank_ref = true;
					spin_unlock_irqrestore(&crtc->dev->event_lock,
							       flags);
					if (dup)
						drm_crtc_vblank_put(crtc);
				}
			}
		}
	}

	if (crtc->state) {
		struct drm_crtc_state *old_crtc_state =
			drm_atomic_get_old_crtc_state(state, crtc);
		const struct drm_property_blob *old_blob = old_crtc_state ?
			to_meson_crtc_state(old_crtc_state)->hdr10plus_meta :
			NULL;
		const struct drm_property_blob *new_blob =
			to_meson_crtc_state(crtc->state)->hdr10plus_meta;

		if (meson_crtc_get_dovi_mode(crtc->state) == MESON_DOVI_MODE_OFF) {
			if (new_blob) {
				if (!priv->hdr10plus_vsi_sent ||
				    old_blob != new_blob) {
					u8 vsif[MESON_HDR10PLUS_VSIF_LEN];

					meson_crtc_pack_hdr10plus_vsif(new_blob->data,
								       vsif);
					meson_encoder_hdmi_update_vsi(priv, vsif,
								      sizeof(vsif));
					priv->hdr10plus_vsi_sent = true;
				}
			} else if (auto_dovi && vd1_meta &&
				   vd1_meta->hdr_kind == MESON_VDEC_HDR_HDR10PLUS_T35 &&
				   meson_encoder_hdmi_supports_hdr10plus(priv)) {
				struct meson_dovi_hdr10plus_md md;
				const u8 *t35 =
					meson_vdec_frame_meta_payload(vd1_meta);
				u8 vsif27[MESON_HDR10PLUS_PAYLOAD_LEN];
				u8 vsif[MESON_HDR10PLUS_VSIF_LEN];

				if (!meson_dovi_hdr10plus_parse_t35(t35,
								    vd1_meta->payload_len,
								    &md) &&
				    !meson_dovi_hdr10plus_pack_vsif27(&md,
								      vsif27)) {
					meson_crtc_pack_hdr10plus_vsif(vsif27,
								       vsif);
					meson_encoder_hdmi_update_vsi(priv, vsif,
								      sizeof(vsif));
					priv->hdr10plus_vsi_sent = true;
				}
			} else if (priv->hdr10plus_vsi_sent) {
				meson_encoder_hdmi_update_vsi(priv, NULL, 0);
				priv->hdr10plus_vsi_sent = false;
			}
		} else if (priv->hdr10plus_vsi_sent) {
			priv->hdr10plus_vsi_sent = false;
		}
	}

	meson_encoder_hdmi_update_hdr(priv, state);
}

static int meson_crtc_validate_hdr10plus(const struct drm_crtc_state *crtc_state)
{
	const struct meson_crtc_state *mstate;
	const u8 *data;

	if (!crtc_state)
		return 0;

	mstate = to_meson_crtc_state(crtc_state);
	if (!mstate->hdr10plus_meta)
		return 0;

	if (IS_ENABLED(CONFIG_DRM_MESON_DOVI) &&
	    mstate->dovi_mode != MESON_DOVI_MODE_OFF)
		return -EINVAL;

	if (mstate->hdr10plus_meta->length != MESON_HDR10PLUS_PAYLOAD_LEN)
		return -EINVAL;

	data = mstate->hdr10plus_meta->data;
	/* IEEE OUI 0x90848b (HDR10+ Technologies LLC), LSB first */
	if (data[0] != 0x8b || data[1] != 0x84 || data[2] != 0x90)
		return -EINVAL;

	/* SMPTE ST 2094-40 Application Version 1 */
	if ((data[3] >> 6) != 1)
		return -EINVAL;

	/* num_bezier_curve_anchors (bits [7:4] of payload byte 14) <= 9 */
	if ((data[14] >> 4) > 9)
		return -EINVAL;

	return 0;
}

static int meson_crtc_atomic_check(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new_crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	return meson_crtc_validate_hdr10plus(new_crtc_state);
}

static int meson_g12a_crtc_atomic_check(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(crtc);
	struct drm_crtc_state *new_crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);
	int ret;

	ret = meson_crtc_validate_hdr10plus(new_crtc_state);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_DRM_MESON_DOVI) && meson_crtc->priv->dovi &&
	    new_crtc_state) {
		const struct meson_crtc_state *mstate =
			to_meson_crtc_state(new_crtc_state);
		const u8 *rpu = mstate->dovi_rpu ? mstate->dovi_rpu->data : NULL;
		size_t rpu_len = mstate->dovi_rpu ? mstate->dovi_rpu->length : 0;

		ret = meson_dovi_validate_state(meson_crtc->priv,
						mstate->dovi_mode,
						rpu, rpu_len);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct drm_crtc_helper_funcs meson_crtc_helper_funcs = {
	.atomic_check	= meson_crtc_atomic_check,
	.atomic_begin	= meson_crtc_atomic_begin,
	.atomic_flush	= meson_crtc_atomic_flush,
	.atomic_enable	= meson_crtc_atomic_enable,
	.atomic_disable	= meson_crtc_atomic_disable,
};

static const struct drm_crtc_helper_funcs meson_g12a_crtc_helper_funcs = {
	.atomic_check	= meson_g12a_crtc_atomic_check,
	.atomic_begin	= meson_crtc_atomic_begin,
	.atomic_flush	= meson_crtc_atomic_flush,
	.atomic_enable	= meson_g12a_crtc_atomic_enable,
	.atomic_disable	= meson_g12a_crtc_atomic_disable,
};

static void meson_crtc_enable_osd1(struct meson_drm *priv)
{
	writel_bits_relaxed(VPP_OSD1_POSTBLEND, VPP_OSD1_POSTBLEND,
			    priv->io_base + _REG(VPP_MISC));
}

static void meson_crtc_g12a_enable_osd1_afbc(struct meson_drm *priv)
{
	writel_relaxed(priv->viu.osd1_blk2_cfg4,
		       priv->io_base + _REG(VIU_OSD1_BLK2_CFG_W4));

	writel_bits_relaxed(OSD_MEM_LINEAR_ADDR, OSD_MEM_LINEAR_ADDR,
			    priv->io_base + _REG(VIU_OSD1_CTRL_STAT));

	writel_relaxed(priv->viu.osd1_blk1_cfg4,
		       priv->io_base + _REG(VIU_OSD1_BLK1_CFG_W4));

	meson_viu_g12a_enable_osd1_afbc(priv);

	writel_bits_relaxed(OSD_MEM_LINEAR_ADDR, OSD_MEM_LINEAR_ADDR,
			    priv->io_base + _REG(VIU_OSD1_CTRL_STAT));

	writel_bits_relaxed(OSD_MALI_SRC_EN, OSD_MALI_SRC_EN,
			    priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W0));
}

static void meson_g12a_crtc_enable_osd1(struct meson_drm *priv)
{
	writel_relaxed(priv->viu.osd_blend_din0_scope_h,
		       priv->io_base +
		       _REG(VIU_OSD_BLEND_DIN0_SCOPE_H));
	writel_relaxed(priv->viu.osd_blend_din0_scope_v,
		       priv->io_base +
		       _REG(VIU_OSD_BLEND_DIN0_SCOPE_V));
	writel_relaxed(priv->viu.osb_blend0_size,
		       priv->io_base +
		       _REG(VIU_OSD_BLEND_BLEND0_SIZE));
	writel_relaxed(priv->viu.osb_blend1_size,
		       priv->io_base +
		       _REG(VIU_OSD_BLEND_BLEND1_SIZE));
	writel_bits_relaxed(3 << 8, 3 << 8,
			    priv->io_base + _REG(OSD1_BLEND_SRC_CTRL));
}

static void meson_crtc_enable_vd1(struct meson_drm *priv)
{
	writel_bits_relaxed(VPP_VD1_PREBLEND | VPP_VD1_POSTBLEND |
			    VPP_COLOR_MNG_ENABLE,
			    VPP_VD1_PREBLEND | VPP_VD1_POSTBLEND |
			    VPP_COLOR_MNG_ENABLE,
			    priv->io_base + _REG(VPP_MISC));

	writel_bits_relaxed(VIU_CTRL0_AFBC_TO_VD1,
			    priv->viu.vd1_afbc ? VIU_CTRL0_AFBC_TO_VD1 : 0,
			    priv->io_base + _REG(VIU_MISC_CTRL0));
}

static void meson_g12a_crtc_enable_vd1(struct meson_drm *priv)
{
	writel_relaxed(VD_BLEND_PREBLD_SRC_VD1 |
		       VD_BLEND_PREBLD_PREMULT_EN |
		       VD_BLEND_POSTBLD_SRC_VD1 |
		       VD_BLEND_POSTBLD_PREMULT_EN,
		       priv->io_base + _REG(VD1_BLEND_SRC_CTRL));

	writel_relaxed(priv->viu.vd1_afbc ?
		       (VD1_AXI_SEL_AFBC | AFBC_VD1_SEL) : 0,
		       priv->io_base + _REG(VD1_AFBCD0_MISC_CTRL));
}

static void meson_crtc_commit_vd2_el(struct meson_drm *priv,
				     struct meson_crtc *meson_crtc)
{
	u32 h_end, v_end;

	if (!priv->has_vd2_canvas || !priv->viu.vd2_commit)
		return;

	if (!priv->viu.vd2_enabled) {
		if (priv->viu.vd2_disable_pending) {
			writel_relaxed(0, priv->io_base + _REG(VD2_BLEND_SRC_CTRL));
			writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
				       _REG(VD2_IF0_GEN_REG));
			writel_relaxed(0, priv->io_base + _REG(VD2_AFBC_ENABLE));
			writel_relaxed(0, priv->io_base + _REG(VD2_AFBCD1_MISC_CTRL));
			priv->viu.vd2_disable_pending = false;
		}
		priv->viu.vd2_commit = false;
		return;
	}
	priv->viu.vd2_disable_pending = false;

	if (priv->viu.vd2_afbc) {
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_GEN_REG));
		writel_relaxed(priv->viu.vd2_if0_gen_reg2,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_GEN_REG2));
		writel_relaxed(priv->viu.viu_vd2_fmt_ctrl,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VIU_VD2_FMT_CTRL));
		writel_relaxed(priv->viu.viu_vd2_fmt_w,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VIU_VD2_FMT_W));

		writel_relaxed(priv->viu.vd2_afbc_head_addr,
			       priv->io_base + _REG(VD2_AFBC_HEAD_BADDR));
		writel_relaxed(priv->viu.vd2_afbc_body_addr,
			       priv->io_base + _REG(VD2_AFBC_BODY_BADDR));
		writel_relaxed(priv->viu.vd2_afbc_mode,
			       priv->io_base + _REG(VD2_AFBC_MODE));
		writel_relaxed(priv->viu.vd2_afbc_size_in,
			       priv->io_base + _REG(VD2_AFBC_SIZE_IN));
		writel_relaxed(priv->viu.vd2_afbc_dec_def_color,
			       priv->io_base + _REG(VD2_AFBC_DEC_DEF_COLOR));
		writel_relaxed(priv->viu.vd2_afbc_conv_ctrl,
			       priv->io_base + _REG(VD2_AFBC_CONV_CTRL));
		writel_relaxed(priv->viu.vd2_afbc_size_out,
			       priv->io_base + _REG(VD2_AFBC_SIZE_OUT));
		writel_relaxed(priv->viu.vd2_afbc_vd_cfmt_ctrl,
			       priv->io_base + _REG(VD2_AFBC_VD_CFMT_CTRL));
		writel_relaxed(priv->viu.vd2_afbc_vd_cfmt_w,
			       priv->io_base + _REG(VD2_AFBC_VD_CFMT_W));
		writel_relaxed(priv->viu.vd2_afbc_mif_hor_scope,
			       priv->io_base + _REG(VD2_AFBC_MIF_HOR_SCOPE));
		writel_relaxed(priv->viu.vd2_afbc_mif_ver_scope,
			       priv->io_base + _REG(VD2_AFBC_MIF_VER_SCOPE));
		writel_relaxed(priv->viu.vd2_afbc_pixel_hor_scope,
			       priv->io_base + _REG(VD2_AFBC_PIXEL_HOR_SCOPE));
		writel_relaxed(priv->viu.vd2_afbc_pixel_ver_scope,
			       priv->io_base + _REG(VD2_AFBC_PIXEL_VER_SCOPE));
		writel_relaxed(priv->viu.vd2_afbc_vd_cfmt_h,
			       priv->io_base + _REG(VD2_AFBC_VD_CFMT_H));
		writel_relaxed(priv->viu.vd2_afbc_en,
			       priv->io_base + _REG(VD2_AFBC_ENABLE));

		writel_relaxed(VD2_AXI_SEL_AFBC | AFBC_VD2_SEL,
			       priv->io_base + _REG(VD2_AFBCD1_MISC_CTRL));
	} else {
		writel_relaxed(0, priv->io_base + _REG(VD2_AFBC_ENABLE));
		writel_relaxed(0, priv->io_base + _REG(VD2_AFBCD1_MISC_CTRL));

		switch (priv->viu.vd2_planes) {
		case 3:
			meson_canvas_config(priv->canvas, priv->canvas_id_vd2_2,
					    priv->viu.vd2_addr2,
					    priv->viu.vd2_stride2,
					    priv->viu.vd2_height2,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			fallthrough;
		case 2:
			meson_canvas_config(priv->canvas, priv->canvas_id_vd2_1,
					    priv->viu.vd2_addr1,
					    priv->viu.vd2_stride1,
					    priv->viu.vd2_height1,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			fallthrough;
		case 1:
			meson_canvas_config(priv->canvas, priv->canvas_id_vd2_0,
					    priv->viu.vd2_addr0,
					    priv->viu.vd2_stride0,
					    priv->viu.vd2_height0,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			break;
		}

		writel_relaxed(priv->viu.vd2_if0_gen_reg,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_GEN_REG));
		writel_relaxed(priv->viu.vd2_if0_gen_reg2,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_GEN_REG2));
		writel_relaxed(priv->viu.viu_vd2_fmt_ctrl,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VIU_VD2_FMT_CTRL));
		writel_relaxed(priv->viu.viu_vd2_fmt_w,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VIU_VD2_FMT_W));
		writel_relaxed(priv->viu.vd2_if0_canvas0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CANVAS0));
		writel_relaxed(priv->viu.vd2_if0_canvas0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CANVAS1));
		writel_relaxed(priv->viu.vd2_if0_luma_x0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA_X0));
		writel_relaxed(priv->viu.vd2_if0_luma_x0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA_X1));
		writel_relaxed(priv->viu.vd2_if0_luma_y0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA_Y0));
		writel_relaxed(priv->viu.vd2_if0_luma_y0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA_Y1));
		writel_relaxed(priv->viu.vd2_if0_chroma_x0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA_X0));
		writel_relaxed(priv->viu.vd2_if0_chroma_x0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA_X1));
		writel_relaxed(priv->viu.vd2_if0_chroma_y0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA_Y0));
		writel_relaxed(priv->viu.vd2_if0_chroma_y0,
			       priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA_Y1));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_RPT_LOOP));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA0_RPT_PAT));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA1_RPT_PAT));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA0_RPT_PAT));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA1_RPT_PAT));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_LUMA_PSEL));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_CHROMA_PSEL));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_RANGE_MAP_Y));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_RANGE_MAP_CB));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
			       _REG(VD2_IF0_RANGE_MAP_CR));
	}

	/*
	 * Set VD2 EL window dimensions (0..w-1, 0..h-1) and keep VD2 out of
	 * VPP postblend so raw residual pixels feed Core 1A composer directly.
	 */
	h_end = priv->viu.vd2_width ? priv->viu.vd2_width - 1 : 0;
	v_end = priv->viu.vd2_height ? priv->viu.vd2_height - 1 : 0;
	writel_relaxed(h_end, priv->io_base + _REG(VPP_BLEND_VD2_H_START_END));
	writel_relaxed(v_end, priv->io_base + _REG(VPP_BLEND_VD2_V_START_END));
	writel_relaxed(0, priv->io_base + _REG(VD2_BLEND_SRC_CTRL));

	priv->viu.vd2_commit = false;
}

void meson_crtc_irq(struct meson_drm *priv)
{
	struct meson_crtc *meson_crtc = to_meson_crtc(priv->crtc);
	unsigned long flags;

	/* Update the OSD registers */
	if (priv->viu.osd1_enabled && priv->viu.osd1_commit) {
		writel_relaxed(priv->viu.osd1_ctrl_stat,
				priv->io_base + _REG(VIU_OSD1_CTRL_STAT));
		writel_relaxed(priv->viu.osd1_ctrl_stat2,
				priv->io_base + _REG(VIU_OSD1_CTRL_STAT2));
		writel_relaxed(priv->viu.osd1_blk0_cfg[0],
				priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W0));
		writel_relaxed(priv->viu.osd1_blk0_cfg[1],
				priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W1));
		writel_relaxed(priv->viu.osd1_blk0_cfg[2],
				priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W2));
		writel_relaxed(priv->viu.osd1_blk0_cfg[3],
				priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W3));
		writel_relaxed(priv->viu.osd1_blk0_cfg[4],
				priv->io_base + _REG(VIU_OSD1_BLK0_CFG_W4));

		if (priv->viu.osd1_afbcd) {
			if (meson_crtc->enable_osd1_afbc)
				meson_crtc->enable_osd1_afbc(priv);
		} else {
			if (meson_crtc->disable_osd1_afbc)
				meson_crtc->disable_osd1_afbc(priv);
			if (priv->afbcd.ops) {
				priv->afbcd.ops->reset(priv);
				priv->afbcd.ops->disable(priv);
			}
			meson_crtc->vsync_forced = false;
		}

		writel_relaxed(priv->viu.osd_sc_ctrl0,
				priv->io_base + _REG(VPP_OSD_SC_CTRL0));
		writel_relaxed(priv->viu.osd_sc_i_wh_m1,
				priv->io_base + _REG(VPP_OSD_SCI_WH_M1));
		writel_relaxed(priv->viu.osd_sc_o_h_start_end,
				priv->io_base + _REG(VPP_OSD_SCO_H_START_END));
		writel_relaxed(priv->viu.osd_sc_o_v_start_end,
				priv->io_base + _REG(VPP_OSD_SCO_V_START_END));
		writel_relaxed(priv->viu.osd_sc_v_ini_phase,
				priv->io_base + _REG(VPP_OSD_VSC_INI_PHASE));
		writel_relaxed(priv->viu.osd_sc_v_phase_step,
				priv->io_base + _REG(VPP_OSD_VSC_PHASE_STEP));
		writel_relaxed(priv->viu.osd_sc_h_ini_phase,
				priv->io_base + _REG(VPP_OSD_HSC_INI_PHASE));
		writel_relaxed(priv->viu.osd_sc_h_phase_step,
				priv->io_base + _REG(VPP_OSD_HSC_PHASE_STEP));
		writel_relaxed(priv->viu.osd_sc_h_ctrl0,
				priv->io_base + _REG(VPP_OSD_HSC_CTRL0));
		writel_relaxed(priv->viu.osd_sc_v_ctrl0,
				priv->io_base + _REG(VPP_OSD_VSC_CTRL0));

		if (!priv->viu.osd1_afbcd)
			meson_canvas_config(priv->canvas, priv->canvas_id_osd1,
					    priv->viu.osd1_addr,
					    priv->viu.osd1_stride,
					    priv->viu.osd1_height,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR, 0);

		/* Enable OSD1 */
		if (meson_crtc->enable_osd1)
			meson_crtc->enable_osd1(priv);

		if (priv->viu.osd1_afbcd) {
			priv->afbcd.ops->reset(priv);
			priv->afbcd.ops->setup(priv);
			priv->afbcd.ops->enable(priv);
			meson_crtc->vsync_forced = true;
		}

		priv->viu.osd1_commit = false;
	}

	/* Update the VD1 registers */
	if (priv->viu.vd1_enabled && priv->viu.vd1_commit) {

		if (priv->viu.vd1_afbc) {
			writel_relaxed(priv->viu.vd1_afbc_head_addr,
				       priv->io_base +
				       _REG(AFBC_HEAD_BADDR));
			writel_relaxed(priv->viu.vd1_afbc_body_addr,
				       priv->io_base +
				       _REG(AFBC_BODY_BADDR));
			writel_relaxed(priv->viu.vd1_afbc_mode,
				       priv->io_base +
				       _REG(AFBC_MODE));
			writel_relaxed(priv->viu.vd1_afbc_size_in,
				       priv->io_base +
				       _REG(AFBC_SIZE_IN));
			writel_relaxed(priv->viu.vd1_afbc_dec_def_color,
				       priv->io_base +
				       _REG(AFBC_DEC_DEF_COLOR));
			writel_relaxed(priv->viu.vd1_afbc_conv_ctrl,
				       priv->io_base +
				       _REG(AFBC_CONV_CTRL));
			writel_relaxed(priv->viu.vd1_afbc_size_out,
				       priv->io_base +
				       _REG(AFBC_SIZE_OUT));
			writel_relaxed(priv->viu.vd1_afbc_vd_cfmt_ctrl,
				       priv->io_base +
				       _REG(AFBC_VD_CFMT_CTRL));
			writel_relaxed(priv->viu.vd1_afbc_vd_cfmt_w,
				       priv->io_base +
				       _REG(AFBC_VD_CFMT_W));
			writel_relaxed(priv->viu.vd1_afbc_mif_hor_scope,
				       priv->io_base +
				       _REG(AFBC_MIF_HOR_SCOPE));
			writel_relaxed(priv->viu.vd1_afbc_mif_ver_scope,
				       priv->io_base +
				       _REG(AFBC_MIF_VER_SCOPE));
			writel_relaxed(priv->viu.vd1_afbc_pixel_hor_scope,
				       priv->io_base +
				       _REG(AFBC_PIXEL_HOR_SCOPE));
			writel_relaxed(priv->viu.vd1_afbc_pixel_ver_scope,
				       priv->io_base +
				       _REG(AFBC_PIXEL_VER_SCOPE));
			writel_relaxed(priv->viu.vd1_afbc_vd_cfmt_h,
				       priv->io_base +
				       _REG(AFBC_VD_CFMT_H));
			writel_relaxed(priv->viu.vd1_afbc_en,
				       priv->io_base +
				       _REG(AFBC_ENABLE));
		} else {
			switch (priv->viu.vd1_planes) {
			case 3:
				meson_canvas_config(priv->canvas,
						    priv->canvas_id_vd1_2,
						    priv->viu.vd1_addr2,
						    priv->viu.vd1_stride2,
						    priv->viu.vd1_height2,
						    MESON_CANVAS_WRAP_NONE,
						    MESON_CANVAS_BLKMODE_LINEAR,
						    MESON_CANVAS_ENDIAN_SWAP64);
				fallthrough;
			case 2:
				meson_canvas_config(priv->canvas,
						    priv->canvas_id_vd1_1,
						    priv->viu.vd1_addr1,
						    priv->viu.vd1_stride1,
						    priv->viu.vd1_height1,
						    MESON_CANVAS_WRAP_NONE,
						    MESON_CANVAS_BLKMODE_LINEAR,
						    MESON_CANVAS_ENDIAN_SWAP64);
				fallthrough;
			case 1:
				meson_canvas_config(priv->canvas,
						    priv->canvas_id_vd1_0,
						    priv->viu.vd1_addr0,
						    priv->viu.vd1_stride0,
						    priv->viu.vd1_height0,
						    MESON_CANVAS_WRAP_NONE,
						    MESON_CANVAS_BLKMODE_LINEAR,
						    MESON_CANVAS_ENDIAN_SWAP64);
			}

			writel_relaxed(0, priv->io_base + _REG(AFBC_ENABLE));
			if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A))
				writel_relaxed(0, priv->io_base +
					       _REG(VD1_AFBCD0_MISC_CTRL));
		}

		writel_relaxed(priv->viu.vd1_if0_gen_reg,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_GEN_REG));
		writel_relaxed(priv->viu.vd1_if0_gen_reg2,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_GEN_REG2));
		writel_relaxed(priv->viu.viu_vd1_fmt_ctrl,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VIU_VD1_FMT_CTRL));
		writel_relaxed(priv->viu.viu_vd1_fmt_w,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VIU_VD1_FMT_W));
		writel_relaxed(priv->viu.vd1_if0_canvas0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CANVAS0));
		writel_relaxed(priv->viu.vd1_if0_canvas0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CANVAS1));
		writel_relaxed(priv->viu.vd1_if0_luma_x0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA_X0));
		writel_relaxed(priv->viu.vd1_if0_luma_x0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA_X1));
		writel_relaxed(priv->viu.vd1_if0_luma_y0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA_Y0));
		writel_relaxed(priv->viu.vd1_if0_luma_y0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA_Y1));
		writel_relaxed(priv->viu.vd1_if0_chroma_x0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA_X0));
		writel_relaxed(priv->viu.vd1_if0_chroma_x0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA_X1));
		writel_relaxed(priv->viu.vd1_if0_chroma_y0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA_Y0));
		writel_relaxed(priv->viu.vd1_if0_chroma_y0,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA_Y1));
		writel_relaxed(priv->viu.vd1_if0_repeat_loop,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_RPT_LOOP));
		writel_relaxed(priv->viu.vd1_if0_luma0_rpt_pat,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA0_RPT_PAT));
		writel_relaxed(priv->viu.vd1_if0_luma0_rpt_pat,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA1_RPT_PAT));
		writel_relaxed(priv->viu.vd1_if0_chroma0_rpt_pat,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA0_RPT_PAT));
		writel_relaxed(priv->viu.vd1_if0_chroma0_rpt_pat,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA1_RPT_PAT));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_LUMA_PSEL));
		writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_CHROMA_PSEL));
		if (!priv->has_vd2_canvas) {
			writel_relaxed(priv->viu.vd1_if0_gen_reg,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_GEN_REG));
			writel_relaxed(priv->viu.viu_vd1_fmt_ctrl,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VIU_VD2_FMT_CTRL));
			writel_relaxed(priv->viu.viu_vd1_fmt_w,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VIU_VD2_FMT_W));
			writel_relaxed(priv->viu.vd1_if0_canvas0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CANVAS0));
			writel_relaxed(priv->viu.vd1_if0_canvas0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CANVAS1));
			writel_relaxed(priv->viu.vd1_if0_luma_x0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA_X0));
			writel_relaxed(priv->viu.vd1_if0_luma_x0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA_X1));
			writel_relaxed(priv->viu.vd1_if0_luma_y0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA_Y0));
			writel_relaxed(priv->viu.vd1_if0_luma_y0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA_Y1));
			writel_relaxed(priv->viu.vd1_if0_chroma_x0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA_X0));
			writel_relaxed(priv->viu.vd1_if0_chroma_x0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA_X1));
			writel_relaxed(priv->viu.vd1_if0_chroma_y0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA_Y0));
			writel_relaxed(priv->viu.vd1_if0_chroma_y0,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA_Y1));
			writel_relaxed(priv->viu.vd1_if0_repeat_loop,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_RPT_LOOP));
			writel_relaxed(priv->viu.vd1_if0_luma0_rpt_pat,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA0_RPT_PAT));
			writel_relaxed(priv->viu.vd1_if0_luma0_rpt_pat,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA1_RPT_PAT));
			writel_relaxed(priv->viu.vd1_if0_chroma0_rpt_pat,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA0_RPT_PAT));
			writel_relaxed(priv->viu.vd1_if0_chroma0_rpt_pat,
					priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA1_RPT_PAT));
			writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_LUMA_PSEL));
			writel_relaxed(0, priv->io_base + meson_crtc->viu_offset +
					_REG(VD2_IF0_CHROMA_PSEL));
		}
		writel_relaxed(priv->viu.vd1_range_map_y,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_RANGE_MAP_Y));
		writel_relaxed(priv->viu.vd1_range_map_cb,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_RANGE_MAP_CB));
		writel_relaxed(priv->viu.vd1_range_map_cr,
				priv->io_base + meson_crtc->viu_offset +
				_REG(VD1_IF0_RANGE_MAP_CR));
		{
			u32 sc_misc = VPP_VSC_BANK_LENGTH(4) |
				      VPP_HSC_BANK_LENGTH(4) |
				      VPP_SC_VD_EN_ENABLE;

			if (priv->viu.vd1_interlace ||
			    priv->viu.vpp_hsc_start_phase_step != BIT(24) ||
			    priv->viu.vpp_vsc_start_phase_step != BIT(24))
				sc_misc |= VPP_SC_TOP_EN_ENABLE |
					   VPP_SC_HSC_EN_ENABLE |
					   VPP_SC_VSC_EN_ENABLE;

			writel_relaxed(sc_misc,
				       priv->io_base + _REG(VPP_SC_MISC));
		}
		writel_relaxed(priv->viu.vpp_pic_in_height,
				priv->io_base + _REG(VPP_PIC_IN_HEIGHT));
		writel_relaxed(priv->viu.vpp_postblend_vd1_h_start_end,
			priv->io_base + _REG(VPP_POSTBLEND_VD1_H_START_END));
		writel_relaxed(priv->viu.vpp_postblend_vd1_v_start_end,
			priv->io_base + _REG(VPP_POSTBLEND_VD1_V_START_END));
		if (!priv->has_vd2_canvas) {
			writel_relaxed(priv->viu.vpp_blend_vd2_h_start_end,
				priv->io_base + _REG(VPP_BLEND_VD2_H_START_END));
			writel_relaxed(priv->viu.vpp_blend_vd2_v_start_end,
				priv->io_base + _REG(VPP_BLEND_VD2_V_START_END));
		}
		writel_relaxed(priv->viu.vpp_hsc_region12_startp,
				priv->io_base + _REG(VPP_HSC_REGION12_STARTP));
		writel_relaxed(priv->viu.vpp_hsc_region34_startp,
				priv->io_base + _REG(VPP_HSC_REGION34_STARTP));
		writel_relaxed(priv->viu.vpp_hsc_region4_endp,
				priv->io_base + _REG(VPP_HSC_REGION4_ENDP));
		writel_relaxed(priv->viu.vpp_hsc_start_phase_step,
				priv->io_base + _REG(VPP_HSC_START_PHASE_STEP));
		writel_relaxed(priv->viu.vpp_hsc_region1_phase_slope,
			priv->io_base + _REG(VPP_HSC_REGION1_PHASE_SLOPE));
		writel_relaxed(priv->viu.vpp_hsc_region3_phase_slope,
			priv->io_base + _REG(VPP_HSC_REGION3_PHASE_SLOPE));
		writel_relaxed(priv->viu.vpp_line_in_length,
				priv->io_base + _REG(VPP_LINE_IN_LENGTH));
		writel_relaxed(priv->viu.vpp_preblend_h_size,
				priv->io_base + _REG(VPP_PREBLEND_H_SIZE));
		writel_relaxed(priv->viu.vpp_vsc_region12_startp,
				priv->io_base + _REG(VPP_VSC_REGION12_STARTP));
		writel_relaxed(priv->viu.vpp_vsc_region34_startp,
				priv->io_base + _REG(VPP_VSC_REGION34_STARTP));
		writel_relaxed(priv->viu.vpp_vsc_region4_endp,
				priv->io_base + _REG(VPP_VSC_REGION4_ENDP));
		writel_relaxed(priv->viu.vpp_vsc_start_phase_step,
				priv->io_base + _REG(VPP_VSC_START_PHASE_STEP));
		writel_relaxed(priv->viu.vpp_vsc_ini_phase,
				priv->io_base + _REG(VPP_VSC_INI_PHASE));
		writel_relaxed(priv->viu.vpp_vsc_phase_ctrl,
				priv->io_base + _REG(VPP_VSC_PHASE_CTRL));
		writel_relaxed(priv->viu.vpp_hsc_phase_ctrl,
				priv->io_base + _REG(VPP_HSC_PHASE_CTRL));
		writel_relaxed(0x42, priv->io_base + _REG(VPP_SCALE_COEF_IDX));

		/* Enable VD1 */
		if (meson_crtc->enable_vd1)
			meson_crtc->enable_vd1(priv);

		priv->viu.vd1_commit = false;
	}

	meson_crtc_commit_vd2_el(priv, meson_crtc);
	meson_dovi_hw_commit_vsync(priv);

	if (meson_crtc->vsync_disabled)
		return;

	drm_crtc_handle_vblank(priv->crtc);

	spin_lock_irqsave(&priv->drm->event_lock, flags);
	if (meson_crtc->event) {
		drm_crtc_send_vblank_event(priv->crtc, meson_crtc->event);
		drm_crtc_vblank_put(priv->crtc);
		meson_crtc->event = NULL;
	}
	if (meson_crtc->dovi_vblank_ref && !meson_dovi_needs_vsync_rearm(priv)) {
		meson_crtc->dovi_vblank_ref = false;
		drm_crtc_vblank_put(priv->crtc);
	}
	spin_unlock_irqrestore(&priv->drm->event_lock, flags);
}

static void meson_crtc_attach_dovi_props(struct meson_drm *priv,
					 struct meson_crtc *meson_crtc)
{
	struct drm_crtc *crtc = &meson_crtc->base;

	if (!IS_ENABLED(CONFIG_DRM_MESON_DOVI))
		return;

	meson_crtc->dovi_mode_prop =
		drm_property_create_enum(priv->drm, DRM_MODE_PROP_ATOMIC,
					 "DOVI_OUTPUT_MODE",
					 meson_dovi_mode_enum_list,
					 ARRAY_SIZE(meson_dovi_mode_enum_list));
	if (meson_crtc->dovi_mode_prop)
		drm_object_attach_property(&crtc->base,
					   meson_crtc->dovi_mode_prop,
					   MESON_DOVI_MODE_OFF);

	meson_crtc->dovi_rpu_prop =
		drm_property_create(priv->drm,
				    DRM_MODE_PROP_BLOB | DRM_MODE_PROP_ATOMIC,
				    "DOVI_RPU_METADATA", 0);
	if (meson_crtc->dovi_rpu_prop)
		drm_object_attach_property(&crtc->base,
					   meson_crtc->dovi_rpu_prop, 0);
}

int meson_crtc_create(struct meson_drm *priv)
{
	struct meson_crtc *meson_crtc;
	struct drm_crtc *crtc;
	int ret;

	meson_crtc = devm_kzalloc(priv->drm->dev, sizeof(*meson_crtc),
				  GFP_KERNEL);
	if (!meson_crtc)
		return -ENOMEM;

	meson_crtc->priv = priv;
	crtc = &meson_crtc->base;
	ret = drm_crtc_init_with_planes(priv->drm, crtc,
					priv->primary_plane, NULL,
					&meson_crtc_funcs, "meson_crtc");
	if (ret) {
		dev_err(priv->drm->dev, "Failed to init CRTC\n");
		return ret;
	}

	if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_G12A)) {
		meson_crtc->enable_osd1 = meson_g12a_crtc_enable_osd1;
		meson_crtc->enable_vd1 = meson_g12a_crtc_enable_vd1;
		meson_crtc->viu_offset = MESON_G12A_VIU_OFFSET;
		meson_crtc->enable_osd1_afbc =
					meson_crtc_g12a_enable_osd1_afbc;
		meson_crtc->disable_osd1_afbc =
					meson_viu_g12a_disable_osd1_afbc;
		drm_crtc_helper_add(crtc, &meson_g12a_crtc_helper_funcs);
		meson_crtc_attach_dovi_props(priv, meson_crtc);
	} else {
		meson_crtc->enable_osd1 = meson_crtc_enable_osd1;
		meson_crtc->enable_vd1 = meson_crtc_enable_vd1;
		if (meson_vpu_is_compatible(priv, VPU_COMPATIBLE_GXM)) {
			meson_crtc->enable_osd1_afbc =
					meson_viu_gxm_enable_osd1_afbc;
			meson_crtc->disable_osd1_afbc =
					meson_viu_gxm_disable_osd1_afbc;
		}
		drm_crtc_helper_add(crtc, &meson_crtc_helper_funcs);
	}

	meson_crtc->hdr10plus_meta_prop =
		drm_property_create(priv->drm,
				    DRM_MODE_PROP_BLOB | DRM_MODE_PROP_ATOMIC,
				    "HDR10PLUS_METADATA", 0);
	if (meson_crtc->hdr10plus_meta_prop)
		drm_object_attach_property(&crtc->base,
					   meson_crtc->hdr10plus_meta_prop, 0);

	priv->crtc = crtc;

	return 0;
}
