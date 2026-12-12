/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 */

#ifndef __MESON_OVERLAY_H
#define __MESON_OVERLAY_H

#include <linux/soc/amlogic/meson-vdec-sideband.h>

#include "meson_drv.h"

struct drm_plane_state;

int meson_overlay_create(struct meson_drm *priv);
int meson_overlay_vd2_create(struct meson_drm *priv);
void meson_overlay_refresh_sideband(struct drm_plane_state *plane_state);
const struct meson_vdec_frame_meta *
meson_overlay_get_sideband(const struct drm_plane_state *plane_state);

#endif /* __MESON_OVERLAY_H */
