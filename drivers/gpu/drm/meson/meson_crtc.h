/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2016 BayLibre, SAS
 * Author: Neil Armstrong <narmstrong@baylibre.com>
 * Copyright (C) 2014 Endless Mobile
 *
 * Written by:
 *     Jasper St. Pierre <jstpierre@mecheye.net>
 */

#ifndef __MESON_CRTC_H
#define __MESON_CRTC_H

#include "meson_dovi.h"
#include "meson_drv.h"

struct drm_atomic_commit;
struct drm_crtc;
struct drm_crtc_state;

int meson_crtc_create(struct meson_drm *priv);
enum meson_dovi_output_mode
meson_crtc_get_dovi_mode(const struct drm_crtc_state *state);
bool meson_crtc_is_auto_dovi(const struct drm_crtc_state *state);
void meson_crtc_resolve_auto_dovi(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state,
				  struct drm_crtc_state *old_crtc_state,
				  struct drm_crtc_state *new_crtc_state);

void meson_crtc_irq(struct meson_drm *priv);

#endif /* __MESON_CRTC_H */
