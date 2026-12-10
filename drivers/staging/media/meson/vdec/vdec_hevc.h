/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 Maxime Jourdan <maxi.jourdan@wanadoo.fr>
 */

#ifndef __MESON_VDEC_VDEC_HEVC_H_
#define __MESON_VDEC_VDEC_HEVC_H_

#include "vdec.h"

extern struct amvdec_ops vdec_hevc_ops;

int vdec_hevc_multi_start(struct amvdec_session *sess);
void vdec_hevc_multi_stop(struct amvdec_session *sess);
void vdec_hevc_reset_core(struct amvdec_core *core);
void vdec_hevc_stop_amrisc(struct amvdec_core *core);
void vdec_hevc_start_amrisc(struct amvdec_core *core);

#endif
