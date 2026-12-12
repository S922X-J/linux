// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room integer-only SMPTE ST 2094-40 (HDR10+) parser and
 * Dolby Vision Profile 8.1 (CMv2.9, 2-L2) RPU synthesizer for drm/meson.
 *
 * Uses zero floating-point arithmetic and <512 B stack per call.
 */

#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "meson_dovi.h"

/*
 * Compile-time Q16 3x15 pseudoinverse (A^T A)^-1 A^T for basis
 * {1, u - 1/2, u * (1 - u)} at fixed nodes u_k = k / 16 (k = 1..15).
 */
static const s32 k_l2_pinv_offset_q16[15] = {
	26214, 16852, 8930, 2449, -2593, -6194, -8354, -9074,
	-8354, -6194, -2593, 2449, 8930, 16852, 26214
};

static const s32 k_l2_pinv_slope_q16[15] = {
	-26214, -22469, -18725, -14980, -11235, -7490, -3745, 0,
	3745, 7490, 11235, 14980, 18725, 22469, 26214
};

static const s32 k_l2_pinv_power_q16[15] = {
	-123362, -70493, -25757, 10845, 39313, 59648, 71848, 75915,
	71848, 59648, 39313, 10845, -25757, -70493, -123362
};

/* Standard BT.2020 limited-range Profile 8.1 DM matrices */
static const s16 k_p81_ycc_to_rgb_q13[9] = {
	9574, 0, 13802,
	9574, -1540, -5348,
	9574, 17610, 0
};

static const u32 k_p81_ycc_to_rgb_off[3] = {
	BIT(24), BIT(27), BIT(27)
};

static const s16 k_p81_rgb_to_lms_q14[9] = {
	7222, 8771, 390,
	2654, 12430, 1300,
	0, 422, 15962
};

static const u8 k_vsif27_pcts[9] = {
	1u, 5u, 10u, 25u, 50u, 75u, 90u, 95u, 99u
};

struct h10p_br {
	const u8 *data;
	size_t bit_len;
	size_t bit_pos;
	bool error;
};

static u32 br_read_u(struct h10p_br *br, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	if (n == 0u)
		return 0u;
	if (n > 32u || br->bit_pos + n > br->bit_len) {
		br->error = true;
		return 0u;
	}
	for (i = 0; i < n; i++) {
		size_t p = br->bit_pos++;
		u8 bit = (br->data[p >> 3] >> (7u - (p & 7u))) & 1u;

		val = (val << 1) | bit;
	}
	return val;
}

static void br_skip(struct h10p_br *br, size_t n)
{
	if (br->bit_pos + n > br->bit_len) {
		br->error = true;
		br->bit_pos = br->bit_len;
		return;
	}
	br->bit_pos += n;
}

struct h10p_bw {
	u8 *data;
	size_t cap_bytes;
	size_t bit_pos;
	bool error;
};

static void bw_write_bit(struct h10p_bw *bw, unsigned int bit)
{
	size_t byte_idx = bw->bit_pos >> 3;
	unsigned int shift = 7u - (unsigned int)(bw->bit_pos & 7u);

	if (byte_idx >= bw->cap_bytes) {
		bw->error = true;
		return;
	}
	if (bit)
		bw->data[byte_idx] |= (u8)(1u << shift);
	bw->bit_pos++;
}

static void bw_write_u(struct h10p_bw *bw, u32 val, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		bw_write_bit(bw, (val >> (n - 1u - i)) & 1u);
}

static void bw_write_ue(struct h10p_bw *bw, u32 val)
{
	u32 code = val + 1u;
	u32 tmp = code;
	unsigned int bits = 0, i;

	while (tmp > 1u) {
		tmp >>= 1;
		bits++;
	}
	for (i = 0; i < bits; i++)
		bw_write_bit(bw, 0u);
	bw_write_u(bw, code, bits + 1u);
}

static void bw_write_se(struct h10p_bw *bw, s32 val)
{
	u32 mapped;

	if (val <= 0)
		mapped = (u32)(-2 * (s64)val);
	else
		mapped = (u32)(2 * (s64)val - 1);
	bw_write_ue(bw, mapped);
}

static void bw_align_byte(struct h10p_bw *bw)
{
	while (bw->bit_pos & 7u)
		bw_write_bit(bw, 0u);
}

static u16 pq12_from_01_nits(u32 nits_01)
{
	u64 q18;

	if (nits_01 == 0u)
		return 0u;
	if (nits_01 >= 100000u)
		return 4095u;
	q18 = div_u64((u64)nits_01 * 262144ull + 5ull, 10u);
	return meson_dovi_l_to_pq12((u32)q18);
}

static u16 pq12_from_0001_nits(u32 nits_0001)
{
	u64 q18;

	if (nits_0001 == 0u)
		return 0u;
	if (nits_0001 >= 100000000u)
		return 4095u;
	q18 = div_u64((u64)nits_0001 * 262144ull + 5000ull, 10000u);
	return meson_dovi_l_to_pq12((u32)q18);
}

static u16 u16_abs_diff(u16 a, u16 b)
{
	return (a > b) ? (u16)(a - b) : (u16)(b - a);
}

void meson_dovi_hdr10plus_ctx_init(struct meson_dovi_hdr10plus_ctx *ctx)
{
	if (ctx)
		memset(ctx, 0, sizeof(*ctx));
}

int meson_dovi_hdr10plus_parse_t35(const u8 *buf, size_t len,
				   struct meson_dovi_hdr10plus_md *out)
{
	struct h10p_br br;
	u32 country, provider, oriented, app_id, app_ver, num_win;
	u32 w, i;

	if (!buf || !out || len < 16u)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	br.data = buf;
	br.bit_len = len * 8u;
	br.bit_pos = 0u;
	br.error = false;

	country = br_read_u(&br, 8);
	provider = br_read_u(&br, 16);
	oriented = br_read_u(&br, 16);
	app_id = br_read_u(&br, 8);
	app_ver = br_read_u(&br, 8);
	if (br.error)
		return -EINVAL;
	if (country != 0xb5u || provider != 0x003cu || oriented != 0x0001u ||
	    app_id != 0x04u || app_ver > 1u)
		return -EBADMSG;

	num_win = br_read_u(&br, 2);
	if (br.error || num_win < 1u || num_win > 3u)
		return -EINVAL;

	/* Skip secondary window geometry (ST 2094-40 Table 1: 153 bits each) */
	for (w = 1u; w < num_win; w++) {
		br_skip(&br, 153u);
		if (br.error)
			return -EINVAL;
	}

	out->target_display_max_lum_0001 = br_read_u(&br, 27);
	/* Normalize 1 cd/m^2 target luminance encodings to 0.0001 cd/m^2 */
	if (out->target_display_max_lum_0001 > 0u &&
	    out->target_display_max_lum_0001 <= 10000u)
		out->target_display_max_lum_0001 *= 10000u;
	if (br_read_u(&br, 1)) {
		u32 rows = br_read_u(&br, 5);
		u32 cols = br_read_u(&br, 5);

		br_skip(&br, (size_t)rows * (size_t)cols * 4u);
	}
	if (br.error)
		return -EINVAL;

	for (w = 0u; w < num_win; w++) {
		u32 maxscl[3], avg, ndist;

		maxscl[0] = br_read_u(&br, 17);
		maxscl[1] = br_read_u(&br, 17);
		maxscl[2] = br_read_u(&br, 17);
		avg = br_read_u(&br, 17);
		ndist = br_read_u(&br, 4);
		if (br.error)
			return -EINVAL;

		if (w == 0u) {
			out->maxscl_01[0] = maxscl[0];
			out->maxscl_01[1] = maxscl[1];
			out->maxscl_01[2] = maxscl[2];
			out->avg_maxrgb_01 = avg;
			out->num_dist = min_t(u32, ndist,
					      MESON_DOVI_HDR10PLUS_MAX_DIST);
		}
		for (i = 0u; i < ndist; i++) {
			u32 pct = br_read_u(&br, 7);
			u32 val = br_read_u(&br, 17);

			if (w == 0u && i < MESON_DOVI_HDR10PLUS_MAX_DIST) {
				out->dist_pct[i] = (u8)pct;
				out->dist_val_01[i] = val;
			}
		}
		br_skip(&br, 10u);
		if (br.error)
			return -EINVAL;
	}

	if (br_read_u(&br, 1)) {
		u32 rows = br_read_u(&br, 5);
		u32 cols = br_read_u(&br, 5);

		br_skip(&br, (size_t)rows * (size_t)cols * 4u);
	}
	if (br.error)
		return -EINVAL;

	for (w = 0u; w < num_win; w++) {
		if (br_read_u(&br, 1)) {
			u32 kx = br_read_u(&br, 12);
			u32 ky = br_read_u(&br, 12);
			u32 nanc = br_read_u(&br, 4);

			if (w == 0u) {
				out->tone_mapping_flag = true;
				out->knee_x_12 = (u16)kx;
				out->knee_y_12 = (u16)ky;
				out->num_anchors =
					min_t(u32, nanc,
					      MESON_DOVI_HDR10PLUS_MAX_ANCHORS);
			}
			for (i = 0u; i < nanc; i++) {
				u32 a = br_read_u(&br, 10);

				if (w == 0u && i < MESON_DOVI_HDR10PLUS_MAX_ANCHORS)
					out->anchors_10[i] = (u16)a;
			}
		}
		if (br_read_u(&br, 1)) {
			u32 wgt = br_read_u(&br, 6);

			if (w == 0u) {
				out->color_sat_flag = true;
				out->color_sat_weight = (u8)wgt;
			}
		}
		if (br.error)
			return -EINVAL;
	}

	return 0;
}

int meson_dovi_hdr10plus_parse_vsif27(const u8 buf[27],
				      struct meson_dovi_hdr10plus_md *out)
{
	u32 app_ver, tgt_nits, nanc, kx, ky, max_val = 0u, i;

	if (!buf || !out)
		return -EINVAL;
	if (buf[0] != 0x8bu || buf[1] != 0x84u || buf[2] != 0x90u)
		return -EBADMSG;

	app_ver = (buf[3] >> 6) & 0x03u;
	if (app_ver != 1u)
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	tgt_nits = ((u32)(buf[3] >> 1) & 0x1fu) * 32u;
	out->target_display_max_lum_0001 = tgt_nits * 10000u;
	out->avg_maxrgb_01 = (u32)buf[4] * 160u;

	out->num_dist = 9u;
	for (i = 0u; i < 9u; i++) {
		u32 v01 = (u32)buf[5u + i] * 160u;

		out->dist_pct[i] = k_vsif27_pcts[i];
		out->dist_val_01[i] = v01;
		if (v01 > max_val)
			max_val = v01;
	}
	out->maxscl_01[0] = max_val;
	out->maxscl_01[1] = max_val;
	out->maxscl_01[2] = max_val;

	nanc = min_t(u32, (buf[14] >> 4) & 0x0fu, 9u);
	kx = (((u32)(buf[14] & 0x0fu) << 6) | ((u32)buf[15] >> 2));
	ky = (((u32)(buf[15] & 0x03u) << 8) | (u32)buf[16]);

	out->tone_mapping_flag = nanc > 0u;
	out->knee_x_12 = (u16)(kx << 2);
	out->knee_y_12 = (u16)(ky << 2);
	out->num_anchors = (u8)nanc;
	for (i = 0u; i < nanc; i++)
		out->anchors_10[i] = (u16)((u32)buf[17u + i] << 2);

	return 0;
}

int meson_dovi_hdr10plus_pack_vsif27(const struct meson_dovi_hdr10plus_md *md,
				     u8 out[27])
{
	u32 tgt32, avg16, nanc, kx10, ky10, i;

	if (!md || !out)
		return -EINVAL;

	memset(out, 0, 27u);
	out[0] = 0x8bu;
	out[1] = 0x84u;
	out[2] = 0x90u;

	tgt32 = min_t(u32, (md->target_display_max_lum_0001 + 160000u) / 320000u,
		      31u);
	out[3] = (u8)((1u << 6) | (tgt32 << 1));

	avg16 = min_t(u32, (md->avg_maxrgb_01 + 80u) / 160u, 255u);
	out[4] = (u8)avg16;

	for (i = 0u; i < 9u; i++) {
		u32 v01 = (i < md->num_dist) ? md->dist_val_01[i] :
					       md->avg_maxrgb_01;

		out[5u + i] = (u8)min_t(u32, (v01 + 80u) / 160u, 255u);
	}

	nanc = md->tone_mapping_flag ? min_t(u32, md->num_anchors, 9u) : 0u;
	kx10 = min_t(u32, (md->knee_x_12 + 2u) >> 2, 1023u);
	ky10 = min_t(u32, (md->knee_y_12 + 2u) >> 2, 1023u);

	out[14] = (u8)((nanc << 4) | ((kx10 >> 6) & 0x0fu));
	out[15] = (u8)(((kx10 & 0x3fu) << 2) | ((ky10 >> 8) & 0x03u));
	out[16] = (u8)(ky10 & 0xffu);

	for (i = 0u; i < nanc; i++)
		out[17u + i] = (u8)min_t(u32, (md->anchors_10[i] + 2u) >> 2, 255u);

	return 0;
}

static void compute_l1_pq12(const struct meson_dovi_hdr10plus_md *md,
			    u16 src_min_pq,
			    u16 *out_min, u16 *out_max, u16 *out_avg)
{
	u32 peak_01 = max3(md->maxscl_01[0], md->maxscl_01[1], md->maxscl_01[2]);
	u16 min_pq = src_min_pq;
	u16 max_pq, avg_pq;
	u8 i;

	for (i = 0u; i < md->num_dist; i++) {
		u16 pq = pq12_from_01_nits(md->dist_val_01[i]);

		if (md->dist_pct[i] <= 1u && pq < min_pq)
			min_pq = pq;
		if (md->dist_pct[i] >= 99u)
			peak_01 = md->dist_val_01[i];
	}

	max_pq = max_t(u16, pq12_from_01_nits(peak_01), 2081u);

	if (md->num_dist >= 2u) {
		u64 area = 0ull;
		u32 w_sum = 0u;
		u8 prev_p = 0u;
		u16 prev_pq = min_pq;

		for (i = 0u; i < md->num_dist; i++) {
			u8 cur_p = min_t(u8, md->dist_pct[i], 100u);
			u16 cur_pq = pq12_from_01_nits(md->dist_val_01[i]);

			if (cur_p > prev_p) {
				u32 dp = cur_p - prev_p;

				area += (u64)dp * ((u32)prev_pq + cur_pq);
				w_sum += dp * 2u;
				prev_p = cur_p;
				prev_pq = cur_pq;
			}
		}
		if (prev_p < 100u) {
			u32 dp = 100u - prev_p;

			area += (u64)dp * ((u32)prev_pq + max_pq);
			w_sum += dp * 2u;
		}
		avg_pq = w_sum ? (u16)div_u64(area + w_sum / 2u, w_sum) :
				 pq12_from_01_nits(md->avg_maxrgb_01);
	} else {
		avg_pq = pq12_from_01_nits(md->avg_maxrgb_01);
	}

	if (min_pq >= max_pq)
		min_pq = (max_pq > 2u) ? (u16)(max_pq - 2u) : 0u;
	if (avg_pq <= min_pq)
		avg_pq = (u16)(min_pq + 1u);
	if (avg_pq >= max_pq)
		avg_pq = (u16)(max_pq - 1u);

	*out_min = min_pq;
	*out_max = max_pq;
	*out_avg = avg_pq;
}

struct l2_trim_out {
	u16 target_max_pq;
	u16 slope;
	u16 offset;
	u16 power;
	u16 chroma_wt;
	u16 sat_gain;
	u16 ms_weight;
};

static void fit_bezier_to_l2(const struct meson_dovi_hdr10plus_md *md,
			     u16 target_max_pq, struct l2_trim_out *out)
{
	s32 ctrl[MESON_DOVI_HDR10PLUS_MAX_ANCHORS + 2u];
	s32 b[MESON_DOVI_HDR10PLUS_MAX_ANCHORS + 2u];
	s32 curve_y[17];
	s32 dy[15];
	s64 acc_off = 0, acc_slp = 0, acc_pwr = 0;
	s32 off_q16, slp_q16, pwr_q16;
	s32 kx_q16, ky_q16, span_x, span_y;
	unsigned int deg, i, j, k, p, r;

	out->target_max_pq = target_max_pq;
	out->slope = 2048u;
	out->offset = 2048u;
	out->power = 2048u;
	out->chroma_wt = 2048u;
	out->sat_gain = 2048u;
	out->ms_weight = 2048u;

	if (md->color_sat_flag) {
		s32 ds = ((s32)md->color_sat_weight - 8) * 128;

		out->sat_gain = (u16)clamp_t(s32, 2048 + ds, 0, 4095);
	}

	if (!md->tone_mapping_flag)
		return;

	deg = (unsigned int)md->num_anchors + 1u;
	ctrl[0] = 0;
	for (i = 0u; i < md->num_anchors; i++)
		ctrl[i + 1u] = ((s32)md->anchors_10[i] << 16) / 1023;
	ctrl[deg] = 65536;

	/* Q16 integer De Casteljau at t_j = j / 16 (j = 0..16), pure shifts */
	for (j = 0u; j <= 16u; j++) {
		for (p = 0u; p <= deg; p++)
			b[p] = ctrl[p];
		for (r = deg; r > 0u; r--) {
			for (p = 0u; p < r; p++)
				b[p] = ((s32)(16u - j) * b[p] +
					(s32)j * b[p + 1u] + 8) >> 4;
		}
		curve_y[j] = b[0];
	}

	kx_q16 = ((s32)md->knee_x_12 << 16) / 4095;
	ky_q16 = ((s32)md->knee_y_12 << 16) / 4095;
	span_x = 65536 - kx_q16;
	span_y = 65536 - ky_q16;

	for (k = 1u; k <= 15u; k++) {
		s32 u = (s32)(k << 12);
		s32 y_bez;

		if (u <= kx_q16) {
			y_bez = kx_q16 ? (s32)div_s64((s64)u * ky_q16, kx_q16) : u;
		} else if (span_x > 0) {
			s32 t_q16 = (s32)div_s64((s64)(u - kx_q16) << 16, span_x);
			s32 idx = t_q16 >> 12;
			s32 frac = t_q16 & 0xfff;
			s32 bz;

			if (idx >= 16)
				bz = curve_y[16];
			else
				bz = curve_y[idx] +
				     (((curve_y[idx + 1] - curve_y[idx]) *
				       frac + 2048) >> 12);
			y_bez = ky_q16 + (s32)(((s64)span_y * bz + 32768) >> 16);
		} else {
			y_bez = 65536;
		}

		dy[k - 1u] = y_bez - u;
	}

	for (k = 0u; k < 15u; k++) {
		acc_off += (s64)k_l2_pinv_offset_q16[k] * dy[k];
		acc_slp += (s64)k_l2_pinv_slope_q16[k] * dy[k];
		acc_pwr += (s64)k_l2_pinv_power_q16[k] * dy[k];
	}

	off_q16 = (s32)((acc_off + 32768) >> 16);
	slp_q16 = (s32)((acc_slp + 32768) >> 16);
	pwr_q16 = (s32)((acc_pwr + 32768) >> 16);

	out->offset = (u16)clamp_t(s32, 2048 + ((off_q16 * 2048) >> 16), 0, 4095);
	out->slope = (u16)clamp_t(s32, 2048 + ((slp_q16 * 2048) >> 16), 0, 4095);
	out->power = (u16)clamp_t(s32, 2048 + ((pwr_q16 * 1024) >> 16), 0, 4095);
}

int meson_dovi_hdr10plus_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
				const struct meson_dovi_hdr10plus_md *md,
				u8 *out, size_t out_cap)
{
	u8 raw[256];
	struct h10p_bw bw;
	u16 src_min_pq, src_max_pq;
	u16 min_pq, max_pq, avg_pq, tgt_pq;
	u32 scene_refresh = 0u, nblk, crc;
	struct l2_trim_out l2_disp, l2_1000;
	bool emit_l6;
	size_t payload_bytes, pos, i;
	unsigned int cmp, zero_run;

	if (!md || !out || out_cap < 32u)
		return -EINVAL;

	if (md->has_mdcv) {
		src_min_pq = md->source_min_pq;
		if (src_min_pq == 0u && md->min_lum_10000 > 0u)
			src_min_pq = pq12_from_0001_nits(md->min_lum_10000);

		src_max_pq = md->source_max_pq;
		if (src_max_pq < 2081u && md->max_lum > 0u)
			src_max_pq = max_t(u16,
					   pq12_from_01_nits((u32)md->max_lum * 10u),
					   2081u);
		if (src_max_pq < 2081u)
			src_max_pq = 3079u;
	} else {
		src_min_pq = 62u;
		src_max_pq = 3079u;
	}

	compute_l1_pq12(md, src_min_pq, &min_pq, &max_pq, &avg_pq);

	if (ctx) {
		bool anchor_changed = md->num_anchors != ctx->prev_num_anchors;

		if (!anchor_changed) {
			for (i = 0u; i < md->num_anchors; i++) {
				if (md->anchors_10[i] != ctx->prev_anchors_10[i]) {
					anchor_changed = true;
					break;
				}
			}
		}

		if (!ctx->valid || anchor_changed ||
		    u16_abs_diff(avg_pq, ctx->prev_avg_pq) > 128u ||
		    u16_abs_diff(max_pq, ctx->prev_max_pq) > 256u) {
			scene_refresh = 1u;
			ctx->ema_avg_pq = avg_pq;
			ctx->ema_max_pq = max_pq;
		} else {
			ctx->ema_avg_pq = (u16)(((u32)ctx->ema_avg_pq * 3u +
						 (u32)avg_pq + 2u) >> 2);
			ctx->ema_max_pq = (u16)(((u32)ctx->ema_max_pq * 3u +
						 (u32)max_pq + 2u) >> 2);
			avg_pq = ctx->ema_avg_pq;
			max_pq = max_t(u16, ctx->ema_max_pq, 2081u);
			if (avg_pq <= min_pq)
				avg_pq = (u16)(min_pq + 1u);
			if (avg_pq >= max_pq)
				avg_pq = (u16)(max_pq - 1u);
		}

		ctx->valid = true;
		ctx->prev_min_pq = min_pq;
		ctx->prev_max_pq = max_pq;
		ctx->prev_avg_pq = avg_pq;
		ctx->prev_num_anchors = md->num_anchors;
		for (i = 0u; i < md->num_anchors; i++)
			ctx->prev_anchors_10[i] = md->anchors_10[i];
	}

	tgt_pq = pq12_from_0001_nits(md->target_display_max_lum_0001);
	if (tgt_pq < 2081u || tgt_pq > 3696u)
		tgt_pq = 2667u;

	fit_bezier_to_l2(md, tgt_pq, &l2_disp);
	fit_bezier_to_l2(md, 3079u, &l2_1000);
	if (tgt_pq < 3079u) {
		l2_1000.slope = (u16)((l2_disp.slope + 2048u) >> 1);
		l2_1000.offset = (u16)((l2_disp.offset + 2048u) >> 1);
		l2_1000.power = (u16)((l2_disp.power + 2048u) >> 1);
	}

	emit_l6 = md->has_mdcv || md->has_cll;
	nblk = 3u + (emit_l6 ? 1u : 0u);

	memset(raw, 0, sizeof(raw));
	bw.data = raw;
	bw.cap_bytes = sizeof(raw) - 5u;
	bw.bit_pos = 0u;
	bw.error = false;

	bw_write_u(&bw, 2u, 6);
	bw_write_u(&bw, 18u, 11);
	bw_write_u(&bw, 1u, 4);
	bw_write_u(&bw, 0u, 4);
	bw_write_bit(&bw, 1u);
	bw_write_bit(&bw, 0u);
	bw_write_u(&bw, 0u, 2);
	bw_write_ue(&bw, 13u);
	bw_write_u(&bw, 1u, 2);
	bw_write_bit(&bw, 0u);
	bw_write_ue(&bw, 2u);
	bw_write_ue(&bw, 2u);
	bw_write_ue(&bw, 4u);
	bw_write_bit(&bw, 0u);
	bw_write_u(&bw, 0u, 3);
	bw_write_bit(&bw, 0u);
	bw_write_bit(&bw, 1u);
	bw_write_bit(&bw, 1u);
	bw_write_bit(&bw, 0u);

	bw_write_ue(&bw, 0u);
	bw_write_ue(&bw, 0u);
	bw_write_ue(&bw, 0u);
	for (cmp = 0u; cmp < 3u; cmp++) {
		bw_write_ue(&bw, 0u);
		bw_write_u(&bw, 0u, 10);
		bw_write_u(&bw, 1023u, 10);
	}
	bw_write_ue(&bw, 0u);
	bw_write_ue(&bw, 0u);
	for (cmp = 0u; cmp < 3u; cmp++) {
		bw_write_ue(&bw, 0u);
		bw_write_ue(&bw, 0u);
		bw_write_bit(&bw, 0u);
		bw_write_se(&bw, 0);
		bw_write_u(&bw, 0u, 13);
		bw_write_se(&bw, 1);
		bw_write_u(&bw, 0u, 13);
	}

	bw_write_ue(&bw, 0u);
	bw_write_ue(&bw, 0u);
	bw_write_ue(&bw, scene_refresh);
	for (i = 0u; i < 9u; i++)
		bw_write_u(&bw, (u16)k_p81_ycc_to_rgb_q13[i], 16);
	for (i = 0u; i < 3u; i++)
		bw_write_u(&bw, k_p81_ycc_to_rgb_off[i], 32);
	for (i = 0u; i < 9u; i++)
		bw_write_u(&bw, (u16)k_p81_rgb_to_lms_q14[i], 16);

	bw_write_u(&bw, 65535u, 16);
	bw_write_u(&bw, 0u, 16);
	bw_write_u(&bw, 0u, 16);
	bw_write_u(&bw, 0u, 32);
	bw_write_u(&bw, 12u, 5);
	bw_write_u(&bw, 0u, 2);
	bw_write_u(&bw, 0u, 2);
	bw_write_u(&bw, 0u, 2);
	bw_write_u(&bw, src_min_pq, 12);
	bw_write_u(&bw, src_max_pq, 12);
	bw_write_u(&bw, 42u, 10);

	bw_write_ue(&bw, nblk);
	bw_align_byte(&bw);

	/* L1 */
	bw_write_ue(&bw, 5u);
	bw_write_u(&bw, 1u, 8);
	bw_write_u(&bw, min_pq, 12);
	bw_write_u(&bw, max_pq, 12);
	bw_write_u(&bw, avg_pq, 12);
	bw_write_u(&bw, 0u, 4);

	/* L2 (ST 2094-40 target display) */
	bw_write_ue(&bw, 11u);
	bw_write_u(&bw, 2u, 8);
	bw_write_u(&bw, l2_disp.target_max_pq, 12);
	bw_write_u(&bw, l2_disp.slope, 12);
	bw_write_u(&bw, l2_disp.offset, 12);
	bw_write_u(&bw, l2_disp.power, 12);
	bw_write_u(&bw, l2_disp.chroma_wt, 12);
	bw_write_u(&bw, l2_disp.sat_gain, 12);
	bw_write_u(&bw, l2_disp.ms_weight, 12);
	bw_write_u(&bw, 0u, 4);

	/* L2 (1000-nit reference target) */
	bw_write_ue(&bw, 11u);
	bw_write_u(&bw, 2u, 8);
	bw_write_u(&bw, l2_1000.target_max_pq, 12);
	bw_write_u(&bw, l2_1000.slope, 12);
	bw_write_u(&bw, l2_1000.offset, 12);
	bw_write_u(&bw, l2_1000.power, 12);
	bw_write_u(&bw, l2_1000.chroma_wt, 12);
	bw_write_u(&bw, l2_1000.sat_gain, 12);
	bw_write_u(&bw, l2_1000.ms_weight, 12);
	bw_write_u(&bw, 0u, 4);

	if (emit_l6) {
		bw_write_ue(&bw, 8u);
		bw_write_u(&bw, 6u, 8);
		bw_write_u(&bw, md->max_lum ? md->max_lum : 1000u, 16);
		bw_write_u(&bw, md->min_lum_10000 ? md->min_lum_10000 : 50u, 16);
		bw_write_u(&bw, md->max_cll, 16);
		bw_write_u(&bw, md->max_fall, 16);
	}

	bw_align_byte(&bw);
	if (bw.error)
		return -EOVERFLOW;

	payload_bytes = bw.bit_pos >> 3;
	crc = meson_dovi_crc32(raw, payload_bytes, 0u);
	raw[payload_bytes] = (u8)((crc >> 24) & 0xffu);
	raw[payload_bytes + 1u] = (u8)((crc >> 16) & 0xffu);
	raw[payload_bytes + 2u] = (u8)((crc >> 8) & 0xffu);
	raw[payload_bytes + 3u] = (u8)(crc & 0xffu);
	raw[payload_bytes + 4u] = 0x80u;

	pos = 0u;
	out[pos++] = 0x19u;
	zero_run = 0u;
	for (i = 0u; i < payload_bytes + 5u; i++) {
		u8 byte = raw[i];

		if (zero_run == 2u && byte <= 0x03u) {
			if (pos >= out_cap)
				return -EOVERFLOW;
			out[pos++] = 0x03u;
			zero_run = 0u;
		}
		if (pos >= out_cap)
			return -EOVERFLOW;
		out[pos++] = byte;
		if (byte == 0x00u)
			zero_run++;
		else
			zero_run = 0u;
	}

	return (int)pos;
}

int meson_dovi_hdr10plus_vsif27_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
				       const u8 vsif27[27],
				       u8 *out, size_t out_cap)
{
	struct meson_dovi_hdr10plus_md md;
	int ret;

	ret = meson_dovi_hdr10plus_parse_vsif27(vsif27, &md);
	if (ret)
		return ret;

	return meson_dovi_hdr10plus_to_rpu(ctx, &md, out, out_cap);
}
