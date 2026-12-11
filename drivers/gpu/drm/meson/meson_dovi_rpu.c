// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room Dolby Vision RPU bitstream parser and metadata serializers
 * for Amlogic Meson DRM (G12A/G12B).
 */

#include <linux/errno.h>
#include <linux/string.h>

#include "meson_dovi.h"

u32 meson_dovi_crc32(const u8 *data, size_t len, u32 seed)
{
	u32 crc = ~seed;
	size_t i;

	if (!data && len > 0)
		return 0;

	for (i = 0; i < len; i++) {
		int bit;

		crc ^= (u32)data[i] << 24;
		for (bit = 0; bit < 8; bit++) {
			if (crc & 0x80000000u)
				crc = (crc << 1) ^ 0x04c11db7u;
			else
				crc <<= 1;
		}
	}
	return crc;
}

static int strip_emulation_bytes(const u8 *src, size_t src_len,
				 u8 *dst, size_t dst_cap)
{
	size_t i, out = 0;
	int zeros = 0;

	for (i = 0; i < src_len; i++) {
		u8 b = src[i];

		if (zeros == 2 && b == 0x03u) {
			zeros = 0;
			continue;
		}
		if (out >= dst_cap)
			return -EOVERFLOW;
		dst[out++] = b;
		if (b == 0x00u) {
			if (zeros < 2)
				zeros++;
		} else {
			zeros = 0;
		}
	}
	return (int)out;
}

struct dovi_bs {
	const u8 *data;
	size_t bit_len;
	size_t bit_pos;
	bool error;
};

static void bs_init(struct dovi_bs *bs, const u8 *data, size_t bit_len)
{
	bs->data = data;
	bs->bit_len = bit_len;
	bs->bit_pos = 0;
	bs->error = false;
}

static size_t bs_bits_left(const struct dovi_bs *bs)
{
	return (bs->bit_pos < bs->bit_len) ? (bs->bit_len - bs->bit_pos) : 0;
}

static u32 bs_read_u(struct dovi_bs *bs, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	if (n == 0)
		return 0;
	if (n > 32 || bs->error || bs->bit_pos + n > bs->bit_len) {
		bs->error = true;
		return 0;
	}

	for (i = 0; i < n; i++) {
		size_t byte_idx = bs->bit_pos >> 3;
		unsigned int bit_idx = 7u - (unsigned int)(bs->bit_pos & 7u);

		val = (val << 1) | ((bs->data[byte_idx] >> bit_idx) & 1u);
		bs->bit_pos++;
	}
	return val;
}

static bool bs_read_bool(struct dovi_bs *bs)
{
	return bs_read_u(bs, 1) != 0;
}

static u32 bs_read_ue(struct dovi_bs *bs)
{
	unsigned int leading_zeros = 0;
	u32 suffix;

	while (!bs->error) {
		if (bs->bit_pos >= bs->bit_len) {
			bs->error = true;
			return 0;
		}
		if (bs_read_u(bs, 1) != 0)
			break;
		leading_zeros++;
		if (leading_zeros > 31) {
			bs->error = true;
			return 0;
		}
	}

	if (leading_zeros == 0)
		return 0;
	if (leading_zeros == 31) {
		suffix = bs_read_u(bs, 31);
		if (suffix > 0) {
			bs->error = true;
			return 0;
		}
		return 0x7fffffffu;
	}

	suffix = bs_read_u(bs, leading_zeros);
	return ((1u << leading_zeros) - 1u) + suffix;
}

static s32 bs_read_se(struct dovi_bs *bs)
{
	u32 code = bs_read_ue(bs);
	s32 mag;

	if (bs->error || code == 0)
		return 0;
	mag = (s32)((code + 1u) >> 1);
	return (code & 1u) ? mag : -mag;
}

static void bs_skip(struct dovi_bs *bs, size_t n)
{
	if (bs->error || bs->bit_pos + n > bs->bit_len) {
		bs->error = true;
		return;
	}
	bs->bit_pos += n;
}

static void bs_align_byte(struct dovi_bs *bs)
{
	size_t rem = bs->bit_pos & 7u;

	if (rem != 0)
		bs_skip(bs, 8u - rem);
}

static void put_be16(u8 *p, u16 v)
{
	p[0] = (u8)(v >> 8);
	p[1] = (u8)(v & 0xffu);
}

static void put_be32(u8 *p, u32 v)
{
	p[0] = (u8)(v >> 24);
	p[1] = (u8)((v >> 16) & 0xffu);
	p[2] = (u8)((v >> 8) & 0xffu);
	p[3] = (u8)(v & 0xffu);
}

bool meson_dovi_detect_mel(const struct meson_dovi_rpu_mapping *m)
{
	int c;

	if (!m)
		return false;

	for (c = 0; c < 3; c++) {
		if (m->nlq_offset[c] != 0 ||
		    m->vdr_in_max_int[c] != 1 ||
		    m->vdr_in_max[c] != 0 ||
		    m->linear_deadzone_slope_int[c] != 0 ||
		    m->linear_deadzone_slope[c] != 0 ||
		    m->linear_deadzone_threshold_int[c] != 0 ||
		    m->linear_deadzone_threshold[c] != 0)
			return false;
	}
	return true;
}

static int parse_ext_blocks(struct dovi_bs *bs, struct meson_dovi_dm_data *dm)
{
	u32 count = bs_read_ue(bs);
	u32 i;

	if (bs->error)
		return -EINVAL;

	if (count > 0)
		bs_align_byte(bs);
	if (bs->error)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		u32 ext_len = bs_read_ue(bs);
		u8 ext_level = (u8)bs_read_u(bs, 8);
		struct meson_dovi_dm_ext_block blk;
		size_t ext_bits, start_pos, consumed;
		int k;

		if (bs->error)
			return -EINVAL;

		if (ext_len > bs_bits_left(bs) / 8u)
			return -EINVAL;
		ext_bits = (size_t)ext_len * 8u;

		start_pos = bs->bit_pos;
		memset(&blk, 0, sizeof(blk));
		blk.level = ext_level;

		switch (ext_level) {
		case 1:
			if (ext_len >= 5) {
				for (k = 0; k < 3; k++)
					put_be16(&blk.payload[k * 2],
						 (u16)bs_read_u(bs, 12));
				blk.length = 6;
			}
			break;
		case 2:
			if (ext_len >= 11) {
				for (k = 0; k < 7; k++)
					put_be16(&blk.payload[k * 2],
						 (u16)bs_read_u(bs, 12));
				blk.length = 14;
			}
			break;
		case 3:
			if (ext_len >= 5) {
				for (k = 0; k < 3; k++)
					put_be16(&blk.payload[k * 2],
						 (u16)bs_read_u(bs, 12));
				blk.length = 6;
			}
			break;
		case 4:
			if (ext_len >= 3) {
				put_be16(&blk.payload[0], (u16)bs_read_u(bs, 12));
				put_be16(&blk.payload[2], (u16)bs_read_u(bs, 12));
				blk.length = 4;
			}
			break;
		case 5:
			if (ext_len >= 7) {
				for (k = 0; k < 4; k++)
					put_be16(&blk.payload[k * 2],
						 (u16)bs_read_u(bs, 13));
				blk.length = 8;
			}
			break;
		case 6:
			if (ext_len >= 8) {
				for (k = 0; k < 4; k++)
					put_be16(&blk.payload[k * 2],
						 (u16)bs_read_u(bs, 16));
				blk.length = 8;
			}
			break;
		case 8:
			if (ext_len >= 10) {
				blk.payload[0] = (u8)bs_read_u(bs, 8);
				for (k = 0; k < 6; k++)
					put_be16(&blk.payload[1 + k * 2],
						 (u16)bs_read_u(bs, 12));
				blk.length = 13;
				if (ext_len >= 12) {
					put_be16(&blk.payload[13],
						 (u16)bs_read_u(bs, 12));
					blk.length = 15;
				}
				if (ext_len >= 13) {
					put_be16(&blk.payload[15],
						 (u16)bs_read_u(bs, 12));
					blk.length = 17;
				}
				if (ext_len >= 19) {
					for (k = 0; k < 6; k++)
						blk.payload[17 + k] =
							(u8)bs_read_u(bs, 8);
					blk.length = 23;
				}
				if (ext_len >= 25) {
					for (k = 0; k < 6; k++)
						blk.payload[23 + k] =
							(u8)bs_read_u(bs, 8);
					blk.length = 29;
				}
			}
			break;
		case 9:
			if (ext_len >= 1) {
				blk.payload[0] = (u8)bs_read_u(bs, 8);
				blk.length = 1;
				if (ext_len >= 17) {
					for (k = 0; k < 8; k++)
						put_be16(&blk.payload[1 + k * 2],
							 (u16)bs_read_u(bs, 16));
					blk.length = 17;
				}
			}
			break;
		case 11:
			if (ext_len >= 4) {
				for (k = 0; k < 4; k++)
					blk.payload[k] = (u8)bs_read_u(bs, 8);
				blk.length = 4;
			}
			break;
		case 254:
			if (ext_len >= 2) {
				blk.payload[0] = (u8)bs_read_u(bs, 8);
				blk.payload[1] = (u8)bs_read_u(bs, 8);
				blk.length = 2;
			}
			break;
		case 255:
			if (ext_len >= 6) {
				for (k = 0; k < 6; k++)
					blk.payload[k] = (u8)bs_read_u(bs, 8);
				blk.length = 6;
			}
			break;
		default:
			if (ext_len <= MESON_DOVI_MAX_EXT_PAYLOAD) {
				u32 b;

				for (b = 0; b < ext_len; b++)
					blk.payload[b] = (u8)bs_read_u(bs, 8);
				blk.length = ext_len;
			}
			break;
		}

		if (bs->error)
			return -EINVAL;

		consumed = bs->bit_pos - start_pos;
		if (consumed > ext_bits)
			return -ERANGE;
		bs_skip(bs, ext_bits - consumed);
		if (bs->error)
			return -EINVAL;

		if (blk.length > 0 && dm->num_ext_blocks < MESON_DOVI_MAX_EXT_BLOCKS)
			dm->ext_blocks[dm->num_ext_blocks++] = blk;
	}

	return 0;
}

static int parse_rpu_mapping_piece(struct dovi_bs *bs,
				   struct meson_dovi_rpu_mapping *m,
				   u32 cmp, u32 pi, u32 coef_bits)
{
	u32 midc = bs_read_ue(bs);

	if (bs->error)
		return -EINVAL;
	if (pi == 0)
		m->mapping_idc[cmp] = midc;

	if (midc == 0) {
		u32 order = bs_read_ue(bs) + 1u;
		bool linear_interp = false;
		u32 k;

		if (bs->error || order > 2)
			return -ERANGE;
		m->poly_order[cmp][pi] = order;
		if (order == 1)
			linear_interp = bs_read_bool(bs);
		if (linear_interp) {
			m->poly_coef_int[cmp][pi][0] = bs_read_se(bs);
			m->poly_coef[cmp][pi][0] = bs_read_u(bs, coef_bits);
			m->poly_coef_int[cmp][pi][1] = bs_read_se(bs);
			m->poly_coef[cmp][pi][1] = bs_read_u(bs, coef_bits);
		} else {
			for (k = 0; k <= order; k++) {
				m->poly_coef_int[cmp][pi][k] = bs_read_se(bs);
				m->poly_coef[cmp][pi][k] = bs_read_u(bs, coef_bits);
			}
		}
	} else if (midc == 1 && cmp > 0) {
		u32 mmr_ord = bs_read_u(bs, 2) + 1u;
		u32 ord, j, idx = 1;

		if (mmr_ord > 3)
			return -ERANGE;
		m->mmr_order[cmp - 1] = mmr_ord;
		m->mmr_coef_int[cmp - 1][0] = bs_read_se(bs);
		m->mmr_coef[cmp - 1][0] = bs_read_u(bs, coef_bits);
		for (ord = 1; ord <= mmr_ord; ord++) {
			for (j = 0; j < 7; j++) {
				m->mmr_coef_int[cmp - 1][idx] = bs_read_se(bs);
				m->mmr_coef[cmp - 1][idx] = bs_read_u(bs, coef_bits);
				idx++;
			}
		}
	} else {
		return -ERANGE;
	}

	return bs->error ? -EINVAL : 0;
}

static int meson_dovi_rpu_parse_internal(struct meson_dovi_rpu_parser *ctx,
					 const u8 *buf, size_t len,
					 bool verify_crc, bool detect_mel,
					 bool update_cache,
					 struct meson_dovi_rpu_parsed *out)
{
	struct meson_dovi_rpu_header *hdr;
	struct dovi_bs bs;
	size_t off = 0, wlen, payload_bytes;
	unsigned int bl_bits, el_bits, coef_bits;
	int stripped_len;
	u32 stored_crc, computed_crc;

	if (!ctx || !buf || !out || len < 6)
		return -EINVAL;

	memset(out, 0, sizeof(*out));

	if (len >= 4 && buf[0] == 0x00 && buf[1] == 0x00 &&
	    buf[2] == 0x00 && buf[3] == 0x01)
		off = 4;
	else if (len >= 3 && buf[0] == 0x00 && buf[1] == 0x00 &&
		 buf[2] == 0x01)
		off = 3;

	if (off + 2 < len && buf[off] == 0x7c && buf[off + 1] == 0x01)
		off += 2;

	if (off >= len || buf[off] != 0x19)
		return -EBADMSG;

	hdr = &out->header;
	hdr->rpu_nal_prefix = buf[off++];

	stripped_len = strip_emulation_bytes(buf + off, len - off,
					     ctx->work, sizeof(ctx->work));
	if (stripped_len < 0)
		return stripped_len;

	wlen = (size_t)stripped_len;
	while (wlen > 0 && ctx->work[wlen - 1] == 0x00)
		wlen--;
	if (wlen < 5 || ctx->work[wlen - 1] != 0x80)
		return -EBADMSG;
	wlen--;
	if (wlen < 5)
		return -EINVAL;

	payload_bytes = wlen - 4;
	stored_crc = ((u32)ctx->work[payload_bytes] << 24) |
		     ((u32)ctx->work[payload_bytes + 1] << 16) |
		     ((u32)ctx->work[payload_bytes + 2] << 8) |
		     ((u32)ctx->work[payload_bytes + 3]);
	computed_crc = meson_dovi_crc32(ctx->work, payload_bytes, 0);

	out->crc32_stored = stored_crc;
	out->crc32_computed = computed_crc;
	out->crc32_valid = (stored_crc == computed_crc);
	if (verify_crc && !out->crc32_valid)
		return -EBADMSG;

	bs_init(&bs, ctx->work, payload_bytes * 8);

	hdr->rpu_type = (u8)bs_read_u(&bs, 6);
	hdr->rpu_format = (u16)bs_read_u(&bs, 11);
	if (bs.error || hdr->rpu_type != 2)
		return -EINVAL;

	hdr->vdr_rpu_profile = (u8)bs_read_u(&bs, 4);
	hdr->vdr_rpu_level = (u8)bs_read_u(&bs, 4);
	hdr->vdr_seq_info_present_flag = bs_read_bool(&bs);

	if (hdr->vdr_seq_info_present_flag) {
		hdr->chroma_resampling_explicit_filter_flag = bs_read_bool(&bs);
		hdr->coefficient_data_type = (u8)bs_read_u(&bs, 2);
		if (hdr->coefficient_data_type != 0)
			return -EOPNOTSUPP;
		hdr->coefficient_log2_denom = bs_read_ue(&bs);
		if (hdr->coefficient_log2_denom > 23)
			return -ERANGE;

		hdr->vdr_rpu_normalized_idc = (u8)bs_read_u(&bs, 2);
		hdr->bl_video_full_range_flag = bs_read_bool(&bs);

		if ((hdr->rpu_format & 0x700u) == 0) {
			u32 bl_m8 = bs_read_ue(&bs);
			u32 el_m8 = bs_read_ue(&bs);
			u32 vdr_m8 = bs_read_ue(&bs);

			if (bl_m8 > 8 || el_m8 > 8 || vdr_m8 > 8)
				return -ERANGE;
			hdr->bl_bit_depth_minus8 = (u8)bl_m8;
			hdr->el_bit_depth_minus8 = (u8)el_m8;
			hdr->vdr_bit_depth_minus8 = (u8)vdr_m8;
			hdr->spatial_resampling_filter_flag = bs_read_bool(&bs);
			hdr->reserved_zero_3bits = (u8)bs_read_u(&bs, 3);
			hdr->el_spatial_resampling_filter_flag = bs_read_bool(&bs);
			hdr->disable_residual_flag = bs_read_bool(&bs);
		}
	}

	hdr->vdr_dm_metadata_present_flag = bs_read_bool(&bs);
	hdr->use_prev_vdr_rpu_flag = bs_read_bool(&bs);
	if (bs.error)
		return -EINVAL;

	bl_bits = (unsigned int)hdr->bl_bit_depth_minus8 + 8u;
	el_bits = (unsigned int)hdr->el_bit_depth_minus8 + 8u;
	coef_bits = hdr->coefficient_log2_denom;

	if (hdr->use_prev_vdr_rpu_flag) {
		hdr->prev_vdr_rpu_id = bs_read_ue(&bs);
		if (bs.error ||
		    hdr->prev_vdr_rpu_id >= MESON_DOVI_MAX_CACHE_SLOTS ||
		    !ctx->slot_valid[hdr->prev_vdr_rpu_id])
			return -ENOENT;
		out->mapping = ctx->slot_mapping[hdr->prev_vdr_rpu_id];
		out->has_mapping = true;
	} else {
		struct meson_dovi_rpu_mapping *m = &out->mapping;
		u32 num_x_part, num_y_part;
		int cmp;

		m->vdr_rpu_id = bs_read_ue(&bs);
		m->mapping_color_space = bs_read_ue(&bs);
		m->mapping_chroma_format_idc = bs_read_ue(&bs);
		if (bs.error)
			return -EINVAL;

		for (cmp = 0; cmp < 3; cmp++) {
			u32 np = bs_read_ue(&bs) + 2u;
			u32 p, acc = 0;

			if (bs.error || np > MESON_DOVI_MAX_PIVOTS)
				return -ERANGE;
			m->num_pivots[cmp] = np;
			for (p = 0; p < np; p++) {
				acc += bs_read_u(&bs, bl_bits);
				if (bs.error)
					return -EINVAL;
				m->pred_pivot_value[cmp][p] = acc;
			}
		}

		if ((hdr->rpu_format & 0x700u) == 0 && !hdr->disable_residual_flag) {
			u32 p0, p1;

			m->nlq_method_idc = bs_read_u(&bs, 3);
			m->nlq_num_pivots = 2;
			p0 = bs_read_u(&bs, bl_bits);
			p1 = bs_read_u(&bs, bl_bits);
			m->nlq_pred_pivot_value[0] = p0;
			m->nlq_pred_pivot_value[1] = p0 + p1;
		}

		num_x_part = bs_read_ue(&bs) + 1u;
		num_y_part = bs_read_ue(&bs) + 1u;
		if (bs.error)
			return -EINVAL;
		if (num_x_part != 1 || num_y_part != 1)
			return -EOPNOTSUPP;

		for (cmp = 0; cmp < 3; cmp++) {
			u32 pieces = m->num_pivots[cmp] - 1u;
			u32 pi;

			for (pi = 0; pi < pieces; pi++) {
				int ret = parse_rpu_mapping_piece(&bs, m, cmp, pi, coef_bits);

				if (ret)
					return ret;
			}
		}

		if (!hdr->disable_residual_flag) {
			for (cmp = 0; cmp < 3; cmp++) {
				m->nlq_offset[cmp] = bs_read_u(&bs, el_bits);
				m->vdr_in_max_int[cmp] = bs_read_se(&bs);
				m->vdr_in_max[cmp] = bs_read_u(&bs, coef_bits);
				if (m->nlq_method_idc == 0) {
					m->linear_deadzone_slope_int[cmp] = bs_read_se(&bs);
					m->linear_deadzone_slope[cmp] =
						bs_read_u(&bs, coef_bits);
					m->linear_deadzone_threshold_int[cmp] = bs_read_se(&bs);
					m->linear_deadzone_threshold[cmp] =
						bs_read_u(&bs, coef_bits);
				}
				if (bs.error)
					return -EINVAL;
			}
		}

		out->has_mapping = true;
		if (update_cache && m->vdr_rpu_id < MESON_DOVI_MAX_CACHE_SLOTS) {
			ctx->slot_mapping[m->vdr_rpu_id] = *m;
			ctx->slot_valid[m->vdr_rpu_id] = true;
		}
	}

	if (!hdr->disable_residual_flag && out->has_mapping &&
	    meson_dovi_detect_mel(&out->mapping)) {
		out->mel_detected = true;
		if (detect_mel)
			hdr->disable_residual_flag = true;
	}

	if (hdr->vdr_dm_metadata_present_flag) {
		struct meson_dovi_dm_data *dm = &out->dm;
		int i, rc;

		dm->affected_dm_metadata_id = bs_read_ue(&bs);
		dm->current_dm_metadata_id = bs_read_ue(&bs);
		dm->scene_refresh_flag = bs_read_ue(&bs);

		for (i = 0; i < 9; i++)
			dm->ycc_to_rgb_coef[i] = (s16)bs_read_u(&bs, 16);
		for (i = 0; i < 3; i++)
			dm->ycc_to_rgb_offset[i] = bs_read_u(&bs, 32);
		for (i = 0; i < 9; i++)
			dm->rgb_to_lms_coef[i] = (s16)bs_read_u(&bs, 16);

		dm->signal_eotf = (u16)bs_read_u(&bs, 16);
		dm->signal_eotf_param0 = (u16)bs_read_u(&bs, 16);
		dm->signal_eotf_param1 = (u16)bs_read_u(&bs, 16);
		dm->signal_eotf_param2 = bs_read_u(&bs, 32);

		dm->signal_bit_depth = (u8)bs_read_u(&bs, 5);
		dm->signal_color_space = (u8)bs_read_u(&bs, 2);
		dm->signal_chroma_format = (u8)bs_read_u(&bs, 2);
		dm->signal_full_range_flag = (u8)bs_read_u(&bs, 2);

		dm->source_min_pq = (u16)bs_read_u(&bs, 12);
		dm->source_max_pq = (u16)bs_read_u(&bs, 12);
		dm->source_diagonal = (u16)bs_read_u(&bs, 10);

		if (bs.error)
			return -EINVAL;

		rc = parse_ext_blocks(&bs, dm);
		if (rc)
			return rc;

		if (bs_bits_left(&bs) >= 8) {
			bool has_nonzero = false;
			size_t p;

			for (p = bs.bit_pos; p < bs.bit_len; p++) {
				if ((bs.data[p >> 3] >> (7u - (unsigned int)(p & 7u))) & 1u) {
					has_nonzero = true;
					break;
				}
			}
			if (has_nonzero) {
				rc = parse_ext_blocks(&bs, dm);
				if (rc)
					return rc;
			}
		}

		out->has_dm = true;
	}

	return 0;
}

int meson_dovi_rpu_parse(struct meson_dovi_rpu_parser *ctx,
			 const u8 *buf, size_t len,
			 bool verify_crc, bool detect_mel,
			 struct meson_dovi_rpu_parsed *out)
{
	return meson_dovi_rpu_parse_internal(ctx, buf, len, verify_crc,
					     detect_mel, true, out);
}

int meson_dovi_rpu_validate(struct meson_dovi_rpu_parser *ctx,
			    const u8 *buf, size_t len,
			    bool verify_crc, bool detect_mel,
			    struct meson_dovi_rpu_parsed *out)
{
	return meson_dovi_rpu_parse_internal(ctx, buf, len, verify_crc,
					     detect_mel, false, out);
}

int meson_dovi_rpu_to_comp_cfg(const struct meson_dovi_rpu_parsed *rpu,
			       struct meson_dovi_comp_cfg *cfg)
{
	const struct meson_dovi_rpu_header *hdr;
	const struct meson_dovi_rpu_mapping *m;
	int cmp;

	if (!rpu || !cfg || !rpu->has_mapping)
		return -EINVAL;

	memset(cfg, 0, sizeof(*cfg));
	hdr = &rpu->header;
	m = &rpu->mapping;

	cfg->rpu_vdr_bit_depth = (u32)hdr->vdr_bit_depth_minus8 + 8u;
	cfg->rpu_bl_bit_depth = (u32)hdr->bl_bit_depth_minus8 + 8u;
	cfg->rpu_el_bit_depth = (u32)hdr->el_bit_depth_minus8 + 8u;
	cfg->coefficient_log2_denom = hdr->coefficient_log2_denom;

	for (cmp = 0; cmp < 3; cmp++) {
		u32 np = m->num_pivots[cmp];
		u32 p;

		if (m->mapping_idc[cmp] == 0 && np <= 1)
			np = 2;
		if (np > MESON_DOVI_MAX_PIVOTS)
			return -ERANGE;

		cfg->num_pivots[cmp] = np;
		cfg->mapping_idc[cmp] = m->mapping_idc[cmp];
		for (p = 0; p < np; p++)
			cfg->pivot_value[cmp][p] = m->pred_pivot_value[cmp][p];

		if (m->mapping_idc[cmp] == 0) {
			u32 pieces = np > 0 ? np - 1u : 0;
			u32 pi;

			for (pi = 0; pi < pieces && pi < MESON_DOVI_MAX_POLY_PIECES; pi++) {
				int k;

				cfg->poly_order[cmp][pi] = m->poly_order[cmp][pi];
				for (k = 0; k < 3; k++) {
					cfg->poly_coef_int[cmp][pi][k] =
						m->poly_coef_int[cmp][pi][k];
					cfg->poly_coef[cmp][pi][k] =
						m->poly_coef[cmp][pi][k];
				}
			}
		} else if (m->mapping_idc[cmp] == 1 && cmp > 0) {
			int uv = cmp - 1;
			int k;

			cfg->mmr_order[uv] = m->mmr_order[uv];
			for (k = 0; k < MESON_DOVI_MAX_MMR_COEFFS; k++) {
				cfg->mmr_coef_int[uv][k] = m->mmr_coef_int[uv][k];
				cfg->mmr_coef[uv][k] = m->mmr_coef[uv][k];
			}
		}
	}

	cfg->nlq_method_idc = (u8)m->nlq_method_idc;
	cfg->disable_residual_flag = hdr->disable_residual_flag ? 1 : 0;
	cfg->el_spatial_resampling_filter_flag =
		hdr->el_spatial_resampling_filter_flag ? 1 : 0;
	cfg->bl_video_full_range_flag = hdr->bl_video_full_range_flag ? 1 : 0;

	if (!hdr->disable_residual_flag) {
		for (cmp = 0; cmp < 3; cmp++) {
			cfg->nlq_offset[cmp] = m->nlq_offset[cmp];
			cfg->nlq_coeff_int[cmp][0] = m->linear_deadzone_slope_int[cmp];
			cfg->nlq_coeff[cmp][0] = m->linear_deadzone_slope[cmp];
			cfg->nlq_coeff_int[cmp][1] = m->vdr_in_max_int[cmp];
			cfg->nlq_coeff[cmp][1] = m->vdr_in_max[cmp];
			cfg->nlq_coeff_int[cmp][2] = m->linear_deadzone_threshold_int[cmp];
			cfg->nlq_coeff[cmp][2] = m->linear_deadzone_threshold[cmp];
		}
	}

	cfg->spatial_resampling_filter_flag =
		hdr->spatial_resampling_filter_flag ? 1 : 0;
	cfg->spatial_resampling_explicit_filter_flag =
		hdr->chroma_resampling_explicit_filter_flag ? 1 : 0;

	return 0;
}

int meson_dovi_rpu_to_dm_bytes(const struct meson_dovi_dm_data *dm,
			       u8 *out, size_t out_cap)
{
	size_t pos = 0;
	u32 i, nblk;

	if (!dm || !out)
		return -EINVAL;
	if (out_cap < 71)
		return -EOVERFLOW;

	out[pos++] = (u8)(((dm->affected_dm_metadata_id & 0x0fu) << 4) |
			  (dm->current_dm_metadata_id & 0x0fu));
	out[pos++] = (u8)(dm->scene_refresh_flag & 0xffu);

	for (i = 0; i < 9; i++) {
		put_be16(&out[pos], (u16)dm->ycc_to_rgb_coef[i]);
		pos += 2;
	}
	for (i = 0; i < 3; i++) {
		put_be32(&out[pos], dm->ycc_to_rgb_offset[i]);
		pos += 4;
	}
	for (i = 0; i < 9; i++) {
		put_be16(&out[pos], (u16)dm->rgb_to_lms_coef[i]);
		pos += 2;
	}

	put_be16(&out[pos], dm->signal_eotf);
	pos += 2;
	put_be16(&out[pos], dm->signal_eotf_param0);
	pos += 2;
	put_be16(&out[pos], dm->signal_eotf_param1);
	pos += 2;
	put_be32(&out[pos], dm->signal_eotf_param2);
	pos += 4;

	out[pos++] = dm->signal_bit_depth;
	out[pos++] = dm->signal_color_space;
	out[pos++] = dm->signal_chroma_format;
	out[pos++] = dm->signal_full_range_flag;

	put_be16(&out[pos], dm->source_min_pq);
	pos += 2;
	put_be16(&out[pos], dm->source_max_pq);
	pos += 2;
	put_be16(&out[pos], dm->source_diagonal);
	pos += 2;

	nblk = min_t(u32, dm->num_ext_blocks, MESON_DOVI_MAX_EXT_BLOCKS);
	out[pos++] = (u8)(nblk & 0xffu);

	for (i = 0; i < nblk; i++) {
		const struct meson_dovi_dm_ext_block *blk = &dm->ext_blocks[i];

		if (blk->length > MESON_DOVI_MAX_EXT_PAYLOAD)
			return -ERANGE;
		if (pos + 5 + blk->length > out_cap)
			return -EOVERFLOW;

		put_be32(&out[pos], blk->length);
		pos += 4;
		out[pos++] = blk->level;
		if (blk->length > 0) {
			memcpy(&out[pos], blk->payload, blk->length);
			pos += blk->length;
		}
	}

	return (int)pos;
}
