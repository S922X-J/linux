/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Clean-room Dolby Vision RPU parser, control path, and Amlogic G12A/G12B
 * Core 1A / Core 2A / Core 3 hardware register interface for drm/meson.
 */

#ifndef __MESON_DOVI_H
#define __MESON_DOVI_H

#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct meson_drm;

/* G12A / G12B VCBUS word register offsets for Dolby Vision cores */
#define DOLBY_CORE1A_REG_START		0x3300
#define DOLBY_CORE1A_CLKGATE_CTRL	0x33f2
#define DOLBY_CORE1A_SWAP_CTRL0		0x33f3
#define DOLBY_CORE1A_SWAP_CTRL1		0x33f4
#define DOLBY_CORE1A_SWAP_CTRL2		0x33f5
#define DOLBY_CORE1A_SWAP_CTRL3		0x33f6
#define DOLBY_CORE1A_SWAP_CTRL4		0x33f7
#define DOLBY_CORE1A_SWAP_CTRL5		0x33f8
#define DOLBY_CORE1A_DMA_CTRL		0x33f9
#define DOLBY_CORE1A_DMA_PORT		0x33ff

#define DOLBY_CORE2A_REG_START		0x3400
#define DOLBY_CORE2A_CLKGATE_CTRL	0x3432
#define DOLBY_CORE2A_SWAP_CTRL0		0x3433
#define DOLBY_CORE2A_SWAP_CTRL3		0x3436
#define DOLBY_CORE2A_SWAP_CTRL4		0x3437
#define DOLBY_CORE2A_SWAP_CTRL5		0x3438
#define DOLBY_CORE2A_DMA_CTRL		0x3439
#define DOLBY_CORE2A_DMA_PORT		0x343f

#define DOLBY_CORE3_REG_START		0x3600
#define DOLBY_CORE3_CLKGATE_CTRL	0x36f0
#define DOLBY_CORE3_SWAP_CTRL0		0x36f1
#define DOLBY_CORE3_SWAP_CTRL1		0x36f2
#define DOLBY_CORE3_SWAP_CTRL2		0x36f3
#define DOLBY_CORE3_SWAP_CTRL3		0x36f4
#define DOLBY_CORE3_SWAP_CTRL4		0x36f5
#define DOLBY_CORE3_SWAP_CTRL5		0x36f6
#define DOLBY_CORE3_SWAP_CTRL6		0x36f7
#define DOLBY_CORE3_DIAG_CTRL		0x36f8

/* G12A/G12B VPP, HDR2, and linear MIF registers missing from meson_registers.h */
#define VPP_CLIP_MISC0			0x1dd9
#define VPP_CLIP_MISC1			0x1dda
#define VPP_MATRIX_CLIP			0x1dde
#define G12_VD1_IF0_GEN_REG3		0x3216
#define G12_VD2_IF0_GEN_REG3		0x3236
#define VPP_VADJ1_MISC			0x3280
#define VD1_HDR2_CTRL			0x3800
#define VD1_HDR2_MATRIXI_EN_CTRL	0x383b
#define VD1_HDR2_MATRIXO_EN_CTRL	0x383c
#define VD2_HDR2_CTRL			0x3850
#define VD2_HDR2_MATRIXI_EN_CTRL	0x388b
#define VD2_HDR2_MATRIXO_EN_CTRL	0x388c
#define OSD1_HDR2_MATRIXI_EN_CTRL	0x38db
#define OSD1_HDR2_MATRIXO_EN_CTRL	0x38dc

#define MESON_DOVI_MAX_CORE3_MD_WORDS	204
#define MESON_DOVI_MIN_CORE3_ZERO_FILL	129
#define MESON_DOVI_WORK_BUF_SIZE	4096

#define MESON_DOVI_MAX_PIVOTS		9
#define MESON_DOVI_MAX_POLY_PIECES	8
#define MESON_DOVI_MAX_MMR_COEFFS	22
#define MESON_DOVI_MAX_EXT_BLOCKS	64
#define MESON_DOVI_MAX_EXT_PAYLOAD	64
#define MESON_DOVI_MAX_CACHE_SLOTS	16
#define MESON_DOVI_HDR10PLUS_MAX_DIST	15
#define MESON_DOVI_HDR10PLUS_MAX_ANCHORS 15
#define MESON_DOVI_HDR10PLUS_MAX_RPU	384

enum meson_dovi_output_mode {
	MESON_DOVI_MODE_OFF = 0,
	MESON_DOVI_MODE_TV_LED,
	MESON_DOVI_MODE_LLDV_YUV422,
	MESON_DOVI_MODE_LLDV_RGB444,
	MESON_DOVI_MODE_HDR10,
};

enum meson_dovi_signal_format {
	MESON_DOVI_FMT_INVALID = -1,
	MESON_DOVI_FMT_DOVI = 0,
	MESON_DOVI_FMT_HDR10 = 1,
	MESON_DOVI_FMT_SDR = 2,
	MESON_DOVI_FMT_DOVI_LL = 3,
	MESON_DOVI_FMT_HLG = 4,
};

enum meson_dovi_core3_op_mode {
	MESON_DOVI_CORE3_IPT_12B_444 = 0,
	MESON_DOVI_CORE3_IPT_TUNNEL_RGB8 = 1,
	MESON_DOVI_CORE3_HDR10_RGB10 = 2,
	MESON_DOVI_CORE3_SDR_RGB10 = 3,
	MESON_DOVI_CORE3_SDR_RGB8 = 4,
	MESON_DOVI_CORE3_YCC_TUNNEL_RGB8 = 5,
};

enum meson_dovi_color_space {
	MESON_DOVI_CS_YUV = 0,
	MESON_DOVI_CS_RGB = 1,
	MESON_DOVI_CS_IPT = 2,
};

enum meson_dovi_range {
	MESON_DOVI_RANGE_SMPTE = 0,
	MESON_DOVI_RANGE_FULL = 1,
	MESON_DOVI_RANGE_SDI = 2,
};

enum meson_dovi_g2l_mode {
	MESON_DOVI_G2L_NONE = 0,
	MESON_DOVI_G2L_SDR_BT1886 = 1,
	MESON_DOVI_G2L_HLG_1000 = 2,
};

/* Exact 1,800-byte (0x708) composer configuration ABI */
struct meson_dovi_comp_cfg {
	u32 rpu_vdr_bit_depth;
	u32 rpu_bl_bit_depth;
	u32 rpu_el_bit_depth;
	u32 coefficient_log2_denom;
	u32 num_pivots[3];
	u32 pivot_value[3][9];
	u32 mapping_idc[3];
	u32 poly_order[3][8];
	s32 poly_coef_int[3][8][3];
	u32 poly_coef[3][8][3];
	u32 mmr_order[2];
	s32 mmr_coef_int[2][22];
	u32 mmr_coef[2][22];
	u8 nlq_method_idc;
	u8 disable_residual_flag;
	u8 el_spatial_resampling_filter_flag;
	u8 bl_video_full_range_flag;
	u32 nlq_offset[3];
	s32 nlq_coeff_int[3][3];
	u32 nlq_coeff[3][3];
	u32 spatial_resampling_filter_flag;
	u32 spatial_resampling_explicit_filter_flag;
	u32 spatial_filter_reserved;
	u32 spatial_filter_mode[8];
	u32 spatial_filter_extra[2];
	s32 spatial_filter_coeff[120];
};

/* Core 1A Composer hardware registers (692 bytes / 173 u32s) */
struct meson_dovi_comp_reg {
	u32 composer_mode;
	u32 vdr_resolution;
	u32 bit_depth;
	u32 coefficient_log2_denominator;
	u32 bl_num_pivots_y;
	u32 bl_pivot[5];
	u32 bl_order;
	u32 bl_coefficient_y[8][3];
	u32 el_nlq_offset_y;
	u32 el_coefficient_y[3];
	u32 mapping_idc_u;
	u32 bl_num_pivots_u;
	u32 bl_pivot_u[3];
	u32 bl_order_u;
	u32 bl_coefficient_u[4][3];
	u32 mmr_coefficient_u[22][2];
	u32 mmr_order_u;
	u32 el_nlq_offset_u;
	u32 el_coefficient_u[3];
	u32 mapping_idc_v;
	u32 bl_num_pivots_v;
	u32 bl_pivot_v[3];
	u32 bl_order_v;
	u32 bl_coefficient_v[4][3];
	u32 mmr_coefficient_v[22][2];
	u32 mmr_order_v;
	u32 el_nlq_off_v;
	u32 el_coefficient_v[3];
};

/* Core 1A DM registers (108 bytes / 27 u32s) */
struct meson_dovi_dm_reg1 {
	u32 s_range;
	u32 s_range_inverse;
	u32 frame_fmt1;
	u32 frame_fmt2;
	u32 frame_pixel_def;
	u32 y2rgb_coeff1;
	u32 y2rgb_coeff2;
	u32 y2rgb_coeff3;
	u32 y2rgb_coeff4;
	u32 y2rgb_coeff5;
	u32 y2rgb_off1;
	u32 y2rgb_off2;
	u32 y2rgb_off3;
	u32 eotf;
	u32 a2b_coeff1;
	u32 a2b_coeff2;
	u32 a2b_coeff3;
	u32 a2b_coeff4;
	u32 a2b_coeff5;
	u32 c2d_coeff1;
	u32 c2d_coeff2;
	u32 c2d_coeff3;
	u32 c2d_coeff4;
	u32 c2d_coeff5;
	u32 c2d_off;
	u32 active_left_top;
	u32 active_bottom_right;
};

/* Core 2A OSD DM registers (96 bytes / 24 u32s) */
struct meson_dovi_dm_reg2 {
	u32 s_range;
	u32 s_range_inverse;
	u32 y2rgb_coeff1;
	u32 y2rgb_coeff2;
	u32 y2rgb_coeff3;
	u32 y2rgb_coeff4;
	u32 y2rgb_coeff5;
	u32 y2rgb_off1;
	u32 y2rgb_off2;
	u32 y2rgb_off3;
	u32 frame_fmt;
	u32 eotf;
	u32 a2b_coeff1;
	u32 a2b_coeff2;
	u32 a2b_coeff3;
	u32 a2b_coeff4;
	u32 a2b_coeff5;
	u32 c2d_coeff1;
	u32 c2d_coeff2;
	u32 c2d_coeff3;
	u32 c2d_coeff4;
	u32 c2d_coeff5;
	u32 c2d_off;
	u32 vdr_res;
};

/* Core 3 Output DM registers (104 bytes / 26 u32s) */
struct meson_dovi_dm_reg3 {
	u32 d2c_coeff1;
	u32 d2c_coeff2;
	u32 d2c_coeff3;
	u32 d2c_coeff4;
	u32 d2c_coeff5;
	u32 b2a_coeff1;
	u32 b2a_coeff2;
	u32 b2a_coeff3;
	u32 b2a_coeff4;
	u32 b2a_coeff5;
	u32 eotf_param1;
	u32 eotf_param2;
	u32 ipt_scale;
	u32 ipt_off1;
	u32 ipt_off2;
	u32 ipt_off3;
	u32 output_range1;
	u32 output_range2;
	u32 rgb2yuv_coeff_reg1;
	u32 rgb2yuv_coeff_reg2;
	u32 rgb2yuv_coeff_reg3;
	u32 rgb2yuv_coeff_reg4;
	u32 rgb2yuv_coeff_reg5;
	u32 rgb2yuv_off0;
	u32 rgb2yuv_off1;
	u32 rgb2yuv_off2;
};

/* DM LUTs for Core 1A and Core 2A (5,120 bytes / 1,280 u32s) */
struct meson_dovi_dm_lut {
	u32 tm_lut_i[256];
	u32 tm_lut_s[256];
	u32 sm_lut_i[256];
	u32 sm_lut_s[256];
	u32 g_2_l[256];
};

/* Core 3 HDMI metadata words (2,052 bytes) */
struct meson_dovi_md_reg3 {
	u32 raw_metadata[512];
	u32 size;
};

static_assert(sizeof(struct meson_dovi_comp_cfg) == 0x708);
static_assert(sizeof(struct meson_dovi_comp_reg) == 0x2b4);
static_assert(sizeof(struct meson_dovi_dm_reg1) == 0x6c);
static_assert(sizeof(struct meson_dovi_dm_reg2) == 0x60);
static_assert(sizeof(struct meson_dovi_dm_reg3) == 0x68);
static_assert(sizeof(struct meson_dovi_dm_lut) == 0x1400);
static_assert(sizeof(struct meson_dovi_md_reg3) == 0x804);

struct meson_dovi_rpu_header {
	u8 rpu_nal_prefix;
	u8 rpu_type;
	u16 rpu_format;
	u8 vdr_rpu_profile;
	u8 vdr_rpu_level;
	bool vdr_seq_info_present_flag;
	bool chroma_resampling_explicit_filter_flag;
	u8 coefficient_data_type;
	u32 coefficient_log2_denom;
	u8 vdr_rpu_normalized_idc;
	bool bl_video_full_range_flag;
	u8 bl_bit_depth_minus8;
	u8 el_bit_depth_minus8;
	u8 vdr_bit_depth_minus8;
	bool spatial_resampling_filter_flag;
	u8 reserved_zero_3bits;
	bool el_spatial_resampling_filter_flag;
	bool disable_residual_flag;
	bool vdr_dm_metadata_present_flag;
	bool use_prev_vdr_rpu_flag;
	u32 prev_vdr_rpu_id;
};

struct meson_dovi_rpu_mapping {
	u32 vdr_rpu_id;
	u32 mapping_color_space;
	u32 mapping_chroma_format_idc;
	u32 num_pivots[3];
	u32 pred_pivot_value[3][MESON_DOVI_MAX_PIVOTS];
	u32 mapping_idc[3];
	u32 poly_order[3][MESON_DOVI_MAX_POLY_PIECES];
	s32 poly_coef_int[3][MESON_DOVI_MAX_POLY_PIECES][3];
	u32 poly_coef[3][MESON_DOVI_MAX_POLY_PIECES][3];
	u32 mmr_order[2];
	s32 mmr_coef_int[2][MESON_DOVI_MAX_MMR_COEFFS];
	u32 mmr_coef[2][MESON_DOVI_MAX_MMR_COEFFS];
	u32 nlq_method_idc;
	u32 nlq_num_pivots;
	u32 nlq_pred_pivot_value[2];
	u32 nlq_offset[3];
	s32 vdr_in_max_int[3];
	u32 vdr_in_max[3];
	s32 linear_deadzone_slope_int[3];
	u32 linear_deadzone_slope[3];
	s32 linear_deadzone_threshold_int[3];
	u32 linear_deadzone_threshold[3];
};

struct meson_dovi_dm_ext_block {
	u32 length;
	u8 level;
	u8 payload[MESON_DOVI_MAX_EXT_PAYLOAD];
};

struct meson_dovi_dm_data {
	u32 affected_dm_metadata_id;
	u32 current_dm_metadata_id;
	u32 scene_refresh_flag;
	s16 ycc_to_rgb_coef[9];
	u32 ycc_to_rgb_offset[3];
	s16 rgb_to_lms_coef[9];
	u16 signal_eotf;
	u16 signal_eotf_param0;
	u16 signal_eotf_param1;
	u32 signal_eotf_param2;
	u8 signal_bit_depth;
	u8 signal_color_space;
	u8 signal_chroma_format;
	u8 signal_full_range_flag;
	u16 source_min_pq;
	u16 source_max_pq;
	u16 source_diagonal;
	u32 num_ext_blocks;
	struct meson_dovi_dm_ext_block ext_blocks[MESON_DOVI_MAX_EXT_BLOCKS];
};

struct meson_dovi_rpu_parsed {
	struct meson_dovi_rpu_header header;
	struct meson_dovi_rpu_mapping mapping;
	struct meson_dovi_dm_data dm;
	bool has_mapping;
	bool has_dm;
	bool mel_detected;
	u32 crc32_stored;
	u32 crc32_computed;
	bool crc32_valid;
};

struct meson_dovi_rpu_parser {
	bool slot_valid[MESON_DOVI_MAX_CACHE_SLOTS];
	struct meson_dovi_rpu_mapping slot_mapping[MESON_DOVI_MAX_CACHE_SLOTS];
	u8 work[MESON_DOVI_WORK_BUF_SIZE];
};

struct meson_dovi_vsvdb_info {
	bool valid;
	u8 version;
	u8 length;
	u8 dm_version;
	u8 v2_interface;
	u8 supports_10b_12b_444;
	bool supports_2160p60;
	bool supports_yuv422_12bit;
	bool supports_global_dimming;
	bool supports_backlight_ctrl;
	bool low_latency;
	bool std_mode;
	u16 t_min_pq;
	u16 t_max_pq;
	s32 rx, ry;
	s32 gx, gy;
	s32 bx, by;
	s32 wx, wy;
};

struct meson_dovi_vsif_param {
	int lowlatency;
	int backlight_ctrl_md_present;
	int src_dm_version;
	int eff_tmax_pq;
	int dolby_vision_signal;
	int auxi_md_present;
	int l11_md_present;
	u8 auxi_runmode;
	u8 auxi_runversion;
	u8 auxi_debug0;
	u8 content_type;
	u8 intended_white_point;
	u8 l11_byte2;
	u8 l11_byte3;
	int bt2020_container;
};

struct meson_dovi_trim_params {
	u16 src_min_pq;
	u16 src_max_pq;
	u16 src_avg_pq;
	u16 trim_slope;
	u16 trim_offset;
	u16 trim_power;
	u16 trim_chroma_wt;
	u16 trim_sat_gain;
	bool has_trim;
};

struct meson_dovi_ctrl_input {
	enum meson_dovi_signal_format src_format;
	enum meson_dovi_signal_format dst_format;
	u32 video_width;
	u32 video_height;
	bool use_ll_flag;
	bool ll_rgb_desired;
	bool el_enabled;
	bool el_halfsize;
	bool dovi2hdr10_nomapping;
	const struct meson_dovi_rpu_parsed *rpu;
	const u8 *vsvdb;
	size_t vsvdb_len;
	u32 osd_width;
	u32 osd_height;
};

struct meson_dovi_ctrl_output {
	struct meson_dovi_comp_reg comp_reg;
	struct meson_dovi_dm_reg1 dm_reg1;
	struct meson_dovi_dm_lut dm_lut1;
	struct meson_dovi_dm_reg2 dm_reg2;
	struct meson_dovi_dm_lut dm_lut2;
	struct meson_dovi_dm_reg3 dm_reg3;
	struct meson_dovi_md_reg3 md_reg3;
	struct meson_dovi_vsvdb_info vsvdb;
	struct meson_dovi_vsif_param vsif_param;
	enum meson_dovi_core3_op_mode core3_op_mode;
	u32 core3_diag_ctrl;
	u8 vsif_buf[32];
	u32 vsif_len;
	u8 hdr10_if_buf[30];
	u32 hdr10_if_len;
	u8 dm_bytes[512];
	u32 dm_bytes_len;
	bool dovi_ll_enable;
	bool el_active;
	bool el_halfsize;
	bool has_comp;
	bool core1_bypass_imap;
	bool core3_bypass_omap;
	u32 width;
	u32 height;
	u32 bl_width;
	u32 bl_height;
	u32 osd_width;
	u32 osd_height;
};

struct meson_dovi_hdr10plus_md {
	u32 target_display_max_lum_0001;
	u32 maxscl_01[3];
	u32 avg_maxrgb_01;
	u8 num_dist;
	u8 dist_pct[MESON_DOVI_HDR10PLUS_MAX_DIST];
	u32 dist_val_01[MESON_DOVI_HDR10PLUS_MAX_DIST];
	bool tone_mapping_flag;
	u16 knee_x_12;
	u16 knee_y_12;
	u8 num_anchors;
	u16 anchors_10[MESON_DOVI_HDR10PLUS_MAX_ANCHORS];
	bool color_sat_flag;
	u8 color_sat_weight;
	bool has_mdcv;
	bool has_cll;
	u16 source_min_pq;
	u16 source_max_pq;
	u16 max_cll;
	u16 max_fall;
	u16 min_lum_10000;
	u16 max_lum;
};

struct meson_dovi_hdr10plus_ctx {
	bool valid;
	u16 prev_min_pq;
	u16 prev_max_pq;
	u16 prev_avg_pq;
	u16 ema_avg_pq;
	u16 ema_max_pq;
	u8 prev_num_anchors;
	u16 prev_anchors_10[MESON_DOVI_HDR10PLUS_MAX_ANCHORS];
};

struct meson_dovi_ctx {
	struct mutex state_lock; /* serializes RPU parse and frame prep */
	spinlock_t commit_lock; /* protects slot index & VSYNC handoff */
	struct meson_dovi_rpu_parser parser;
	struct meson_dovi_rpu_parsed parsed;
	struct meson_dovi_comp_cfg comp_cfg_scratch;
	/* Dedicated validation scratch so TEST_ONLY never mutates live state */
	struct meson_dovi_rpu_parser val_parser;
	struct meson_dovi_rpu_parsed val_parsed;
	struct meson_dovi_comp_cfg val_comp_scratch;
	struct meson_dovi_ctrl_output slots[3];
	u8 active_slot;
	u8 staged_slot;
	u8 last_prepared_slot;
	bool last_prepared_valid;
	u8 vsvdb_raw[32];
	size_t vsvdb_len;
	struct meson_dovi_vsvdb_info vsvdb;
	enum meson_dovi_output_mode mode;
	bool hw_enabled;
	bool tunnel_active;
	bool pending_commit;
	bool pending_disable;
	bool lut_dirty;
	u8 core1a_reconfig_cnt;
	u8 core2a_reconfig_cnt;
	bool core3_configured;
	enum meson_dovi_core3_op_mode last_core3_op_mode;
	u32 last_core3_w;
	u32 last_core3_h;
	struct meson_dovi_dm_reg3 last_dm_reg3;
	u32 prev_core3_md_words;
	bool last_vd1_en;
	bool last_osd1_en;
	bool vsi_sent;
	u8 last_vsi[32];
	size_t last_vsi_len;
	bool hdr10_if_sent;
	struct meson_dovi_hdr10plus_ctx hdr10plus_ctx;
	struct meson_dovi_hdr10plus_md hdr10plus_md;
	u8 hdr10plus_rpu[MESON_DOVI_HDR10PLUS_MAX_RPU];
	/* Saved G12A/G12B VPP/VIU registers restored on DV bypass */
	bool vpp_saved;
	u32 saved_dolby_ctrl;
	u32 saved_clip_misc0;
	u32 saved_clip_misc1;
	u32 saved_vd1_hdr2_ctrl;
	u32 saved_vd2_hdr2_ctrl;
	u32 saved_osd1_hdr2_ctrl;
	u32 saved_osd1_mtx_en;
	u32 saved_post_blend_dummy;
	u32 saved_vpp_dummy1;
	u32 saved_vadj_ctrl;
	u32 saved_vadj1_misc;
	u32 saved_gainoff_ctrl0;
	u32 saved_matrix_ctrl;
	u32 saved_matrix_clip;
};

/* RPU parser and serializers (meson_dovi_rpu.c) */
u32 meson_dovi_crc32(const u8 *data, size_t len, u32 seed);
int meson_dovi_rpu_parse(struct meson_dovi_rpu_parser *ctx,
			 const u8 *buf, size_t len,
			 bool verify_crc, bool detect_mel,
			 struct meson_dovi_rpu_parsed *out);
int meson_dovi_rpu_validate(struct meson_dovi_rpu_parser *ctx,
			    const u8 *buf, size_t len,
			    bool verify_crc, bool detect_mel,
			    struct meson_dovi_rpu_parsed *out);
bool meson_dovi_detect_mel(const struct meson_dovi_rpu_mapping *m);
int meson_dovi_rpu_to_comp_cfg(const struct meson_dovi_rpu_parsed *rpu,
			       struct meson_dovi_comp_cfg *cfg);
int meson_dovi_rpu_to_dm_bytes(const struct meson_dovi_dm_data *dm,
			       u8 *out, size_t out_cap);

/* Control path and register synthesis (meson_dovi_ctrl.c) */
u32 meson_dovi_pq12_to_l(u16 pq12);
u16 meson_dovi_l_to_pq12(u32 lum_q18);
int meson_dovi_parse_vsvdb(const u8 *buf, size_t len,
			   struct meson_dovi_vsvdb_info *out);
int meson_dovi_build_vsif(const struct meson_dovi_vsvdb_info *vsvdb,
			  const struct meson_dovi_vsif_param *param,
			  u8 *out, size_t out_cap);
void meson_dovi_fill_identity_lut(struct meson_dovi_dm_lut *lut);
void meson_dovi_fill_g2l_lut(enum meson_dovi_g2l_mode mode, u32 g_2_l[256]);
void meson_dovi_extract_trim_params(const struct meson_dovi_dm_data *dm,
				    u16 target_max_pq,
				    struct meson_dovi_trim_params *out);
void meson_dovi_fill_tm_lut_ext(const struct meson_dovi_trim_params *trim,
				u16 tgt_min_pq, u16 tgt_max_pq,
				struct meson_dovi_dm_lut *lut);
int meson_dovi_pack_comp_regs(const struct meson_dovi_comp_cfg *in_cfg,
			      struct meson_dovi_comp_cfg *scratch,
			      u32 width, u32 height,
			      struct meson_dovi_comp_reg *reg);
int meson_dovi_pack_md_core3(const u8 *dm_bytes, size_t dm_len,
			     struct meson_dovi_md_reg3 *md_reg);
int meson_dovi_build_output_dm_bytes(const struct meson_dovi_dm_data *in_dm,
				     u8 *out, size_t out_cap);
int meson_dovi_build_hdr10_infoframe(const struct meson_dovi_vsvdb_info *vsvdb,
				     const struct meson_dovi_dm_data *dm,
				     u8 out[30]);
int meson_dovi_control_path(const struct meson_dovi_ctrl_input *in,
			    struct meson_dovi_comp_cfg *comp_scratch,
			    struct meson_dovi_ctrl_output *out);

/* Integer-only ST 2094-40 (HDR10+) -> DV Profile 8.1 (meson_dovi_hdr10plus.c) */
#if IS_ENABLED(CONFIG_DRM_MESON_DOVI)
void meson_dovi_hdr10plus_ctx_init(struct meson_dovi_hdr10plus_ctx *ctx);
int meson_dovi_hdr10plus_parse_t35(const u8 *buf, size_t len,
				   struct meson_dovi_hdr10plus_md *out);
int meson_dovi_hdr10plus_parse_vsif27(const u8 buf[27],
				      struct meson_dovi_hdr10plus_md *out);
int meson_dovi_hdr10plus_pack_vsif27(const struct meson_dovi_hdr10plus_md *md,
				     u8 out[27]);
int meson_dovi_hdr10plus_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
				const struct meson_dovi_hdr10plus_md *md,
				u8 *out, size_t out_cap);
int meson_dovi_hdr10plus_vsif27_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
				       const u8 vsif27[27],
				       u8 *out, size_t out_cap);
#else
static inline void
meson_dovi_hdr10plus_ctx_init(struct meson_dovi_hdr10plus_ctx *ctx)
{
}

static inline int
meson_dovi_hdr10plus_parse_t35(const u8 *buf, size_t len,
			       struct meson_dovi_hdr10plus_md *out)
{
	return -EOPNOTSUPP;
}

static inline int
meson_dovi_hdr10plus_parse_vsif27(const u8 buf[27],
				  struct meson_dovi_hdr10plus_md *out)
{
	return -EOPNOTSUPP;
}

static inline int
meson_dovi_hdr10plus_pack_vsif27(const struct meson_dovi_hdr10plus_md *md,
				 u8 out[27])
{
	return -EOPNOTSUPP;
}

static inline int
meson_dovi_hdr10plus_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
			    const struct meson_dovi_hdr10plus_md *md,
			    u8 *out, size_t out_cap)
{
	return -EOPNOTSUPP;
}

static inline int
meson_dovi_hdr10plus_vsif27_to_rpu(struct meson_dovi_hdr10plus_ctx *ctx,
				   const u8 vsif27[27],
				   u8 *out, size_t out_cap)
{
	return -EOPNOTSUPP;
}
#endif

/* G12A/G12B hardware integration (meson_dovi_hw.c) */
#if IS_ENABLED(CONFIG_DRM_MESON_DOVI)
int meson_dovi_init(struct meson_drm *priv);
void meson_dovi_fini(struct meson_drm *priv);
void meson_dovi_update_edid(struct meson_drm *priv, const u8 *edid,
			    size_t edid_len);
enum meson_dovi_output_mode meson_dovi_select_auto_mode(struct meson_drm *priv);
int meson_dovi_validate_state(struct meson_drm *priv,
			      enum meson_dovi_output_mode mode,
			      const u8 *rpu_buf, size_t rpu_len);
int meson_dovi_prepare_frame(struct meson_drm *priv,
			     enum meson_dovi_output_mode mode,
			     const u8 *rpu_buf, size_t rpu_len,
			     u32 width, u32 height,
			     bool el_enabled, bool el_halfsize,
			     u8 *vsif_out, size_t *vsif_len,
			     bool *needs_vsync);
void meson_dovi_hw_commit_vsync(struct meson_drm *priv);
bool meson_dovi_needs_vsync_rearm(struct meson_drm *priv);
void meson_dovi_hw_disable(struct meson_drm *priv);
#else
static inline int meson_dovi_init(struct meson_drm *priv)
{
	return 0;
}

static inline void meson_dovi_fini(struct meson_drm *priv)
{
}

static inline void meson_dovi_update_edid(struct meson_drm *priv,
					  const u8 *edid, size_t edid_len)
{
}

static inline enum meson_dovi_output_mode
meson_dovi_select_auto_mode(struct meson_drm *priv)
{
	return MESON_DOVI_MODE_OFF;
}

static inline int meson_dovi_validate_state(struct meson_drm *priv,
					    enum meson_dovi_output_mode mode,
					    const u8 *rpu_buf, size_t rpu_len)
{
	return 0;
}

static inline int meson_dovi_prepare_frame(struct meson_drm *priv,
					   enum meson_dovi_output_mode mode,
					   const u8 *rpu_buf, size_t rpu_len,
					   u32 width, u32 height,
					   bool el_enabled, bool el_halfsize,
					   u8 *vsif_out, size_t *vsif_len,
					   bool *needs_vsync)
{
	if (needs_vsync)
		*needs_vsync = false;
	return 0;
}

static inline void meson_dovi_hw_commit_vsync(struct meson_drm *priv)
{
}

static inline bool meson_dovi_needs_vsync_rearm(struct meson_drm *priv)
{
	return false;
}

static inline void meson_dovi_hw_disable(struct meson_drm *priv)
{
}
#endif

#endif /* __MESON_DOVI_H */
