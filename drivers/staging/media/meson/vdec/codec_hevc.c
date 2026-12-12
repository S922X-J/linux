// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 Maxime Jourdan <mjourdan@baylibre.com>
 * Copyright (C) 2015 Amlogic, Inc. All rights reserved.
 */

#include <asm/barrier.h>
#include <linux/bitmap.h>
#include <linux/err.h>
#include <linux/kref.h>
#include <linux/mm.h>
#include <linux/refcount.h>
#include <linux/soc/amlogic/meson-vdec-sideband.h>
#include <linux/unaligned.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_hevc.h"
#include "dos_regs.h"
#include "hevc_regs.h"
#include "vdec_helpers.h"
#include "vdec_hevc.h"
#include "codec_hevc_common.h"

/* HEVC reg mapping */
#define HEVC_DEC_STATUS_REG	HEVC_ASSIST_SCRATCH_0
	#define HEVC_ACTION_DONE	0xff
#define HEVC_RPM_BUFFER		HEVC_ASSIST_SCRATCH_1
#define HEVC_DECODE_INFO	HEVC_ASSIST_SCRATCH_1
#define HEVC_SHORT_TERM_RPS	HEVC_ASSIST_SCRATCH_2
#define HEVC_VPS_BUFFER		HEVC_ASSIST_SCRATCH_3
#define HEVC_SPS_BUFFER		HEVC_ASSIST_SCRATCH_4
#define HEVC_PPS_BUFFER		HEVC_ASSIST_SCRATCH_5
#define HEVC_SAO_UP		HEVC_ASSIST_SCRATCH_6
#define HEVC_STREAM_SWAP_BUFFER HEVC_ASSIST_SCRATCH_7
#define H265_MMU_MAP_BUFFER	HEVC_ASSIST_SCRATCH_7
#define HEVC_STREAM_SWAP_BUFFER2 HEVC_ASSIST_SCRATCH_8
#define HEVC_sao_mem_unit	HEVC_ASSIST_SCRATCH_9
#define HEVC_SAO_ABV		HEVC_ASSIST_SCRATCH_A
#define HEVC_sao_vb_size	HEVC_ASSIST_SCRATCH_B
#define HEVC_SAO_VB		HEVC_ASSIST_SCRATCH_C
#define HEVC_SCALELUT		HEVC_ASSIST_SCRATCH_D
#define HEVC_WAIT_FLAG		HEVC_ASSIST_SCRATCH_E
#define RPM_CMD_REG		HEVC_ASSIST_SCRATCH_F
#define LMEM_DUMP_ADR		HEVC_ASSIST_SCRATCH_F
#define DEBUG_REG1		HEVC_ASSIST_SCRATCH_G
#define HEVC_DECODE_MODE2	HEVC_ASSIST_SCRATCH_H
#define NAL_SEARCH_CTL		HEVC_ASSIST_SCRATCH_I
#define HEVC_DECODE_MODE	HEVC_ASSIST_SCRATCH_J
	#define DECODE_MODE_SINGLE		0
	#define DECODE_MODE_MULTI_FRAMEBASE	1
#define DECODE_STOP_POS		HEVC_ASSIST_SCRATCH_K
#define HEVC_AUX_ADR		HEVC_ASSIST_SCRATCH_L
#define HEVC_AUX_DATA_SIZE	HEVC_ASSIST_SCRATCH_M
#define HEVC_DECODE_SIZE	HEVC_ASSIST_SCRATCH_N

#define AMRISC_MAIN_REQ		 0x04

/* HEVC Constants */
#define MAX_REF_ACTIVE		16
#define MAX_SLICE_NUM		800
/*
 * INVALID_POC is used as a sentinel for "no valid POC yet".
 * 0x80000000 == INT_MIN as s32, which can never be a real H.265 POC value
 * (the spec limits POC to a range well within signed 32-bit).
 */
#define INVALID_POC		((s32)0x80000000)

/* HEVC Workspace layout */
#define MPRED_MV_BUF_SIZE 0x120000

#define IPP_SIZE	0x4000
#define SAO_ABV_SIZE	0x30000
#define SAO_VB_SIZE	0x30000
#define SH_TM_RPS_SIZE	0x800
#define VPS_SIZE	0x800
#define SPS_SIZE	0x800
#define PPS_SIZE	0x2000
#define SAO_UP_SIZE	0x2800
#define SWAP_BUF_SIZE	0x800
#define SWAP_BUF2_SIZE	0x800
#define SCALELUT_SIZE	0x8000
#define DBLK_PARA_SIZE	0x20000
#define DBLK_DATA_SIZE	0x80000
#define DBLK_DATA2_SIZE	0x80000
#define MMU_VBH_SIZE	0x5000
#define MPRED_ABV_SIZE	0x8000
#define MPRED_MV_SIZE	(MPRED_MV_BUF_SIZE * MAX_REF_PIC_NUM)
#define RPM_BUF_SIZE	0x100
#define LMEM_SIZE	0xA00

#define IPP_OFFSET       0x00
#define SAO_ABV_OFFSET   (IPP_OFFSET + IPP_SIZE)
#define SAO_VB_OFFSET    (SAO_ABV_OFFSET + SAO_ABV_SIZE)
#define SH_TM_RPS_OFFSET (SAO_VB_OFFSET + SAO_VB_SIZE)
#define VPS_OFFSET       (SH_TM_RPS_OFFSET + SH_TM_RPS_SIZE)
#define SPS_OFFSET       (VPS_OFFSET + VPS_SIZE)
#define PPS_OFFSET       (SPS_OFFSET + SPS_SIZE)
#define SAO_UP_OFFSET    (PPS_OFFSET + PPS_SIZE)
#define SWAP_BUF_OFFSET  (SAO_UP_OFFSET + SAO_UP_SIZE)
#define SWAP_BUF2_OFFSET (SWAP_BUF_OFFSET + SWAP_BUF_SIZE)
#define SCALELUT_OFFSET  (SWAP_BUF2_OFFSET + SWAP_BUF2_SIZE)
#define DBLK_PARA_OFFSET (SCALELUT_OFFSET + SCALELUT_SIZE)
#define DBLK_DATA_OFFSET (DBLK_PARA_OFFSET + DBLK_PARA_SIZE)
#define DBLK_DATA2_OFFSET (DBLK_DATA_OFFSET + DBLK_DATA_SIZE)
#define MMU_VBH_OFFSET   (DBLK_DATA2_OFFSET + DBLK_DATA2_SIZE)
#define MPRED_ABV_OFFSET (MMU_VBH_OFFSET + MMU_VBH_SIZE)
#define MPRED_MV_OFFSET  (MPRED_ABV_OFFSET + MPRED_ABV_SIZE)
#define RPM_OFFSET       (MPRED_MV_OFFSET + MPRED_MV_SIZE)
#define LMEM_OFFSET      (RPM_OFFSET + RPM_BUF_SIZE)

/* ISR decode status */
#define HEVC_DEC_IDLE                        0x0
#define HEVC_NAL_UNIT_VPS                    0x1
#define HEVC_NAL_UNIT_SPS                    0x2
#define HEVC_NAL_UNIT_PPS                    0x3
#define HEVC_NAL_UNIT_CODED_SLICE_SEGMENT    0x4
#define HEVC_CODED_SLICE_SEGMENT_DAT         0x5
#define HEVC_SLICE_DECODING                  0x6
#define HEVC_NAL_UNIT_SEI                    0x7
#define HEVC_SLICE_SEGMENT_DONE              0x8
#define HEVC_NAL_SEARCH_DONE                 0x9
#define HEVC_DECPIC_DATA_DONE                0xa
#define HEVC_DECPIC_DATA_ERROR               0xb
#define HEVC_SEI_DAT                         0xc
#define HEVC_SEI_DAT_DONE                    0xd
#define HEVC_NAL_DECODE_DONE                 0xe
#define HEVC_OVER_DECODE                     0xf
#define HEVC_DECODE_BUFEMPTY                 0x20
#define HEVC_DECODE_TIMEOUT                  0x21
#define HEVC_SEARCH_BUFEMPTY                 0x22
#define HEVC_DECODE_OVER_SIZE                0x23
#define HEVC_DECODE_BUFEMPTY2                0x24
#define HEVC_DECODE_PARAMS_ERR               0x25

/* RPM misc_flag0 */
#define PCM_LOOP_FILTER_DISABLED_FLAG_BIT		0
#define PCM_ENABLE_FLAG_BIT				1
#define LOOP_FILER_ACROSS_TILES_ENABLED_FLAG_BIT	2
#define PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT	3
#define DEBLOCKING_FILTER_OVERRIDE_ENABLED_FLAG_BIT	4
#define PPS_DEBLOCKING_FILTER_DISABLED_FLAG_BIT		5
#define DEBLOCKING_FILTER_OVERRIDE_FLAG_BIT		6
#define SLICE_DEBLOCKING_FILTER_DISABLED_FLAG_BIT	7
#define SLICE_SAO_LUMA_FLAG_BIT				8
#define SLICE_SAO_CHROMA_FLAG_BIT			9
#define SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT 10

/* Constants for HEVC_MPRED_CTRL1 */
#define AMVP_MAX_NUM_CANDS_MEM	3
#define AMVP_MAX_NUM_CANDS	2
#define NUM_CHROMA_MODE		5
#define DM_CHROMA_IDX		36

/* Buffer sizes */
#define SIZE_WORKSPACE ALIGN(LMEM_OFFSET + LMEM_SIZE, 64 * SZ_1K)
#define SIZE_AUX (SZ_1K * 16)
#define HEVC_AU_PAD_SIZE SZ_16K
#define HEVC_AU_MAX_SIZE SZ_16M
#define RPM_SIZE 0x80
#define RPS_USED_BIT 14

/*
 * DVB streams are live and may be joined mid-broadcast. We must tolerate
 * missing reference frames until a clean random-access point is found.
 * After this many consecutive reference-lookup failures we force a resync
 * so a temporary glitch cannot lock us into a permanently broken state.
 */
#define HEVC_MAX_CONSECUTIVE_REF_ERRORS  8

/* Data received from the HW in this form, do not rearrange */
union rpm_param {
	struct {
		u16 data[RPM_SIZE];
	} l;
	struct {
		u16 CUR_RPS[MAX_REF_ACTIVE];
		u16 num_ref_idx_l0_active;
		u16 num_ref_idx_l1_active;
		u16 slice_type;
		u16 slice_temporal_mvp_enable_flag;
		u16 dependent_slice_segment_flag;
		u16 slice_segment_address;
		u16 num_title_rows_minus1;
		u16 pic_width_in_luma_samples;
		u16 pic_height_in_luma_samples;
		u16 log2_min_coding_block_size_minus3;
		u16 log2_diff_max_min_coding_block_size;
		u16 log2_max_pic_order_cnt_lsb_minus4;
		u16 POClsb;
		u16 collocated_from_l0_flag;
		u16 collocated_ref_idx;
		u16 log2_parallel_merge_level;
		u16 five_minus_max_num_merge_cand;
		u16 sps_num_reorder_pics_0;
		u16 modification_flag;
		u16 tiles_flags;
		u16 num_tile_columns_minus1;
		u16 num_tile_rows_minus1;
		u16 tile_width[8];
		u16 tile_height[8];
		u16 misc_flag0;
		u16 pps_beta_offset_div2;
		u16 pps_tc_offset_div2;
		u16 slice_beta_offset_div2;
		u16 slice_tc_offset_div2;
		u16 pps_cb_qp_offset;
		u16 pps_cr_qp_offset;
		u16 first_slice_segment_in_pic_flag;
		u16 m_temporalId;
		u16 m_nalUnitType;
		u16 vui_num_units_in_tick_hi;
		u16 vui_num_units_in_tick_lo;
		u16 vui_time_scale_hi;
		u16 vui_time_scale_lo;
		u16 bit_depth;
		u16 profile_etc;
		u16 sei_frame_field_info;
		u16 video_signal_type;
		u16 modification_list[0x20];
		u16 conformance_window_flag;
		u16 conf_win_left_offset;
		u16 conf_win_right_offset;
		u16 conf_win_top_offset;
		u16 conf_win_bottom_offset;
		u16 chroma_format_idc;
		u16 color_description;
		u16 aspect_ratio_idc;
		u16 sar_width;
		u16 sar_height;
	} p;
};

enum nal_unit_type {
	NAL_UNIT_CODED_SLICE_BLA	= 16,
	NAL_UNIT_CODED_SLICE_BLANT	= 17,
	NAL_UNIT_CODED_SLICE_BLA_N_LP	= 18,
	NAL_UNIT_CODED_SLICE_IDR	= 19,
	NAL_UNIT_CODED_SLICE_IDR_N_LP	= 20,
	/*
	 * CRA (Clean Random Access) — H.265 NAL type 21.
	 * Broadcast/DVB encoders frequently insert CRA frames as entry
	 * points instead of full IDRs to save bandwidth.  The decoder
	 * may produce one "broken link" picture immediately after the CRA
	 * while it rebuilds its DPB, but subsequent frames are clean.
	 * Treat it as a sync point so live DVB viewers get a picture
	 * quickly rather than waiting for the next IDR.
	 */
	NAL_UNIT_CODED_SLICE_CRA	= 21,
	NAL_UNIT_PREFIX_SEI		= 39,
	NAL_UNIT_UNSPEC62		= 62,
	NAL_UNIT_UNSPEC63		= 63,
};

#define HEVC_EL_POOL_SIZE		20
#define HEVC_EL_AU_FIFO_MAX		32
#define HEVC_EL_READY_MAX		6
#define HEVC_EL_WAIT_MAX_RUNS		6
#define HEVC_RPU_CACHE_SLOTS		16
#define HEVC_RPU_WORK_MAX		512
#define HEVC_SEI_RBSP_MAX		SZ_16K

struct hevc_au_meta {
	enum meson_vdec_hdr_kind hdr_kind;
	u8 *payload;
	u32 payload_len;
	bool has_mdcv;
	bool has_cll;
	u16 max_cll;
	u16 max_fall;
	u16 min_lum_10000;
	u16 max_lum;
	bool has_fel_el;
};

struct hevc_el_au {
	struct list_head list;
	u8 *data;
	size_t len;
	u64 timestamp;
};

struct hevc_el_pool;

struct hevc_el_slot {
	struct meson_vdec_el_buf pub;
	struct hevc_el_pool *pool;
	void *vaddr;
	u32 idx;
	struct list_head ready_node;
	u64 timestamp;
	s32 poc;
	bool in_ready;
};

struct hevc_el_pool {
	struct kref ref;
	struct device *dev;
	struct amvdec_core *core;
	spinlock_t lock; /* protects free_mask, ready_list and dead */
	DECLARE_BITMAP(free_mask, HEVC_EL_POOL_SIZE);
	struct list_head ready_list;
	u32 ready_count;
	u32 num_bufs;
	u32 buf_size;
	void *slab_vaddr;
	dma_addr_t slab_paddr;
	bool dead;
	struct hevc_el_slot slots[HEVC_EL_POOL_SIZE];
};

enum slice_type {
	B_SLICE = 0,
	P_SLICE = 1,
	I_SLICE = 2,
};

/* A frame being decoded */
struct hevc_frame {
	struct list_head list;
	struct vb2_v4l2_buffer *vbuf;
	struct hevc_el_slot *el_slot;
	u32 buf_idx;
	u32 offset;
	u64 timestamp;
	struct v4l2_timecode timecode;
	u32 vbuf_flags;
	struct hevc_au_meta meta;
	u8 el_wait_runs;
	/*
	 * POC (Picture Order Count) is a signed quantity in the H.265 spec.
	 * After a CRA the first B-frame GOP contains frames with negative POCs
	 * (e.g. -10, -14).  Using u32 here caused those to wrap to ~4 billion,
	 * making the display-order sort and the reorder-buffer guard in
	 * codec_hevc_show_frames() completely wrong and preventing any frame
	 * from ever being output.  All POC storage and arithmetic must be s32.
	 */
	s32 poc;

	int referenced;
	int show;
	u32 num_reorder_pic;

	u32 cur_slice_idx;
	u32 cur_slice_type;

	/* 2 lists (L0/L1) ; 16 refs */
	s32 ref_poc_list[2][MAX_REF_ACTIVE];
	u32 ref_num[2];
};

struct codec_hevc {
	/* Protect the data structure */
	struct mutex lock;

	/* Common part of the HEVC decoder */
	struct codec_hevc_common common;

	/* Buffer for the HEVC Workspace */
	void      *workspace_vaddr;
	dma_addr_t workspace_paddr;

	/* AUX buffer */
	void      *aux_vaddr;
	dma_addr_t aux_paddr;

	/* Contains many information parsed from the bitstream */
	union rpm_param rpm_param;

	/* Information computed from the RPM */
	u32 lcu_size; // Largest Coding Unit
	u32 lcu_x_num;
	u32 lcu_y_num;
	u32 lcu_total;

	/* Current Frame being handled */
	struct hevc_frame *cur_frame;
	s32 curr_poc;
	/* Collocated Reference Picture */
	struct hevc_frame *col_frame;
	s32 col_poc;

	/* All ref frames used by the HW at a given time */
	struct list_head ref_frames_list;
	u32 frames_num;

	/* Coded resolution reported by the hardware */
	u32 width, height;
	/* Conformance window crop rectangle */
	u32 crop_left, crop_top;
	/* Resolution minus the conformance window offsets */
	u32 dst_width, dst_height;

	s32 prev_tid0_poc;
	u32 slice_segment_addr;
	u32 slice_addr;
	u32 ldc_flag;

	/* Whether we detected the bitstream as 10-bit */
	int is_10bit;

	/*
	 * DVB / live-stream robustness state
	 *
	 * stream_synced:
	 *   Set to true once we have successfully decoded an IDR, BLA or CRA
	 *   frame.  While false, incoming slices are discarded so we never
	 *   attempt to decode a P/B frame whose reference pictures do not
	 *   exist in the DPB.
	 *
	 * consecutive_ref_errors:
	 *   Incremented every time codec_hevc_set_ref_list() cannot find a
	 *   required reference frame in ref_frames_list.  Reset to zero on
	 *   every successful slice decode.  When it reaches
	 *   HEVC_MAX_CONSECUTIVE_REF_ERRORS we assume the stream has had a
	 *   discontinuity and force a resync so we do not keep accumulating
	 *   garbage DPB entries forever.
	 *
	 * needs_resync:
	 *   Latching flag set by codec_hevc_set_ref_list() when the error
	 *   threshold is exceeded.  Checked at the top of the ISR so that
	 *   the full reset path (which must run with hevc->lock held) is
	 *   taken exactly once per discontinuity event.
	 */
	bool stream_synced;
	u32  consecutive_ref_errors;
	bool needs_resync;

	/* Multi-instance per-AU DMA staging buffer and firmware state */
	void *au_vaddr;
	dma_addr_t au_paddr;
	size_t au_size;
	void *scan_buf;
	size_t scan_buf_size;
	u8 start_decoding_flag;
	u8 rps_set_id;
	bool hw_pic_list_ready;
	bool waiting_for_dst;
	int wait_dst_seq;

	/* Saved decode state for AU replay after src_change or backpressure */
	s32 curr_poc_bak;
	s32 prev_tid0_poc_bak;
	u8 start_decoding_flag_bak;
	u8 rps_set_id_bak;

	/* Base-layer HDR / Dolby Vision sideband extraction state */
	struct hevc_au_meta cur_au_meta;
	bool stream_has_mdcv;
	u16 stream_min_lum_10000;
	u16 stream_max_lum;
	bool stream_has_cll;
	u16 stream_max_cll;
	u16 stream_max_fall;
	bool el_pushed_for_held;
	bool el_spawn_failed;
	u8 rpu_slot_needs_el[HEVC_RPU_CACHE_SLOTS];
	u8 rpu_work[HEVC_RPU_WORK_MAX];

	/* Internal enhancement-layer session queue and AFBC pool */
	spinlock_t el_au_lock; /* protects el_au_list and el_pool pointer */
	struct list_head el_au_list;
	atomic_t el_au_count;
	struct hevc_el_au *cur_el_au;
	struct hevc_el_au *held_el_au;
	struct hevc_el_pool *el_pool;
};

static inline u32 codec_hevc_frame_idx(const struct hevc_frame *frame)
{
	return frame->vbuf ? frame->vbuf->vb2_buf.index : frame->buf_idx;
}

static inline dma_addr_t codec_hevc_frame_paddr(const struct hevc_frame *frame)
{
	return frame->vbuf ?
		vb2_dma_contig_plane_dma_addr(&frame->vbuf->vb2_buf, 0) :
		frame->el_slot->pub.paddr;
}

static void codec_hevc_au_meta_reset(struct hevc_au_meta *meta)
{
	kfree(meta->payload);
	memset(meta, 0, sizeof(*meta));
}

static void codec_hevc_frame_free(struct hevc_frame *frame)
{
	if (!frame)
		return;
	if (frame->el_slot)
		meson_vdec_el_buf_put(&frame->el_slot->pub);
	kfree(frame->meta.payload);
	kfree(frame);
}

static void codec_hevc_el_pool_release(struct kref *kref)
{
	struct hevc_el_pool *pool = container_of(kref, struct hevc_el_pool, ref);

	if (pool->slab_vaddr)
		dma_free_coherent(pool->dev,
				  (size_t)pool->num_bufs * pool->buf_size,
				  pool->slab_vaddr, pool->slab_paddr);
	kfree(pool);
}

static void codec_hevc_el_buf_release(struct meson_vdec_el_buf *el)
{
	struct hevc_el_slot *slot = container_of(el, struct hevc_el_slot, pub);
	struct hevc_el_pool *pool = slot->pool;
	struct amvdec_core *core;
	unsigned long flags;
	bool dead;

	spin_lock_irqsave(&pool->lock, flags);
	set_bit(slot->idx, pool->free_mask);
	dead = pool->dead;
	core = pool->core;
	spin_unlock_irqrestore(&pool->lock, flags);

	if (!dead)
		schedule_work(&core->sched_work);

	kref_put(&pool->ref, codec_hevc_el_pool_release);
}

static void codec_hevc_el_pool_destroy(struct codec_hevc *hevc)
{
	struct hevc_el_pool *pool;
	struct hevc_el_slot *slot, *tmp;
	LIST_HEAD(to_drop);
	unsigned long flags;

	spin_lock_irqsave(&hevc->el_au_lock, flags);
	pool = hevc->el_pool;
	hevc->el_pool = NULL;
	spin_unlock_irqrestore(&hevc->el_au_lock, flags);

	if (!pool)
		return;

	spin_lock_irqsave(&pool->lock, flags);
	pool->dead = true;
	list_for_each_entry_safe(slot, tmp, &pool->ready_list, ready_node) {
		list_move_tail(&slot->ready_node, &to_drop);
		slot->in_ready = false;
		if (pool->ready_count > 0)
			pool->ready_count--;
	}
	spin_unlock_irqrestore(&pool->lock, flags);

	list_for_each_entry_safe(slot, tmp, &to_drop, ready_node) {
		list_del_init(&slot->ready_node);
		meson_vdec_el_buf_put(&slot->pub);
	}

	kref_put(&pool->ref, codec_hevc_el_pool_release);
}

static int codec_hevc_el_alloc_pool(struct amvdec_session *sess,
				    struct codec_hevc *hevc)
{
	struct amvdec_core *core = sess->core;
	struct device *dev = core->dev;
	struct codec_hevc_common *comm = &hevc->common;
	struct hevc_el_pool *pool;
	u32 buf_size;
	unsigned long flags;
	u32 i;

	codec_hevc_el_pool_destroy(hevc);
	codec_hevc_free_fbc_buffers(sess, comm);

	if (codec_hevc_use_mmu(core->platform->revision, sess->pixfmt_cap,
			       hevc->is_10bit)) {
		comm->mmu_map_vaddr = dma_alloc_coherent(dev, MMU_MAP_SIZE,
							 &comm->mmu_map_paddr,
							 GFP_KERNEL);
		if (!comm->mmu_map_vaddr)
			return -ENOMEM;
	}

	pool = kzalloc_obj(*pool, GFP_KERNEL);
	if (!pool) {
		codec_hevc_free_fbc_buffers(sess, comm);
		return -ENOMEM;
	}

	kref_init(&pool->ref);
	pool->dev = dev;
	pool->core = core;
	spin_lock_init(&pool->lock);
	INIT_LIST_HEAD(&pool->ready_list);
	pool->num_bufs = HEVC_EL_POOL_SIZE;
	buf_size = amvdec_amfbc_scatter_size(sess->width, sess->height,
					     hevc->is_10bit);
	pool->buf_size = buf_size;

	pool->slab_vaddr = dma_alloc_coherent(dev,
					      (size_t)pool->num_bufs * buf_size,
					      &pool->slab_paddr, GFP_KERNEL);
	if (!pool->slab_vaddr) {
		kref_put(&pool->ref, codec_hevc_el_pool_release);
		codec_hevc_free_fbc_buffers(sess, comm);
		return -ENOMEM;
	}

	for (i = 0; i < pool->num_bufs; i++) {
		size_t off = (size_t)i * buf_size;

		pool->slots[i].pool = pool;
		pool->slots[i].vaddr = pool->slab_vaddr + off;
		pool->slots[i].idx = i;
		pool->slots[i].pub.paddr = pool->slab_paddr + off;
		pool->slots[i].pub.release = codec_hevc_el_buf_release;
		INIT_LIST_HEAD(&pool->slots[i].ready_node);
		set_bit(i, pool->free_mask);
		comm->buf_y_paddr[i] = pool->slab_paddr + off;
		comm->buf_uv_paddr[i] = 0;
	}

	comm->num_bufs = pool->num_bufs;

	spin_lock_irqsave(&hevc->el_au_lock, flags);
	hevc->el_pool = pool;
	spin_unlock_irqrestore(&hevc->el_au_lock, flags);

	return 0;
}

static struct meson_vdec_el_buf *
codec_hevc_el_pop_ready(struct amvdec_session *el_sess, u64 timestamp, s32 poc)
{
	struct codec_hevc *el_hevc;
	struct hevc_el_pool *pool;
	struct hevc_el_slot *slot, *matched = NULL;
	unsigned long flags;

	if (!el_sess)
		return NULL;

	el_hevc = el_sess->priv;
	if (!el_hevc)
		return NULL;

	spin_lock_irqsave(&el_hevc->el_au_lock, flags);
	pool = el_hevc->el_pool;
	if (pool)
		kref_get(&pool->ref);
	spin_unlock_irqrestore(&el_hevc->el_au_lock, flags);

	if (!pool)
		return NULL;

	spin_lock_irqsave(&pool->lock, flags);
	list_for_each_entry(slot, &pool->ready_list, ready_node) {
		if (timestamp ? (slot->timestamp == timestamp) :
				(slot->poc == poc)) {
			list_del_init(&slot->ready_node);
			slot->in_ready = false;
			if (pool->ready_count > 0)
				pool->ready_count--;
			matched = slot;
			break;
		}
	}
	spin_unlock_irqrestore(&pool->lock, flags);

	kref_put(&pool->ref, codec_hevc_el_pool_release);
	return matched ? &matched->pub : NULL;
}

static void codec_hevc_el_push_ready(struct codec_hevc *hevc,
				     struct hevc_frame *frame)
{
	struct hevc_el_slot *slot = frame->el_slot;
	struct hevc_el_pool *pool;
	struct hevc_el_slot *evicted = NULL;
	unsigned long flags;

	if (!slot)
		return;

	pool = slot->pool;
	meson_vdec_el_buf_get(&slot->pub);

	spin_lock_irqsave(&pool->lock, flags);
	if (pool->dead || slot->in_ready) {
		spin_unlock_irqrestore(&pool->lock, flags);
		meson_vdec_el_buf_put(&slot->pub);
		return;
	}

	slot->timestamp = frame->timestamp;
	slot->poc = frame->poc;
	slot->in_ready = true;
	list_add_tail(&slot->ready_node, &pool->ready_list);
	pool->ready_count++;

	if (pool->ready_count > HEVC_EL_READY_MAX) {
		evicted = list_first_entry(&pool->ready_list,
					   struct hevc_el_slot, ready_node);
		list_del_init(&evicted->ready_node);
		evicted->in_ready = false;
		pool->ready_count--;
	}
	spin_unlock_irqrestore(&pool->lock, flags);

	if (evicted)
		meson_vdec_el_buf_put(&evicted->pub);
}

static void codec_hevc_el_enqueue_au(struct amvdec_session *el_sess,
				     u8 *data, size_t len, u64 timestamp)
{
	struct codec_hevc *el_hevc = el_sess->priv;
	struct hevc_el_au *au, *old = NULL;
	unsigned long flags;

	if (!el_hevc || !data || !len) {
		kfree(data);
		return;
	}

	au = kmalloc_obj(*au, GFP_KERNEL);
	if (!au) {
		kfree(data);
		return;
	}
	au->data = data;
	au->len = len;
	au->timestamp = timestamp;

	spin_lock_irqsave(&el_hevc->el_au_lock, flags);
	if (atomic_read(&el_hevc->el_au_count) >= HEVC_EL_AU_FIFO_MAX &&
	    !list_empty(&el_hevc->el_au_list)) {
		old = list_first_entry(&el_hevc->el_au_list,
				       struct hevc_el_au, list);
		list_del(&old->list);
		atomic_dec(&el_hevc->el_au_count);
		atomic_dec(&el_sess->el_inflight);
	}
	list_add_tail(&au->list, &el_hevc->el_au_list);
	atomic_inc(&el_hevc->el_au_count);
	atomic_inc(&el_sess->el_inflight);
	spin_unlock_irqrestore(&el_hevc->el_au_lock, flags);

	if (old) {
		kfree(old->data);
		kfree(old);
	}

	schedule_work(&el_sess->core->sched_work);
}

static struct hevc_el_au *codec_hevc_el_dequeue_au(struct codec_hevc *el_hevc)
{
	struct hevc_el_au *au = NULL;
	unsigned long flags;

	spin_lock_irqsave(&el_hevc->el_au_lock, flags);
	if (!list_empty(&el_hevc->el_au_list)) {
		au = list_first_entry(&el_hevc->el_au_list,
				      struct hevc_el_au, list);
		list_del(&au->list);
		atomic_dec(&el_hevc->el_au_count);
	}
	spin_unlock_irqrestore(&el_hevc->el_au_lock, flags);

	return au;
}

static void codec_hevc_el_free_au(struct hevc_el_au *au)
{
	if (!au)
		return;
	kfree(au->data);
	kfree(au);
}

struct hevc_bs {
	const u8 *data;
	size_t bit_len;
	size_t bit_pos;
	bool error;
};

static u32 hevc_bs_u(struct hevc_bs *bs, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	if (!n)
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

static u32 hevc_bs_ue(struct hevc_bs *bs)
{
	unsigned int zeros = 0;

	while (!bs->error) {
		if (bs->bit_pos >= bs->bit_len) {
			bs->error = true;
			return 0;
		}
		if (hevc_bs_u(bs, 1))
			break;
		zeros++;
		if (zeros > 31) {
			bs->error = true;
			return 0;
		}
	}
	if (!zeros)
		return 0;
	return ((1u << zeros) - 1u) + hevc_bs_u(bs, zeros);
}

static s32 hevc_bs_se(struct hevc_bs *bs)
{
	u32 code = hevc_bs_ue(bs);
	s32 mag;

	if (bs->error || !code)
		return 0;
	mag = (s32)((code + 1u) >> 1);
	return (code & 1u) ? mag : -mag;
}

static size_t codec_hevc_strip_epb(const u8 *src, size_t len,
				   u8 *dst, size_t cap)
{
	size_t i, out = 0;
	int zeros = 0;

	for (i = 0; i < len && out < cap; i++) {
		u8 b = src[i];

		if (zeros == 2 && b == 0x03u) {
			zeros = 0;
			continue;
		}
		dst[out++] = b;
		if (b == 0x00u) {
			if (zeros < 2)
				zeros++;
		} else {
			zeros = 0;
		}
	}
	return out;
}

/*
 * Lightweight Dolby Vision RPU header + NLQ inspector for smart MEL
 * short-circuiting without linking meson-vdec against meson-drm.
 * Returns true only when Profile 7 carries active FEL residuals.
 */
static bool codec_hevc_rpu_needs_el(struct codec_hevc *hevc,
				    const u8 *rpu, size_t len)
{
	struct hevc_bs bs = { 0 };
	size_t stripped;
	u32 rpu_type, rpu_format, profile, coef_type, coef_bits = 14;
	u32 bl_bits = 10, el_bits = 10;
	bool seq_info, disable_residual = false, use_prev;
	u32 vdr_rpu_id, num_pivots[3], nlq_method = 0;
	u32 cmp, pi;
	bool is_mel = true;

	if (len < 6 || rpu[0] != 0x19u)
		return false;

	stripped = codec_hevc_strip_epb(rpu + 1, len - 1,
					hevc->rpu_work,
					sizeof(hevc->rpu_work));
	if (stripped < 6)
		return false;

	bs.data = hevc->rpu_work;
	bs.bit_len = stripped * 8u;

	rpu_type = hevc_bs_u(&bs, 6);
	rpu_format = hevc_bs_u(&bs, 11);
	if (bs.error || rpu_type != 2)
		return false;

	profile = hevc_bs_u(&bs, 4);
	hevc_bs_u(&bs, 4); /* vdr_rpu_level */
	seq_info = hevc_bs_u(&bs, 1) != 0;

	if (seq_info) {
		hevc_bs_u(&bs, 1); /* chroma_resampling_explicit_filter */
		coef_type = hevc_bs_u(&bs, 2);
		if (coef_type != 0)
			return profile == 1;
		coef_bits = hevc_bs_ue(&bs);
		if (coef_bits > 23)
			return profile == 1;
		hevc_bs_u(&bs, 2); /* vdr_rpu_normalized_idc */
		hevc_bs_u(&bs, 1); /* bl_video_full_range_flag */
		if ((rpu_format & 0x700u) == 0) {
			bl_bits = hevc_bs_ue(&bs) + 8u;
			el_bits = hevc_bs_ue(&bs) + 8u;
			hevc_bs_ue(&bs); /* vdr_bit_depth_minus8 */
			hevc_bs_u(&bs, 1); /* spatial_resampling_filter */
			hevc_bs_u(&bs, 3); /* reserved_zero_3bits */
			hevc_bs_u(&bs, 1); /* el_spatial_resampling_filter */
			disable_residual = hevc_bs_u(&bs, 1) != 0;
		}
	}

	if (bs.error || profile != 1 || disable_residual ||
	    (rpu_format & 0x700u) != 0)
		return false;

	hevc_bs_u(&bs, 1); /* vdr_dm_metadata_present_flag */
	use_prev = hevc_bs_u(&bs, 1) != 0;
	if (use_prev) {
		u32 prev_id = hevc_bs_ue(&bs);

		if (bs.error || prev_id >= HEVC_RPU_CACHE_SLOTS)
			return true;
		return hevc->rpu_slot_needs_el[prev_id] != 1;
	}

	vdr_rpu_id = hevc_bs_ue(&bs);
	hevc_bs_ue(&bs); /* mapping_color_space */
	hevc_bs_ue(&bs); /* mapping_chroma_format_idc */

	for (cmp = 0; cmp < 3; cmp++) {
		u32 np = hevc_bs_ue(&bs) + 2u;

		if (bs.error || np > 9 || bl_bits > 16)
			return true;
		num_pivots[cmp] = np;
		for (pi = 0; pi < np; pi++)
			hevc_bs_u(&bs, bl_bits);
	}

	nlq_method = hevc_bs_u(&bs, 3);
	hevc_bs_u(&bs, bl_bits);
	hevc_bs_u(&bs, bl_bits);

	if (hevc_bs_ue(&bs) != 0 || hevc_bs_ue(&bs) != 0)
		return true;

	for (cmp = 0; cmp < 3; cmp++) {
		u32 pieces = num_pivots[cmp] - 1u;

		for (pi = 0; pi < pieces; pi++) {
			u32 midc = hevc_bs_ue(&bs);

			if (bs.error)
				return true;
			if (midc == 0) {
				u32 order = hevc_bs_ue(&bs) + 1u;
				bool lin = (order == 1) && hevc_bs_u(&bs, 1);
				u32 count = lin ? 2u : (order + 1u);
				u32 k;

				if (order > 2)
					return true;
				for (k = 0; k < count; k++) {
					hevc_bs_se(&bs);
					hevc_bs_u(&bs, coef_bits);
				}
			} else if (midc == 1 && cmp > 0) {
				u32 mmr_ord = hevc_bs_u(&bs, 2) + 1u;
				u32 total = 1u + mmr_ord * 7u;
				u32 k;

				if (mmr_ord > 3)
					return true;
				for (k = 0; k < total; k++) {
					hevc_bs_se(&bs);
					hevc_bs_u(&bs, coef_bits);
				}
			} else {
				return true;
			}
		}
	}

	if (el_bits > 16)
		return true;

	for (cmp = 0; cmp < 3; cmp++) {
		u32 nlq_off = hevc_bs_u(&bs, el_bits);
		s32 vmax_int = hevc_bs_se(&bs);
		u32 vmax_frac = hevc_bs_u(&bs, coef_bits);
		s32 slope_int = 0, thresh_int = 0;
		u32 slope = 0, thresh = 0;

		if (nlq_method == 0) {
			slope_int = hevc_bs_se(&bs);
			slope = hevc_bs_u(&bs, coef_bits);
			thresh_int = hevc_bs_se(&bs);
			thresh = hevc_bs_u(&bs, coef_bits);
		}
		if (bs.error)
			return true;

		if (nlq_off != 0 || vmax_int != 1 || vmax_frac != 0 ||
		    slope_int != 0 || slope != 0 ||
		    thresh_int != 0 || thresh != 0)
			is_mel = false;
	}

	if (vdr_rpu_id < HEVC_RPU_CACHE_SLOTS)
		hevc->rpu_slot_needs_el[vdr_rpu_id] = is_mel ? 1 : 2;

	return !is_mel;
}

static void codec_hevc_parse_sei_prefix(struct codec_hevc *hevc,
					struct hevc_au_meta *meta,
					const u8 *nal, size_t nal_len)
{
	u8 *rbsp;
	size_t rbsp_len, pos = 0;

	if (nal_len <= 2)
		return;

	rbsp = kmalloc(min_t(size_t, nal_len - 2, HEVC_SEI_RBSP_MAX),
		       GFP_KERNEL);
	if (!rbsp)
		return;

	rbsp_len = codec_hevc_strip_epb(nal + 2, nal_len - 2, rbsp,
					min_t(size_t, nal_len - 2,
					      HEVC_SEI_RBSP_MAX));

	while (pos < rbsp_len) {
		u32 ptype = 0, psize = 0;

		if (rbsp[pos] == 0x80u && pos + 1 == rbsp_len)
			break;

		while (pos < rbsp_len && rbsp[pos] == 0xffu) {
			ptype += 255u;
			pos++;
		}
		if (pos >= rbsp_len)
			break;
		ptype += rbsp[pos++];

		while (pos < rbsp_len && rbsp[pos] == 0xffu) {
			psize += 255u;
			pos++;
		}
		if (pos >= rbsp_len)
			break;
		psize += rbsp[pos++];

		if (psize > rbsp_len - pos)
			break;

		if (ptype == 4 && psize >= 6 &&
		    rbsp[pos] == 0xb5u && rbsp[pos + 1] == 0x00u &&
		    rbsp[pos + 2] == 0x3cu && rbsp[pos + 3] == 0x00u &&
		    rbsp[pos + 4] == 0x01u && rbsp[pos + 5] == 0x04u) {
			if (meta->hdr_kind != MESON_VDEC_HDR_DOVI_RPU) {
				u8 *copy = kmemdup(rbsp + pos, psize,
						   GFP_KERNEL);

				if (copy) {
					kfree(meta->payload);
					meta->payload = copy;
					meta->payload_len = psize;
					meta->hdr_kind =
						MESON_VDEC_HDR_HDR10PLUS_T35;
				}
			}
		} else if (ptype == 137 && psize >= 24) {
			u32 max_raw = get_unaligned_be32(rbsp + pos + 16);
			u32 min_raw = get_unaligned_be32(rbsp + pos + 20);
			u16 max_nits = (u16)clamp_t(u32, max_raw / 10000u,
						    1u, 10000u);
			u16 min_10000 = (u16)min_t(u32, min_raw, 65535u);

			hevc->stream_has_mdcv = true;
			hevc->stream_max_lum = max_nits;
			hevc->stream_min_lum_10000 = min_10000;
			meta->has_mdcv = true;
			meta->max_lum = max_nits;
			meta->min_lum_10000 = min_10000;
		} else if (ptype == 144 && psize >= 4) {
			u16 cll = get_unaligned_be16(rbsp + pos);
			u16 fall = get_unaligned_be16(rbsp + pos + 2);

			hevc->stream_has_cll = true;
			hevc->stream_max_cll = cll;
			hevc->stream_max_fall = fall;
			meta->has_cll = true;
			meta->max_cll = cll;
			meta->max_fall = fall;
		}

		pos += psize;
	}

	kfree(rbsp);
}

static const u8 *codec_hevc_find_start_code(const u8 *p, const u8 *end,
					    size_t *sc_len)
{
	const u8 *cur = p;

	while (cur + 3 <= end) {
		const u8 *one = memchr(cur + 2, 0x01, end - (cur + 2));

		if (!one)
			return NULL;
		if (one - p >= 2 && one[-1] == 0x00 && one[-2] == 0x00) {
			if (one - p >= 3 && one[-3] == 0x00) {
				*sc_len = 4;
				return one - 3;
			}
			*sc_len = 3;
			return one - 2;
		}
		cur = one - 1;
	}
	return NULL;
}

static int codec_hevc_append_el(u8 **el_buf, size_t *el_len, size_t *el_cap,
				const u8 *nal, size_t nal_len)
{
	const u8 *body;
	size_t body_len, need;
	u8 *dst;

	if (nal_len <= 2)
		return 0;

	body = nal + 2;
	body_len = nal_len - 2;
	need = body_len + 4;

	if (*el_len + need > *el_cap) {
		size_t new_cap = max_t(size_t, *el_cap * 2, *el_len + need);
		u8 *grown;

		if (new_cap > HEVC_AU_MAX_SIZE)
			return -EINVAL;
		grown = krealloc(*el_buf, new_cap, GFP_KERNEL);
		if (!grown)
			return -ENOMEM;
		*el_buf = grown;
		*el_cap = new_cap;
	}

	dst = *el_buf + *el_len;

	if (body_len >= 4 && body[0] == 0x00 && body[1] == 0x00 &&
	    body[2] == 0x03 &&
	    (body[3] == 0x01 ||
	     (body_len >= 5 && body[3] == 0x00 && body[4] == 0x01))) {
		/* ETSI GS CCM 001 / Dolby VES AU wrap: strip outer EPB pass */
		size_t out = codec_hevc_strip_epb(body, body_len, dst,
						  *el_cap - *el_len);
		*el_len += out;
	} else if ((body_len >= 3 && body[0] == 0x00 && body[1] == 0x00 &&
		    body[2] == 0x01) ||
		   (body_len >= 4 && body[0] == 0x00 && body[1] == 0x00 &&
		    body[2] == 0x00 && body[3] == 0x01)) {
		memcpy(dst, body, body_len);
		*el_len += body_len;
	} else {
		/* MakeMKV STDL MKV per-NAL wrap: emit 4-byte Annex-B prefix */
		dst[0] = 0x00;
		dst[1] = 0x00;
		dst[2] = 0x00;
		dst[3] = 0x01;
		memcpy(dst + 4, body, body_len);
		*el_len += body_len + 4;
	}

	return 0;
}

static size_t codec_hevc_split_bl_au(struct codec_hevc *hevc,
				     const u8 *src, size_t src_len,
				     u8 *bl_dst,
				     struct hevc_au_meta *meta,
				     u8 **el_out, size_t *el_len_out,
				     bool *rpu_needs_el_out)
{
	const u8 *scan = src;
	const u8 *end;
	const u8 *sc, *next_sc;
	const u8 *run_start = NULL;
	size_t sc_len = 0, next_sc_len = 0;
	size_t bl_len = 0;
	u8 *el_buf = NULL;
	size_t el_len = 0, el_cap = 0;
	bool has_dv_nal = false;
	bool saw_rpu = false;
	bool rpu_needs_el = true;

	codec_hevc_au_meta_reset(meta);
	if (hevc->stream_has_mdcv) {
		meta->has_mdcv = true;
		meta->max_lum = hevc->stream_max_lum;
		meta->min_lum_10000 = hevc->stream_min_lum_10000;
	}
	if (hevc->stream_has_cll) {
		meta->has_cll = true;
		meta->max_cll = hevc->stream_max_cll;
		meta->max_fall = hevc->stream_max_fall;
	}

	/*
	 * vb2_dma_contig OUTPUT buffers are uncached (NORMAL_NC on arm64).
	 * Copy once in a wide burst into a cached scratch buffer so Annex-B
	 * start-code scanning and SEI/RPU/EL extraction run at L2 cache speed.
	 */
	if (src_len > hevc->scan_buf_size) {
		size_t new_size = ALIGN(src_len, SZ_64K);
		void *buf = kvmalloc(new_size, GFP_KERNEL);

		if (buf) {
			kvfree(hevc->scan_buf);
			hevc->scan_buf = buf;
			hevc->scan_buf_size = new_size;
		}
	}
	if (hevc->scan_buf && hevc->scan_buf_size >= src_len) {
		memcpy(hevc->scan_buf, src, src_len);
		scan = hevc->scan_buf;
	}
	end = scan + src_len;

	sc = codec_hevc_find_start_code(scan, end, &sc_len);
	if (!sc) {
		memcpy(bl_dst, scan, src_len);
		*el_out = NULL;
		*el_len_out = 0;
		*rpu_needs_el_out = false;
		return src_len;
	}

	while (sc) {
		const u8 *nal = sc + sc_len;
		const u8 *nal_end;
		size_t nal_len;
		bool is_dv = false;

		next_sc = codec_hevc_find_start_code(nal, end, &next_sc_len);
		nal_end = next_sc ? next_sc : end;
		nal_len = nal_end - nal;

		if (nal_len >= 2) {
			u8 nal_type = (nal[0] >> 1) & 0x3fu;

			if (nal_type == NAL_UNIT_PREFIX_SEI) {
				codec_hevc_parse_sei_prefix(hevc, meta,
							    nal, nal_len);
			} else if (nal_type == NAL_UNIT_UNSPEC62) {
				is_dv = true;
				has_dv_nal = true;
				if (nal_len >= 3 && nal[2] == 0x19u) {
					u8 *copy = kmemdup(nal + 2,
							   nal_len - 2,
							   GFP_KERNEL);

					if (copy) {
						kfree(meta->payload);
						meta->payload = copy;
						meta->payload_len = nal_len - 2;
						meta->hdr_kind =
							MESON_VDEC_HDR_DOVI_RPU;
					}
					saw_rpu = true;
					rpu_needs_el =
						codec_hevc_rpu_needs_el(hevc,
									nal + 2,
									nal_len - 2);
				}
			} else if (nal_type == NAL_UNIT_UNSPEC63) {
				is_dv = true;
				has_dv_nal = true;
				if (codec_hevc_append_el(&el_buf, &el_len,
							 &el_cap, nal,
							 nal_len)) {
					kfree(el_buf);
					el_buf = NULL;
					el_len = 0;
					el_cap = 0;
				}
			}
		}

		if (is_dv) {
			if (run_start) {
				size_t run_len = sc - run_start;

				memcpy(bl_dst + bl_len, run_start, run_len);
				bl_len += run_len;
				run_start = NULL;
			}
		} else if (!run_start) {
			run_start = sc;
		}

		sc = next_sc;
		sc_len = next_sc_len;
	}

	if (!has_dv_nal) {
		memcpy(bl_dst, scan, src_len);
		bl_len = src_len;
	} else if (run_start) {
		size_t run_len = end - run_start;

		memcpy(bl_dst + bl_len, run_start, run_len);
		bl_len += run_len;
	}

	*el_out = el_buf;
	*el_len_out = el_len;
	*rpu_needs_el_out = saw_rpu ? rpu_needs_el : (el_len > 0);
	return bl_len;
}

static u32 codec_hevc_num_pending_bufs(struct amvdec_session *sess)
{
	struct codec_hevc *hevc;
	u32 ret;

	hevc = sess->priv;
	if (!hevc)
		return 0;

	mutex_lock(&hevc->lock);
	ret = hevc->frames_num;
	mutex_unlock(&hevc->lock);

	return ret;
}

/* Update the L0 and L1 reference lists for a given frame */
static void codec_hevc_update_frame_refs(struct amvdec_session *sess,
					 struct hevc_frame *frame)
{
	struct codec_hevc *hevc = sess->priv;
	union rpm_param *params = &hevc->rpm_param;
	int num_ref_idx_l0_active =
		(params->p.num_ref_idx_l0_active > MAX_REF_ACTIVE) ?
		MAX_REF_ACTIVE : params->p.num_ref_idx_l0_active;
	int num_ref_idx_l1_active =
		(params->p.num_ref_idx_l1_active > MAX_REF_ACTIVE) ?
		MAX_REF_ACTIVE : params->p.num_ref_idx_l1_active;
	int ref_picset0[MAX_REF_ACTIVE] = { 0 };
	int ref_picset1[MAX_REF_ACTIVE] = { 0 };
	u16 *mod_list = params->p.modification_list;
	int num_neg = 0;
	int num_pos = 0;
	int total_num;
	int i;

	for (i = 0; i < MAX_REF_ACTIVE; i++) {
		frame->ref_poc_list[0][i] = 0;
		frame->ref_poc_list[1][i] = 0;
	}

	for (i = 0; i < MAX_REF_ACTIVE; i++) {
		u16 cur_rps = params->p.CUR_RPS[i];
		int delt = cur_rps & ((1 << (RPS_USED_BIT - 1)) - 1);

		if (cur_rps & 0x8000)
			break;

		if (!((cur_rps >> RPS_USED_BIT) & 1))
			continue;

		if ((cur_rps >> (RPS_USED_BIT - 1)) & 1) {
			ref_picset0[num_neg] =
			       frame->poc - ((1 << (RPS_USED_BIT - 1)) - delt);
			num_neg++;
		} else {
			ref_picset1[num_pos] = frame->poc + delt;
			num_pos++;
		}
	}

	total_num = num_neg + num_pos;

	if (total_num <= 0)
		goto end;

	for (i = 0; i < num_ref_idx_l0_active; i++) {
		u32 cidx;

		if (params->p.modification_flag & 0x1)
			cidx = mod_list[i];
		else
			cidx = i % total_num;

		if (cidx >= total_num)
			cidx %= total_num;

		frame->ref_poc_list[0][i] =
			cidx >= num_neg ? ref_picset1[cidx - num_neg] :
			ref_picset0[cidx];
	}

	if (params->p.slice_type != B_SLICE)
		goto end;

	if (params->p.modification_flag & 0x2) {
		for (i = 0; i < num_ref_idx_l1_active; i++) {
			u32 cidx;

			if (params->p.modification_flag & 0x1)
				cidx = mod_list[num_ref_idx_l0_active + i];
			else
				cidx = mod_list[i];

			if (cidx >= total_num)
				cidx %= total_num;

			frame->ref_poc_list[1][i] =
				cidx >= num_pos ? ref_picset0[cidx - num_pos] :
				ref_picset1[cidx];
		}
	} else {
		for (i = 0; i < num_ref_idx_l1_active; i++) {
			u32 cidx = i % total_num;

			frame->ref_poc_list[1][i] =
				cidx >= num_pos ? ref_picset0[cidx - num_pos] :
				ref_picset1[cidx];
		}
	}

end:
	frame->ref_num[0] = num_ref_idx_l0_active;
	frame->ref_num[1] = num_ref_idx_l1_active;

	dev_dbg(sess->core->dev,
		"Frame %d; slice %u; slice_type %u; num_l0 %u; num_l1 %u\n",
		frame->poc, frame->cur_slice_idx, params->p.slice_type,
		frame->ref_num[0], frame->ref_num[1]);
}

static void codec_hevc_update_ldc_flag(struct codec_hevc *hevc)
{
	struct hevc_frame *frame = hevc->cur_frame;
	u32 slice_type = frame->cur_slice_type;
	int i;

	hevc->ldc_flag = 0;

	if (slice_type == I_SLICE)
		return;

	hevc->ldc_flag = 1;
	for (i = 0; (i < frame->ref_num[0]) && hevc->ldc_flag; i++) {
		if (frame->ref_poc_list[0][i] > frame->poc) {
			hevc->ldc_flag = 0;
			break;
		}
	}

	if (slice_type == P_SLICE)
		return;

	for (i = 0; (i < frame->ref_num[1]) && hevc->ldc_flag; i++) {
		if (frame->ref_poc_list[1][i] > frame->poc) {
			hevc->ldc_flag = 0;
			break;
		}
	}
}

/* Tag "old" frames that are no longer referenced */
static void codec_hevc_update_referenced(struct codec_hevc *hevc)
{
	union rpm_param *param = &hevc->rpm_param;
	struct hevc_frame *frame;
	int i;
	s32 curr_poc = hevc->curr_poc;

	list_for_each_entry(frame, &hevc->ref_frames_list, list) {
		int is_referenced = 0;
		s32 poc_tmp;

		if (!frame->referenced)
			continue;

		for (i = 0; i < MAX_REF_ACTIVE; i++) {
			int delt;

			if (param->p.CUR_RPS[i] & 0x8000)
				break;

			delt = param->p.CUR_RPS[i] &
			       ((1 << (RPS_USED_BIT - 1)) - 1);
			if (param->p.CUR_RPS[i] & (1 << (RPS_USED_BIT - 1))) {
				poc_tmp = curr_poc -
				      ((1 << (RPS_USED_BIT - 1)) - delt);
			} else {
				poc_tmp = curr_poc + delt;
			}

			if (poc_tmp == frame->poc) {
				is_referenced = 1;
				break;
			}
		}

		frame->referenced = is_referenced;
	}
}

static struct hevc_frame *
codec_hevc_get_next_ready_frame(struct codec_hevc *hevc)
{
	struct hevc_frame *tmp, *ret = NULL;

	list_for_each_entry(tmp, &hevc->ref_frames_list, list) {
		if (!tmp->show)
			continue;

		if (!ret || tmp->poc < ret->poc)
			ret = tmp;
	}

	return ret;
}

static void codec_hevc_publish_sideband(struct amvdec_session *sess,
					struct hevc_frame *frame,
					struct meson_vdec_el_buf *el_buf)
{
	struct vb2_buffer *vb = &frame->vbuf->vb2_buf;
	struct meson_vdec_frame_meta *meta;
	dma_addr_t bl_paddr;
	size_t bl_size;
	int ret;

	if (frame->meta.hdr_kind == MESON_VDEC_HDR_NONE && !el_buf)
		return;

	bl_paddr = vb2_dma_contig_plane_dma_addr(vb, 0);
	bl_size = vb2_plane_size(vb, 0);
	if (!bl_paddr) {
		meson_vdec_el_buf_put(el_buf);
		return;
	}

	meta = meson_vdec_sideband_alloc(sess, bl_paddr, bl_size, GFP_KERNEL);
	if (!meta) {
		meson_vdec_el_buf_put(el_buf);
		return;
	}

	meta->pts_ns = frame->timestamp;
	meta->has_mdcv = frame->meta.has_mdcv;
	meta->min_lum_10000 = frame->meta.min_lum_10000;
	meta->max_lum = frame->meta.max_lum;
	meta->has_cll = frame->meta.has_cll;
	meta->max_cll = frame->meta.max_cll;
	meta->max_fall = frame->meta.max_fall;
	meta->el_buf = el_buf;

	if (frame->meta.payload && frame->meta.payload_len) {
		ret = meson_vdec_sideband_set_payload(meta,
						      frame->meta.hdr_kind,
						      frame->meta.payload,
						      frame->meta.payload_len,
						      GFP_KERNEL);
		if (ret) {
			meson_vdec_sideband_put(meta);
			return;
		}
	}

	meson_vdec_sideband_publish(meta);
	meson_vdec_sideband_put(meta);
}

static void codec_hevc_output_frame(struct amvdec_session *sess,
				    struct codec_hevc *hevc,
				    struct hevc_frame *frame,
				    bool force_last,
				    struct meson_vdec_el_buf *el_buf)
{
	if (sess->is_internal_el) {
		meson_vdec_el_buf_put(el_buf);
		codec_hevc_el_push_ready(hevc, frame);
		return;
	}

	if (sess->multi_instance) {
		u32 flags = frame->vbuf_flags & ~V4L2_BUF_FLAG_LAST;

		if (force_last ||
		    (READ_ONCE(sess->should_stop) && hevc->frames_num <= 1 &&
		     READ_ONCE(sess->status) != STATUS_NEEDS_RESUME &&
		     !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) &&
		     !READ_ONCE(sess->cur_src_buf) &&
		     !READ_ONCE(sess->held_src_buf) &&
		     !amvdec_el_is_pending(sess)))
			flags |= V4L2_BUF_FLAG_LAST;

		codec_hevc_publish_sideband(sess, frame, el_buf);
		amvdec_dst_buf_done_ts(sess, frame->vbuf, V4L2_FIELD_NONE, 0,
				       frame->timestamp, frame->timecode,
				       flags);
	} else {
		meson_vdec_el_buf_put(el_buf);
		amvdec_dst_buf_done_offset(sess, frame->vbuf, frame->offset,
					   V4L2_FIELD_NONE, 0, false);
	}
}

/* Try to output as many frames as possible */
static void codec_hevc_show_frames(struct amvdec_session *sess)
{
	struct hevc_frame *tmp, *n;
	struct codec_hevc *hevc = sess->priv;

	while ((tmp = codec_hevc_get_next_ready_frame(hevc))) {
		struct meson_vdec_el_buf *el_buf = NULL;

		/*
		 * Reorder buffer guard: hold back frames until enough have
		 * accumulated to satisfy the display-reorder window, OR until
		 * curr_poc is valid (non-zero after the first IDR).
		 *
		 * curr_poc is s32; comparing it against 0 with != keeps the
		 * original intent (skip the guard at stream start when poc=0)
		 * while working correctly for negative POC values that arise
		 * in B-frame GOPs after a CRA.
		 */
		if (hevc->curr_poc != 0 &&
		    (hevc->frames_num <= tmp->num_reorder_pic))
			break;

		if (!sess->is_internal_el && tmp->meta.has_fel_el &&
		    sess->el_sess) {
			el_buf = codec_hevc_el_pop_ready(sess->el_sess,
							 tmp->timestamp,
							 tmp->poc);
			if (!el_buf &&
			    READ_ONCE(sess->el_sess->status) != STATUS_STOPPED &&
			    v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx) > 2 &&
			    tmp->el_wait_runs < HEVC_EL_WAIT_MAX_RUNS) {
				tmp->el_wait_runs++;
				break;
			}
		}

		dev_dbg(sess->core->dev, "DONE frame poc %d; buf %u\n",
			tmp->poc, codec_hevc_frame_idx(tmp));
		codec_hevc_output_frame(sess, hevc, tmp, false, el_buf);

		tmp->show = 0;
		hevc->frames_num--;
	}

	/* clean output frame buffer */
	list_for_each_entry_safe(tmp, n, &hevc->ref_frames_list, list) {
		if (tmp->referenced || tmp->show)
			continue;

		if (hevc->col_frame == tmp)
			hevc->col_frame = NULL;
		if (hevc->cur_frame == tmp)
			hevc->cur_frame = NULL;

		list_del(&tmp->list);
		codec_hevc_frame_free(tmp);
	}
}

static void codec_hevc_try_show_bl(struct amvdec_session *bl_sess)
{
	struct codec_hevc *bl_hevc;

	if (!bl_sess || READ_ONCE(bl_sess->stopping))
		return;

	bl_hevc = bl_sess->priv;
	if (!bl_hevc)
		return;

	mutex_lock(&bl_hevc->lock);
	codec_hevc_show_frames(bl_sess);
	mutex_unlock(&bl_hevc->lock);
}

static void
codec_hevc_write_workspace_regs(struct amvdec_session *sess,
				struct codec_hevc *hevc)
{
	struct amvdec_core *core = sess->core;
	u32 revision = core->platform->revision;
	dma_addr_t wkaddr = hevc->workspace_paddr;

	amvdec_write_dos(core, HEVCD_IPP_LINEBUFF_BASE, wkaddr + IPP_OFFSET);
	amvdec_write_dos(core, HEVC_RPM_BUFFER, wkaddr + RPM_OFFSET);
	amvdec_write_dos(core, HEVC_SHORT_TERM_RPS, wkaddr + SH_TM_RPS_OFFSET);
	amvdec_write_dos(core, HEVC_VPS_BUFFER, wkaddr + VPS_OFFSET);
	amvdec_write_dos(core, HEVC_SPS_BUFFER, wkaddr + SPS_OFFSET);
	amvdec_write_dos(core, HEVC_PPS_BUFFER, wkaddr + PPS_OFFSET);
	amvdec_write_dos(core, HEVC_SAO_UP, wkaddr + SAO_UP_OFFSET);

	if (codec_hevc_use_mmu(revision, sess->pixfmt_cap, hevc->is_10bit)) {
		amvdec_write_dos(core, HEVC_SAO_MMU_VH0_ADDR,
				 wkaddr + MMU_VBH_OFFSET);
		amvdec_write_dos(core, HEVC_SAO_MMU_VH1_ADDR,
				 wkaddr + MMU_VBH_OFFSET + (MMU_VBH_SIZE / 2));

		if (revision >= VDEC_REVISION_G12A)
			amvdec_write_dos(core, HEVC_ASSIST_MMU_MAP_ADDR,
					 hevc->common.mmu_map_paddr);
		else
			amvdec_write_dos(core, H265_MMU_MAP_BUFFER,
					 hevc->common.mmu_map_paddr);
	} else if (revision < VDEC_REVISION_G12A) {
		amvdec_write_dos(core, HEVC_STREAM_SWAP_BUFFER,
				 wkaddr + SWAP_BUF_OFFSET);
		amvdec_write_dos(core, HEVC_STREAM_SWAP_BUFFER2,
				 wkaddr + SWAP_BUF2_OFFSET);
	}

	amvdec_write_dos(core, HEVC_SCALELUT, wkaddr + SCALELUT_OFFSET);
	amvdec_write_dos(core, HEVC_DBLK_CFG4, wkaddr + DBLK_PARA_OFFSET);
	amvdec_write_dos(core, HEVC_DBLK_CFG5, wkaddr + DBLK_DATA_OFFSET);
	if (revision >= VDEC_REVISION_G12A)
		amvdec_write_dos(core, HEVC_DBLK_CFGE,
				 wkaddr + DBLK_DATA2_OFFSET);

	amvdec_write_dos(core, LMEM_DUMP_ADR, wkaddr + LMEM_OFFSET);
	if (hevc->aux_vaddr) {
		amvdec_write_dos(core, HEVC_AUX_ADR, hevc->aux_paddr);
		amvdec_write_dos(core, HEVC_AUX_DATA_SIZE,
				 (((SIZE_AUX) >> 4) << 16) | 0);
	}
}

static void codec_hevc_setup_parser(struct amvdec_core *core)
{
	u32 val;
	int i;

	amvdec_write_dos(core, HEVC_SHIFT_STARTCODE, 0x00000100);
	amvdec_write_dos(core, HEVC_SHIFT_EMULATECODE, 0x00000300);

	val = amvdec_read_dos(core, HEVC_PARSER_INT_CONTROL) & 0x03ffffff;
	val |= (3 << 29) | BIT(27) | BIT(24) | BIT(22) | BIT(7) | BIT(4) |
	       BIT(0);
	amvdec_write_dos(core, HEVC_PARSER_INT_CONTROL, val);
	amvdec_write_dos_bits(core, HEVC_SHIFT_STATUS, BIT(1) | BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_CONTROL,
			 (3 << 6) | BIT(5) | BIT(2) | BIT(0));
	amvdec_write_dos(core, HEVC_CABAC_CONTROL, 1);
	amvdec_write_dos(core, HEVC_PARSER_CORE_CONTROL, 1);

	amvdec_write_dos(core, HEVC_IQIT_SCALELUT_WR_ADDR, 0);
	for (i = 0; i < 1024; ++i)
		amvdec_write_dos(core, HEVC_IQIT_SCALELUT_DATA, 0);

	amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE, BIT(16));
	for (i = 0; i < ARRAY_SIZE(vdec_hevc_parser_cmd); ++i)
		amvdec_write_dos(core, HEVC_PARSER_CMD_WRITE,
				 vdec_hevc_parser_cmd[i]);

	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_0, PARSER_CMD_SKIP_CFG_0);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_1, PARSER_CMD_SKIP_CFG_1);
	amvdec_write_dos(core, HEVC_PARSER_CMD_SKIP_2, PARSER_CMD_SKIP_CFG_2);
	amvdec_write_dos(core, HEVC_PARSER_IF_CONTROL,
			 BIT(5) | BIT(2) | BIT(0));

	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(0));
	amvdec_write_dos(core, HEVCD_IPP_TOP_CNTL, BIT(1));
}

static int codec_hevc_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc;
	u32 val;
	int ret;

	hevc = kzalloc(sizeof(*hevc), GFP_KERNEL);
	if (!hevc)
		return -ENOMEM;

	INIT_LIST_HEAD(&hevc->ref_frames_list);
	spin_lock_init(&hevc->el_au_lock);
	INIT_LIST_HEAD(&hevc->el_au_list);
	atomic_set(&hevc->el_au_count, 0);
	hevc->curr_poc = INVALID_POC;

	/*
	 * DVB: do not attempt to decode until we lock onto an IDR/BLA/CRA.
	 * This prevents spurious "Couldn't find ref. frame" warnings and
	 * corrupted output when the decoder is started mid-broadcast.
	 */
	hevc->stream_synced = false;
	hevc->consecutive_ref_errors = 0;
	hevc->needs_resync = false;

	/* Allocate memory for the HEVC decoder's state */
	hevc->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						   &hevc->workspace_paddr,
						   GFP_KERNEL);
	if (!hevc->workspace_vaddr) {
		ret = -ENOMEM;
		goto free_hevc;
	}

	/* AUX buffers */
	hevc->aux_vaddr = dma_alloc_coherent(core->dev, SIZE_AUX,
					     &hevc->aux_paddr, GFP_KERNEL);
	if (!hevc->aux_vaddr) {
		ret = -ENOMEM;
		goto free_workspace;
	}

	mutex_init(&hevc->lock);
	sess->priv = hevc;

	/*
	 * In multi-instance mode, hardware registers are programmed on every
	 * scheduled AU run so starting a second session never disturbs an
	 * active decode on the HEVC core.
	 */
	if (sess->multi_instance)
		return 0;

	codec_hevc_write_workspace_regs(sess, hevc);

	val = BIT(0); /* stream_fetch_enable */
	if (core->platform->revision >= VDEC_REVISION_G12A)
		val |= (0xf << 25); /* arwlen_axi_max */
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, val);

	codec_hevc_setup_parser(core);
	amvdec_write_dos(core, HEVC_DEC_STATUS_REG, 0);
	amvdec_write_dos(core, HEVC_DECODE_SIZE, 0);

	amvdec_write_dos(core, HEVC_WAIT_FLAG, 1);

	/* clear mailbox interrupt */
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	/* enable mailbox interrupt */
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
	/* disable PSCALE for hardware sharing */
	amvdec_write_dos(core, HEVC_PSCALE_CTRL, 0);
	/* Let the uCode do all the parsing */
	amvdec_write_dos(core, NAL_SEARCH_CTL, 0xc);

	amvdec_write_dos(core, DECODE_STOP_POS, 0);
	amvdec_write_dos(core, HEVC_DECODE_MODE, DECODE_MODE_SINGLE);
	amvdec_write_dos(core, HEVC_DECODE_MODE2, 0);

	return 0;

free_workspace:
	dma_free_coherent(core->dev, SIZE_WORKSPACE,
			  hevc->workspace_vaddr, hevc->workspace_paddr);
free_hevc:
	kfree(hevc);
	return ret;
}

static void __codec_hevc_flush_output(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	struct hevc_frame *tmp, *n;

	while ((tmp = codec_hevc_get_next_ready_frame(hevc))) {
		struct meson_vdec_el_buf *el_buf = NULL;

		if (!sess->is_internal_el && tmp->meta.has_fel_el &&
		    sess->el_sess)
			el_buf = codec_hevc_el_pop_ready(sess->el_sess,
							 tmp->timestamp,
							 tmp->poc);
		codec_hevc_output_frame(sess, hevc, tmp, false, el_buf);
		tmp->show = 0;
		hevc->frames_num--;
	}

	list_for_each_entry_safe(tmp, n, &hevc->ref_frames_list, list) {
		list_del(&tmp->list);
		codec_hevc_frame_free(tmp);
	}

	hevc->cur_frame = NULL;
	hevc->col_frame = NULL;
}

static bool codec_hevc_complete_empty_last(struct amvdec_session *sess)
{
	struct vb2_v4l2_buffer *vbuf;
	unsigned int i;

	vbuf = v4l2_m2m_dst_buf_remove(sess->m2m_ctx);
	if (!vbuf)
		return false;

	for (i = 0; i < vbuf->vb2_buf.num_planes; i++)
		vb2_set_plane_payload(&vbuf->vb2_buf, i, 0);

	vbuf->field = V4L2_FIELD_NONE;
	vbuf->sequence = sess->sequence_cap++;
	vbuf->flags |= V4L2_BUF_FLAG_LAST;
	v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_DONE);
	return true;
}

static void codec_hevc_drain_multi_locked(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	struct hevc_frame *tmp, *n;
	bool had_frames = false;

	if (READ_ONCE(sess->eos_sent)) {
		if (READ_ONCE(sess->need_last_buf) &&
		    codec_hevc_complete_empty_last(sess))
			WRITE_ONCE(sess->need_last_buf, false);
		return;
	}

	if (!sess->is_internal_el && sess->el_sess &&
	    !amvdec_el_is_pending(sess)) {
		struct codec_hevc *el_hevc = sess->el_sess->priv;

		if (el_hevc) {
			mutex_lock_nested(&el_hevc->lock, SINGLE_DEPTH_NESTING);
			__codec_hevc_flush_output(sess->el_sess);
			mutex_unlock(&el_hevc->lock);
		}
	}

	while ((tmp = codec_hevc_get_next_ready_frame(hevc))) {
		struct meson_vdec_el_buf *el_buf = NULL;

		had_frames = true;
		if (!sess->is_internal_el && tmp->meta.has_fel_el &&
		    sess->el_sess)
			el_buf = codec_hevc_el_pop_ready(sess->el_sess,
							 tmp->timestamp,
							 tmp->poc);
		codec_hevc_output_frame(sess, hevc, tmp, hevc->frames_num <= 1,
					el_buf);
		tmp->show = 0;
		hevc->frames_num--;
	}

	list_for_each_entry_safe(tmp, n, &hevc->ref_frames_list, list) {
		list_del(&tmp->list);
		codec_hevc_frame_free(tmp);
	}

	hevc->cur_frame = NULL;
	hevc->col_frame = NULL;

	if (!had_frames) {
		if (!codec_hevc_complete_empty_last(sess))
			WRITE_ONCE(sess->need_last_buf, true);
		amvdec_queue_eos_event(sess);
	}
}

static void codec_hevc_flush_output(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	enum amvdec_status status;

	if (!hevc)
		return;

	mutex_lock(&hevc->lock);
	status = READ_ONCE(sess->status);
	if (sess->multi_instance && READ_ONCE(sess->should_stop) &&
	    !READ_ONCE(sess->stopping) &&
	    (status == STATUS_RUNNING || status == STATUS_INIT) &&
	    !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) &&
	    !READ_ONCE(sess->cur_src_buf) &&
	    !READ_ONCE(sess->held_src_buf) &&
	    !amvdec_el_is_pending(sess))
		codec_hevc_drain_multi_locked(sess);
	else
		__codec_hevc_flush_output(sess);
	mutex_unlock(&hevc->lock);
}

static int codec_hevc_stop(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	struct amvdec_core *core = sess->core;

	mutex_lock(&hevc->lock);
	__codec_hevc_flush_output(sess);
	codec_hevc_au_meta_reset(&hevc->cur_au_meta);

	if (sess->is_internal_el) {
		struct hevc_el_au *au;

		codec_hevc_el_free_au(hevc->cur_el_au);
		hevc->cur_el_au = NULL;
		codec_hevc_el_free_au(hevc->held_el_au);
		hevc->held_el_au = NULL;
		while ((au = codec_hevc_el_dequeue_au(hevc)))
			codec_hevc_el_free_au(au);
		atomic_set(&sess->el_inflight, 0);
		codec_hevc_el_pool_destroy(hevc);
	}

	if (hevc->workspace_vaddr)
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  hevc->workspace_vaddr,
				  hevc->workspace_paddr);

	if (hevc->aux_vaddr)
		dma_free_coherent(core->dev, SIZE_AUX,
				  hevc->aux_vaddr, hevc->aux_paddr);

	if (hevc->au_vaddr) {
		dma_free_coherent(core->dev, hevc->au_size,
				  hevc->au_vaddr, hevc->au_paddr);
		hevc->au_vaddr = NULL;
		hevc->au_size = 0;
	}

	kvfree(hevc->scan_buf);
	hevc->scan_buf = NULL;
	hevc->scan_buf_size = 0;

	codec_hevc_free_fbc_buffers(sess, &hevc->common);
	mutex_unlock(&hevc->lock);
	mutex_destroy(&hevc->lock);

	return 0;
}

static struct hevc_frame *
codec_hevc_get_frame_by_poc(struct codec_hevc *hevc, s32 poc)
{
	struct hevc_frame *tmp;

	list_for_each_entry(tmp, &hevc->ref_frames_list, list) {
		if (tmp->poc == poc)
			return tmp;
	}

	return NULL;
}

static struct hevc_frame *
codec_hevc_get_frame_by_idx(struct codec_hevc *hevc, u32 idx)
{
	struct hevc_frame *tmp;

	list_for_each_entry(tmp, &hevc->ref_frames_list, list) {
		if (codec_hevc_frame_idx(tmp) == idx)
			return tmp;
	}

	return NULL;
}

static struct hevc_frame *
codec_hevc_prepare_new_frame(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct hevc_frame *new_frame = NULL;
	struct codec_hevc *hevc = sess->priv;
	struct vb2_v4l2_buffer *vbuf = NULL;
	union rpm_param *params = &hevc->rpm_param;
	u32 tries;

	new_frame = kzalloc_obj(*new_frame, GFP_KERNEL);
	if (!new_frame)
		return ERR_PTR(-ENOMEM);

	if (sess->is_internal_el) {
		struct hevc_el_pool *pool = hevc->el_pool;
		struct hevc_el_slot *slot = NULL;
		unsigned long flags;
		unsigned long idx;

		if (!pool) {
			kfree(new_frame);
			return ERR_PTR(-EAGAIN);
		}

		spin_lock_irqsave(&pool->lock, flags);
		idx = find_first_bit(pool->free_mask, pool->num_bufs);
		if (idx < pool->num_bufs) {
			clear_bit(idx, pool->free_mask);
			kref_get(&pool->ref);
			slot = &pool->slots[idx];
			refcount_set(&slot->pub.refcnt, 1);
			slot->pub.coded_w = hevc->width;
			slot->pub.coded_h = hevc->height;
			slot->pub.crop_x = hevc->crop_left;
			slot->pub.crop_y = hevc->crop_top;
			slot->pub.crop_w = hevc->dst_width;
			slot->pub.crop_h = hevc->dst_height;
			slot->pub.is_10bit = !!hevc->is_10bit;
		}
		spin_unlock_irqrestore(&pool->lock, flags);

		if (!slot) {
			kfree(new_frame);
			return ERR_PTR(-EAGAIN);
		}

		new_frame->el_slot = slot;
		new_frame->buf_idx = slot->idx;
		new_frame->referenced = 1;
		new_frame->show = 1;
		new_frame->poc = hevc->curr_poc;
		new_frame->cur_slice_type = params->p.slice_type;
		new_frame->num_reorder_pic = params->p.sps_num_reorder_pics_0;
		if (hevc->cur_el_au)
			new_frame->timestamp = hevc->cur_el_au->timestamp;

		list_add_tail(&new_frame->list, &hevc->ref_frames_list);
		hevc->frames_num++;
		return new_frame;
	}

	/*
	 * Avoid aliasing a CAPTURE buffer that is still referenced in
	 * ref_frames_list (returned to userspace and re-queued while
	 * still needed as an inter-frame reference).
	 */
	tries = v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx);
	while (tries--) {
		struct vb2_v4l2_buffer *cand =
			v4l2_m2m_dst_buf_remove(sess->m2m_ctx);

		if (!cand)
			break;

		if (!codec_hevc_get_frame_by_idx(hevc, cand->vb2_buf.index)) {
			vbuf = cand;
			break;
		}

		v4l2_m2m_buf_queue(sess->m2m_ctx, cand);
	}

	if (!vbuf) {
		if (sess->multi_instance)
			dev_dbg(sess->core->dev,
				"No unreferenced dst buffer available\n");
		else
			dev_err(sess->core->dev, "No dst buffer available\n");
		kfree(new_frame);
		return ERR_PTR(-EAGAIN);
	}

	WRITE_ONCE(hevc->waiting_for_dst, false);

	new_frame->vbuf = vbuf;
	new_frame->buf_idx = vbuf->vb2_buf.index;
	new_frame->referenced = 1;
	new_frame->show = 1;
	new_frame->poc = hevc->curr_poc;
	new_frame->cur_slice_type = params->p.slice_type;
	new_frame->num_reorder_pic = params->p.sps_num_reorder_pics_0;
	if (sess->multi_instance && sess->cur_src_buf) {
		new_frame->timestamp = sess->cur_src_buf->vb2_buf.timestamp;
		new_frame->timecode = sess->cur_src_buf->timecode;
		new_frame->vbuf_flags = sess->cur_src_buf->flags;
		new_frame->meta = hevc->cur_au_meta;
		memset(&hevc->cur_au_meta, 0, sizeof(hevc->cur_au_meta));
	} else {
		new_frame->offset = amvdec_read_dos(core,
						    HEVC_SHIFT_BYTE_COUNT);
	}

	list_add_tail(&new_frame->list, &hevc->ref_frames_list);
	hevc->frames_num++;

	return new_frame;
}

/*
 * codec_hevc_is_random_access_point - test whether the current NAL unit is a
 * valid starting point for a new decode sequence.
 *
 * IDR and BLA variants unconditionally clear the DPB so they are always safe.
 * CRA (Clean Random Access, type 21) is also a valid entry point: broadcast
 * encoders insert them frequently and they carry a complete intra-coded
 * picture.  The first inter frame after a CRA may reference pictures that
 * preceded the CRA in display order (so-called "RASL" frames); those will
 * produce one round of missing-reference warnings, but subsequent frames
 * decode cleanly.  Accepting CRA here is therefore the right trade-off for
 * live DVB: viewers get a picture within a few hundred milliseconds rather
 * than waiting for the encoder's next full IDR.
 */
static bool codec_hevc_is_random_access_point(struct codec_hevc *hevc)
{
	u32 nal = hevc->rpm_param.p.m_nalUnitType;

	/* Only start a new random-access sequence on the first slice */
	if (hevc->rpm_param.p.slice_segment_address != 0)
		return false;

	return nal == NAL_UNIT_CODED_SLICE_IDR     ||
	       nal == NAL_UNIT_CODED_SLICE_IDR_N_LP ||
	       nal == NAL_UNIT_CODED_SLICE_BLA      ||
	       nal == NAL_UNIT_CODED_SLICE_BLANT    ||
	       nal == NAL_UNIT_CODED_SLICE_BLA_N_LP ||
	       nal == NAL_UNIT_CODED_SLICE_CRA;
}

static void codec_hevc_ack_discard(struct amvdec_session *sess, bool drop_ts)
{
	struct amvdec_core *core = sess->core;

	if (drop_ts && !sess->multi_instance) {
		u32 offset = amvdec_read_dos(core, HEVC_SHIFT_BYTE_COUNT);
		struct amvdec_timestamp *tmp, *n;
		unsigned long flags;
		int dropped = 0;

		spin_lock_irqsave(&sess->ts_spinlock, flags);
		list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
			s32 delta = (s32)(offset - tmp->offset);

			if (delta < 0) {
				if (!dropped && delta > -(s32)SZ_4K) {
					list_del(&tmp->list);
					kfree(tmp);
					dropped++;
				}
				break;
			}

			list_del(&tmp->list);
			kfree(tmp);
			dropped++;
		}
		spin_unlock_irqrestore(&sess->ts_spinlock, flags);

		if (dropped) {
			atomic_sub(dropped, &sess->esparser_queued_bufs);
			schedule_work(&sess->esparser_queue_work);
		}
	}

	amvdec_write_dos(core, HEVC_DEC_STATUS_REG, HEVC_ACTION_DONE);
	amvdec_write_dos(core, HEVC_MCPU_INTR_REQ, AMRISC_MAIN_REQ);
}

/*
 * codec_hevc_reset_stream_state - flush the DPB and reset all POC tracking.
 *
 * Called when a stream discontinuity is detected (e.g. after a DVB channel
 * change, a transport-stream splice, or too many consecutive missing-reference
 * errors).  After this call the decoder is in the same state as after
 * codec_hevc_start(), waiting for the next random-access point before it will
 * accept any inter frames.
 *
 * Must be called with hevc->lock held.
 */
static void codec_hevc_reset_stream_state(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;

	dev_dbg(sess->core->dev,
		"HEVC: stream discontinuity detected — resetting DPB and POC state\n");

	/*
	 * Flush all frames that are ready to be displayed so the V4L2
	 * framework gets its buffers back.  Frames that are referenced but
	 * not yet shown (display-reorder buffer) are freed below; the core
	 * recycles their vbufs when the session restarts or they fall out of
	 * the M2M queue naturally.
	 */
	__codec_hevc_flush_output(sess);

	/* Reset all POC tracking — stale values cause wrong ref-list deltas */
	hevc->curr_poc      = INVALID_POC;
	hevc->prev_tid0_poc = 0;
	hevc->col_poc       = INVALID_POC;
	hevc->cur_frame     = NULL;
	hevc->col_frame     = NULL;

	/* Reset error counters and re-arm sync detection */
	hevc->consecutive_ref_errors = 0;
	hevc->needs_resync            = false;
	hevc->stream_synced           = false;
	WRITE_ONCE(hevc->waiting_for_dst, false);
	amvdec_write_dos(sess->core, HEVC_AUX_DATA_SIZE,
			 (((SIZE_AUX) >> 4) << 16) | 0);
}

static void
codec_hevc_set_sao(struct amvdec_session *sess, struct hevc_frame *frame)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	struct vb2_buffer *vb = frame->vbuf ? &frame->vbuf->vb2_buf : NULL;
	u32 buf_idx = codec_hevc_frame_idx(frame);
	dma_addr_t plane0_paddr = codec_hevc_frame_paddr(frame);
	union rpm_param *param = &hevc->rpm_param;
	u32 pic_height_cu =
		(hevc->height + hevc->lcu_size - 1) / hevc->lcu_size;
	u32 sao_mem_unit = (hevc->lcu_size == 16 ? 9 :
			   hevc->lcu_size == 32 ? 14 : 24) << 4;
	u32 sao_vb_size = (sao_mem_unit + (2 << 4)) * pic_height_cu;
	u32 misc_flag0 = param->p.misc_flag0;
	dma_addr_t buf_y_paddr;
	dma_addr_t buf_u_v_paddr;
	u32 slice_deblocking_filter_disabled_flag;
	u32 val, val_2;

	val = (amvdec_read_dos(core, HEVC_SAO_CTRL0) & ~0xf) |
	      ilog2(hevc->lcu_size);
	amvdec_write_dos(core, HEVC_SAO_CTRL0, val);

	amvdec_write_dos(core, HEVC_SAO_PIC_SIZE,
			 hevc->width | (hevc->height << 16));
	amvdec_write_dos(core, HEVC_SAO_PIC_SIZE_LCU,
			 (hevc->lcu_x_num - 1) | (hevc->lcu_y_num - 1) << 16);

	if (codec_hevc_use_downsample(sess->pixfmt_cap, hevc->is_10bit))
		buf_y_paddr = hevc->common.fbc_buffer_paddr[buf_idx];
	else if (codec_hevc_use_mmu(core->platform->revision, sess->pixfmt_cap,
				    hevc->is_10bit))
		buf_y_paddr = plane0_paddr + MMU_COMPRESS_HEADER_SIZE;
	else
		buf_y_paddr = plane0_paddr;

	if (codec_hevc_use_fbc(sess->pixfmt_cap, hevc->is_10bit)) {
		val = amvdec_read_dos(core, HEVC_SAO_CTRL5) & ~0xff0000;
		amvdec_write_dos(core, HEVC_SAO_CTRL5, val);
		amvdec_write_dos(core, HEVC_CM_BODY_START_ADDR, buf_y_paddr);
	}

	if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M && vb) {
		buf_y_paddr =
		       vb2_dma_contig_plane_dma_addr(vb, 0);
		buf_u_v_paddr =
		       vb2_dma_contig_plane_dma_addr(vb, 1);
		amvdec_write_dos(core, HEVC_SAO_Y_START_ADDR, buf_y_paddr);
		amvdec_write_dos(core, HEVC_SAO_C_START_ADDR, buf_u_v_paddr);
		amvdec_write_dos(core, HEVC_SAO_Y_WPTR, buf_y_paddr);
		amvdec_write_dos(core, HEVC_SAO_C_WPTR, buf_u_v_paddr);
	}

	if (codec_hevc_use_mmu(core->platform->revision, sess->pixfmt_cap,
			       hevc->is_10bit)) {
		dma_addr_t header_adr = plane0_paddr;

		if (codec_hevc_use_downsample(sess->pixfmt_cap, hevc->is_10bit))
			header_adr = hevc->common.mmu_header_paddr[buf_idx];
		amvdec_write_dos(core, HEVC_CM_HEADER_START_ADDR, header_adr);
		/* use HEVC_CM_HEADER_START_ADDR */
		amvdec_write_dos_bits(core, HEVC_SAO_CTRL5, BIT(10));
		amvdec_write_dos_bits(core, HEVC_SAO_CTRL9, BIT(0));
	} else if (core->platform->revision >= VDEC_REVISION_G12A) {
		amvdec_clear_dos_bits(core, HEVC_SAO_CTRL5, BIT(10));
		amvdec_clear_dos_bits(core, HEVC_SAO_CTRL9, BIT(0));
	}

	amvdec_write_dos(core, HEVC_SAO_Y_LENGTH,
			 amvdec_get_output_size(sess));
	amvdec_write_dos(core, HEVC_SAO_C_LENGTH,
			 (amvdec_get_output_size(sess) / 2));

	if (frame->cur_slice_idx == 0) {
		if (core->platform->revision >= VDEC_REVISION_G12A) {
			if (core->platform->revision >= VDEC_REVISION_SM1)
				val = 0xfc << 8;
			else
				val = 0x54 << 8;

			/* enable first, compressed write */
			if (codec_hevc_use_fbc(sess->pixfmt_cap,
					       hevc->is_10bit))
				val |= BIT(8);

			/* enable second, uncompressed write */
			if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M)
				val |= BIT(9);

			/* dblk pipeline mode=1 for performance */
			if (hevc->width >= 1280)
				val |= BIT(4);

			amvdec_write_dos(core, HEVC_DBLK_CFGB, val);
			amvdec_write_dos(core, HEVC_DBLK_STS1 + 16, BIT(28));
		}

		amvdec_write_dos(core, HEVC_DBLK_CFG2,
				 hevc->width | (hevc->height << 16));

		val = 0;
		if ((misc_flag0 >> PCM_ENABLE_FLAG_BIT) & 0x1)
			val |= ((misc_flag0 >>
				 PCM_LOOP_FILTER_DISABLED_FLAG_BIT) & 0x1) << 3;

		val |= (param->p.pps_cb_qp_offset & 0x1f) << 4;
		val |= (param->p.pps_cr_qp_offset & 0x1f) << 9;
		val |= (hevc->lcu_size == 64) ? 0 :
		       ((hevc->lcu_size == 32) ? 1 : 2);
		amvdec_write_dos(core, HEVC_DBLK_CFG1, val);
	}

	val = amvdec_read_dos(core, HEVC_SAO_CTRL1) & ~0x3ff3;
	val |= 0xff0; /* Set endianness for 2-bytes swaps (nv12) */
	if (core->platform->revision < VDEC_REVISION_G12A) {
		if (!codec_hevc_use_fbc(sess->pixfmt_cap, hevc->is_10bit))
			val |= BIT(0); /* disable cm compression */
		/* TOFIX: Handle Amlogic Framebuffer compression */
	}

	amvdec_write_dos(core, HEVC_SAO_CTRL1, val);

	if (!codec_hevc_use_fbc(sess->pixfmt_cap, hevc->is_10bit)) {
		/* no downscale for NV12 */
		val = amvdec_read_dos(core, HEVC_SAO_CTRL5) & ~0xff0000;
		amvdec_write_dos(core, HEVC_SAO_CTRL5, val);
	}

	val = amvdec_read_dos(core, HEVCD_IPP_AXIIF_CONFIG) & ~0x30;
	val |= 0xf;
	amvdec_write_dos(core, HEVCD_IPP_AXIIF_CONFIG, val);

	val = 0;
	val_2 = amvdec_read_dos(core, HEVC_SAO_CTRL0);
	val_2 &= (~0x300);

	slice_deblocking_filter_disabled_flag = (misc_flag0 >>
			SLICE_DEBLOCKING_FILTER_DISABLED_FLAG_BIT) & 0x1;
	if ((misc_flag0 & (1 << DEBLOCKING_FILTER_OVERRIDE_ENABLED_FLAG_BIT)) &&
	    (misc_flag0 & (1 << DEBLOCKING_FILTER_OVERRIDE_FLAG_BIT))) {
		val |= slice_deblocking_filter_disabled_flag << 2;

		if (!slice_deblocking_filter_disabled_flag) {
			val |= (param->p.slice_beta_offset_div2 & 0xf) << 3;
			val |= (param->p.slice_tc_offset_div2 & 0xf) << 7;
		}
	} else {
		val |=
			((misc_flag0 >>
			  PPS_DEBLOCKING_FILTER_DISABLED_FLAG_BIT) & 0x1) << 2;

		if (((misc_flag0 >> PPS_DEBLOCKING_FILTER_DISABLED_FLAG_BIT) &
			0x1) == 0) {
			val |= (param->p.pps_beta_offset_div2 & 0xf) << 3;
			val |= (param->p.pps_tc_offset_div2 & 0xf) << 7;
		}
	}
	if ((misc_flag0 & (1 << PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT)) &&
	    ((misc_flag0 & (1 << SLICE_SAO_LUMA_FLAG_BIT)) ||
	   (misc_flag0 & (1 << SLICE_SAO_CHROMA_FLAG_BIT)) ||
	   (!slice_deblocking_filter_disabled_flag))) {
		val |=
			((misc_flag0 >>
			  SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT)
			 & 0x1)	<< 1;
		val_2 |=
			((misc_flag0 >>
			  SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT)
			& 0x1) << 9;
	} else {
		val |=
			((misc_flag0 >>
			  PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT)
			 & 0x1) << 1;
		val_2 |=
			((misc_flag0 >>
			  PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED_FLAG_BIT)
			 & 0x1) << 9;
	}

	amvdec_write_dos(core, HEVC_DBLK_CFG9, val);
	amvdec_write_dos(core, HEVC_SAO_CTRL0, val_2);

	amvdec_write_dos(core, HEVC_sao_mem_unit, sao_mem_unit);
	amvdec_write_dos(core, HEVC_SAO_ABV,
			 hevc->workspace_paddr + SAO_ABV_OFFSET);
	amvdec_write_dos(core, HEVC_sao_vb_size, sao_vb_size);
	amvdec_write_dos(core, HEVC_SAO_VB,
			 hevc->workspace_paddr + SAO_VB_OFFSET);
}

static dma_addr_t codec_hevc_get_frame_mv_paddr(struct codec_hevc *hevc,
						struct hevc_frame *frame)
{
	return hevc->workspace_paddr + MPRED_MV_OFFSET +
		(codec_hevc_frame_idx(frame) * MPRED_MV_BUF_SIZE);
}

static void
codec_hevc_set_mpred_ctrl(struct amvdec_core *core, struct codec_hevc *hevc)
{
	union rpm_param *param = &hevc->rpm_param;
	u32 slice_type = param->p.slice_type;
	u32 lcu_size_log2 = ilog2(hevc->lcu_size);
	u32 val;

	val = slice_type |
	      MPRED_CTRL0_ABOVE_EN |
	      MPRED_CTRL0_MV_WR_EN |
	      MPRED_CTRL0_BUF_LINEAR |
	      (lcu_size_log2 << 16) |
	      (3 << 20) | /* cu_size_log2 */
	      (param->p.log2_parallel_merge_level << 24);

	if (slice_type != I_SLICE)
		val |= MPRED_CTRL0_MV_RD_EN;

	if (param->p.collocated_from_l0_flag)
		val |= MPRED_CTRL0_COL_FROM_L0;

	if (param->p.slice_temporal_mvp_enable_flag)
		val |= MPRED_CTRL0_TMVP;

	if (hevc->ldc_flag)
		val |= MPRED_CTRL0_LDC;

	if (param->p.dependent_slice_segment_flag)
		val |= MPRED_CTRL0_NEW_SLI_SEG;

	if (param->p.slice_segment_address == 0)
		val |= MPRED_CTRL0_NEW_PIC |
		       MPRED_CTRL0_NEW_TILE;

	amvdec_write_dos(core, HEVC_MPRED_CTRL0, val);

	val = (5 - param->p.five_minus_max_num_merge_cand) |
	      (AMVP_MAX_NUM_CANDS << 4) |
	      (AMVP_MAX_NUM_CANDS_MEM << 8) |
	      (NUM_CHROMA_MODE << 12) |
	      (DM_CHROMA_IDX << 16);
	amvdec_write_dos(core, HEVC_MPRED_CTRL1, val);
}

static void codec_hevc_set_mpred_mv(struct amvdec_core *core,
				    struct codec_hevc *hevc,
				    struct hevc_frame *frame,
				    struct hevc_frame *col_frame)
{
	union rpm_param *param = &hevc->rpm_param;
	u32 lcu_size_log2 = ilog2(hevc->lcu_size);
	u32 mv_mem_unit = lcu_size_log2 == 6 ? 0x200 :
			  lcu_size_log2 == 5 ? 0x80 : 0x20;
	dma_addr_t col_mv_rd_start_addr, col_mv_rd_ptr, col_mv_rd_end_addr;
	dma_addr_t mpred_mv_wr_ptr;

	amvdec_read_dos(core, HEVC_MPRED_CURR_LCU);

	col_mv_rd_start_addr = codec_hevc_get_frame_mv_paddr(hevc, col_frame);
	mpred_mv_wr_ptr = codec_hevc_get_frame_mv_paddr(hevc, frame) +
			  (hevc->slice_addr * mv_mem_unit);
	col_mv_rd_ptr = col_mv_rd_start_addr +
			(hevc->slice_addr * mv_mem_unit);
	col_mv_rd_end_addr = col_mv_rd_start_addr +
			     (hevc->lcu_total * mv_mem_unit);

	amvdec_write_dos(core, HEVC_MPRED_MV_WR_START_ADDR,
			 codec_hevc_get_frame_mv_paddr(hevc, frame));
	amvdec_write_dos(core, HEVC_MPRED_MV_RD_START_ADDR,
			 col_mv_rd_start_addr);

	if (param->p.slice_segment_address == 0) {
		amvdec_write_dos(core, HEVC_MPRED_ABV_START_ADDR,
				 hevc->workspace_paddr + MPRED_ABV_OFFSET);
		amvdec_write_dos(core, HEVC_MPRED_MV_WPTR, mpred_mv_wr_ptr);
		amvdec_write_dos(core, HEVC_MPRED_MV_RPTR,
				 col_mv_rd_start_addr);
	} else {
		amvdec_write_dos(core, HEVC_MPRED_MV_RPTR, col_mv_rd_ptr);
	}

	amvdec_write_dos(core, HEVC_MPRED_MV_RD_END_ADDR, col_mv_rd_end_addr);
}

/* Update motion prediction with the current slice */
static void codec_hevc_set_mpred(struct amvdec_session *sess,
				 struct hevc_frame *frame,
				 struct hevc_frame *col_frame)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	u32 *ref_num = frame->ref_num;
	s32 *ref_poc_l0 = frame->ref_poc_list[0];
	s32 *ref_poc_l1 = frame->ref_poc_list[1];
	u32 val;
	int i;

	codec_hevc_set_mpred_ctrl(core, hevc);
	codec_hevc_set_mpred_mv(core, hevc, frame, col_frame);

	amvdec_write_dos(core, HEVC_MPRED_PIC_SIZE,
			 hevc->width | (hevc->height << 16));

	val = ((hevc->lcu_x_num - 1) | (hevc->lcu_y_num - 1) << 16);
	amvdec_write_dos(core, HEVC_MPRED_PIC_SIZE_LCU, val);

	amvdec_write_dos(core, HEVC_MPRED_REF_NUM,
			 (ref_num[1] << 8) | ref_num[0]);
	amvdec_write_dos(core, HEVC_MPRED_REF_EN_L0, (1 << ref_num[0]) - 1);
	amvdec_write_dos(core, HEVC_MPRED_REF_EN_L1, (1 << ref_num[1]) - 1);

	amvdec_write_dos(core, HEVC_MPRED_CUR_POC, hevc->curr_poc);
	amvdec_write_dos(core, HEVC_MPRED_COL_POC, hevc->col_poc);

	for (i = 0; i < MAX_REF_ACTIVE; ++i) {
		amvdec_write_dos(core, HEVC_MPRED_L0_REF00_POC + i * 4,
				 ref_poc_l0[i]);
		amvdec_write_dos(core, HEVC_MPRED_L1_REF00_POC + i * 4,
				 ref_poc_l1[i]);
	}
}

/*  motion compensation reference cache controller */
static void codec_hevc_set_mcrcc(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	u32 val, val_2;
	int l0_cnt = 0;
	int l1_cnt = 0x7fff;

	if (!codec_hevc_use_fbc(sess->pixfmt_cap, hevc->is_10bit)) {
		l0_cnt = hevc->cur_frame->ref_num[0];
		l1_cnt = hevc->cur_frame->ref_num[1];
	}

	if (hevc->cur_frame->cur_slice_type == I_SLICE) {
		amvdec_write_dos(core, HEVCD_MCRCC_CTL1, 0);
		return;
	}

	if (hevc->cur_frame->cur_slice_type == P_SLICE) {
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR,
				 BIT(1));
		val = amvdec_read_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR);
		val &= 0xffff;
		val |= (val << 16);
		amvdec_write_dos(core, HEVCD_MCRCC_CTL2, val);

		if (l0_cnt == 1) {
			amvdec_write_dos(core, HEVCD_MCRCC_CTL3, val);
		} else {
			val = amvdec_read_dos(core,
					      HEVCD_MPP_ANC_CANVAS_DATA_ADDR);
			val &= 0xffff;
			val |= (val << 16);
			amvdec_write_dos(core, HEVCD_MCRCC_CTL3, val);
		}
	} else { /* B_SLICE */
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 0);
		val = amvdec_read_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR);
		val &= 0xffff;
		val |= (val << 16);
		amvdec_write_dos(core, HEVCD_MCRCC_CTL2, val);

		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR,
				 BIT(12) | BIT(1));
		val_2 = amvdec_read_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR);
		val_2 &= 0xffff;
		val_2 |= (val_2 << 16);
		if (val == val_2 && l1_cnt > 1) {
			val_2 = amvdec_read_dos(core,
						HEVCD_MPP_ANC_CANVAS_DATA_ADDR);
			val_2 &= 0xffff;
			val_2 |= (val_2 << 16);
		}
		amvdec_write_dos(core, HEVCD_MCRCC_CTL3, val_2);
	}

	/* enable mcrcc progressive-mode */
	amvdec_write_dos(core, HEVCD_MCRCC_CTL1, 0xff0);
}

/*
 * codec_hevc_set_ref_list - program the hardware canvas reference list.
 *
 * DVB robustness changes vs. the original:
 *
 * 1. When a reference frame is not found in ref_frames_list we no longer
 *    silently skip it.  Instead we increment consecutive_ref_errors and,
 *    once the threshold is reached, set needs_resync so the ISR can
 *    perform a clean DPB flush before the next sync point.
 *
 * 2. On a successful lookup we reset consecutive_ref_errors so that a
 *    single bad frame (e.g. one RASL after a CRA) does not accumulate
 *    towards the threshold.
 */
static bool codec_hevc_set_ref_list(struct amvdec_session *sess,
				    u32 ref_num, s32 *ref_poc_list)
{
	struct codec_hevc *hevc = sess->priv;
	struct hevc_frame *ref_frame;
	struct amvdec_core *core = sess->core;
	bool missing = false;
	int i;
	u32 buf_id_y;
	u32 buf_id_uv;

	for (i = 0; i < ref_num; i++) {
		ref_frame = codec_hevc_get_frame_by_poc(hevc, ref_poc_list[i]);

		if (!ref_frame) {
			/*
			 * Missing reference — common at stream start and after
			 * DVB discontinuities.  Count the error; if we exceed
			 * the threshold mark the stream as needing resync.
			 * The actual flush is deferred to the ISR so we do not
			 * drop the lock here.
			 */
			missing = true;
			hevc->consecutive_ref_errors++;
			dev_dbg(core->dev,
				"HEVC: missing ref frame POC %d (error %u/%u)\n",
				ref_poc_list[i],
				hevc->consecutive_ref_errors,
				HEVC_MAX_CONSECUTIVE_REF_ERRORS);

			if (hevc->consecutive_ref_errors >=
			    HEVC_MAX_CONSECUTIVE_REF_ERRORS) {
				dev_warn(core->dev,
					 "HEVC: too many missing refs — forcing stream resync\n");
				hevc->needs_resync = true;
			}
			continue;
		}

		if (codec_hevc_use_fbc(sess->pixfmt_cap, hevc->is_10bit)) {
			buf_id_y = codec_hevc_frame_idx(ref_frame);
			buf_id_uv = buf_id_y;
		} else {
			buf_id_y = codec_hevc_frame_idx(ref_frame) * 2;
			buf_id_uv = buf_id_y + 1;
		}

		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR,
				 (buf_id_uv << 16) |
				 (buf_id_uv << 8) |
				 buf_id_y);
	}

	return missing;
}

static void codec_hevc_set_mc(struct amvdec_session *sess,
			      struct hevc_frame *frame)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	bool missing = false;

	if (frame->cur_slice_type == I_SLICE) {
		hevc->consecutive_ref_errors = 0;
		return;
	}

	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	missing |= codec_hevc_set_ref_list(sess, frame->ref_num[0],
					   frame->ref_poc_list[0]);

	if (frame->cur_slice_type == B_SLICE) {
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR,
				 BIT(12) | BIT(0));
		missing |= codec_hevc_set_ref_list(sess, frame->ref_num[1],
						   frame->ref_poc_list[1]);
	}

	if (!missing)
		hevc->consecutive_ref_errors = 0;
}

static void codec_hevc_update_col_frame(struct codec_hevc *hevc)
{
	struct hevc_frame *cur_frame = hevc->cur_frame;
	union rpm_param *param = &hevc->rpm_param;
	u32 list_no = 0;
	u32 col_ref = param->p.collocated_ref_idx;
	u32 col_from_l0 = param->p.collocated_from_l0_flag;

	if (cur_frame->cur_slice_type == I_SLICE) {
		hevc->col_frame = hevc->cur_frame;
		hevc->col_poc = INVALID_POC;
		return;
	}

	if (cur_frame->cur_slice_type == B_SLICE)
		list_no = col_from_l0 ? 0 : 1;

	if (col_ref >= cur_frame->ref_num[list_no])
		hevc->col_poc = INVALID_POC;
	else
		hevc->col_poc = cur_frame->ref_poc_list[list_no][col_ref];

	if (hevc->col_poc != INVALID_POC)
		hevc->col_frame = codec_hevc_get_frame_by_poc(hevc,
							      hevc->col_poc);
	else
		hevc->col_frame = hevc->cur_frame;

	if (!hevc->col_frame)
		hevc->col_frame = hevc->cur_frame;
}

static void codec_hevc_update_pocs(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	union rpm_param *param = &hevc->rpm_param;
	u32 nal_unit_type = param->p.m_nalUnitType;
	u32 temporal_id = param->p.m_temporalId & 0x7;
	u32 log2_max_poc_lsb = param->p.log2_max_pic_order_cnt_lsb_minus4 + 4;
	int max_poc_lsb;
	int prev_poc_lsb;
	int prev_poc_msb;
	int poc_msb;
	int poc_lsb;

	if (log2_max_poc_lsb > 16)
		log2_max_poc_lsb = 16;
	max_poc_lsb = 1 << log2_max_poc_lsb;
	poc_lsb = param->p.POClsb & (max_poc_lsb - 1);

	if (nal_unit_type == NAL_UNIT_CODED_SLICE_IDR ||
	    nal_unit_type == NAL_UNIT_CODED_SLICE_IDR_N_LP) {
		hevc->curr_poc = 0;
		if ((temporal_id - 1) == 0)
			hevc->prev_tid0_poc = hevc->curr_poc;

		return;
	}

	prev_poc_lsb = hevc->prev_tid0_poc & (max_poc_lsb - 1);
	prev_poc_msb = hevc->prev_tid0_poc - prev_poc_lsb;

	if ((poc_lsb < prev_poc_lsb) &&
	    ((prev_poc_lsb - poc_lsb) >= (max_poc_lsb / 2)))
		poc_msb = prev_poc_msb + max_poc_lsb;
	else if ((poc_lsb > prev_poc_lsb) &&
		 ((poc_lsb - prev_poc_lsb) > (max_poc_lsb / 2)))
		poc_msb = prev_poc_msb - max_poc_lsb;
	else
		poc_msb = prev_poc_msb;

	if (nal_unit_type == NAL_UNIT_CODED_SLICE_BLA   ||
	    nal_unit_type == NAL_UNIT_CODED_SLICE_BLANT ||
	    nal_unit_type == NAL_UNIT_CODED_SLICE_BLA_N_LP ||
	    (nal_unit_type == NAL_UNIT_CODED_SLICE_CRA &&
	     hevc->curr_poc == INVALID_POC))
		poc_msb = 0;

	hevc->curr_poc = (poc_msb + poc_lsb);
	if ((temporal_id - 1) == 0)
		hevc->prev_tid0_poc = hevc->curr_poc;
}

static void codec_hevc_process_segment_header(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	union rpm_param *param = &hevc->rpm_param;

	if (param->p.first_slice_segment_in_pic_flag == 0) {
		hevc->slice_segment_addr = param->p.slice_segment_address;
		if (!param->p.dependent_slice_segment_flag)
			hevc->slice_addr = hevc->slice_segment_addr;
	} else {
		hevc->slice_segment_addr = 0;
		hevc->slice_addr = 0;
	}

	codec_hevc_update_pocs(sess);
}

/*
 * codec_hevc_process_segment - set up hardware for one slice segment.
 *
 * DVB robustness changes vs. the original:
 *
 * 1. If we have not yet found a random-access point (stream_synced == false),
 *    discard the segment entirely.  This prevents the decoder from attempting
 *    to reconstruct P/B frames whose reference pictures were never received
 *    (i.e. everything that arrived before the first IDR/BLA/CRA).
 *
 * 2. Guard against a NULL cur_frame when slice_segment_address != 0.  This
 *    can happen right after codec_hevc_reset_stream_state() clears cur_frame
 *    and the very next interrupt carries a non-first slice of a picture whose
 *    first slice was never decoded.  In that case we treat the whole picture
 *    as lost and wait for the next first-slice boundary.
 */
static int codec_hevc_process_segment(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	struct amvdec_core *core = sess->core;
	union rpm_param *param = &hevc->rpm_param;
	u32 slice_segment_address = param->p.slice_segment_address;

	/*
	 * Gate on sync.  Until we see an IDR/BLA/CRA we have no reference
	 * frames at all, so decoding any inter slice would be pointless and
	 * would flood the log with "Couldn't find ref. frame" messages.
	 */
	if (!hevc->stream_synced) {
		dev_dbg(core->dev,
			"HEVC: waiting for sync point, discarding slice (seg_addr=%u)\n",
			slice_segment_address);
		codec_hevc_ack_discard(sess, slice_segment_address == 0);
		return 0;
	}

	/* First slice of a new picture */
	if (slice_segment_address == 0) {
		struct hevc_frame *new_frame;
		int dst_seq;

		codec_hevc_update_referenced(hevc);
		codec_hevc_show_frames(sess);

		dst_seq = atomic_read(&sess->dst_qbuf_seq);
		/* Order dst_qbuf_seq snapshot before scanning CAPTURE queue */
		smp_rmb();
		new_frame = codec_hevc_prepare_new_frame(sess);
		if (IS_ERR(new_frame)) {
			int err = PTR_ERR(new_frame);

			hevc->cur_frame = NULL;
			if (sess->multi_instance && err == -EAGAIN) {
				WRITE_ONCE(hevc->wait_dst_seq, dst_seq);
				/* Publish wait_dst_seq before flag */
				smp_wmb();
				WRITE_ONCE(hevc->waiting_for_dst, true);
				return -EAGAIN;
			}
			return err;
		}
		hevc->cur_frame = new_frame;
	} else {
		/*
		 * Subsequent slice of the current picture.  cur_frame can be
		 * NULL here if:
		 *   (a) we just reset state and the stream dropped us into
		 *       the middle of a picture, or
		 *   (b) codec_hevc_prepare_new_frame() failed for the first
		 *       slice.
		 * In either case (or if slice count exceeds MAX_SLICE_NUM),
		 * discard the slice and wake firmware to continue parsing.
		 */
		if (!hevc->cur_frame ||
		    hevc->cur_frame->cur_slice_idx + 1 >= MAX_SLICE_NUM) {
			dev_dbg(core->dev,
				"HEVC: skipping slice seg_addr=%u (cur_frame=%p)\n",
				slice_segment_address, hevc->cur_frame);
			codec_hevc_ack_discard(sess, false);
			return 0;
		}
		hevc->cur_frame->cur_slice_idx++;
	}

	codec_hevc_update_frame_refs(sess, hevc->cur_frame);
	codec_hevc_update_col_frame(hevc);
	codec_hevc_update_ldc_flag(hevc);
	if (codec_hevc_use_mmu(core->platform->revision, sess->pixfmt_cap,
			       hevc->is_10bit))
		codec_hevc_fill_mmu_map_paddr(sess, &hevc->common,
					      codec_hevc_frame_idx(hevc->cur_frame),
					      codec_hevc_frame_paddr(hevc->cur_frame),
					      hevc->is_10bit);
	codec_hevc_set_mc(sess, hevc->cur_frame);
	codec_hevc_set_mcrcc(sess);
	codec_hevc_set_mpred(sess, hevc->cur_frame, hevc->col_frame);
	codec_hevc_set_sao(sess, hevc->cur_frame);

	amvdec_write_dos_bits(core, HEVC_WAIT_FLAG, BIT(1));
	amvdec_write_dos(core, HEVC_DEC_STATUS_REG,
			 HEVC_CODED_SLICE_SEGMENT_DAT);

	/* Interrupt the firmware's processor */
	amvdec_write_dos(core, HEVC_MCPU_INTR_REQ, AMRISC_MAIN_REQ);

	return 0;
}

static int codec_hevc_process_rpm(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	struct amvdec_core *core = sess->core;
	union rpm_param *param = &hevc->rpm_param;
	int src_changed = 0;
	u32 width, height;
	u32 crop_left, crop_top;
	u32 dst_width, dst_height;
	u32 lcu_size_log2, lcu_size;
	u32 lcu_x_num, lcu_y_num, lcu_total;
	u32 mv_mem_unit;
	u32 is_10bit = 0;
	u32 use_mmu;

	if (param->p.slice_segment_address	||
	    !param->p.pic_width_in_luma_samples	||
	    !param->p.pic_height_in_luma_samples)
		return 0;

	if (param->p.bit_depth)
		is_10bit = 1;

	width = param->p.pic_width_in_luma_samples;
	height = param->p.pic_height_in_luma_samples;
	if (width > sess->fmt_out->max_width ||
	    height > sess->fmt_out->max_height) {
		dev_err(core->dev, "Unsupported HEVC resolution: %ux%u\n",
			width, height);
		return -EINVAL;
	}

	lcu_size_log2 = param->p.log2_min_coding_block_size_minus3 + 3 +
			param->p.log2_diff_max_min_coding_block_size;
	if (lcu_size_log2 < 4 || lcu_size_log2 > 6) {
		dev_err(core->dev, "Invalid HEVC LCU size log2: %u\n",
			lcu_size_log2);
		return -EINVAL;
	}

	if (param->p.log2_max_pic_order_cnt_lsb_minus4 > 12) {
		dev_err(core->dev, "Invalid HEVC log2_max_poc_lsb_minus4: %u\n",
			param->p.log2_max_pic_order_cnt_lsb_minus4);
		return -EINVAL;
	}

	lcu_size = 1U << lcu_size_log2;
	lcu_x_num = (width + lcu_size - 1) / lcu_size;
	lcu_y_num = (height + lcu_size - 1) / lcu_size;
	lcu_total = lcu_x_num * lcu_y_num;
	mv_mem_unit = lcu_size_log2 == 6 ? 0x200 :
		      lcu_size_log2 == 5 ? 0x80 : 0x20;
	if (lcu_total > MPRED_MV_BUF_SIZE / mv_mem_unit) {
		dev_err(core->dev, "HEVC MV buffer size exceeded (%u LCUs)\n",
			lcu_total);
		return -EINVAL;
	}

	use_mmu = codec_hevc_use_mmu(core->platform->revision,
				     sess->pixfmt_cap, is_10bit);
	if (use_mmu) {
		u32 mmu_size = codec_hevc_use_downsample(sess->pixfmt_cap,
							 is_10bit) ?
			amvdec_amfbc_size(width, height, is_10bit, 1) :
			amvdec_amfbc_body_size(width, height, is_10bit, 1);

		if (DIV_ROUND_UP(mmu_size, SZ_4K) >
		    MMU_MAP_SIZE / sizeof(u32)) {
			dev_err(core->dev, "HEVC MMU map exceeded for %ux%u\n",
				width, height);
			return -EINVAL;
		}
	}

	crop_left = 0;
	crop_top = 0;
	dst_width = width;
	dst_height = height;

	if (param->p.conformance_window_flag) {
		u32 sub_width = 1, sub_height = 1;
		u32 crop_w, crop_h;

		switch (param->p.chroma_format_idc) {
		case 1:
			sub_height = 2;
			fallthrough;
		case 2:
			sub_width = 2;
			break;
		}

		crop_left = sub_width * (u32)param->p.conf_win_left_offset;
		crop_top = sub_height * (u32)param->p.conf_win_top_offset;
		crop_w = crop_left +
			 sub_width * (u32)param->p.conf_win_right_offset;
		crop_h = crop_top +
			 sub_height * (u32)param->p.conf_win_bottom_offset;
		if (crop_w >= width || crop_h >= height) {
			dev_err(core->dev,
				"Invalid HEVC conformance crop (%ux%u vs %ux%u)\n",
				crop_w, crop_h, width, height);
			return -EINVAL;
		}

		dst_width = width - crop_w;
		dst_height = height - crop_h;
	}

	if (width != hevc->width ||
	    height != hevc->height ||
	    crop_left != hevc->crop_left ||
	    crop_top != hevc->crop_top ||
	    dst_width != hevc->dst_width ||
	    dst_height != hevc->dst_height ||
	    lcu_size != hevc->lcu_size ||
	    is_10bit != hevc->is_10bit)
		src_changed = 1;

	hevc->width = width;
	hevc->height = height;
	hevc->crop_left = crop_left;
	hevc->crop_top = crop_top;
	hevc->lcu_size = lcu_size;
	hevc->lcu_x_num = lcu_x_num;
	hevc->lcu_y_num = lcu_y_num;
	hevc->lcu_total = lcu_total;
	hevc->dst_width = dst_width;
	hevc->dst_height = dst_height;
	hevc->is_10bit = is_10bit;

	return src_changed;
}

/*
 * The RPM section within the workspace contains
 * many information regarding the parsed bitstream
 */
static void codec_hevc_fetch_rpm(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	u16 *rpm_vaddr = hevc->workspace_vaddr + RPM_OFFSET;
	int i, j;

	for (i = 0; i < RPM_SIZE; i += 4) {
		for (j = 0; j < 4; j++)
			hevc->rpm_param.l.data[i + j] =
				rpm_vaddr[i + 3 - j];
	}
}

static int codec_hevc_ensure_au_buf(struct amvdec_session *sess, size_t needed)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	size_t alloc_size;
	dma_addr_t paddr;
	void *vaddr;

	if (needed > HEVC_AU_MAX_SIZE) {
		dev_err(core->dev, "HEVC AU size %zu exceeds max %u\n",
			needed, HEVC_AU_MAX_SIZE);
		return -EINVAL;
	}

	if (hevc->au_vaddr && hevc->au_size >= needed)
		return 0;

	if (hevc->au_vaddr) {
		dma_free_coherent(core->dev, hevc->au_size,
				  hevc->au_vaddr, hevc->au_paddr);
		hevc->au_vaddr = NULL;
		hevc->au_paddr = 0;
		hevc->au_size = 0;
	}

	alloc_size = min_t(size_t, ALIGN(needed, SZ_64K), HEVC_AU_MAX_SIZE);
	vaddr = dma_alloc_coherent(core->dev, alloc_size, &paddr, GFP_KERNEL);
	if (!vaddr)
		return -ENOMEM;

	hevc->au_vaddr = vaddr;
	hevc->au_paddr = paddr;
	hevc->au_size = alloc_size;

	return 0;
}

static bool codec_hevc_can_run(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	enum amvdec_status status = READ_ONCE(sess->status);

	if (!hevc || status == STATUS_STOPPED || status == STATUS_NEEDS_RESUME)
		return false;

	if (sess->is_internal_el) {
		struct hevc_el_pool *pool;
		unsigned long flags;
		bool has_slot;

		if (!READ_ONCE(hevc->held_el_au) &&
		    !atomic_read(&hevc->el_au_count))
			return false;

		if (status == STATUS_INIT)
			return true;

		spin_lock_irqsave(&hevc->el_au_lock, flags);
		pool = hevc->el_pool;
		has_slot = pool && !bitmap_empty(pool->free_mask,
						 pool->num_bufs);
		spin_unlock_irqrestore(&hevc->el_au_lock, flags);
		return has_slot;
	}

	if (sess->el_sess) {
		struct amvdec_session *el = sess->el_sess;
		struct codec_hevc *el_hevc = el->priv;

		if (el_hevc && READ_ONCE(el->status) != STATUS_STOPPED &&
		    (READ_ONCE(el_hevc->held_el_au) ||
		     atomic_read(&el_hevc->el_au_count) > 0) &&
		    codec_hevc_can_run(el))
			return false;
	}

	if (v4l2_m2m_get_dst_vq(sess->m2m_ctx)->error ||
	    v4l2_m2m_get_src_vq(sess->m2m_ctx)->error)
		return false;

	if (!READ_ONCE(sess->held_src_buf) &&
	    !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx))
		return false;

	if (status == STATUS_INIT)
		return true;

	if (!v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx))
		return false;

	if (READ_ONCE(hevc->waiting_for_dst)) {
		/* Pair with smp_wmb() publishing wait_dst_seq before flag */
		smp_rmb();
		if (atomic_read(&sess->dst_qbuf_seq) ==
		    READ_ONCE(hevc->wait_dst_seq))
			return false;
	}

	return true;
}

static int codec_hevc_run(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	struct vb2_v4l2_buffer *src_buf = NULL;
	struct hevc_el_au *el_au = NULL;
	void *src_vaddr;
	size_t payload_size;
	size_t padded_size;
	u32 decode_mode;
	u32 val;
	int ret;

	if (!hevc)
		return -EINVAL;

	mutex_lock(&hevc->lock);

	if (sess->is_internal_el) {
		el_au = READ_ONCE(hevc->held_el_au);
		if (el_au) {
			WRITE_ONCE(hevc->held_el_au, NULL);
		} else {
			el_au = codec_hevc_el_dequeue_au(hevc);
			if (!el_au) {
				mutex_unlock(&hevc->lock);
				return -EAGAIN;
			}
		}

		payload_size = el_au->len;
		src_vaddr = el_au->data;
		if (!payload_size || !src_vaddr) {
			codec_hevc_el_free_au(el_au);
			atomic_dec(&sess->el_inflight);
			mutex_unlock(&hevc->lock);
			return -EAGAIN;
		}

		padded_size = ALIGN(payload_size + HEVC_AU_PAD_SIZE, 8);
		ret = codec_hevc_ensure_au_buf(sess, padded_size + 64);
		if (ret) {
			codec_hevc_el_free_au(el_au);
			atomic_dec(&sess->el_inflight);
			mutex_unlock(&hevc->lock);
			return ret;
		}

		memcpy(hevc->au_vaddr, src_vaddr, payload_size);
		memset(hevc->au_vaddr + payload_size, 0,
		       padded_size - payload_size);
		dma_wmb();

		hevc->cur_el_au = el_au;
	} else {
		bool is_replay = false;
		u8 *el_data = NULL;
		size_t el_len = 0;
		bool rpu_needs_el = false;
		size_t bl_len;

		src_buf = READ_ONCE(sess->held_src_buf);
		if (src_buf) {
			WRITE_ONCE(sess->held_src_buf, NULL);
			is_replay = true;
		} else {
			src_buf = v4l2_m2m_src_buf_remove(sess->m2m_ctx);
			if (!src_buf) {
				mutex_unlock(&hevc->lock);
				return -EAGAIN;
			}
		}

		payload_size = vb2_get_plane_payload(&src_buf->vb2_buf, 0);
		src_vaddr = vb2_plane_vaddr(&src_buf->vb2_buf, 0);
		if (!payload_size || !src_vaddr) {
			hevc->el_pushed_for_held = false;
			src_buf->field = V4L2_FIELD_NONE;
			src_buf->sequence = sess->sequence_out++;
			v4l2_m2m_buf_done(src_buf, payload_size ?
					  VB2_BUF_STATE_ERROR :
					  VB2_BUF_STATE_DONE);
			mutex_unlock(&hevc->lock);
			return -EAGAIN;
		}

		padded_size = ALIGN(payload_size + HEVC_AU_PAD_SIZE, 8);
		ret = codec_hevc_ensure_au_buf(sess, padded_size + 64);
		if (ret) {
			hevc->el_pushed_for_held = false;
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
			mutex_unlock(&hevc->lock);
			return ret;
		}

		bl_len = codec_hevc_split_bl_au(hevc, src_vaddr, payload_size,
						hevc->au_vaddr,
						&hevc->cur_au_meta,
						&el_data, &el_len,
						&rpu_needs_el);

		if (el_data && el_len) {
			if (!rpu_needs_el ||
			    (is_replay && hevc->el_pushed_for_held)) {
				kfree(el_data);
				if (rpu_needs_el && sess->el_sess)
					hevc->cur_au_meta.has_fel_el = true;
			} else {
				if (!sess->el_sess && !hevc->el_spawn_failed) {
					struct amvdec_session *el;

					mutex_unlock(&hevc->lock);
					el = amvdec_multi_create_internal(sess);
					mutex_lock(&hevc->lock);
					if (IS_ERR(el)) {
						dev_warn(core->dev,
							 "HEVC FEL EL session init failed: %ld\n",
							 PTR_ERR(el));
						hevc->el_spawn_failed = true;
					} else {
						sess->el_sess = el;
					}
				}
				if (sess->el_sess) {
					hevc->cur_au_meta.has_fel_el = true;
					hevc->el_pushed_for_held = true;
					codec_hevc_el_enqueue_au(sess->el_sess,
								 el_data,
								 el_len,
								 src_buf->vb2_buf.timestamp);
				} else {
					kfree(el_data);
				}
			}
		}

		if (!bl_len) {
			hevc->el_pushed_for_held = false;
			src_buf->field = V4L2_FIELD_NONE;
			src_buf->sequence = sess->sequence_out++;
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
			mutex_unlock(&hevc->lock);
			return -EAGAIN;
		}

		payload_size = bl_len;
		padded_size = ALIGN(payload_size + HEVC_AU_PAD_SIZE, 8);
		memset(hevc->au_vaddr + payload_size, 0,
		       padded_size - payload_size);
		dma_wmb();

		WRITE_ONCE(sess->cur_src_buf, src_buf);
	}
	hevc->curr_poc_bak = hevc->curr_poc;
	hevc->prev_tid0_poc_bak = hevc->prev_tid0_poc;
	hevc->start_decoding_flag_bak = hevc->start_decoding_flag;
	hevc->rps_set_id_bak = hevc->rps_set_id;

	vdec_hevc_reset_core(core);
	codec_hevc_write_workspace_regs(sess, hevc);
	codec_hevc_setup_parser(core);

	amvdec_write_dos(core, HEVC_WAIT_FLAG, 1);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_CLR_REG, 1);
	amvdec_write_dos(core, HEVC_ASSIST_MBOX1_MASK, 1);
	amvdec_write_dos(core, HEVC_PSCALE_CTRL, 0);
	amvdec_write_dos(core, NAL_SEARCH_CTL, 0xc);
	amvdec_write_dos(core, DECODE_STOP_POS, 0);

	/* Keep bit 31 clear so firmware interrupts on MBOX1 */
	decode_mode = ((u32)hevc->start_decoding_flag << 16) |
		      DECODE_MODE_MULTI_FRAMEBASE;
	amvdec_write_dos(core, HEVC_DECODE_MODE, decode_mode);
	amvdec_write_dos(core, HEVC_DECODE_MODE2, hevc->rps_set_id);
	amvdec_write_dos(core, HEVC_DEC_STATUS_REG, 0);

	/*
	 * Direct DMA stream feeder bypassing ESPARSER.  Preserve upper
	 * HEVC_STREAM_CONTROL hardware defaults (0x00b14000) via RMW,
	 * keep WR_PTR strictly below END_ADDR, and latch endian + FIFO
	 * pointers before asserting stream_fetch_enable (BIT(0)).
	 */
	amvdec_clear_dos_bits(core, HEVC_STREAM_CONTROL, BIT(0) | BIT(3));
	amvdec_write_dos(core, HEVC_STREAM_START_ADDR, hevc->au_paddr);
	amvdec_write_dos(core, HEVC_STREAM_END_ADDR,
			 hevc->au_paddr + hevc->au_size);
	amvdec_write_dos(core, HEVC_STREAM_RD_PTR, hevc->au_paddr);
	amvdec_write_dos(core, HEVC_STREAM_WR_PTR,
			 hevc->au_paddr + padded_size);
	val = (7 << 4);
	if (core->platform->revision >= VDEC_REVISION_G12A)
		val |= (0xf << 25);
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, val);
	amvdec_write_dos_bits(core, HEVC_STREAM_FIFO_CTL, BIT(29));
	amvdec_write_dos_bits(core, HEVC_STREAM_CONTROL, BIT(0));
	amvdec_write_dos(core, HEVC_SHIFT_BYTE_COUNT, 0);
	amvdec_write_dos(core, HEVC_DECODE_SIZE,
			 payload_size + (hevc->au_paddr & 7));

	if (hevc->hw_pic_list_ready) {
		codec_hevc_program_buffers(sess, &hevc->common,
					   hevc->is_10bit);
		codec_hevc_setup_decode_head(sess, hevc->is_10bit);
	}

	vdec_hevc_start_amrisc(core);
	mutex_unlock(&hevc->lock);

	return 0;
}

static void codec_hevc_read_decode_info(struct amvdec_core *core,
					struct codec_hevc *hevc)
{
	u32 info = amvdec_read_dos(core, HEVC_DECODE_INFO);

	hevc->start_decoding_flag |= info & 0xff;
	hevc->rps_set_id = (info >> 8) & 0xff;
}

static void codec_hevc_finish_multi_au(struct amvdec_session *sess,
				       enum vb2_buffer_state state,
				       bool show_frames)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;

	codec_hevc_read_decode_info(core, hevc);
	vdec_hevc_stop_amrisc(core);

	if (sess->is_internal_el) {
		if (hevc->cur_el_au) {
			codec_hevc_el_free_au(hevc->cur_el_au);
			hevc->cur_el_au = NULL;
			atomic_dec(&sess->el_inflight);
		}
		if (show_frames)
			codec_hevc_show_frames(sess);
		if (sess->bl_sess &&
		    READ_ONCE(sess->bl_sess->should_stop) &&
		    !READ_ONCE(sess->bl_sess->stopping) &&
		    !v4l2_m2m_num_src_bufs_ready(sess->bl_sess->m2m_ctx) &&
		    !READ_ONCE(sess->bl_sess->cur_src_buf) &&
		    !READ_ONCE(sess->bl_sess->held_src_buf) &&
		    !atomic_read(&sess->el_inflight))
			__codec_hevc_flush_output(sess);
		return;
	}

	hevc->el_pushed_for_held = false;
	if (READ_ONCE(sess->cur_src_buf)) {
		struct vb2_v4l2_buffer *src_buf = READ_ONCE(sess->cur_src_buf);

		WRITE_ONCE(sess->cur_src_buf, NULL);
		src_buf->field = V4L2_FIELD_NONE;
		src_buf->sequence = sess->sequence_out++;
		v4l2_m2m_buf_done(src_buf, state);
	}

	if (show_frames)
		codec_hevc_show_frames(sess);

	if (state != VB2_BUF_STATE_ERROR &&
	    READ_ONCE(sess->should_stop) &&
	    !READ_ONCE(sess->stopping) &&
	    (READ_ONCE(sess->status) == STATUS_RUNNING ||
	     READ_ONCE(sess->status) == STATUS_INIT) &&
	    !v4l2_m2m_num_src_bufs_ready(sess->m2m_ctx) &&
	    !READ_ONCE(sess->held_src_buf) &&
	    !amvdec_el_is_pending(sess))
		codec_hevc_drain_multi_locked(sess);
}

static void codec_hevc_hold_multi_au(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;

	hevc->curr_poc = hevc->curr_poc_bak;
	hevc->prev_tid0_poc = hevc->prev_tid0_poc_bak;
	hevc->start_decoding_flag = hevc->start_decoding_flag_bak;
	hevc->rps_set_id = hevc->rps_set_id_bak;

	if (sess->is_internal_el) {
		if (hevc->cur_el_au) {
			WRITE_ONCE(hevc->held_el_au, hevc->cur_el_au);
			hevc->cur_el_au = NULL;
		}
	} else if (READ_ONCE(sess->cur_src_buf)) {
		WRITE_ONCE(sess->held_src_buf, READ_ONCE(sess->cur_src_buf));
		WRITE_ONCE(sess->cur_src_buf, NULL);
	}

	vdec_hevc_stop_amrisc(sess->core);
}

static int __codec_hevc_resume(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	int ret;

	hevc->hw_pic_list_ready = false;

	if (sess->multi_instance) {
		ret = codec_hevc_alloc_buffers(sess, &hevc->common,
					       hevc->is_10bit);
		if (ret)
			return ret;

		hevc->hw_pic_list_ready = true;
		WRITE_ONCE(hevc->waiting_for_dst, false);
		return 0;
	}

	ret = codec_hevc_setup_buffers(sess, &hevc->common, hevc->is_10bit);
	if (ret)
		return ret;

	codec_hevc_write_workspace_regs(sess, hevc);
	codec_hevc_setup_decode_head(sess, hevc->is_10bit);
	codec_hevc_process_segment_header(sess);
	return codec_hevc_process_segment(sess);
}

static void codec_hevc_resume(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;
	int ret;

	if (!hevc)
		return;

	mutex_lock(&hevc->lock);
	ret = __codec_hevc_resume(sess);
	mutex_unlock(&hevc->lock);

	if (ret)
		amvdec_abort(sess);
}

/*
 * codec_hevc_threaded_isr - threaded interrupt service routine.
 *
 * DVB robustness changes vs. the original:
 *
 * 1. Handle HEVC_DECPIC_DATA_ERROR explicitly.  The hardware sets this status
 *    when it cannot reconstruct a picture (e.g. corrupted transport packets).
 *    Previously this fell through to the "Unrecognized dec_status" error path
 *    which called amvdec_abort() and killed the session.  For a live DVB
 *    stream we instead treat it as a transient error: increment the ref-error
 *    counter (so that persistent corruption still triggers a resync) and
 *    continue.  This keeps the decoder alive through brief signal dropouts.
 *
 * 2. Process needs_resync before attempting any new segment.  If
 *    codec_hevc_set_ref_list() raised the flag we flush the DPB and reset
 *    POC state here, before doing anything else with the new RPM data.
 *
 * 3. Update stream_synced when a random-access point is detected.  Once set,
 *    the flag persists until the next resync so normal inter-frames decode
 *    without any overhead.
 */
static irqreturn_t codec_hevc_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_hevc *hevc = sess->priv;
	u32 dec_status = amvdec_read_dos(core, HEVC_DEC_STATUS_REG);
	int ret;

	if (!hevc)
		return IRQ_HANDLED;

	mutex_lock(&hevc->lock);

	/*
	 * HEVC_DECPIC_DATA_ERROR: the hardware could not reconstruct the
	 * picture (e.g. corrupted TS packets).  Rather than aborting the
	 * entire session (which would stop playback) we treat this as a
	 * recoverable per-frame error.  Increment the consecutive-error
	 * counter; if it reaches the threshold needs_resync will be set
	 * below and we will flush the DPB on the next interrupt.
	 */
	if (dec_status == HEVC_DECPIC_DATA_ERROR) {
		hevc->consecutive_ref_errors++;
		dev_dbg(core->dev,
			"HEVC: hardware decode error (status 0xb), error count %u\n",
			hevc->consecutive_ref_errors);

		if (hevc->consecutive_ref_errors >=
		    HEVC_MAX_CONSECUTIVE_REF_ERRORS) {
			dev_warn(core->dev,
				 "HEVC: persistent decode errors — forcing stream resync\n");
			hevc->needs_resync = true;
		}
		if (sess->multi_instance) {
			codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_DONE,
						   true);
			mutex_unlock(&hevc->lock);
			if (sess->is_internal_el && sess->bl_sess)
				codec_hevc_try_show_bl(sess->bl_sess);
			amvdec_multi_run_done(sess);
			return IRQ_HANDLED;
		}
		codec_hevc_ack_discard(sess, false);
		goto unlock;
	}

	if (dec_status == HEVC_SEI_DAT) {
		/*
		 * Acknowledge firmware SEI / auxiliary metadata interrupts
		 * (including Dolby Vision UNSPEC62 RPU payloads) and reset the
		 * AUX buffer counter so the session does not abort or overflow.
		 */
		amvdec_write_dos(core, HEVC_AUX_DATA_SIZE,
				 (((SIZE_AUX) >> 4) << 16) | 0);
		amvdec_write_dos(core, HEVC_DEC_STATUS_REG, HEVC_SEI_DAT_DONE);
		goto unlock;
	}

	if (sess->multi_instance &&
	    (dec_status == HEVC_DECPIC_DATA_DONE ||
	     dec_status == HEVC_DECODE_BUFEMPTY ||
	     dec_status == HEVC_DECODE_BUFEMPTY2 ||
	     dec_status == HEVC_SEARCH_BUFEMPTY ||
	     dec_status == HEVC_NAL_DECODE_DONE ||
	     dec_status == HEVC_OVER_DECODE)) {
		codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_DONE, true);
		mutex_unlock(&hevc->lock);
		if (sess->is_internal_el && sess->bl_sess)
			codec_hevc_try_show_bl(sess->bl_sess);
		amvdec_multi_run_done(sess);
		return IRQ_HANDLED;
	}

	if (sess->multi_instance &&
	    (dec_status == HEVC_DECODE_TIMEOUT ||
	     dec_status == HEVC_DECODE_OVER_SIZE ||
	     dec_status == HEVC_DECODE_PARAMS_ERR)) {
		dev_dbg(core->dev,
			"HEVC: multi-instance decode status 0x%x\n",
			dec_status);
		hevc->consecutive_ref_errors++;
		if (hevc->consecutive_ref_errors >=
		    HEVC_MAX_CONSECUTIVE_REF_ERRORS)
			hevc->needs_resync = true;
		codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_DONE, true);
		mutex_unlock(&hevc->lock);
		if (sess->is_internal_el && sess->bl_sess)
			codec_hevc_try_show_bl(sess->bl_sess);
		amvdec_multi_run_done(sess);
		return IRQ_HANDLED;
	}

	if (dec_status != HEVC_SLICE_SEGMENT_DONE) {
		dev_err(core->dev_dec, "Unrecognized dec_status: %08X\n",
			dec_status);
		if (sess->multi_instance) {
			codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_ERROR,
						   false);
			mutex_unlock(&hevc->lock);
			if (sess->is_internal_el)
				WRITE_ONCE(sess->status, STATUS_STOPPED);
			else
				amvdec_abort(sess);
			amvdec_multi_run_done(sess);
			return IRQ_HANDLED;
		}
		amvdec_abort(sess);
		goto unlock;
	}

	if (sess->multi_instance)
		codec_hevc_read_decode_info(core, hevc);

	sess->keyframe_found = 1;
	codec_hevc_fetch_rpm(sess);
	amvdec_write_dos(core, HEVC_AUX_DATA_SIZE,
			 (((SIZE_AUX) >> 4) << 16) | 0);

	/*
	 * Deferred resync: codec_hevc_set_ref_list() set needs_resync after
	 * too many consecutive missing-reference errors.  Do the flush now,
	 * before processing the new RPM data, so that stale POC values and
	 * DPB entries cannot corrupt the fresh decode state.
	 */
	if (hevc->needs_resync)
		codec_hevc_reset_stream_state(sess);

	/*
	 * Sync-point detection MUST happen before codec_hevc_process_rpm()
	 * because process_rpm() returns non-zero (src_changed) on the very
	 * first IDR — the initial dst_width/dst_height/lcu_size are all zero
	 * so every first-frame RPM looks like a resolution change.  The
	 * src_change path does "goto unlock", which previously bypassed this
	 * block entirely, leaving stream_synced = false forever and causing
	 * every subsequent slice to be discarded with "waiting for sync point".
	 *
	 * By checking the NAL type here, before process_rpm(), we set
	 * stream_synced = true on the IDR interrupt itself.  The src_change
	 * goto then fires as normal (triggering buffer re-allocation), and
	 * when the session resumes via codec_hevc_resume() the stream is
	 * already marked as synced so decoding proceeds immediately.
	 *
	 * IDR/BLA: unconditionally flush any stale DPB entries from the
	 * previous GOP.  CRA: only flush when not yet synced (stream start
	 * or post-discontinuity) — mid-stream CRAs do not mandate a DPB
	 * clear and flushing them would drop frames needlessly.
	 */
	if (codec_hevc_is_random_access_point(hevc)) {
		u32 nal = hevc->rpm_param.p.m_nalUnitType;
		bool is_idr_bla = (nal == NAL_UNIT_CODED_SLICE_IDR     ||
				   nal == NAL_UNIT_CODED_SLICE_IDR_N_LP ||
				   nal == NAL_UNIT_CODED_SLICE_BLA      ||
				   nal == NAL_UNIT_CODED_SLICE_BLANT    ||
				   nal == NAL_UNIT_CODED_SLICE_BLA_N_LP);

		if (is_idr_bla || !hevc->stream_synced) {
			dev_dbg(core->dev,
				"HEVC: sync point NAL type %u — resetting DPB\n",
				nal);
			codec_hevc_reset_stream_state(sess);
		}

		hevc->stream_synced = true;
		dev_dbg(core->dev,
			"HEVC: stream synced on NAL type %u\n", nal);
	}

	/*
	 * Process the RPM after sync detection.  If the resolution or bit
	 * depth changed the session needs new output buffers; amvdec_src_change
	 * triggers re-allocation and codec_hevc_resume() will be called once
	 * the buffers are ready.  At that point stream_synced is already true
	 * so the resume path decodes normally.
	 */
	ret = codec_hevc_process_rpm(sess);
	if (ret < 0) {
		if (sess->multi_instance) {
			codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_ERROR,
						   false);
			mutex_unlock(&hevc->lock);
			if (sess->is_internal_el)
				WRITE_ONCE(sess->status, STATUS_STOPPED);
			else
				amvdec_abort(sess);
			amvdec_multi_run_done(sess);
			return IRQ_HANDLED;
		}
		amvdec_abort(sess);
		goto unlock;
	}
	if (ret > 0) {
		struct v4l2_rect compose = {
			.left = hevc->crop_left,
			.top = hevc->crop_top,
			.width = hevc->dst_width,
			.height = hevc->dst_height,
		};
		u32 width = hevc->width;
		u32 height = hevc->height;
		u32 bitdepth = hevc->is_10bit ? 10 : 8;

		hevc->hw_pic_list_ready = false;

		if (sess->is_internal_el) {
			sess->width = width;
			sess->height = height;
			sess->bitdepth = bitdepth;
			sess->pixfmt_cap = hevc->is_10bit ?
				V4L2_PIX_FMT_AM21C10 : V4L2_PIX_FMT_AM21C;

			ret = codec_hevc_el_alloc_pool(sess, hevc);
			if (ret) {
				dev_err(core->dev,
					"HEVC EL pool alloc failed (%ux%u): %d\n",
					sess->width, sess->height, ret);
				WRITE_ONCE(sess->status, STATUS_STOPPED);
				codec_hevc_finish_multi_au(sess,
							   VB2_BUF_STATE_ERROR,
							   false);
			} else {
				hevc->hw_pic_list_ready = true;
				WRITE_ONCE(sess->status, STATUS_RUNNING);
				codec_hevc_hold_multi_au(sess);
			}
			mutex_unlock(&hevc->lock);
			amvdec_multi_run_done(sess);
			return IRQ_HANDLED;
		}

		/*
		 * Release hevc->lock before amvdec_src_change_crop(), which may
		 * synchronously invoke codec_hevc_resume() on the fast path
		 * when CAPTURE buffers already match.
		 */
		mutex_unlock(&hevc->lock);
		amvdec_src_change_crop(sess, width, height, &compose, 16,
				       bitdepth);
		if (sess->multi_instance) {
			enum amvdec_status st;

			mutex_lock(&hevc->lock);
			st = READ_ONCE(sess->status);
			if (st == STATUS_NEEDS_RESUME)
				hevc->hw_pic_list_ready = false;
			else if (st != STATUS_STOPPED &&
				 hevc->hw_pic_list_ready &&
				 !v4l2_m2m_get_dst_vq(sess->m2m_ctx)->error &&
				 !v4l2_m2m_get_src_vq(sess->m2m_ctx)->error)
				WRITE_ONCE(sess->status, STATUS_RUNNING);
			codec_hevc_hold_multi_au(sess);
			mutex_unlock(&hevc->lock);
			amvdec_multi_run_done(sess);
		}
		return IRQ_HANDLED;
	}

	if (sess->multi_instance &&
	    (!hevc->stream_synced || !hevc->hw_pic_list_ready)) {
		codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_DONE, false);
		mutex_unlock(&hevc->lock);
		amvdec_multi_run_done(sess);
		return IRQ_HANDLED;
	}

	codec_hevc_process_segment_header(sess);
	ret = codec_hevc_process_segment(sess);
	if (ret == -EAGAIN && sess->multi_instance) {
		codec_hevc_hold_multi_au(sess);
		mutex_unlock(&hevc->lock);
		amvdec_multi_run_done(sess);
		return IRQ_HANDLED;
	}
	if (ret) {
		if (sess->multi_instance) {
			codec_hevc_finish_multi_au(sess, VB2_BUF_STATE_ERROR,
						   false);
			mutex_unlock(&hevc->lock);
			if (sess->is_internal_el)
				WRITE_ONCE(sess->status, STATUS_STOPPED);
			else
				amvdec_abort(sess);
			amvdec_multi_run_done(sess);
			return IRQ_HANDLED;
		}
		amvdec_abort(sess);
	}

unlock:
	mutex_unlock(&hevc->lock);
	return IRQ_HANDLED;
}

static irqreturn_t codec_hevc_isr(struct amvdec_session *sess)
{
	if (sess->multi_instance)
		amvdec_write_dos(sess->core, HEVC_ASSIST_MBOX1_CLR_REG, 1);

	return IRQ_WAKE_THREAD;
}

static void codec_hevc_timeout(struct amvdec_session *sess)
{
	struct codec_hevc *hevc = sess->priv;

	if (!hevc)
		return;

	mutex_lock(&hevc->lock);
	hevc->needs_resync = true;
	hevc->el_pushed_for_held = false;
	if (sess->is_internal_el && hevc->cur_el_au) {
		codec_hevc_el_free_au(hevc->cur_el_au);
		hevc->cur_el_au = NULL;
		atomic_dec(&sess->el_inflight);
	}
	mutex_unlock(&hevc->lock);
}

struct amvdec_codec_ops codec_hevc_ops = {
	.start = codec_hevc_start,
	.stop = codec_hevc_stop,
	.isr = codec_hevc_isr,
	.threaded_isr = codec_hevc_threaded_isr,
	.num_pending_bufs = codec_hevc_num_pending_bufs,
	.drain = codec_hevc_flush_output,
	.resume = codec_hevc_resume,
	.can_run = codec_hevc_can_run,
	.run = codec_hevc_run,
	.timeout = codec_hevc_timeout,
};
