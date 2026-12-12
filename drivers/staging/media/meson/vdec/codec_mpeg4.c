// SPDX-License-Identifier: GPL-2.0+
/*
 * Clean-room MPEG-4 Part 2 and H.263 decoder for Amlogic Meson VDEC_1.
 */

#include <linux/delay.h>
#include <linux/sizes.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_mpeg4.h"
#include "dos_regs.h"
#include "vdec_helpers.h"

/* 1 MiB firmware workspace + 64 KiB scratch tail for dummy pre-CAPTURE canvases */
#define SIZE_WORKSPACE		(SZ_1M + SZ_64K)
#define DCAC_BUFF_START_IP	0x02b00000

#define MP4_NUM_BUFFERS		8
#define MP4_MAX_WIDTH		1920
#define MP4_MAX_HEIGHT		1088

/* Firmware scratch registers */
#define MP4_RATE		AV_SCRATCH_3
#define MP4_PIC_RATIO		AV_SCRATCH_5
	#define PARC_SQUARE	1
	#define PARC_CIF	2 /* 12:11 */
	#define PARC_10_11	3 /* 10:11 */
	#define PARC_16_11	4 /* 16:11 */
	#define PARC_40_33	5 /* 40:33 */
#define MP4_ERR_COUNT		AV_SCRATCH_6
#define MP4_PIC_WH		AV_SCRATCH_7
#define MREG_BUFFERIN		AV_SCRATCH_8
#define MREG_BUFFEROUT		AV_SCRATCH_9
	#define MP4_BUF_IDX_MASK	GENMASK(2, 0)
	#define MP4_PIC_TYPE_SHIFT	3
	#define MP4_PIC_TYPE_MASK	GENMASK(2, 0)
		#define MP4_PIC_TYPE_I	0
		#define MP4_PIC_TYPE_P	1
		#define MP4_PIC_TYPE_B	2
	#define MP4_TOP_FIELD_FIRST	BIT(6)
	#define MP4_INTERLACE_FLAG	BIT(7)
#define MP4_NOT_CODED_CNT	AV_SCRATCH_A
#define MP4_VOP_TIME_INC	AV_SCRATCH_B
#define MP4_OFFSET_REG		AV_SCRATCH_C
#define MP4_VOS_INFO		AV_SCRATCH_D
#define MP4_SYS_RATE		AV_SCRATCH_E
#define MEM_OFFSET_REG		AV_SCRATCH_F
#define MREG_FATAL_ERROR	AV_SCRATCH_L

struct codec_mpeg4 {
	void *workspace_vaddr;
	dma_addr_t workspace_paddr;
	u8 canvases[MP4_NUM_BUFFERS][3];
	u32 width;
	u32 height;
	u32 last_offset;
	unsigned long fw_held_mask;
	bool has_last_offset;
	bool using_dummy_canvases;
};

static const u8 mpeg4_eos_sequence[SZ_1K] = {
	0x00, 0x00, 0x01, 0xb1,
};

static const u8 *codec_mpeg4_eos_sequence(u32 *len)
{
	*len = ARRAY_SIZE(mpeg4_eos_sequence);
	return mpeg4_eos_sequence;
}

static int codec_mpeg4_can_recycle(struct amvdec_core *core)
{
	return !amvdec_read_dos(core, MREG_BUFFERIN);
}

static void codec_mpeg4_recycle(struct amvdec_core *core, u32 buf_idx)
{
	struct amvdec_session *sess = READ_ONCE(core->cur_sess);

	if (buf_idx >= MP4_NUM_BUFFERS)
		return;

	if (sess && sess->priv) {
		struct codec_mpeg4 *mpeg4 = sess->priv;

		clear_bit(buf_idx, &mpeg4->fw_held_mask);
	}

	amvdec_write_dos(core, MREG_BUFFERIN, ~(1U << buf_idx));
}

static int codec_mpeg4_alloc_canvases(struct amvdec_session *sess,
				      struct codec_mpeg4 *mpeg4)
{
	struct amvdec_core *core = sess->core;
	int i, p, ret;

	for (i = 0; i < MP4_NUM_BUFFERS; i++) {
		for (p = 0; p < 3; p++) {
			u8 cid;

			if (sess->canvas_num >= MAX_CANVAS)
				return -ENOMEM;

			ret = meson_canvas_alloc(core->canvas, &cid);
			if (ret)
				return ret;

			sess->canvas_alloc[sess->canvas_num++] = cid;
			mpeg4->canvases[i][p] = cid;
		}
	}

	return 0;
}

static int codec_mpeg4_config_canvases(struct amvdec_session *sess,
				       struct codec_mpeg4 *mpeg4)
{
	struct amvdec_core *core = sess->core;
	struct v4l2_m2m_buffer *buf;
	u32 width = ALIGN(sess->width, 32);
	u32 height = ALIGN(sess->height, 32);
	unsigned int configured = 0;
	int i, p;

	if (v4l2_m2m_num_dst_bufs_ready(sess->m2m_ctx) < MP4_NUM_BUFFERS) {
		dma_addr_t scratch = mpeg4->workspace_paddr + SZ_1M;

		for (i = 0; i < MP4_NUM_BUFFERS; i++) {
			for (p = 0; p < 3; p++) {
				meson_canvas_config(core->canvas,
						    mpeg4->canvases[i][p],
						    scratch, 64, 64,
						    MESON_CANVAS_WRAP_NONE,
						    MESON_CANVAS_BLKMODE_LINEAR,
						    MESON_CANVAS_ENDIAN_SWAP64);
			}
			sess->fw_idx_to_vb2_idx[i] = i;
		}
		mpeg4->using_dummy_canvases = true;
		return 0;
	}

	v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
		struct vb2_buffer *vb = &buf->vb.vb2_buf;
		u32 idx = vb->index;
		dma_addr_t p0, p1, p2;

		if (idx >= MP4_NUM_BUFFERS)
			return -EINVAL;

		p0 = vb2_dma_contig_plane_dma_addr(vb, 0);
		p1 = vb2_dma_contig_plane_dma_addr(vb, 1);

		if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M) {
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][0],
					    p0, width, height,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][1],
					    p1, width, height / 2,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][2],
					    p1, width, height / 2,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
		} else if (sess->pixfmt_cap == V4L2_PIX_FMT_YUV420M) {
			p2 = vb2_dma_contig_plane_dma_addr(vb, 2);
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][0],
					    p0, width, height,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][1],
					    p1, width / 2, height / 2,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
			meson_canvas_config(core->canvas,
					    mpeg4->canvases[idx][2],
					    p2, width / 2, height / 2,
					    MESON_CANVAS_WRAP_NONE,
					    MESON_CANVAS_BLKMODE_LINEAR,
					    MESON_CANVAS_ENDIAN_SWAP64);
		} else {
			return -EINVAL;
		}

		sess->fw_idx_to_vb2_idx[idx] = idx;
		configured++;
	}

	if (configured < MP4_NUM_BUFFERS)
		return -EINVAL;

	mpeg4->using_dummy_canvases = false;
	return 0;
}

static int codec_mpeg4_start(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4;
	int i, ret;

	mpeg4 = kzalloc_obj(*mpeg4);
	if (!mpeg4)
		return -ENOMEM;

	mpeg4->workspace_vaddr = dma_alloc_coherent(core->dev, SIZE_WORKSPACE,
						    &mpeg4->workspace_paddr,
						    GFP_KERNEL);
	if (!mpeg4->workspace_vaddr) {
		dev_err(core->dev, "Failed to request MPEG4 Workspace\n");
		ret = -ENOMEM;
		goto free_mpeg4;
	}

	ret = codec_mpeg4_alloc_canvases(sess, mpeg4);
	if (ret)
		goto free_canvases;

	amvdec_write_dos(core, DOS_SW_RESET0, BIT(7) | BIT(6));
	amvdec_write_dos(core, DOS_SW_RESET0, 0);

	ret = codec_mpeg4_config_canvases(sess, mpeg4);
	if (ret)
		goto free_canvases;

	/*
	 * Firmware latches AV_SCRATCH_0..3 (bufs 0..3) and AV_SCRATCH_G..J
	 * (bufs 4..7) once at startup and later reuses AV_SCRATCH_3 as
	 * MP4_RATE. Program all 8 fixed canvas triples before MPSR = 1 and
	 * reprogram DMC_CAV_LUT in-place on resume().
	 */
	for (i = 0; i < 4; i++) {
		u32 val0 = (mpeg4->canvases[i][2] << 16) |
			   (mpeg4->canvases[i][1] << 8) |
			   mpeg4->canvases[i][0];
		u32 val1 = (mpeg4->canvases[i + 4][2] << 16) |
			   (mpeg4->canvases[i + 4][1] << 8) |
			   mpeg4->canvases[i + 4][0];

		amvdec_write_dos(core, AV_SCRATCH_0 + i * 4, val0);
		amvdec_write_dos(core, AV_SCRATCH_G + i * 4, val1);
	}

	amvdec_write_dos(core, MREG_FATAL_ERROR, 0);
	amvdec_write_dos(core, MEM_OFFSET_REG,
			 mpeg4->workspace_paddr - DCAC_BUFF_START_IP);
	amvdec_write_dos(core, PSCALE_CTRL, 0);
	amvdec_write_dos(core, MP4_NOT_CODED_CNT, 0);
	amvdec_write_dos(core, MREG_BUFFERIN, 0);
	amvdec_write_dos(core, MREG_BUFFEROUT, 0);
	amvdec_write_dos(core, MDEC_PIC_DC_THRESH, 0x404038aa);
	amvdec_write_dos(core, MP4_PIC_WH, (sess->width << 16) | sess->height);
	amvdec_write_dos(core, MP4_SYS_RATE, 0);

	sess->keyframe_found = 1;
	sess->priv = mpeg4;
	return 0;

free_canvases:
	for (i = 0; i < sess->canvas_num; i++)
		meson_canvas_free(core->canvas, sess->canvas_alloc[i]);
	sess->canvas_num = 0;
	dma_free_coherent(core->dev, SIZE_WORKSPACE, mpeg4->workspace_vaddr,
			  mpeg4->workspace_paddr);
free_mpeg4:
	kfree(mpeg4);
	return ret;
}

static int codec_mpeg4_stop(struct amvdec_session *sess)
{
	struct codec_mpeg4 *mpeg4 = sess->priv;
	struct amvdec_core *core = sess->core;

	if (mpeg4->workspace_vaddr)
		dma_free_coherent(core->dev, SIZE_WORKSPACE,
				  mpeg4->workspace_vaddr,
				  mpeg4->workspace_paddr);

	return 0;
}

static void codec_mpeg4_update_par(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	u32 ratio = amvdec_read_dos(core, MP4_PIC_RATIO);

	switch (ratio) {
	case PARC_SQUARE:
		sess->pixelaspect.numerator = 1;
		sess->pixelaspect.denominator = 1;
		break;
	case PARC_CIF:
		sess->pixelaspect.numerator = 12;
		sess->pixelaspect.denominator = 11;
		break;
	case PARC_10_11:
		sess->pixelaspect.numerator = 10;
		sess->pixelaspect.denominator = 11;
		break;
	case PARC_16_11:
		sess->pixelaspect.numerator = 16;
		sess->pixelaspect.denominator = 11;
		break;
	case PARC_40_33:
		sess->pixelaspect.numerator = 40;
		sess->pixelaspect.denominator = 33;
		break;
	default:
		if (ratio >= 0x100) {
			u32 num = (ratio >> 8) & 0xff;
			u32 den = ratio & 0xff;

			if (num && den) {
				sess->pixelaspect.numerator = num;
				sess->pixelaspect.denominator = den;
				break;
			}
		}
		sess->pixelaspect.numerator = 1;
		sess->pixelaspect.denominator = 1;
		break;
	}
}

static bool codec_mpeg4_src_change(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;
	u32 wh = amvdec_read_dos(core, MP4_PIC_WH);
	u32 width = wh >> 16;
	u32 height = wh & 0xffff;

	if (!width || !height ||
	    width > MP4_MAX_WIDTH || height > MP4_MAX_HEIGHT)
		return false;

	if (height > sess->fmt_out->max_height)
		height = sess->fmt_out->max_height;

	if (mpeg4->width != width || mpeg4->height != height ||
	    mpeg4->using_dummy_canvases) {
		mpeg4->width = width;
		mpeg4->height = height;
		codec_mpeg4_update_par(sess);
		amvdec_src_change(sess, width, height, MP4_NUM_BUFFERS, 8);
		return true;
	}

	return false;
}

static void codec_mpeg4_drop_dummy_ts(struct amvdec_session *sess, u32 offset)
{
	struct amvdec_timestamp *match = NULL, *tmp, *n;
	unsigned long flags;

	spin_lock_irqsave(&sess->ts_spinlock, flags);
	list_for_each_entry_safe(tmp, n, &sess->timestamps, list) {
		if (tmp->offset > offset)
			break;
		match = tmp;
	}
	if (match) {
		list_del(&match->list);
		kfree(match);
	}
	spin_unlock_irqrestore(&sess->ts_spinlock, flags);

	if (match)
		atomic_dec(&sess->esparser_queued_bufs);
}

static irqreturn_t codec_mpeg4_threaded_isr(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;
	u32 reg, buf_idx, pic_type, offset = 0;
	u32 field = V4L2_FIELD_NONE;
	u32 vbuf_flag = 0;
	bool was_dummy;

	amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);

	reg = amvdec_read_dos(core, MREG_FATAL_ERROR);
	if (reg) {
		dev_err(core->dev, "MPEG4 fatal error (0x%x)\n", reg);
		amvdec_abort(sess);
		return IRQ_HANDLED;
	}

	reg = amvdec_read_dos(core, MREG_BUFFEROUT);
	if (!reg)
		return IRQ_HANDLED;

	set_bit(reg & MP4_BUF_IDX_MASK, &mpeg4->fw_held_mask);
	was_dummy = mpeg4->using_dummy_canvases;
	if (was_dummy)
		offset = amvdec_read_dos(core, MP4_OFFSET_REG);

	if (codec_mpeg4_src_change(sess) &&
	    READ_ONCE(sess->status) == STATUS_NEEDS_RESUME) {
		amvdec_write_dos(core, ASSIST_MBOX1_MASK, 0);
		amvdec_write_dos(core, MPSR, 0);
		usleep_range(10, 20);
		if (was_dummy) {
			codec_mpeg4_drop_dummy_ts(sess, offset);
			amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		}
		return IRQ_HANDLED;
	}

	if (was_dummy) {
		codec_mpeg4_drop_dummy_ts(sess, offset);
		if (!mpeg4->using_dummy_canvases)
			codec_mpeg4_recycle(core, reg & MP4_BUF_IDX_MASK);
		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		return IRQ_HANDLED;
	}

	codec_mpeg4_update_par(sess);

	buf_idx = reg & MP4_BUF_IDX_MASK;
	pic_type = (reg >> MP4_PIC_TYPE_SHIFT) & MP4_PIC_TYPE_MASK;
	switch (pic_type) {
	case MP4_PIC_TYPE_I:
		vbuf_flag = V4L2_BUF_FLAG_KEYFRAME;
		break;
	case MP4_PIC_TYPE_P:
		vbuf_flag = V4L2_BUF_FLAG_PFRAME;
		break;
	case MP4_PIC_TYPE_B:
		vbuf_flag = V4L2_BUF_FLAG_BFRAME;
		break;
	default:
		break;
	}

	if (reg & MP4_INTERLACE_FLAG)
		field = (reg & MP4_TOP_FIELD_FIRST) ?
			V4L2_FIELD_INTERLACED_TB :
			V4L2_FIELD_INTERLACED_BT;

	offset = amvdec_read_dos(core, MP4_OFFSET_REG);
	if (pic_type == MP4_PIC_TYPE_B && mpeg4->has_last_offset &&
	    offset == mpeg4->last_offset) {
		amvdec_dst_buf_done_idx(sess, buf_idx, (u32)-1, field,
					vbuf_flag);
	} else {
		mpeg4->last_offset = offset;
		mpeg4->has_last_offset = true;
		amvdec_dst_buf_done_idx(sess, buf_idx, offset, field,
					vbuf_flag);
	}

	amvdec_write_dos(core, MREG_BUFFEROUT, 0);
	return IRQ_HANDLED;
}

static irqreturn_t codec_mpeg4_isr(struct amvdec_session *sess)
{
	return IRQ_WAKE_THREAD;
}

static void codec_mpeg4_resume(struct amvdec_session *sess)
{
	struct amvdec_core *core = sess->core;
	struct codec_mpeg4 *mpeg4 = sess->priv;
	struct amvdec_buffer *tmp, *n;
	bool was_paused = READ_ONCE(sess->status) == STATUS_NEEDS_RESUME;

	/* Fast path with already-valid real canvases needs no reset */
	if (!was_paused && !mpeg4->using_dummy_canvases) {
		WRITE_ONCE(sess->status, STATUS_RUNNING);
		return;
	}

	mutex_lock(&sess->bufs_recycle_lock);
	list_for_each_entry_safe(tmp, n, &sess->bufs_recycle, list) {
		list_del(&tmp->list);
		kfree(tmp);
	}
	mutex_unlock(&sess->bufs_recycle_lock);

	if (codec_mpeg4_config_canvases(sess, mpeg4)) {
		amvdec_abort(sess);
		return;
	}

	if (sess->pixfmt_cap == V4L2_PIX_FMT_NV12M)
		amvdec_write_dos_bits(core, MDEC_PIC_DC_CTRL, BIT(17));
	else
		amvdec_clear_dos_bits(core, MDEC_PIC_DC_CTRL, BIT(17));

	mpeg4->has_last_offset = false;
	if (was_paused) {
		struct v4l2_m2m_buffer *buf;
		int first_recycle = -1;

		mutex_lock(&sess->bufs_recycle_lock);
		v4l2_m2m_for_each_dst_buf(sess->m2m_ctx, buf) {
			struct vb2_buffer *vb = &buf->vb.vb2_buf;

			if (vb->index >= MP4_NUM_BUFFERS ||
			    !test_and_clear_bit(vb->index,
						&mpeg4->fw_held_mask))
				continue;

			if (first_recycle < 0) {
				first_recycle = vb->index;
			} else {
				struct amvdec_buffer *rb = kmalloc_obj(*rb);

				if (rb) {
					rb->vb = vb;
					list_add_tail(&rb->list,
						      &sess->bufs_recycle);
				}
			}
		}
		mutex_unlock(&sess->bufs_recycle_lock);

		amvdec_write_dos(core, MREG_BUFFERIN,
				 first_recycle >= 0 ?
				 ~(1U << first_recycle) : 0);
		amvdec_write_dos(core, MREG_BUFFEROUT, 0);
		amvdec_write_dos(core, ASSIST_MBOX1_CLR_REG, 1);
		amvdec_write_dos(core, ASSIST_MBOX1_MASK, 1);
		amvdec_write_dos(core, MPSR, 1);
	}
	WRITE_ONCE(sess->status, STATUS_RUNNING);
}

struct amvdec_codec_ops codec_mpeg4_ops = {
	.start = codec_mpeg4_start,
	.stop = codec_mpeg4_stop,
	.isr = codec_mpeg4_isr,
	.threaded_isr = codec_mpeg4_threaded_isr,
	.can_recycle = codec_mpeg4_can_recycle,
	.recycle = codec_mpeg4_recycle,
	.eos_sequence = codec_mpeg4_eos_sequence,
	.resume = codec_mpeg4_resume,
};
