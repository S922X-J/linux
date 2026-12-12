// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2018 Maxime Jourdan <mjourdan@baylibre.com>
 */

#include <asm/barrier.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "codec_hevc_common.h"
#include "vdec_helpers.h"
#include "hevc_regs.h"

const u16 vdec_hevc_parser_cmd[] = {
	0x0401,	0x8401,	0x0800,	0x0402,
	0x9002,	0x1423,	0x8CC3,	0x1423,
	0x8804,	0x9825,	0x0800,	0x04FE,
	0x8406,	0x8411,	0x1800,	0x8408,
	0x8409,	0x8C2A,	0x9C2B,	0x1C00,
	0x840F,	0x8407,	0x8000,	0x8408,
	0x2000,	0xA800,	0x8410,	0x04DE,
	0x840C,	0x840D,	0xAC00,	0xA000,
	0x08C0,	0x08E0,	0xA40E,	0xFC00,
	0x7C00
};

/* Configure decode head read mode */
void codec_hevc_setup_decode_head(struct amvdec_session *sess, int is_10bit)
{
	struct amvdec_core *core = sess->core;
	u32 use_mmu = codec_hevc_use_mmu(core->platform->revision,
					 sess->pixfmt_cap, is_10bit);
	u32 body_size = amvdec_amfbc_body_size(sess->width, sess->height,
					       is_10bit, use_mmu);
	u32 head_size = amvdec_amfbc_head_size(sess->width, sess->height);

	if (!codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit)) {
		/* Enable 2-plane reference read mode */
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(31));
		return;
	}

	/* enable mem saving mode for 8-bit */
	if (!is_10bit)
		amvdec_write_dos_bits(core, HEVC_SAO_CTRL5, BIT(9));
	else
		amvdec_clear_dos_bits(core, HEVC_SAO_CTRL5, BIT(9));

	if (use_mmu)
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(4));
	else if (!is_10bit)
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, BIT(3));
	else
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL1, 0);

	if (core->platform->revision < VDEC_REVISION_SM1)
		amvdec_write_dos(core, HEVCD_MPP_DECOMP_CTL2, body_size / 32);
	amvdec_write_dos(core, HEVC_CM_BODY_LENGTH, body_size);
	amvdec_write_dos(core, HEVC_CM_HEADER_OFFSET, body_size);
	amvdec_write_dos(core, HEVC_CM_HEADER_LENGTH, head_size);
}
EXPORT_SYMBOL_GPL(codec_hevc_setup_decode_head);

static void codec_hevc_setup_buffers_gxbb(struct amvdec_session *sess,
					  struct codec_hevc_common *comm,
					  int is_10bit)
{
	struct amvdec_core *core = sess->core;
	dma_addr_t buf_y_paddr = 0;
	u32 idx = 0;
	u32 val;
	int i;

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 0);

	for (i = 0; i < comm->num_bufs; ++i) {
		idx = i;
		buf_y_paddr = comm->buf_y_paddr[i];

		if (codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit)) {
			val = buf_y_paddr | (idx << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
		} else {
			val = buf_y_paddr | ((idx * 2) << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
			val = comm->buf_uv_paddr[i] | ((idx * 2 + 1) << 8) | 1;
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR,
					 val);
		}
	}

	if (codec_hevc_use_fbc(sess->pixfmt_cap, is_10bit))
		val = buf_y_paddr | (idx << 8) | 1;
	else
		val = buf_y_paddr | ((idx * 2) << 8) | 1;

	/* Fill the remaining unused slots with the last buffer's Y addr */
	for (i = comm->num_bufs; i < MAX_REF_PIC_NUM; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CMD_ADDR, val);

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 32; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR, 0);
}

static void codec_hevc_setup_buffers_gxl(struct amvdec_session *sess,
					 struct codec_hevc_common *comm,
					 int is_10bit)
{
	struct amvdec_core *core = sess->core;
	u32 pixfmt_cap = sess->pixfmt_cap;
	int i;

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR,
			 BIT(2) | BIT(1));

	for (i = 0; i < comm->num_bufs; ++i) {
		amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
				 comm->buf_y_paddr[i] >> 5);

		if (!codec_hevc_use_fbc(pixfmt_cap, is_10bit))
			amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_DATA,
					 comm->buf_uv_paddr[i] >> 5);
	}

	amvdec_write_dos(core, HEVCD_MPP_ANC2AXI_TBL_CONF_ADDR, 1);
	amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_ACCCONFIG_ADDR, 1);
	for (i = 0; i < 32; ++i)
		amvdec_write_dos(core, HEVCD_MPP_ANC_CANVAS_DATA_ADDR, 0);
}

void codec_hevc_free_mmu_headers(struct amvdec_session *sess,
				 struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	int i;

	for (i = 0; i < MAX_REF_PIC_NUM; ++i) {
		if (comm->mmu_header_vaddr[i]) {
			dma_free_coherent(dev, MMU_COMPRESS_HEADER_SIZE,
					  comm->mmu_header_vaddr[i],
					  comm->mmu_header_paddr[i]);
			comm->mmu_header_vaddr[i] = NULL;
			comm->mmu_header_paddr[i] = 0;
		}
	}
}
EXPORT_SYMBOL_GPL(codec_hevc_free_mmu_headers);

static int codec_hevc_alloc_mmu_headers(struct amvdec_session *sess,
					struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	struct vb2_queue *cap_q =
		v4l2_m2m_get_vq(sess->m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	u32 num_bufs = vb2_get_num_buffers(cap_q);
	u32 i;

	if (num_bufs > MAX_REF_PIC_NUM)
		return -EINVAL;

	for (i = 0; i < num_bufs; ++i) {
		dma_addr_t paddr;
		void *vaddr;

		vaddr = dma_alloc_coherent(dev, MMU_COMPRESS_HEADER_SIZE,
					   &paddr, GFP_KERNEL);
		if (!vaddr) {
			codec_hevc_free_mmu_headers(sess, comm);
			return -ENOMEM;
		}

		comm->mmu_header_vaddr[i] = vaddr;
		comm->mmu_header_paddr[i] = paddr;
	}

	return 0;
}

void codec_hevc_free_fbc_buffers(struct amvdec_session *sess,
				 struct codec_hevc_common *comm)
{
	struct device *dev = sess->core->dev;
	int i;

	for (i = 0; i < MAX_REF_PIC_NUM; ++i) {
		if (comm->fbc_buffer_vaddr[i]) {
			dma_free_coherent(dev, comm->fbc_buffer_size,
					  comm->fbc_buffer_vaddr[i],
					  comm->fbc_buffer_paddr[i]);
			comm->fbc_buffer_vaddr[i] = NULL;
			comm->fbc_buffer_paddr[i] = 0;
		}
	}
	comm->fbc_buffer_size = 0;

	if (comm->mmu_map_vaddr) {
		dma_free_coherent(dev, MMU_MAP_SIZE,
				  comm->mmu_map_vaddr,
				  comm->mmu_map_paddr);
		comm->mmu_map_vaddr = NULL;
		comm->mmu_map_paddr = 0;
	}

	comm->num_bufs = 0;

	codec_hevc_free_mmu_headers(sess, comm);
}
EXPORT_SYMBOL_GPL(codec_hevc_free_fbc_buffers);

static int codec_hevc_alloc_fbc_buffers(struct amvdec_session *sess,
					struct codec_hevc_common *comm,
					int is_10bit)
{
	struct device *dev = sess->core->dev;
	struct vb2_queue *cap_q =
		v4l2_m2m_get_vq(sess->m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	u32 num_bufs = vb2_get_num_buffers(cap_q);
	u32 use_mmu;
	u32 am21_size;
	const u32 revision = sess->core->platform->revision;
	u32 i;
	int ret;

	if (num_bufs > MAX_REF_PIC_NUM)
		return -EINVAL;

	use_mmu = codec_hevc_use_mmu(revision, sess->pixfmt_cap,
				     is_10bit);

	am21_size = amvdec_amfbc_size(sess->width, sess->height,
				      is_10bit, use_mmu);
	comm->fbc_buffer_size = am21_size;

	for (i = 0; i < num_bufs; ++i) {
		dma_addr_t paddr;
		void *vaddr;

		vaddr = dma_alloc_coherent(dev, am21_size, &paddr,
					   GFP_KERNEL);
		if (!vaddr) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return -ENOMEM;
		}

		comm->fbc_buffer_vaddr[i] = vaddr;
		comm->fbc_buffer_paddr[i] = paddr;
	}

	if (use_mmu && codec_hevc_use_downsample(sess->pixfmt_cap, is_10bit)) {
		ret = codec_hevc_alloc_mmu_headers(sess, comm);
		if (ret) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return ret;
		}
	}

	return 0;
}

int codec_hevc_alloc_buffers(struct amvdec_session *sess,
			     struct codec_hevc_common *comm,
			     int is_10bit)
{
	struct amvdec_core *core = sess->core;
	struct device *dev = core->dev;
	struct vb2_queue *cap_q =
		v4l2_m2m_get_vq(sess->m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	const u32 revision = core->platform->revision;
	u32 pixfmt_cap = sess->pixfmt_cap;
	u32 use_mmu = codec_hevc_use_mmu(revision, pixfmt_cap, is_10bit);
	u32 use_downsample = codec_hevc_use_downsample(pixfmt_cap, is_10bit);
	u32 num_bufs = vb2_get_num_buffers(cap_q);
	u32 i;
	int ret;

	/* Free any previous allocations on mid-stream resume */
	codec_hevc_free_fbc_buffers(sess, comm);

	if (num_bufs > MAX_REF_PIC_NUM)
		return -EINVAL;

	if (use_mmu) {
		u32 mmu_size = use_downsample ?
			amvdec_amfbc_size(sess->width, sess->height,
					  is_10bit, 1) :
			amvdec_amfbc_body_size(sess->width, sess->height,
					       is_10bit, 1);
		u32 mmu_pages = DIV_ROUND_UP(mmu_size, SZ_4K);

		if (mmu_pages > MMU_MAP_SIZE / sizeof(u32)) {
			dev_err(dev,
				"AMFBC MMU map exceeded (%u pages) for %ux%u\n",
				mmu_pages, sess->width, sess->height);
			return -EINVAL;
		}

		comm->mmu_map_vaddr = dma_alloc_coherent(dev, MMU_MAP_SIZE,
							 &comm->mmu_map_paddr,
							 GFP_KERNEL);
		if (!comm->mmu_map_vaddr)
			return -ENOMEM;
	}

	if (use_downsample) {
		ret = codec_hevc_alloc_fbc_buffers(sess, comm, is_10bit);
		if (ret) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return ret;
		}
	}

	for (i = 0; i < num_bufs; ++i) {
		struct vb2_buffer *vb = vb2_get_buffer(cap_q, i);

		if (!vb) {
			codec_hevc_free_fbc_buffers(sess, comm);
			return -EINVAL;
		}

		if (revision == VDEC_REVISION_GXBB) {
			if (codec_hevc_use_fbc(pixfmt_cap, is_10bit))
				comm->buf_y_paddr[i] =
					comm->fbc_buffer_paddr[i];
			else
				comm->buf_y_paddr[i] =
					vb2_dma_contig_plane_dma_addr(vb, 0);
		} else {
			if (use_downsample) {
				if (use_mmu)
					comm->buf_y_paddr[i] =
						comm->mmu_header_paddr[i];
				else
					comm->buf_y_paddr[i] =
						comm->fbc_buffer_paddr[i];
			} else {
				comm->buf_y_paddr[i] =
					vb2_dma_contig_plane_dma_addr(vb, 0);
			}
		}

		if (!codec_hevc_use_fbc(pixfmt_cap, is_10bit))
			comm->buf_uv_paddr[i] =
				vb2_dma_contig_plane_dma_addr(vb, 1);
		else
			comm->buf_uv_paddr[i] = 0;
	}

	comm->num_bufs = num_bufs;
	return 0;
}
EXPORT_SYMBOL_GPL(codec_hevc_alloc_buffers);

void codec_hevc_program_buffers(struct amvdec_session *sess,
				struct codec_hevc_common *comm,
				int is_10bit)
{
	if (sess->core->platform->revision == VDEC_REVISION_GXBB)
		codec_hevc_setup_buffers_gxbb(sess, comm, is_10bit);
	else
		codec_hevc_setup_buffers_gxl(sess, comm, is_10bit);
}
EXPORT_SYMBOL_GPL(codec_hevc_program_buffers);

int codec_hevc_setup_buffers(struct amvdec_session *sess,
			     struct codec_hevc_common *comm,
			     int is_10bit)
{
	int ret;

	ret = codec_hevc_alloc_buffers(sess, comm, is_10bit);
	if (ret)
		return ret;

	codec_hevc_program_buffers(sess, comm, is_10bit);
	return 0;
}
EXPORT_SYMBOL_GPL(codec_hevc_setup_buffers);

void codec_hevc_fill_mmu_map_paddr(struct amvdec_session *sess,
				   struct codec_hevc_common *comm,
				   u32 buf_idx, dma_addr_t paddr,
				   u32 is_10bit)
{
	u32 size;
	u32 nb_pages;
	u32 *mmu_map = comm->mmu_map_vaddr;
	u32 first_page;
	u32 i;

	if (!mmu_map || buf_idx >= MAX_REF_PIC_NUM)
		return;

	if (codec_hevc_use_downsample(sess->pixfmt_cap, is_10bit)) {
		if (!comm->fbc_buffer_vaddr[buf_idx])
			return;

		size = comm->fbc_buffer_size;
		first_page = comm->fbc_buffer_paddr[buf_idx] >> 12;
	} else {
		dma_addr_t body_paddr = paddr + MMU_COMPRESS_HEADER_SIZE;

		size = amvdec_amfbc_body_size(sess->width, sess->height,
					      is_10bit, 1);
		first_page = body_paddr >> 12;
	}

	nb_pages = min_t(u32, DIV_ROUND_UP(size, SZ_4K),
			 MMU_MAP_SIZE / sizeof(*mmu_map));
	for (i = 0; i < nb_pages; ++i)
		mmu_map[i] = first_page + i;
	dma_wmb();
}
EXPORT_SYMBOL_GPL(codec_hevc_fill_mmu_map_paddr);

void codec_hevc_fill_mmu_map(struct amvdec_session *sess,
			     struct codec_hevc_common *comm,
			     struct vb2_buffer *vb,
			     u32 is_10bit)
{
	codec_hevc_fill_mmu_map_paddr(sess, comm, vb->index,
				      vb2_dma_contig_plane_dma_addr(vb, 0),
				      is_10bit);
}
EXPORT_SYMBOL_GPL(codec_hevc_fill_mmu_map);
