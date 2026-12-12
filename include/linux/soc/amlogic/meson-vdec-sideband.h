/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Amlogic Meson VDEC-to-DRM frame HDR / FEL sideband metadata registry.
 *
 * Allows meson-vdec to attach per-frame Dolby Vision RPU, Profile 7 FEL
 * enhancement-layer AFBC buffers, and SMPTE ST 2094-40 (HDR10+) dynamic
 * metadata to exported base-layer DMA buffers for transparent consumption
 * by drm/meson without introducing a module dependency cycle.
 */

#ifndef __LINUX_SOC_AMLOGIC_MESON_VDEC_SIDEBAND_H
#define __LINUX_SOC_AMLOGIC_MESON_VDEC_SIDEBAND_H

#include <linux/gfp.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/refcount.h>
#include <linux/types.h>

#define MESON_VDEC_SIDEBAND_INLINE_MAX	1024u

enum meson_vdec_hdr_kind {
	MESON_VDEC_HDR_NONE = 0,
	MESON_VDEC_HDR_DOVI_RPU,      /* raw 0x19..CRC32..0x80 with EPB */
	MESON_VDEC_HDR_HDR10PLUS_T35, /* raw ITU-T T.35 B5 00 3C 00 01 04 */
};

struct meson_vdec_el_buf {
	refcount_t refcnt;
	void (*release)(struct meson_vdec_el_buf *el);
	dma_addr_t paddr;
	u32 coded_w;
	u32 coded_h;
	u32 crop_x;
	u32 crop_y;
	u32 crop_w;
	u32 crop_h;
	bool is_10bit;
};

static inline void meson_vdec_el_buf_get(struct meson_vdec_el_buf *el)
{
	if (el)
		refcount_inc(&el->refcnt);
}

static inline void meson_vdec_el_buf_put(struct meson_vdec_el_buf *el)
{
	if (el && refcount_dec_and_test(&el->refcnt) && el->release)
		el->release(el);
}

struct meson_vdec_frame_meta {
	struct hlist_node hnode;
	struct kref ref;
	const void *sess_cookie;
	dma_addr_t bl_paddr;
	size_t bl_size;
	u64 pts_ns;
	enum meson_vdec_hdr_kind hdr_kind;
	u32 payload_len;
	u8 payload[MESON_VDEC_SIDEBAND_INLINE_MAX];
	u8 *ext_payload;
	bool has_mdcv;
	bool has_cll;
	u16 source_min_pq;
	u16 source_max_pq;
	u16 max_cll;
	u16 max_fall;
	u16 min_lum_10000;
	u16 max_lum;
	struct meson_vdec_el_buf *el_buf;
};

static inline const u8 *
meson_vdec_frame_meta_payload(const struct meson_vdec_frame_meta *meta)
{
	return meta->ext_payload ? meta->ext_payload : meta->payload;
}

#if IS_ENABLED(CONFIG_MESON_CANVAS)
struct meson_vdec_frame_meta *
meson_vdec_sideband_alloc(const void *sess_cookie, dma_addr_t bl_paddr,
			  size_t bl_size, gfp_t gfp);
int meson_vdec_sideband_set_payload(struct meson_vdec_frame_meta *meta,
				    enum meson_vdec_hdr_kind kind,
				    const u8 *data, size_t len, gfp_t gfp);
void meson_vdec_sideband_publish(struct meson_vdec_frame_meta *meta);
struct meson_vdec_frame_meta *
meson_vdec_sideband_get(dma_addr_t bl_paddr, size_t bl_size);
void meson_vdec_sideband_put(struct meson_vdec_frame_meta *meta);
void meson_vdec_sideband_evict(dma_addr_t bl_paddr);
void meson_vdec_sideband_evict_session(const void *sess_cookie);
#else
static inline struct meson_vdec_frame_meta *
meson_vdec_sideband_alloc(const void *sess_cookie, dma_addr_t bl_paddr,
			  size_t bl_size, gfp_t gfp)
{
	return NULL;
}

static inline int
meson_vdec_sideband_set_payload(struct meson_vdec_frame_meta *meta,
				enum meson_vdec_hdr_kind kind,
				const u8 *data, size_t len, gfp_t gfp)
{
	return -ENODEV;
}

static inline void
meson_vdec_sideband_publish(struct meson_vdec_frame_meta *meta)
{
}

static inline struct meson_vdec_frame_meta *
meson_vdec_sideband_get(dma_addr_t bl_paddr, size_t bl_size)
{
	return NULL;
}

static inline void
meson_vdec_sideband_put(struct meson_vdec_frame_meta *meta)
{
}

static inline void meson_vdec_sideband_evict(dma_addr_t bl_paddr)
{
}

static inline void meson_vdec_sideband_evict_session(const void *sess_cookie)
{
}
#endif

#endif /* __LINUX_SOC_AMLOGIC_MESON_VDEC_SIDEBAND_H */
