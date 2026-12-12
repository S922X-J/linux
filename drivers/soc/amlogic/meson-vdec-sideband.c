// SPDX-License-Identifier: GPL-2.0-only
/*
 * Amlogic Meson VDEC-to-DRM frame HDR / FEL sideband metadata registry.
 *
 * Keyed by base-layer physical DMA address (bl_paddr) in a 32-bucket hash
 * table with kref-managed lifetime so both meson-vdec and drm/meson can
 * operate independently without module cycles or UAPI changes.
 */

#include <linux/export.h>
#include <linux/hash.h>
#include <linux/hashtable.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/amlogic/meson-vdec-sideband.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#define MESON_VDEC_SIDEBAND_BITS	5

static DEFINE_SPINLOCK(sideband_lock);
static DEFINE_HASHTABLE(sideband_ht, MESON_VDEC_SIDEBAND_BITS);

static u32 sideband_key(dma_addr_t paddr)
{
	return hash_64((u64)paddr, MESON_VDEC_SIDEBAND_BITS);
}

static void sideband_release(struct kref *kref)
{
	struct meson_vdec_frame_meta *meta =
		container_of(kref, struct meson_vdec_frame_meta, ref);

	if (meta->el_buf)
		meson_vdec_el_buf_put(meta->el_buf);
	kfree(meta->ext_payload);
	kfree(meta);
}

struct meson_vdec_frame_meta *
meson_vdec_sideband_alloc(const void *sess_cookie, dma_addr_t bl_paddr,
			  size_t bl_size, gfp_t gfp)
{
	struct meson_vdec_frame_meta *meta;

	if (!bl_paddr)
		return NULL;

	meta = kzalloc_obj(*meta, gfp);
	if (!meta)
		return NULL;

	INIT_HLIST_NODE(&meta->hnode);
	kref_init(&meta->ref);
	meta->sess_cookie = sess_cookie;
	meta->bl_paddr = bl_paddr;
	meta->bl_size = bl_size;
	return meta;
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_alloc);

int meson_vdec_sideband_set_payload(struct meson_vdec_frame_meta *meta,
				    enum meson_vdec_hdr_kind kind,
				    const u8 *data, size_t len, gfp_t gfp)
{
	u8 *buf;

	if (!meta || !data || !len)
		return -EINVAL;

	kfree(meta->ext_payload);
	meta->ext_payload = NULL;

	if (len <= sizeof(meta->payload)) {
		memcpy(meta->payload, data, len);
	} else {
		if (len > SZ_16K)
			return -E2BIG;
		buf = kmemdup(data, len, gfp);
		if (!buf)
			return -ENOMEM;
		meta->ext_payload = buf;
	}

	meta->hdr_kind = kind;
	meta->payload_len = (u32)len;
	return 0;
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_set_payload);

void meson_vdec_sideband_publish(struct meson_vdec_frame_meta *meta)
{
	struct meson_vdec_frame_meta *cur;
	struct hlist_node *tmp;
	HLIST_HEAD(to_drop);
	unsigned long flags;
	u32 bkt;

	if (!meta || !meta->bl_paddr)
		return;

	bkt = sideband_key(meta->bl_paddr);
	spin_lock_irqsave(&sideband_lock, flags);
	hlist_for_each_entry_safe(cur, tmp, &sideband_ht[bkt], hnode) {
		if (cur == meta) {
			spin_unlock_irqrestore(&sideband_lock, flags);
			return;
		}
		if (cur->bl_paddr == meta->bl_paddr) {
			hlist_del_init(&cur->hnode);
			hlist_add_head(&cur->hnode, &to_drop);
		}
	}
	kref_get(&meta->ref);
	hlist_add_head(&meta->hnode, &sideband_ht[bkt]);
	spin_unlock_irqrestore(&sideband_lock, flags);

	hlist_for_each_entry_safe(cur, tmp, &to_drop, hnode) {
		hlist_del_init(&cur->hnode);
		kref_put(&cur->ref, sideband_release);
	}
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_publish);

struct meson_vdec_frame_meta *
meson_vdec_sideband_get(dma_addr_t bl_paddr, size_t bl_size)
{
	struct meson_vdec_frame_meta *cur, *found = NULL;
	unsigned long flags;
	u32 bkt;

	if (!bl_paddr)
		return NULL;

	bkt = sideband_key(bl_paddr);
	spin_lock_irqsave(&sideband_lock, flags);
	hlist_for_each_entry(cur, &sideband_ht[bkt], hnode) {
		if (cur->bl_paddr == bl_paddr &&
		    (!bl_size || !cur->bl_size || bl_size >= cur->bl_size)) {
			kref_get(&cur->ref);
			found = cur;
			break;
		}
	}
	spin_unlock_irqrestore(&sideband_lock, flags);
	return found;
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_get);

void meson_vdec_sideband_put(struct meson_vdec_frame_meta *meta)
{
	if (meta)
		kref_put(&meta->ref, sideband_release);
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_put);

void meson_vdec_sideband_evict(dma_addr_t bl_paddr)
{
	struct meson_vdec_frame_meta *cur;
	struct hlist_node *tmp;
	HLIST_HEAD(to_drop);
	unsigned long flags;
	u32 bkt;

	if (!bl_paddr)
		return;

	bkt = sideband_key(bl_paddr);
	spin_lock_irqsave(&sideband_lock, flags);
	hlist_for_each_entry_safe(cur, tmp, &sideband_ht[bkt], hnode) {
		if (cur->bl_paddr == bl_paddr) {
			hlist_del_init(&cur->hnode);
			hlist_add_head(&cur->hnode, &to_drop);
		}
	}
	spin_unlock_irqrestore(&sideband_lock, flags);

	hlist_for_each_entry_safe(cur, tmp, &to_drop, hnode) {
		hlist_del_init(&cur->hnode);
		kref_put(&cur->ref, sideband_release);
	}
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_evict);

void meson_vdec_sideband_evict_session(const void *sess_cookie)
{
	struct meson_vdec_frame_meta *cur;
	struct hlist_node *tmp;
	HLIST_HEAD(to_drop);
	unsigned long flags;
	int bkt;

	if (!sess_cookie)
		return;

	spin_lock_irqsave(&sideband_lock, flags);
	hash_for_each_safe(sideband_ht, bkt, tmp, cur, hnode) {
		if (cur->sess_cookie == sess_cookie) {
			hlist_del_init(&cur->hnode);
			hlist_add_head(&cur->hnode, &to_drop);
		}
	}
	spin_unlock_irqrestore(&sideband_lock, flags);

	hlist_for_each_entry_safe(cur, tmp, &to_drop, hnode) {
		hlist_del_init(&cur->hnode);
		kref_put(&cur->ref, sideband_release);
	}
}
EXPORT_SYMBOL_GPL(meson_vdec_sideband_evict_session);

MODULE_DESCRIPTION("Amlogic Meson VDEC-to-DRM frame HDR/FEL sideband registry");
MODULE_LICENSE("GPL");
