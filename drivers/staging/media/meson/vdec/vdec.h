/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2018 BayLibre, SAS
 * Author: Maxime Jourdan <mjourdan@baylibre.com>
 */

#ifndef __MESON_VDEC_CORE_H_
#define __MESON_VDEC_CORE_H_

#include <linux/irqreturn.h>
#include <linux/regmap.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/videobuf2-v4l2.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <linux/soc/amlogic/meson-canvas.h>

#include "vdec_platform.h"

/* 32 buffers in 3-plane YUV420 */
#define MAX_CANVAS (32 * 3)

struct amvdec_buffer {
	struct list_head list;
	struct vb2_buffer *vb;
};

/**
 * struct amvdec_timestamp - stores a src timestamp along with a VIFIFO offset
 *
 * @list: used to make lists out of this struct
 * @tc: timecode from the v4l2 buffer
 * @ts: timestamp from the VB2 buffer
 * @offset: offset in the VIFIFO where the associated packet was written
 * @flags: flags from the v4l2 buffer
 * @used_count: times this timestamp was checked for a match with a dst buffer
 */
struct amvdec_timestamp {
	struct list_head list;
	struct v4l2_timecode tc;
	u64 ts;
	u32 offset;
	u32 flags;
	u32 used_count;
};

struct amvdec_session;

/**
 * struct amvdec_core - device parameters, singleton
 *
 * @dos_base: DOS memory base address
 * @esparser_base: PARSER memory base address
 * @regmap_ao: regmap for the AO bus
 * @dev: core device
 * @dev_dec: decoder device
 * @platform: platform-specific data
 * @canvas: canvas provider reference
 * @dos_parser_clk: DOS_PARSER clock
 * @dos_clk: DOS clock
 * @vdec_1_clk: VDEC_1 clock
 * @vdec_hevc_clk: VDEC_HEVC clock
 * @vdec_hevcf_clk: VDEC_HEVCF clock
 * @esparser_reset: RESET for the PARSER
 * @vdev_dec: video device for the decoder
 * @v4l2_dev: v4l2 device
 * @cur_sess: current single-instance decoding session
 * @lock: video device lock
 * @irq: vdec interrupt number
 * @sched_lock: spinlock protecting multi-instance scheduler state
 * @active_sessions: list of active multi-instance sessions
 * @running_sess: multi-instance session currently executing on hardware
 * @sched_work: round-robin scheduler work item
 * @run_timeout_work: watchdog work item for hung hardware runs
 * @sched_wq: waitqueue signaled when a multi-instance run completes
 * @timeout_in_progress: true while timeout/quiesce recovery owns the hardware
 * @run_seq: monotonic generation counter for multi-instance runs
 * @timeout_seq: run generation currently armed on @run_timeout_work
 * @timeout_deadline: jiffies deadline for the armed @run_timeout_work
 * @active_multi_sessions: number of active multi-instance sessions
 * @hevc_power_lock: mutex protecting HEVC power refcount and firmware state
 * @hevc_power_refcnt: power reference count for multi-instance HEVC sessions
 * @loaded_hevc_fw: firmware path currently loaded in HEVC IMEM
 */
struct amvdec_core {
	void __iomem *dos_base;
	void __iomem *esparser_base;
	struct regmap *regmap_ao;

	struct device *dev;
	struct device *dev_dec;
	const struct vdec_platform *platform;

	struct meson_canvas *canvas;

	struct clk *dos_parser_clk;
	struct clk *dos_clk;
	struct clk *vdec_1_clk;
	struct clk *vdec_hevc_clk;
	struct clk *vdec_hevcf_clk;

	struct reset_control *esparser_reset;

	struct video_device *vdev_dec;
	struct v4l2_device v4l2_dev;

	struct amvdec_session *cur_sess;
	struct mutex lock;

	int irq;

	spinlock_t sched_lock; /* protects multi-instance scheduler state */
	struct list_head active_sessions;
	struct amvdec_session *running_sess;
	struct work_struct sched_work;
	struct delayed_work run_timeout_work;
	wait_queue_head_t sched_wq;
	bool timeout_in_progress;
	u64 run_seq;
	u64 timeout_seq;
	unsigned long timeout_deadline;
	unsigned int active_multi_sessions;

	struct mutex hevc_power_lock; /* protects HEVC power refcount and fw */
	unsigned int hevc_power_refcnt;
	const char *loaded_hevc_fw;
};

/**
 * struct amvdec_ops - vdec operations
 *
 * @start: mandatory call when the vdec needs to initialize
 * @stop: mandatory call when the vdec needs to stop
 * @conf_esparser: mandatory call to let the vdec configure the ESPARSER
 * @vififo_level: mandatory call to get the current amount of data
 *		  in the VIFIFO
 */
struct amvdec_ops {
	int (*start)(struct amvdec_session *sess);
	int (*stop)(struct amvdec_session *sess);
	void (*conf_esparser)(struct amvdec_session *sess);
	u32 (*vififo_level)(struct amvdec_session *sess);
};

/**
 * struct amvdec_codec_ops - codec operations
 *
 * @start: mandatory call when the codec needs to initialize
 * @stop: mandatory call when the codec needs to stop
 * @load_extended_firmware: optional call to load additional firmware bits
 * @num_pending_bufs: optional call to get the number of dst buffers on hold
 * @can_recycle: optional call to know if the codec is ready to recycle
 *		 a dst buffer
 * @recycle: optional call to tell the codec to recycle a dst buffer. Must go
 *	     in pair with @can_recycle
 * @drain: optional call if the codec has a custom way of draining
 * @resume: optional call to resume after a resolution change
 * @can_run: optional call to test if a multi-instance session can run now
 * @run: optional call to program and start one AU on hardware
 * @timeout: optional call on multi-instance run timeout to request DPB resync
 * @eos_sequence: optional call to get an end sequence to send to esparser
 *		  for flush. Mutually exclusive with @drain.
 * @isr: mandatory call when the ISR triggers
 * @threaded_isr: mandatory call for the threaded ISR
 */
struct amvdec_codec_ops {
	int (*start)(struct amvdec_session *sess);
	int (*stop)(struct amvdec_session *sess);
	int (*load_extended_firmware)(struct amvdec_session *sess,
				      const u8 *data, u32 len);
	u32 (*num_pending_bufs)(struct amvdec_session *sess);
	int (*can_recycle)(struct amvdec_core *core);
	void (*recycle)(struct amvdec_core *core, u32 buf_idx);
	void (*drain)(struct amvdec_session *sess);
	void (*resume)(struct amvdec_session *sess);
	bool (*can_run)(struct amvdec_session *sess);
	int (*run)(struct amvdec_session *sess);
	void (*timeout)(struct amvdec_session *sess);
	const u8 * (*eos_sequence)(u32 *len);
	irqreturn_t (*isr)(struct amvdec_session *sess);
	irqreturn_t (*threaded_isr)(struct amvdec_session *sess);
};

/**
 * struct amvdec_format - describes one of the OUTPUT (src) format supported
 *
 * @pixfmt: V4L2 pixel format
 * @min_buffers: minimum amount of CAPTURE (dst) buffers
 * @max_buffers: maximum amount of CAPTURE (dst) buffers
 * @max_width: maximum picture width supported
 * @max_height: maximum picture height supported
 * @flags: enum flags associated with this pixfmt
 * @vdec_ops: the VDEC operations that support this format
 * @codec_ops: the codec operations that support this format
 * @firmware_path: Path to the firmware that supports this format
 * @pixfmts_cap: list of CAPTURE pixel formats available with pixfmt
 */
struct amvdec_format {
	u32 pixfmt;
	u32 min_buffers;
	u32 max_buffers;
	u32 max_width;
	u32 max_height;
	u32 flags;

	struct amvdec_ops *vdec_ops;
	struct amvdec_codec_ops *codec_ops;

	char *firmware_path;
	u32 pixfmts_cap[4];
};

enum amvdec_status {
	STATUS_STOPPED,
	STATUS_INIT,
	STATUS_RUNNING,
	STATUS_NEEDS_RESUME,
};

/**
 * struct amvdec_session - decoding session parameters
 *
 * @core: reference to the vdec core struct
 * @fh: v4l2 file handle
 * @m2m_dev: v4l2 m2m device
 * @m2m_ctx: v4l2 m2m context
 * @ctrl_handler: V4L2 control handler
 * @ctrl_min_buf_capture: V4L2 control V4L2_CID_MIN_BUFFERS_FOR_CAPTURE
 * @lock: cap & out queues lock
 * @fmt_out: vdec pixel format for the OUTPUT queue
 * @pixfmt_cap: V4L2 pixel format for the CAPTURE queue
 * @src_buffer_size: size in bytes of the OUTPUT buffers' only plane
 * @width: current picture width
 * @height: current picture height
 * @compose: visible picture crop rectangle
 * @colorspace: current colorspace
 * @bitdepth: current bitstream bit depth
 * @ycbcr_enc: current ycbcr_enc
 * @quantization: current quantization
 * @xfer_func: current transfer function
 * @pixelaspect: Pixel Aspect Ratio reported by the decoder
 * @esparser_queued_bufs: number of buffers currently queued into ESPARSER
 * @esparser_queue_work: work struct for the ESPARSER to process src buffers
 * @streamon_cap: stream on flag for capture queue
 * @streamon_out: stream on flag for output queue
 * @sequence_cap: capture sequence counter
 * @sequence_out: output sequence counter
 * @should_stop: flag set if userspace signaled EOS via command
 *		 or empty buffer
 * @keyframe_found: flag set once a keyframe has been parsed
 * @num_dst_bufs: number of destination buffers
 * @changed_format: the format changed
 * @canvas_alloc: array of all the canvas IDs allocated
 * @canvas_num: number of canvas IDs allocated
 * @vififo_vaddr: virtual address for the VIFIFO
 * @vififo_paddr: physical address for the VIFIFO
 * @vififo_size: size of the VIFIFO dma alloc
 * @bufs_recycle: list of buffers that need to be recycled
 * @bufs_recycle_lock: lock for the bufs_recycle list
 * @recycle_thread: task struct for the recycling thread
 * @timestamps: chronological list of src timestamps
 * @ts_spinlock: spinlock for the timestamps list
 * @last_irq_jiffies: tracks last time the vdec triggered an IRQ
 * @last_offset: tracks last offset of vififo
 * @wrap_count: number of times the vififo wrapped around
 * @fw_idx_to_vb2_idx: firmware buffer index to vb2 buffer index
 * @sched_node: node in core->active_sessions for multi-instance scheduling
 * @multi_instance: true if session uses time-sliced frame-based decoding
 * @in_sched_list: true while linked on core->active_sessions
 * @stopping: true once stop_streaming has quiesced this session
 * @cur_src_buf: OUTPUT buffer currently executing on hardware
 * @held_src_buf: OUTPUT buffer held for replay after resume or backpressure
 * @dst_qbuf_seq: sequence counter incremented when a CAPTURE buffer is queued
 * @eos_sent: true once V4L2_EVENT_EOS has been queued for this stream
 * @need_last_buf: true when EOS occurred with no CAPTURE buffer ready for LAST
 * @is_internal_el: true for an internal Dolby Vision FEL enhancement-layer session
 * @el_sess: companion internal EL session owned by this base-layer session
 * @bl_sess: parent base-layer session for an internal EL session
 * @el_inflight: queued/in-flight AUs pending completion on an internal EL session
 * @status: current decoding status
 * @priv: codec private data
 */
struct amvdec_session {
	struct amvdec_core *core;

	struct v4l2_fh fh;
	struct v4l2_m2m_dev *m2m_dev;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *ctrl_min_buf_capture;
	struct mutex lock;

	const struct amvdec_format *fmt_out;
	u32 pixfmt_cap;
	u32 src_buffer_size;

	u32 width;
	u32 height;
	struct v4l2_rect compose;
	u32 colorspace;
	u32 bitdepth;
	u8 ycbcr_enc;
	u8 quantization;
	u8 xfer_func;

	struct v4l2_fract pixelaspect;

	atomic_t esparser_queued_bufs;
	struct work_struct esparser_queue_work;

	unsigned int streamon_cap, streamon_out;
	unsigned int sequence_cap, sequence_out;
	unsigned int should_stop;
	unsigned int keyframe_found;
	unsigned int num_dst_bufs;
	unsigned int changed_format;

	u8 canvas_alloc[MAX_CANVAS];
	u32 canvas_num;

	void *vififo_vaddr;
	dma_addr_t vififo_paddr;
	u32 vififo_size;

	struct list_head bufs_recycle;
	struct mutex bufs_recycle_lock; /* bufs_recycle list lock */
	struct task_struct *recycle_thread;

	struct list_head timestamps;
	spinlock_t ts_spinlock; /* timestamp list lock */

	u64 last_irq_jiffies;
	u32 last_offset;
	u32 wrap_count;
	u32 fw_idx_to_vb2_idx[32];

	struct list_head sched_node;
	bool multi_instance;
	bool in_sched_list;
	bool stopping;
	struct vb2_v4l2_buffer *cur_src_buf;
	struct vb2_v4l2_buffer *held_src_buf;
	atomic_t dst_qbuf_seq;
	bool eos_sent;
	bool need_last_buf;
	bool is_internal_el;
	struct amvdec_session *el_sess;
	struct amvdec_session *bl_sess;
	atomic_t el_inflight;

	enum amvdec_status status;
	void *priv;
};

static inline struct amvdec_session *file_to_amvdec_session(struct file *filp)
{
	return container_of(file_to_v4l2_fh(filp), struct amvdec_session, fh);
}

static inline bool amvdec_pixfmt_is_amfbc(u32 pixfmt)
{
	return pixfmt == V4L2_PIX_FMT_AM21C || pixfmt == V4L2_PIX_FMT_AM21C10;
}

static inline bool amvdec_pixfmt_matches_bitdepth(u32 pixfmt, u32 bitdepth)
{
	if (!bitdepth)
		return true;

	switch (pixfmt) {
	case V4L2_PIX_FMT_AM21C10:
		return bitdepth == 10;
	case V4L2_PIX_FMT_AM21C:
		return bitdepth == 8;
	default:
		return true;
	}
}

static inline bool amvdec_el_is_pending(struct amvdec_session *sess)
{
	struct amvdec_session *el = READ_ONCE(sess->el_sess);

	if (!el || READ_ONCE(el->status) == STATUS_STOPPED)
		return false;

	return atomic_read(&el->el_inflight) > 0;
}

u32 amvdec_get_output_size(struct amvdec_session *sess);
void amvdec_multi_run_done(struct amvdec_session *sess);
struct amvdec_session *
amvdec_multi_create_internal(struct amvdec_session *bl_sess);
void amvdec_multi_destroy_internal(struct amvdec_session *el_sess);

#endif
