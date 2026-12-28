/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6797 video decoder (VDEC), V4L2 stateless prototype.
 */

#ifndef _MT6797_VDEC_H
#define _MT6797_VDEC_H

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/v4l2-vp9.h>
#include <media/videobuf2-v4l2.h>

#define MVDEC_NAME		"mt6797-vdec"

/* Physical layout of the VDEC register window. */
#define MVDEC_WIN_BASE		0x16000000
#define MVDEC_WIN_SIZE		0x29000
#define MVDEC_LARB1_BASE	0x16010000
#define MVDEC_LARB_MMU_EN	0xfc0

/* Offsets of the register blocks inside the window. */
#define MVDEC_GCON		0x00000
#define MVDEC_MISC		0x20000
#define MVDEC_VLD		0x21000
#define MVDEC_VLD_TOP		0x21800
#define MVDEC_MC		0x22000
#define MVDEC_AVC_VLD		0x23000
#define MVDEC_MV		0x24000
#define MVDEC_PP		0x25000
#define MVDEC_VLD2		0x27800
#define MVDEC_HEVC_VLD		0x28000
#define MVDEC_VP9_VLD		0x28400

#define MVDEC_MISC_IRQ_CFG	0xa4

#define MVDEC_MAX_WIDTH		1920
#define MVDEC_MAX_HEIGHT	1088
#define MVDEC_MIN_SIZE		64
#define MVDEC_MAX_RATE		338000000UL
/* A 1080p picture takes about 7 ms; a stuck one is reset at once. */
#define MVDEC_TIMEOUT_MS	100
#define MVDEC_MAX_SLICES	64

struct mvdec_dev {
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct device *dev;
	void __iomem *base;
	void __iomem *larb;
	struct clk *vdec_clk;
	struct clk *larb_clk;
	int irq;
	struct mutex lock;		/* serialises ioctls */
	struct delayed_work watchdog;
	struct mvdec_ctx *running;	/* context of the job in hardware */
};

extern bool mvdec_vp9_on;

struct mvdec_hevc_run {
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_slice_params *slices;
	unsigned int num_slices;
	const struct v4l2_ctrl_hevc_decode_params *decode;
	const struct v4l2_ctrl_hevc_scaling_matrix *scaling;
};

struct mvdec_h264_run {
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling;
	const struct v4l2_ctrl_h264_decode_params *decode;
};

struct mvdec_vp9_run {
	const struct v4l2_ctrl_vp9_frame *frame;
};

/* Per-context working buffers a codec may need (mvdec_alloc_aux()). */
#define MVDEC_AUX_BUFS		5

struct mvdec_aux_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

/* H.264 state kept across pictures (mt6797-vdec-h264.c). */
struct mvdec_h264_state {
	u32 reserved;
};

/* Per capture buffer: the collocated MV buffer the decoder needs. */
struct mvdec_mv_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

/*
 * Hardware picture slots: up to 16 references and the current picture. The
 * vendor DPB never holds more pictures, so higher slot ids are untested.
 */
#define MVDEC_SLOTS		17

/* HEVC state kept across pictures (mt6797-vdec-hevc.c). */
struct mvdec_hevc_state {
	u32 last_rps_count;		/* size of the last explicit slice RPS */
	u64 held;			/* capture buffers holding a picture */
	s32 poc[VIDEO_MAX_FRAME];	/* POC last decoded into each buffer */
};

/* VP9 symbol counts whose rows the decoder pads (mt6797-vdec-vp9.c). */
struct mvdec_vp9_counts {
	u32 skip[3][2];
	u32 y_mode[4][10];
	u32 filter[4][3];
	u32 sign[2][2];
	u32 classes[2][11];
	u32 class0[2][2];
	u32 bits[2][10][2];
	u32 class0_fp[2][2][4];
	u32 fp[2][4];
	u32 class0_hp[2][2];
	u32 hp[2][2];
};

/* VP9 state kept across frames (mt6797-vdec-vp9.c). */
struct mvdec_vp9_state {
	struct v4l2_vp9_frame_context ctx[V4L2_VP9_NUM_FRAME_CTX];
	struct v4l2_vp9_frame_symbol_counts counts;
	struct mvdec_vp9_counts copies;
	u16 buf_w[VIDEO_MAX_FRAME];	/* size last decoded into each buffer */
	u16 buf_h[VIDEO_MAX_FRAME];
	/* the frame in the decoder */
	u32 flags;
	u16 w, h;
	u8 fctx, tx_mode, ref_mode, interp;
	/* the frame before it */
	u16 last_w, last_h;
	bool last_show, last_inter;
	/* compound references, kept while frames use single references */
	u8 comp_fixed, comp_var[2];
};

struct mvdec_ctx {
	struct v4l2_fh fh;
	struct mvdec_dev *dev;
	struct v4l2_ctrl_handler hdl;
	struct mutex vb_mutex;		/* vb2 queue lock */
	struct v4l2_pix_format_mplane src_fmt;
	struct v4l2_pix_format_mplane dst_fmt;
	struct mvdec_mv_buf mv[VIDEO_MAX_FRAME];
	u8 slot[VIDEO_MAX_FRAME];	/* hardware slot + 1 per buffer, 0: none */
	struct mvdec_hevc_state hevc;
	struct mvdec_h264_state h264;
	struct mvdec_vp9_state vp9;
	struct mvdec_aux_buf aux[MVDEC_AUX_BUFS];
};

static inline struct mvdec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct mvdec_ctx, fh);
}

/*
 * Map the capture buffers in @bufs (a mask of vb2 indices: the current
 * picture and its references) to hardware slots. A buffer keeps its slot
 * while it stays in the set and loses it when it leaves. A buffer without a
 * slot takes its own index when that is free, so up to MVDEC_SLOTS buffers
 * map one to one, and otherwise the lowest free slot.
 */
static inline int mvdec_map_slots(struct mvdec_ctx *ctx, u64 bufs)
{
	unsigned int i, s;
	u32 used = 0;

	for (i = 0; i < VIDEO_MAX_FRAME; i++) {
		if (!(bufs & BIT_ULL(i)))
			ctx->slot[i] = 0;
		else if (ctx->slot[i])
			used |= BIT(ctx->slot[i] - 1);
	}
	for (i = 0; i < VIDEO_MAX_FRAME; i++) {
		if (!(bufs & BIT_ULL(i)) || ctx->slot[i])
			continue;
		s = i < MVDEC_SLOTS && !(used & BIT(i)) ? i : ffz(used);
		if (s >= MVDEC_SLOTS)
			return -EINVAL;
		used |= BIT(s);
		ctx->slot[i] = s + 1;
	}
	return 0;
}

static inline u32 mvdec_read(struct mvdec_dev *vdev, u32 off)
{
	return readl(vdev->base + off);
}

static inline void mvdec_write(struct mvdec_dev *vdev, u32 off, u32 val)
{
	writel(val, vdev->base + off);
}

/* mt6797-vdec-hevc.c */
size_t mvdec_hevc_mv_size(unsigned int width, unsigned int height);
int mvdec_hevc_run(struct mvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		   struct vb2_v4l2_buffer *dst, const struct mvdec_hevc_run *run);

/* mt6797-vdec-core.c */
int mvdec_alloc_aux(struct mvdec_ctx *ctx, unsigned int idx, size_t size);

/* mt6797-vdec-h264.c */
size_t mvdec_h264_mv_size(unsigned int width, unsigned int height);
int mvdec_h264_start(struct mvdec_ctx *ctx);
int mvdec_h264_run(struct mvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		   struct vb2_v4l2_buffer *dst, const struct mvdec_h264_run *run);

/* mt6797-vdec-vp9.c */
int mvdec_vp9_start(struct mvdec_ctx *ctx);
int mvdec_vp9_run(struct mvdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		  struct vb2_v4l2_buffer *dst, const struct mvdec_vp9_run *run);
enum vb2_buffer_state mvdec_vp9_done(struct mvdec_ctx *ctx);

#endif /* _MT6797_VDEC_H */
