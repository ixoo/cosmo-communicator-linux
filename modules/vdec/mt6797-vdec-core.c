// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6797 video decoder (VDEC), V4L2 stateless prototype.
 *
 * The VDEC has no firmware: the CPU programs its registers for every
 * picture. This driver exposes it as a stateless memory-to-memory decoder
 * (HEVC or H.264 slices or VP9 frames in, MM21 frames out). Without an IOMMU,
 * as on the MT6797, the decoder uses physical addresses, so LARB1's per-port
 * MMU enable is cleared after every power-up and buffers are allocated below
 * 4 GiB. With one, as on the MT6771, the IOMMU and SMI drivers look after
 * LARB1 and its clock.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mt6797-vdec.h"

/* ---- formats ---------------------------------------------------------- */

static bool mvdec_is_h264(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_H264_SLICE;
}

/*
 * MT6771: the VP9 block's registers answer, but it never starts, whatever its
 * clock switches say. The vendor's Android decodes VP9 in software there.
 */
bool mvdec_vp9_on;
module_param_named(vp9, mvdec_vp9_on, bool, 0444);
MODULE_PARM_DESC(vp9, "Offer VP9, which doesn't work on MT6771 (default off)");

static bool mvdec_is_vp9(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_VP9_FRAME;
}

/*
 * HEVC frames are padded to 64x64 CTBs, VP9 frames to 64x64 superblocks and
 * H.264 frames to 16x32 tiles.
 */
static void mvdec_fill_dst(struct v4l2_pix_format_mplane *pix, u32 codec)
{
	unsigned int w, h;

	if (mvdec_is_h264(codec)) {
		w = ALIGN(pix->width, 16);
		h = ALIGN(pix->height, 32);
	} else {
		w = ALIGN(pix->width, 64);
		h = ALIGN(pix->height, 64);
	}

	pix->pixelformat = V4L2_PIX_FMT_MM21;
	pix->num_planes = 2;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->plane_fmt[0].bytesperline = w;
	pix->plane_fmt[0].sizeimage = w * h;
	pix->plane_fmt[1].bytesperline = w;
	pix->plane_fmt[1].sizeimage = w * h / 2;
}

static void mvdec_clamp(struct v4l2_pix_format_mplane *pix)
{
	pix->width = clamp(pix->width, MVDEC_MIN_SIZE, MVDEC_MAX_WIDTH);
	pix->height = clamp(pix->height, MVDEC_MIN_SIZE, MVDEC_MAX_HEIGHT);
}

static void mvdec_fill_src(struct v4l2_pix_format_mplane *pix)
{
	mvdec_clamp(pix);
	if (!mvdec_is_h264(pix->pixelformat) &&
	    !(mvdec_vp9_on && mvdec_is_vp9(pix->pixelformat)))
		pix->pixelformat = V4L2_PIX_FMT_HEVC_SLICE;
	pix->num_planes = 1;
	pix->field = V4L2_FIELD_NONE;
	pix->plane_fmt[0].bytesperline = 0;
	if (pix->plane_fmt[0].sizeimage < SZ_64K)
		pix->plane_fmt[0].sizeimage = max_t(u32, SZ_1M,
						    pix->width * pix->height);
}

static int mvdec_querycap(struct file *file, void *priv,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, MVDEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6797 VDEC", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" MVDEC_NAME, sizeof(cap->bus_info));
	return 0;
}

static int mvdec_enum_fmt_out(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	static const u32 fmts[] = {
		V4L2_PIX_FMT_HEVC_SLICE, V4L2_PIX_FMT_H264_SLICE,
		V4L2_PIX_FMT_VP9_FRAME,
	};

	if (f->index >= ARRAY_SIZE(fmts) - !mvdec_vp9_on)
		return -EINVAL;
	f->pixelformat = fmts[f->index];
	return 0;
}

static int mvdec_enum_fmt_cap(struct file *file, void *priv,
			      struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_MM21;
	return 0;
}

static int mvdec_enum_framesizes(struct file *file, void *priv,
				 struct v4l2_frmsizeenum *fs)
{
	if (fs->index || (fs->pixel_format != V4L2_PIX_FMT_HEVC_SLICE &&
			  fs->pixel_format != V4L2_PIX_FMT_H264_SLICE &&
			  !(mvdec_vp9_on && mvdec_is_vp9(fs->pixel_format))))
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = MVDEC_MIN_SIZE;
	fs->stepwise.max_width = MVDEC_MAX_WIDTH;
	fs->stepwise.step_width = 16;
	fs->stepwise.min_height = MVDEC_MIN_SIZE;
	fs->stepwise.max_height = MVDEC_MAX_HEIGHT;
	fs->stepwise.step_height = 16;
	return 0;
}

static int mvdec_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = fh_to_ctx(file_to_v4l2_fh(file))->src_fmt;
	return 0;
}

static int mvdec_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = fh_to_ctx(file_to_v4l2_fh(file))->dst_fmt;
	return 0;
}

static int mvdec_try_fmt_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	mvdec_fill_src(&f->fmt.pix_mp);
	return 0;
}

static int mvdec_try_fmt_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct mvdec_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	/* The capture size follows the coded size of the output queue. */
	pix->width = ctx->src_fmt.width;
	pix->height = ctx->src_fmt.height;
	mvdec_fill_dst(pix, ctx->src_fmt.pixelformat);
	return 0;
}

static int mvdec_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mvdec_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;
	mvdec_fill_src(&f->fmt.pix_mp);
	ctx->src_fmt = f->fmt.pix_mp;
	ctx->dst_fmt.width = ctx->src_fmt.width;
	ctx->dst_fmt.height = ctx->src_fmt.height;
	mvdec_fill_dst(&ctx->dst_fmt, ctx->src_fmt.pixelformat);
	return 0;
}

static int mvdec_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mvdec_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;
	mvdec_try_fmt_cap(file, priv, f);
	ctx->dst_fmt = f->fmt.pix_mp;
	return 0;
}

static const struct v4l2_ioctl_ops mvdec_ioctl_ops = {
	.vidioc_querycap		= mvdec_querycap,
	.vidioc_enum_framesizes		= mvdec_enum_framesizes,
	.vidioc_enum_fmt_vid_cap	= mvdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap_mplane	= mvdec_g_fmt_cap,
	.vidioc_try_fmt_vid_cap_mplane	= mvdec_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane	= mvdec_s_fmt_cap,
	.vidioc_enum_fmt_vid_out	= mvdec_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane	= mvdec_g_fmt_out,
	.vidioc_try_fmt_vid_out_mplane	= mvdec_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane	= mvdec_s_fmt_out,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd		= v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd		= v4l2_m2m_ioctl_stateless_try_decoder_cmd,

	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ---- controls --------------------------------------------------------- */

static const struct v4l2_ctrl_config mvdec_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_HEVC_SPS },
	{ .id = V4L2_CID_STATELESS_HEVC_PPS },
	{ .id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
	  .dims = { MVDEC_MAX_SLICES } },
	{ .id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS },
	{ .id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
	  .min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	  .max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	  .def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED },
	{ .id = V4L2_CID_STATELESS_HEVC_START_CODE,
	  .min = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
	  .max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
	  .def = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B },
	{ .id = V4L2_CID_STATELESS_H264_SPS },
	{ .id = V4L2_CID_STATELESS_H264_PPS },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS },
	{ .id = V4L2_CID_STATELESS_H264_DECODE_MODE,
	  .min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	  .max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	  .def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED },
	{ .id = V4L2_CID_STATELESS_H264_START_CODE,
	  .min = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	  .max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	  .def = V4L2_STATELESS_H264_START_CODE_ANNEX_B },
	{ .id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
	  .min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
	  .max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
	  .menu_skip_mask = BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
	  .def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN },
	{ .id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
	  .min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	  .max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	  .def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN },
	{ .id = V4L2_CID_STATELESS_VP9_FRAME },
	{ .id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
	  .min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	  .max = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	  .def = V4L2_MPEG_VIDEO_VP9_PROFILE_0 },
};

static int mvdec_init_ctrls(struct mvdec_ctx *ctx)
{
	unsigned int i;

	v4l2_ctrl_handler_init(&ctx->hdl, ARRAY_SIZE(mvdec_ctrls));
	for (i = 0; i < ARRAY_SIZE(mvdec_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->hdl, &mvdec_ctrls[i], NULL);
	if (ctx->hdl.error) {
		int ret = ctx->hdl.error;

		v4l2_ctrl_handler_free(&ctx->hdl);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;
	return v4l2_ctrl_handler_setup(&ctx->hdl);
}

static const void *mvdec_ctrl(struct mvdec_ctx *ctx, u32 id, unsigned int *elems)
{
	struct v4l2_ctrl *c = v4l2_ctrl_find(&ctx->hdl, id);

	if (!c)
		return NULL;
	if (elems)
		*elems = c->elems;
	return c->p_cur.p;
}

/* ---- queues ----------------------------------------------------------- */

static int mvdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			     unsigned int *num_planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		&ctx->src_fmt : &ctx->dst_fmt;
	unsigned int i;

	if (*num_planes) {
		if (*num_planes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < pix->num_planes; i++)
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}
	*num_planes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;
	return 0;
}

static int mvdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix = V4L2_TYPE_IS_OUTPUT(vb->type) ?
		&ctx->src_fmt : &ctx->dst_fmt;
	unsigned int i;

	for (i = 0; i < pix->num_planes; i++) {
		if (vb2_plane_size(vb, i) < pix->plane_fmt[i].sizeimage)
			return -EINVAL;
		if (!V4L2_TYPE_IS_OUTPUT(vb->type))
			vb2_set_plane_payload(vb, i, pix->plane_fmt[i].sizeimage);
	}
	return 0;
}

static int mvdec_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

/* VP9 keeps its single collocated-MV buffer in its working buffers. */
static size_t mvdec_mv_size(struct mvdec_ctx *ctx)
{
	u32 codec = ctx->src_fmt.pixelformat;

	if (mvdec_is_vp9(codec))
		return 0;
	if (mvdec_is_h264(codec))
		return mvdec_h264_mv_size(ctx->dst_fmt.width, ctx->dst_fmt.height);
	return mvdec_hevc_mv_size(ctx->dst_fmt.width, ctx->dst_fmt.height);
}

/* Each capture buffer gets its collocated-MV buffer, whenever it is created. */
static int mvdec_buf_init(struct vb2_buffer *vb)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mvdec_mv_buf *mv;
	size_t size;

	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return 0;
	if (vb->index >= VIDEO_MAX_FRAME)
		return -EINVAL;
	size = mvdec_mv_size(ctx);
	if (!size)
		return 0;
	mv = &ctx->mv[vb->index];
	mv->cpu = dma_alloc_coherent(ctx->dev->dev, size, &mv->dma, GFP_KERNEL);
	if (!mv->cpu)
		return -ENOMEM;
	mv->size = size;
	return 0;
}

static void mvdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mvdec_mv_buf *mv;

	if (V4L2_TYPE_IS_OUTPUT(vb->type) || vb->index >= VIDEO_MAX_FRAME)
		return;
	mv = &ctx->mv[vb->index];
	if (!mv->cpu)
		return;
	dma_free_coherent(ctx->dev->dev, mv->size, mv->cpu, mv->dma);
	mv->cpu = NULL;
}

static void mvdec_buf_queue(struct vb2_buffer *vb)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void mvdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->hdl);
}

int mvdec_alloc_aux(struct mvdec_ctx *ctx, unsigned int idx, size_t size)
{
	struct mvdec_aux_buf *b;

	if (idx >= MVDEC_AUX_BUFS || ctx->aux[idx].cpu)
		return -EINVAL;
	b = &ctx->aux[idx];
	b->size = PAGE_ALIGN(size);
	b->cpu = dma_alloc_coherent(ctx->dev->dev, b->size, &b->dma, GFP_KERNEL);
	return b->cpu ? 0 : -ENOMEM;
}

static void mvdec_free_aux(struct mvdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < MVDEC_AUX_BUFS; i++) {
		if (!ctx->aux[i].cpu)
			continue;
		dma_free_coherent(ctx->dev->dev, ctx->aux[i].size, ctx->aux[i].cpu,
				  ctx->aux[i].dma);
		ctx->aux[i].cpu = NULL;
	}
}

static int mvdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		return 0;

	memset(&ctx->hevc, 0, sizeof(ctx->hevc));
	memset(&ctx->h264, 0, sizeof(ctx->h264));
	memset(&ctx->vp9, 0, sizeof(ctx->vp9));
	memset(ctx->slot, 0, sizeof(ctx->slot));
	/* Each stream starts with zeroed collocated-MV buffers. */
	for (i = 0; i < VIDEO_MAX_FRAME; i++)
		if (ctx->mv[i].cpu)
			memset(ctx->mv[i].cpu, 0, ctx->mv[i].size);
	if (mvdec_is_h264(ctx->src_fmt.pixelformat) ||
	    mvdec_is_vp9(ctx->src_fmt.pixelformat)) {
		int ret = mvdec_is_vp9(ctx->src_fmt.pixelformat) ?
			  mvdec_vp9_start(ctx) : mvdec_h264_start(ctx);

		if (ret) {
			mvdec_free_aux(ctx);
			return ret;
		}
	}
	return 0;
}

static void mvdec_stop_streaming(struct vb2_queue *vq)
{
	struct mvdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->hdl);
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
	if (!V4L2_TYPE_IS_OUTPUT(vq->type))
		mvdec_free_aux(ctx);
}

static const struct vb2_ops mvdec_qops = {
	.queue_setup		= mvdec_queue_setup,
	.buf_init		= mvdec_buf_init,
	.buf_cleanup		= mvdec_buf_cleanup,
	.buf_prepare		= mvdec_buf_prepare,
	.buf_out_validate	= mvdec_buf_out_validate,
	.buf_queue		= mvdec_buf_queue,
	.buf_request_complete	= mvdec_buf_request_complete,
	.start_streaming	= mvdec_start_streaming,
	.stop_streaming		= mvdec_stop_streaming,
};

static int mvdec_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq)
{
	struct mvdec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mvdec_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vb_mutex;
	src_vq->dev = ctx->dev->dev;
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	/*
	 * Userspace that reads decoded frames with the CPU (a software
	 * detiler) can ask for cached buffers; vb2 then syncs them at QBUF
	 * and DQBUF.
	 */
	dst_vq->allow_cache_hints = 1;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mvdec_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vb_mutex;
	dst_vq->dev = ctx->dev->dev;
	return vb2_queue_init(dst_vq);
}

/* ---- running a job ---------------------------------------------------- */

/*
 * Finish the running job. After a timeout the engine can stay wedged (an
 * H.264 decode of a corrupt picture never finishes again in the same
 * session), and with autosuspend a client queueing its next job keeps the
 * domain powered. Power the domain down at once instead, so the next job
 * starts from a decoder reset by the power cycle.
 */
static void mvdec_job_done(struct mvdec_dev *vdev, enum vb2_buffer_state state,
			   bool reset)
{
	struct mvdec_ctx *ctx = vdev->running;

	if (!ctx)
		return;
	vdev->running = NULL;
	clk_disable_unprepare(vdev->larb_clk);
	clk_disable_unprepare(vdev->vdec_clk);
	if (reset)
		pm_runtime_put_sync_suspend(vdev->dev);
	else
		pm_runtime_put_autosuspend(vdev->dev);
	v4l2_m2m_buf_done_and_job_finish(vdev->m2m_dev, ctx->fh.m2m_ctx, state);
}

static void mvdec_device_run(void *priv)
{
	struct mvdec_ctx *ctx = priv;
	struct mvdec_dev *vdev = ctx->dev;
	struct vb2_v4l2_buffer *src, *dst;
	bool h264 = mvdec_is_h264(ctx->src_fmt.pixelformat);
	bool vp9 = mvdec_is_vp9(ctx->src_fmt.pixelformat);
	struct mvdec_hevc_run run = {};
	struct mvdec_h264_run run264 = {};
	struct mvdec_vp9_run run_vp9 = {};
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	v4l2_ctrl_request_setup(src->vb2_buf.req_obj.req, &ctx->hdl);

	if (vp9) {
		run_vp9.frame = mvdec_ctrl(ctx, V4L2_CID_STATELESS_VP9_FRAME, NULL);
	} else if (h264) {
		run264.sps = mvdec_ctrl(ctx, V4L2_CID_STATELESS_H264_SPS, NULL);
		run264.pps = mvdec_ctrl(ctx, V4L2_CID_STATELESS_H264_PPS, NULL);
		run264.scaling = mvdec_ctrl(ctx,
					    V4L2_CID_STATELESS_H264_SCALING_MATRIX,
					    NULL);
		run264.decode = mvdec_ctrl(ctx,
					   V4L2_CID_STATELESS_H264_DECODE_PARAMS,
					   NULL);
	} else {
		run.sps = mvdec_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SPS, NULL);
		run.pps = mvdec_ctrl(ctx, V4L2_CID_STATELESS_HEVC_PPS, NULL);
		run.slices = mvdec_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
					&run.num_slices);
		run.decode = mvdec_ctrl(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
					NULL);
		run.scaling = mvdec_ctrl(ctx,
					 V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
					 NULL);
	}
	v4l2_m2m_buf_copy_metadata(src, dst);

	ret = pm_runtime_resume_and_get(vdev->dev);
	if (ret)
		goto err_request;
	ret = clk_prepare_enable(vdev->vdec_clk);
	if (ret)
		goto err_pm;
	ret = clk_prepare_enable(vdev->larb_clk);
	if (ret)
		goto err_vdec;
	/* Without an IOMMU: the domain power-up resets LARB1 to translated ports. */
	if (vdev->larb)
		writel(0, vdev->larb + MVDEC_LARB_MMU_EN);

	vdev->running = ctx;
	if (vp9)
		ret = mvdec_vp9_run(ctx, src, dst, &run_vp9);
	else if (h264)
		ret = mvdec_h264_run(ctx, src, dst, &run264);
	else
		ret = mvdec_hevc_run(ctx, src, dst, &run);
	v4l2_ctrl_request_complete(src->vb2_buf.req_obj.req, &ctx->hdl);
	if (ret) {
		dev_dbg(vdev->dev, "decode not started: %d\n", ret);
		mvdec_job_done(vdev, VB2_BUF_STATE_ERROR, false);
		return;
	}
	schedule_delayed_work(&vdev->watchdog,
			      msecs_to_jiffies(MVDEC_TIMEOUT_MS));
	return;

err_vdec:
	clk_disable_unprepare(vdev->vdec_clk);
err_pm:
	pm_runtime_put_autosuspend(vdev->dev);
err_request:
	v4l2_ctrl_request_complete(src->vb2_buf.req_obj.req, &ctx->hdl);
	v4l2_m2m_buf_done_and_job_finish(vdev->m2m_dev, ctx->fh.m2m_ctx,
					 VB2_BUF_STATE_ERROR);
}

static irqreturn_t mvdec_irq(int irq, void *data)
{
	struct mvdec_dev *vdev = data;
	u32 cfg = MVDEC_MISC + MVDEC_MISC_IRQ_CFG;

	/* The CPU clears the decoder interrupt through MISC+0xA4. */
	mvdec_write(vdev, cfg, mvdec_read(vdev, cfg) | 0x11);
	mvdec_write(vdev, cfg, mvdec_read(vdev, cfg) & ~0x10);
	return vdev->running ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static irqreturn_t mvdec_irq_thread(int irq, void *data)
{
	struct mvdec_dev *vdev = data;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;

	if (!cancel_delayed_work(&vdev->watchdog))
		return IRQ_HANDLED;
	/* VP9 reads its probabilities and counts back before completion. */
	if (vdev->running && mvdec_is_vp9(vdev->running->src_fmt.pixelformat))
		state = mvdec_vp9_done(vdev->running);
	mvdec_job_done(vdev, state, false);
	return IRQ_HANDLED;
}

static void mvdec_watchdog(struct work_struct *work)
{
	struct mvdec_dev *vdev = container_of(to_delayed_work(work),
					      struct mvdec_dev, watchdog);

	dev_err_ratelimited(vdev->dev, "decode timed out\n");
	mvdec_job_done(vdev, VB2_BUF_STATE_ERROR, true);
}

static const struct v4l2_m2m_ops mvdec_m2m_ops = {
	.device_run	= mvdec_device_run,
};

/* ---- file operations -------------------------------------------------- */

static int mvdec_open(struct file *file)
{
	struct mvdec_dev *vdev = video_drvdata(file);
	struct mvdec_ctx *ctx;
	int ret;

	/* Large: the VP9 probability contexts live here. */
	ctx = kvzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	if (mutex_lock_interruptible(&vdev->lock)) {
		kvfree(ctx);
		return -ERESTARTSYS;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->dev = vdev;
	mutex_init(&ctx->vb_mutex);
	ret = mvdec_init_ctrls(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vdev->m2m_dev, ctx, mvdec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	ctx->src_fmt.width = 1920;
	ctx->src_fmt.height = 1088;
	mvdec_fill_src(&ctx->src_fmt);
	ctx->dst_fmt.width = ctx->src_fmt.width;
	ctx->dst_fmt.height = ctx->src_fmt.height;
	mvdec_fill_dst(&ctx->dst_fmt, ctx->src_fmt.pixelformat);
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&vdev->lock);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&vdev->lock);
	kvfree(ctx);
	return ret;
}

static int mvdec_release(struct file *file)
{
	struct mvdec_dev *vdev = video_drvdata(file);
	struct mvdec_ctx *ctx = fh_to_ctx(file_to_v4l2_fh(file));

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	mutex_lock(&vdev->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&vdev->lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	mvdec_free_aux(ctx);
	kvfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mvdec_fops = {
	.owner		= THIS_MODULE,
	.open		= mvdec_open,
	.release	= mvdec_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static int mvdec_request_validate(struct media_request *req)
{
	if (vb2_request_buffer_cnt(req) != 1)
		return -EINVAL;
	return vb2_request_validate(req);
}

static const struct media_device_ops mvdec_media_ops = {
	.req_validate	= mvdec_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

/* ---- probe ------------------------------------------------------------ */

static int mvdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mvdec_dev *vdev;
	unsigned long rate;
	int ret;

	vdev = devm_kzalloc(dev, sizeof(*vdev), GFP_KERNEL);
	if (!vdev)
		return -ENOMEM;
	vdev->dev = dev;
	mutex_init(&vdev->lock);
	INIT_DELAYED_WORK(&vdev->watchdog, mvdec_watchdog);

	vdev->base = devm_ioremap(dev, MVDEC_WIN_BASE, MVDEC_WIN_SIZE);
	if (!vdev->base)
		return -ENOMEM;
	vdev->vdec_clk = devm_clk_get(dev, "vdec");
	if (IS_ERR(vdev->vdec_clk))
		return PTR_ERR(vdev->vdec_clk);
	rate = clk_get_rate(vdev->vdec_clk);
	if (!device_iommu_mapped(dev)) {
		vdev->larb = devm_ioremap(dev, MVDEC_LARB1_BASE, SZ_4K);
		if (!vdev->larb)
			return -ENOMEM;
		vdev->larb_clk = devm_clk_get(dev, "larb");
		if (IS_ERR(vdev->larb_clk))
			return PTR_ERR(vdev->larb_clk);
		if (!rate || rate > MVDEC_MAX_RATE)
			return dev_err_probe(dev, -ERANGE, "vdec clock %lu Hz\n", rate);
	}
	vdev->irq = platform_get_irq(pdev, 0);
	if (vdev->irq < 0)
		return vdev->irq;
	ret = devm_request_threaded_irq(dev, vdev->irq, mvdec_irq,
					mvdec_irq_thread, 0, MVDEC_NAME, vdev);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = v4l2_device_register(dev, &vdev->v4l2_dev);
	if (ret)
		return ret;
	vdev->m2m_dev = v4l2_m2m_init(&mvdec_m2m_ops);
	if (IS_ERR(vdev->m2m_dev)) {
		ret = PTR_ERR(vdev->m2m_dev);
		goto err_v4l2;
	}

	vdev->mdev.dev = dev;
	strscpy(vdev->mdev.model, MVDEC_NAME, sizeof(vdev->mdev.model));
	strscpy(vdev->mdev.bus_info, "platform:" MVDEC_NAME,
		sizeof(vdev->mdev.bus_info));
	media_device_init(&vdev->mdev);
	vdev->mdev.ops = &mvdec_media_ops;
	vdev->v4l2_dev.mdev = &vdev->mdev;

	vdev->vfd = (struct video_device) {
		.name		= MVDEC_NAME,
		.vfl_dir	= VFL_DIR_M2M,
		.fops		= &mvdec_fops,
		.ioctl_ops	= &mvdec_ioctl_ops,
		.minor		= -1,
		.release	= video_device_release_empty,
		.lock		= &vdev->lock,
		.v4l2_dev	= &vdev->v4l2_dev,
		.device_caps	= V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
	};
	video_set_drvdata(&vdev->vfd, vdev);
	ret = video_register_device(&vdev->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;
	ret = v4l2_m2m_register_media_controller(vdev->m2m_dev, &vdev->vfd,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_vfd;
	ret = media_device_register(&vdev->mdev);
	if (ret)
		goto err_mc;

	platform_set_drvdata(pdev, vdev);
	dev_info(dev, "registered as /dev/video%d, vdec clock %lu Hz\n",
		 vdev->vfd.num, rate);
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(vdev->m2m_dev);
err_vfd:
	video_unregister_device(&vdev->vfd);
err_m2m:
	v4l2_m2m_release(vdev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vdev->v4l2_dev);
	return ret;
}

static void mvdec_remove(struct platform_device *pdev)
{
	struct mvdec_dev *vdev = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&vdev->watchdog);
	media_device_unregister(&vdev->mdev);
	v4l2_m2m_unregister_media_controller(vdev->m2m_dev);
	media_device_cleanup(&vdev->mdev);
	video_unregister_device(&vdev->vfd);
	v4l2_m2m_release(vdev->m2m_dev);
	v4l2_device_unregister(&vdev->v4l2_dev);
}

static const struct of_device_id mvdec_of_match[] = {
	{ .compatible = "mediatek,mt6797-vcodec-dec" },
	{ .compatible = "mediatek,mt6771-vcodec-dec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mvdec_of_match);

/*
 * System sleep: let the running job finish (or time out), hold back new
 * ones, and leave the device runtime-suspended so the domain can power
 * off. Resume undoes both.
 */
static int mvdec_suspend(struct device *dev)
{
	struct mvdec_dev *vdev = dev_get_drvdata(dev);

	v4l2_m2m_suspend(vdev->m2m_dev);
	return pm_runtime_force_suspend(dev);
}

static int mvdec_resume(struct device *dev)
{
	struct mvdec_dev *vdev = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	v4l2_m2m_resume(vdev->m2m_dev);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mvdec_pm_ops, mvdec_suspend, mvdec_resume);

static struct platform_driver mvdec_driver = {
	.probe	= mvdec_probe,
	.remove	= mvdec_remove,
	.driver	= {
		.name		= MVDEC_NAME,
		.of_match_table	= mvdec_of_match,
		.pm		= pm_sleep_ptr(&mvdec_pm_ops),
	},
};
module_platform_driver(mvdec_driver);

MODULE_DESCRIPTION("MediaTek MT6797 video decoder, V4L2 stateless prototype");
MODULE_LICENSE("GPL");
