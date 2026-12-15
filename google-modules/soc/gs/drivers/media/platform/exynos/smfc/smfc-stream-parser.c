// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 Samsung Electronics Co., Ltd.
 *		http://www.samsung.com
 *
 * The main source file of Samsung Exynos SMFC Driver
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/dma-buf.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <media/videobuf2-core.h>

#include "smfc.h"

struct smfc_stream {
	union {
		const u8 __user *uaddr;
		const u8 *kaddr;
	};
	size_t size;
	bool is_user;
};

static int smfc_stream_read(const struct smfc_stream *s, size_t off,
			    void *dst, size_t len)
{
	if (off > s->size || len > s->size - off)
		return -EINVAL;

	if (s->is_user) {
		if (copy_from_user(dst, s->uaddr + off, len))
			return -EFAULT;
	} else {
		memcpy(dst, s->kaddr + off, len);
	}

	return 0;
}

static bool smfc_alloc_tables(struct smfc_ctx *ctx)
{
	int i;

	if (!ctx->quantizer_tables) {
		ctx->quantizer_tables = kmalloc_obj(*ctx->quantizer_tables);
		if (!ctx->quantizer_tables)
			return false;
	}
	memset(ctx->quantizer_tables, 0, sizeof(*ctx->quantizer_tables));
	for (i = 0; i < SMFC_MAX_QTBL_COUNT; i++)
		ctx->quantizer_tables->compsel[i] = INVALID_QTBLIDX;

	if (!ctx->huffman_tables) {
		ctx->huffman_tables = kmalloc_obj(*ctx->huffman_tables);
		if (!ctx->huffman_tables)
			return false;
	}
	memset(ctx->huffman_tables, 0, sizeof(*ctx->huffman_tables));

	return true;
}

static int smfc_get_segment_length(struct smfc_ctx *ctx,
				   const struct smfc_stream *s,
				   size_t off, u8 marker, u16 *length)
{
	u8 buf[2];
	int ret;

	ret = smfc_stream_read(s, off, buf, sizeof(buf));
	if (ret) {
		dev_err(ctx->smfc->dev,
			"Failed to read length 0xFF%02X\n", marker);
		return ret;
	}

	*length = ((u16)buf[0] << 8) | buf[1];
	if (*length < 2 || *length > s->size - off) {
		dev_err(ctx->smfc->dev,
			"Invalid segment 0xFF%02X length %u\n",
			marker, *length);
		return -EINVAL;
	}

	return 0;
}

#define __get_u16(pos)				\
({						\
	__typeof__(*(pos)) *__p = (pos);	\
	u16 __v = (*__p++ << 8) & 0xFF00;	\
	__v |= *__p++ & 0xFF;			\
	pos = __p;				\
	__v;					\
})

static bool __halfbytes_larger_than(u8 val, u8 maxval)
{
		return max(val & 0xF, (val >> 4) & 0xF) > maxval;
}

unsigned int smfc_get_num_huffval(u8 *hufflen)
{
	int i;
	unsigned int num = 0;

	for (i = 0; i < SMFC_NUM_HCODE; i++)
		num += hufflen[i];

	return num;
}

static int smfc_parse_dht(struct smfc_ctx *ctx, const struct smfc_stream *s,
			  size_t *cursor)
{
	size_t pos = *cursor;
	size_t segend;
	int ret;
	u16 len;

	ret = smfc_get_segment_length(ctx, s, pos, 0xc4, &len);
	if (ret)
		return ret;

	segend = pos + len;
	pos += 2;

	/* 17 : TcTh, L1...L16 */
	while (segend - pos >= 17) {
		u8 *table;
		unsigned int num_values;
		u8 tcth;
		bool dc;

		ret = smfc_stream_read(s, pos, &tcth, 1);
		if (ret) {
			dev_err(ctx->smfc->dev, "Failed to read TcTh in DHT\n");
			return ret;
		}
		pos++;
		if (__halfbytes_larger_than(tcth, 1)) {
			dev_err(ctx->smfc->dev, "Unsupported TcTh %#x in DHT\n", tcth);
			return -EINVAL;
		}

		/* HUFFLEN */
		dc = (((tcth >> 4) & 0xF) == 0);
		table = dc ? ctx->huffman_tables->dc[tcth & 1].code
			   : ctx->huffman_tables->ac[tcth & 1].code;
		ret = smfc_stream_read(s, pos, table, SMFC_NUM_HCODE);
		if (ret) {
			dev_err(ctx->smfc->dev,
				"Failed to read HUFFLEN of %d,%d\n", tcth >> 4, tcth & 1);
			return ret;
		}
		pos += SMFC_NUM_HCODE;

		num_values = smfc_get_num_huffval(table);
		if ((dc && num_values > SMFC_NUM_DC_HVAL) ||
		    (!dc && num_values > SMFC_NUM_AC_HVAL)) {
			dev_err(ctx->smfc->dev,
				"Too many values %u in huffman table %d,%d\n",
				num_values, tcth >> 4, tcth & 1);
			return -EINVAL;
		}

		if (num_values > segend - pos) {
			dev_err(ctx->smfc->dev,
				"Truncated huffman table %d,%d\n", tcth >> 4, tcth & 1);
			return -EINVAL;
		}

		/* HUFFVAL */
		table = dc ? ctx->huffman_tables->dc[tcth & 1].value
			   : ctx->huffman_tables->ac[tcth & 1].value;
		ret = smfc_stream_read(s, pos, table, num_values);
		if (ret) {
			dev_err(ctx->smfc->dev,
				"Failed to read huffval of %d,%d\n", tcth >> 4, tcth & 1);
			return ret;
		}
		pos += num_values;
	}

	if (pos != segend) {
		dev_err(ctx->smfc->dev, "Incorrect DHT length %d\n", len);
		return -EINVAL;
	}

	*cursor = segend;

	return 0;
}

static int smfc_parse_dqt(struct smfc_ctx *ctx, const struct smfc_stream *s,
			  size_t *cursor)
{
	size_t pos = *cursor;
	size_t segend;
	int ret;
	u16 len;

	ret = smfc_get_segment_length(ctx, s, pos, 0xdb, &len);
	if (ret)
		return ret;

	segend = pos + len;
	pos += 2;

	while (pos < segend) {
		u8 pqtq;

		if (segend - pos < 1 + SMFC_MCU_SIZE) {
			dev_err(ctx->smfc->dev, "Incorrect DQT length %d\n", len);
			return -EINVAL;
		}

		ret = smfc_stream_read(s, pos, &pqtq, 1);
		if (ret) {
			dev_err(ctx->smfc->dev, "Failed to read PqTq in DQT\n");
			return ret;
		}
		pos++;
		if (pqtq >= SMFC_MAX_QTBL_COUNT) {
			/* Pq should be 0, Tq should be < 4 */
			dev_err(ctx->smfc->dev, "Invalid PqTq %02x in DQT\n", pqtq);
			return -EINVAL;
		}

		ret = smfc_stream_read(s, pos, ctx->quantizer_tables->table[pqtq],
				       SMFC_MCU_SIZE);
		if (ret) {
			dev_err(ctx->smfc->dev, "Failed to read %dth Q-Table\n", pqtq);
			return ret;
		}
		pos += SMFC_MCU_SIZE;
	}

	*cursor = segend;

	return 0;
}

#define SOF0_LENGTH 17 /* Lf+P+Y+X+Nf+Nf*Comp */
static int smfc_parse_frameheader(struct smfc_ctx *ctx,
				  const struct smfc_stream *s, size_t *cursor)
{
	u8 *pos;
	int i, ret;
	u8 sof0[SOF0_LENGTH];

	pos = sof0;

	ret = smfc_stream_read(s, *cursor, sof0, sizeof(sof0));
	if (ret) {
		dev_err(ctx->smfc->dev, "Failed to read SOF0\n");
		return ret;
	}

	if (__get_u16(pos) != SOF0_LENGTH) {
		dev_err(ctx->smfc->dev, "Unsupported data in SOF0\n");
		return -EINVAL;
	}

	if (*pos != 8) { /* bits per sample */
		dev_err(ctx->smfc->dev, "Unsupported bits per sample %d", *pos);
		return -EINVAL;
	}
	pos++;

	ctx->stream_height = __get_u16(pos);
	ctx->stream_width = __get_u16(pos);

	if ((*pos != 3) && (*pos != 1)) { /* Nf: number of components */
		dev_err(ctx->smfc->dev, "Unsupported component count %d", *pos);
		return -EINVAL;
	}

	/* ctx->num_components is not 0 if SOS appeared earlier than SOF0 */
	if (ctx->num_components != 0 && ctx->num_components != *pos) {
		dev_err(ctx->smfc->dev, "comp. count differs in Ns(%u) and Nf(%u)\n",
			ctx->num_components, *pos);
		return -EINVAL;
	}

	ctx->num_components = *pos;

	pos++;

	for (i = 0; i < ctx->num_components; i++, pos += 3) {
		u8 h = (pos[1] >> 4) & 0xF;
		u8 v = pos[1] & 0xF;

		if (pos[0] < 1 || pos[0] > SMFC_MAX_NUM_COMP ||
		    pos[2] >= SMFC_MAX_QTBL_COUNT || h > 4 || v > 4) {
			dev_err(ctx->smfc->dev, "Invalid component data in SOF0 %02x%02x%02x",
				pos[0], pos[1], pos[2]);
			return -EINVAL;
		}

		if (pos[0] == 1) { /* Luma component */
			ctx->stream_hfactor = h;
			ctx->stream_vfactor = v;
		} else if (h != 1 || v != 1) { /* Chroma component */
			dev_err(ctx->smfc->dev, "Unsupported chroma factor %dx%d\n", h, v);
			return -EINVAL;
		}

		ctx->quantizer_tables->compsel[pos[0] - 1] = pos[2];
	}

	*cursor += SOF0_LENGTH;

	return 0;
}

#define SOS_LENGTH 12 /* Ls+Ns+Ns*Comp+Ss+Se+AhAl */
static int smfc_parse_scanheader(struct smfc_ctx *ctx,
				 const struct smfc_stream *s, size_t *cursor)
{
	u8 *pos;
	int i, ret;
	u8 sos[SOS_LENGTH];

	pos = sos;

	ctx->offset_of_sos = (unsigned int)(*cursor - SMFC_JPEG_MARKER_LEN);

	ret = smfc_stream_read(s, *cursor, sos, sizeof(sos));
	if (ret) {
		dev_err(ctx->smfc->dev, "Failed to read SOS\n");
		return ret;
	}

	if (__get_u16(pos) != SOS_LENGTH) {
		dev_err(ctx->smfc->dev, "Unsupported length of SOS segment.\n");
		return -EINVAL;
	}

	if (*pos != 3 && *pos != 1) { /* Ns: number of components */
		dev_err(ctx->smfc->dev, "Unsupported component count %d", *pos);
		return -EINVAL;
	}

	/* ctx->num_components is not 0 if SOF0 appeared earlier than SOS */
	if (ctx->num_components != 0 && ctx->num_components != *pos) {
		dev_err(ctx->smfc->dev, "comp. count differs in Nf(%u) and Ns(%u)\n",
			ctx->num_components, *pos);
		return -EINVAL;
	}

	ctx->num_components = *pos;

	pos++;

	for (i = 0; i < ctx->num_components; i++, pos += 2) {
		if (pos[0] < 1 || pos[0] > SMFC_MAX_NUM_COMP ||
		    __halfbytes_larger_than(pos[1], 1)) {
			dev_err(ctx->smfc->dev, "Invalid component %d data %02x%02x in SOS\n",
				i, pos[0], pos[1]);
			return -EINVAL;
		}

		ctx->huffman_tables->compsel[pos[0] - 1].idx_dc = (pos[1] >> 4) & 0xF;
		ctx->huffman_tables->compsel[pos[0] - 1].idx_ac = pos[1] & 0xF;
	}

	/*
	 * Skipping checking if all qauntizer tables and huffman tables
	 * specified in SOF0 and SOS, respectively because unspecified tables
	 * are initialized as zero and HWJPEG is capable of handling the cases
	 * during decompression.
	 */

	*cursor += SOS_LENGTH;

	return 0;
}

int smfc_parse_jpeg_header(struct smfc_ctx *ctx, struct vb2_buffer *vb)
{
	int ret;
	u8 marker[SMFC_JPEG_MARKER_LEN];
	u16 len;
	struct smfc_stream s;
	size_t cursor = 0;
	size_t payload = vb2_get_plane_payload(vb, 0);
	bool found_sof0 = false;

	ctx->num_components = 0;

	if (payload < SMFC_JPEG_MARKER_LEN) {
		dev_err(ctx->smfc->dev, "Stream payload %zu too small\n",
			payload);
		return -EINVAL;
	}

	if (!smfc_alloc_tables(ctx))
		return -ENOMEM;

	s.size = payload;
	if (vb->vb2_queue->memory == VB2_MEMORY_USERPTR) {
		s.is_user = true;
		s.uaddr = (const u8 __user *)vb->planes[0].m.userptr;
	} else {
		s.is_user = false;
		s.kaddr = vb2_plane_vaddr(vb, 0);
		if (!s.kaddr) {
			dev_err(ctx->smfc->dev,
				"No kernel mapping for JPEG stream buffer\n");
			return -EINVAL;
		}
	}

	/* the buffer in vb the entire JPEG stream from SOI */

	/* SOI */
	ret = smfc_stream_read(&s, cursor, marker, SMFC_JPEG_MARKER_LEN);
	cursor += SMFC_JPEG_MARKER_LEN;
	if (ret)
		return ret;
	if (marker[0] != 0xFF || marker[1] != 0xD8) {
		dev_err(ctx->smfc->dev, "SOI marker is not found\n");
		return -EINVAL;
	}

	while (s.size - cursor >= SMFC_JPEG_MARKER_LEN) {
		ret = smfc_stream_read(&s, cursor, marker,
				       SMFC_JPEG_MARKER_LEN);
		cursor += SMFC_JPEG_MARKER_LEN;
		if (ret) {
			dev_err(ctx->smfc->dev, "Failed to read JPEG marker\n");
			return ret;
		}

		if (marker[0] != 0xFF) {
			dev_err(ctx->smfc->dev, "Error found in JPEG stream\n");
			return -EINVAL;
		}

		switch (marker[1]) {
		case 0xC4: /* DHT */
			ret = smfc_parse_dht(ctx, &s, &cursor);
			if (ret)
				return ret;
			break;
		case 0xDB: /* DQT */
			ret = smfc_parse_dqt(ctx, &s, &cursor);
			if (ret)
				return ret;
			break;
		case 0xC0: /* SOF0 */
			ret = smfc_parse_frameheader(ctx, &s, &cursor);
			if (ret)
				return ret;
			found_sof0 = true;
			break;
		case 0xDA: /**** SOS - THE END OF HEADER PARSING ****/
			if (!found_sof0) {
				dev_err(ctx->smfc->dev,
					"SOS found before SOF0\n");
				return -EINVAL;
			}
			return smfc_parse_scanheader(ctx, &s, &cursor);
		case 0xD9: /* EOI */
			dev_err(ctx->smfc->dev,
				"EOI found during header parsing\n");
			return -EINVAL;
		default: /* error checking */
			if ((marker[1] & 0xF0) == 0xC0) {
				dev_err(ctx->smfc->dev, "Unsupported marker 0xFF%02X found\n",
					marker[1]);
				return -EINVAL;
			}

			/* Ignores all other markers */
			ret = smfc_get_segment_length(ctx, &s, cursor,
						      marker[1], &len);
			if (ret)
				return ret;

			cursor += len;
			break;
		}
	}

	dev_err(ctx->smfc->dev, "SOS is not found in the stream\n");

	return -EINVAL;
}
