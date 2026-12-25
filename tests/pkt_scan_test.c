// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Fuzz sd_pkt_scan() from zc3xx.c in userspace: frames cut into random packets
 * must come out whole, in order, with nothing added or lost.
 * Run with "make check".
 */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef unsigned char u8;
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define JPEG_HDR_SZ 589
enum gspca_packet_type { DISCARD_PACKET, FIRST_PACKET, INTER_PACKET, LAST_PACKET };
struct gspca_dev { int last; };
struct sd { struct gspca_dev gspca_dev; u8 hdr_skip; bool pending_ff; u8 jpeg_hdr[JPEG_HDR_SZ]; };

static u8 img[1 << 16], want[4][1 << 16];
static int img_len, want_len[4], in, out;

/* same state rules as in gspca.c */
static void gspca_frame_add(struct gspca_dev *g, enum gspca_packet_type type,
			    const u8 *data, int len)
{
	assert(len > 0);
	if (type == FIRST_PACKET)
		img_len = 0;
	else if (g->last == DISCARD_PACKET || g->last == LAST_PACKET)
		return;
	assert(img_len + len < (int)sizeof(img));
	memcpy(img + img_len, data, len);
	img_len += len;
	g->last = type;
	if (type == LAST_PACKET) {
		int k = out++ % 4;

		assert(out <= in);
		assert(img_len == JPEG_HDR_SZ + want_len[k]);
		assert(!memcmp(img + JPEG_HDR_SZ, want[k], want_len[k]));
	}
}

#include "pkt_scan.inc"

int main(void)
{
	static struct sd sd;
	static u8 s[1 << 17];
	int frames = 0;

	memset(sd.jpeg_hdr, 0xaa, JPEG_HDR_SZ);
	for (int run = 0; run < 200000; run++) {
		int n = 0, max = 1 + rand() % (rand() % 2 ? 8 : 768);

		sd.hdr_skip = 0; sd.pending_ff = false; sd.gspca_dev.last = DISCARD_PACKET;
		in = out = 0;
		for (int f = 0; f < 4; f++) {
			static const u8 h[8] = { 0xff, 0xd8, 0xff, 0xfe, 0, 0x0e };
			int body = rand() % 300, w = 0;

			memcpy(s + n, h, 8); n += 8;
			for (int i = 0; i < 10; i++)	/* any value, markers too */
				s[n++] = rand() % 3 ? rand() : (rand() % 2 ? 0xff : 0xd8 + rand() % 2);
			for (int i = 0; i < body; i++) {
				u8 b = rand() % 4 ? rand() : 0xff;

				want[f][w++] = b;
				if (b == 0xff)
					want[f][w++] = 0;
			}
			if (rand() % 2)			/* fill bits, seen on the camera */
				want[f][w++] = 0xff;
			want[f][w++] = 0xff; want[f][w++] = 0xd9;
			memcpy(s + n, want[f], w); n += w; want_len[f] = w;
			s[n++] = rand() % 4 ? 0x11 : rand();	/* extra byte */
			in++;
		}
		for (int i = 0; i < n; ) {
			int l = 1 + rand() % max;
			u8 *p;

			l = l > n - i ? n - i : l;
			p = malloc(l);			/* so that ASan sees overreads */
			memcpy(p, s + i, l);
			sd_pkt_scan(&sd.gspca_dev, p, l);
			free(p);
			i += l;
		}
		assert(out == 4);
		frames += out;
	}
	printf("ok, %d frames\n", frames);
	return 0;
}
