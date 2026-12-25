// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Fuzz sd_pkt_scan() from zc3xx.c in userspace: frames cut into random packets
 * must come out whole, in order, with nothing added or lost, except for the
 * first ones up to a gap in their timestamps. Each one must have the quantization
 * tables given in its header, and the quality level must stay within its limits.
 * Run with "make check".
 */
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
#define JPEG_HDR_SZ 589
#define START_FRAMES 10
#define START_GAP 12
#define LOAD_OVERFLOW 1000
#define LOAD_WINDOW 8
#define HZ 1000
#define LEVEL_HOLD_MIN (HZ / 10)
#define LEVEL_HOLD_MAX (16 * HZ)
#define LEVEL_PROBATION (3 * HZ)
#define HV7131R_HBLANK_MIN 208
#define SENSOR_HV7131R 7
#define READ_ONCE(x) (x)
#define smp_load_acquire(p) (*(p))
#define time_before(a, b) ((long)((a) - (b)) < 0)
#define time_after(a, b) time_before(b, a)
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max_t(t, a, b) ((t)(a) > (t)(b) ? (t)(a) : (t)(b))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define wake_up(q) ((void)(q))
#define WRITE_ONCE(x, v) ((x) = (v))
enum gspca_packet_type { DISCARD_PACKET, FIRST_PACKET, INTER_PACKET, LAST_PACKET };
struct gspca_dev { int last_packet_type; };
struct sd {
	struct gspca_dev gspca_dev;
	u8 hdr_skip;
	bool pending_ff;
	u8 start_frames;
	u16 start_gap, hdr_time, last_time, pkt_size;
	int full_run, load, frame_done;
	u8 sensor, reg08, level, want_level, min_level, settle, hdr_qual, window_pos;
	bool in_frame, raised;
	u16 window[LOAD_WINDOW], hblank;
	u32 window_sum, peak, hold;
	unsigned long decide_at, raised_at;
	int level_wq;
	u8 jpeg_hdr[JPEG_HDR_SZ];
};

static const u8 jpeg_qual[] = {50, 75, 87};
static unsigned long jiffies;

static void jpeg_set_qual(u8 *hdr, int qual)
{
	hdr[7] = qual;
}

static u8 img[1 << 16], want[4][1 << 16], want_qual[4];
static int img_len, want_len[4], in, out;

/* same state rules as in gspca.c */
static void gspca_frame_add(struct gspca_dev *g, enum gspca_packet_type type,
			    const u8 *data, int len)
{
	assert(len > 0);
	if (type == FIRST_PACKET)
		img_len = 0;
	else if (g->last_packet_type == DISCARD_PACKET || g->last_packet_type == LAST_PACKET)
		return;
	assert(img_len + len < (int)sizeof(img));
	memcpy(img + img_len, data, len);
	img_len += len;
	g->last_packet_type = type;
	if (type == LAST_PACKET) {
		int k = out++ % 4;

		assert(out <= in);
		assert(img[7] == want_qual[k]);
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

		sd.hdr_skip = 0; sd.pending_ff = false; sd.gspca_dev.last_packet_type = DISCARD_PACKET;
		/* half of the runs: gaps after the first frames, and maybe wrapping time */
		int first = 0, gaps = rand() % 3, time = rand() & 0xffff;

		sd.start_frames = rand() % 2 ? START_FRAMES : 0;
		sd.start_gap = START_GAP;
		sd.last_time = rand() & 0xffff;
		if (sd.start_frames)
			first = gaps + 1;	/* the first without a gap before it */
		in = out = first;
		sd.load = sd.frame_done = sd.full_run = 0;
		sd.pkt_size = 768;
		sd.sensor = SENSOR_HV7131R;
		sd.hdr_qual = 0xff;
		sd.in_frame = false;
		sd.hblank = HV7131R_HBLANK_MIN;
		sd.min_level = rand() % 2;
		sd.reg08 = rand() % 3 << 1 | 1;
		sd.level = sd.want_level = rand() % 6;
		if (sd.level < sd.min_level)
			sd.level = sd.want_level = sd.min_level;
		sd.settle = rand() % 3;
		memset(sd.window, 0, sizeof(sd.window));
		sd.window_sum = 0;
		sd.hold = LEVEL_HOLD_MIN;
		sd.decide_at = jiffies;
		for (int f = 0; f < 4; f++) {
			static const u8 h[8] = { 0xff, 0xd8, 0xff, 0xfe, 0, 0x0e };
			int body = rand() % 300, w = 0;

			memcpy(s + n, h, 8); n += 8;
			for (int i = 0; i < 10; i++)	/* any value, markers too */
				s[n++] = rand() % 3 ? rand() : (rand() % 2 ? 0xff : 0xd8 + rand() % 2);
			want_qual[f] = jpeg_qual[min_t(int, s[n - 7] & 3, 2)];
			time += f && f <= gaps ? START_GAP + 1 + rand() % 200 : rand() % (START_GAP + 1);
			s[n - 2] = time >> 8;
			s[n - 1] = time;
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
			in = 4;
		}
		for (int i = 0; i < n; ) {
			int l = 1 + rand() % max;
			u8 *p;

			l = l > n - i ? n - i : l;
			p = malloc(l);			/* so that ASan sees overreads */
			memcpy(p, s + i, l);
			sd_pkt_scan(&sd.gspca_dev, p, l);
			free(p);
			jiffies += rand() % 100;
			assert(sd.window_sum <= LOAD_WINDOW * 768);
			assert(sd.want_level >= sd.min_level && sd.want_level <= 5);
			if (sd.want_level != sd.level && rand() % 4 == 0) {
				sd.level = sd.want_level;	/* the worker */
				sd.settle = 2;
			}
			i += l;
		}
		assert(out == 4);
		assert(sd.frame_done && sd.load < LOAD_OVERFLOW);
		frames += out - first;
	}
	printf("ok, %d frames\n", frames);
	return 0;
}
