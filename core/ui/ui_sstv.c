// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Tools > SSTV (docs/spec/sstv.md 5, docs/user/sstv.md): a slow-scan picture received on the FM channel, drawn row by
// row as it comes, in 16 grays with the mode's name and how far along it is under it. OK starts again for the next
// picture; Back closes it, and with it the receiver.
//
// There is no RAM for a copy of the picture (a 220 x 176 picture is 19 KB at 4 bits a pixel), so the picture lives in
// the frame buffer alone: this screen never clears the rows it put there. Its own frames redraw only the strips above
// and below the picture; a frame anyone else drew (another screen over this one, which may have cleared the screen)
// means the picture is gone, and the screen starts from black. The palette is the 16 grays for the same reason (a
// frame that isn't cleared keeps its palette): the strip, the hint and any banner take the nearest gray.
#include "config.h"
#if CONFIG_SSTV
#include <string.h>
#include "ui_nav.h"
#include "fmt.h"
#include "i18n.h"
#include "sstv/sstv.h"

#define GRAY(k)		RGB565((k) * 17u, (k) * 17u, (k) * 17u)
#define WHITE		GRAY(15u)
#define DIM		GRAY(9u)
#define BAR_W		60	// the audio level's bar

static bool opened;		// the receiver is ours (ui_svc_sstv_open)
static bool fresh;		// the next frame starts from black
static uint32_t last_frame;	// the frame this screen last drew
static int img_x, img_y = -1;	// the picture's place; -1: not laid out yet
static uint16_t img_w, img_h;	// its size: rows img_w wide, at most img_h of them
static uint8_t picture;		// the picture the screen shows (sstv_rx_status_t picture)

// The picture's width: the screen's, at most the decoder's widest, and narrow enough that the tallest mode's rows
// (320 x 256: 4 rows for every 5 pixels across) fit between the title and the two status lines
static uint16_t pic_width(int top)
{
	int room = ui_layout.hint_y - top - 2 * (ui_layout.small->h + 2) - 2;
	int w = gfx_width() < (int)SSTV_W_MAX ? gfx_width() : (int)SSTV_W_MAX;
	if (room * 5 / 4 < w)
		w = room * 5 / 4;
	return (uint16_t)(w < 2 ? 2 : w & ~1);	// rows are whole bytes of two pixels
}

static uint16_t pic_rows(uint16_t w)
{
	uint16_t h = 0;
	for (uint8_t m = 0; m < SSTV_MODES; m++) {
		uint16_t r = sstv_rows(m, w);
		h = r > h ? r : h;
	}
	return h;
}

// Rows waiting go into the frame buffer
static void draw_rows(void)
{
	uint16_t row;
	const uint8_t *px;
	while ((px = ui_svc_sstv_row(&row)) != NULL) {
		if (row < img_h) {
			for (uint16_t x = 0; x < img_w; x++) {
				uint8_t k = (uint8_t)((px[x / 2u] >> ((x & 1u) ? 0 : 4)) & 0x0Fu);
				gfx_pixel(img_x + x, img_y + row, GRAY(k));
			}
		}
		ui_svc_sstv_row_done();
	}
}

// The audio level as a bar, so the volume and the squelch can be set by eye
static void draw_level(int x, int y, uint8_t pct)
{
	int h = ui_layout.small->h - 4;
	gfx_rect(x, y + 2, BAR_W, h, DIM);
	int fill = (BAR_W - 2) * (pct > 100 ? 100 : pct) / 100;
	if (fill > 0)
		gfx_fill(x + 1, y + 3, fill, h - 2, WHITE);
}

static void sstv_draw(void)
{
	uint32_t frames;
	(void)gfx_frame_idle(&frames);
	sstv_rx_status_t st;
	ui_svc_sstv_status(&st);
	if (fresh || frames != last_frame + 1u || st.picture != picture) {
		gfx_clear(GRAY(0u));
		for (uint8_t k = 1; k < 16u; k++)
			gfx_reserve(GRAY(k));	// the 16 grays take the palette before the strip's colors can
		fresh = false;
		picture = st.picture;
	} else if (img_y >= 0) {
		gfx_fill(0, 0, gfx_width(), img_y, GRAY(0u));
		gfx_fill(0, img_y + img_h, gfx_width(), gfx_height() - img_y - img_h, GRAY(0u));
	}
	last_frame = frames;
	int top = ui_draw_top(ui_view(), &ui_st, NULL, "SSTV") + 2;
	if (img_y != top) {
		if (img_y >= 0 && opened) {
			// The strip changed its height: start again at the new place (the receiver keeps its width)
			gfx_clear(GRAY(0u));
			for (uint8_t k = 1; k < 16u; k++)
				gfx_reserve(GRAY(k));
			(void)ui_draw_top(ui_view(), &ui_st, NULL, "SSTV");
		}
		img_y = top;
		if (!opened) {
			img_w = pic_width(top);
			img_h = pic_rows(img_w);
			img_x = (gfx_width() - img_w) / 2;
		}
	}
	if (!opened)
		opened = ui_svc_sstv_open(img_w);	// no memory now: the tick tries again
	draw_rows();

	const font_t *f = ui_layout.small;
	int y = img_y + img_h + 2;
	char buf[40];
	sbuf_t b;
	sb_init(&b, buf, sizeof buf);
	color_t c = WHITE;
	const char *mode = st.mode < SSTV_MODES ? sstv_modes[st.mode].name : "";
	if (!opened) {
		sb_str(&b, tr(TRX(SSTV_STATE_NO_MEMORY, "Waiting for memory")));
	} else {
		switch (st.state) {
		case SSTV_RX_NO_PATH:
			sb_str(&b, tr(TRX(SSTV_STATE_NO_PATH, "This radio can't hear SSTV")));
			break;
		case SSTV_RX_NOT_FM:
			sb_str(&b, tr(TRX(SSTV_STATE_NOT_FM, "Needs an FM channel")));
			break;
		case SSTV_RX_STARTING:
			sb_str(&b, tr(TRX(SSTV_STATE_STARTING, "Starting")));
			break;
		case SSTV_RX_PICTURE:
			sb_str(&b, mode);
			sb_str(&b, "  ");
			sb_u32(&b, st.lines, 1);
			sb_chr(&b, '/');
			sb_u32(&b, st.lines_total, 1);
			break;
		default:
			if (st.end == SSTV_END_DONE && mode[0] != 0) {
				sb_str(&b, mode);
				sb_str(&b, tr(TRX(SSTV_STATE_DONE, " done")));
			} else if (st.end == SSTV_END_LOST && mode[0] != 0) {
				sb_str(&b, mode);
				sb_str(&b, tr(TRX(SSTV_STATE_LOST, " lost")));
			} else {
				sb_str(&b, tr(TRX(SSTV_STATE_LISTENING, "Listening")));
			}
			c = DIM;
			break;
		}
	}
	gfx_text(f, 0, y, buf, c);
	y += f->h + 2;
	int x = gfx_text(f, 0, y, tr(TRX(SSTV_ROW_AUDIO, "Audio")), DIM);
	draw_level(x + f->w, y, st.level);
	ui_draw_bottom(&ui_st, tr(TRX(SSTV_HINT, "OK next picture  Back")));
	ui_draw_banner(&ui_st);
}

static bool sstv_key(const input_event_t *ev)
{
	if (ev->action == ACT_SELECT && ev->gesture == GESTURE_PRESS) {
		ui_svc_sstv_restart();
		fresh = true;	// a black screen for the next one
		ui_dirty();
		return true;
	}
	return false;
}

static void sstv_enter(void)
{
	opened = false;
	fresh = true;
	img_y = -1;
	picture = 0;
}

static void sstv_leave(void)
{
	if (opened)
		ui_svc_sstv_close();
	opened = false;
}

bool ui_sstv_tick(void)
{
	if (ui_frame()->scr != SCR_SSTV)
		return false;
	if (!opened)
		return img_y >= 0;	// laid out: draw again to try the memory once more
	uint16_t row;
	return ui_svc_sstv_row(&row) != NULL;
}

const ui_scr_def_t ui_sstv_screen = {
	.name = "sstv", .flags = SF_FIELD, .key = sstv_key, .draw = sstv_draw, .enter = sstv_enter,
	.leave = sstv_leave,
};
#endif
