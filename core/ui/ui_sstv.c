// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Tools > SSTV (docs/spec/sstv.md 5, 6, docs/user/26-sstv.md): a slow-scan picture received on the FM channel, drawn row
// by row as it comes, in 16 grays, with a badge that says which way it goes (RX in an outline while the radio listens,
// TX filled while it sends), the mode and how far along it is. OK starts again for the next picture; # (a long OK on
// boards without one) opens Send SSTV, a test pattern to send in a mode; while one goes out the screen shows it, line
// by line, and Back stops it. A computer on the cable sends its pictures the same way (the debug link): the screen
// must be open for that. Back closes it, and with it the receiver.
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
#if CONFIG_APRS
#include "ui_svc_aprs.h"
#endif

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
static uint8_t sent_picture;	// the picture number of the last one sent (0: none)
static sstv_rx_status_t seen;	// the status the screen last drew

// What Send SSTV sends: kept while the radio is on
static uint8_t tx_mode = SSTV_ROBOT36, tx_pattern = SSTV_PAT_BARS;
static bool tx_monitor;

static const tr_id_t pattern_names[SSTV_PAT_COUNT] = {
	TRN(SSTV_PATTERN_BARS, "Color bars"), TRN(SSTV_PATTERN_GRAY, "Gray steps"), TRN(SSTV_PATTERN_GRID, "Grid"),
};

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

// A bar filled pct percent: the audio level (the volume and the squelch set by eye) or the lines sent
static void draw_bar(int x, int y, uint8_t pct)
{
	int h = ui_layout.small->h - 4;
	gfx_rect(x, y + 2, BAR_W, h, DIM);
	int fill = (BAR_W - 2) * (pct > 100 ? 100 : pct) / 100;
	if (fill > 0)
		gfx_fill(x + 1, y + 3, fill, h - 2, WHITE);
}

// TX filled (the radio sends), RX in an outline (it listens); returns where the text after it starts
static int draw_badge(int x, int y, bool tx)
{
	const font_t *f = ui_layout.small;
	const char *t = tx ? tr(TRX(SSTV_BADGE_TX, "TX")) : tr(TRX(SSTV_BADGE_RX, "RX"));
	int w = gfx_text_width(f, t) + 4;
	if (tx) {
		gfx_fill(x, y, w, f->h, WHITE);
		(void)gfx_text(f, x + 2, y, t, GRAY(0u));
	} else {
		gfx_rect(x, y, w, f->h, WHITE);
		(void)gfx_text(f, x + 2, y, t, WHITE);
	}
	return x + w + f->w;
}

static const char *mode_name(uint8_t m)
{
	return m < SSTV_MODES ? sstv_modes[m].name : "";
}

// The first line: what the picture on the screen is and how far along
static color_t status_text(sbuf_t *b, const sstv_rx_status_t *st)
{
	const char *mode = mode_name(st->mode);
	if (st->tx == SSTV_TX_SENDING) {
		sb_str(b, mode_name(st->tx_mode));
		sb_str(b, "  ");
		sb_u32(b, st->tx_lines, 1);
		sb_chr(b, '/');
		sb_u32(b, st->tx_lines_total, 1);
		return WHITE;
	}
	if (st->tx == SSTV_TX_WAITING) {
		sb_str(b, TR(SSTV_STATE_WAITING, "Waiting to send"));
		return WHITE;
	}
	if (sent_picture != 0 && st->picture == sent_picture && st->state != SSTV_RX_PICTURE) {
		// The picture on the screen is the one sent: how it went, until the next one comes
		sb_str(b, mode_name(st->tx_mode));
		sb_str(b, st->tx == SSTV_TX_SENT ? TR(SSTV_STATE_SENT, " sent") : TR(SSTV_STATE_STOPPED, " stopped"));
		return DIM;
	}
	switch (st->state) {
	case SSTV_RX_NO_PATH:
		sb_str(b, TR(SSTV_STATE_NO_PATH, "This radio can't hear SSTV"));
		return WHITE;
	case SSTV_RX_NOT_FM:
		sb_str(b, TR(SSTV_STATE_NOT_FM, "Needs an FM channel"));
		return WHITE;
	case SSTV_RX_STARTING:
		sb_str(b, TR(SSTV_STATE_STARTING, "Starting"));
		return WHITE;
	case SSTV_RX_PICTURE:
		sb_str(b, mode);
		sb_str(b, "  ");
		sb_u32(b, st->lines, 1);
		sb_chr(b, '/');
		sb_u32(b, st->lines_total, 1);
		return WHITE;
	default:
		if (st->end == SSTV_END_DONE && mode[0] != 0) {
			sb_str(b, mode);
			sb_str(b, TR(SSTV_STATE_DONE, " done"));
		} else if (st->end == SSTV_END_LOST && mode[0] != 0) {
			sb_str(b, mode);
			sb_str(b, TR(SSTV_STATE_LOST, " lost"));
		} else {
			sb_str(b, TR(SSTV_STATE_LISTENING, "Listening"));
		}
		return DIM;
	}
}

static void sstv_draw(void)
{
	uint32_t frames;
	(void)gfx_frame_idle(&frames);
	sstv_rx_status_t st;
	ui_svc_sstv_status(&st);
	if (st.tx == SSTV_TX_SENDING)
		sent_picture = st.picture;
	if (st.tx == SSTV_TX_REFUSED && seen.tx != SSTV_TX_REFUSED)
		ui_toast(TR(SSTV_TOAST_REFUSED, "Can't send on this channel"));
	seen = st;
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
	bool tx = st.tx == SSTV_TX_SENDING;
	char buf[48];
	sbuf_t b;
	sb_init(&b, buf, sizeof buf);
	color_t c = WHITE;
	if (!opened)
		sb_str(&b, TR(SSTV_STATE_NO_MEMORY, "Waiting for memory"));
	else
		c = status_text(&b, &st);
	int x = draw_badge(0, y, tx);
	gfx_text(f, x, y, buf, c);
	y += f->h + 2;
	if (tx) {
		// What goes out and how much of it: the receiver is off meanwhile
		sb_init(&b, buf, sizeof buf);
		sb_str(&b, st.tx_from == SSTV_FROM_HOST ? TR(SSTV_FROM_COMPUTER, "From the computer") : tr(pattern_names[tx_pattern]));
		x = gfx_text(f, 0, y, buf, DIM);
		draw_bar(x + f->w, y, st.tx_lines_total != 0 ? (uint8_t)(st.tx_lines * 100u / st.tx_lines_total) : 0);
	} else {
		x = gfx_text(f, 0, y, TR(SSTV_ROW_AUDIO, "Audio"), DIM);
		draw_bar(x + f->w, y, st.level);
	}
	bool busy = st.tx == SSTV_TX_SENDING || st.tx == SSTV_TX_WAITING;
	ui_draw_bottom(&ui_st, busy ? TR(SSTV_HINT_SENDING, "Back stop") :
				ui_has_action(ACT_CONTEXT) ? TR(SSTV_HINT, "OK next  # send  Back") :
				TR(SSTV_HINT_HOLD, "OK next  Hold OK send  Back"));
	ui_draw_banner(&ui_st);
}

static bool sstv_key(const input_event_t *ev)
{
	sstv_rx_status_t st;
	ui_svc_sstv_status(&st);
	if (st.tx == SSTV_TX_SENDING || st.tx == SSTV_TX_WAITING) {
		// Sending: Back stops it (the screen stays); OK and # wait for the end
		if (ev->action == ACT_BACK && ev->gesture == GESTURE_PRESS) {
			ui_svc_sstv_stop();
			ui_toast(TR(SSTV_TOAST_STOPPED, "Stopped"));
			ui_dirty();
			return true;
		}
		return ev->action == ACT_SELECT || ev->action == ACT_CONTEXT;
	}
	if ((ev->action == ACT_CONTEXT && ev->gesture == GESTURE_PRESS) ||
	    (ev->action == ACT_SELECT && ev->gesture == GESTURE_LONG && !ui_has_action(ACT_CONTEXT))) {
		ui_push(SCR_SSTV_SEND, 0);
		return true;
	}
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
	sent_picture = 0;
	memset(&seen, 0, sizeof seen);
}

static void sstv_leave(void)
{
	if (opened)
		ui_svc_sstv_close();	// stops anything being sent too
	opened = false;
}

bool ui_sstv_tick(void)
{
	if (ui_frame()->scr != SCR_SSTV)
		return false;
	if (!opened)
		return img_y >= 0;	// laid out: draw again to try the memory once more
	uint16_t row;
	return ui_svc_sstv_row(&row) != NULL;	// sending starting, ending or refused changes the radio's view: drawn then
}

const ui_scr_def_t ui_sstv_screen = {
	.name = "sstv", .flags = SF_FIELD, .key = sstv_key, .draw = sstv_draw, .enter = sstv_enter,
	.leave = sstv_leave,
};

// --- Send SSTV: the test pattern, the mode, the monitor, and the callsign drawn at the foot and sent as the FSK ID ---

enum { SR_SEND, SR_PATTERN, SR_MODE, SR_MONITOR, SR_CALL, SR_COUNT };

// The callsign set for APRS, without its SSID (false: none set)
static bool own_call(char *out, size_t n)
{
	out[0] = '\0';
#if CONFIG_APRS
	aprs_view_t v;
	if (ui_svc_aprs_view(&v) && v.call[0] != '\0') {
		str_copy(out, n, v.call);
		char *dash = strchr(out, '-');
		if (dash != NULL)
			*dash = '\0';
	}
#else
	(void)n;
#endif
	return out[0] != '\0';
}

static uint16_t send_count(void)
{
	return SR_COUNT;
}

static void send_item(uint16_t i, ui_item_t *it)
{
	sbuf_t b, vb;
	sb_init(&b, it->label, sizeof it->label);
	sb_init(&vb, it->value, sizeof it->value);
	it->num = (char)('1' + i);
	switch (i) {
	case SR_SEND: {
		char call[SSTV_TX_CALL_MAX + 1];
		uint32_t s = (sstv_tx_ms(tx_mode, (uint8_t)(own_call(call, sizeof call) ? strlen(call) : 0)) + 999u) / 1000u;
		sb_str(&b, TR(SSTV_ROW_SEND, "Send"));
		sb_u32(&vb, s / 60u, 1);	// how long the channel is keyed
		sb_chr(&vb, ':');
		sb_u32(&vb, s % 60u, 2);
		break;
	}
	case SR_PATTERN:
		sb_str(&b, TR(SSTV_ROW_PICTURE, "Picture"));
		sb_str(&vb, tr(pattern_names[tx_pattern]));
		break;
	case SR_MODE:
		sb_str(&b, TR(SSTV_ROW_MODE, "Mode"));
		sb_str(&vb, mode_name(tx_mode));
		break;
	case SR_MONITOR:
		sb_str(&b, TR(SSTV_ROW_MONITOR, "Monitor"));
		sb_str(&vb, tx_monitor ? TR(VALUE_ON, "On") : TR(VALUE_OFF, "Off"));
		break;
	default: {
		char call[SSTV_TX_CALL_MAX + 1];
		sb_str(&b, TR(SSTV_ROW_CALLSIGN, "Callsign"));
		sb_str(&vb, own_call(call, sizeof call) ? call : TR(SSTV_VALUE_NONE, "None"));
		break;
	}
	}
}

static void send_step(uint16_t i, int d)
{
	if (i == SR_PATTERN)
		tx_pattern = (uint8_t)((tx_pattern + SSTV_PAT_COUNT + d) % SSTV_PAT_COUNT);
	else if (i == SR_MODE)
		tx_mode = (uint8_t)((tx_mode + SSTV_MODES + d) % SSTV_MODES);
	else if (i == SR_MONITOR)
		tx_monitor = !tx_monitor;
	else
		return;
	ui_dirty();
}

static void send_select(uint16_t i, bool hold)
{
	(void)hold;
	if (i == SR_SEND) {
		char call[SSTV_TX_CALL_MAX + 1];
		bool have = own_call(call, sizeof call);
		if (!ui_svc_sstv_send(tx_mode, tx_pattern, have ? call : NULL, tx_monitor)) {
			ui_toast(TR(SSTV_TOAST_BUSY, "Already sending"));
			return;
		}
		ui_pop();	// the SSTV screen shows it going out
	} else if (i == SR_CALL) {
		ui_toast(TR(SSTV_TOAST_CALLSIGN, "Set in Tools > APRS"));
	} else {
		send_step(i, 1);
	}
}

static bool send_key(const input_event_t *ev)
{
	bool press = ev->gesture == GESTURE_PRESS || ev->gesture == GESTURE_REPEAT;
	uint16_t i = ui_frame()->focus;
	if (press && (ev->action == ACT_NAV_LEFT || ev->action == ACT_NAV_RIGHT) && i >= SR_PATTERN && i <= SR_MONITOR) {
		send_step(i, ev->action == ACT_NAV_RIGHT ? 1 : -1);
		return true;
	}
	return false;
}

const ui_scr_def_t ui_sstv_send_screen = {
	.name = "sstv-send", .flags = SF_LIST | SF_NUMBERED, .prefix = TRN(SSTV_TITLE_SEND, "Send SSTV"),
	.hint = TRN(HINT_OK_CHOOSE_BACK, "OK choose  Back"),
	.count = send_count, .item = send_item, .select = send_select, .key = send_key,
};
#endif
