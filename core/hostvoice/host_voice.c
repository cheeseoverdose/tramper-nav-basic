// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// A computer's recording sent on the FM channel (host_voice.h, docs/spec/host-voice.md).
//
// Who owns what: the debug link's task begins a recording (the ring from the heap, then begun) and writes the stream
// (wr); the radio core keys for it and calls host_voice_tx_begin, after which the board's PCM path pulls the audio in
// its interrupt (host_voice_fill: rd, the decoder, the ID); the radio core ends it (host_voice_end) after the board has
// stopped pulling, and gives the ring back to the heap there. A word written by one and read by another is volatile;
// on one core that is enough. The debug link reads under HOST_LOCK, and the radio task takes the ring's pointer away
// before it frees it, so a free never comes in the middle of a read.
#include "config.h"
#if CONFIG_HOST_VOICE
#include <string.h>
#include "hostvoice/host_voice.h"
#include "hostvoice/ima_adpcm.h"
#include "radio/morse.h"
#include "aprs/aprs.h"
#include "FreeRTOS.h"
#include "task.h"

#define HOST_LOCK()	vTaskSuspendAll()
#define HOST_UNLOCK()	((void)xTaskResumeAll())

#define KEYUP_MS	150u	// the radio core's carrier before the audio
#define ID_DOT_MS	(1200u / HOST_VOICE_ID_WPM)
#define ID_UNIT		(HOST_VOICE_OUT_RATE / 1000u * ID_DOT_MS)	// a dot, in samples
#define ID_RAMP		40u	// 5 ms rise and fall: no clicks
#define STARVED		(HOST_VOICE_STARVED_MS * (HOST_VOICE_RATE / 1000u))	// in stream samples
#define LIMIT_SPARE_MS	3000u	// the time limit over the expected time on the air, the gaps allowed besides

// sin(2 pi k / 10) at full scale: 800 Hz at 8 kHz
static const int16_t tone10[10] = { 0, 19260, 31163, 31163, 19260, 0, -19260, -31163, -31163, -19260 };
// 8 kHz from 6 kHz: Catmull-Rom weights (Q12) for the four stream samples around an output sample a quarter, a half
// and three quarters of the way on (each output sample is three quarters of a stream sample after the one before)
static const int16_t interp[4][4] = {
	{ 0, 4096, 0, 0 }, { -288, 3552, 928, -96 }, { -256, 2304, 2304, -256 }, { -96, 928, 3552, -288 },
};

static uint8_t *volatile ring;
static volatile uint32_t wr, rd, total;		// the stream's bytes written (the debug link), read (the interrupt), length
static volatile bool begun;			// BEGIN taken, not ended: the radio core's to send
static volatile bool on_air;			// the interrupt plays it (host_voice_tx_begin to host_voice_end)
static volatile bool go;			// the computer: send once the ring is full
static volatile bool stop;			// stop it (stop_why)
static volatile uint8_t stop_why;
static volatile uint8_t state = HOST_VOICE_IDLE, why, deny;
static volatile uint16_t serial;
static char call[HOST_VOICE_CALL_MAX + 1];	// the ID's, taken at BEGIN
static uint8_t call_len;

// The channel, from the radio task's last poll
static volatile uint8_t chan_why = HOST_VOICE_WHY_NOT_FM, chan_deny;
static volatile bool chan_narrow;
static volatile uint32_t chan_hz;
static volatile uint16_t chan_tot_s;

// The radio task's: where the stream was written to, and since when (a computer that stopped before it went out)
static uint32_t idle_wr, idle_ms;

// The interrupt's
static ima_adpcm_t dec;
static int16_t h[4];			// stream samples: the next output sample falls between h[1] and h[2]
static uint8_t pq;			// where, in quarters of a stream sample from h[1]
static bool hi;				// the byte at rd: its high nibble next
static volatile bool ended;		// the stream's last byte decoded: the ID's turn
static volatile uint32_t samples;	// stream samples sent (the recording)
static volatile uint32_t gap_samples;	// stream samples of silence sent, the computer behind
static uint32_t gap_run;		// ... in a row
static struct {
	uint8_t pos;		// the next character of call
	uint8_t code;		// the character's elements left, after a 1 marker (morse_code): 1 none
	bool down;		// key down in this segment
	uint32_t left;		// samples left in it
	uint8_t phase;		// the tone's, 0-9
	uint8_t env;		// its level, 0-ID_RAMP
	bool done;
} id;

uint32_t host_voice_rec_ms(uint32_t bytes)
{
	return (uint32_t)(((uint64_t)bytes * 2000u) / HOST_VOICE_RATE);
}

static uint32_t id_ms(const char *text, uint8_t len)
{
	return HOST_VOICE_ID_GAP_MS + (morse_units(text, len) + 3u) * ID_DOT_MS;	// the last element's gap after it
}

// --- The debug link ---

static uint8_t begin_locked(uint32_t bytes, uint8_t *w, uint8_t *d)
{
	*w = HOST_VOICE_WHY_NONE;
	*d = 0;
	if (bytes == 0 || host_voice_rec_ms(bytes) > HOST_VOICE_MAX_MS)
		return HOST_VOICE_E_BAD;
	if (begun || on_air || ring != NULL)
		return HOST_VOICE_E_BUSY;	// a ring still on its way back counts too
	char own[HOST_VOICE_CALL_MAX + 1];
	if (!aprs_own_call(own, sizeof own)) {
		*w = HOST_VOICE_WHY_NO_CALL;	// station identification: the ID needs one
		return HOST_VOICE_E_REFUSED;
	}
	uint8_t c = chan_why;
	if (c != HOST_VOICE_WHY_NONE && c != HOST_VOICE_WHY_BUSY) {
		*w = c;		// not on this channel: the radio core would refuse it once loaded
		*d = chan_deny;
		return HOST_VOICE_E_REFUSED;
	}
	uint8_t len = (uint8_t)strlen(own);
	uint32_t air = KEYUP_MS + host_voice_rec_ms(bytes) + id_ms(own, len);
	if (air > HOST_VOICE_AIR_MAX_MS)
		return HOST_VOICE_E_BAD;
	uint16_t tot = chan_tot_s;
	if (tot != 0 && air > (uint32_t)tot * 1000u) {
		*w = HOST_VOICE_WHY_TIMEOUT;
		return HOST_VOICE_E_REFUSED;
	}
	uint8_t *r = pvPortMalloc(HOST_VOICE_RING);
	if (r == NULL)
		return HOST_VOICE_E_NO_MEMORY;
	memcpy(call, own, sizeof call);
	call_len = len;
	wr = rd = 0;
	total = bytes;
	go = false;
	stop = false;
	stop_why = HOST_VOICE_WHY_NONE;
	samples = gap_samples = 0;
	state = HOST_VOICE_WAITING;
	why = HOST_VOICE_WHY_NONE;
	deny = 0;
	serial = (uint16_t)(serial + 1u);
	idle_ms = 0;
	ring = r;
	begun = true;
	return HOST_VOICE_E_OK;
}

uint8_t host_voice_begin(uint32_t bytes, uint8_t *w, uint8_t *d)
{
	HOST_LOCK();
	uint8_t e = begin_locked(bytes, w, d);
	HOST_UNLOCK();
	return e;
}

static uint32_t data_locked(uint32_t off, const uint8_t *p, uint16_t n)
{
	uint8_t *r = ring;
	if (r == NULL || !begun)
		return wr;
	uint32_t w = wr, done = rd;
	uint32_t end = off + n;
	if (end > total)
		end = total;
	if (off > w || end <= w)
		return w;	// a gap (resent from wr), or all of it here already
	if (end > done + HOST_VOICE_RING)
		end = done + HOST_VOICE_RING;	// what fits
	for (uint32_t o = w; o < end; o++)
		r[o % HOST_VOICE_RING] = p[o - off];
	wr = end > w ? end : w;
	return wr;
}

uint32_t host_voice_data(uint32_t off, const uint8_t *p, uint16_t n)
{
	HOST_LOCK();
	uint32_t w = data_locked(off, p, n);
	HOST_UNLOCK();
	return w;
}

void host_voice_go(void)
{
	go = true;
}

void host_voice_cancel(void)
{
	HOST_LOCK();
	if (begun && !stop) {
		stop_why = HOST_VOICE_WHY_CANCEL;
		stop = true;
	}
	HOST_UNLOCK();
}

bool host_voice_where(uint32_t *w, uint32_t *r, uint32_t *t)
{
	HOST_LOCK();
	bool have = ring != NULL && begun;
	*w = have ? wr : 0;
	*r = have ? rd : 0;
	*t = have ? total : 0;
	HOST_UNLOCK();
	return have;
}

void host_voice_status(host_voice_status_t *s)
{
	memset(s, 0, sizeof *s);
	HOST_LOCK();
	s->state = state;
	s->why = why;
	s->deny = deny;
	s->begun = begun;
	s->on_air = on_air;
	s->serial = serial;
	if (ring != NULL && begun) {
		s->wr = wr;
		s->rd = rd;
		s->total = total;
	}
	s->played_ms = samples / (HOST_VOICE_RATE / 1000u);
	s->silence_ms = gap_samples / (HOST_VOICE_RATE / 1000u);
	s->chan_why = chan_why;
	s->chan_deny = chan_deny;
	s->chan_narrow = chan_narrow;
	s->chan_hz = chan_hz;
	s->chan_tot_s = chan_tot_s;
	if (state != HOST_VOICE_IDLE)
		memcpy(s->call, call, sizeof s->call);
	HOST_UNLOCK();
	if (s->call[0] == '\0')
		(void)aprs_own_call(s->call, sizeof s->call);
}

// --- The radio task ---

void host_voice_service(uint8_t w, uint8_t d, uint32_t tx_hz, bool narrow, uint16_t tot_s, uint32_t now_ms)
{
	chan_why = w;
	chan_deny = d;
	chan_hz = tx_hz;
	chan_narrow = narrow;
	chan_tot_s = tot_s;
	if (begun && !on_air && !stop && !host_voice_ready()) {
		// Still loading: a computer that stopped writing before it said go with the ring full has gone (the radio
		// core ends it). Once ready, the wait is the channel's (30 s busy, or another sending ahead of it)
		uint32_t at = wr;
		if (idle_ms == 0 || at != idle_wr) {
			idle_wr = at;
			idle_ms = now_ms | 1u;
		} else if (now_ms - idle_ms >= HOST_VOICE_IDLE_MS) {
			stop_why = HOST_VOICE_WHY_GONE;
			stop = true;
		}
	} else {
		idle_ms = 0;
	}
}

bool host_voice_asked(void)
{
	return begun && !on_air;
}

bool host_voice_ready(void)
{
	uint32_t want = total < HOST_VOICE_RING ? total : HOST_VOICE_RING;
	return begun && !on_air && go && wr >= want;
}

uint32_t host_voice_air_now(void)
{
	return begun ? KEYUP_MS + host_voice_rec_ms(total) + id_ms(call, call_len) : 0u;
}

// The next stream sample. The computer behind: the last one held (no step either way), counted; too long and the
// sending stops
static int16_t next_in(void)
{
	uint32_t r = rd;
	if (r >= total) {
		ended = true;
		return dec.pred;
	}
	if (r >= wr) {
		gap_samples++;
		if (++gap_run >= STARVED && !stop) {
			stop_why = HOST_VOICE_WHY_STARVED;
			stop = true;
		}
		return dec.pred;
	}
	gap_run = 0;
	uint8_t b = ring[r % HOST_VOICE_RING];
	uint8_t code = hi ? (uint8_t)(b >> 4) : (uint8_t)(b & 0x0Fu);
	if (hi)
		rd = r + 1u;	// both nibbles taken: room for the computer's next byte
	hi = !hi;
	samples++;
	return ima_adpcm_decode(&dec, code);
}

bool host_voice_tx_begin(void)
{
	if (!begun || stop || ring == NULL)
		return false;
	ima_adpcm_init(&dec);
	hi = false;
	ended = false;
	gap_run = 0;
	h[0] = h[1] = 0;	// silence before it
	h[2] = next_in();
	h[3] = next_in();
	pq = 0;
	memset(&id, 0, sizeof id);
	id.code = 1u;
	id.left = HOST_VOICE_OUT_RATE / 1000u * HOST_VOICE_ID_GAP_MS;	// the silence before it
	state = HOST_VOICE_SENDING;
	on_air = true;
	return true;
}

// The ID's next segment: an element, or the gap after one (inside a character 1 unit, after it 3). False: all keyed
static bool id_segment(void)
{
	if (id.down) {
		id.down = false;
		id.left = ID_UNIT * (id.code > 1u ? 1u : 3u);
		return true;
	}
	while (id.code <= 1u) {
		if (id.pos >= call_len)
			return false;
		id.code = morse_code(call[id.pos++]);	// 0: no Morse for it, skipped
	}
	uint8_t k = 7;
	while ((id.code & (1u << k)) == 0)
		k--;	// the marker; an element follows it, as code > 1
	bool dash = ((id.code >> (k - 1u)) & 1u) != 0;
	id.code = (uint8_t)((id.code & ((1u << (k - 1u)) - 1u)) | (1u << (k - 1u)));
	id.down = true;
	id.left = ID_UNIT * (dash ? 3u : 1u);
	return true;
}

size_t host_voice_fill(void *ctx, int16_t *out, size_t n, int16_t amp)
{
	(void)ctx;
	if (!on_air || ring == NULL)
		return 0;
	size_t i = 0;
	while (i < n && !ended) {
		const int16_t *w = interp[pq];
		int32_t y = ((int32_t)w[0] * h[0] + (int32_t)w[1] * h[1] + (int32_t)w[2] * h[2] + (int32_t)w[3] * h[3]) / 4096;
		y = y > 32767 ? 32767 : y < -32768 ? -32768 : y;	// the curve can overshoot a full-scale step
		out[i++] = (int16_t)((y * amp) / 32768);
		pq = (uint8_t)(pq + 3u);
		if (pq >= 4u) {
			pq = (uint8_t)(pq - 4u);
			h[0] = h[1];
			h[1] = h[2];
			h[2] = h[3];
			h[3] = next_in();
		}
	}
	if (ended && state == HOST_VOICE_SENDING)
		state = HOST_VOICE_ID;
	// The ID at half the recording's peak level: a gap, then our callsign at HOST_VOICE_ID_WPM
	while (i < n && ended && !id.done) {
		if (id.left == 0 && !id_segment()) {
			id.done = true;
			break;
		}
		id.left--;
		if (id.down) {
			if (id.env < ID_RAMP)
				id.env++;
		} else if (id.env > 0) {
			id.env--;
		}
		int32_t s = (int32_t)tone10[id.phase] * id.env / (int32_t)ID_RAMP;
		id.phase = id.phase == 9u ? 0u : (uint8_t)(id.phase + 1u);
		out[i++] = (int16_t)((s * amp) / 65536);
	}
	return i;
}

bool host_voice_stop_wanted(void)
{
	return stop;
}

uint32_t host_voice_limit_ms(void)
{
	uint32_t t = host_voice_air_now() + HOST_VOICE_STARVED_MS + LIMIT_SPARE_MS;
	return t < HOST_VOICE_AIR_MAX_MS ? t : HOST_VOICE_AIR_MAX_MS;	// never longer on the air, gaps or not
}

void host_voice_end(uint8_t st, uint8_t w, uint8_t d)
{
	HOST_LOCK();
	on_air = false;
	begun = false;
	state = st;
	why = w != HOST_VOICE_WHY_NONE ? w : stop ? stop_why : HOST_VOICE_WHY_NONE;
	deny = d;
	stop = false;
	go = false;
	uint8_t *r = ring;
	ring = NULL;	// taken away before it is freed: a read under HOST_LOCK has it whole or not at all
	HOST_UNLOCK();
	if (r != NULL)
		vPortFree(r);
}
#endif
