// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_VOICE (docs/spec/debuglink.md 3.34, host-voice.md): a computer's recording sent on the FM channel. STATUS says
// how the last one went and whether the channel can take one; BEGIN with the recording's length in stream bytes (6 kHz
// IMA ADPCM, two samples a byte), DATA a few dozen bytes at a time ahead of what goes out, GO once the ring is full;
// the radio core keys the channel with its transmit checks, power and a time limit, and our callsign follows in
// Morse. CANCEL stops it. Never over the air (7.3). Without CONFIG_HOST_VOICE, unavailable.
#include <string.h>
#include "config.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#if CONFIG_HOST_VOICE
#include "hostvoice/host_voice.h"
#endif

static size_t status_only(uint8_t *out, uint8_t value)
{
	out[0] = value;
	return 1u;
}

#if CONFIG_HOST_VOICE
#define STATUS_FIXED	43u	// STATUS' reply up to the callsign's length, the status included
#define DATA_HDR	5u	// DATA's request before the bytes: the operation, the offset

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

static size_t status(uint8_t *out, size_t cap)
{
	host_voice_status_t st;
	host_voice_status(&st);
	size_t k = strnlen(st.call, sizeof st.call - 1u);
	if (cap < STATUS_FIXED + k)
		return status_only(out, DL_ST_BAD_ARG);
	memset(out, 0, STATUS_FIXED);
	out[0] = DL_ST_OK;
	out[1] = DL_VOICE_VERSION;
	out[2] = (uint8_t)((st.begun ? DL_VOICE_BEGUN : 0u) | (st.on_air ? DL_VOICE_ON_AIR : 0u) |
			   (st.chan_narrow ? DL_VOICE_NARROW : 0u));
	out[3] = st.state;
	out[4] = st.why;
	out[5] = st.deny;
	put16(&out[6], st.serial);
	put32(&out[8], st.wr);
	put32(&out[12], st.rd);
	put32(&out[16], st.total);
	put32(&out[20], st.played_ms);
	put32(&out[24], st.silence_ms);
	put16(&out[28], (uint16_t)HOST_VOICE_RING);
	put16(&out[30], (uint16_t)HOST_VOICE_RATE);
	put16(&out[32], (uint16_t)(HOST_VOICE_MAX_MS / 1000u));
	out[34] = st.chan_why;
	out[35] = st.chan_deny;
	put32(&out[36], st.chan_hz);
	put16(&out[40], st.chan_tot_s);
	out[42] = (uint8_t)k;
	memcpy(&out[STATUS_FIXED], st.call, k);
	return STATUS_FIXED + k;
}

// BEGIN: the recording's length in stream bytes u32
static size_t begin(const uint8_t *req, uint16_t len, uint8_t *out)
{
	if (len < 5u)
		return status_only(out, DL_ST_BAD_ARG);
	uint8_t why = 0, deny = 0;
	switch (host_voice_begin(get32(&req[1]), &why, &deny)) {
	case HOST_VOICE_E_OK:
		break;
	case HOST_VOICE_E_BAD:
		return status_only(out, DL_ST_BAD_ARG);	// none, or longer than HOST_VOICE_MAX_MS
	case HOST_VOICE_E_REFUSED:
		out[0] = DL_ST_REFUSED;	// no callsign, the channel can't send it, or too long for its time-out
		out[1] = why;
		out[2] = deny;
		return 3u;
	default:
		return status_only(out, DL_ST_BUSY);	// one is begun or being sent, or no memory now
	}
	out[0] = DL_ST_OK;
	put16(&out[1], (uint16_t)HOST_VOICE_RING);
	put16(&out[3], (uint16_t)HOST_VOICE_RATE);
	put32(&out[5], host_voice_rec_ms(get32(&req[1])));
	put32(&out[9], host_voice_air_now());
	return 13u;
}

// DATA: offset u32 and the bytes from there; the reply says how far the stream is written and read
static size_t data(const uint8_t *req, uint16_t len, uint8_t *out)
{
	if (len < DATA_HDR)
		return status_only(out, DL_ST_BAD_ARG);
	uint32_t wr, rd, total;
	if (!host_voice_where(&wr, &rd, &total))
		return status_only(out, DL_ST_UNAVAILABLE);	// none begun, or it has gone (sent, stopped, refused)
	if (len > DATA_HDR)
		(void)host_voice_data(get32(&req[1]), &req[DATA_HDR], (uint16_t)(len - DATA_HDR));
	(void)host_voice_where(&wr, &rd, &total);
	out[0] = DL_ST_OK;
	put32(&out[1], wr);
	put32(&out[5], rd);
	return 9u;
}
#endif

size_t debuglink_cmd_voice(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
#if CONFIG_HOST_VOICE
	if (len < 1u)
		return status_only(out, DL_ST_BAD_ARG);
	switch (req[0]) {
	case DL_VOICE_OP_STATUS:
		return status(out, cap);
	case DL_VOICE_OP_BEGIN:
		return cap < 13u ? status_only(out, DL_ST_BAD_ARG) : begin(req, len, out);
	case DL_VOICE_OP_DATA:
		return data(req, len, out);
	case DL_VOICE_OP_GO: {
		uint32_t wr, rd, total;
		if (!host_voice_where(&wr, &rd, &total))
			return status_only(out, DL_ST_UNAVAILABLE);
		host_voice_go();
		return status_only(out, DL_ST_OK);
	}
	case DL_VOICE_OP_CANCEL:
		host_voice_cancel();
		return status_only(out, DL_ST_OK);
	default:
		return status_only(out, DL_ST_BAD_ARG);
	}
#else
	(void)req;
	(void)len;
	(void)cap;
	return status_only(out, DL_ST_UNAVAILABLE);
#endif
}
