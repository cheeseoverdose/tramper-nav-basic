// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_SSTV (docs/spec/debuglink.md 3.32): SSTV with a computer on the cable, while Tools > SSTV is open on the radio
// (its user put it there). STATUS says what the screen is doing, receiving or sending. A computer sends a picture
// through the radio: BEGIN with the mode and the callsign (the reply gives the mode's scans in sending order, so the
// computer builds the stream the transmitter takes: core/sstv/sstv_tx.h), DATA a few dozen bytes at a time ahead of
// what goes out, GO once the ring is full; the radio core keys the channel with its transmit checks, power and time
// limit. CANCEL stops a sending, the computer's or the radio's own. TRACK forwards what the screen hears and sends, as
// its frequency track, for a computer that decodes the pictures in color and keeps them (the radio's own screen shows
// grays). Never over the air (7.3). Without CONFIG_SSTV, unavailable.
#include <string.h>
#include "config.h"
#include "hal_time.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#if CONFIG_SSTV
#include "sstv/sstv_rx.h"
#endif

static size_t status_only(uint8_t *out, uint8_t value)
{
	out[0] = value;
	return 1u;
}

#if CONFIG_SSTV
#define STATUS_LEN	35u	// STATUS' reply, the status included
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

static size_t status(uint8_t *out)
{
	sstv_rx_status_t st;
	sstv_rx_status(&st);
	uint32_t wr = 0, rd = 0, total = 0;
	bool host = sstv_host_where(&wr, &rd, &total);
	memset(out, 0, STATUS_LEN);
	out[0] = DL_ST_OK;
	out[1] = DL_SSTV_VERSION;
	out[2] = (uint8_t)((sstv_rx_wanted() ? DL_SSTV_OPEN : 0u) | (host ? DL_SSTV_HOST : 0u));
	out[3] = st.state;
	out[4] = st.mode;
	out[5] = st.picture;
	out[6] = st.end;
	out[7] = st.level;
	put16(&out[8], st.lines);
	put16(&out[10], st.lines_total);
	out[12] = st.tx;
	out[13] = st.tx_mode;
	out[14] = st.tx_from;
	put16(&out[15], st.tx_lines);
	put16(&out[17], st.tx_lines_total);
	put16(&out[19], st.tx_misses);
	put32(&out[21], wr);
	put32(&out[25], rd);
	put32(&out[29], total);
	put16(&out[33], (uint16_t)SSTV_RING);
	return STATUS_LEN;
}

// BEGIN: mode u8, the callsign's length u8 and the callsign (FSK ID; 0: none)
static size_t begin(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	if (len < 3u || len < 3u + req[2] || req[2] > SSTV_TX_CALL_MAX)
		return status_only(out, DL_ST_BAD_ARG);
	char call[SSTV_TX_CALL_MAX + 1];
	memcpy(call, &req[3], req[2]);
	call[req[2]] = '\0';
	for (uint8_t i = 0; i < req[2]; i++) {
		if (call[i] < 0x20 || call[i] > 0x5F)
			return status_only(out, DL_ST_BAD_ARG);	// what the FSK ID can send: space to underscore
	}
	sstv_tx_scan_t scans[SSTV_TX_SCANS_MAX];
	uint16_t periods = 0;
	uint8_t per = 0, n = sstv_tx_layout(req[1], scans, &periods, &per);
	size_t need = 14u + 4u * n;
	if (n == 0 || cap < need)
		return status_only(out, DL_ST_BAD_ARG);
	switch (sstv_host_begin(req[1], call)) {
	case SSTV_HOST_OK:
		break;
	case SSTV_HOST_CLOSED:
		return status_only(out, DL_ST_UNAVAILABLE);	// the screen isn't open on the radio
	case SSTV_HOST_BAD:
		return status_only(out, DL_ST_BAD_ARG);
	default:
		return status_only(out, DL_ST_BUSY);	// something is being sent, or no memory now
	}
	out[0] = DL_ST_OK;
	put32(&out[1], sstv_tx_stream_bytes(req[1]));
	put16(&out[5], (uint16_t)SSTV_RING);
	put16(&out[7], sstv_tx_lines(req[1]));
	put16(&out[9], periods);
	out[11] = per;
	out[12] = n;
	out[13] = 0;	// reserved
	for (uint8_t i = 0; i < n; i++) {
		uint8_t *s = &out[14u + 4u * i];
		s[0] = scans[i].line;
		s[1] = scans[i].what;
		put16(&s[2], scans[i].n);
	}
	return need;
}

// DATA: offset u32 and the bytes from there; the reply says how far the stream is written and read
static size_t data(const uint8_t *req, uint16_t len, uint8_t *out)
{
	if (len < DATA_HDR)
		return status_only(out, DL_ST_BAD_ARG);
	uint32_t wr, rd, total;
	if (!sstv_host_where(&wr, &rd, &total))
		return status_only(out, DL_ST_UNAVAILABLE);	// no BEGIN, or the picture has gone (sent, stopped)
	if (len > DATA_HDR)
		wr = sstv_host_data(get32(&req[1]), &req[DATA_HDR], (uint16_t)(len - DATA_HDR));
	(void)sstv_host_where(&wr, &rd, &total);
	out[0] = DL_ST_OK;
	put32(&out[1], wr);
	put32(&out[5], rd);
	return 9u;
}
#endif

size_t debuglink_cmd_sstv(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
#if CONFIG_SSTV
	if (len < 1u)
		return status_only(out, DL_ST_BAD_ARG);
	switch (req[0]) {
	case DL_SSTV_OP_STATUS:
		return cap < STATUS_LEN ? status_only(out, DL_ST_BAD_ARG) : status(out);
	case DL_SSTV_OP_BEGIN:
		return begin(req, len, out, cap);
	case DL_SSTV_OP_DATA:
		return data(req, len, out);
	case DL_SSTV_OP_GO: {
		uint32_t wr, rd, total;
		if (!sstv_host_where(&wr, &rd, &total))
			return status_only(out, DL_ST_UNAVAILABLE);
		sstv_host_go();
		return status_only(out, DL_ST_OK);
	}
	case DL_SSTV_OP_CANCEL:
		sstv_tx_cancel();
		return status_only(out, DL_ST_OK);
	case DL_SSTV_OP_TRACK: {
		uint16_t lost = 0;
		int n = cap < 4u ? -1 : sstv_track_read(&out[4], cap - 4u, &lost, hal_millis());
		if (n < 0)
			return status_only(out, DL_ST_UNAVAILABLE);	// the screen isn't open
		out[0] = DL_ST_OK;
		out[1] = (uint8_t)n;
		put16(&out[2], lost);
		return 4u + (size_t)n * SSTV_TRK_BLOCK;
	}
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
