// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_DGRAM (docs/spec/debuglink.md 3.35, docs/spec/host-dgram.md): data mode, datagrams for a computer on the
// cable over DMR data. POLL keeps data mode on (the radio its DMR data modem on the channel it is on) and says what it
// does; READ hands over how the computer's datagrams ended and the ones heard for it; PUT and SEND take a datagram for
// the air, in pieces (a request holds 64 bytes, a datagram up to HOST_DGRAM_MAX). The computer only asks; the radio
// never sends on the cable unasked. Never over the air (7.3). Without CONFIG_HOST_DGRAM, unavailable.
#include <string.h>
#include "config.h"
#include "hal_time.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#if CONFIG_HOST_DGRAM
#include "aprs/aprs.h"
#include "aprs/ax25.h"
#include "dmr/hostDgram.h"
#endif

static size_t status_only(uint8_t *out, uint8_t value)
{
	out[0] = value;
	return 1u;
}

#if CONFIG_HOST_DGRAM
#define POLL_FIXED	55u	// POLL's reply up to the callsign's length, the status included

// The datagram being put together: PUT's pieces, then SEND takes the first bytes. The host link task's alone
static uint8_t stage[HOST_DGRAM_MAX];

static uint16_t get16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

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

static size_t poll(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
	char call[AX25_CALL_LEN + 1];
	if (len != 2u || req[1] > HOST_DGRAM_ASK_STATUS || cap < POLL_FIXED + sizeof(call)) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	hostDgramStatus_t st;
	hostDgramPoll(req[1], &st, hal_millis());
	size_t k = aprs_own_call(call, sizeof(call)) ? strlen(call) : 0u;
	out[0] = DL_ST_OK;
	out[1] = DL_DGRAM_VERSION;
	out[2] = (uint8_t)((st.on ? DL_DGRAM_ON : 0u) | (st.deny == HOST_DGRAM_CH_OK ? DL_DGRAM_CAN_SEND : 0u) |
			   (st.budgetMs > 0 ? DL_DGRAM_AIR_LEFT : 0u));
	out[3] = st.deny;
	out[4] = st.txDeny;
	put32(&out[5], st.ownId);
	put32(&out[9], st.rxHz);
	put32(&out[13], st.txHz);
	put16(&out[17], st.ring);
	out[19] = st.queued;
	out[20] = st.results;
	put16(&out[21], (uint16_t)HOST_DGRAM_MAX);
	put32(&out[23], st.rxDatagrams);
	put32(&out[27], st.lost);
	put32(&out[31], st.txTaken);
	put32(&out[35], st.txDelivered);
	put32(&out[39], st.txFailed);
	put32(&out[43], st.airMs);
	put32(&out[47], (uint32_t)st.budgetMs);
	out[51] = (uint8_t)HOST_DGRAM_AIR_REFILL;
	out[52] = st.tries;
	out[53] = st.blockData;
	out[54] = (uint8_t)k;
	memcpy(&out[POLL_FIXED], call, k);
	return POLL_FIXED + k;
}

static size_t read_all(uint16_t len, uint8_t *out, size_t cap)
{
	if (len != 1u || cap < 3u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	size_t n = hostDgramRead(&out[3], cap - 3u, &out[1], &out[2]);
	out[0] = DL_ST_OK;
	return 3u + n;
}

// PUT: offset u16, then the bytes
static size_t put(const uint8_t *req, uint16_t len, uint8_t *out)
{
	if (len < 3u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	size_t at = get16(&req[1]), n = len - 3u;
	if (at + n > sizeof(stage)) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	memcpy(&stage[at], &req[3], n);
	return status_only(out, DL_ST_OK);
}

// SEND: the other radio's ID u32, source port u16, destination port u16, flags u8, tag u16, the length u16 of the
// payload put -> how it went (hostDgramSend_t) and, for the channel, why (HOST_DGRAM_CH_*)
static size_t send(const uint8_t *req, uint16_t len, uint8_t *out)
{
	if (len != 14u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	hostDgramOut_t d = { .dst = get32(&req[1]), .srcPort = get16(&req[5]), .dstPort = get16(&req[7]), .flags = req[9],
			     .tag = get16(&req[10]), .payload = stage, .length = get16(&req[12]) };
	if (d.length == 0 || d.length > sizeof(stage)) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	char call[AX25_CALL_LEN + 1];
	bool have = aprs_own_call(call, sizeof(call));
	out[0] = DL_ST_OK;
	out[1] = hostDgramSend(&d, have ? call : NULL, &out[2]);
	return 3u;
}
#endif

size_t debuglink_cmd_dgram(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
#if CONFIG_HOST_DGRAM
	if (len < 1u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	switch (req[0]) {
	case DL_DGRAM_OP_POLL:
		return poll(req, len, out, cap);
	case DL_DGRAM_OP_READ:
		return read_all(len, out, cap);
	case DL_DGRAM_OP_PUT:
		return put(req, len, out);
	case DL_DGRAM_OP_SEND:
		return send(req, len, out);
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
