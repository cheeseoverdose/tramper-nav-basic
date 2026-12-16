// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// DL_CMD_PKT (docs/spec/debuglink.md 3.33, docs/spec/packet.md): packet radio for a computer on the cable. POLL keeps
// packet mode on (the radio its 1200 baud modem on the FM channel it is on) and says what it does; READ hands over the
// frames heard; PUT and SEND take a frame for the air, in pieces (a request holds 64 bytes, a frame up to 328). The
// APRS messages list too: MSGS reads it (ours with how they went), MSG_SEND sends one (its "CALL text" put first),
// MSG_READ and MSG_DEL mark one read or delete it. The computer only asks; the radio never sends on the cable unasked.
// Never over the air (7.3). Without CONFIG_PACKET, unavailable.
#include <string.h>
#include "config.h"
#include "hal_time.h"
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#if CONFIG_PACKET
#include "aprs/aprs.h"
#include "aprs/aprs_fmt.h"
#include "aprs/ax25.h"
#endif

static size_t status_only(uint8_t *out, uint8_t value)
{
	out[0] = value;
	return 1u;
}

#if CONFIG_PACKET
#define POLL_FIXED	36u	// POLL's reply up to the callsign's length, the status included

// The frame (or message) being put together: PUT's pieces, then SEND or MSG_SEND takes the first len bytes. The host
// link task's alone
static uint8_t stage[AX25_FRAME_MAX];

static uint16_t get16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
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
	if (len != 2u || req[1] > APRS_PKT_ASK_STATUS || cap < POLL_FIXED + AX25_CALL_LEN + 3u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	aprs_pkt_status_t st;
	aprs_pkt_poll(req[1], &st, hal_millis());
	out[0] = DL_ST_OK;
	out[1] = DL_PKT_VERSION;
	out[2] = (uint8_t)((st.on ? DL_PKT_ON : 0u) | (st.kiss ? DL_PKT_KISS : 0u) | (st.rx ? DL_PKT_RX : 0u) |
			   (st.narrow ? DL_PKT_NARROW : 0u) | (st.sending ? DL_PKT_SENDING : 0u) |
			   (st.msg_pending ? DL_PKT_MSG_PENDING : 0u) | (st.tx_hz != 0 ? DL_PKT_CAN_SEND : 0u));
	put32(&out[3], st.rx_hz);
	put32(&out[7], st.tx_hz);
	out[11] = (uint8_t)st.ring;
	out[12] = (uint8_t)(st.ring >> 8);
	out[13] = st.queued;
	out[14] = st.tokens;
	put32(&out[15], st.rx_frames);
	put32(&out[19], st.tx_frames);
	put32(&out[23], st.tx_failed);
	put32(&out[27], st.lost);
	put32(&out[31], st.msg_serial);
	size_t k = strnlen(st.call, sizeof(st.call) - 1u);
	out[35] = (uint8_t)k;
	memcpy(&out[POLL_FIXED], st.call, k);
	return POLL_FIXED + k;
}

static size_t read_frames(uint16_t len, uint8_t *out, size_t cap)
{
	if (len != 1u || cap < 2u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	uint8_t count;
	size_t n = aprs_pkt_read(&out[2], cap - 2u, &count);
	out[0] = DL_ST_OK;
	out[1] = count;
	return 2u + n;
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

// SEND: the length u16 of the frame put -> how it went (aprs_pkt_result_t)
static size_t send(const uint8_t *req, uint16_t len, uint8_t *out)
{
	size_t n = len == 3u ? get16(&req[1]) : 0u;
	if (n == 0 || n > sizeof(stage)) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	out[0] = DL_ST_OK;
	out[1] = aprs_pkt_send(stage, n, hal_millis());
	return 2u;
}

// One entry of MSGS: state, read, its time u32, its age in seconds u32, then the station, the message number and
// the text, each a length byte and the characters. 0 when it doesn't fit
static size_t msg_entry(const aprs_msg_t *m, uint32_t now, uint8_t *out, size_t cap)
{
	size_t c = strnlen(m->from, sizeof(m->from) - 1u), no = strnlen(m->msgno, sizeof(m->msgno) - 1u);
	size_t t = strnlen(m->text, sizeof(m->text) - 1u);
	size_t need = 10u + 1u + c + 1u + no + 1u + t;
	if (need > cap) {
		return 0;
	}
	out[0] = m->state;
	out[1] = m->read ? 1u : 0u;
	put32(&out[2], m->ms);
	put32(&out[6], (now - m->ms) / 1000u);
	size_t k = 10u;
	out[k++] = (uint8_t)c;
	memcpy(&out[k], m->from, c);
	k += c;
	out[k++] = (uint8_t)no;
	memcpy(&out[k], m->msgno, no);
	k += no;
	out[k++] = (uint8_t)t;
	memcpy(&out[k], m->text, t);
	return k + t;
}

static size_t msgs(uint16_t len, uint8_t *out, size_t cap)
{
	if (len != 1u || cap < 2u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	uint32_t now = hal_millis();
	size_t n = 2u;
	uint8_t count = 0;
	aprs_msg_t m;
	while (aprs_msg_peek(count, &m)) {
		size_t k = msg_entry(&m, now, &out[n], cap - n);
		if (k == 0) {
			break;		// APRS_MESSAGES of them fit in a reply: never here
		}
		n += k;
		count++;
	}
	out[0] = DL_ST_OK;
	out[1] = count;
	return n;
}

// MSG_SEND: options u8 (APRS_MSG_ACK, APRS_MSG_POSITION), the length u16 of the "CALL text" put
static size_t msg_send(const uint8_t *req, uint16_t len, uint8_t *out)
{
	char line[AX25_CALL_LEN + 4 + APRS_MSG_TEXT_MAX + 1];	// "Q1ABC-15 " and the longest text
	size_t n = len == 4u ? get16(&req[2]) : 0u;
	if (n < 3u || n > sizeof(line) - 1u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	memcpy(line, stage, n);
	line[n] = '\0';
	char *text = strchr(line, ' ');
	if (text == NULL || text == line || text[1] == '\0' || strlen(line) != n) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	*text++ = '\0';
	return status_only(out, aprs_send_message_opts(line, text, req[1]) ? DL_ST_OK : DL_ST_REFUSED);
}

// MSG_READ, MSG_DEL: the entry u8 and its time u32, as MSGS gave them (the list may have moved since)
static size_t msg_change(const uint8_t *req, uint16_t len, uint8_t *out, bool del)
{
	aprs_msg_t m;
	if (len != 6u || !aprs_msg_peek(req[1], &m) || m.ms != get32(&req[2])) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	bool ok = del ? aprs_msg_delete(req[1]) : aprs_msg(req[1], &m);
	return status_only(out, ok ? DL_ST_OK : DL_ST_BAD_ARG);
}
#endif

size_t debuglink_cmd_pkt(const uint8_t *req, uint16_t len, uint8_t *out, size_t cap)
{
#if CONFIG_PACKET
	if (len < 1u) {
		return status_only(out, DL_ST_BAD_ARG);
	}
	switch (req[0]) {
	case DL_PKT_OP_POLL:
		return poll(req, len, out, cap);
	case DL_PKT_OP_READ:
		return read_frames(len, out, cap);
	case DL_PKT_OP_PUT:
		return put(req, len, out);
	case DL_PKT_OP_SEND:
		return send(req, len, out);
	case DL_PKT_OP_MSGS:
		return msgs(len, out, cap);
	case DL_PKT_OP_MSG_SEND:
		return msg_send(req, len, out);
	case DL_PKT_OP_MSG_READ:
		return msg_change(req, len, out, false);
	case DL_PKT_OP_MSG_DEL:
		return msg_change(req, len, out, true);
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
