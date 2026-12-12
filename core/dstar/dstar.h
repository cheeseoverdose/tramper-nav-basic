// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// Copyright (c) 2026 The Tramper Nav Basic Authors
// D-STAR digital voice on air (docs/spec/dstar.md), from the JARL D-STAR standard: the radio header and its FEC, the
// voice frames and their slow data, and the framer's table for the mode. Bits go on air least significant first in
// each byte; a 1 is the higher frequency (GMSK at 4800 bit/s, one bit a symbol). No RTOS or board call: the host
// tests run all of it.
//
// D-STAR is a registered trademark of Icom Incorporated. This is not affiliated with or endorsed by Icom.
#ifndef RFOUNDRY_DSTAR_H
#define RFOUNDRY_DSTAR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../air/air_framer.h"

// ── The radio header ──
#define DSTAR_HEADER_BYTES	41	// three flags, four callsigns of 8 characters, a suffix of 4, P_FCS
#define DSTAR_HEADER_BITS	660	// on air: 328 bits and 2 tail bits through a rate 1/2 code
#define DSTAR_CALL		8
#define DSTAR_SUFFIX		4
// Flag 1
#define DSTAR_FLAG1_DATA	0x80	// a data transmission, else voice
#define DSTAR_FLAG1_RELAY	0x40	// through a repeater, else direct
#define DSTAR_FLAG1_BREAK	0x20	// break-in
#define DSTAR_FLAG1_CONTROL	0x10	// a control signal
#define DSTAR_FLAG1_URGENT	0x08	// an emergency

// The header's fields, callsigns space-filled without a terminating NUL
typedef struct {
	uint8_t flag[3];
	char rpt2[DSTAR_CALL];		// the destination repeater
	char rpt1[DSTAR_CALL];		// the departure repeater
	char ur[DSTAR_CALL];		// the station called ("CQCQCQ  " for all)
	char my[DSTAR_CALL];		// the caller
	char sfx[DSTAR_SUFFIX];		// the caller's suffix
} dstar_header_t;

// P_FCS: CRC-CCITT as the HDLC frame check is (reflected, preset to ones, the result inverted), sent low byte first
uint16_t dstar_fcs(const uint8_t *p, size_t n);
void dstar_header_pack(const dstar_header_t *h, uint8_t out[DSTAR_HEADER_BYTES]);
// false: the P_FCS doesn't match (h is filled in anyway)
bool dstar_header_unpack(const uint8_t in[DSTAR_HEADER_BYTES], dstar_header_t *h);

// The header on air: 660 bits as 0 / 1 bytes in the order sent (the code, the interleave, the scrambler)
void dstar_header_encode(const uint8_t bytes[DSTAR_HEADER_BYTES], uint8_t bits[DSTAR_HEADER_BITS]);

// The decoder's memory: the soft values, descrambled and back in the code's order as they come in, and the Viterbi
// decoder's decisions
#define DSTAR_HEADER_IN		(DSTAR_HEADER_BITS / 2 + 2)	// the decoder's input bits: 2 more, unseen (dstar.c)
typedef struct {
	int8_t soft[2 * DSTAR_HEADER_IN];
	uint16_t dec[DSTAR_HEADER_IN];
	uint8_t bits[(DSTAR_HEADER_IN + 7) / 8];
	uint16_t n;			// soft values in so far
	uint8_t scr;			// the scrambler's register
} dstar_header_mem_t;

// A header as it comes in: begin, then each soft value in the order received (positive a 1, the size how sure), then
// end: the 41 bytes, true when P_FCS holds. fixed, when not NULL: the coded bits the decoder corrected
void dstar_header_begin(dstar_header_mem_t *m);
void dstar_header_put(dstar_header_mem_t *m, int8_t soft);
bool dstar_header_end(dstar_header_mem_t *m, uint8_t out[DSTAR_HEADER_BYTES], int *fixed);
// All of it at once: 660 soft values in the order received
bool dstar_header_decode(const int8_t soft[DSTAR_HEADER_BITS], uint8_t out[DSTAR_HEADER_BYTES], int *fixed,
			 dstar_header_mem_t *m);

// ── Voice frames ──
#define DSTAR_FRAME_BITS	96	// 20 ms: the voice (a 2400 bit/s MBE frame with its FEC) and 24 bits of data
#define DSTAR_VOICE_BITS	72
#define DSTAR_DATA_BITS		24
#define DSTAR_SUPERFRAME	21	// frames from one sync data segment to the next; the sync's frame is number 0
// The sync's data segment (frame 0), and the data segment's scrambling: bytes in the order sent, bit 0 first
extern const uint8_t dstar_sync_data[3];
extern const uint8_t dstar_data_mask[3];
// The 48 bits that end a transmission, sent in place of a voice frame
#define DSTAR_END_BITS		48
extern const uint8_t dstar_end[6];

// 0 / 1 bits <-> bytes, bit a in bit a % 8 of byte a / 8 (the voice frame's bytes for mbe2400.h are so)
void dstar_bits_to_bytes(const uint8_t *bits, size_t n, uint8_t *out);
void dstar_bytes_to_bits(const uint8_t *in, size_t n, uint8_t *bits);

// ── Slow data: the data segments of frames 1 to 20, two to a block of a mini header and five bytes ──
#define DSTAR_SLOW_TEXT		20	// the message: four blocks of five characters
#define DSTAR_SLOW_MSG		0x40	// mini header: message block (block number 0..3 in the low nibble)
#define DSTAR_SLOW_HEADER	0x50	// the radio header again (bytes in the block in the low nibble)
#define DSTAR_SLOW_DATA		0x30	// serial data (bytes in the block in the low nibble)
#define DSTAR_SLOW_FILL		0x66	// nothing
typedef struct {
	uint8_t block[6];		// the block being put together
	uint8_t frame;			// the frame of its first half (odd), 0 none
	char text[DSTAR_SLOW_TEXT];	// the message, '\0' where not received
	uint8_t text_have;		// its blocks received, bits 0..3
	uint8_t hdr[DSTAR_HEADER_BYTES];	// the header again, as far as received
	uint8_t hdr_n;
	bool hdr_ok;			// ... and whole, its P_FCS good
	uint32_t blocks, data_bytes;	// counters
} dstar_slow_t;

void dstar_slow_reset(dstar_slow_t *s);
// The data segment of frame n (1..20 of the superframe), as received: descrambled and put in its block. True when a
// block finished
bool dstar_slow_put(dstar_slow_t *s, int n, const uint8_t seg[3]);

// ── The framer's table ──
enum { DSTAR_SYNC_HEADER = 1, DSTAR_SYNC_VOICE = 2 };
extern const air_mode_t dstar_air_mode;	// with the receiver (dstar_rx.c), its hooks bound to it

#endif
