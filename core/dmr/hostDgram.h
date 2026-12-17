// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
/*
 * Data mode (CONFIG_HOST_DGRAM, docs/spec/host-dgram.md): datagrams for a computer on the cable, over DMR data. The
 * computer asks for it (the debug link's DGRAM POLL) and it stays on while the computer asks again within
 * HOST_DGRAM_KEEP_MS. Meanwhile the radio is the computer's DMR data modem on the channel it is on:
 *
 *   to us     UDP datagrams to the computer behind this radio (IPv4 13.<our ID>, the radio's peripheral network of
 *             TS 102 361-3 5.1.1) wait in a ring for the computer to read, each with its sender and ports. The data
 *             service has answered a confirmed one already (its link ACK) and dropped a sender's repeat
 *   from us   the computer's datagrams go to the computer behind another radio (13.<its ID>) from 13.<our ID>,
 *             through the air queue (dmrAirQueue.h) in the order given: confirmed (the data service's rate for
 *             confirmed IP packets, the link ACK, the tries) or not, each with the computer's tag; how each ended
 *             waits for the computer to read
 *
 * Nothing new goes on the air: these are the IP bearer's packets (docs/spec/dmr-data.md 11, 12), the ones a host on
 * the PPP link sends and gets. Data mode is the same traffic for a host that keeps the port's debug link.
 *
 * The radio task ticks it and hands it the channel's facts and every packet received. The computer's calls come from
 * the host link task; shared state is touched under the data service's lock (dmrDataServiceLock).
 */

#ifndef RFOUNDRY_HOSTDGRAM_H
#define RFOUNDRY_HOSTDGRAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "dmr/dmrData.h"

// A datagram's payload, at most: it fits one transmission with the compressed UDP/IPv4 header or the full one, so the
// compression setting never refuses one (docs/spec/dmr-data.md 12.8)
#define HOST_DGRAM_MAX				(DMR_DATA_IP_MTU - 28)
#define HOST_DGRAM_KEEP_MS			30000u	// data mode ends this long after the computer's last POLL that keeps it
// The datagrams waiting for the computer, octets: each takes its payload and HOST_DGRAM_ENTRY more. Two of ours fit
#define HOST_DGRAM_RING				1280u
#define HOST_DGRAM_ENTRY			11u		// READ's header before a datagram's payload
#define HOST_DGRAM_RESULTS			8		// how ours ended, kept for the computer: the oldest goes when one more comes
#define HOST_DGRAM_RESULT			4u		// READ's octets for one of them
// The air time our data may take at once, and how it comes back: 1 ms for every HOST_DGRAM_AIR_REFILL that pass, so a
// quarter of the time in the long run. A computer gone wrong can't hold the channel. Every data burst of ours counts
// (60 ms each: the datagrams, their tries, our ACKs of the other station's)
#define HOST_DGRAM_AIR_MS			150000
#define HOST_DGRAM_AIR_REFILL		4u
#define HOST_DGRAM_WAIT_MS			10000u	// the oldest of ours refused by the data service this long is dropped
#define HOST_DGRAM_AGE_MS			60000u	// one still queued after this is dropped: the computer has given it up

// SEND's flags
#define HOST_DGRAM_UNCONFIRMED		0x01u	// no link ACK and no tries; ones in a row to one radio share a transmission
#define HOST_DGRAM_LONG_PREAMBLE	0x02u	// 16 preamble CSBKs where they fit: the other radio may be scanning
#define HOST_DGRAM_FLAGS			0x03u
// READ's flags of a datagram heard
#define HOST_DGRAM_RX_CONFIRMED		0x01u	// it came as confirmed data: the sender has our radio's ACK

// Why the channel can't take the computer's datagrams now (hostDgramChannel_t.deny). The radio core decides
enum
{
	HOST_DGRAM_CH_OK,					// it can
	HOST_DGRAM_CH_NOT_DMR,				// not a DMR channel (or DMR isn't running)
	HOST_DGRAM_CH_NOT_SIMPLEX,			// through a repeater, or receive and transmit differ
	HOST_DGRAM_CH_NOT_AMATEUR,			// not in an amateur band
	HOST_DGRAM_CH_TX_DENIED,			// the radio's transmit checks say no (txDeny: which, tx_deny_t)
	HOST_DGRAM_CH_PRIVACY,				// the channel has a privacy key: its data would go encrypted
};

// How SEND went
typedef enum
{
	HOST_DGRAM_QUEUED,					// taken: its end comes with READ
	HOST_DGRAM_OFF,						// data mode is off
	HOST_DGRAM_BAD,						// no payload or too long, not a radio's ID (or ours), unknown flags
	HOST_DGRAM_NOT_OURS,				// its payload doesn't begin with our callsign
	HOST_DGRAM_NO_CALL,					// no callsign set
	HOST_DGRAM_CHANNEL,					// the channel can't take it (hostDgramStatus_t.deny)
	HOST_DGRAM_FULL,					// no room in the air queue now: again shortly
	HOST_DGRAM_NO_AIR,					// the air time is used up for now
} hostDgramSend_t;

// How a datagram of ours ended (READ)
enum
{
	HOST_DGRAM_DELIVERED,				// confirmed: the other radio acknowledged it; unconfirmed: it went on air
	HOST_DGRAM_NOT_DELIVERED,			// no acknowledgment after the tries, or never a clear channel
	HOST_DGRAM_DROPPED,					// never sent (detail: the air queue's airqResult_t)
};

// What the radio task knows about the channel, at every tick
typedef struct
{
	uint32_t ownId;						// our DMR ID on it; 0: none
	uint32_t rxHz;
	uint32_t txHz;
	uint8_t  deny;						// HOST_DGRAM_CH_*
	uint8_t  txDeny;					// with HOST_DGRAM_CH_TX_DENIED: the radio's reason
} hostDgramChannel_t;

typedef struct
{
	bool     on;
	uint8_t  deny;						// HOST_DGRAM_CH_*: why a datagram wouldn't be taken now (0: the channel takes them)
	uint8_t  txDeny;
	uint32_t ownId;
	uint32_t rxHz;
	uint32_t txHz;
	uint16_t ring;						// octets of datagrams waiting for the computer
	uint8_t  queued;					// ours in the air queue, the one being sent included
	uint8_t  results;					// ends of ours waiting for the computer
	uint32_t rxDatagrams;				// heard for the computer
	uint32_t lost;						// ... of those, not kept: no room in the ring
	uint32_t txTaken;					// ours taken
	uint32_t txDelivered;
	uint32_t txFailed;					// not delivered, or dropped
	uint32_t airMs;						// our data's air time since the start (every burst list, 60 ms a burst)
	int32_t  budgetMs;					// the air time left now (0 or less: none)
	uint8_t  tries;						// transmissions of one confirmed datagram at most (the data service's setting)
	uint8_t  blockData;					// octets of a confirmed datagram one block carries: 10 at rate 1/2, 16 at rate
										// 3/4, 22 at rate 1 (the rate the data service sends confirmed IP packets at)
} hostDgramStatus_t;

typedef struct
{
	uint32_t dst;						// the other radio's ID
	uint16_t srcPort;
	uint16_t dstPort;
	uint8_t  flags;						// HOST_DGRAM_UNCONFIRMED, HOST_DGRAM_LONG_PREAMBLE
	uint16_t tag;						// the computer's: comes back with how it ended
	const uint8_t *payload;
	uint16_t length;
} hostDgramOut_t;

// --- The radio task ---
void hostDgramInit(void);
void hostDgramTick(const hostDgramChannel_t *channel, uint32_t nowMs);
// Every packet received, to us or not (dmrDataEnv_t.packet)
void hostDgramPacket(const dmrDataPacket_t *packet);

// --- Any task (the debug link) ---
// What the computer asks of data mode: to end it, to keep it on for HOST_DGRAM_KEEP_MS more, or its status alone
enum { HOST_DGRAM_ASK_OFF, HOST_DGRAM_ASK_ON, HOST_DGRAM_ASK_STATUS };
void hostDgramPoll(uint8_t ask, hostDgramStatus_t *status, uint32_t nowMs);
// What waits for the computer, into out: first how ours ended, oldest first (tag u16, HOST_DGRAM_DELIVERED... u8,
// detail u8), then the datagrams heard, oldest first and each whole (source ID u32, source port u16, destination port
// u16, flags u8, length u16, the payload), as many of each as max holds, little endian. Their counts in *results and
// *datagrams; the octets used returned. The rest wait for the next call
size_t hostDgramRead(uint8_t *out, size_t max, uint8_t *results, uint8_t *datagrams);
// A datagram for the air: checked and queued, or why not (hostDgramSend_t). call: our callsign, which the payload must
// begin with (NULL or empty: none set). *deny: with HOST_DGRAM_CHANNEL, why (HOST_DGRAM_CH_*)
uint8_t hostDgramSend(const hostDgramOut_t *d, const char *call, uint8_t *deny);
// Data mode is on (the status strip's word)
bool hostDgramOn(void);

#endif
