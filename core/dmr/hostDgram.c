// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Data mode: datagrams for a computer on the cable, over DMR data (hostDgram.h, docs/spec/host-dgram.md)
#include "config.h"
#if CONFIG_HOST_DGRAM	// the whole file
#include <string.h>
#include "dmr/hostDgram.h"
#include "dmr/dmrAirQueue.h"
#include "dmr/dmrDataService.h"

#define UDP_HEADER		8
#define ID_MAX			16776415u	// a radio's own ID at most: the IDs above it are a system's (gateways, all call)
#define BURST_MS		60u			// one burst of ours on air, with the other slot's time

_Static_assert(HOST_DGRAM_MAX + UDP_HEADER <= DMR_DATA_MAX_PACKET, "a datagram fits the air queue's packet");
_Static_assert(HOST_DGRAM_RING >= 2u * (HOST_DGRAM_ENTRY + HOST_DGRAM_MAX), "the ring holds two of ours");
_Static_assert(HOST_DGRAM_RING >= HOST_DGRAM_ENTRY + DMR_DATA_MAX_PACKET, "the ring holds the longest packet heard");
_Static_assert(HOST_DGRAM_WAIT_MS <= 0xFFFFu && HOST_DGRAM_AGE_MS <= 0xFFFFu, "the air queue's waits are 16 bits");

static bool on;
static uint32_t keepUntil;
static hostDgramChannel_t ch;

// The datagrams heard, oldest at ringAt: each READ's entry as it goes to the computer (HOST_DGRAM_ENTRY octets, then
// the payload). The radio task adds, the computer's READ takes, both under the lock
static uint8_t ring[HOST_DGRAM_RING];
static uint16_t ringAt, ringLen;

// How ours ended, oldest at resultAt
static struct
{
	uint16_t tag;
	uint8_t  code;
	uint8_t  detail;
} results[HOST_DGRAM_RESULTS];
static uint8_t resultAt, resultCount;

static uint32_t rxDatagrams, lost, txTaken, txDelivered, txFailed;

// The air time left (hostDgram.h): what our bursts took off, what the time passed gave back
static int32_t budgetMs = HOST_DGRAM_AIR_MS;
static uint32_t lastBursts, lastTickMs, refillMs;
static bool ticked;

static void ringPut(const uint8_t *data, size_t n)
{
	for (size_t i = 0; i < n; i++)
	{
		ring[(ringAt + ringLen + i) % HOST_DGRAM_RING] = data[i];
	}
	ringLen = (uint16_t)(ringLen + n);
}

static uint8_t ringPeek(uint16_t at)
{
	return ring[(ringAt + at) % HOST_DGRAM_RING];
}

// Under the lock: what waited for a computer that is gone (or new)
static void forget(void)
{
	ringAt = ringLen = 0;
	resultAt = resultCount = 0;
}

// Data mode ends: nothing kept for the computer, and what it queued for the air is dropped unsent
static void end(void)
{
	dmrDataServiceLock();
	on = false;
	forget();
	dmrDataServiceUnlock();
	airqCancelAll(AIRQ_OWNER_HOST_DGRAM);
}

// The radio task: a datagram of ours has ended
static void done(const airqItem_t *item, airqResult_t result)
{
	uint8_t code = (result == AIRQ_SENT) ? HOST_DGRAM_DELIVERED :
				   (result == AIRQ_FAILED) ? HOST_DGRAM_NOT_DELIVERED : HOST_DGRAM_DROPPED;

	dmrDataServiceLock();
	if (code == HOST_DGRAM_DELIVERED)
	{
		txDelivered++;
	}
	else
	{
		txFailed++;
	}
	if (on)// else nobody is left to tell
	{
		if (resultCount == HOST_DGRAM_RESULTS)
		{
			resultAt = (uint8_t)((resultAt + 1u) % HOST_DGRAM_RESULTS);// the oldest goes: the computer didn't read
			resultCount--;
		}
		uint8_t at = (uint8_t)((resultAt + resultCount) % HOST_DGRAM_RESULTS);

		results[at].tag = (uint16_t)item->tag;
		results[at].code = code;
		results[at].detail = (uint8_t)result;
		resultCount++;
	}
	dmrDataServiceUnlock();
}

void hostDgramInit(void)
{
	dmrDataServiceLock();
	on = false;
	forget();
	memset(&ch, 0, sizeof(ch));
	rxDatagrams = lost = txTaken = txDelivered = txFailed = 0;
	budgetMs = HOST_DGRAM_AIR_MS;
	lastBursts = dmrDataServiceTxBursts();
	refillMs = 0;
	ticked = false;
	dmrDataServiceUnlock();
	airqSetDone(AIRQ_OWNER_HOST_DGRAM, done);
}

void hostDgramTick(const hostDgramChannel_t *channel, uint32_t nowMs)
{
	uint32_t bursts = dmrDataServiceTxBursts();
	bool over;

	dmrDataServiceLock();
	ch = *channel;
	// The air time: back at its rate, never above the whole, then less what went on air since the last tick
	refillMs += ticked ? (nowMs - lastTickMs) : 0u;
	ticked = true;
	lastTickMs = nowMs;
	budgetMs += (int32_t)(refillMs / HOST_DGRAM_AIR_REFILL);
	refillMs %= HOST_DGRAM_AIR_REFILL;
	if (budgetMs > HOST_DGRAM_AIR_MS)
	{
		budgetMs = HOST_DGRAM_AIR_MS;
	}
	budgetMs -= (int32_t)((bursts - lastBursts) * BURST_MS);
	lastBursts = bursts;
	if (budgetMs < -HOST_DGRAM_AIR_MS)
	{
		budgetMs = -HOST_DGRAM_AIR_MS;
	}
	over = on && ((int32_t)(nowMs - keepUntil) >= 0);
	dmrDataServiceUnlock();
	if (over)
	{
		end();// the computer stopped asking: unplugged, or its program ended
	}
}

void hostDgramPacket(const dmrDataPacket_t *p)
{
	dmrDataUDP_t udp;
	uint8_t head[HOST_DGRAM_ENTRY];

	// Ours alone: a datagram to this radio's ID, for the computer behind it (13.<our ID>), sent in the clear. The radio's
	// own services are at 12.<our ID>; a group has no computer
	if (!on || p->group || (ch.ownId == 0) || (p->dst != ch.ownId) || p->privacy.encrypted ||
			((p->dpf != DMR_DPF_CONFIRMED) && (p->dpf != DMR_DPF_UNCONFIRMED)) || !dmrDataGetUDP(p, &udp) ||
			(udp.dstIp != dmrDataPeripheralAddress(ch.ownId)) || (udp.length <= 0) || (udp.length > DMR_DATA_MAX_PACKET))
	{
		return;
	}
	head[0] = (uint8_t)p->src;
	head[1] = (uint8_t)(p->src >> 8);
	head[2] = (uint8_t)(p->src >> 16);
	head[3] = 0;
	head[4] = (uint8_t)udp.srcPort;
	head[5] = (uint8_t)(udp.srcPort >> 8);
	head[6] = (uint8_t)udp.dstPort;
	head[7] = (uint8_t)(udp.dstPort >> 8);
	head[8] = (p->dpf == DMR_DPF_CONFIRMED) ? HOST_DGRAM_RX_CONFIRMED : 0u;
	head[9] = (uint8_t)udp.length;
	head[10] = (uint8_t)(udp.length >> 8);
	dmrDataServiceLock();
	rxDatagrams++;
	if (on && (ringLen + sizeof(head) + (size_t)udp.length <= HOST_DGRAM_RING))
	{
		ringPut(head, sizeof(head));
		ringPut(udp.payload, (size_t)udp.length);
	}
	else
	{
		lost++;// the computer isn't reading: this one is gone (a confirmed one's sender has our ACK all the same)
	}
	dmrDataServiceUnlock();
}

void hostDgramPoll(uint8_t ask, hostDgramStatus_t *st, uint32_t nowMs)
{
	if (ask == HOST_DGRAM_ASK_OFF)
	{
		end();
	}
	memset(st, 0, sizeof(*st));
	st->queued = (uint8_t)airqCount(AIRQ_OWNER_HOST_DGRAM);
	st->airMs = dmrDataServiceTxBursts() * BURST_MS;
	st->tries = dmrDataServiceIpTries();
	st->blockData = (uint8_t)dmrDataConfirmedBlockData(dmrDataServiceIpConfirmedRate());
	dmrDataServiceLock();
	if (ask == HOST_DGRAM_ASK_ON)
	{
		if (!on)
		{
			forget();
		}
		on = true;
		keepUntil = nowMs + HOST_DGRAM_KEEP_MS;
	}
	st->on = on;
	st->deny = ch.deny;
	st->txDeny = ch.txDeny;
	st->ownId = ch.ownId;
	st->rxHz = ch.rxHz;
	st->txHz = ch.txHz;
	st->ring = ringLen;
	st->results = resultCount;
	st->rxDatagrams = rxDatagrams;
	st->lost = lost;
	st->txTaken = txTaken;
	st->txDelivered = txDelivered;
	st->txFailed = txFailed;
	st->budgetMs = budgetMs;
	dmrDataServiceUnlock();
}

size_t hostDgramRead(uint8_t *out, size_t max, uint8_t *nResults, uint8_t *nDatagrams)
{
	size_t n = 0;

	*nResults = *nDatagrams = 0;
	dmrDataServiceLock();
	while ((resultCount > 0) && (n + HOST_DGRAM_RESULT <= max))
	{
		out[n++] = (uint8_t)results[resultAt].tag;
		out[n++] = (uint8_t)(results[resultAt].tag >> 8);
		out[n++] = results[resultAt].code;
		out[n++] = results[resultAt].detail;
		resultAt = (uint8_t)((resultAt + 1u) % HOST_DGRAM_RESULTS);
		resultCount--;
		(*nResults)++;
	}
	// Datagrams only once every result has gone: the computer learns how ours ended before it reads the answers
	while ((resultCount == 0) && (ringLen >= HOST_DGRAM_ENTRY) && (*nDatagrams < 255u))
	{
		size_t size = HOST_DGRAM_ENTRY + ((size_t)ringPeek(9) | ((size_t)ringPeek(10) << 8));

		if (n + size > max)
		{
			break;
		}
		for (size_t i = 0; i < size; i++)
		{
			out[n++] = ringPeek((uint16_t)i);
		}
		ringAt = (uint16_t)((ringAt + size) % HOST_DGRAM_RING);
		ringLen = (uint16_t)(ringLen - size);
		(*nDatagrams)++;
	}
	dmrDataServiceUnlock();
	return n;
}

// Station identification: the payload begins with our callsign, and the callsign ends there (ZL1ABC, not ZL1ABCD)
static bool beginsWith(const uint8_t *payload, uint16_t length, const char *call)
{
	size_t k = strlen(call);

	if ((k == 0) || (length < k) || (memcmp(payload, call, k) != 0))
	{
		return false;
	}
	uint8_t c = (length > k) ? payload[k] : 0;

	return !(((c >= '0') && (c <= '9')) || ((c >= 'A') && (c <= 'Z')) || ((c >= 'a') && (c <= 'z')));
}

uint8_t hostDgramSend(const hostDgramOut_t *d, const char *call, uint8_t *deny)
{
	uint8_t udp[UDP_HEADER];

	dmrDataServiceLock();
	bool isOn = on;
	hostDgramChannel_t c = ch;
	int32_t left = budgetMs;

	dmrDataServiceUnlock();
	*deny = HOST_DGRAM_CH_OK;
	if (!isOn)
	{
		return HOST_DGRAM_OFF;
	}
	if ((d->payload == NULL) || (d->length == 0) || (d->length > HOST_DGRAM_MAX) || (d->dst == 0) || (d->dst > ID_MAX) ||
			(d->dst == c.ownId) || ((d->flags & (uint8_t)~HOST_DGRAM_FLAGS) != 0))
	{
		return HOST_DGRAM_BAD;
	}
	if ((call == NULL) || (call[0] == '\0'))
	{
		return HOST_DGRAM_NO_CALL;
	}
	if (!beginsWith(d->payload, d->length, call))
	{
		return HOST_DGRAM_NOT_OURS;
	}
	if (c.deny != HOST_DGRAM_CH_OK)
	{
		*deny = c.deny;
		return HOST_DGRAM_CHANNEL;
	}
	if (left <= 0)
	{
		return HOST_DGRAM_NO_AIR;
	}
	int n = UDP_HEADER + d->length;

	udp[0] = (uint8_t)(d->srcPort >> 8);
	udp[1] = (uint8_t)d->srcPort;
	udp[2] = (uint8_t)(d->dstPort >> 8);
	udp[3] = (uint8_t)d->dstPort;
	udp[4] = (uint8_t)(n >> 8);
	udp[5] = (uint8_t)n;
	udp[6] = 0;// computed with the IPv4 header, where one goes
	udp[7] = 0;
	// From the computer behind us to the one behind dst: both on their radios' peripheral networks
	airqItem_t it = { .kind = AIRQ_IP, .owner = AIRQ_OWNER_HOST_DGRAM, .protocol = DMR_IP_PROTO_UDP,
					  .delivery = (uint8_t)(((d->flags & HOST_DGRAM_UNCONFIRMED) ? DMR_IPS_UNCONFIRMED : DMR_IPS_CONFIRMED) |
										   ((d->flags & HOST_DGRAM_LONG_PREAMBLE) ? 0 : DMR_IPS_FEW_PREAMBLES)),
					  .group = false, .dst = d->dst, .srcIp = DMR_DATA_IP_OUR_PERIPHERAL,
					  .dstIp = dmrDataPeripheralAddress(d->dst), .ttl = DMR_IP_TTL_DEFAULT, .tag = d->tag,
					  .waitMs = HOST_DGRAM_WAIT_MS, .maxAgeMs = HOST_DGRAM_AGE_MS, .data = udp, .length = UDP_HEADER,
					  .tail = d->payload, .tailLength = d->length };

	if (!airqPut(&it))
	{
		return HOST_DGRAM_FULL;
	}
	dmrDataServiceLock();
	txTaken++;
	isOn = on;
	dmrDataServiceUnlock();
	if (!isOn)
	{
		airqCancelAll(AIRQ_OWNER_HOST_DGRAM);// data mode ended while this one was put
	}
	return HOST_DGRAM_QUEUED;
}

bool hostDgramOn(void)
{
	return on;
}

#endif	// CONFIG_HOST_DGRAM
