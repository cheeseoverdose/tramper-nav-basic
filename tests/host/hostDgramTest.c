// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Data mode (core/dmr/hostDgram.c, docs/spec/host-dgram.md) on the real air queue and a fake data service: data mode
// kept on and ending, what a datagram of the computer's must be, what reaches the air queue (addresses, delivery,
// preambles), how each ended, the datagrams heard and which of them are the computer's, a full ring, a computer that
// stopped asking, and the air time; then the debug link's DGRAM (core/debuglink/debuglink_dgram.c) byte for byte.
// radioCoreTest.c (the radioCoreTestDgram build) sends them through the radio core and the real data service.
//
//   ./hostDgramTest --vectors    the wire test's requests and replies in hex: what a computer's own tests of its
//                                DGRAM codec check against (the same bytes this test takes and gives)
#include <stdio.h>
#include <string.h>
#include "debuglink/debuglink.h"
#include "debuglink/debuglink_proto.h"
#include "dmr/hostDgram.h"
#include "dmr/dmrAirQueue.h"
#include "dmr/dmrDataService.h"
#include "dmr/dmr_data_api.h"

static int failures, checks;
#define CHECK(c) do { checks++; if (!(c)) { failures++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

#define OUR_ID		5300001u
#define HOME_ID		5300002u
#define OTHER_ID	5300003u
#define PORT_A		4101u
#define PORT_B		4102u
#define CALL		"ZL1ABC"

// ---- fake data service: what the air queue hands it, finished when the test says ----
static bool pending;
static uint8_t result = DMR_REQ_OK;
static bool refuse;
static uint32_t txBursts;
static struct
{
	uint32_t dst, srcIp, dstIp;
	bool group;
	uint8_t delivery, ttl, protocol;
	int length;
	uint8_t l4[DMR_DATA_MAX_PACKET];
} sent[16];
static int sentCount, chained;

int dmrDataServiceSendIPChain(bool group, uint32_t dst, uint32_t srcIp, uint32_t dstIp, uint8_t ttl,
								const dmrDataChainPacket_t *p, int n)
{
	if (pending || refuse || (n <= 0))
	{
		return 0;
	}
	int k = 0;

	// As the service: unconfirmed packets after an unconfirmed first share its transmission
	do
	{
		if (sentCount < 16)
		{
			sent[sentCount].dst = dst;
			sent[sentCount].group = group;
			sent[sentCount].srcIp = srcIp;
			sent[sentCount].dstIp = dstIp;
			sent[sentCount].ttl = ttl;
			sent[sentCount].protocol = p[k].protocol;
			sent[sentCount].delivery = p[k].delivery;
			sent[sentCount].length = p[k].length;
			memcpy(sent[sentCount].l4, p[k].l4, (size_t)p[k].length);
		}
		sentCount++;
		k++;
	} while (((p[0].delivery & 0x7F) == DMR_IPS_UNCONFIRMED) && (k < n) && ((p[k].delivery & 0x7F) == DMR_IPS_UNCONFIRMED));
	chained += k - 1;
	pending = true;
	return k;
}
int dmrDataServiceSendShortData(bool group, uint32_t dst, uint32_t src, const uint8_t *data, int length, int preambles)
{
	(void)group;
	(void)dst;
	(void)src;
	(void)data;
	(void)length;
	(void)preambles;
	return 0;
}
bool dmrDataServiceIpBusy(void) { return pending; }
uint8_t dmrDataServiceIpResult(void) { return result; }
void dmrDataServiceLock(void) {}
void dmrDataServiceUnlock(void) {}
uint32_t dmrDataServiceTxBursts(void) { return txBursts; }
// As a radio whose modem can't send rate 3/4 has it: confirmed IP packets at rate 1/2, the default tries
static uint8_t confirmedRate = DMR_TYPE_RATE_1_2, confirmedTries = DMR_IPC_TRIES_DEFAULT;
uint8_t dmrDataServiceIpConfirmedRate(void) { return confirmedRate; }
uint8_t dmrDataServiceIpTries(void) { return confirmedTries; }

// ---- the radio task ----
static uint32_t now = 1000;
static hostDgramChannel_t chan = { .ownId = OUR_ID, .rxHz = 433500000u, .txHz = 433500000u, .deny = HOST_DGRAM_CH_OK };
static bool autoDone = true;		// the service finishes what it has at each tick

static void tick(int ms)
{
	for (int t = 0; t < ms; t += 10)
	{
		now += 10;
		if (autoDone)
		{
			pending = false;
		}
		airqTick(chan.ownId, now);
		hostDgramTick(&chan, now);
	}
}

static hostDgramStatus_t st;
static void poll(uint8_t ask)
{
	hostDgramPoll(ask, &st, now);
}

// ---- the computer ----
static uint8_t payload[HOST_DGRAM_MAX + 8];
static uint8_t why;

static int fill(const char *head, int length)
{
	size_t k = strlen(head);

	for (int i = 0; i < length; i++)
	{
		payload[i] = (i < (int)k) ? (uint8_t)head[i] : (uint8_t)(i * 7 + 3);
	}
	return length;
}

static uint8_t sendTo(uint32_t dst, const char *head, int length, uint8_t flags, uint16_t tag, const char *call)
{
	hostDgramOut_t d = { .dst = dst, .srcPort = PORT_A, .dstPort = PORT_B, .flags = flags, .tag = tag,
						 .payload = payload, .length = (uint16_t)fill(head, length) };

	return hostDgramSend(&d, call, &why);
}

static uint8_t out[1024];
static uint8_t nResults, nDatagrams;
static size_t rd(size_t max)
{
	return hostDgramRead(out, max, &nResults, &nDatagrams);
}

static void reset(void)
{
	pending = refuse = false;
	result = DMR_REQ_OK;
	sentCount = chained = 0;
	autoDone = true;
	chan = (hostDgramChannel_t){ .ownId = OUR_ID, .rxHz = 433500000u, .txHz = 433500000u, .deny = HOST_DGRAM_CH_OK };
	airqInit();
	hostDgramInit();
	tick(10);
}

// A datagram as the data service hands it over once received: built by the real encoder, read by the real decoder
static dmrDataPacket_t rxp;
static const dmrDataPacket_t *heard(uint32_t src, uint32_t dst, bool group, uint32_t srcIp, uint32_t dstIp, bool compress,
									uint8_t dpf, const uint8_t *data, int length)
{
	uint8_t l4[8 + HOST_DGRAM_MAX + 64];
	const uint8_t *pdu;
	uint8_t sap;
	int n = 8 + length;

	l4[0] = (uint8_t)(PORT_B >> 8);
	l4[1] = (uint8_t)PORT_B;
	l4[2] = (uint8_t)(PORT_A >> 8);
	l4[3] = (uint8_t)PORT_A;
	l4[4] = (uint8_t)(n >> 8);
	l4[5] = (uint8_t)n;
	l4[6] = l4[7] = 0;
	memcpy(&l4[8], data, (size_t)length);
	int m = dmrDataEncodeIP(group, dst, src, dstIp, srcIp, DMR_IP_TTL_DEFAULT, DMR_IP_PROTO_UDP, l4, n, compress, 77, &pdu,
							&sap);

	CHECK(m > 0);
	CHECK(sap == (compress ? DMR_SAP_UDPIP_COMPRESSION : DMR_SAP_IP));
	memset(&rxp, 0, sizeof(rxp));
	rxp.dpf = dpf;
	rxp.sap = sap;
	rxp.group = group;
	rxp.dst = dst;
	rxp.src = src;
	rxp.length = (uint16_t)m;
	memcpy(rxp.data, pdu, (size_t)m);
	return &rxp;
}

static const dmrDataPacket_t *heardForUs(uint32_t src, bool compress, uint8_t dpf, const uint8_t *data, int length)
{
	return heard(src, OUR_ID, false, dmrDataPeripheralAddress(src), dmrDataPeripheralAddress(OUR_ID), compress, dpf, data,
				 length);
}

static uint32_t le32(const uint8_t *p)
{
	return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint16_t le16(const uint8_t *p)
{
	return (uint16_t)(p[0] | p[1] << 8);
}

// ---- tests ----

// Off until the computer asks; on for HOST_DGRAM_KEEP_MS after each asking; ended by the computer or by its silence
static void testMode(void)
{
	reset();
	poll(HOST_DGRAM_ASK_STATUS);
	CHECK(!st.on && !hostDgramOn());
	CHECK(st.ownId == OUR_ID && st.rxHz == 433500000u && st.txHz == 433500000u && st.deny == HOST_DGRAM_CH_OK);
	CHECK(st.budgetMs == HOST_DGRAM_AIR_MS);
	CHECK(sendTo(HOME_ID, CALL ">", 20, 0, 1, CALL) == HOST_DGRAM_OFF);
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, (const uint8_t *)"ZL1ABC-10>hello", 15));
	CHECK(rd(sizeof(out)) == 0);		// heard with data mode off: not the computer's
	poll(HOST_DGRAM_ASK_STATUS);
	CHECK(st.rxDatagrams == 0 && st.ring == 0);

	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.on && hostDgramOn());
	tick(HOST_DGRAM_KEEP_MS - 100);
	CHECK(hostDgramOn());
	poll(HOST_DGRAM_ASK_ON);			// asked again: 30 s more
	tick(HOST_DGRAM_KEEP_MS - 100);
	CHECK(hostDgramOn());
	poll(HOST_DGRAM_ASK_STATUS);		// the status alone doesn't keep it
	tick(200);
	CHECK(!hostDgramOn());

	poll(HOST_DGRAM_ASK_ON);
	poll(HOST_DGRAM_ASK_OFF);
	CHECK(!st.on && !hostDgramOn());
}

// What the computer's datagram must be, in the order the reasons are given
static void testSendChecks(void)
{
	reset();
	poll(HOST_DGRAM_ASK_ON);
	CHECK(sendTo(HOME_ID, CALL ">", 0, 0, 1, CALL) == HOST_DGRAM_BAD);
	CHECK(sendTo(HOME_ID, CALL ">", HOST_DGRAM_MAX + 1, 0, 1, CALL) == HOST_DGRAM_BAD);
	CHECK(sendTo(0, CALL ">", 20, 0, 1, CALL) == HOST_DGRAM_BAD);
	CHECK(sendTo(16776416u, CALL ">", 20, 0, 1, CALL) == HOST_DGRAM_BAD);	// past a radio's own IDs
	CHECK(sendTo(OUR_ID, CALL ">", 20, 0, 1, CALL) == HOST_DGRAM_BAD);		// ourselves
	CHECK(sendTo(HOME_ID, CALL ">", 20, 0x04, 1, CALL) == HOST_DGRAM_BAD);	// a flag not known
	CHECK(sendTo(HOME_ID, CALL ">", 20, 0, 1, NULL) == HOST_DGRAM_NO_CALL);
	CHECK(sendTo(HOME_ID, CALL ">", 20, 0, 1, "") == HOST_DGRAM_NO_CALL);
	// Station identification: our callsign first, and ending there
	CHECK(sendTo(HOME_ID, "MAIL" CALL, 20, 0, 1, CALL) == HOST_DGRAM_NOT_OURS);
	CHECK(sendTo(HOME_ID, "ZL1ABD>", 20, 0, 1, CALL) == HOST_DGRAM_NOT_OURS);
	CHECK(sendTo(HOME_ID, "ZL1ABCD>", 20, 0, 1, CALL) == HOST_DGRAM_NOT_OURS);
	CHECK(sendTo(HOME_ID, "ZL1AB", 5, 0, 1, CALL) == HOST_DGRAM_NOT_OURS);
	CHECK(sentCount == 0 && airqCount(AIRQ_OWNER_HOST_DGRAM) == 0);
	CHECK(sendTo(HOME_ID, CALL, 6, 0, 2, CALL) == HOST_DGRAM_QUEUED);		// the callsign alone
	CHECK(sendTo(HOME_ID, CALL "-7>", 20, 0, 3, CALL) == HOST_DGRAM_QUEUED);	// with an SSID
	CHECK(sendTo(HOME_ID, CALL " de", 20, 0, 4, CALL) == HOST_DGRAM_QUEUED);
	tick(100);

	// The channel: each reason comes back with the refusal
	static const uint8_t denies[] = { HOST_DGRAM_CH_NOT_DMR, HOST_DGRAM_CH_NOT_SIMPLEX, HOST_DGRAM_CH_NOT_AMATEUR,
									  HOST_DGRAM_CH_TX_DENIED, HOST_DGRAM_CH_PRIVACY };

	for (unsigned i = 0; i < sizeof(denies); i++)
	{
		chan.deny = denies[i];
		chan.txDeny = (denies[i] == HOST_DGRAM_CH_TX_DENIED) ? 9 : 0;
		tick(10);
		why = 0;
		CHECK(sendTo(HOME_ID, CALL ">", 20, 0, 5, CALL) == HOST_DGRAM_CHANNEL);
		CHECK(why == denies[i]);
		poll(HOST_DGRAM_ASK_ON);
		CHECK(st.deny == denies[i] && st.txDeny == chan.txDeny);
	}
	chan.deny = HOST_DGRAM_CH_OK;
	chan.txDeny = 0;
	tick(10);
	CHECK(sendTo(HOME_ID, CALL ">", 20, 0, 6, CALL) == HOST_DGRAM_QUEUED);
	poll(HOST_DGRAM_ASK_STATUS);
	CHECK(st.txTaken == 4);
}

// What reaches the air queue, and so the data service: from the computer behind us to the one behind the other radio
static void testSend(void)
{
	reset();
	poll(HOST_DGRAM_ASK_ON);
	autoDone = false;
	CHECK(sendTo(HOME_ID, CALL ">MAIL", HOST_DGRAM_MAX, 0, 0x1234, CALL) == HOST_DGRAM_QUEUED);
	tick(20);
	CHECK(sentCount == 1);
	CHECK(sent[0].dst == HOME_ID && !sent[0].group && sent[0].protocol == DMR_IP_PROTO_UDP);
	CHECK(sent[0].srcIp == DMR_DATA_IP_OUR_PERIPHERAL);					// 13.<our ID>, whatever our ID is when it goes
	CHECK(sent[0].dstIp == dmrDataPeripheralAddress(HOME_ID));
	CHECK(sent[0].dstIp == (0x0D000000u | HOME_ID));
	CHECK(sent[0].ttl == DMR_IP_TTL_DEFAULT);
	CHECK(sent[0].delivery == (DMR_IPS_CONFIRMED | DMR_IPS_FEW_PREAMBLES));	// the default: confirmed, few preambles
	CHECK(sent[0].length == 8 + HOST_DGRAM_MAX);
	CHECK(sent[0].l4[0] == (PORT_A >> 8) && sent[0].l4[1] == (PORT_A & 0xFF));
	CHECK(sent[0].l4[2] == (PORT_B >> 8) && sent[0].l4[3] == (PORT_B & 0xFF));
	CHECK(((sent[0].l4[4] << 8) | sent[0].l4[5]) == 8 + HOST_DGRAM_MAX);
	CHECK(sent[0].l4[6] == 0 && sent[0].l4[7] == 0);
	CHECK(memcmp(&sent[0].l4[8], payload, HOST_DGRAM_MAX) == 0);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.queued == 1 && st.results == 0);

	// Its end waits for READ: delivered
	pending = false;
	tick(20);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.queued == 0 && st.results == 1 && st.txDelivered == 1);
	CHECK(rd(sizeof(out)) == HOST_DGRAM_RESULT && nResults == 1 && nDatagrams == 0);
	CHECK(le16(&out[0]) == 0x1234 && out[2] == HOST_DGRAM_DELIVERED && out[3] == AIRQ_SENT);
	CHECK(rd(sizeof(out)) == 0 && nResults == 0);

	// The other radio never acknowledged: not delivered
	result = DMR_REQ_FAILED;
	CHECK(sendTo(HOME_ID, CALL ">", 100, HOST_DGRAM_LONG_PREAMBLE, 7, CALL) == HOST_DGRAM_QUEUED);
	tick(20);
	CHECK(sentCount == 2 && sent[1].delivery == DMR_IPS_CONFIRMED);		// the long preamble: the service's own count
	pending = false;
	tick(20);
	CHECK(rd(sizeof(out)) == HOST_DGRAM_RESULT && le16(&out[0]) == 7 && out[2] == HOST_DGRAM_NOT_DELIVERED &&
		  out[3] == AIRQ_FAILED);
	result = DMR_REQ_OK;

	// Unconfirmed ones in a row share a transmission; a confirmed one after them goes alone
	CHECK(sendTo(HOME_ID, CALL ">a", 60, HOST_DGRAM_UNCONFIRMED, 20, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sendTo(HOME_ID, CALL ">b", 60, HOST_DGRAM_UNCONFIRMED, 21, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sendTo(HOME_ID, CALL ">c", 60, 0, 22, CALL) == HOST_DGRAM_QUEUED);
	tick(20);
	CHECK(sentCount == 4 && chained == 1);
	CHECK(sent[2].delivery == (DMR_IPS_UNCONFIRMED | DMR_IPS_FEW_PREAMBLES));
	pending = false;
	tick(20);
	CHECK(sentCount == 5 && sent[4].delivery == (DMR_IPS_CONFIRMED | DMR_IPS_FEW_PREAMBLES));
	pending = false;
	tick(20);
	CHECK(rd(sizeof(out)) == 3 * HOST_DGRAM_RESULT && nResults == 3);
	CHECK(le16(&out[0]) == 20 && le16(&out[4]) == 21 && le16(&out[8]) == 22);	// in the order they ended
	CHECK(out[2] == HOST_DGRAM_DELIVERED && out[6] == HOST_DGRAM_DELIVERED && out[10] == HOST_DGRAM_DELIVERED);
	poll(HOST_DGRAM_ASK_STATUS);
	CHECK(st.txTaken == 5 && st.txDelivered == 4 && st.txFailed == 1);
}

// The air queue's room: three of the longest, then "again shortly"; the service refusing the oldest for 10 s drops it
static void testQueue(void)
{
	reset();
	poll(HOST_DGRAM_ASK_ON);
	autoDone = false;
	refuse = true;						// not a channel it may send on, say
	CHECK(sendTo(HOME_ID, CALL ">1", HOST_DGRAM_MAX, 0, 1, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sendTo(HOME_ID, CALL ">2", HOST_DGRAM_MAX, 0, 2, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sendTo(HOME_ID, CALL ">3", HOST_DGRAM_MAX, 0, 3, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sendTo(HOME_ID, CALL ">4", HOST_DGRAM_MAX, 0, 4, CALL) == HOST_DGRAM_FULL);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.queued == 3 && st.txTaken == 3);
	tick(HOST_DGRAM_WAIT_MS - 200);
	CHECK(rd(sizeof(out)) == 0);
	poll(HOST_DGRAM_ASK_ON);
	tick(400);							// the first has waited its 10 s: dropped unsent; the next's wait starts
	CHECK(rd(sizeof(out)) == HOST_DGRAM_RESULT && le16(&out[0]) == 1 && out[2] == HOST_DGRAM_DROPPED &&
		  out[3] == AIRQ_GAVE_UP);
	refuse = false;
	tick(20);
	CHECK(sentCount == 1 && sent[0].l4[8 + 7] == '2');
	pending = false;
	tick(20);
	pending = false;
	tick(20);
	CHECK(rd(sizeof(out)) == 2 * HOST_DGRAM_RESULT && le16(&out[0]) == 2 && le16(&out[4]) == 3);

	// More ends than the radio keeps for a computer that doesn't read: the oldest go
	autoDone = true;
	for (uint16_t i = 0; i < HOST_DGRAM_RESULTS + 3; i++)
	{
		poll(HOST_DGRAM_ASK_ON);
		CHECK(sendTo(HOME_ID, CALL ">", 30, 0, (uint16_t)(100 + i), CALL) == HOST_DGRAM_QUEUED);
		tick(40);
	}
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.results == HOST_DGRAM_RESULTS);
	CHECK(rd(sizeof(out)) == HOST_DGRAM_RESULTS * HOST_DGRAM_RESULT && nResults == HOST_DGRAM_RESULTS);
	CHECK(le16(&out[0]) == 103 && le16(&out[(HOST_DGRAM_RESULTS - 1) * HOST_DGRAM_RESULT]) == 100 + HOST_DGRAM_RESULTS + 2);
}

// Which datagrams heard are the computer's, and how READ hands them over
static void testReceive(void)
{
	static const char hello[] = "ZL1ABC-10>MAIL hello from home";
	uint8_t big[HOST_DGRAM_MAX];

	reset();
	poll(HOST_DGRAM_ASK_ON);
	for (unsigned i = 0; i < sizeof(big); i++)
	{
		big[i] = (uint8_t)(i * 13 + 1);
	}
	// With the compressed header (SAP 3) and with the full one (SAP 4); confirmed and not
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, (const uint8_t *)hello, (int)strlen(hello)));
	hostDgramPacket(heardForUs(OTHER_ID, false, DMR_DPF_UNCONFIRMED, big, 200));
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.rxDatagrams == 2 && st.lost == 0);
	CHECK(st.ring == 2 * HOST_DGRAM_ENTRY + strlen(hello) + 200);
	size_t n = rd(sizeof(out));

	CHECK(nResults == 0 && nDatagrams == 2 && n == st.ring);
	CHECK(le32(&out[0]) == HOME_ID && le16(&out[4]) == PORT_B && le16(&out[6]) == PORT_A);
	CHECK(out[8] == HOST_DGRAM_RX_CONFIRMED && le16(&out[9]) == strlen(hello));
	CHECK(memcmp(&out[HOST_DGRAM_ENTRY], hello, strlen(hello)) == 0);
	const uint8_t *e = &out[HOST_DGRAM_ENTRY + strlen(hello)];

	CHECK(le32(&e[0]) == OTHER_ID && e[8] == 0 && le16(&e[9]) == 200 && memcmp(&e[HOST_DGRAM_ENTRY], big, 200) == 0);
	CHECK(rd(sizeof(out)) == 0 && nDatagrams == 0);

	// Not the computer's: to the radio itself (12.<our ID>: its own services), to a group, to another radio, a
	// response, one that came encrypted
	hostDgramPacket(heard(HOME_ID, OUR_ID, false, dmrDataIdAddress(false, HOME_ID), dmrDataIdAddress(false, OUR_ID), true,
						  DMR_DPF_CONFIRMED, big, 40));
	hostDgramPacket(heard(HOME_ID, 9, true, dmrDataPeripheralAddress(HOME_ID), dmrDataIdAddress(true, 9), true,
						  DMR_DPF_UNCONFIRMED, big, 40));
	hostDgramPacket(heard(HOME_ID, OTHER_ID, false, dmrDataPeripheralAddress(HOME_ID), dmrDataPeripheralAddress(OTHER_ID),
						  true, DMR_DPF_CONFIRMED, big, 40));
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_RESPONSE, big, 40));
	const dmrDataPacket_t *p = heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, big, 40);

	((dmrDataPacket_t *)p)->privacy.present = ((dmrDataPacket_t *)p)->privacy.encrypted = true;
	((dmrDataPacket_t *)p)->decrypted = true;
	hostDgramPacket(p);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.rxDatagrams == 2 && st.ring == 0);

	// A reply too small for the next one leaves it for a larger; the longest of ours comes whole
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, big, HOST_DGRAM_MAX));
	CHECK(rd(HOST_DGRAM_ENTRY + HOST_DGRAM_MAX - 1) == 0 && nDatagrams == 0);
	CHECK(rd(HOST_DGRAM_ENTRY + HOST_DGRAM_MAX) == HOST_DGRAM_ENTRY + HOST_DGRAM_MAX && nDatagrams == 1);
	CHECK(le16(&out[9]) == HOST_DGRAM_MAX && memcmp(&out[HOST_DGRAM_ENTRY], big, HOST_DGRAM_MAX) == 0);

	// The ring holds two of the longest; a third is lost and counted, and the two come out whole, across the ring's end
	for (int i = 0; i < 3; i++)
	{
		big[0] = (uint8_t)('a' + i);
		hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, big, HOST_DGRAM_MAX));
	}
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.rxDatagrams == 6 && st.lost == 1 && st.ring == 2 * (HOST_DGRAM_ENTRY + HOST_DGRAM_MAX));
	CHECK(rd(sizeof(out)) == HOST_DGRAM_ENTRY + HOST_DGRAM_MAX && nDatagrams == 1);	// one fits a reply's 1024
	CHECK(out[HOST_DGRAM_ENTRY] == 'a' && memcmp(&out[HOST_DGRAM_ENTRY + 1], &big[1], HOST_DGRAM_MAX - 1) == 0);
	CHECK(rd(sizeof(out)) == HOST_DGRAM_ENTRY + HOST_DGRAM_MAX && out[HOST_DGRAM_ENTRY] == 'b');
	CHECK(memcmp(&out[HOST_DGRAM_ENTRY + 1], &big[1], HOST_DGRAM_MAX - 1) == 0);
	CHECK(rd(sizeof(out)) == 0);

	// How ours ended comes first, then what was heard
	CHECK(sendTo(HOME_ID, CALL ">", 30, 0, 9, CALL) == HOST_DGRAM_QUEUED);
	tick(40);
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, (const uint8_t *)hello, 10));
	n = rd(sizeof(out));
	CHECK(nResults == 1 && nDatagrams == 1 && n == HOST_DGRAM_RESULT + HOST_DGRAM_ENTRY + 10);
	CHECK(le16(&out[0]) == 9 && le32(&out[HOST_DGRAM_RESULT]) == HOME_ID);
}

// A computer that stopped asking (unplugged, its program ended): the radio is itself again, with nothing left of it
static void testComputerGone(void)
{
	reset();
	poll(HOST_DGRAM_ASK_ON);
	autoDone = false;
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, (const uint8_t *)"ZL1ABC-10>x", 11));
	CHECK(sendTo(HOME_ID, CALL ">1", 100, 0, 1, CALL) == HOST_DGRAM_QUEUED);	// the service has this one
	tick(20);
	CHECK(sendTo(HOME_ID, CALL ">2", 100, 0, 2, CALL) == HOST_DGRAM_QUEUED);	// these wait behind it
	CHECK(sendTo(HOME_ID, CALL ">3", 100, 0, 3, CALL) == HOST_DGRAM_QUEUED);
	CHECK(sentCount == 1);
	tick(HOST_DGRAM_KEEP_MS);
	CHECK(!hostDgramOn());
	pending = false;					// the one on air ends; the two behind it never go
	tick(100);
	CHECK(sentCount == 1 && airqCount(AIRQ_OWNER_HOST_DGRAM) == 0);
	poll(HOST_DGRAM_ASK_ON);			// a computer again: nothing of the last one's
	CHECK(st.on && st.ring == 0 && st.results == 0 && st.queued == 0);
	CHECK(rd(sizeof(out)) == 0);
	CHECK(st.txTaken == 3 && st.txDelivered == 1 && st.txFailed == 2);	// the counts run on

	// Ended by the computer with one queued: dropped too
	refuse = true;
	CHECK(sendTo(HOME_ID, CALL ">4", 100, 0, 4, CALL) == HOST_DGRAM_QUEUED);
	poll(HOST_DGRAM_ASK_OFF);
	refuse = false;
	tick(40);
	CHECK(sentCount == 1 && airqCount(AIRQ_OWNER_HOST_DGRAM) == 0);
}

// The air time: every data burst of ours takes 60 ms off it, a quarter of the time passing gives back; none left, no
// datagram is taken
static void testAirTime(void)
{
	reset();
	txBursts = 500;						// before data mode: whatever went out earlier doesn't count
	hostDgramInit();
	tick(10);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs == HOST_DGRAM_AIR_MS && st.airMs == 500u * 60u);
	txBursts += 41;						// one of the longest datagrams: 2.46 s
	tick(10);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs == HOST_DGRAM_AIR_MS - 2460 && st.airMs == 541u * 60u);
	tick(4000);							// 4 s off the air: 1 s back
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs == HOST_DGRAM_AIR_MS - 2460 + 1000);
	tick(40000);						// never above the whole
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs == HOST_DGRAM_AIR_MS);

	// 2.5 minutes of bursts in a row: used up, the next datagram refused until some is back
	for (int i = 0; i < 250; i++)
	{
		txBursts += 10;
		tick(600);
		if (i % 40 == 0)
		{
			poll(HOST_DGRAM_ASK_ON);
		}
	}
	poll(HOST_DGRAM_ASK_ON);
	// 600 ms of bursts in every 600 ms: 450 ms a time less (what came back while still full doesn't count)
	CHECK(st.budgetMs <= HOST_DGRAM_AIR_MS - 250 * 450 && st.budgetMs >= HOST_DGRAM_AIR_MS - 250 * 450 - 4);
	txBursts += 2000;					// 2 minutes more (a datagram taken while a little was left, and its tries)
	tick(10);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs < 0);
	CHECK(sendTo(HOME_ID, CALL ">", 30, 0, 1, CALL) == HOST_DGRAM_NO_AIR);
	CHECK(sentCount == 0);
	int32_t owed = -st.budgetMs;

	tick((int)owed * 4 - 400);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs <= 0 && sendTo(HOME_ID, CALL ">", 30, 0, 1, CALL) == HOST_DGRAM_NO_AIR);
	tick(800);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs > 0 && sendTo(HOME_ID, CALL ">", 30, 0, 1, CALL) == HOST_DGRAM_QUEUED);

	// Never owed more than the whole: a radio that sent for an hour is back within 2 x 10 minutes
	txBursts += 60000;
	tick(10);
	poll(HOST_DGRAM_ASK_ON);
	CHECK(st.budgetMs == -HOST_DGRAM_AIR_MS);
	txBursts = 0;
}

// ---- the debug link's DGRAM, byte for byte (docs/spec/debuglink.md 3.35) ----
static char ownCall[12] = CALL;
bool aprs_own_call(char *o, size_t cap)
{
	if (ownCall[0] == '\0')
	{
		return false;
	}
	if (o != NULL)
	{
		snprintf(o, cap, "%s", ownCall);
	}
	return true;
}
uint32_t hal_millis(void) { return now; }

static bool vectors;
static uint8_t reply[1024];

static void vector(const char *name, const uint8_t *b, size_t n)
{
	if (vectors)
	{
		printf("%s ", name);
		for (size_t i = 0; i < n; i++)
		{
			printf("%02x", b[i]);
		}
		printf("\n");
	}
}

// One request, as the computer sends it after the command byte; the reply's length
static size_t ask(const char *name, const uint8_t *req, uint16_t n)
{
	char reqName[40];

	snprintf(reqName, sizeof(reqName), "%s.req", name);
	vector(reqName, req, n);
	size_t k = debuglink_cmd_dgram(req, n, reply, sizeof(reply));

	snprintf(reqName, sizeof(reqName), "%s.rep", name);
	vector(reqName, reply, k);
	return k;
}

static void testWire(void)
{
	static const char text[] = "ZL1ABC-7 TP1 M 1\nHello over DMR";	// 31 octets
	static const uint8_t pollOn[] = { 0x00, 0x01 }, pollStatus[] = { 0x00, 0x02 }, pollOff[] = { 0x00, 0x00 },
						 readAll[] = { 0x01 };
	// SEND: to 5300002 (0x0050DF22), ports 4101 (0x1005) to 4102 (0x1006), flags, tag 0x1234, 31 octets
	static const uint8_t send[] = { 0x03, 0x22, 0xDF, 0x50, 0x00, 0x05, 0x10, 0x06, 0x10, 0x00, 0x34, 0x12, 0x1F, 0x00 };
	static const uint8_t sendUnconfirmedLong[] = { 0x03, 0x22, 0xDF, 0x50, 0x00, 0x05, 0x10, 0x06, 0x10, 0x03, 0x35, 0x12,
												   0x1F, 0x00 };
	uint8_t put[3 + 31] = { 0x02, 0x00, 0x00 };
	size_t n = sizeof(text) - 1;

	txBursts = 0;
	reset();
	now = 5000;
	// POLL, the status alone: off, the channel as it is, every count 0, the whole air time left
	static const uint8_t statusOff[] = {
		0x00, 0x01,							// OK, version 1
		0x06,								// off; the channel takes one; air time left
		0x00, 0x00,							// why, the radio's reason
		0x21, 0xDF, 0x50, 0x00,				// our ID 5300001
		0x60, 0xAF, 0xD6, 0x19,				// receive 433500000 Hz
		0x60, 0xAF, 0xD6, 0x19,				// transmit
		0x00, 0x00, 0x00, 0x00,				// ring, queued, ends waiting
		0x38, 0x02,							// the longest payload, 568
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,	// heard, lost, taken, delivered, failed
		0, 0, 0, 0,							// air time used
		0xF0, 0x49, 0x02, 0x00,				// air time left, 150000 ms
		0x04,								// 1 ms back every 4
		0x04, 0x0A,							// 4 tries of a confirmed one; 10 octets of it a block (rate 1/2)
		0x06, 'Z', 'L', '1', 'A', 'B', 'C',
	};
	CHECK(ask("poll_status", pollStatus, sizeof(pollStatus)) == sizeof(statusOff) && memcmp(reply, statusOff, sizeof(statusOff)) == 0);
	CHECK(ask("send_off", send, sizeof(send)) == 3 && reply[0] == DL_ST_OK && reply[1] == HOST_DGRAM_OFF);
	CHECK(ask("poll_on", pollOn, sizeof(pollOn)) == sizeof(statusOff) && reply[2] == 0x07);
	// The tries and the block follow the data service: rate 3/4 carries 16 octets a block, rate 1 22
	confirmedRate = DMR_TYPE_RATE_3_4;
	confirmedTries = 8;
	CHECK(ask("poll_rate34", pollStatus, sizeof(pollStatus)) == sizeof(statusOff) && reply[52] == 8 && reply[53] == 16);
	confirmedRate = DMR_TYPE_RATE_1;
	CHECK(ask("poll_rate1", pollStatus, sizeof(pollStatus)) == sizeof(statusOff) && reply[53] == 22);
	confirmedRate = DMR_TYPE_RATE_1_2;
	confirmedTries = DMR_IPC_TRIES_DEFAULT;

	// PUT then SEND: one confirmed datagram with the short preamble, queued with its tag
	memcpy(&put[3], text, n);
	CHECK(ask("put", put, (uint16_t)(3 + n)) == 1 && reply[0] == DL_ST_OK);
	autoDone = false;
	CHECK(ask("send", send, sizeof(send)) == 3 && reply[0] == DL_ST_OK && reply[1] == HOST_DGRAM_QUEUED && reply[2] == 0);
	tick(20);
	CHECK(sentCount == 1 && sent[0].dst == HOME_ID && !sent[0].group && sent[0].length == (int)(8 + n));
	CHECK(sent[0].delivery == (DMR_IPS_CONFIRMED | DMR_IPS_FEW_PREAMBLES));
	CHECK(sent[0].l4[0] == 0x10 && sent[0].l4[1] == 0x05 && sent[0].l4[2] == 0x10 && sent[0].l4[3] == 0x06);
	CHECK(memcmp(&sent[0].l4[8], text, n) == 0);
	// ... its end, and a datagram heard, in one READ: the ends first
	txBursts += 9;
	pending = false;
	tick(20);
	hostDgramPacket(heardForUs(HOME_ID, true, DMR_DPF_CONFIRMED, (const uint8_t *)"ZL1ABC-10 TP1 R 1", 17));
	static const uint8_t readBoth[] = {
		0x00, 0x01, 0x01,					// OK, one end, one datagram
		0x34, 0x12, 0x00, 0x00,				// tag 0x1234 delivered, detail AIRQ_SENT
		0x22, 0xDF, 0x50, 0x00,				// from 5300002
		0x06, 0x10, 0x05, 0x10,				// its port 4102, to ours 4101
		0x01,								// it came confirmed
		0x11, 0x00,							// 17 octets
		'Z', 'L', '1', 'A', 'B', 'C', '-', '1', '0', ' ', 'T', 'P', '1', ' ', 'R', ' ', '1',
	};
	CHECK(ask("read", readAll, sizeof(readAll)) == sizeof(readBoth) && memcmp(reply, readBoth, sizeof(readBoth)) == 0);
	static const uint8_t readNone[] = { 0x00, 0x00, 0x00 };
	CHECK(ask("read_none", readAll, sizeof(readAll)) == sizeof(readNone) && memcmp(reply, readNone, sizeof(readNone)) == 0);
	// The counts and the air time after it: 9 bursts, 540 ms, less the little that came back since
	CHECK(ask("poll_after", pollOn, sizeof(pollOn)) == sizeof(statusOff));
	CHECK(reply[2] == 0x07 && le32(&reply[23]) == 1 && le32(&reply[27]) == 0 && le32(&reply[31]) == 1 &&
		  le32(&reply[35]) == 1 && le32(&reply[39]) == 0);
	CHECK(le32(&reply[43]) == 540u && (int32_t)le32(&reply[47]) >= HOST_DGRAM_AIR_MS - 540 &&
		  (int32_t)le32(&reply[47]) <= HOST_DGRAM_AIR_MS - 540 + 10);

	// The flags: unconfirmed, with the long preamble
	CHECK(ask("send_flags", sendUnconfirmedLong, sizeof(sendUnconfirmedLong)) == 3 && reply[1] == HOST_DGRAM_QUEUED);
	tick(20);
	CHECK(sentCount == 2 && sent[1].delivery == DMR_IPS_UNCONFIRMED);
	pending = false;
	tick(20);
	// A channel that can't take one: SEND says why, and so does POLL
	chan.deny = HOST_DGRAM_CH_NOT_SIMPLEX;
	tick(10);
	CHECK(ask("send_channel", send, sizeof(send)) == 3 && reply[1] == HOST_DGRAM_CHANNEL && reply[2] == HOST_DGRAM_CH_NOT_SIMPLEX);
	CHECK(ask("poll_channel", pollOn, sizeof(pollOn)) == sizeof(statusOff) && reply[2] == 0x05 && reply[3] == 2);
	chan.deny = HOST_DGRAM_CH_OK;
	tick(10);
	// No callsign: POLL has none, SEND says so
	ownCall[0] = '\0';
	CHECK(ask("poll_nocall", pollOn, sizeof(pollOn)) == sizeof(statusOff) - 6 && reply[54] == 0);
	CHECK(ask("send_nocall", send, sizeof(send)) == 3 && reply[1] == HOST_DGRAM_NO_CALL);
	snprintf(ownCall, sizeof(ownCall), "%s", CALL);

	// What isn't a request: each answered bad argument, nothing changed
	static const uint8_t badOp[] = { 0x09 }, badAsk[] = { 0x00, 0x03 }, shortSend[] = { 0x03, 0x22, 0xDF },
						 putPast[] = { 0x02, 0x38, 0x02, 0x00 }, sendNone[] = { 0x03, 0x22, 0xDF, 0x50, 0x00, 0x05, 0x10,
						 0x06, 0x10, 0x00, 0x34, 0x12, 0x00, 0x00 }, sendLong[] = { 0x03, 0x22, 0xDF, 0x50, 0x00, 0x05,
						 0x10, 0x06, 0x10, 0x00, 0x34, 0x12, 0x39, 0x02 };
	CHECK(debuglink_cmd_dgram(badOp, sizeof(badOp), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(badOp, 0, reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(badAsk, sizeof(badAsk), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(pollOn, 1, reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(shortSend, sizeof(shortSend), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(putPast, sizeof(putPast), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(sendNone, sizeof(sendNone), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(sendLong, sizeof(sendLong), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	CHECK(debuglink_cmd_dgram(readAll, 2, reply, sizeof(reply)) == 1 && reply[0] == DL_ST_BAD_ARG);
	// A PUT up to the buffer's end is taken (the last octet of the longest payload)
	static const uint8_t putLast[] = { 0x02, 0x37, 0x02, 0x5A };
	CHECK(debuglink_cmd_dgram(putLast, sizeof(putLast), reply, sizeof(reply)) == 1 && reply[0] == DL_ST_OK);

	// POLL 0 ends it
	CHECK(ask("poll_off", pollOff, sizeof(pollOff)) == sizeof(statusOff) && (reply[2] & DL_DGRAM_ON) == 0);
	autoDone = true;
}

int main(int argc, char **argv)
{
	vectors = (argc > 1) && (strcmp(argv[1], "--vectors") == 0);
	if (vectors)
	{
		testWire();
		return failures ? 1 : 0;
	}
	testMode();
	testSendChecks();
	testSend();
	testQueue();
	testReceive();
	testComputerGone();
	testAirTime();
	testWire();
	printf("hostDgramTest: %d checks, %d failed\n", checks, failures);
	return failures ? 1 : 0;
}
