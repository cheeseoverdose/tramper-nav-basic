<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The RadioFoundry Authors -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# D-STAR

D-STAR digital voice (DV) from the JARL D-STAR standard, receive only for now, on the air interface
([air-interface.md](air-interface.md)). Switch: `CONFIG_DSTAR`, off while it is being written; the voice goes through
the 2400 bit/s MBE codec ([mbe-2400.md](mbe-2400.md)), which it turns on. Code: `core/dstar/`.

D-STAR is a registered trademark of Icom Incorporated. RadioFoundry is not affiliated with or endorsed by Icom.

| Part | State |
|---|---|
| Frame codec: the radio header (P_FCS, code, interleave, scrambler), the data segment, the slow data's message and header (2, 3) | written, host tested; untested on air |
| Receive on the framer, the engine, the voice into the codec | not written |
| The radio core's mode, what the home screen shows | not written |
| Transmit | not planned yet |

## 1. On air

| Item | Value | Standard |
|---|---|---|
| Modulation | GMSK, 4800 bit/s, one bit a symbol; a 1 is the higher frequency | 3.1, 4.1 |
| Bit order | each byte least significant bit first; the sync patterns as written | 4.1.1 |
| Start | bit sync (1010..., 64 bits), frame sync 111011001010000, the radio header (660 bits) | 4.1.1 |
| Voice frame | 96 bits, 20 ms: 72 bits of voice (the codec's frame with its FEC, not scrambled) and 24 of data | 4.1.2 |
| Resync | the data segment of every 21st frame, from the first: 1010101010 then 1101000 twice; not scrambled | 4.1.2 c |
| End | in place of a voice frame: 32 bits of 1010..., 000100110101111, then 0; not scrambled | 4.1.2 d |

The air interface sees it as a 2-level profile at 4800 symbols/s, Gaussian BT 0.5, 1200 Hz deviation (h = 0.5).

## 2. The radio header (`dstar_header_*`)

| Bytes | Field |
|---|---|
| 0, 1, 2 | flags 1 to 3. Flag 1: data (bit 7), relayed (6), break-in (5), control (4), emergency (3), the function in bits 2-0 |
| 3-10 | the destination repeater (RPT2) |
| 11-18 | the departure repeater (RPT1) |
| 19-26 | the station called (UR; `CQCQCQ` for all) |
| 27-34 | the caller (MY) |
| 35-38 | the caller's suffix |
| 39, 40 | P_FCS, low byte first |

Callsigns are ASCII, space-filled. P_FCS is CRC-CCITT as the HDLC frame check computes it: reflected (0x8408),
preset to ones, the result inverted (the check value of `123456789` is 0x906E). The standard names only the
polynomial; this is the form its reflected polynomial implies (unconfirmed on air, 5).

On air (Ap1 to Ap3), in order:

| Step | What |
|---|---|
| Code | rate 1/2, constraint length 3, G1 = 1 + D + D^2 and G2 = 1 + D^2, the registers cleared; the 41 bytes go in least significant bit first, then two 0 bits: 330 bits in, 660 out, each input bit's G1 output then its G2 |
| Interleave | a matrix 24 rows high: the coded bits go down the columns (27 full columns and a last one of 12), and are sent along the rows. Row r holds coded bits r, r + 24, r + 48 and so on |
| Scrambler | S(x) = x^7 + x^4 + 1, the register all ones at the header's first bit; each bit sent is XORed with it |

The receiver undoes them with soft values: the scrambler flips signs, the interleave places them back, and the
constraint-length-5 Viterbi decoder (`core/fec/conv.h`) decodes them with this code's taps as masks, two input bits
past the tail added with nothing known of them so that its path may end in state 0. When P_FCS fails it tries again
with G2's output first: which output the standard's figure sends first is not certain (5).

Correction: a burst of 24 bits wrong on air always decodes (the interleave spreads it); bits wrong at random, 4 of
660 always, 14 in 98 % of blocks, 24 in 75 % (`dstarTest`).

## 3. Voice frames and the slow data (`dstar_slow_*`)

The data segment of frames 1 to 20 is XORed with the scrambler's first 24 bits from all ones, 0x70 0x4F 0x93 in the
bytes sent. Two segments in a row (frames 1 and 2, 3 and 4, up to 19 and 20) make a block: a mini header and five
bytes. A block whose first half was missed is dropped.

| Mini header | Block |
|---|---|
| 0x40-0x43 | five characters of the 20-character message, block 0 to 3 |
| 0x51-0x55 | the radio header again, 1 to 5 of its bytes in order (a receiver that missed the header gets it here; checked by its P_FCS) |
| 0x31-0x35 | serial data (GPS sentences), 1 to 5 bytes: counted, not read yet |
| 0x66 | nothing |

The voice part goes to the codec as nine bytes, bit a of the frame in bit a % 8 of byte a / 8 (`mbe2400.h`).

## 4. Tests

| Test | What |
|---|---|
| `tests/host/dstarTest.c` | P_FCS against the HDLC check value; the header encoder against a reference written there bit by bit from the standard's words (the register, the matrix written down its columns and read along its rows, the scrambler); decoding clean, through a burst, through random and weak errors, with G2 first; noise never a header; the data mask, the sync and end patterns against their bit strings; the slow data's message, a lone second half, the header again |

## 5. Unconfirmed

Nothing here has met a D-STAR signal yet. What a first on-air header settles: P_FCS's preset and inversion, and
which code output goes first (the decoder tries both).
