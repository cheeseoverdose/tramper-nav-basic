// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// IMA ADPCM (ima_adpcm.h)
#include "hostvoice/ima_adpcm.h"

static const int16_t step_table[89] = {
	7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107,
	118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
	1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894,
	6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
	32767,
};
static const int8_t index_table[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };	// by the code's magnitude bits

void ima_adpcm_init(ima_adpcm_t *s)
{
	s->pred = 0;
	s->index = 0;
}

int16_t ima_adpcm_decode(ima_adpcm_t *s, uint8_t code)
{
	int32_t step = step_table[s->index];
	int32_t diff = step >> 3;
	if (code & 4u)
		diff += step;
	if (code & 2u)
		diff += step >> 1;
	if (code & 1u)
		diff += step >> 2;
	int32_t p = (int32_t)s->pred + ((code & 8u) ? -diff : diff);
	if (p > 32767)
		p = 32767;
	else if (p < -32768)
		p = -32768;
	s->pred = (int16_t)p;
	int32_t i = (int32_t)s->index + index_table[code & 7u];
	s->index = (uint8_t)(i < 0 ? 0 : i > 88 ? 88 : i);
	return s->pred;
}

uint8_t ima_adpcm_encode(ima_adpcm_t *s, int16_t x)
{
	int32_t diff = (int32_t)x - s->pred;
	uint8_t code = 0;
	if (diff < 0) {
		code = 8u;
		diff = -diff;
	}
	int32_t step = step_table[s->index];
	if (diff >= step) {
		code |= 4u;
		diff -= step;
	}
	step >>= 1;
	if (diff >= step) {
		code |= 2u;
		diff -= step;
	}
	step >>= 1;
	if (diff >= step)
		code |= 1u;
	(void)ima_adpcm_decode(s, code);
	return code;
}
