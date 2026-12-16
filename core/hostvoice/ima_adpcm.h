// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// IMA ADPCM, 4 bits a sample (the IMA Digital Audio Technical Working Group's "Recommended Practices for Enhancing
// Digital Audio Compatibility in Multimedia Systems", 1992): each code moves a predicted 16-bit sample by a step from a
// table of 89, and moves the step up or down the table. The decoder and the encoder keep the same state, so an encoder
// that runs the decoder on its own codes tracks the receiving end exactly. No tables beyond the standard's two.
#ifndef RFOUNDRY_IMA_ADPCM_H
#define RFOUNDRY_IMA_ADPCM_H

#include <stdint.h>

typedef struct {
	int16_t pred;	// the last sample
	uint8_t index;	// into the step table, 0-88
} ima_adpcm_t;

// A stream starts from silence: predictor 0, step index 0
void ima_adpcm_init(ima_adpcm_t *s);
// The sample a 4-bit code (0-15) gives, the state moved on
int16_t ima_adpcm_decode(ima_adpcm_t *s, uint8_t code);
// The code for a sample, the state moved on as the decoder's will be
uint8_t ima_adpcm_encode(ima_adpcm_t *s, int16_t x);

#endif
