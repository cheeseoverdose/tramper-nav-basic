// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// The simulator for a program that runs the calculator alone (tests/host/ballEngine.c; docs/spec/ballistics.md 7.6):
// its stored profile and saved profiles put and read back as the codeplug's settings area holds them, and a weather
// instrument's reading and a position of its own in place of the scripts' ("wx", "gps"). Settings, operations on the
// saved profiles and aims reach it as the radio's do, as sentences: such a program is built with SIM_RADIO_HOST_PORT
// and the radio's host port code (core/ballistics/compass.c, core/ui/ui_svc_compass.c)
#ifndef UI_SIM_BALL_H
#define UI_SIM_BALL_H

#include <stdbool.h>
#include <stdint.h>
#include "ui/ui_svc.h"

// The calculator's stored profile (codeplug settings key 0x000A, docs/spec/ballistics.md 4)
void sim_ball_put(const uint8_t *rec, uint16_t len);
uint16_t sim_ball_get(uint8_t *rec, uint16_t max);
#if CONFIG_BALL_PROFILES
// A saved profile's record (slot 0..UI_BALL_SLOTS-1; len 0: none)
void sim_book_put(uint8_t slot, const uint8_t *rec, uint16_t len);
uint16_t sim_book_get(uint8_t slot, uint8_t *rec, uint16_t max);
#endif
// The weather instrument's reading the calculator gets (NULL: none, not the scripts')
void sim_weather_put(const ui_weather_t *w);
// The position: no GPS, a GPS without a fix, or a fix there (not the scripts' Boston)
void sim_position_put(bool gps, bool fix, int32_t lat_e7, int32_t lon_e7, int16_t alt_m);

#endif
