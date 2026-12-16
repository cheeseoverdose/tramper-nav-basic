// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Host stand-in for FreeRTOS.h, for the tests of code that takes memory from the RTOS heap (core/sstv/sstv_rx.c in
// aprsRadioTestSstv): the test defines the two calls and counts them
#ifndef HEAP_STUB_FREERTOS_H
#define HEAP_STUB_FREERTOS_H

#include <stddef.h>

void *pvPortMalloc(size_t n);
void vPortFree(void *p);

#endif
