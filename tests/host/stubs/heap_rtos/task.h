// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// Host stand-in for task.h, beside FreeRTOS.h here: one thread, so holding the scheduler is nothing
#ifndef HEAP_STUB_TASK_H
#define HEAP_STUB_TASK_H

static inline void vTaskSuspendAll(void) {}
static inline long xTaskResumeAll(void) { return 0; }

#endif
