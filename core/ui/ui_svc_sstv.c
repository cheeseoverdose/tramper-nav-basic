// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The Tramper Nav Basic Authors
// SSTV for the UI (ui_svc.h): the receiver and transmitter of core/sstv/sstv_rx.h. The host simulator has its own
#include "config.h"
#if CONFIG_SSTV
#include "ui_svc.h"
#include "sstv/sstv_rx.h"

bool ui_svc_sstv_open(uint16_t out_w)
{
	return sstv_rx_open(out_w);
}

void ui_svc_sstv_close(void)
{
	sstv_rx_close();
}

void ui_svc_sstv_status(sstv_rx_status_t *s)
{
	sstv_rx_status(s);
}

const uint8_t *ui_svc_sstv_row(uint16_t *row)
{
	return sstv_rx_row_peek(row);
}

void ui_svc_sstv_row_done(void)
{
	sstv_rx_row_done();
}

void ui_svc_sstv_restart(void)
{
	sstv_rx_restart();
}

bool ui_svc_sstv_send(uint8_t mode, uint8_t pattern, const char *call, bool monitor)
{
	return sstv_tx_pattern(mode, pattern, call, monitor);
}

void ui_svc_sstv_stop(void)
{
	sstv_tx_cancel();
}
#endif
