<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# SSTV receive

Slow-scan television pictures received on an FM channel, shown in gray on Tools > SSTV. Built with `CONFIG_SSTV`
(needs `CONFIG_APRS_RX`, whose FM receive audio path it uses, and `CONFIG_UI_COLOR`). Code: `core/sstv/sstv.c`
(decoder), `core/sstv/sstv_rx.c` (the radio task's side), `core/ui/ui_sstv.c` (screen). Which radios build it:
[feature-matrix.md](../feature-matrix.md). Receive only: the radio sends no SSTV.

## 1. Signal

| Item | Value |
|---|---|
| Input | FM receive audio, signed 16-bit PCM at 8 kHz: the board's `hal_afsk_t` receive path, else FM receive audio on the PCM stream (`AUDIO_TAP_FM_RX`), as APRS takes it ([aprs.md](aprs.md) 5) |
| Sync | 1200 Hz |
| Black, white | 1500 Hz, 2300 Hz; gray in between, linear |
| Front end | mix by 1700 Hz, 21-tap 1 kHz low pass (Hamming), phase step between samples = frequency |
| Arithmetic | integer only (no FPU on the CK803S) |

Frequency is held in angle units: the phase step of a sample in 65536ths of a turn, less 1700 Hz's. 1 Hz = 8.192 units.

### 1.1 VIS header

| Part | Tone | Length |
|---|---|---|
| Leader | 1900 Hz | 300 ms |
| Break | 1200 Hz | 10 ms |
| Leader | 1900 Hz | 300 ms |
| Start bit | 1200 Hz | 30 ms |
| 7 data bits, LSB first | 1100 Hz = 1, 1300 Hz = 0 | 30 ms each |
| Parity (even) | as a data bit | 30 ms |
| Stop bit | 1200 Hz | 30 ms |

The decoder arms after 150 ms of leader (gaps under 20 ms allowed, which covers the break). A drop under 1400 Hz starts
a candidate. Each bit is read as the mean frequency over its middle 15 ms. A start bit that isn't a header tone (the
break) drops the candidate and the leader goes on. A wrong parity, an unknown code or a tone out of range drops the
header.

## 2. Modes

Timings from the public mode specifications. Times in ms from the start of the line period.

| Mode | VIS | Picture | Period | Sync | Scans kept |
|---|---|---|---|---|---|
| Robot 36 | 8 | 320 x 240 | 150 | 0, 9 | Y 12 + 88 |
| Robot 72 | 12 | 320 x 240 | 300 | 0, 9 | Y 12 + 138 |
| Martin 1 | 44 | 320 x 256 | 446.446 | 0, 4.862 | G 5.434, B 152.438, R 299.442; 146.432 each |
| Martin 2 | 40 | 320 x 256 | 226.798 | 0, 4.862 | G 5.434, B 79.222, R 153.010; 73.216 each |
| Scottie 1 | 60 | 320 x 256 | 428.22 | 279.48, 9 | G 1.5, B 141.24, R 289.98; 138.24 each |
| Scottie 2 | 56 | 320 x 256 | 277.692 | 179.128, 9 | G 1.5, B 91.064, R 189.628; 88.064 each |
| Scottie DX | 76 | 320 x 256 | 1050.3 | 694.2, 9 | G 1.5, B 348.6, R 704.7; 345.6 each |
| PD 50 | 93 | 320 x 256 | 388.16 | 0, 20 | Y0 22.08, Y1 296.64; 91.52 each |
| PD 90 | 99 | 320 x 256 | 703.04 | 0, 20 | Y0 22.08, Y1 532.8; 170.24 each |
| PD 120 | 95 | 640 x 496 | 508.48 | 0, 20 | Y0 22.08, Y1 386.88; 121.6 each |
| PD 180 | 96 | 640 x 496 | 754.24 | 0, 20 | Y0 22.08, Y1 571.2; 183.04 each |

- Scottie's period starts at the separator before green; its sync is mid-line, before red. A 9 ms start sync follows
  the header once, so the first period starts 9 ms after the stop bit.
- PD sends two picture lines a period: Y0, R-Y, B-Y (shared), Y1.
- Robot's and PD's color difference scans are not read. The picture is luminance only.

## 3. Picture

| Item | Rule |
|---|---|
| Gray | Y as sent; RGB modes 0.299 R + 0.587 G + 0.114 B (77, 150, 29 / 256), summed as each color's scan ends |
| Width | the caller's (at most 240), each output pixel the mean frequency over its share of the scan |
| Rows | lines x width / picture width (shape kept); each row from the first picture line that falls on it |
| Timing | the period's position in 1/256 samples. The end of each sync (smoothed frequency back over 1350 Hz after at least 60 % of the sync's length under it) moves it by half the error, when the error is under 20 ms |
| End | all periods done (`SSTV_END_DONE`), or 12 periods in a row without a sync or with noise (`SSTV_END_LOST`); then back to listening |
| Noise | a period whose mean sample-to-sample frequency jump is over 2400 units. A picture, even at 0 dB SNR, stays under about 1600; squelch noise is near 4000, and forms sync-like dips often enough that syncs alone don't tell |

The sender's clock may be off: the syncs keep the lines straight (tested at +-300 ppm).

## 4. Radio task

`sstv_rx.c`, while the screen is open:

| Item | Rule |
|---|---|
| Memory | about 1 KB (decoder and queue) from the RTOS heap: the UI allocates it on open and publishes it; the radio task frees it after the screen closed and the receive path is let go. No static buffers |
| Receive path | taken on FM while receiving, with no APRS transmission and no hotspot; let go when transmitting or leaving FM. A refused start is retried after 1 s |
| APRS | gives up the receive path while the screen is open (`aprs_radio_t.fm_rx` false) |
| Battery saving | off while SSTV listens (a sleeping receiver tears lines) |
| Queue | 4 rows of 4-bit gray, 4 x 4 ordered dither. A row the UI hasn't taken when the queue is full is lost (black) |
| Status | state (no path, not FM, starting, listening, picture), mode, lines done, how the last picture ended, a picture counter, audio peak in percent |

## 5. Screen

Tools > SSTV (no digit, after Ballistics). `SF_FIELD`.

| Region | Content |
|---|---|
| Top | the status strip and the title |
| Picture | the decoder's rows, centered, as wide as the screen (at most 240 px, narrower if the tallest mode wouldn't fit) |
| Line 1 | `<mode>  <lines>/<total>` while receiving; `<mode> done` or `<mode> lost` after; `Listening`, `Starting`, `Needs an FM channel`, `This radio can't hear SSTV`, `Waiting for memory` |
| Line 2 | `Audio` and a bar of the received peak level |
| Hint | `OK next picture  Back` |

| Key | Does |
|---|---|
| OK | drops the picture, clears the screen, listens for the next |
| Back | closes the screen and the receiver |

The picture lives only in the frame buffer (a copy would take 19 KB). The screen never clears its own picture rows: its
frames redraw the strips above and below. A frame drawn by anyone else (another screen on top) means the picture is gone,
and the screen starts from black. The palette is the 16 grays; the strip, hint and banners take the nearest gray.

## 6. Tests

`tests/host/sstvTest.c`: a transmitter written from the mode specifications (not from the decoder's table) sends every
mode; the rows are checked against the picture sent. Also: the sender's clock at +-300 ppm, 10 dB SNR, a quiet and a
loud level, one sample a call, a header with bad parity, a minute of noise, a picture cut off partway. `uiFlowTest`
opens the screen from Tools; `uiSim` renders it (`docs/ux/screens/240x320i10x5/sstv.png`).
