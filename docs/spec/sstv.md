<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# SSTV

Slow-scan television on an FM channel, on Tools > SSTV: pictures received, shown in gray, and pictures sent: a test
pattern the radio draws, or a picture a computer on the cable hands over (section 6). Built with `CONFIG_SSTV` (needs
`CONFIG_APRS_RX`, whose FM receive audio path it uses, and `CONFIG_UI_COLOR`; sending needs the board's PCM transmit
path, `hal_afsk_t.tx_pcm_start`). Code: `core/sstv/sstv.c` (decoder), `core/sstv/sstv_tx.c` (transmitter and test
patterns), `core/sstv/sstv_rx.c` (the session: the radio task's side, sending, the computer's side),
`core/ui/ui_sstv.c` (screens), `core/debuglink/debuglink_sstv.c` (the cable command, [debuglink.md](debuglink.md)
3.32), the radio core's `sstv_tx_poll` (`core/radio/radio_sm.c`). Which radios build it:
[feature-matrix.md](../feature-matrix.md).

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
| Memory | about 1.4 KB (the decoder or the transmitter, and the queue) from the RTOS heap: the UI allocates it on open and publishes it; the radio task frees it after the screen closed and the receive path is let go. A computer on the cable takes more while it uses it: its picture's ring (2 KB, 6.2) or the forwarded track (1.1 KB, 6.3), never both. No static buffers. The debug link's task holds the scheduler while it reads any of these, and the radio task takes a pointer away before it frees what it points to |
| Receive path | taken on FM while receiving, with no APRS transmission and no hotspot; let go when transmitting or leaving FM. A refused start is retried after 1 s |
| APRS | gives up the receive path while the screen is open (`aprs_radio_t.fm_rx` false) |
| Battery saving | off while SSTV listens (a sleeping receiver tears lines) |
| Queue | 4 rows of 4-bit gray, 4 x 4 ordered dither. A row the UI hasn't taken when the queue is full is lost (black) |
| Status | state (no path, not FM, starting, listening, picture), mode, lines done, how the last picture ended, a picture counter (sending counts too), audio peak in percent; sending: its state (idle, waiting, sending, sent, stopped, refused), mode, where it comes from (the screen's pattern, a computer), lines sent of all, scans sent gray |

## 5. Screen

Tools > SSTV: 3 in a build without the hotspot (`CONFIG_HOTSPOT`), whose number it takes, else no digit and the last
row. `SF_FIELD`.

| Region | Content |
|---|---|
| Top | the status strip and the title |
| Picture | the decoder's rows, or the lines being sent, centered, as wide as the screen (at most 240 px, narrower if the tallest mode wouldn't fit) |
| Line 1 | a badge, then the text. The badge: `TX` filled while the radio sends, `RX` in an outline otherwise. The text: `<mode>  <lines>/<total>` while receiving or sending; `<mode> done` or `<mode> lost` after a picture received; `<mode> sent` or `<mode> stopped` after one sent, until the next picture; `Waiting to send`; `Listening`, `Starting`, `Needs an FM channel`, `This radio can't hear SSTV`, `Waiting for memory` |
| Line 2 | receiving: `Audio` and a bar of the received peak level; sending: what goes out (the pattern's name, or `From the computer`) and a bar of the lines sent |
| Hint | `OK next  # send  Back` (`OK next  Hold OK send  Back` on a board without `#`); sending: `Back stop` |

| Key | Does |
|---|---|
| OK | drops the picture, clears the screen, listens for the next |
| `#` (`ACT_CONTEXT`; a long OK without one) | Send SSTV |
| Back | closes the screen and the receiver; while a picture is asked for or going out, stops it instead (the toast `Stopped`) and the screen stays |

A refused sending says so in a toast: `Can't send on this channel`. Sending starting, ending or refused changes the radio's
view, so the screen is drawn then.

The picture lives only in the frame buffer (a copy would take 19 KB). The screen never clears its own picture rows: its
frames redraw the strips above and below. A frame drawn by anyone else (another screen on top) means the picture is gone,
and the screen starts from black. The palette is the 16 grays; the strip, hint and banners take the nearest gray.

### 5.1 Send SSTV

A list (`SF_LIST`, numbered) over the SSTV screen. Its choices last while the radio is on.

| Row | Value | OK, Left / Right |
|---|---|---|
| 1 Send | the time the channel is keyed, m:ss (with the callsign's FSK ID) | sends: back on the SSTV screen, which shows it going out (`Already sending` when something is) |
| 2 Picture | `Color bars` (default), `Gray steps`, `Grid` | the next, the one before or after |
| 3 Mode | the 11 modes, `Robot 36` by default | as above |
| 4 Monitor | `Off` (default), `On`: the picture heard on the speaker as it goes out (the board's sidetone, `hal_radio_t.tx_tone_side`) | on, off |
| 5 Callsign | Tools > APRS's callsign without its SSID, drawn at the pattern's foot and sent as the FSK ID; `None` | the toast `Set in Tools > APRS` |

## 6. Sending

The radio core keys the channel for it (`pcm_tx_poll`, the path a computer's recording takes too:
[host-voice.md](host-voice.md) 4), as it does for an APRS beacon, and the board's PCM transmit path pulls the audio
from the transmitter as it goes (an interrupt on the radio; the microphone muted, as for APRS's
tones). The transmitter (`sstv_tx.c`): the VIS header, each line period's syncs, porches and scans with the mode's
timing, then the callsign as an FSK ID (as MMSSTV sends it: 0x20, 0x2A, each character less 0x20, 0x01; 6 bits LSB
first, 22 ms a bit, 1900 Hz a one, 2100 Hz a zero). Phase continuous, the time kept in microseconds so it never
drifts, integer only.

| Item | Rule |
|---|---|
| When | asked (the screen's Send, or a computer's GO with its ring full) and the channel clear: idle, no PTT, no hotspot, no monitor, no APRS transmission, no other PCM sending (busy channel lockout waits too). Waited for up to 30 s, then stopped |
| Refused | the board without PCM transmit, not an FM channel, a scan running, or the core's transmit checks (receive only, inhibit, out of band, the battery) |
| Keying | the channel's frequency, bandwidth, the power in use and its transmit tone (a repeater that wants one passes the picture on); the carrier 150 ms before the leader |
| Level | Tools > APRS's level (the deviation APRS tones use) |
| Ends | the last sample (sent); Back, PTT (on the air, or while waiting for the channel), closing the screen, a computer's CANCEL, a computer's stream starved (`SSTV_STARVED` scans in a row), or the mode's length and 3 s (stopped). Then back to receiving |
| Screen | each line sent goes into the row queue as a received row would: the screen shows the picture going out (its luminance) |
| Monitor | on: the board's sidetone (`tx_tone_side`) while it goes out; where it is untested, the radio's hardware page says so |

### 6.1 Test patterns

Drawn by the radio as each scan begins (`sstv_pat_source`), in any mode, with the callsign at the foot in white on
black (`font_5x8` scaled up, 70 % of the band high) when there is one:

| Pattern | Picture |
|---|---|
| Color bars | eight bars (white, yellow, cyan, green, magenta, red, blue, black) over 64 % of the height, 16 gray steps under them, the callsign band from 80 % |
| Gray steps | 16 steps over 55 %, a smooth ramp under them, the callsign band from 80 % |
| Grid | 16 columns and 12 rows of white lines on black (square on a 4:3 screen), a yellow circle and a small red cross in the middle of what is above the callsign band, which starts at 86 % |

### 6.2 A computer's picture

A computer on the cable sends a picture through the radio with DL_CMD_SSTV ([debuglink.md](debuglink.md) 3.32), with
the screen open on the radio. The stream: each line period's scans in sending order, as BEGIN's reply lists them; each
scan's values 0-255 (the luminance, a color, or a color difference: JPEG's full range, 128 for none: R-Y is
128 + (128 R - 107 G - 21 B) / 256, B-Y 128 + (-43 R - 85 G + 128 B) / 256), sent as 6 bits (value x 63 / 255,
rounded), four values to three bytes, the first in the high bits. Robot 36's color difference scan is R-Y on even
picture lines and B-Y on odd ones. The radio keeps the bytes in a ring (`SSTV_RING`, 2 KB) and starts once the computer
says GO and the ring is full (or holds the whole picture). A scan whose bytes aren't there when it begins goes out gray
and its bytes are skipped: the next DATA's reply says where to go on from. A picture not yet sent that gets no new bytes
for 10 s (`SSTV_HOST_IDLE_MS`) is dropped.

The scans are as wide as the mode's picture, the color differences half that, except where the cable couldn't keep up:
Martin 2 at 240, PD 120 at 480 (and 240). At 115200 baud a request carries 59 bytes and its answer comes in turn,
about 80 a second, 4.7 KB/s at best (`tests/host/aprsRadioTest.c` sends every kind at a request each 12.5 ms):

| Mode | Scans in a period | Stream | Bytes a second |
|---|---|---|---|
| Robot 36 | Y 320, R-Y/B-Y 160 | 86400 | 2400 |
| Robot 72 | Y 320, R-Y 160, B-Y 160 | 115200 | 1600 |
| Martin 1 | G 320, B 320, R 320 | 184320 | 1613 |
| Martin 2 | G 240, B 240, R 240 | 138240 | 2381 |
| Scottie 1 | G 320, B 320, R 320 | 184320 | 1681 |
| Scottie 2 | G 320, B 320, R 320 | 184320 | 2593 |
| Scottie DX | G 320, B 320, R 320 | 184320 | 686 |
| PD 50 | Y 320, R-Y 160, B-Y 160, Y 320 | 92160 | 1855 |
| PD 90 | Y 320, R-Y 160, B-Y 160, Y 320 | 92160 | 1024 |
| PD 120 | Y 480, R-Y 240, B-Y 240, Y 480 | 267840 | 2124 |
| PD 180 | Y 640, R-Y 320, B-Y 320, Y 640 | 357120 | 1909 |

### 6.3 The forwarded track

For a computer that decodes the pictures itself, in color (the radio shows grays): what the screen hears and sends, as
the tone's frequency. Heard: the decoder's front end (1), each sample's angle; sent: the transmitter's tone, each
sample's phase step. Two samples averaged to one value, 4000 a second, each 900 Hz + 6.25 Hz x value (0-255:
900-2494 Hz). Blocks of 128 values (32 ms) after an 8-byte header: the first value's number u32 (counted from when the
forwarding began; a gap is values lost, or a part block dropped where the direction turned), flags u8 (1: what the radio
sent), 3 bytes 0. The radio keeps 8 blocks (7 waiting, 224 ms); a block finished with no room is dropped and counted.
A read turns the forwarding on (the radio task takes the memory at its next poll); 2 s without one turns it off, and so
does a computer's BEGIN (BUSY until it has gone). The cable carries 4.3 KB/s of it.

Forwarding the track rather than the audio: 4-bit IMA ADPCM at 8 kHz is the same bytes a second, but its noise on the
fast tones left a clean picture about 16 levels of 255 off on average; the track gives about 2.

## 7. Tests

`tests/host/sstvTest.c`: a transmitter written from the mode specifications (not from the decoder's table) sends every
mode; the rows are checked against the picture sent. Also: the sender's clock at +-300 ppm, 10 dB SNR, a quiet and a
loud level, one sample a call, a header with bad parity, a minute of noise, a picture cut off partway.
`tests/host/sstvTxTest.c`: every mode sent from each pattern and received again by the decoder, clean and at 15 dB SNR;
the length, the VIS, the FSK ID's bits, the preview rows, a source that falls behind, the stream's layout and packing
(`--wav MODE PATTERN FILE` writes one). `aprsRadioTestSstv`: the radio core sending (keying with the channel's tone,
the level, the screen's rows, PTT, Back, a receive only channel, a computer's picture from its ring, a starved stream,
closing the screen while sending), DL_CMD_SSTV end to end (five modes built from BEGIN's layout alone, a request each
12.5 ms, read back by the decoder), and the forwarded track (tones heard, a pattern sent and read back from it).
`uiFlowTest` opens the screen from Tools; `uiSim` renders it (`docs/ux/screens/240x320i10x5/sstv.png`).
