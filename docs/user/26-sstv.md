<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# SSTV pictures

Tools > SSTV shows slow-scan television pictures another station sends on your FM channel. The picture appears line by
line as it arrives, in shades of gray. The full description is in [the spec](../spec/sstv.md).

## Receiving a picture

1. Pick the FM channel or VFO frequency the other station sends on.
2. Open Tools > SSTV (the last row, unless a shared zone is waiting; Up from the top of Tools gets there).
3. Turn the volume up until the Audio bar moves when a signal comes in. The radio's squelch must open for the picture.
4. When a picture starts, its mode and line count show under it. When it ends, the line reads `done` (or `lost` if the
   signal stopped partway). The picture stays until the next one starts.

Press OK to clear the screen and wait for the next picture. Press Back to close SSTV.

## Modes

The radio recognizes the mode from the header sent before each picture.

| Mode | Time for a picture |
|---|---|
| Robot 36 | 36 s |
| Robot 72 | 72 s |
| Martin 1 | 114 s |
| Martin 2 | 58 s |
| Scottie 1 | 110 s |
| Scottie 2 | 71 s |
| Scottie DX | 269 s |
| PD 50 | 50 s |
| PD 90 | 90 s |
| PD 120 | 126 s |
| PD 180 | 187 s |

Robot 36 is the fastest. PD 120 and PD 180 are the modes the International Space Station uses for its SSTV events.

## Good to know

- Pictures show in gray: the screen has 16 shades, and color pictures are turned into gray.
- A picture needs its header. A picture already under way when you open the screen isn't shown; wait for the next.
- While SSTV is open, APRS doesn't listen, and battery saving keeps the receiver on.
- Transmitting (PTT or an APRS beacon) during a picture breaks it.
- Opening another screen over SSTV loses the picture on screen; the next picture shows as usual.
- To send a picture to this radio, any SSTV program (a phone app, MMSSTV, QSSTV) can play the audio into another
  radio's microphone. Send your callsign with it.
