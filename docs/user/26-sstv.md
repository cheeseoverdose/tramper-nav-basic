<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# SSTV pictures

Tools > SSTV shows slow-scan television pictures another station sends on your FM channel, and sends pictures of its
own: a test pattern the radio draws, or a picture from a computer on the programming cable. A picture appears line by
line as it arrives or goes out, in shades of gray, with a badge in front of the line under it: **RX** in an outline
while the radio listens, **TX** filled while it sends. The full description is in [the spec](../spec/sstv.md).

## Receiving a picture

1. Pick the FM channel or VFO frequency the other station sends on.
2. Open Tools > SSTV: **OK**, **6**, **3** on a radio built without the hotspot. With the hotspot SSTV has no number:
   it is the last row, unless a shared zone is waiting, and Up from the top of Tools gets there.
3. Turn the volume up until the Audio bar moves when a signal comes in. The radio's squelch must open for the picture.
4. When a picture starts, its mode and line count show under it. When it ends, the line reads `done` (or `lost` if the
   signal stopped partway). The picture stays until the next one starts.

Press OK to clear the screen and wait for the next picture. Press Back to close SSTV.

## Sending a test pattern

1. Pick an FM channel you may transmit on. The radio sends on it with the channel's transmit tone and the power in
   use, so a repeater that needs a tone passes the picture on.
2. Open Tools > SSTV and press **#** (a long OK on a radio without #). Send SSTV opens.
3. Choose the **Picture** (color bars, gray steps or a grid) and the **Mode** with OK or Left / Right. **Send** shows
   how long the radio will transmit.
4. **Callsign** shows the callsign set in Tools > APRS: it is drawn at the foot of the pattern and sent after it as an
   FSK ID, which most SSTV programs show. Set it there first.
5. Press OK on **Send**. The SSTV screen shows **TX** and the picture going out, line by line. If someone is talking
   on the channel, the radio waits for it to be clear (up to 30 s).

Press Back (or PTT) to stop sending; the screen stays open. When it ends, the line reads `sent` (or `stopped`), and the
radio listens again. **Monitor On** plays the picture on the speaker while it goes out.

The level is Tools > APRS's: the deviation APRS tones use.

## With a computer on the programming cable

With Tools > SSTV open, a computer on the programming cable can send its own pictures through the radio (the radio keys
and shows them as it would a pattern), and can take what the radio hears and sends, to decode the pictures in color and
keep them. The Raspberry Pi kit does both from your phone. Nothing is sent unless the SSTV screen is open on the radio.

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
- Transmitting (PTT or an APRS beacon) during a picture breaks it. While the radio sends a picture it doesn't hear one.
- Opening another screen over SSTV loses the picture on screen; the next picture shows as usual.
- To send a picture to this radio, any SSTV program (a phone app, MMSSTV, QSSTV) can play the audio into another
  radio's microphone. Send your callsign with it.
- Monitor uses the radio's sidetone: if it stays quiet, the picture still goes out.
