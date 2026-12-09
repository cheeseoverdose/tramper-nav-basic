<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Navigation

Basic handheld GPS navigation in the style of the older outdoor receivers: no map data, only a blank plot with the
track log, the waypoints and the way to a target. `CONFIG_NAVIGATE` ([build configuration](../build-config.md)),
on by default with `CONFIG_GPS`. Which radios have it: [feature matrix](../feature-matrix.md).

| Part | Files |
|---|---|
| Geometry (integer, no libm) | `core/navigate/nav_geo.c` |
| Track log, waypoints, trip computer, the flash area | `core/navigate/navigate.c`, `navigate.h` |
| Fixes from the position service, once a second | `core/navigate/navigate_glue.c` |
| Screens | `core/ui/ui_navigate.c`, through `ui_svc_nav_*` (`core/ui/ui_svc_nav.c`) |
| Tests | `tests/host/navigateTest.c`, the `Nav` flows of `tests/host/uiFlowTest.c` |

## 1. Geometry

Positions are degrees times 10^7 (`position_gps_t`). Distances and bearings use a local flat earth: north
111 195 m a degree, east that times the cosine of the latitude (a table of cosines in 1/16384, one a degree,
interpolated). Longitude differences wrap at 180 degrees. Error: under 0.5 % up to 100 km, which is the plot's
largest scale. Bearings are whole degrees from an arctangent table.

## 2. The flash area

A board gives the area in its flash map (`hal_flash_map_t.navigate_addr`, `navigate_size`, whole 4 KB sectors, at
least 12). It sits above `openfw_end`, so the CPS and the DMR ID database never write it, and `storage_staging_size`
keeps update staging off it. Without it (`navigate_size` 0) the pages show "No navigation storage" and nothing else
changes.

| Sectors | Content |
|---|---|
| 0 | Header: `TNV1`, layout version 1, sector count, CRC-32. Missing or wrong: sectors 0 to 7 are erased and a header written (the first start) |
| 1 | State log: 64-byte records, CRC-32 last. The newest good one counts. A full sector is erased and the log starts again |
| 2-5 | Waypoints: 512 slots of 32 bytes |
| 6-7 | Spare |
| 8 to the end | Track ring: each sector a 16-byte header and 255 points |

Nothing is erased in a write the UI waits for: the UI queues the request and the housekeeping task does the work on
its next pass (100 ms).

### 2.1 Waypoint slot (32 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | State: `0xFF` empty, `0xA5` used, `0x00` deleted. Programmed last |
| 2 | 2 | Number, 1 to 999 |
| 4 | 12 | Name, NUL padded (10 characters shown) |
| 16 | 4 | Latitude, 10^-7 degrees |
| 20 | 4 | Longitude |
| 24 | 2 | Altitude in meters (`INT16_MIN`: none) |
| 26 | 2 | Check: the sum of bytes 1 to 25 and 28 to 31, XOR `0xA55A` |
| 28 | 4 | Time, seconds since 2000-01-01 UTC |

A delete programs the state byte to `0x00`. A rename writes the new record to a free slot, then deletes the old one.
When no slot is free, the sector with the most deleted slots is rewritten through the storage journal
(`storage_sector_write`), so a power cut leaves the old sector or the new one.

### 2.2 Track point (16 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | Latitude |
| 4 | 4 | Longitude |
| 8 | 4 | Time |
| 12 | 2 | Altitude |
| 14 | 1 | Flags: `0x7E`, bit 0 set on the first point of a segment |
| 15 | 1 | Check: `0x5A` plus bytes 0 to 14 |

A sector header is `TTRK`, the sequence number and its complement. The newest sector has the highest sequence. When the
current sector is full the next one is erased and gets the next sequence, so the ring always holds every sector but
one in full. Clearing the track raises the starting sequence (in the state log) above the current one: the old points
stay in the flash but are never read again, and nothing is erased until the ring reaches them.

## 3. Track log and trip computer

A fix is used when it is new (its UTC time moved) and no older than 5 s.

| Rule | Value |
|---|---|
| A point is logged | 15 m or more from the last one and 2 s or more after it |
| New segment | the first point after start-up or after 60 s without a fix |
| Moving | the GPS speed is 1 km/h or more |
| Odometer | advances in steps of 3 m while moving and 10 m standing, so GPS wander adds nothing |
| Time between fixes | counted up to 5 s |
| Saved | settings and target 2 s after a change, the trip computer every 10 minutes and at power off |

## 4. Waypoints and targets

`navigate_mark` stores the current position under the next free number (its name `001` when none is given). The
target is a waypoint (it follows renames and goes with a delete) or a point (Back to start: the oldest point of the
track). The target survives a restart.

## 5. Screens

| Screen | Content | Keys |
|---|---|---|
| `nav` | Pages Map, Pointer and Trip | Left / Right or the knob: page; 1-3: a page; OK: mark; long OK: name, then mark; #: menu; Up / Down on the map: zoom |
| `nav-menu` | Waypoints, Mark waypoint, Back to start, Stop navigation, Track log on/off, Clear track, Reset trip, Satellites | digits or OK |
| `nav-wpts` | The 50 nearest waypoints (newest first without a fix) with distance and bearing | OK: go to; #: the waypoint's page |
| `nav-wpt` | Go to, Rename, Delete, and its distance, latitude, longitude, altitude | digits or OK |
| `nav-confirm` | Yes / No for Clear track, Reset trip and Delete; No is first | |

The map is north up, centered on the radio (else the end of the track, else the target), at 12 scales from 20 m to
100 km for the 64-pixel scale bar. It draws the newest 2048 track points from the flash on every frame, waypoints as
squares with their names (a name is left out where it would cover another text), a dashed line to the target, and
the radio as an arrow along its course (a dot and ring standing still).

The radio has no compass: the pointer's arrow is the bearing to the target less the course over ground, so it needs
movement. Standing still the page shows the bearing in degrees. "Arrived" within 20 m. Time to go uses the speed made
good toward the target (speed times the cosine of the angle off it); under 0.5 km/h it is not shown.

OK on the GPS page (Tools > Position) puts the navigation pages in its place at the same depth, and Satellites in
their menu goes back. The menu's choices and a waypoint's actions replace the screen they come from, so the stack
never gets more than two levels above the pages. Two side key functions: Mark waypoint and Map (the map; on the
pages, the next page).

## 6. Limits

| Item | Limit |
|---|---|
| Waypoints | 500, numbers 1 to 999 |
| Name | 10 characters |
| Track | (sectors - 9) x 255 points always held: a 1 MB area holds 62 985, about 940 km at 15 m |
| RAM | the state (about 200 bytes) and the waypoint list's 50 slots and distances (300 bytes) |
