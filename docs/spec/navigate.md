<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Navigation

Basic handheld GPS navigation in the style of the older outdoor receivers and GPS watches: no map data, only a blank
plot with the track log, the waypoints, courses through them and the way to a target, a trip computer with the day's
sunrise and sunset, and an elevation profile. `CONFIG_NAVIGATE` ([build configuration](../build-config.md)), on by
default with `CONFIG_GPS`. Which radios have it: [feature matrix](../feature-matrix.md).

| Part | Files |
|---|---|
| Geometry and the sun (integer, no libm) | `core/navigate/nav_geo.c` |
| Track log, waypoints, courses, targets, trip computer, the flash area | `core/navigate/navigate.c`, `navigate.h` |
| Fixes from the position service, once a second | `core/navigate/navigate_glue.c` |
| Screens | `core/ui/ui_navigate.c`, through `ui_svc_nav_*` (`core/ui/ui_svc_nav.c`) |
| Tests | `tests/host/navigateTest.c`, the `Nav` flows of `tests/host/uiFlowTest.c` |

## 1. Geometry

Positions are degrees times 10^7 (`position_gps_t`). Distances and bearings use a local flat earth: north
111 195 m a degree, east that times the cosine of the latitude (a table of cosines in 1/16384, one a degree,
interpolated). Longitude differences wrap at 180 degrees. Error: under 0.5 % up to 100 km, which is the plot's
largest scale. Bearings are whole degrees from an arctangent table.

### 1.1 The sun

`nav_sun_times` works out sunrise and sunset with NOAA's sunrise equation (the mean anomaly, the equation of the center,
the ecliptic longitude, solar noon, the declination and the hour angle for the sun's center 0.833 degrees below the
horizon) in integers: angles in 10^-4 degree, sines and cosines interpolated from the cosine table, the arccosine by
bisection. It gives the day whose mean solar noon at the place is nearest to the time passed in; the trip page passes
the clock's noon when a time zone is set (Settings), else the time now. The host test checks it against the same
equation in double precision (within 5 s over five years at latitudes to 60 degrees) and against published times
(within 3 min). Inside the polar circles it says when the sun stays up or down all day.

## 2. The flash area

A board gives the area in its flash map (`hal_flash_map_t.navigate_addr`, `navigate_size`, whole 4 KB sectors, at
least 12). It sits above `openfw_end`, so the CPS and the DMR ID database never write it, and `storage_staging_size`
keeps update staging off it. Without it (`navigate_size` 0) the pages show "No navigation storage" and nothing else
changes.

| Sectors | Content |
|---|---|
| 0 | Header: `TNV1`, layout version 1, sector count, CRC-32. Missing or wrong: sectors 0 to 7 are erased and a header written (the first start) |
| 1 | State log: 128-byte records (`TNS2`, 2.4), CRC-32 last. The newest good one counts. A full sector is erased and the log starts again. The first build's 64-byte `TNST` records are not read: the settings start at their defaults once |
| 2-5 | Waypoints: 512 slots of 32 bytes |
| 6-7 | Courses: 64 slots of 128 bytes |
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
(`storage_sector_write`), so a power cut leaves the old sector or the new one. A deleted waypoint first leaves every
course (2.3): numbers are given again, and the next new waypoint must not join a course by its number.

### 2.2 Track point (16 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | Latitude |
| 4 | 4 | Longitude |
| 8 | 4 | Time |
| 12 | 2 | Altitude |
| 14 | 1 | Flags: `0x7E`, bit 0 set on the first point of a segment |
| 15 | 1 | Check: `0x5A` plus bytes 0 to 14 |

### 2.3 Course slot (128 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | State, as a waypoint's. Programmed last |
| 1 | 1 | Waypoints in it, 0 to 50 |
| 2 | 2 | Number, 1 to 99 |
| 4 | 12 | Name, NUL padded (10 characters shown) |
| 16 | 2 | Check: the sum of bytes 1 to 15 and 18 to 127, XOR `0x5AA5` |
| 18 | 100 | Waypoint numbers, start to end |
| 118 | 10 | `0xFF` |

A course holds waypoint numbers, so a renamed waypoint shows its new name and a moved one its new place. Edits write the
whole course to a free slot, then delete the old one; a full area is compacted as the waypoints are. Courses are read
and written a few bytes at a time, never as one 128-byte buffer: the UI reads them on its small stack.

### 2.4 State record (128 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | `TNS2` |
| 4 | 4 | Sequence |
| 8 | 1 | Flags: bit 0 track log on, 1 magnetic north, 2 Track up, 3 course reversed, 4 the end reached |
| 9 | 1 | Map scale, 0 to 11, 12 Auto zoom |
| 10 | 1 | Target kind: none, waypoint, point, course, TracBack |
| 11 | 1 | Magnetic variation, degrees east (west negative) |
| 12 | 2 | Target number (a waypoint's or a course's) |
| 14 | 12 | Target name (the point gone to) |
| 26 | 8 | Its latitude and longitude |
| 34 | 16 | Odometer, moving and stopped seconds, maximum speed |
| 48 | 4 | Highest and lowest altitude |
| 52 | 4 | The track's first sector sequence (Clear track) |
| 56 | 1 | Time zone, quarter hours from UTC (127: not set) |
| 57 | 1 | The course point gone to |
| 58 | 2 | Its altitude |
| 60 | 8 | Ascent and descent, meters |
| 68 | 6 | TracBack: the track point gone to (sector sequence, slot) |
| 74 | 4 | The way on from it to the end, meters |
| 78 | 12 | The course's name |
| 124 | 4 | CRC-32 of bytes 0 to 123 |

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
| Ascent and descent | from the altitude smoothed (a quarter of each change a fix), counted once it has moved 10 m from where the last count left it: a GPS altitude wanders a few meters standing still |
| Time between fixes | counted up to 5 s |
| Saved | settings and target 2 s after a change, the trip computer every 10 minutes and at power off |

## 4. Waypoints and targets

`navigate_mark` stores the current position under the next free number (its name `001` when none is given);
`navigate_mark_at` stores a point (the map's crosshair) and needs no fix. The target survives a restart. It is one of:

| Target | Point gone to | The end |
|---|---|---|
| Waypoint | the waypoint (it follows renames and goes with a delete) | |
| Point | Back to start (the oldest point of the track, straight) or the map's crosshair | |
| Course | its waypoints in turn, from the start or from the end (reverse); a deleted one is left out | the last point reached |
| TracBack | back along the track, point by point, to its oldest | the oldest point reached |

A course moves on to its next point when the radio comes within 40 m of the one gone to, or passes it within 120 m and
is then nearer the next point than the point gone to is. The housekeeping task keeps the course's points (their places
and the way from each to the end) in RAM while it is followed, and builds them again after a change to the course or
to a waypoint, and after a restart.

TracBack starts from the newest track point at least 60 m from the radio (the oldest when none is that far) and goes
to the next one back at least 60 m on each time the radio comes within 30 m. The way on to the end is the track's
length from the point gone to back to its oldest point: measured 2048 points a pass of the housekeeping task, so a
long track costs no long pause, and unknown (shown as `--`) until then.

A course's next point and its end, and the end of TracBack, are told wherever the radio is: a toast and a beep.

## 5. Screens

| Screen | Content | Keys |
|---|---|---|
| `nav` | Pages Map, Pointer, Trip and Elevation | Left / Right or the knob: page; 1-4: a page; OK: mark; long OK: name, then mark; #: menu; Up / Down on the map: zoom; 5 on the map: the crosshair |
| `nav-menu` | Waypoints, Courses, Mark waypoint, TracBack, Back to start, Stop navigation, Track log on/off, Clear track, Reset trip, Settings, Satellites | digits or OK |
| `nav-wpts` | The 50 nearest waypoints (newest first without a fix) with distance and bearing | OK: go to; #: the waypoint's page |
| `nav-wpt` | Go to, Rename, Delete, and its distance, latitude, longitude, altitude | digits or OK |
| `nav-courses` | New course, then the courses by number with their waypoint counts | OK: follow; #: the course's page |
| `nav-course` | Follow, Follow in reverse, Add waypoint, Rename, Delete, then its waypoints in order with the way from the one before | digits or OK; OK on a waypoint: its actions |
| `nav-course-pt` | Move up, Move down, Take out of the course, Go to | digits or OK |
| `nav-pick` | The waypoints, nearest first, to add one to the course | OK: add it at the end |
| `nav-settings` | North (true, magnetic), Magnetic variation, Map up (north, track), Auto zoom, Time zone | OK: change; on the variation and the time zone Up / Down change and OK ends |
| `nav-confirm` | Yes / No for Clear track, Reset trip and Delete; No is first | |

The map is centered on the radio (else the end of the track, else the target), north up or, with Track up, turned so
the way the radio goes (or last went) is up; a needle shows north. It has 12 scales from 20 m to 100 km for the
64-pixel scale bar; Auto zoom picks the closest one that has the point gone to on the plot (the default with no
target), and Up / Down leave it for a scale of their own. It draws the newest 2048 track points from the flash on
every frame, waypoints as squares with their names (a name is left out where it would cover another text, the radio or
the crosshair), a course's points joined, a dashed line to the point gone to, and the radio as an arrow along its
course (a dot and ring standing still). 5 shows a crosshair, north up: 2 4 6 8 move it a quarter of the plot, the
header gives its distance and bearing from the radio and its coordinates, OK goes to it, a long OK marks a waypoint
there, 5 or Back ends.

The radio has no compass: the pointer's arrow is the bearing to the target less the course over ground, so it needs
movement. Standing still the page shows the bearing in degrees. "Arrived" within 20 m. Time to go uses the speed made
good toward the target (speed times the cosine of the angle off it); under 0.5 km/h it is not shown. On a course or
TracBack two more fields: the way to the end (to the point gone to, then on from it) and the time to the end at the
speed over the ground. With magnetic north set, bearings and headings are shown from it (`313°M`): the true bearing
less the variation entered.

The trip page has the speed, the odometer, the moving and stopped times, the averages, the maximum speed, the daylight
left (till sunset; before sunrise the whole day's) and the day's sunrise and sunset where the radio is: on the clock
with a time zone set, else from now (`in 2:15`, `1:54 ago`). The clock runs on from the last fix.

The elevation page draws the heights over the way: the track's newest 2048 points with the newest at the right, or
while a course is followed its points from its start (when two of them have a height) with the radio where it has
come to. The height range is at least 40 m. Under it: the altitude, the ascent, the descent and the highest altitude.
Displays too small for the plot show the numbers alone.

OK on the GPS page (Tools > Position) puts the navigation pages in its place at the same depth, and Satellites in
their menu goes back. The menu's choices and a waypoint's actions replace the screen they come from, and a course's
page stands in place of the list of courses (Back there puts the list back), so the stack never gets more than two
levels above the pages. Two side key functions: Mark waypoint and Map (the map; on the pages, the next page).

## 6. Limits

| Item | Limit |
|---|---|
| Waypoints | 500, numbers 1 to 999 |
| Courses | 40, numbers 1 to 99, 50 waypoints each |
| Name | 10 characters |
| Track | (sectors - 9) x 255 points always held: a 1 MB area holds 62 985, about 940 km at 15 m |
| RAM | the state with a course's request (about 350 bytes), the followed course's points (600 bytes), the waypoint list's 50 slots and distances (300 bytes), the course list (120 bytes) and the course open with its waypoints' slots (220 bytes) |
