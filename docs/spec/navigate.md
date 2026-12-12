<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Navigation

Basic handheld GPS navigation in the style of the older outdoor receivers and GPS watches: a plot with the track log,
the waypoints, courses through them and the way to a target, a trip computer with the day's sunrise and sunset, and an
elevation profile. `CONFIG_NAVIGATE` ([build configuration](../build-config.md)), on by default with `CONFIG_GPS`.
Which radios have it: [feature matrix](../feature-matrix.md). The plot is blank unless the image carries a basemap
(`CONFIG_NAV_BASEMAP`, [section 7](#7-basemap)): one region's sea and lakes, rivers, roads, tramping tracks, towns,
peaks and huts under it.

| Part | Files |
|---|---|
| Geometry and the sun (integer, no libm) | `core/navigate/nav_geo.c` |
| Track log, waypoints, courses, targets, trip computer, the flash area | `core/navigate/navigate.c`, `navigate.h` |
| Fixes from the position service, once a second | `core/navigate/navigate_glue.c` |
| Screens | `core/ui/ui_navigate.c`, through `ui_svc_nav_*` (`core/ui/ui_svc_nav.c`) |
| New Zealand's clock and map grid (`CONFIG_NAV_NZ`, [section 8](#8-new-zealands-clock-and-grid)) | `core/navigate/nav_nz.c`, `nav_nz.h` |
| Basemap: reader, data, generator | `core/navigate/basemap.c`, `basemap.h`, `basemap_data.c` (generated); `tools/gen_basemap.py`, `tools/fetch_basemap_data.py`, the Map data workflow |
| Tests | `tests/host/navigateTest.c`, `tests/host/basemapTest.c`, the `Nav` flows of `tests/host/uiFlowTest.c` |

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
the clock's noon when the clock has a time zone (the one set in Settings, or the build's own: section 8), else the
time now. The host test checks it against the same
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
| 8 to the APRS log | Track ring: each sector a 16-byte header and 255 points |
| The last eighth of the rest (up to 32; none under 2) | APRS log (2.5): other stations' positions, heard direct or through digipeaters |

Nothing is erased in a write the UI waits for: the UI queues the request and the housekeeping task does the work on
its next pass (100 ms).

### 2.1 Waypoint slot (32 bytes)

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | State: `0xFF` empty, `0xA5` used, `0x00` deleted. Programmed last |
| 1 | 1 | Symbol: `0xFF` none, 1 a target, 2 the place a shot was taken from (the hunter's calculator's marks) |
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
| 56 | 1 | Time zone, quarter hours from UTC (127: not set; in a `CONFIG_NAV_NZ` build that is New Zealand's own clock, section 8) |
| 57 | 1 | The course point gone to |
| 58 | 2 | Its altitude |
| 60 | 8 | Ascent and descent, meters |
| 68 | 6 | TracBack: the track point gone to (sector sequence, slot) |
| 74 | 4 | The way on from it to the end, meters |
| 78 | 12 | The course's name |
| 90 | 1 | The track log's spacing, meters (5 to 50; 0xFF in a record from before it: 15) |
| 91 | 1 | The map's panning speed, 1 to 10 (another value, in a record from before it: 4) |
| 92 | 4 | The APRS log's first sector sequence (its Delete; `0xFFFFFFFF` in a record from before it: 0) |
| 96 | 1 | APRS stations: 1 on (0, or `0xFF` from before it: off) |
| 97 | 1 | APRS range, tens of km: 1 to 10 (another value, in a record from before it: 1) |
| 98 | 1 | APRS heard: 1 Simplex (0, or `0xFF` from before it: All) |
| 99 | 1 | Old APRS tracks: 1 on (0, or `0xFF` from before it: off) |
| 100 | 1 | Hunt marks: 1 hidden (0, or `0xFF` from before it: shown) |
| 124 | 4 | CRC-32 of bytes 0 to 123 |

A sector header is `TTRK`, the sequence number and its complement. The newest sector has the highest sequence. When the
current sector is full the next one is erased and gets the next sequence, so the ring always holds every sector but
one in full. Clearing the track raises the starting sequence (in the state log) above the current one: the old points
stay in the flash but are never read again, and nothing is erased until the ring reaches them.

### 2.5 APRS log

Other stations' positions heard on APRS, apart from the track: a ring as the track's in the area's last
sectors, an eighth of what the track would have (31 sectors of a 1 MB area: 5 100 positions held). An area from
before it keeps its header and waypoints; the track loses the points that were in those sectors. Each sector: `TAPR`,
the sequence and its complement (16 bytes), then 170 positions of 24 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | Latitude, longitude, 10^-7 degrees |
| 8 | 4 | When it was heard, as a track point's time |
| 12 | 9 | The callsign with its SSID, NUL padded |
| 21 | 1 | `0x7E` heard direct, `0x7D` through a digipeater (a log from before these has only `0x7E`) |
| 22 | 1 | The course it sent, in 2 degree steps (0-179); `0xFF` none |
| 23 | 1 | Check: `0x5A` plus bytes 0 to 22 |

The APRS receiver (`aprs_set_heard_hook`, [aprs.md](aprs.md)) calls `navigate_aprs_heard` with a station's position
heard on FM, direct (no digipeater marked as used in its path) or through digipeaters, never an iGate's third-party
packet or DMR. It does so when the position moved, when it came direct where it had come only through a digipeater,
or 10 minutes after the station's last one. With APRS stations on, a clock (a fix that carried the time, since
start-up) and the station no more than 100 km (the most APRS range can be) from where the radio was at its last fix,
the position is queued (two at most) and the housekeeping task logs it with the time now and how it came. The log is
kept as the track is: when full, the oldest sector is written over. `navigate_aprs_each` reads it back newest first,
back to a time (the map's last day) or all of it; `navigate_aprs_clear` starts it after the newest, as Clear track
does. Which positions are shown is the screens' choice (section 5), from the settings: the log keeps both kinds, so
a change applies to what it holds.

## 3. Track log and trip computer

A fix is used when it is new (its UTC time moved) and no older than 5 s.

| Rule | Value |
|---|---|
| A point is logged | the spacing set (Track spacing: 5 to 50 m in steps of 5, 15 by default) or more from the last one, and 2 s or more after it. Under the GPS's wander (a few meters) a close spacing also logs points standing still |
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

### 4.1 Deleting in bulk

Queued for the housekeeping task as the other requests are, each false without the area or while the same one waits:

| Request | Does |
|---|---|
| `navigate_course_clear` | Every course: their two sectors erased |
| `navigate_wpt_clear` | Every waypoint and every course (a course is a list of them): the course sectors erased first, then the waypoint sectors, so a cut in between leaves waypoints in no course. The numbers start again at 1; a waypoint or course gone to stops |
| `navigate_track_clear` | The track ([2.4](#24-state-record-128-bytes)) |
| `navigate_wpt_trim` | The `NAV_TRIM_WPTS` (50) oldest waypoints by the time they were marked, then by number, each as a delete |
| `navigate_track_trim` | The oldest quarter of the track's sectors (at least one, never the one being filled): the track starts further on, as a clear starts it after the newest. TracBack on that part ends at its next step |
| `navigate_aprs_trim` | The oldest quarter of the APRS log's sectors, as the track's |
| `navigate_aprs_clear` | The whole APRS log (2.5) |

## 5. Screens

| Screen | Content | Keys |
|---|---|---|
| `nav` | Pages Map, Pointer, Trip, Elevation, and APRS with APRS stations on | Left / Right or the knob: page; Up / Down: zoom on the map, else page; OK: mark; long OK: name, then mark; #: menu; on the map 2 4 6 8: move it, 5: back on the radio, 7 / 9: the panning speed down / up |
| `nav-menu` | Waypoints, Courses, Mark waypoint, TracBack, Back to start, Stop navigation, Track log on/off, Clear track, Reset trip, Settings, Satellites (no digit) | digits or OK |
| `nav-wpts` | The 50 nearest waypoints (newest first without a fix) with distance and bearing | OK: go to; #: the waypoint's page |
| `nav-wpt` | Go to, Rename, Delete, and its distance, latitude, longitude, altitude | digits or OK |
| `nav-courses` | New course, then the courses by number with their waypoint counts | OK: follow; #: the course's page |
| `nav-course` | Follow, Follow in reverse, Add waypoint, Rename, Delete, then its waypoints in order with the way from the one before | digits or OK; OK on a waypoint: its actions |
| `nav-course-pt` | Move up, Move down, Take out of the course, Go to | digits or OK |
| `nav-pick` | The waypoints, nearest first, to add one to the course | OK: add it at the end |
| `nav-settings` | North (true, magnetic), Magnetic variation, Map up (north, track), Auto zoom, Time zone (`Not set` at first; `NZ time` in a `CONFIG_NAV_NZ` build, section 8), Track spacing, APRS stations (on, off; dimmed in an area with no room for the log), APRS heard (All, Simplex), APRS range (10 to 100 km in steps of 10; 10 at first), Old APRS tracks (off: the last day's; on: every position logged). The last three are dimmed, and refused with "APRS stations off", while APRS stations is off. With the hunter's calculator, Hunt marks (shown, hidden) | OK: change; on the variation, the time zone, the spacing and the range Up / Down change and OK ends |
| `nav-memory` | Settings > My radio > Memory: what is free (waypoints and courses left, the track's free share and about how far it logs at its spacing), and the APRS log's free share; then Delete waypoints (the courses go too), Delete courses, Delete track, Delete APRS tracks | digits or OK: each asks first |
| `nav-full` | The alert when nearly full: the track log or the APRS log at 99% of what it holds, or 495 of the 500 waypoints. Do not delete (first), a dim line under it with what that leaves (the track writes over its oldest points; marking stops at 500), Delete old track (`navigate_track_trim`), Delete old waypoints (`navigate_wpt_trim`), Delete old APRS (`navigate_aprs_trim`), Delete all (asks first; the APRS log too) | digits or OK; Back: do not delete |
| `nav-confirm` | Yes / No for Clear track, Reset trip, Delete, and Memory's and the alert's deletes; No is first | |

The map is centered on the radio (else the end of the track, else the target), north up or, with Track up, turned so the
way the radio goes (or last went) is up; a needle shows north. It has 12 scales from 20 m to 100 km for the 64-pixel
scale bar; Auto zoom picks the closest one that has the point gone to on the plot (the default with no target), and Up /
Down leave it for a scale of their own. It draws the newest 2048 track points from the flash on every frame, waypoints
as squares with their names (right, left, above or below the square; a name is left out where it would cover another
text, the radio or the crosshair), a course's points joined, a dashed line to the point gone to, and the radio as an
arrow along its course (a dot and ring standing still). With a basemap, its layers are under all of that ([section
7.4](#74-drawing)). 2 4 6 8 move the map north, west, east and south a step of the panning speed, north up, with a
crosshair at its center. 7 and 9 set the speed, one of ten: 1, 2, 3, 4, 6, 8, 12, 16, 24 or 32 eighths of the scale bar
(4, half the bar, at first: 250 m at the 500 m scale), shown a moment with the step at the scale drawn ("Pan speed 5/10,
375 m") and kept with the settings (2.4). The header gives the crosshair's distance and bearing from the radio (`--`
without a fix) and its coordinates. OK goes to it, a long OK marks a waypoint there. Only 5 puts the map back on the
radio: another page, the menu, Back and any other screen leave it where it was moved (in RAM: a restart centers it), and
coming back to it shows "5 to recenter" for a moment. Other digits do nothing on the pages.

The hunter's calculator's marks (Mark target on map, [ballistics 7](ballistics.md#7-calculator)) are waypoints with a
symbol: a target is drawn as a ring with a crosshair, the place the shot was taken from as a small triangle, both in red,
with their names. Each shot is joined to its target (the target marked last before it: a shot is stored after its
target) by a red line, and the distance between them is written beside its middle (right, left, above or below, where
no other text is). Up to 16 such marks are joined. With Hunt marks hidden, they are left off the map; they are still
waypoints, in the lists and for Range from map.

With APRS stations on (2.5), the map draws the last day of the log (all of it with Old APRS tracks): each station's
positions joined newest to oldest in their own color under the waypoints, and over them an arrow at its newest the way
it goes (the course it sent, else from its position before that one; a dot with neither) and its callsign beside it:
right, left, above, below or at a corner, else right, left, above or below 10 pixels further out (beside the radio's
marker or in a crowd), where no other name is, on a plate of the background a pixel wider each side so the lines under
it don't run through it. Up to the 1 km scale the waypoints' names are placed first (there is room for both); from 2 km
out, where the waypoints crowd round the radio, the callsigns go first and the waypoints' names give way, so each
station keeps its callsign zoomed out. The basemap's names always come after. With APRS heard on Simplex, positions that
came through a digipeater are left out as if never logged. A station is shown by its newest position left: when that is
within APRS range of where the radio was at its last fix, the station is shown with all its positions; else it is left
out, its older positions in range with it (they would show it where it no longer is). Up to 16 stations are shown, the
newest heard first; the stations met in the log, newest first, are told apart by a 16-bit hash of the callsign, and once
48 have been left out no other is taken. The APRS page lists those shown, newest heard first: an arrow to each (with the
way the radio goes up while it moves, as the pointer's, else north up; the line above says which), the callsign and the
distance, dim when heard more than 15 minutes ago; "No stations in range yet" when there are none.

The radio has no compass: the pointer's arrow is the bearing to the target less the course over ground, so it needs
movement. Standing still the page shows the bearing in degrees. "Arrived" within 20 m. Time to go uses the speed made
good toward the target (speed times the cosine of the angle off it); under 0.5 km/h it is not shown. On a course or
TracBack two more fields: the way to the end (to the point gone to, then on from it) and the time to the end at the
speed over the ground. With magnetic north set, bearings and headings are shown from it (`313°M`): the true bearing
less the variation entered.

The trip page has the speed, the odometer, the moving and stopped times, the averages, the maximum speed, the daylight
left (till sunset; before sunrise the whole day's) and the day's sunrise and sunset where the radio is: on the clock
when it has a time zone (`nav_zone_q`: the one set, or New Zealand's own in a `CONFIG_NAV_NZ` build), else from now
(`in 2:15`, `1:54 ago`). The clock runs on from the last fix.

The elevation page draws the heights over the way: the track's newest 2048 points with the newest at the right, or
while a course is followed its points from its start (when two of them have a height) with the radio where it has
come to. The height range is at least 40 m. Under it: the altitude, the ascent, the descent and the highest altitude.
Displays too small for the plot show the numbers alone.

Tools > Navigation, on 9 (OK 6 9 from Home), opens the pages. Satellite then has Tools' 0, and a zone or channel share
offered has it only in a build without satellite (else the offer waits last, without a number). OK on the GPS page (Tools > Position) puts the navigation pages in its place at the same depth, and
Satellites in their menu goes back. The menu's choices and a waypoint's actions replace the screen they come from, and a course's
page stands in place of the list of courses (Back there puts the list back), so the stack never gets more than two
levels above the pages. Two side key functions: Mark waypoint and Map (the map; on the pages, the next page).

The nearly full alert (`nav-full`) comes over what is open, with a beep, when the track log or the APRS log reaches 99%
of what it holds or the waypoints 495 of 500: once a power-on for each, and again only after it went under. It waits while the UI
is more than three levels deep. The track never stops: when it is full, the newest point takes the place of the
oldest sector's points, so the alert says the oldest track is next to go; marking stops at 500.

## 6. Limits

| Item | Limit |
|---|---|
| Waypoints | 500, numbers 1 to 999 |
| Courses | 40, numbers 1 to 99, 50 waypoints each |
| Name | 10 characters |
| Track | (track sectors - 1) x 255 points always held: a 1 MB area holds 55 080, about 275 km at 5 m apart, 825 km at 15 m and 2 750 km at 50 m |
| APRS log | (log sectors - 1) x 170 positions always held: 5 100 in a 1 MB area |
| RAM | the state with a course's request (about 350 bytes), the followed course's points (600 bytes), the waypoint list's 50 slots and distances (300 bytes), the course list (120 bytes) and the course open with its waypoints' slots (220 bytes); the APRS stations told apart while the map or the page is drawn (about 350 bytes) |
| Basemap | program flash: the blob (`nav_basemap_size`, 98 KB as built: 59 KB of lines, 25 KB of them tracks and 12 KB lakes, 26 KB of points, 13 KB of spot heights) and about 4 KB of code |

## 7. Basemap

`CONFIG_NAV_BASEMAP`, off by default; a board's `config.mk` turns it on with navigation. A blob in the program flash
(`nav_basemap`, `core/navigate/basemap_data.c`), read in place. The one built is the North Island of New Zealand and
its islands: a box from 172.30° E to 178.95° E and 34.10° S to 41.95° S, less the top of the South Island. The sources
are fetched for a box from 172.55° E to 178.70° E and 34.35° S to 41.70° S; the region reaches 30 to 40 km past it
over the sea, so the map's water goes on past the capes.

### 7.1 Sources

| Layer | Source | License |
|---|---|---|
| Lakes from 5 ha (cut to the coast's land) | NZ Lake Polygons (Topo, 1:50k), LDS layer 50293 (Toitū Te Whenua LINZ), through LINZ's ArcGIS feature service at 0.0001° (about 10 m) | CC BY 4.0 |
| Rivers, roads (highways and others), the larger towns | Natural Earth 10 m | public domain |
| The coast | the land of the New Zealand Contour-Interpolated 8m DEM (Toitū Te Whenua LINZ), at about 80 m | CC BY 4.0 |
| Peak heights, spot heights | the same DEM: a named peak's height at 8 m (the highest within 150 m of the named point); the spot heights from its summits that stand 30 m or more above their cols at 0.0025°, each placed and measured again at 8 m | CC BY 4.0 |
| Peaks, hills, mountains and volcanoes from 200 m; towns, cities and villages | the New Zealand Gazetteer (Toitū Te Whenua LINZ) | CC BY 4.0 |
| Huts and bivvies (the list has no open or closed: all of them, each name once) | DOC Huts (Crown Copyright: Department of Conservation Te Papa Atawhai 2026) | CC BY 4.0 |
| Tracks: walks (DOC's grades Easiest and Easy), tramping tracks and routes (Intermediate, Advanced, Expert), 5,100 km in the region | DOC Walking Experiences, its routes layer (Crown Copyright: Department of Conservation Te Papa Atawhai 2026) | CC BY 4.0 |

`tools/fetch_basemap_data.py` fetches them (`tools/fetch_lakes.py` the lakes) and `tools/gen_basemap.py` builds the
blob; the Map data workflow (`.github/workflows/map-data.yml`) runs both and leaves the blob in its log, which
`gen_basemap.py --c-from` turns into `basemap_data.c`. Names lose their macrons (the fonts are Latin-1) and run to 24
characters; "Mount", "Mt" and "Maunga" before a peak's name and a hut's "Hut" go. Peak and spot heights are the DEM's:
interpolated from 20 m contours, they can be up to about 20 m under the summit. The About page credits the sources.

### 7.2 Format

Little-endian, fields at any alignment. Positions are steps from the origin (the region's south-west corner).

| Offset | Size | Header field |
|---|---|---|
| 0 | 4 | Magic `0x4D424E54` ("TNBM") |
| 4 | 1 | Version, 3 |
| 5 | 1 | Flags: bit 1 the spot heights (bit 0, version 2's height grid, is never set) |
| 6 | 2 | Header size, 64 |
| 8 | 4 | Origin latitude, 1e-7 degree |
| 12 | 4 | Origin longitude, 1e-7 degree |
| 16 | 2 | Step, 1e-7 degree (2000: 22 m north to south) |
| 18 | 10 | Reserved, 0 |
| 28 | 8 | Lines: offset, length |
| 36 | 8 | Points: offset, length |
| 44 | 4 | Where the spot heights end |
| 48 | 12 | Reserved, 0 |
| 60 | 4 | Spot heights offset |

Lines are chunks of up to 255 vertices; a longer line goes on in the next chunk from the last vertex. A chunk: kind
(low 4 bits: coast, lake, river, highway, road, track, edge) and class (high 4 bits), the deltas' code order k (0 to 7), the
deltas' length in bytes (u16), the box (south, west, north, east, u16 steps each), the first vertex (latitude,
longitude), then the other vertices as latitude and longitude deltas. Each delta is zig-zag (0, -1, 1, -2 as 0, 1, 2,
3) and an Exp-Golomb code of order k: v + 2^k in binary, high bit first, after as many 0 bits as it has bits past
k + 1. The codes run on across bytes, high bit first; the last byte is padded with 0 bits, where the reader stops (no
code is all 0 bits). The generator gives each chunk the order that codes it shortest: about a fifth smaller than
varints. A pair of 0 and 0 lifts the pen: the pair after it moves to the start of another line, drawn from there.
Lakes, rivers, roads and tracks are packed several lines to a chunk this way, a 0.25° tile at a time, each line's next the
nearest start to where it ended (a line going on from that point needs no pen up): a chunk's 16-byte header would cost
more than a short line's vertices. Chunks are sorted by class, then kind.

A point: kind (low 4 bits: town, peak, hut) and class, latitude and longitude (u16 steps), a peak's height (u16,
meters), the name (ASCII, NUL-terminated). Points are sorted by class, then kind, a peak by height.

Spot heights, heights with no name: the class 2 count and the class 3 count (u16 each), then each class's spots by
latitude, each a varint (7 bits a byte, the top bit set when more follow) of the steps north of the one before (the
first from the origin), then 3 bytes: the steps east in the low 15 bits, the height in tens of meters in the top 9.
`basemap_points` gives them after the named points, kind `BM_SPOT`, an empty name.

The coast's islands, the lakes' shores and the edge are closed rings: a ring's chunks go on one from the last's last
vertex, and its last vertex is its first. The edge is the region's outline (class 0, never drawn): the water fill's
outer ring (7.4). A lake is cut to the coast's land, so the water is the region less the land plus the lakes: inside an
odd number of the rings.

### 7.3 Classes

A class says from which scale a feature is drawn: lines and towns reach classes 1 and 2 a scale further out than the
marks (peaks, spot heights and huts), which crowd sooner; class 3 of both from 2 km in. The reader stops at the first
chunk or point of a finer class than asked for, and a class's spot heights at the first north of the box.

| Class | Lines and towns | Marks | Lines | Points |
|---|---|---|---|---|
| 0 | all scales | all scales | coast of islands from 50 km²; lakes from 300 km² | the larger towns |
| 1 | 50 km and in | 20 km and in | the other islands from 1 km²; lakes from 5 km²; the main rivers and the highways | towns; peaks from 1500 m or 600 m of prominence |
| 2 | 10 km and in | 5 km and in | lakes from 0.3 km²; the other rivers and roads; tramping tracks and routes | smaller towns and cities; peaks from 900 m or 250 m of prominence; huts; spot heights from 200 m of prominence |
| 3 | 2 km and in | 2 km and in | the other lakes, from 5 ha; walks (Easiest, Easy) | villages; the other peaks, from 200 m; bivvies; the other spot heights |

A lake's shore may move a sixth of the lake's size (the side of a square of its area), from 30 m to 180 m; its islands
from 5 ha stay. That is 438 lakes in 12 KB (the fetch has about 1 000, from 2 ha: twice the bytes).

A peak's prominence is that of the DEM's summit within 400 m of it, how far it stands above its col. Within a kind,
the more important point first (a town by its size, a peak by its height and twice its prominence), a point nearer
than the class allows to one already placed moves to the next class, or out: towns 30, 12, 3 and 0.8 km apart for
classes 0 to 3, peaks 8, 2 and 0.4 km for 1 to 3, huts 0.8 and 0.15 km for 2 and 3. Then the 1200 peaks ranked
highest stay. Natural Earth's two peaks stand for the Gazetteer's summits within 1.5 km of them.

The spot heights are the DEM's other summits, 3200 of them: first those within 4 km of a track or a hut, then the
most prominent. One is left out within 0.5 km of a named peak, or within 3 km (class 2) or 0.9 km (class 3) of a named
peak or spot height of its class or coarser.

### 7.4 Drawing

Under the track, in this order: the water, then the lines, then the points' symbols (a town a ring, a peak a triangle, a
hut a house), then the waypoints, then the points' names where they fit (the waypoints' names and the APRS callsigns
first) and the spot heights, each a dot and its height in meters, dim, where the height fits beside the dot.

The water is the sea and the lakes: a dark blue on the dark themes (Dark, High contrast, Night2), under the names and
the track, which stay brighter; a pale blue on Light; on a plain display (monochrome, Night) the dim color in a sparse
grid of dots, every 4 pixels on every 3rd row. A pixel is water when its center is inside an odd number of the rings of
the classes the scale draws (the edge, the coast, the lakes), as a ray from it to the left crosses them. The coast, lake
and edge chunks are read in a box round the plot and its rows run 2500 km to the left (north up: the plot's latitudes
west of its east edge); each edge's crossings with the rows' centers mark the first pixel right of each in the frame
buffer (pixel 0 for one left of the plot), and a walk along each row fills from a mark to the next. Outside the region
(the top of the South Island, beyond the box) nothing is filled: the map has no data there.

Water's lines are blue over it (the foreground on plain displays), roads are dim, highways solid and other roads
dashed (4 pixels on, 4 off), tracks in the foreground in short dashes (2 and 2), as a topographic map draws them. On
a plain display water and highways are dashed too, so the track log is the one solid line. A peak's name has its
height.

## 8. New Zealand's clock and grid

`CONFIG_NAV_NZ` (off unless a board's config.mk turns it on) adds two things for use in New Zealand, both in
`core/navigate/nav_nz.c` and in integers only.

### 8.1 The clock

With no time zone set (127 in byte 56 of the state record), the clock is New Zealand's. `nav_zone_q` gives the clock's
offset at a time: the zone set, else `nav_nz_utc_q`. A build without the switch has no clock until a zone is set.

| Period | Offset |
|---|---|
| From the last Sunday of September, 2:00 standard time, to the first Sunday of April, 3:00 daylight time | UTC+13:00 (NZDT) |
| The rest of the year | UTC+12:00 (NZST) |

Both changes fall at 14:00 UTC on the Saturday before. `nav_nz_utc_q` finds the year and its two Sundays from the day
count since 2000-01-01, a Saturday. The rule is the one in force since 2007, and the arithmetic holds for 2000 to 2099.
The Chatham Islands' clock, 45 minutes ahead, is a time zone to set.

What follows:

- The trip page's sunrise and sunset are on the clock from the first fix, and Home's rows ([ui.md](ui.md) 2.7) have
  the time.
- Settings > Time zone says `NZ time` where it said `Not set`. OK opens the change without moving it. Up and Down
  step round a ring in which New Zealand's own clock lies between UTC+14:00 and UTC-12:00: Down from it gives
  UTC+14:00, then UTC+13:45 and on; Up from UTC+14:00, or Down from UTC-12:00, comes back to it.

### 8.2 The grid

`nav_nztm` gives a position on the New Zealand Transverse Mercator 2000 grid (NZTM2000, LINZS25002), the grid of the
Topo50 and Topo250 maps, to the meter; `nav_nztm_mm` gives it in millimeters.

| Parameter | Value |
|---|---|
| Ellipsoid | GRS80: a = 6 378 137 m, 1/f = 298.257 222 101 |
| Origin | latitude 0, longitude 173 E |
| Scale on the central meridian | 0.9996 |
| False origin | 1 600 000 m east, 10 000 000 m north |

The projection is the series LINZ publishes for the grid (Redfearn's): the meridian's arc to the latitude, then
powers of the longitude's distance from the central meridian, to the fifth in the easting and the sixth in the
northing. Angles and the series' factors are fractions of 2^30 in 64 bits and lengths are millimeters. Sines and
cosines come from Taylor's series, the radius of curvature from `nav_isqrt64`. The GPS's WGS84 position is taken as
it is: WGS84 and NZGD2000 differ by under a meter.

The grid is given from 25 S to 55 S within 8 degrees of the meridian (165 E to 179 W), where the terms left out come
to under 5 cm. Elsewhere `nav_nztm` returns false, and a screen shows latitude and longitude instead. The host test
checks 1443 places against Krueger's series in double precision (within 4 cm; 6 mm in the North Island) and seven
places against PROJ's values.

A screen writes the position as `E1819337 N5657955`: the easting, then the northing, seven digits each. Home's rows
use it.
