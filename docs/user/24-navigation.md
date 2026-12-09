<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Navigation

On a radio with a GPS receiver, the radio keeps a track log of where you have been, stores waypoints, and points
the way to one of them. There is no map data: the map page is a blank plot of your track and waypoints.

## Open the navigation pages

| From | Do |
|---|---|
| Menu | **Tools > Navigation** |
| The GPS page | **Tools > Position**, then **OK** |
| A side key | Assign **Map** to a key in **Settings > Keys** |

The pages are **Map**, **Pointer** and **Trip**. Turn them with **Left** / **Right**, the knob, or **1**, **2** and **3**.

## Mark a waypoint

| Do | Result |
|---|---|
| **OK** on any page | A waypoint at your position, numbered (`001`, `002`, ...) |
| Hold **OK** | Type a name first, then the waypoint is marked |
| A side key | Assign **Mark waypoint** to a key in **Settings > Keys** |

The radio needs a GPS fix to mark. It stores up to 500 waypoints.

## Map

North is up and you are in the center: an arrow when you move, a dot in a ring when you stand still. Your track is a
line, waypoints are squares with their names, and a dashed line leads to the waypoint you are going to. **Up** zooms
in and **Down** zooms out, from 20 m to 100 km for the scale bar.

## Go to a waypoint

1. Press **#** for the navigation menu, then **1 Waypoints**. The nearest are first.
2. Select one and press **OK**. The Pointer page opens.

The arrow points to the waypoint relative to the direction you are walking. The radio has no compass, so the arrow
needs you to move; standing still, the page shows the bearing in degrees. **Arrived** shows within 20 m.

**Back to start** in the menu goes to the first point of your track. **Stop navigation** ends it.

## Change or delete a waypoint

In the waypoint list, press **#** on a waypoint for its page: **Go to**, **Rename**, **Delete**, and its distance,
latitude, longitude and elevation.

## Track log

The radio adds a point every 15 m or more while it has a fix, and keeps the newest points when its space is full
(about 60 000 points). A gap of a minute without a fix starts a new line.

| Menu item | Does |
|---|---|
| **Track log** | Turns logging on or off |
| **Clear track** | Deletes the track (asks first). Waypoints stay |

## Trip computer

The Trip page shows speed, heading, trip odometer, maximum speed, moving and stopped time, moving and overall
average speed, elevation and maximum elevation. **Reset trip** in the menu sets them to zero (asks first). The trip
is saved every 10 minutes and when the radio switches off.
