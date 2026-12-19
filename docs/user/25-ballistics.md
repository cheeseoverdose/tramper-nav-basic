<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Ballistics

Ballistics (8 on the main menu) works out where a bullet goes and how to dial or hold for it. Builds with the range
simulator also let you practice in a simulated riflescope (Go shoot). The full description is in [the spec](../spec/ballistics.md).

## The calculator

| Row | What it holds |
|---|---|
| Range | the target's distance, m: Up and Down move it 20 m, or type it exactly |
| Profile | the saved profile in use, with `*` once you've changed something it keeps; None without one. It has no number, so 2 is still the firearm. See below |
| Firearm | the cartridge and the load (from the list, a rifle's and a pistol's together, or your own BC, drag model, velocity in fps, weight), sight height, zero, powder temperature change, spin drift |
| Weather | temperature, pressure or altitude (the GPS's when it has a fix), humidity; or a weather meter's reading (see below) |
| Wind | up to three zones along the way, each a speed and the clock direction it comes from |
| Incline | up or down to the target |
| Scope (Turrets without the simulator) | the scope and reticle, or your own: its unit and click |
| Dope | a chart: from, every, to (below) |
| Go shoot | the range simulator |
| Coriolis | for long shots: on or off, the bearing to the target (typed, or a compass's), the latitude (the GPS's while it has a fix, then the last one; typed only without a fix). See below |
| Mark target, Range from map | a target waypoint on the map; the range and bearing to it |

The main page says what to dial for the range: "Up 1.4 mil = 14 clicks" and the wind the same way ("Left 0.3 mil =
3 clicks", or "No wind to dial"), then the speed (fps) and energy (ft-lb) at the target. Past the turret's travel it
says how far to hold over instead. To change a number, select it, type the digits or step it with Up and Down, and
press OK; Back cancels. Up and Down go to the next whole step, so a typed 315 m goes up to 320 m and down to 300 m.

The dope chart has a row for each range, from From to To (either way round) every Every: the elevation in your
scope's unit (mil or MOA, `-` for down), the wind's correction the same way with `L` or `R`, the speed (fps) and the
energy (ft-lb). The wind's column is there only with a wind entered. For the clicks, divide by the click: 10 a mil
for 0.1 mil clicks, 4 a MOA for 1/4 MOA ones. The row at the main page's range is highlighted, and `-` means the
calculator didn't follow the bullet that far (8 seconds of flight). The chart holds 40 rows: with more asked for,
"40 rows at most" under the last says a bigger Every reaches To.

### Saved profiles

A profile keeps a gun's setup under a name: the firearm (calibre, load, BC, drag model, velocity, weight, sight
height, zero, powder temperature change, spin drift, twist), the scope and reticle or your own turrets, the dope
chart's From, Every and To, and the rifle's group. The range, the weather, the wind, the incline and Coriolis aren't
in it: loading a profile leaves them as they are. The radio keeps 8, names up to 16 characters.

Select **Profile** on the main page for the list:

| On the list | What it does |
|---|---|
| A profile | opens its page; the one in use says **In use**, or **In use, changed** |
| Save as new | the name editor, starting from the calibre's name: OK saves the calculator's setup under it, the profile in use from then on |

| On a profile's page | What it does |
|---|---|
| Save changes | on the profile in use once you've changed it, at the top: what you changed saved into it; back to the main page |
| Load | its setup into the calculator, the profile in use; back to the main page (on the one in use, it undoes your changes) |
| Rename | the name editor on its name |
| Delete | gone, after **Yes, delete** (No comes first); with the one in use, none is |

Changing a value the profile keeps (the zero, say) shows `*` after its name on the main page until you choose **Save
changes** on its page or load another. To keep a setup under another name, use **Save as new**. The phone's settings page has the same list (below).

### Coriolis

The earth turns under a bullet in flight. **Coriolis** takes both parts of this, with one switch:

| Part | What it does to the shot | Needs |
|---|---|---|
| Sideways | right in the northern hemisphere, left in the southern, whatever way you shoot | the latitude |
| Up or down (the Eötvös effect) | up when you shoot east, down when you shoot west, not at all north or south | the latitude and the bearing |

Both are small at hunting ranges and grow fast with range. At 1000 yards and 45° latitude, a .308 shot due east goes
about 7 cm (2.8 in) sideways and 7 cm higher. The page says, over its rows, how far Coriolis moves the shot at your
range: "At 300 m it moves the shot 0.5 cm left, 0.6 cm up (0.0 mil)". With it off, the page says what it would do.

The bearing is shown and typed from the north set in navigation (**Navigate > Settings > North**): true, or
magnetic with its variation, shown as "67°M". **Range from map** sets it from the last target on the map.

**Bearing from** picks where the bearing comes from: **Typed** (the default), or **Compass**, a compass on the
programming port while it sends a heading. The **Compass** row shows what it reads. **OK** on it takes that as the
typed bearing: point the compass at the target and press **OK**. A compass that sends only magnetic headings needs
the variation: set **North** to magnetic and its variation in navigation. Until then the row says "no variation" and
the typed bearing is used. The radio takes standard NMEA 0183 heading sentences (HDT, HDG, HDM); the details are in
[the spec](../spec/ballistics.md#72-compass).

### The angle and the bearing from your phone

With the Tramper Pi on the programming cable, its page's **Sight** (More > Ballistics) turns your phone's camera into a
sight with a reticle. Aim at the target, hold still and tap **Send**: the radio takes the angle as the **Incline** and
the bearing as the typed bearing, and says so, "From the phone: 88°, +12°", whatever screen it shows. The angle, from
the phone's tilt sensors, is good to about half a degree; the bearing, from its compass, to a few degrees at best, and
less near steel (the rifle, a vehicle). The Pi turns it from magnetic to true north for where you are; when it can't, the
radio uses the navigation's variation (North set to magnetic), or leaves the bearing out and says so.

A rangefinder connected to the Pi sends the range and its angle the same way ("From the rangefinder: 412 m, -8°"), and
while one is connected its angle is the one used: the phone's sight then sends only the bearing. The details are in
[the spec](../spec/ballistics.md#73-an-aim-a-phones-or-a-rangefinders).

### The calculator on your phone

The Tramper Pi's **More > Ballistics > Settings** is the calculator on your phone, in step with the radio while it
is on the programming cable: every setting, page by page as on the radio, the solution at the range and Coriolis's
effect as the radio works them out, the weather sensor's reading, and the dope chart. Change a setting on the phone and
the radio takes it at once, as its own row would (a load brings its BC and velocity, a calibre its first load), and
says so: "From the Pi: Zero range 200 m". Change one on the radio and the phone shows it within about a second. Off the
cable the page shows the settings as last read. The details are in
[the spec](../spec/ballistics.md#75-the-calculator-for-a-computer).

Its **Profiles** card is the radio's saved profiles: the one in use (and whether it changed), Save changes on that one
once changed, Load, Rename and Delete for each, and Save as new under a name you type. The radio keeps them and does each one, saying so ("From
the Pi: Saved Tikka 308"), so the phone and the radio always show the same list; one saved or renamed on the radio
shows on the phone a moment later.

### Weather from a weather meter or APRS

Firmware built with the weather input can take the temperature, pressure and humidity from a weather meter plugged
into the programming port (through a small adapter, for a meter that talks only Bluetooth), or from an APRS weather
station the radio hears. The Weather page then starts with five rows:

| Row | What it does |
|---|---|
| Weather from | Sensor (the default): the live reading, while there is one, takes the place of what you typed, and the row shows where it comes from: **Cable** (the meter) or the station's callsign. Typed: what you typed, always |
| (the reading) | What it reads now, for example "22.6° 59% 1012hPa", or "No reading" |
| Cable weather | On (the default): the meter's readings are used. Off: they aren't, anywhere |
| APRS weather | All (the default): any APRS weather station's. Your callsign (as set in the radio, without the SSID): only your own stations', with any SSID, so a home station of yours counts. Off: none |

With the meter connected and sending, its reading wins: it is where you are. Without it, the nearest weather station
within 30 km that the radio heard in the last 30 minutes is used, its sea level pressure brought to your height. A
station farther away, or one whose distance isn't known (no GPS fix and no fixed position), doesn't count, unless it is
one of your own callsign's: those count at any distance. **Cable weather** and **APRS weather** are the radio's settings,
not the profile's: Home, **Tools > Weather** and your beacons go by them too. Whether your beacons send the meter's
reading is **Tools > APRS > Send weather** ([APRS](13-aprs.md)).

While a live reading is used, the typed rows it replaces are dimmed and keep their values for when it goes. The main
page's Weather row says where it comes from, "Cable, 22.6°C" or "ZL1ABC-13, 15.0°C", and Home shows the reading too.
A meter's reading more than 10 minutes old is not used, nor a station's more than 30 minutes old. The pressure used is
the pressure where you are (station pressure), which is what the calculator needs: there is no altitude to set. Leave
**KISS on USB** (Tools > APRS) off while a meter is plugged in. Your beacons only ever send the meter's reading, never
a station's. The details are in [the weather spec](../spec/weather.md).

### Tools > Weather

**Tools > Weather** (after Ballistics, no number; on a radio built without the Zones list it is the main menu's **4**
instead: **OK**, **4**) shows the reading alone: temperature, humidity, dew point, the sea
level pressure (Baro), the pressure where you are, the wind, where it comes from (Cable, or the station's callsign with
how far and which way it is, "ZL1ABC-13 4.2 km NE") and how old it is.

<img src="../ux/screens/240x320i10x5/tools_weather.png" width="220" alt="Tools > Weather with the meter's reading">
<img src="../ux/screens/240x320i10x5/tools_weather_aprs.png" width="220" alt="Tools > Weather with an APRS station's reading">

## The simulator

Only in builds with the range simulator (`CONFIG_BALLISTICS_SIM`); it is set aside on some radios
([build-config.md](../build-config.md)).

The view through the scope at the calculator's range, aimed at the target with the turrets dialed (from a 100 m zero
unless you set another).

| Key | Does |
|---|---|
| OK | fire |
| Up, Down, Left, Right | turn the elevation and windage turrets |
| 2 4 6 8, 5 | aim by hand, back on the target |
| 1, 3, the knob | power down, up (1 and 3 stand either side of the power ring) |
| 7 | target camera |
| 9 | repaint the steel, or a fresh target; long 9 hangs a new steel plate |
| 0 | turrets to zero |
| * | dial the solution; on a laser rangefinding scope, range what the crosshair is on |
| # | the menu: target, how a live target stands, range, wind flags, distance, turrets, hit flasher, chronograph, group, power, reticle |

A hit on paper or steel opens a close-up for 6 seconds. On paper it shows where the bullet went against your aim
(the red cross): the ring, or on a grid how many clicks move the group onto the aim and how big the group is. The
steel plates are 1/2 inch AR500: most bullets only knock the paint off, a fast one pits the plate, and an
armor-piercing one (API, AP) dents it or goes through and comes out the back. The close-up says which and counts
the plate's holes, dents and pits. Repainting (9) keeps them; long 9 hangs a new plate.

The turrets show their turn as the real ones do: a flag window, a second row of numbers, a button that sinks, or a
colored band. A laser rangefinding scope reads whatever the beam meets first, so ranging the ground short of the
target gives the wrong hold; hold the lit point on the target (long 5 does it for you). A scope with a digital
elevation dial shows the distance it is dialed for.

**Iron sights.** Pick **Glock factory sights** on the scope page for a pistol's sights: no glass and no zoom, the
range at its own size, a 9 mm pistol at 25 m. Hold the top of the front post on the mark, level with the rear
sight's top and centered in the notch: that is where it hits at 25 m (Glock's own zero). The sights' zero and height
are fixed; those rows show them dimmed.

**Shotgun.** Choose Shotgun as the firearm's type: the view is down the rib with the brass bead on the target
(the pattern centered on it at 37 m). After a shot a close-up shows every pellet where it crossed: red on the target,
black past it, the 30 inch circle, how many hit, and how long the shot string was. On a bird the cutaway beside it
shows every pellet's path into it.

**Wind flags.** Range flags, red over yellow as on NRA ranges, stand beside the line of fire. Choose none, one
(halfway, a quarter or three quarters out), all three, or one every 100 m in the menu. Each shows the wind where it
stands: the higher it flies, the stronger (about 4 degrees a mile an hour, straight out at 22 mph), and it streams
the way the wind blows.

Live targets turn in the menu: broadside, quartering, head on, going away (the car: broadside, head on and going
away). A hit shows a cutaway for 4 seconds, in
3D and turning slowly: the animal from that side with its organs at their depths, where the bullet went in, its path
through the body, and what the hit does:

| Hit | Does |
|---|---|
| brain, spine | down at once |
| heart, big arteries | down in 50 m |
| lungs | down in 100 m |
| liver | dies in hours: wait before following |
| gut | may go far |
| muscle, bone | wounded |

A bird's broken wing brings it down alive. The mallard and the Canada goose hang still in the air for patterning a
shotgun.

Under the cutaway, the wound track runs through the body: the narrow neck where the bullet went in, the stretch
torn out around it, the channel, the bullet's fragments, and the bullet where it stopped (or out the far side).

The **Gel block** target is two ballistic gelatin blocks, 80 cm long end to end, on a stand. Each hit cracks its face
as far as the stretch went, and a panel shows the blocks from the side until you shoot again or press **9** for a
fresh block: the track, how deep the bullet went, how far it opened, how wide the stretch was and where, how much of
its weight it kept, and how long the neck was.

The **Car** target is a red sedan with its steering wheel on the right. Shoot it broadside, head on or from behind: a
shot goes through every part in its way, a door's skin and the beam and window winder inside it, the seats, the
engine, the glass, and the panel for 8 seconds shows the car cut along the bullet's path, each part it met, and where
the bullet stopped or how fast it came out the far side. A windshield turns a bullet down and can strip its jacket; side
windows shatter and fall out; the engine block stops most bullets. What the shots did stays until you press **9** for
a fresh car: holes, cracked glass, broken lights, a tire going flat (the car settles onto it), a leaking radiator
steaming, fuel or oil dripping.

Put the reptilian in the car with **Reptilian** in the menu (under the facing): driving or as the passenger. It shows
through the glass, slouched in its seat with its head at the roof. A shot goes through the car's parts to it: the
door's skins, the glass and the seats only hide it, but the engine block or a pillar can stop the bullet
short of it. What reaches it is what the car left of the bullet. The toast says which organ the bullet reached and
what that does (the brain: down at once; the heart: out in seconds; the lungs: out in a minute), or "Cover:" and
what stopped it. Shot down, it slumps in its seat. The cutaway draws it where the slice cuts it, with its organs.
