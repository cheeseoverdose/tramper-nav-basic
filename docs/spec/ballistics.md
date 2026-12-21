<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Ballistics

A hunter's ballistic calculator on the main menu, and a riflescope range simulator. Built with `CONFIG_BALLISTICS`
(needs `CONFIG_UI_COLOR`). Code: `core/ballistics/` (solver, ammunition, optics, steel), `core/ui/ui_ballistics.c`
(calculator), `core/ui/ui_scope.c` (simulator). Which radios build it: [feature-matrix.md](../feature-matrix.md).

Two switches add to the calculator ([build-config.md](../build-config.md)):

| Switch | Adds | Without it |
|---|---|---|
| `CONFIG_BALLISTICS_SIM` | the range simulator (8), its targets, steel (6) and vehicles, and the scope and reticle models (5); needs the shotgun switch | the scope page is the turrets' unit and click (a custom scope), no Go shoot row |
| `CONFIG_BALLISTICS_SHOTGUN` | the shotgun (3.1): its loads, the firearm page's Type row (a rifle or pistol, or the shotgun) | no Type row: a rifle or a pistol, the calibre says |

## 1. Units

| Quantity | Unit |
|---|---|
| Velocity (muzzle, chronograph, dope chart, at the target) | fps |
| Energy | ft-lb |
| Bullet weight | grains |
| Distance, sight height, bullet length | m, mm |
| Temperature, pressure | C, hPa |
| Corrections | the scope's unit: mil or MOA |

## 2. Solver

`ball_solve()`: integer point-mass trajectory against the G1 or G7 drag table. No floating point.

| Input | Range |
|---|---|
| BC | 0.01 to 2 (air rifle pellets from 0.016) |
| Muzzle velocity | 100 to 1500 m/s |
| Zero range | 10 to 1000 m |
| Range | under 4000 m; a range not reached in 8 s is not ok |
| Temperature, pressure | -40 to +60 C, 300 to 1100 hPa |
| Incline | within 75 degrees |

- Air density from temperature, station pressure (entered, or from altitude by the standard atmosphere) and humidity.
- Wind in up to 3 zones along the path, each with speed and the clock direction it comes from.
- Optional: spin drift (Miller stability from twist, its hand, bullet length and diameter), the earth's turn (2.1,
  from the latitude, the GPS's while it has a fix, and the bearing), powder temperature sensitivity.
- The zero: the bore's angle that brings the bullet back to the line of sight at the zero range.
- Each range's drop and drift are rounded to the nearest millimeter, so a left and a right that mirror each other
  come out the same size.
- Working state is static: one caller at a time, from the UI task's tick, never while drawing.

### 2.1 The earth's turn

The earth's rotation is in the equations of motion: the acceleration −2Ω×v, v the bullet's velocity over the ground,
Ω the earth's rotation (ω = 7.292115e-5 rad/s). At latitude φ, Ω has a part about the local vertical, ω sin φ, and a
part about the local north, ω cos φ. The solver takes them as two effects, each with its own switch in `ball_env_t`
(the calculator's Coriolis turns both on, 7.1):

| Effect | Ω's part | Moves the shot | Needs |
|---|---|---|---|
| Coriolis (`coriolis`) | about the vertical, ω sin φ | right north of the equator, left south of it, whatever the bearing | the latitude |
| Eötvös (`eotvos`) | about the north, ω cos φ | up when the shot goes east, down west, none north or south; most at the equator; a little sideways too on a slope with the shot going north or south | the latitude and the bearing (true) |

In the line of sight's frame (x along it, y up, z right; incline θ, bearing A clockwise from true north) the vertical
part is ω sin φ (sin θ, cos θ, 0) and the north part ω cos φ (cos A cos θ, −cos A sin θ, −sin A). The vertical part
moves the shot only sideways in that frame. The zero is found without the earth's turn.

The flat-fire formulas (sideways ω X T sin φ, up ω X T cos φ sin A; X the range, T the time of flight) take the
bullet's speed as constant. Drag slows the bullet, and the velocity the turn gives it slows with it, so they say too
much. Against a double-precision integration of the full equations (`tests/host/ballisticsTest.c`):

| Load | 300 m | 500 m | 700 m | 1000 m |
|---|---|---|---|---|
| .308 Win 175 gr SMK: flat-fire over the integration | +4 % | +8 % | +12 % | +19 % |
| 6.5 Creedmoor 140 gr | | | | +12 % |
| .223 Rem 77 gr | | | | +22 % |

The solver agrees with that integration to 1 mm plus 2 % at 300, 600 and 1000 m: level, up and down a slope, either
hemisphere, at the equator. The check against a published figure: at 1000 yd and 45° N, a .308 175 gr shot due east
moves 72 mm right and 72 mm up (84 mm by the flat-fire formulas); Applied Ballistics gives 2.5 to 3.0 in (64 to
76 mm) for each.

## 3. Ammunition

`core/ballistics/ammo.c`: 136 presets in 16 calibers (the .50 BMG Hornady 750 gr A-MAX Match and the US M8 API among them), each with the maker's published BC (G1 or G7), muzzle
velocity and weight. Air rifle pellets and slugs have no muzzle velocity: it is the user's chronograph figure.
Picking a load fills BC, drag model, velocity and weight; editing any of them leaves the preset.

Pistol and rimfire loads: 9 mm Luger and .45 ACP (Fiocchi, Sellier & Bellot, Winchester, Hornady); CCI's .22 LR
(the segmented Mini-Mag, Subsonic, Quiet-22 and Suppressor Max among them), .22 WMR and .17 HMR from CCI's 2025
catalog. Where the maker gives no BC, it is the G1 BC that turns the maker's muzzle velocity into its 50 yd velocity
(25 yd for the Uppercut) in ICAO air; a load without one takes its twin's (the Meat Eater the Maxi-Mag 40 JHP's).
The fit gives the published BCs back within 0.005 where both are known.

### 3.1 Shotgun

The firearm page's Type row (Rifle or pistol, Shotgun 12 ga) picks a 12 gauge shotgun (`core/ballistics/shot.c`): shot BB to #7 (US sizes) in lead
(11.0 g/cm3) or steel (7.86), 28 to 36 g, 2 3/4 or 3 inch shells; 9 pellet 00 and 27 pellet #4 buckshot; a slug.

| Figure | Source |
|---|---|
| Velocity | Rio's published loads: lead Game Load 32 g 1280 fps, 36 g 1250; BlueSteel 32 g 1360, 36 g 1350; Royal BlueSteel Magnum (3 in) 36 g 1400; #4 buck 1345; between them on a line; the 28 g loads, 3 inch lead, 00 buck (1325) and the slug (1560, G1 BC 0.08) assumed |
| Pellets | the payload over a pellet's mass (32 g of #4 lead: about 155) |
| Flight | one pellet against a sphere's drag (`BALL_SPHERE`), its BC its sectional density; the drag's transonic rise set so #4 lead from 1330 fps keeps about 870 fps at 30 yards, as published shotshell tables have it |
| Pattern | the choke's share of the pellets in a 30 inch circle at 40 yards (lead: cylinder 40 %, improved cylinder 50, modified 60, improved modified 65, full 70, extra full 75), the standard ratings |
| Steel | 10 points tighter than lead: steel stays round. Field & Stream measured 62.5 % against lead's 52.6 % through the same modified choke; Tom Roster finds lead through a full choke barely 70 % at 40 yards and steel 80 to 92 % |
| Spread | a normal spread round the pattern's center, growing with the distance (its angle fixed): the 30 inch share then follows the published tables (cylinder about 60 % at 30 yards and 27 % at 50) within a few points. Its core holds 90 % of lead's pellets (97 % of steel's); the rest are flyers, pellets deformed in the bore and the choke, 2.5 times as wide. The core's sigma is solved so core and flyers give the rating |
| Shot to shot | the spread 12 % wider or narrower at random each shot: the same load and choke pattern 20 points apart and more (American Rifleman, 1927 and 1946) |
| String | the shot string's length at the target: #4 lead 11 to 12 feet at 40 yards, #4 steel 8 to 9 (Roster), so about 96 and 71 mm a meter of the range |

Choosing the shotgun brings a rifle's zero and range in to 35 m and 30 m and its sight to the bead (5.2.2).

## 4. Profile

All inputs are `int16_t` values `ball_p[BP_*]`, stored as one codeplug settings record, key `0x000A`
([codeplug-settings.md](codeplug-settings.md)): version byte 3, count, then the values little-endian, 160 bytes at
most (`UI_BALL_REC_MAX`). Saved 3 s after the last change. A value out of its range on load takes its default. New
values go at the end. Versions 1 and 2 had 41 and 42 scopes: their custom scope loads as the last, after the bead.
The last value, `profile`, is the saved profile in use (4.2): 1-8, 0 none, set by loading or saving one, never by a
setting from the host (7.4).

A computer reads the record with the debug link's CPKV GET ([debuglink.md](debuglink.md) 3.27) and changes it a value
at a time through the radio (7.4).

### 4.1 The profile described

`tests/host/ballProfile` prints the profile as JSON, from the radio's own tables (`ui_ball_describe`, a host build of
`core/ui/ui_ballistics.c` with `BALL_DESCRIBE`), built as the radio ships the calculator. A computer that shows or
changes the profile reads it, not a copy of these tables. `ballProfileCheck.py` checks it.

| Field | Holds |
|---|---|
| `record` | the key (10), the record's version and its count of values |
| `builds` | the calculator's parts in the build described: `simulator`, `shotgun`, `weather`, `compass`, `navigate`, `profiles` |
| `profiles` | the saved profiles (4.2): `key` (the first slot's), `version`, `slots`, `name_max` and `values` (the indexes a profile keeps); `null` without them |
| `values` | each value in record order: `index`, `key` (`zero`, `cal`), `label` (its row's name), `kind` (`num`, `enum`, `pick`), `def`; a number or choice its `lo`, `hi`, `step`, `dec` (decimals of the stored number), `unit` and, for a choice or a short number, `choices` (`value`, `text` as the row shows it; the click's `choices_moa` for MOA turrets); a pick its `picker` (`cal`, `load`, `gun`, `scope`, `ret`, `target`) |
| `pages` | the radio's pages and their rows (value indexes): `shot` (the range and the incline), `rifle` (a rifle's or a pistol's: the firearm page), `shotgun` (with its switch), `weather`, `wind`, `scope`, `dope`, `coriolis` |
| `guns` | the firearm's types, in their menu's order: `value` (as stored), `text`; a rifle or pistol (0) alone without the shotgun |
| `calibres` | `value`, `text`, the firearms it fits (`guns`: a rifle or pistol, every one), the bullet diameter it sets (`bdia`), its loads (`first_load`, `loads`) |
| `loads` | `value` (the stored index), `cal`, `text`, and what picking it sets: `bc`, `drag`, `weight`, `mv` (`null`: the velocity stays) |
| `own_load` | what the load row shows for a load of one's own (load -1) |

### 4.2 Saved profiles

With `CONFIG_BALL_PROFILES`: 8 named copies of a gun's setup, a codeplug settings record each, key `0x0B00 + n`
(slot n + 1; [codeplug-settings.md](codeplug-settings.md)). A profile keeps the firearm (`gun`, `cal`, `load`, `bc`,
`drag`, `mv`, `weight`, `sight`, `zero`, `tsens`, `mvtemp`, `spin`, `twist`, `twhand`, `blen`, `bdia`, the shotgun's
`shot`, `payload`, `shotmat`, `shell`, `choke`), the scope (`scope`, `ret`, `mag`, `cunit`, `cclick`, `cffp`, `clo`,
`chi`), the dope chart's `dfrom`, `dstep`, `dto` and the rifle's `group`. Not the shot (range, incline), the weather,
the wind, Coriolis or the simulator's targets: loading a profile leaves them.

| Byte | Holds |
|---|---|
| 0 | version, 1 |
| 1 | the name's length n, 1-16 |
| 2 | the name, n bytes (the radio's characters) |
| 2 + n | count |
| then | count entries of 3 bytes: the value's index (4) and the value, int16 little endian |

A profile loaded takes each kept value it holds as a profile read does (a number out of its range: its default; a
value it doesn't keep: left out), then the picks agree (a calibre the radio has, a load of it, else one's own). The
values aren't held to the firearm's other values: what was saved comes back. A rename keeps the entries as stored.

The radio's screens: the main page's Profile row (7), its list (`ball-profiles`: the profiles, then Save as new while
a slot is free), a profile's page (`ball-profile`: Save changes, then Load, Rename, Delete) and the yes or no before
Delete (`ball-profile-ask`, No first). Save changes is on the profile in use alone, once a value it keeps has changed:
it saves the calculator's values into it, no question asked. Save as new names the profile in the name editor, from
the calibre's name. Load and a save go back to the main page. (The host's `S` saves into any slot: 7.4.) The profile in use is `profile` (4); it shows `*` after its name once a
value it keeps differs from what loading it would make (a hash of them). A write the store can't start (another is
running) waits and goes again each tick; another operation meanwhile says "Still saving: try again".

## 5. Optics

`core/ballistics/optics.c`: each scope's power range, field of view at both ends (cm at 100 m), focal plane,
objective, click, one turn of the elevation turret, travel, the elevation dial's limit over zero, reticles, turret
kind and zero stop. `OPT_GUESS` marks a figure the maker does not publish. A reticle is a pattern of marks at its
published spacings, drawn generically (`approx` when the maker publishes no full table).

### 5.1 Turrets

| Kind | Shows the turn by |
|---|---|
| `TU_PLAIN`, `TU_CAPPED` | the numbers on the knob alone |
| `TU_REVTRAK` | a flag in a window under the knob: 1, sliding to 2 over the first turn's last tenth; two rows of numbers, the upper one for the second turn; engraved steps climbing to it |
| `TU_RISE` | the knob climbs as it turns, uncovering a scale on its base: a line and the turn's first value for each turn |
| `TU_ZL2` | the zero lock's button stands up in the first turn and sinks into the cap once a full turn is dialed |
| `TU_DT` | a colored band under the knob in the second turn |
| `TU_PEK` | no clicks: lasered quarter-minute marks; a sensor reads it to 0.1 MOA |

The zero stop allows `zero_stop` clicks under zero (5 on the RevTrak scopes, 0 at zero, -1: none, down to the
travel's end). The elevation stops at the dial's limit or half the travel.

### 5.2 Red dot (`OPT_DOT`)

A red dot sight at 1x with no turrets (the Aimpoint Micro H-2: a 2 MOA dot, lit day and night). Zeroed at 50 m for
good, whatever the profile's zero: the calculator and the simulator use 50 m, and the shooter holds over or under.
The arrows and `*` only say so.

### 5.2.1 Iron sights (`OPT_IRON`)

A pistol's factory sights (a Glock's: a white U round the rear notch, a white dot on the front post), no glass and no
power: the simulator's view is the range at its own size, 105 mrad across the screen (a radio held at arm's length
shows about 6 degrees). Regulated as Glock does it: a center hold at 25 m, the hit at the top edge of the front post
with the post level with the rear sight's top and centered in the notch. The calculator and the simulator use a
25 m zero and a 15 mm sight height (the line of sight over the bore), whatever the profile's; those rows show the
sights' own values, dimmed. Picking them gives the profile a pistol's cartridge, 9 mm (unless the caliber is a pistol's
or a rimfire's), a pistol's zero and sight height (25 m and 15 mm, when they were over 50 m and 30 mm) and the range
25 m if it was over 50; off the shotgun's bead, a rifle or pistol again. The arrows and `*` say to hold over; `1`, `3` and the knob say
there is no zoom.

The view: the eye 600 mm behind the rear sight, the front sight 165 mm past it; the pistol drawn to those sizes
(the slide's back, its cover plate and tab, the rear sight, the front post and dot, the frame's beavertail). The hands
are a right-handed shooter's in the thumbs-forward grip: the web of the shooting hand high under the beavertail, its
thumb along the frame's left side pointing at the target (drawn in perspective, its tip toward the front sight), the
support thumb under it out of sight, the back of the shooting hand on the right. The eye stands 1.6 m over the ground.

The recoil: the pistol turns muzzle up about a point between the web of the hand and the wrists (80 mm under the rear
sight's top, 40 mm behind it) and comes back down: u e^(1 - u) of its peak, u the time over 60 ms (the peak at 60 ms,
about when the slide has closed again; back on the mark in about 0.4 s). The peak: 18 degrees for 2700 g m/s of
bullet momentum (a 9 mm 115 gr load; motion sensors on the rail read 20 to 24 degrees on compact 9 mm pistols in a
two-handed grip, recovered in about 0.4 s), the rest in proportion, 1 to 45 degrees. The slide runs back 34 mm in
11 ms and is home 20 ms later (a 9 mm pistol's slide, measured). The pistol is drawn in perspective from the eye as it
turns: the slide's top comes into view (flat and lit, its edges rounded off, the ejection port over the barrel's hood
on the right), the front sight stands up at its front and leaves the top of the view at the peak, the rear sight's top
shows, and the slide's back face and the rear sight ride up and toward the eye (foreshortened as they tip back); the
hands go with the frame, the thumb pointing where the bore points.

### 5.2.2 Bead and rib (`OPT_BEAD`)

A field shotgun's sights, with `OPT_IRON`: a 3.2 mm brass bead at the muzzle and a 2 mm steel mid bead on an 8 mm
vent rib, looked down from the comb. No glass, no power: the view is 140 mrad across (about 8 degrees). The pattern
centers on the bead at 37 m (40 yards), the bead's top 20 mm over the bore; those rows show the bead's own values,
dimmed. The view, from the eye: the rib's matte top 12 mm under the eye from the breech (280 mm on) to the muzzle (990
mm, a 28 inch barrel), its cross grooves every 15 mm and its edges lit, the blued barrel beside and under it with the
sky caught in a stripe either side, the receiver's top running off the bottom of the view; the front bead's top on
the mark, the mid bead a little under it. In the recoil the range drops away under the bead and comes back. Picking
the bead makes the gun a shotgun.

### 5.3 Laser rangefinding scope (`OPT_LRF`)

A hold scope: its capped turrets stay at zero. The range button (`*`) fires the laser along the reticle's center.

- What it reads: the first thing on the beam. The target (with a spot half a milliradian across, so a graze reads),
  the gong's stand, a fir on the snowfield, else the ground: the slope's plane through the bench's feet, reached where the beam has come down
  the eye's height (600 mm), out to the far ground's edge 40 ranges away, or uphill the crest just past the target.
  Sky and mountains give no reading.
- Limits: 34 m (37 yd) to 1829 m (2000 yd) on paper or steel, 1646 m (1800 yd) on hide or dirt.
- A reading: the holdover there from the profile in still air (the scope's inclinometer and air sensors: here the
  weather page), lit on a column of 177 points 1/5 MOA apart at 20x (35.2 MOA). The column is in the rear focal plane, so the
  points are farther apart at lower power; the scope moves the lit point to match. Past the column at this power:
  ZOOM OUT. Over 63 MOA, or a range the bullet does not reach: TOO FAR.
- No reading: RANGE ERROR, and the default holds every 100 m to 900 m light.
- Display (rear focal plane): the reading; the ShotCall X when the energy there is under the simulator's setting;
  battery, DA AUTO, temperature; the wind as the number of the reticle's wind marks to hold for a 10 mph wind across;
  energy and speed there; the level.
- Long `5`: the aim moves so the lit point is on the target.

### 5.4 Digital elevation dial scope (`OPT_PEK`)

The dial has no clicks: Up and Down move it 0.1 MOA, held 0.5 MOA, silently. Windage clicks a quarter minute.

- A table of come-ups from the zero out, 40 rows every quarter of the zero range (5 m at least), with the profile's
  wind and incline, is worked out when the profile changes.
- The display (rear focal plane) shows the distance the dial is set for, read back from the table; under the zero
  `<` and the zero range, past the table `>` and its last range. Under it the wind's hold there (L or R, MOA); the
  battery; the inclinometer's mark on the left when the rifle points up or down (the distance is along the line of
  sight then); the level.
- `*` dials the solution for the target.

## 6. Sounds and steel

Beeps `BEEP_SHOT`, `BEEP_GONG`, `BEEP_GONG_BIG`, `BEEP_SPRAY` ([radio-features.md](radio-features.md)). A plate's ring
is a delayed beep with a gain (`radio_req_beep_gain()`): the delay is the bullet's flight plus the distance over the
speed of sound at the weather page's air; the gain falls as 1/r past 100 m and grows with the square root of the
energy.

`core/ballistics/steel.c`: a plate swings as a compound pendulum on its chains and twists about them, from the
bullet's momentum, in Q16 steps of 1/512 s, damped. The plates are 1/2 inch AR500 (500 Brinell). 12 inch gong: 305 mm,
7.27 kg. IPSC silhouette: 450 x 760 mm, 25.9 kg.

What a hit leaves (`steel_strike`):

| Bullet | Mark |
|---|---|
| lead core, up to 2800 fps; solid copper, up to 2600 | the paint knocked off in a splash |
| faster than that | a pit: the plate's makers keep their minimum distances so a bullet arrives slower |
| armor-piercing core (the `API` and `AP` names) | a hole while it can go through, a dent short of that (half way), a pit below |

An armor-piercing core's depth in armor plate is taken as 0.242 mm for each J/mm2 of its energy over its diameter
squared, set by the US .50 M8 API's 22 mm at 100 yd; the .30-06 M2 AP's 0.70 in (18 mm) is near it. The
plate's 12.7 mm counts as 16.5 mm of armor plate. Through it, the bullet keeps the root of the share of its depth
left: out at v sqrt((depth - 16.5) / depth). The plate swings from the momentum the bullet lost, not all of it.

Steel plates keep their pits, dents and holes when repainted (9); long 9 hangs a new plate.

## 7. Calculator

Ballistics on the main menu (8, after Settings). The main page puts the solution at the range over its rows, as what
to dial: "Up 1.4 mil = 14 clicks" (past the turret's travel, "Hold over" and the angle), the wind the same way ("Left
0.3 mil = 3 clicks", or "No wind to dial"), then the speed (fps) and energy (ft-lb) there. Its rows: range, the saved
profile in use (4.2; with `CONFIG_BALL_PROFILES`, and no number, so the rows under it keep theirs), firearm
(its type, then calibre, load, BC, drag, velocity, weight, sight height, zero, powder sensitivity, spin drift),
weather (temperature, pressure or altitude, humidity; the row shows "15°C, 0 m"), wind (zones), incline, scope (scope
and reticle pickers, or a custom scope; without the simulator: Turrets, the unit and the click in it, "MRAD 0.1"),
dope chart (from, step, to), Go shoot (the simulator), Coriolis (7.1; the row shows "Off", or the bearing, "On, 87°").

The latitude follows the GPS: while it has a fix the profile's latitude is the fix's to a tenth of a degree, the row
says so ("42.4° N, GPS") and OK on it says "Latitude from the GPS" instead of opening it; without a fix it stays the
last one and can be typed. It moves on only past 0.06°, so a fix wandering over a tenth's edge doesn't store the
profile again and again, and a change works the solutions out again. The bearing is typed, set by Range from map, or
a compass's (7.2).

The dope chart (`ball-dope`): a row a range from From to To, either way round, every Every; 40 rows at most
(`DOPE_MAX`), with "40 rows at most" under the last when more were asked for. The columns: the range; the elevation
in the scope's unit to a tenth, `-` for down; the wind's correction the same way with `L` or `R`, only with a wind
entered (a zone in use with a speed): spin drift and Coriolis alone leave it out; the speed (fps) and the energy
(ft-lb). No clicks: the angle says them. A row past where the bullet was followed (2) shows `-`; the main page's range
is in the focus color. Each column is as wide as its widest text in the whole chart, its heading's too, so scrolling
never moves them, right-aligned, the room left over shared out between them, at least 4 px apart. A chart too wide for
the small font takes the tiny one; too wide for that, it leaves out the energy, then the speed.

With `CONFIG_WEATHER` the weather page starts with Weather from (Sensor, the default, or Typed), a row with the live
reading (a weather instrument on the host port's, else the nearest APRS weather station's within 30 km), and the radio's
weather settings: Cable weather and APRS weather. With Sensor and a reading, its temperature, station
pressure and humidity replace the typed ones, which are dimmed, and the main page's row shows where it comes from,
"Cable, 22.6°C" or "ZL1ABC-13, 15.0°C" ([weather.md](weather.md) 3.2).

A rifle and a pistol are one firearm: its page starts at the calibre, one list of every calibre (a rifle's and a
pistol's: 9 mm, .45 ACP, .22 LR and .22 WMR among them), and picking a calibre opens its loads. The zero and the
sight height are the profile's own. With the shotgun's switch a Type row comes first: Rifle or pistol, or Shotgun
12 ga. Changing it brings a zero, sight height and range to suit when they were the other type's (the shotgun's
35 m; a rifle's 100 m and 45 mm) and the type's own sights (the shotgun's bead, 5.2.2; off it, the default scope).
Rifle or pistol opens the calibre list. A profile saved when a pistol was a type of its own (2) reads as a rifle or
pistol, its calibre, zero and sight height as they were. Numbers are typed in
place: digits from the right, Up and Down step to the next multiple of the row's step (the range's is 20 m: a typed
315 m goes up to 320 and down to 300), `*` the sign, OK sets, Back cancels.

Map targets (with `CONFIG_NAVIGATE`): Mark target saves a target waypoint where the range and the bearing in use put
it, then a shot waypoint where the radio is; Range from map takes the range and bearing from the radio to the last
target (the bearing as the typed one: with the compass's in use, the toast says "Range from the map, bearing from the
compass"). The map draws each shot joined to its target with the distance between them
([navigate 5](navigate.md#5-screens)); its Hunt marks setting hides them.

### 7.1 Coriolis

One switch for both parts of the earth's turn (2.1), off at first: the sideways part, from the latitude, and the up
and down part (Eötvös), from the bearing too. Its page (`ball-coriolis`): Coriolis (on, off), Bearing from (Typed,
Compass), Compass (its reading), Bearing (typed), Latitude. Without the compass (7.2) it has no Bearing from or Compass
row. The main page's row: "Off", or the bearing in use, "On, 87°" ("Compass, 87°" while the compass's is used).

Over its rows the page says how far Coriolis moves the shot at the range, the solution with it less the one without,
worked out in the tick: "At 300 m it moves the shot 0.5 cm left, 0.6 cm up (0.0 mil)"; off, "On, it would move the
shot 0.5 cm left, 0.6 cm up at 300 m (0.0 mil)". Sideways first, then up or down; a part under 1 mm is left out,
"under 1 mm" when both are. The angle is the larger part's, in the scope's unit.

Bearings are shown and typed from the navigation's north (Navigate > Settings > North): true, or magnetic with its
variation, "67°M". They are kept true (`BP_BEAR`). Without `CONFIG_NAVIGATE`, true.

Dimmed while Coriolis is off: Bearing from, the typed bearing, the latitude. The typed bearing also while the
compass's is used, and the Compass row while its reading is not used.

### 7.2 Compass

With `CONFIG_WEATHER` (`COMPASS_BUILT`: `core/ballistics/compass.c`) the host port takes NMEA 0183 heading sentences
as `$` lines beside the weather's, with KISS on or off ([weather.md](weather.md) 2): any talker, the checksum
required.

| Sentence | Fields | Taken as |
|---|---|---|
| `HDT` | heading, `T` | true |
| `HDG` | the sensor's heading, deviation, `E`/`W`, variation, `E`/`W` | the heading plus the deviation: with the variation added, true; without it, magnetic |
| `HDM` | heading, `M` | magnetic |

A heading out of 0 to 360°, a deviation or variation past 180° or without its letter, another reference letter or a
malformed number drops the sentence (still the compass's: not passed on). Kept to 0.1°, fresh for 5 s
(`COMPASS_STALE_MS`).

A magnetic heading is made true by the navigation's variation, which it has only while its North is magnetic. Without
it the Compass row says "67.0°M, no variation", OK on it says to set them, and the typed bearing is used.

With Bearing from at Compass and a heading it can make true, the solver and Mark target take it to the whole degree;
a whole degree's change works the solutions out again (nothing is saved). OK on the Compass row copies it into the
typed bearing: a bearing taken once, the compass pointed at the target.

### 7.3 An aim: a phone's or a rangefinder's

A phone pointed at the target (the Pi's Sight page) or a rangefinder sends the bearing, the angle up or down and the
range to it, taken once: a sentence of our own on the host port, with the compass's (7.2),
`$PTNBA,<sequence>,<P|R>,<bearing>,<T|M>,<incline>,<range>*hh`:

| Field | Holds |
|---|---|
| sequence | a number for the aim: the sender sends each aim three times, the radio takes it once |
| `P` or `R` | from a phone or a rangefinder |
| bearing, `T` or `M` | degrees from true or magnetic north, 0 to 360; empty: none |
| incline | degrees up (+) or down (-), within 90; empty: none |
| range | meters along the line of sight, 1 to 9999, rounded to the meter; empty: none |

Fields at the end may be left out. One malformed field drops the sentence; with no bearing, incline or range it is
dropped too. The checksum is required. A new aim, on any screen, sets the range (within the range row's 10 to 3000 m),
the typed bearing (true; a magnetic one by the navigation's variation, which it has only while its North is magnetic,
else left out) and the incline, to the whole degree within its ±75°, and says so in a toast: "From the phone: 88°,
+12°", "From the rangefinder: 412 m, -8°" ("; magnetic bearing left out"). The profile is read first if it hasn't
been since the radio started, and saved as after a change (at once away from the calculator). Bearing from is left as
it is: with Compass and a heading, the compass's bearing stays the one in use.

Which angle comes is the sender's choice: the Pi sends a phone's angle only while no rangefinder is connected to it,
so a rangefinder's is the one used whenever there is one.

### 7.4 A setting from the host

A computer changes the profile a value at a time (the Pi's settings page): a sentence of our own on the host port, with
the compass's (7.2), `$PTNBS,<sequence>,<index>,<value>*hh`: the value's index in the record (4) and the value as
stored (`$PTNBS,4183,7,200*hh`: the zero range, 200 m). Sent three times with one sequence number: taken once. Each
new one is queued, 16 at most (a later one is dropped). A malformed field drops the sentence.

And an operation on the saved profiles (4.2), with `$PTNBP,<sequence>,<S|L|R|D>,<slot>,<name>*hh`: save the
calculator's setup into slot 1-8 (`S`; 0: the first free one), load it (`L`), rename it (`R`), delete it (`D`)
(`$PTNBP,4184,S,0,Tikka 308*hh`). The name, 1-16 printable characters but `$ * , ! \ ^ ~` and no space at either end,
names a new profile and a rename; a save over a profile keeps its name when it's empty. It is queued with the settings,
in the order they came, under one sequence number with them, sent three times and taken once; 2 wait at most (a newer
one is dropped). The radio does it as its own screens do and says so: "From the Pi: Saved Tikka 308", "From the Pi:
No such profile", "From the Pi: 8 profiles at most: delete one first". `BALL_BOOK` in the VERSION features says the
firmware takes them.

The radio applies each, on any screen, as its own row or picker does: a number is held to its range, a load's BC,
drag model and weight (and velocity, where its maker gives one) come with the load, a calibre comes with its bullet
diameter and first load, the firearm with what the firearm menu changes, and a BC, drag model or weight typed makes
the load one's own. The bearing is taken as stored, from true north. A pick the picker hasn't (a calibre the firearm
can't have, a load of another calibre, an index past the record) isn't taken. One toast says what came: "From the Pi:
Zero range 200 m", "From the Pi: 2 settings; 1 not taken". The profile is saved at once, so the computer reads back
what the radio made of it (4). `BALL_SET` in the VERSION features says the firmware takes them.

### 7.5 The calculator for a computer

A computer that shows the calculator (the Pi's settings page) reads it as it is now with the debug link's BALL
([debuglink.md](debuglink.md) 3.36): the profile's values, the solution and Coriolis's effect as the screens show them,
the weather sensor's reading, the dope chart's rows, and a counter that moves when the saved profiles may read
differently (4.2: the computer reads them again with CPKV GET). Its asking keeps the radio working them out on any
screen for 5 s:
the solution first, then (a tick on each: one solve a tick) the chart and the effect when it wants them. The profile
is read when a computer first asks, as an aim reads it. The radio publishes them (`core/ballistics/live.c`) whenever
something changed while a computer watches; the serial says when. With a setting from the host (7.4) that makes a
change on either side show on the other within about a second: the Pi asks twice a second, and a change it sends is
read back a moment after. `BALL_LIVE` in the VERSION features says the firmware has it.

### 7.6 The calculator on a computer of its own

`tests/host/ballEngine` is the calculator as the radio runs it, for a computer that keeps a copy of the radio's
profiles (the Pi) and works out the solution while the radio is away: the UI simulator built as the radio ships the
calculator (4.1), with the radio's host port code (`core/ballistics/compass.c`) reading the sentences. The release
carries it built for the Pi's 32-bit and 64-bit systems (static, with `zig cc`), in its `pi-tools` archive:
`tools/ball-engine-armhf`, `tools/ball-engine-aarch64`. `ballEngineCheck.py` checks it against the calculator's
flows, and the release's builds under an emulator.

A run reads its standard input, a line each:

| Line | Holds |
|---|---|
| `record <hex>` | the profile's record as stored (4); without it, a new radio's |
| `book <slot> <hex>` | a saved profile's record, slot 1-8 (4.2) |
| `weather <temp> <rh> <press>` | the weather sensor's reading: 0.1 °C, 0.1 %, the station pressure in 0.1 hPa; `-` for one it hasn't; without it, no sensor |
| `fix <lat> <lon> <alt>` | a GPS fix: 1e-7 degree, meters; without it, no GPS |
| `$PTNBS`, `$PTNBP`, `$PTNBA` | the sentences of 7.3 and 7.4, in the order the radio would take them, each in a tick of its own |

and writes one JSON object:

| Field | Holds |
|---|---|
| `record`, `book` | the records as stored after the run, hex (`book`: 8, `""` for none) |
| `said` | each sentence's toast, `""` for none (a sentence dropped) |
| `state` | as the debug link's BALL gives it (7.5): `serial`, `flags`, `unit`, `count`, `values`, and the texts `main`, `effect`, `sensor` (the radio's characters, Latin-1) |
| `rows` | the dope chart's: `m`, `ok`, `up` and `wind` (µrad), `fps`, `ftlb`, `tof_ms` |

Input it can't read: exit 2 and a line on standard error. A run starts as the radio does (the records read when a
computer first asks), takes the sentences, then waits 3 s and more for the save, the solution, the chart and the
effect. Its records, read back in, give the same state and save nothing, so a computer keeps the records and runs it
again with each change. The navigation's North is true: a magnetic bearing is left out (7.3).

## 8. Simulator

### 8.1 Live targets: terminal ballistics

A live target (red stag, magpie, rabbit, Bigfoot, the green alien, the reptilian, mallard, Canada goose) is drawn
from three sides: broadside, head on and going away. The menu's Live target row turns it: broadside, quartering away
or toward (the broadside figure narrowed; for the upright cryptids the front one), facing, facing away. Each side has
its own figure and its own organs, and a hit is read on the figure as drawn. The row turns the car (8.2) too, square
on only.

A hit shows a cutaway for 4 s in the camera's place, in 3D: the creature from that side, twice as close as its
whole figure and centered on the hit, turned about the hit's upright line (50 degrees, rocking 20 either way every
3 s) and seen x-ray: its far side gray behind, its near side in its colors, each organ at the depth it spans
(an ellipsoid: its width turned with its depth), with its organs (broadside, the stag also shows the diaphragm, the
windpipe, the carotid, the aorta, the neck's spine and the shoulder bones), the hole in the near side and the path
through the depth (its channel and the stretch around it); under it the wound track through the body's depth (below);
then the organs it passed through, the worst first, how it came out or where it stopped, and what that does. A brief puff: red blood, green for
the alien, sparks where a bullet rang off.

| Step | Model |
|---|---|
| Bullet build | from the load's name: soft point, bonded, polymer tip, monolithic copper, FMJ, match, air pellet, air slug, pistol JHP, rimfire hollow point, rimfire lead round nose, rimfire segmented (one's own load: soft point) |
| Expansion | fully open at or over the build's opening speed (1600 to 2400 fps; pistol JHP 950 fps, rimfire HP 1250), less under it, not at all a ramp under (600 fps; JHP 250, rimfire HP 300); FMJ, round nose and pellets barely |
| Pistol JHP | open to 1.6 times; over 1200 fps it opens too fast and goes less deep (at 1800 fps a soft point's depth) |
| Segmented (CCI) | opens into three equal pieces after a 3 cm neck: each a third of the momentum, going 100, 80 and 60 % as deep, fanning out about 15 degrees; it keeps 34 % in the main channel |
| Penetration | momentum over the opened frontal area, by the build (calibrated so a .308 150 gr soft point at 2600 fps goes about 50 cm in soft tissue) |
| Temporary cavity | the opened diameter times 2 at 1000 fps, growing with speed (about 6.5 times at 2500 fps); half for FMJ and pellets |
| Neck | the narrow channel before the bullet opens or an FMJ turns: 2 cm polymer tip, 3 cm soft point and bonded, 4 cm copper, 6 cm match, 12 cm FMJ, none for pellets and shot; longer the less it opened (12 cm unopened) |
| Kept | the weight it keeps: 50 % polymer tip, 65 % soft point, 70 % match, 90 % bonded, 95 % slug, 96 % pistol JHP, 90 % rimfire HP (down to 65 % at 1700 fps), 98 % copper, all of an FMJ or a round nose (a 5.56 mm FMJ over 2700 fps breaks at its cannelure: 60 %, a 10 cm neck; a pistol FMJ under 1400 fps does not turn); more the less it opened |
| Path | the body's depth from that side; 1.4 times quartering on the animals, 1.2 times on the upright |
| Organs | each side's organs as ellipses with the depths they span along a shot; those the channel passes through, deep enough |
| Exit | the path longer than the body: the exit about 1.3 times the opened diameter |

What a hit does, by the worst organ it reached:

| Organ | Outcome | Goes over |
|---|---|---|
| brain, spine, a bird's neck | down at once | at once |
| heart, aorta, carotids and jugulars (the alien's core) | down in 50 m | after 2.5 s (small game at once) |
| lungs | down in 100 m | after 5 s (small game at once) |
| a bird's wing | down, a runner | at once |
| liver | dies in hours | stays up |
| gut | may go far | stays up |
| shoulder, hip, breast muscle | wounded | stays up |

The wound track, from the side with the entry at the left: the neck at the bore's width, the stretch's tears out from
the line as far as the temporary cavity went (widest 30 % of the way along it, four times its width long), the
channel the opened bullet cut, a fragment in the stretch for every 5 % of its weight lost, and the bullet where it
stopped or its way out the far side.

Gel block: 10 % ordnance gelatin, two of the FBI's 15 x 15 x 40 cm blocks end to end on a stand, shot end on. A hit
cracks the block's face as far as the stretch went (the block splits where it goes past its sides), and a panel shows
the blocks from the side until the next shot or a fresh block (9): every 10 cm marked, the track at the height the
bullet went in (the tears drawn to the block's height), then the depth (or through), the expansion, the stretch and
how deep it was widest, what the bullet kept, the neck. The toast gives the depth and what it kept.

Small game is the rabbit, the magpie, the mallard and the goose. A shotgun pattern puts a target over with three
pellets in the vitals or one in the brain or the spine. A bird drops when it goes over: the magpie off its post, the
flying birds out of the sky.

The cryptids are modeled from their witnesses: the reptilian's scaled hide takes 60 mm and 15 % of the
penetration; Bigfoot's bulk 15 %. The little green men, from the 1955 Kelly-Hopkinsville account in which shots rang
off them like a bucket, turn anything under 3000 ft-lb (a ping, the target knocked over); their lore gives them a
large brain and a small core. Their witnesses (shooting a .22 rifle and 20 and 12 gauge shotguns) describe bodies
like shimmering silver metal that glowed, a hit that rang like shot in a bucket and flipped one over backward, and the
creature back up and floating off at once: a hit on the alien knocks it over with a ping, up again in 1.5 s.



### 8.2 The car

A generic sedan: 4.6 m long, 1.8 m wide, 1.45 m tall, its wheels 2.7 m apart (650 mm tires on 17 in five-spoke
wheels), red, its steering wheel on the right. It is drawn broadside (its right side), head on and from behind, and
shot square on only: its parts are known along those three lines, so the Live target row passes over quartering for
it and a quartering facing shows it broadside. Its middle is 725 mm up.

Each side has its parts in the order a shot meets them (core/ballistics/vehicle.c): each an extent across and up,
the depth it spans along the shot, a lean or a rake, its material and how much of it is in the way (one sheet, or a
part's walls with air between: a door's skins, an engine's walls, a radiator's tubes). A part round across the way (a
brake disc or a hub end on) is in the way for its chord at the shot's height. Some parts are only drawn (the roof,
the floor, the hood and trunk lid from the side: no shot runs along a sheet; the tires' treads and the rims' barrels,
in the way as their sides).

- From the side: the fenders and quarter panels; the doors (the skin, the side-impact beam, the window's lower half
  down in the door, its winder's rail and motor, the speaker, the lock, the inner panel, the trim and its armrest);
  the A, B and C pillars (the seat belt's reel low in the B), the sills and the roof rails (box sections of
  high-strength steel); the side windows; the wheelhouses' inner walls; the seats on their rails (the pan, the
  cushion, the back and its frame, the headrest), the back seat; the floor's beams under the seats (drawn); the
  tunnel and the exhaust pipe in it, the console and the gear lever; the dashboard, its beam, the heater box, the
  gauges, the center screen, the passenger's airbag, the steering wheel with its airbag, the driver's pedals. Under
  the hood an inline four across the bay: the block (its four bores), the head and cam cover, the oil pan and its
  oil, the exhaust manifold in front, the intake behind, the A/C compressor, the starter, the engine mount; the
  gearbox, the alternator, the battery, the coolant tank and its coolant, the air filter's box, the fan, the
  radiator and its water, the A/C condenser; the brake booster on the firewall and its master cylinder; the frame
  rails, the front subframe, the steering rack, the drive shafts, the struts (a damper in its spring) and their
  towers; the catalytic converter under the floor; the bumpers, their beams, the lights; the fuel tank under the back
  seat (its pump drawn in it), the rear axle (a beam across) and springs, the rails, the muffler, the spare wheel
  down in its well; the wheels (the tire's two sidewalls, the five spokes, the vented brake disc, its caliper, the
  hub, the knuckle).
- From the front: the bumper, plate and grille, the bumper beam, the headlights, the frame rails, the condenser,
  the radiator, the fan; the hood; the engine end on (the exhaust manifold, the block with the one bore the shot
  crosses, the head, the cam cover, the oil pan, the intake), the A/C compressor, the engine mount, the alternator,
  the starter, the gearbox, the battery, the coolant tank, the air filter's box; the subframe, the rack, the drive
  shafts, the struts and towers, the brake booster and master cylinder, the catalytic converter, the firewall; the
  windshield and its pillars, the dashboard, its beam, the heater box, the gauges, the screen, the passenger's
  airbag, the steering wheel, its airbag and column, the pedals; the seats, the console, the gear lever, the
  exhaust pipe, the floor's beams, the back seat, the bulkhead, the parcel shelf, the rear window; the fuel tank
  (its pump drawn), the rear axle and springs, the muffler, the spare wheel; the trunk lid and rear panel, the bumper
  beam and bumper, the taillights; the wheels end on (the tread and the rim's barrel front and back, the brake disc
  and hub round across the way, the caliper behind the disc). From behind, the front's parts turned round.

| Material | What a millimeter takes |
|---|---|
| mild steel | 60 J of a 9 mm bullet's energy |
| high-strength steel (beams, pillars) | 100 J |
| cast iron (the engine, brake discs) | 75 J |
| aluminum | 30 J |
| laminated glass | 15 J |
| tempered glass | 10 J |
| lead (the battery) | 25 J |
| plastic, foam, rubber, fuel, water | as 2, 0.08, 1.3, 0.75 and 1 mm of gelatin |

A hard part costs its figure times its thickness, and as much again for every 3 mm of each wall (glass: every 30 mm),
times the bullet's width over 9 mm and how much it spreads on it; the bullet's speed and its depth in soft things go
down with the energy it has left. A soft part costs the gelatin it is worth. A pointed bullet that doesn't open (a
full metal jacket, a solid copper one) and spends a tenth of its energy or more on a hard part comes out of it
tumbling, as the FBI's barrier tests see bullets lose their stability: every hard part after costs it 1.6 times as
much, and it goes three quarters as deep in soft things (a 9 mm's does after a door's skin, a rifle's doesn't). The
first hard part decides the bullet's build: a hollow point plugs and goes 30 % deeper in soft things after it, a soft
point or a hollow point spreads (30 % more on the next hard part), a segmented one breaks in three (a third goes on),
a varmint bullet (polymer tipped, 6 mm and under) comes apart (40 % goes on, a sixth as deep). A windshield turns a
bullet toward the glass's face: down from outside, up from inside, 1 degree plus 4 times (1100 fps / its speed)
squared, at most 8 (2 to 8 at a pistol's speed, about 2 at a rifle's); it strips a cup-and-core jacket (70 % goes on)
and breaks up a fast light one (5.7 mm and under over 2700 fps: 40 %). Tempered side and rear windows shatter and
fall out.

That matches what the testers found: door skins and tempered side glass let most bullets through, a door's window
winder or a pillar stops a pistol bullet, a windshield turns a bullet down and strips its jacket (as the FBI's auto
glass tests find), the engine block stops small arms from the front, a .50 BMG among them, and flattens what hits
it; the wheels with their brakes stop some bullets and not others; a pistol bullet in at the tag bracket goes on
through the seats into the dashboard; a bullet through a fuel tank leaks it and lights nothing.

What the shots did stays until a fresh car (9) or another target: holes (bare steel round them in metal, none in
plastic), the windshield's star of cracks, a side or rear window gone (the dark cabin and crumbs), broken lights, a
tire going flat (a 9 mm hole in a sidewall empties it in about 105 s, in the tread in about 3 s; as the hole's area,
twice as fast over 2000 fps, 2 s to 20 min), the car settling onto a flat tire (that corner 65 mm down, the body rigid
over the tires, the tire squashed and spread on the ground), steam out of a holed radiator after 2 s, fuel, coolant,
oil and brake fluid dripping into puddles.

A shot shows a cutaway for 8 s where the camera goes (on a screen 200 pixels wide or more, most of its width): a
slice of the car along the bullet's path, the shooter's side on the left, the car's shape behind it dim (from the
side its front, from the ends its side), the ground under it. On it every part the slice cuts, drawn as what it is:
the outer skins in the car's paint, steel and iron gray, aluminum pale, glass and coolant blue, plastic and rubber
black (a tire's section edged gray), foam brown, fuel red, oil brown; box sections (rails, subframes, sills, pillars,
the tunnel, the strut towers, the pans and manifolds) hollow; tubes (the door beams, the dashboard's beam, the rack,
the rear axle) round in section or a hollow bar along the way; the engine's block with its bores, the pistons in them
(across: the outer two up, the inner two down), the rods and the crank along its foot (end on: the one bore with the
water jacket either side, the crank's throw and counterweight); the head with its cams and valves; the gearbox's
gears; the battery's plates and terminals; the radiator's tubes and tanks; a brake disc's two faces (end on the disc
and its hat), its red caliper; the springs coiled on their dampers; the seats, the headrests on their posts; the
steering wheel's rim in section; a wheel's spokes end on; the brake booster's drum and its diaphragm, the master
cylinder and its reservoir, the starter and its pinion, the compressor's pulley, the air filter's pleats, the
catalytic converter's honeycomb, the pedals, the gauges' dials and the screen's glass, an airbag's inflator and its
folded bag, the belt's reel, the engine mount's rubber in its bracket. Over them the bullet's line through the parts
(turned where a windshield turned it, its bits ahead where it broke up), a red dot where it stopped or an arrow out
the far side; under it the parts it went through in order, how it ended (out at its speed, or stopped and by what)
and the most telling effect: a fuel, brake fluid, radiator, coolant, oil or battery leak, flattened on the block, a
tire's time to flat, the turn at the windshield, a window shattered, a light broken, what it came out of tumbling, or
what the bullet kept. The toast gives the effect (or how it ended).

The reptilian can ride in the car (**Reptilian** in the menu, after the facing: not aboard, driving, passenger),
2.13 m in a sedan 1.45 m tall: its seat as far back as it goes, its hips at the cushion's front, its body leaning back
45 degrees, its neck bent to look ahead (its head 20 degrees forward of upright), the top of its head at the roof's
lining, its hands on the wheel or on its knees, its knees under the dashboard. It shows through the glass: from the
side its head and shoulder over the door (the B-pillar behind its head; the passenger behind the driver's seat and
headrest), head on its face and hands over the dashboard behind the wheel, from behind the back of its head and its
shoulders past the back seat's headrests. Its figure is the standing reptilian's, turned so: its body about its
hips, its head about its neck.

In the shot it is a body among the car's parts (core/ballistics/vehicle.c's someone aboard, VM_HIDE): its body,
neck, head and snout, upper arms and forearms, thighs and shins, each a limb round its line (from the side across the
car, as wide as its shoulders' insides; head on and from behind its body as wide, raked back with its lean), round in
section (a shot near a limb's edge crosses less of it). Its hide takes 70 mm of gelatin's worth to get into, each
millimeter of it 1.18 mm (the terminal model's reptilian); where its parts overlap the bullet goes through it once,
its hide only on the way in. Its organs are the standing reptilian's (8, the side's), each an ellipsoid: the gut, the
liver on its right, the lungs, the heart, the spine, and the brain in its head; the bullet reaches those along its
way from where it went into the body to where it stopped or came out of it. So the car is cover where it stops the
bullet short of the reptilian (the engine block head on, a pillar, the dashboard's beam) and only
concealment where it doesn't (a door's skins, the glass, the seats): what reaches the reptilian is what the car left
of the bullet, slower, plugged, flattened, stripped or tumbling.

The words: the worst organ and what it does to someone sitting (the brain or the spine: down at once; the heart: out
in seconds; the lungs: out in a minute; the liver: dies in hours; the gut: still in the fight), a limb or its head
wounded, the body hit not the vitals; or, its line on it, what stopped the bullet short ("Cover: Engine block"). The
toast gives them before the car's effect; the cutaway adds them under it. Shot down (the brain, the spine, the heart
after 2.5 s, the lungs after 5 s), it slumps, its head on its chest, until a fresh car or another seat; the next shots
meet it so. In the cutaway it is drawn where the slice cuts it, in its green, with its organs in theirs (the lungs
pale, the heart red, the liver brown, the gut green, the spine and brain white), the whole car's length shown when it
is in the shot's way.

The view through the scope at the profile's range, on a range with mountains, clouds, wind flags, and the target.

| Key | Action |
|---|---|
| OK | fire |
| Up, Down, Left, Right | elevation and windage, a click a press, to the stops |
| 2 4 6 8 | aim (about 3 pixels a press: finer at higher power); long: 5 times |
| 5 | aim back on the target |
| 1, 3, the knob | power down, up (the knob a step a detent); long 1, 3: the ends. The keys stand either side of the power ring |
| 7 | target camera |
| 9 | spray can (plates), or a fresh target; long 9 on steel: a new plate |
| 0 | turrets to zero |
| `*` | dial the solution, or range (5.3) |
| # | menu: target, live target's facing, the reptilian in the car, range theme, wind flags, range, turrets at zero or dialed, hit flasher, chronograph and its distance, group, power, reticle, ShotCall X energy |

- Aim: on the target by default, the turrets dialed from a 100 m zero (or left at zero).
- The view: the field of view at the power; the exit pupil under 2.5 mm darkens it; the reticle true at every power
  in the first focal plane, at its calibrated power in the second.
- Targets: paper rings or grids, a 12 inch gong, an IPSC plate (both on a rebar stand, an optional hit flasher on the
  left leg flashing HIT in Morse, .... .. -, 120 ms a unit, twice: `steel_flasher`), a red stag (1.26 m at the withers, a royal's twelve points, the mane of the roar,
  the cream rump patch), a magpie on a fence post, a rabbit, Bigfoot (2.3 m), green alien (1.07 m, hands up),
  reptilian (2.13 m: green with snakelike scales, glowing red eyes, three clawed fingers, as the 1988 Scape Ore Swamp
  witness told it), a mallard drake and a Canada goose in flight, held still at 2.5 m and 3 m up for patterning, a
  ballistic gel block (8.1), a car (8.2).
- Strikes: holes about the bullet's diameter; on steel the paint comes off in a splash growing with the energy, and
  a pit, dent or hole (6); a miss low or beside raises dust, more with energy and less with distance.
- A shotgun's pattern: every pellet where it crossed the target's plane, in the scene and in a close-up for 6 s (on
  paper and steel on the right, beside a live target's cutaway on the left): the target as it stood when the string
  got there, the pellets on it red and those past it black, the 30 inch circle round the pattern's center, how many
  hit, how many fell in the circle, the string's length. A live target's cutaway shows the whole creature and every
  pellet in it (up to 40): its hole and its path as deep as it went, red where it reached the vitals, and the
  pellets' count and depths.
- Close-up: a hit on paper or steel opens a panel for 6 s. Paper: the face zoomed to fit the point of aim and the
  hit, the aim as a red cross, the ring scored (rings: "Ring N", the offset, the shots' score out of 10 each) or the
  offset with the clicks that move the group onto the aim (grids: "Dial 3 down, 1 left", or the hold for a scope
  without turrets) and the group's size and angle. Steel: 150 mm of the plate around the hit, what the hit did
  ("Through the plate", "Dented", "Pitted", "Paint off"), the energy in ft-lb, and the plate's counts of holes, dents
  and pits.
- Themes: alpine (snow above a snowline), desert (saguaro, tumbleweed, rattlesnake), desert at night through night
  vision (green, grainy; only scopes with an illuminated reticle), snowfield (overcast, snow falling with the wind, a
  forest line far off, 44 firs placed at random from 70 m to 2 km, off a lane along the line of fire).
- Area 51: a dry lake bed under rugged brown ranges; an air base 6 km off (hangars, the tower, the runway along the
  horizon); a razor wire fence at 800 m (posts every 3 m, three wires, coiled wire on top, warning signs); three
  Humvee patrols on tracks at 260 m, 620 m and 1.45 km, now and then: each track's time runs in 80 s slots (the
  tracks' staggered), a third of them with a pass at a random time, either way at 8 to 14 m/s, from out of sight 70
  mrad one side to out of sight the other. The Humvee: an up-armored M1151 in desert tan from the side (4.9 m long,
  the roof at 1.83 m, 37 inch tires 3.3 m apart, the long hood, the raked windshield, two doors with small thick
  windows, the cargo deck, the gunner's shield and the .50's barrel, two whip antennas swaying), its wheels turning
  and dust churned up at them; behind it a puff off the rear wheels every 300 ms rising, spreading and drifting with
  the crosswind, a few clumps each, thinning as it ages, sand fresh, then the lake bed's pale gray, then the haze's,
  gone after 10 s; a UFO
  crossing the sky every 23 s, its lights blinking. The laser reads the Humvees and the fence.
- Depth on the snowfield: firs hazier with distance (dark green, grey-green past 300 m, blue-grey past 800 m); at
  over 8x a fir under half or over twice the target's range (out of the scope's focus) loses its detail. The laser
  reads the firs too (5.3): the nearest one the beam passes through.
- Mountains: two ranges of triangle-wave ridges, the near one shaded where its face turns from light from the left
  (looking up-left along the slope), the far one hazier.
- Chronograph: an optical chronograph at a chosen distance up to 20 m; its display reads the speed in fps.
- Wind flags: the NRA's range flag (rule 6.9.1: displayed at various distances between the firing line and the
  targets; tapered, 48 in at the hoist and 18 in at the fly, 12 ft long, red over yellow), at half that size on a
  3 m pole so the scope shows it whole, 2 m off the line of fire (one side, then the other). The menu's Wind flags row:
  none, halfway, a quarter out, three quarters out, all three, or one every 100 m. Each shows the wind in its own zone:
  up from hanging 4 degrees a mile an hour (the Marines' flag method, angle / 4 = mph; straight out from 22 mph),
  streaming downwind (side on in a crosswind, end on in a head or tail wind), its fly end fluttering faster the
  stronger; calm, it droops 15 degrees off the pole.
- Clouds: small and far, behind the ranges, drifting with the crosswind (a cloud 8 km off: about a milliradian a
  second in 5 m/s), each range its own sky: fair-weather cumulus on the alpine range (white, a gray base); high cirrus
  over the desert (thin bowed fibers, hooked at the end); a darker broken deck under the snowfield's overcast; stacked
  lenticular clouds over Area 51; thin banks at night that the stars go out behind. Spread along a quarter radian of
  sky, each in its own stretch of it, so most views have one.
