<!-- SPDX-License-Identifier: MIT -->
<!-- Copyright (c) 2026 The Tramper Nav Basic Authors -->

# Ballistics

Tools > Ballistics works out where a bullet goes and how to dial or hold for it, and lets you practice in a
simulated riflescope. The full description is in [the spec](../spec/ballistics.md).

## The calculator

| Row | What it holds |
|---|---|
| Range | the target's distance, m |
| Rifle | the load (from the list, or your own BC, drag model, velocity in fps, weight), sight height, zero, powder temperature change, spin drift |
| Weather | temperature, pressure or altitude (the GPS's when it has a fix), humidity |
| Wind | up to three zones along the way, each a speed and the clock direction it comes from |
| Incline | up or down to the target |
| Scope | the scope and reticle, or your own: its unit and click |
| Dope | a chart from, every, to |
| Simulator | the range simulator |
| Coriolis, Bearing | for long shots |
| Mark target, Range from map | a target waypoint on the map; the range and bearing to it |

The main page shows the correction in your scope's unit and clicks, then the speed (fps) and energy (ft-lb) at the
target. To change a number, select it, type the digits, and press OK; Back cancels.

## The simulator

The view through the scope at the calculator's range, aimed at the target with the turrets dialed (from a 100 m zero
unless you set another).

| Key | Does |
|---|---|
| OK | fire |
| Up, Down, Left, Right | turn the elevation and windage turrets |
| 2 4 6 8, 5 | aim by hand, back on the target |
| 1, 3 | power down, up |
| 7 | target camera |
| 9 | repaint the steel, or a fresh target |
| 0 | turrets to zero |
| * | dial the solution; on a laser rangefinding scope, range what the crosshair is on |
| # | the menu: target, range, distance, turrets, hit flasher, chronograph, group, power, reticle |

The turrets show their turn as the real ones do: a flag window, a second row of numbers, a button that sinks, or a
colored band. A laser rangefinding scope reads whatever the beam meets first, so ranging the ground short of the
target gives the wrong hold; hold the lit point on the target (long 5 does it for you). A scope with a digital
elevation dial shows the distance it is dialed for.

Live targets turn in the menu: broadside, quartering, head on, going away. A hit shows a cutaway for 4 seconds: the
animal from that side with its organs, where the bullet went in, how far it went, and what the hit does:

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
