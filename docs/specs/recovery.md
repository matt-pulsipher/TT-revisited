# Returning a fallen bike

When the recovery timer runs out, `2E5670` clears the fall masks and
calls `3050F0(B, keep=0)`. The [port](../../src/tt/bike_recovery.cpp)
is `tt::motion::relocate`. Offsets follow
[the live records](physics.md#3-live-records): `F=B+104`, `H=B+14`,
`P` the bike parameters, `T` the settings at `580000`, `C` the conductor.

## Order

| Step | Address | What changes |
|---|---|---|
| Line | `4389E0` | `H+1C` resolved through the fallback rows. The start signal's replacement line (6, or 1/2 from `3A4C20`) is not resolved here. |
| Return point | `437788` | Skipped, keeping `F+0/4/8` and heading `F+590`, when the line is −1 or `C+20A26` is 2. |
| Conductor | virtual `+30` | Only when the position comes from the line. Left to the caller. |
| Placement | `30A5D0` | Chassis, wheels, loads, road frame, station |
| Camera | `2E6FE0` | `V+0..2C`, `F+618/61C` |
| Motion | `30AA90` | Rates, forces, engine, pedals, flags. `F+69D=1`, `F+69E=0` |
| Rolling restart | `30AE38` | Only when `T+39CB` is nonzero (30 km/h on the US disc) |
| Collision | `2E72F0`, `425BB0` | Exports the pose and resets the body. Left to the caller. |
| History | `2E5058`, `2E51D0` | Interpolation record, then the display pose |
| Rider | `315990` | Left to the caller |

`keep=1` keeps the position but still takes the heading from the line.
The native code ignores the result of `437788`, so a line that has no
span at the station would place from unwritten stack values. The port
keeps the bike in place instead.

## Return point

`437788` wraps the station into the lap (with `C+20A26=1`, first raising
it to the last point less a lap), finds the first point at or past it,
and places the line there and 10 m on. Heading is
`atan2(x−x₁, y₁−y)`. The road search uses `34B3E0`, which always adds
2 m and ignores the hint. It starts from the line's height. After a
miss, it tries up to three more times, each from 1 m higher. With no
road the height is zero and the hint stays the point's segment halfword.
`CourseLines` does not keep that halfword, so the port reports −1.

## Placement

`30A5D0` queries the chassis from 2 m above the requested height. A
miss leaves the record's height and hint unwritten, so the hint is the
caller's. The port uses the requested height. Then it writes `F+0/4`,
zero pitch and roll, the heading, `F+8=road+P3C`, axes, and hubs.

For each wheel it queries from 2 m above the hub and writes the probe
record at `F+720+34h·i` exactly as `34B378` does. It does not correct
the normal, unlike the per-step `311A40`. On a miss it sets
`W+8C=road+W+14` and clears `W+89..8B`. Off-course materials come from
the table at `582D50` (2, 3, 4, 6). Material 12 is not included. The
pit bit `F+4D1&10` also requires conductor virtual `+198`.

On layout 1 the rest values are load `P[108C+4i]/1+P[358+74h·i]`,
travel `P[324+74h·i]`, rear steer `−0·P[1118]` only when `P+111C=1`,
camber `P[1028+4i]+P[1030+4i]·0` (front adds `0·P[1050]` when that is
nonzero), and `W+8=0`. Mode 2 at `767210+98` copies the steer to `W+1C`.

`302AA0` runs with snap. Roll comes from the road bank, `F+6A8=1`, and
pitch is the road pitch plus `atan2(P40−P44,P18)`. The chassis
settles to `F+38+P3C/F+2C`. The station is zero for course type 2,
otherwise conductor virtual `+110`.

## Camera and motion

The camera blends the last recorded and current angles by `F+470`. `V+18`
is the blended pitch less the blended road pitch. `V+2C` is the blended
roll times `T+2E58`.

`30AA90` keeps the driver record, wear, heat, tread, fuel, laps, and the
other timers. `F+546` becomes 12 for `F+486=1`, a set `F+487`, or `F+462`
0 or 2. Otherwise it is zero. Gear is 1 (`314618`). The feedback block is
`00 00 80 00`, and `F+6CC..6DF` is cleared.

## Rolling restart

The speed is `int_to_f(T+39CB)×0x3E8E38E3`, an EE product, capped at
`P+101C`. Velocity follows the forward axis. Gear comes from `3146C8`.
The engine speed is `v·P[2A8+4g]`. For kinds 1 and 7, `39F0B8` limits it
by `P+270`. It takes the ratio no lower than `P[280+4n]`. An exact
match still applies that floor. The engine speed is clamped to
`P+20E..20C`. A nonzero `P+23C` would also seed the forced-induction
fields through `2F3380`. No TT bike sets it, so the port rejects it.
A straight driver segment (`H+1E=0`) opens the throttle. Wheel rates use
`P[2D8+4·P243]` when `P+241` is set. Bit 0 of `F+69D` is cleared.
