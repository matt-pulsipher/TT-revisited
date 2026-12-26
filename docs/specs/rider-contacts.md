# Detached rider plane contacts

`335FC8` runs two groups of plane contact passes on the eleven segments
and the head sphere. See [falls](fall.md#substeps-and-contacts) and the
[joint pass](rider-joints.md). Detection is `333E88` (segment corners)
and `334158` (head). Response is `3343D8` (segment) and `3347E8` (head).
Their GT4 Online counterparts are `264BC8 / 264E98 / 265118 / 265528`.
Apart from call targets, the four bodies match instruction for
instruction. So do the helpers they call: `3C74B0 / 3C7448` (corner),
`3C71C0 / 3C7058` (local point velocity), `3C7208` (local point
acceleration), `3C5A78` (touching count), `3C76E0` (inverse tensor
pointer) and `3C53C0` (head center). Every call target maps to its
Online partner through the function map.
[`rider_contacts.cpp`](../../src/tt/rider_contacts.cpp) implements the
four passes and both call sequences.

Planes are the `0x20`-byte records `335FC8` builds: a unit normal at
`+0` and the offset `d` at `+10`. Signed distance is `dot(n,p)+d`. The
fourth integer argument of `333E88` and `334158` (1 for ground, 2 for wall)
is never read.

## Calls from 335FC8

The ground group runs inside each substep, after gravity and the first
resolve (`336430…336480`), and before `3375D8`:

1. `333E88(D, segment i, plane i, 1)` for i = 0…10. Results go to
   `sp+4D0[i]`.
2. `334158(D, D+1080, plane 2, 1)`. The head uses the shoulder's plane.
   The result goes to `sp+4FC`.
3. `3343D8(D, segment i, plane i, f12, f13)` for i = 0…10, with the
   settings at `+10/+14`.
4. `3347E8(D, D+1080, plane 2, f12, f13)`.

After integration, `335FC8` clears the segment flags with `3C5A40` and
`3C5AB0`. It also clears the head flags `+40/+44` (`336820/336824`).
The wall group runs after `334BD8/331240`. It uses `fp+220` planes
(12 entries) built by `338D78`. Enable words are at `fp+1E4`. For each
enabled segment, the wall group detects, responds with the settings
at `+18/+1C` and clears the flags. Then, if entry 11 is enabled, it
does the same for the head with plane 11 and clears the head flags.
`338D18` follows. Disabled entries leave `sp+4D0` unchanged.

## Segment detection, 333E88

For each corner `c` (`Body::corner`, bits 1/2/4 negate X/Y/Z), let
`p = rotate(q,c)+x`. The pass computes the depth `dot(n,p)+d`. Speed
is `|dot(rotate(q, v_local(c)), n)|`. Push is
`dot(rotate(q, a_local(c)), n)`. The local velocity and acceleration
are those of `Body::point_velocity` and `Body::point_acceleration`.

A corner qualifies when depth ≤ 0, push < 0 and `touching[c]` (`+130`)
is clear. A qualifying corner with speed < 1 sets `touching[c]` and
the result. Among the qualifying corners, the one with the smallest
depth is noted. On ties, the first one is kept. The bound starts at
`3C23D70A`, but the first candidate replaces it unconditionally. After
the loop, the noted corner sets `deepest` (`+110`) and the result.

## Head detection, 334158

The center is `rotate(q₂, D+1080)+x₂`, with radius `D+1090`. The test
point is `center − n·radius`. If its signed distance is greater than
`3A83126E` (0.001), the function returns 0. Otherwise it stores the
point at `D+10B0`. It turns `point − x₂` into the shoulder frame and
takes the world normal speed `s` there. If `|s| < 3DCCCCCC` (0.1), it
sets `+44` (resting). Otherwise, if `s < 0`, it sets `+40` (impact).
In both cases it returns 1. A separating head returns 0, although the
point is stored.

## Segment response, 3343D8

`D` is segment 0, the pelvis. At entry, the pass sets *share* when the
segment is not the pelvis and `3D9E0650 < dot(v,v)`. That constant is
(1/3.6)², or 1 km/h. The plane normal is turned into the segment frame.
`count` is the number of `touching` flags. Each support uses load
`mass · (1/count)`, multiplied in that order.

1. For each `deepest` corner, `3C6828` applies an impact at `c` with
   inverse mass `1/m` and the passed friction and restitution. With
   *share*, the world point `rotate(q,c)+x` is turned into the pelvis
   frame with the pelvis normal. The pelvis receives an impact with
   `1/m₀`.
2. For each `touching` corner, `3C62C0` applies support at `c` with
   load `m·(1/count)`, the friction and moment factor 1.

## Head response, 3347E8

The normal is turned into the shoulder frame. The contact `D+10B0` is
used in the shoulder frame and, for impacts, in the pelvis frame.

1. When resting, support is applied to segment 2 with load `m₂` and
   moment factor 1.
2. On impact, the shoulder receives an impact with `1/m₂`. The pelvis
   receives one with `1/m₀`, its own normal and the same world contact.
   The pelvis impact is not gated by speed.

## Boundary

The API takes planes, a friction and restitution pair, the persistent
`CornerFlags` of [`rider_joints.h`](../../src/tt/rider_joints.h) and a
`Head` record (offset from `32FD80`, radius). It does not query the road
or walls, build wall planes, choose between detector and fallback planes,
run `334BD8/331240/3375D8`, or clear flags after integration. Tests in
[`test_rider_contacts.cpp`](../../tests/test_rider_contacts.cpp) are
synthetic. They do not include a recorded comparison.
