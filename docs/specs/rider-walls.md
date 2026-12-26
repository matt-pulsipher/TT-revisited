# Detached rider wall detector

The detached rider finds walls with a `GTWallDetector` (RTTI
`DynamDoll::WallDetector`, vtable `5D6FD8`, one virtual `3ADB98`).
It sweeps up to twelve circles across the ground plane against the
course's wall edges. For each circle it keeps the earliest hit: a time
along the sweep and a vertical plane. The [wall contact passes](rider-contacts.md#calls-from-335fc8)
use those planes and hit flags.
[`rider_walls.cpp`](../../src/tt/rider_walls.cpp) implements the
detector. [`test_rider_walls.cpp`](../../tests/test_rider_walls.cpp)
checks it on synthetic geometry.

| TT | Online | Role |
|---|---|---|
| `338D18` | `269A58` | `clear`: zero time and hit of all twelve probes |
| `338D48` | (inside `269A58`) | `advance`: copy every end point to its start |
| `338D78` | `269AB8` | `detect`: store the count, build the box, call the virtual |
| `3ADB98` | `24A7C8` | `GTWallDetector::vf1`: `34B6B8(course, 3ADB50, this, hint, box)` |
| `34B6B8 → 385138` | `277460 → 294D48` | Course query: the walls listed at a road triangle, clipped to the box |
| `3ADB50` | `24A780` | Callback: a wall vertex and the next vertex of its chain |
| `3ADBC8` | `24A7F8` | One edge against probes `0…count−1` |
| `3ADCA8` | `24A8D8` | One edge against one probe |
| `3AD950` | `24A580` | Intersection of two lines in (x, z) |

`delta` reports no difference in any of these bodies apart from
relocated call targets and addresses. `338D48` sits inside the
`338D18` range of the function table. No direct call to it was found
in TT. It is transcribed as written.

## Record

| Offset | Field | Notes |
|---|---|---|
| `+0` | `from[12]` | 16 bytes apart. Only x (`+0`) and z (`+4`) are read. |
| `+C0` | `to[12]` | As above |
| `+180` | `radius[12]` | |
| `+1B0` | `count` | Written by `338D78` |
| `+1B4` | `time[12]` | Sweep fraction of the kept hit |
| `+1E4` | `hit[12]` | `enabled` of the wall passes |
| `+220` | `plane[12]` | `0x20` apart. Normal at `+0`, `d` at `+10`. |
| `+3A0` | vtable | `5D7008`, then `5D6FD8` |
| `+3B0` | course | Passed to `34B6B8` |
| `+3B4` | hint | `(cluster << 16) \| triangle`, or negative |

The constructor `55F3D8` sets the base vtable, calls `338D18`, then
stores the derived vtable, the hint and the course. The launch code
does the same inline at `3B1F5C…3B1F98` with `J+C4C` as the hint.

## 338D18 and 338D48

`338D18` zeroes words `+1B4` and `+1E4` of all twelve probes. It does
not touch points, radii, the count or planes. `338D78` does not clear
anything, so hits from several `338D78` calls accumulate until
`338D18`. `335FC8` calls `338D18` at `336A1C`, after its wall passes.

`338D48` copies the twelve quadwords at `+C0` to `+0`.

## 338D78

1. Store `n` at `+1B0`.
2. Seed the minimum and maximum of x and z from `from[0]`. This
   happens even when `n` is 0. Take `from[1…n−1]`, then
   `to[0…n−1]`. A value below the minimum replaces the minimum and is
   not compared with the maximum.
3. Let `R` be the largest of 0 and `radius[0…n−1]`.
4. Call the virtual with `x0 = minx − R`, `z0 = minz − R`,
   `x1 = maxx + R` and `z1 = maxz + R`.

## Course query, 3ADB98 → 34B6B8 → 385138

`3ADB98` passes the course `+3B0`, the callback `3ADB50`, the detector
and the hint `+3B4`.

`34B6B8` handles a negative hint first. It calls the runway query
`384380` at `((x0+x1)·0.5, 10000, (z0+z1)·0.5)`. On a miss it
returns without calling the callback. Otherwise it builds the hint from
the answer's triangle `+30` (low half) and cluster `+32` (high half).
The detector's `+3B4` is not updated.

`385138` returns when the high half is negative. Otherwise it reads the
triangle's word `+8` from road `+78`, a record every 12 bytes. The low 24
bits give the start of its list in the `s16` wall-index table at road
`+8C`. The high 8 bits give the length. Each entry indexes the wall
points at road `+84`, 16 bytes apart. A point and its successor each
get an outcode: bit 1 for `x < x0`, bit 2 for `x1 < x`, bit 4 for
`z < z0` and bit 8 for `z1 < z`. The callback runs unless the first
code is nonzero and the two codes share a bit. The list order is kept.

`3ADB50` finds the successor at `p+10`, or at `p+10+16·link` when the
link halfword `+C` is negative (a chain's last point). It then calls
`3ADBC8` with `a = (p.x, p.z)` (`+0`, `+8`) and `b = (q.x, q.z)`.

### GT4R counterpart

GT4R's `gt4r::sim::collide::Walls::each` implements GT4 retail
`0x395A38 / 0x3E6A58`, the counterpart of `34B6B8 / 385138`. It has
the same query point and height `461C4000`, the same hint halves, the
same tables (`Runway::wall_vertices`, `wall_indices` and
`Triangle::flags`), the same outcode rejection and the same order.
It also skips out-of-range triangle and wall indices, which the
original does not check. `runway_edges` wraps it and pairs each
listed point with `points()[next(i)]`, the `3ADB50` rule.

The ordering is exact under two conditions that this work did not test:

- TT's loaded road uses the parsed RNW4 tables. The road offsets
  `+78/+84/+8C` match the header offsets `Runway::parse` reads.
- For a negative hint, GT4R's `RoadGround::query` returns TT's
  `384380` triangle and cluster. The [road comparison](../ENGINE_CHANGES.md)
  reports agreement on hit decisions and shared fields. This document
  does not repeat that comparison for this query.

A caller can supply any `EdgeQuery`. Another order can change only
which of two exactly equal times is kept, and therefore which plane is
kept. A different edge set changes the hits.

## 3ADBC8

For `i = 0…count−1`, call `3ADCA8(detector, i, from[i], to[i], a, b,
radius[i])`. It rereads `+1B0` each round.

## 3AD950

For lines `p→q` and `a→b`, let `w = p−a`, `e = b−a` and `d = q−p`.
`den = e.z·d.x − e.x·d.z`. If `den == 0`, it returns 0 and leaves the
output alone. Otherwise it writes `t = (w.z·e.x − w.x·e.z)/den` at
`+0` (along `p→q`) and `u = (w.z·d.x − w.x·d.z)/den` at `+4` (along
`a→b`), then returns 1. Each difference is between two rounded
products.

## 3ADCA8

The sweep runs from `s` to `e`, with radius `r` and edge `a→b`.

1. Let `E = b−a` and `D = e−s`. Return when
   `0 < E.z·D.x − E.x·D.z`. Walls are one-sided.
2. `3AD950(s, e, a, b)`. Return when the lines are parallel.
3. The segments cross when `0 ≤ t ≤ 1` and `0 ≤ u ≤ 1`.
4. If they do not cross, compute the squared distances from `a` and
   from `b` to segment `s→e`. Compute both before comparing either.
   It is a hit if either is at most `r·r`. If not, test `s` and `e`
   against segment `a→b` the same way. For a point `P` and segment
   `O→Q`, `k = ((Q−O)·(P−O)) / |Q−O|²`. Below 0 the distance is to
   `O`. Above 1 it is to `Q`. Otherwise it is to `O + (Q−O)·k`. Every
   sum has two terms.
5. Return when there is no hit.
6. `k = rsqrt(1, E.x² + E.z²)`. Let `n = (−(E.z·k), E.x·k)`. Negate both
   components when `0 < D.x·n.x + D.z·n.z`.
7. Move the edge by `n·r` and intersect it with `s→e`. Return when the
   lines are parallel. The fraction `t'` is not clamped.
8. Store when `hit[i]` is clear or `t' < time[i]`. Equal times keep
   the earlier edge. Set `hit[i] = 1`, `time[i] = t'`, the normal to
   `(n.x, +0, n.z)` with a stale stack word at `+C`, and
   `d = −((a.x·n.x + 0·0) + a.z·n.z)`. The plane goes through the
   unmoved wall, and its normal faces against the sweep direction.

## Callers

`338D78` is called from `335FC8` (`336948`, `336B30`, `336DAC`,
`337374`). It is also called from the launch code in `3B0F80`
(`3B1FEC`, one probe with radius 0.5; see
[the launch](rider-launch.md#inputs-and-provenance)), from `3BB810`
(`3BBC24`) and through `55F438`. `338D18` is called from `335FC8`
(`336A1C`, `336F58`), `3B0F80`, `3BB810`, `3BBE08` (`3BC354`) and
`55F3D8`. This work did not read the callers apart from the
constructor and the launch setup.

## Boundary

The API takes the detector record, which the caller fills with points,
radii and the hint. It also takes an `EdgeQuery` or a span of edges.
It does not choose probe points, run substeps, call `338D18` between
frames or feed `wall_contacts`.

The `+C` word of each stored normal is not represented. The course
pointer and the vtable are not represented.

## Tests and verification

The tests are synthetic and hand-derived on axis-aligned walls. They
cover the following:

- `3AD950` fractions and the parallel case.
- The three distance cases.
- The crossing hit, with exact time, normal and `d`, including a `−0`
  component.
- One-sided and parallel rejection.
- A hit only through the sweep's end, and a miss just outside `r`.
- A hit only through the wall's end, with an unclamped time.
- Earliest-time selection in both orders, and ties keeping the first
  edge.
- The `338D78` box and count, inactive probes, `338D18` and `338D48`.
- `runway_edges` on a hand-built road: list order, the closing link,
  outcode rejection, a second triangle's list and a negative hint
  with no road.

Control flow was checked against a symbolic trace of `3ADCA8`, with
6,094 paths. The trace confirms these points:

- An end-point hit skips the second distance stage.
- No path that misses all four distance checks stores anything.
- Every store follows the `+1E4` test.
- A rejected side never stores.

No recorded TT frames were compared. The negative-hint road lookup was
tested only for a miss.
