# Seated rider wall clearance

This page covers two pieces of TT US 1.00. The first is `3BB810(J, B)`, which `32EF68` tail-jumps to
after the seated riding producer. The second is the reset-only block `3B36B4…3B38B4` of `3B0F80`, which
computes the three values `3BB810` reads. `3BB810` sweeps one wall-detector circle from the rider's
peg to the top of the torso. On a hit it starts the motorcycle's fall. It also removes the into-wall
part of the seated velocity `J+6C…74` and sets `J+1D34`.

The native code is [rider_clearance.h](../../src/tt/rider_clearance.h). The synthetic checks are in
[test_rider_clearance.cpp](../../tests/test_rider_clearance.cpp). Offsets use `J` (the `3BB810` `a0`,
`B+A10`), `R = J+310`, `B` (`a1`), `F = B+104` and `S` = the previous fitted skeleton (`sp+998` of `3B0F80`).

| TT | Online Beta | Native |
|---|---|---|
| `3B36B4…3B38B4` (in `3B0F80`) | in `24DBB0` | `reach`, `reach_input` |
| `3BB810` | `258410` | `clearance`, `leg` |
| `2E5740` | `204E78` (`jr ra; addiu v0,zero,1`) | `start_fall` |
| `338D18 / 338D78` | `269A58 / 269AB8` | `walls::Detector::clear / detect` ([rider-walls.md](rider-walls.md)) |
| `44EE18` | `58AFC0` | `posture::from_euler` ([rider-velocity.md](rider-velocity.md#helper-equivalence)) |
| `3E6350 → 454070` | | `posture::rotate` ([rider-joints.md](rider-joints.md)) |
| `4EE530 → 4EFB20`, `4A5B78` | | `posture::asin`, `posture::atan2(y = f12, x = f13)` |
| `3D9358` | | `Bone::len` (`lwc1 +40`) |

`258410` has the same instructions as `3BB810`, apart from call targets and the vtable addresses
`5D7008/5D6FD8/5ADAA0`. The two programs differ in `2E5740`. In Online it is a two-word stub, so a hit there
only clips the velocity and sets the flag. In TT the same hit also starts a fall.

## Scheduling and gates

`32EF68(J, B)` (360 bytes):

1. Looks up a record through `B+4` and the byte at `B+564` (`*(B+4)→+0→+60→+8`, the entry at `4·byte`).
   If its word `+4840` is nonzero, `s2 = 50DB48(…)`. If `s2` is zero, it returns without running either
   function.
2. Takes the `J+1D60 == 0` path (the seat-zero arm `32EFF8…32F068`). It calls `32F0D0(J, B, a2)`. When
   `2FED98(B) == 1`, that function tail-jumps to `3B0F80(J, B, a2)`.
3. Returns unless `2FED98(B) == 1` (`s3`, `32EFEC`). `2FED98` returns `2FEBC0(B+10 word) != 0`.
4. If `J+1D78 != 0` or `J+1D74 != 0`, it calls `345740(s2, 0)`.
5. `j 3BB810` with `a0 = J` and `a1 = B`.

The other seat arm (`32F070…32F0C8`) never reaches `3BB810`. So, on seat zero, `3BB810` runs once per
tick, after `3B0F80` and with the same `2FED98` gate. The [physics stage list](physics.md) puts `32EF68` after
the vehicle phases.

`3BB810` itself returns before doing any work when `J+1D68 != 0` (`3BB858`) or `J+1D60 != 0` (`3BB864`).
`clearance()` reports both cases as `ran == false`.

## Reset block 3B36B4…3B38B4 (`reach`)

`3B36B4` calls `3ACC80` on the `J` handle (`sp+8`), which gives `J+10`. If the word is zero, `3B36C4` branches to
`3B38B8`. This happens on the first tick after placement, directly after the
[knee opening](rider-opening.md) block (`3B31D4…3B36B4`). The registers have the same roles as in that block
(`s7 = J+40` handle).

### Inputs

| Native | Program | Source |
|---|---|---|
| `grip0` | `sp+4A0…4A8` | `grips::targets` index 0 ([rider-grips.md](rider-grips.md#outputs)) |
| `grip1` | `sp+4B0…4B8` | `grips::targets` index 1 |
| `seat` | `sp+470…478` | [`seat_base()`](rider-velocity.md#seat-base-3b2a403b2c3c) |
| `pelvis`, `lower_spine`, `middle_spine`, `scapula` | vf5 of `S+0/250/2A0/2F0` | nodes 0, 7, 8 and 9 |
| `upper_arm`, `forearm`, `hand` | vf5 of `S+360/400/590` | nodes 10, 11 and 17 (left arm) |

The node numbers come from the `3E4648` jump table at `5F8CA0`, which was read again for this page.
`reach_input()` takes them from `posture::Skeleton`.

### Order of operations

Every operation is a single EE instruction. Each product is `fs·ft`.

1. `3B36C8…3B370C`: `t = ((g0.x + g1.x)·0.5, (g0.y + g1.y)·0.5, g1.z < g0.z ? g0.z : g1.z)`. On a tie,
   the grip 1 word is kept.
2. `3B3710…3B3770`: `sp+580…588 = t − seat`, with components `dx`, `dy` and `dz`. `dx` is stored and not read again.
   `r = sqrt.s((dy·dy) + (dz·dz))` is computed at `3B3778`, in the delay slot of the first `3D9358`.
3. `3B3784 / 3B37AC`: `az = |dz| / r` and `ay = |dy| / r`.
4. `3B3774…3B37D0`: `torso = ((S0 + S250) + S2A0) + S2F0`. `3B37D4…3B3810`: `arm = (S360 + S400) + S590`.
5. `3B3800…3B3834`: `c = ((((r·r) + (torso·torso)) − (arm·arm))·0.5) / (r·torso)`. The products are computed
   in the order `r·r`, `torso·torso`, `r·torso` and `arm·arm`.
6. `3B3838…3B3854`: `s = sqrt.s(1 − c·c)` and `x = (az·c) − (ay·s)`.
7. `3B3858…3B387C`: `J+1E8 = (40490FDA·0.5) − (3FC90FDA − asin(x))`, through `3AD418`.
8. `3B3880…3B38B0`: `J+1EC = atan2(−dz, dy) − 40490FDA·3DE38E38` (π·1/9 = 20°), through `3AD428`.
9. `3B38B4`: `J+1F0 = torso`, through `3AD438`.

As a picture, `c` is the cosine of the angle at the seat between the torso and the seat → grip line, in
the y–z plane. The torso is the four spine bones and the arm is the left arm. `J+1E8` is then the torso
pitch that brings the shoulder within one arm's length of the grips. `J+1EC` is 20° less than the
direction of the line. This reading follows from the arithmetic and has not been checked visually.

`sqrt.s` takes the magnitude (`ee::sqrt`). When the arm cannot reach, `1 − c²` is negative and the program
still uses `sqrt(|1 − c²|)`. When `r = 0`, the divisions give ±max, as the EE divider does. `asin` of an
out-of-range argument is whatever `posture::asin` (`4EFB20`) returns.

### Other writers and readers

| Word | Placement (`3AF120`) | This block | Readers |
|---|---|---|---|
| `J+1E8` | `+0` (`3B0080`, `f20`) | `3B3848` | `3BBA54` only |
| `J+1EC` | `3FC90FDA` (`3B0090`) | `3B3878` | `3BBA68`, `3BBA80` only |
| `J+1F0` | `3F800000` (`3B00AC`, `f22`) | `3B38AC` | `3BB94C` only |

These are all the `jal` sites of `3AD418/428/438` in the program. No direct `J+1E8/1EC/1F0` access was
found in `3AF120…3C0000` outside those accessors. The placement values are used only if `3BB810` runs before
the reset block has run once. Both are gated by `2FED98`. `3B0F80`'s early exits before `3B36B4` were not
traced.

## 3BB810 (`clearance`)

### Inputs

| Native | Program |
|---|---|
| `mode`, `seat` | `J+1D68`, `J+1D60` |
| `bike_angles` | `(F+588, F+590, −F+58C)` = `(B+68C, B+694, −B+690)` (`f23`, `f24`, `f22`) |
| `bike_origin` | `B+8F4…8FC` (copied to `sp+410…418`) |
| `seat_shift` | `R+CC/D0/D4` (`3ACB40/50/60` on the `R` handle `sp+0`) |
| `gx`, `gy`, `gz` | `3404F8`, `340558` and `3405B8` on the geometry view `340408(sp+10, B)`. The `f12` argument (`+0`) is unused. |
| `fit` | `382418(sp+20)`, where `sp+20` is `382A88(sp+20, …+11D0)` |
| `peg_x[leg]`, `peg_y[leg]` | `340690` and `3406D0`, which read `D+CC/D0 + 12·(leg ^ 1)`. These are `BikeRig::pegs` words with the `3406D0` option `+0`. Unlike `peg_point()`, no lift is added. |
| `torso`, `pitch`, `limit` | `J+1F0`, `J+1E8` and `J+1EC` |
| `pitch_alt`, `lean_alt` | `J+230` and `J+24C` (`rider_lean` `Lean::pitch_alt/lean_alt`) |
| `hint` | `J+C4C` (detector `+3B4`). The course `+3B0` is `*(*(B+4) + 20A20)`. |
| `velocity` | `J+6C/70/74` (`3ACE08/18/28` on the `J+40` handle) |

### Order of operations

1. `3BB8E4…3BB944`: the detector lives at `sp+50`. Base vtable `5D7008`, then `338D18`. The derived vtable
   is `5D6FD8`, the course is at `+3B0` and the hint at `+3B4`. Only probe 0 is used, so the other stack words of
   the record do not matter.
2. `3BB948…3BB9F4`: seat point `sp+430 = (gx − R+CC, (R+D0 + gy) + 3D4CCCCC, (gz − R+D4) + fit)`.
   **x and z subtract the seat shift.** The producer's seat point in `3B0F80` adds it
   ([rider-velocity.md](rider-velocity.md#arithmetic-3b2d903b31d0)). The listing was read twice at
   `3BB984` and `3BB9E8`.
3. `3BB9E4`: `leg = (−B+690) < +0 ? 0 : 1`. A value of `−0` selects leg 1.
   `sp+440 = (340690(leg), 3406D0(leg), sp+438)`. The peg uses the seat point's z.
4. `sp+420 = (+0, J+1F0, +0)`.
5. `3BBA50…3BBA8C`: `sum = J+230 + J+1E8`, then `angle = J+1EC < sum ? J+1EC : sum`. On a tie the sum is used.
6. `3BBA90…3BBAF0`: `q1 = 44EE18(−angle, +0, −J+24C)` and `sp+420 = rotate(q1, sp+420)`.
7. `3BBAEC…3BBB54`: `q2 = 44EE18(B+68C, B+694, −B+690)`, then `rotate(q2, ·)` of `sp+420`, `sp+430` and
   `sp+440`, in that order.
8. `3BBB74…3BBC08`: `seat = sp+430 + origin`, `peg = sp+440 + origin` and `head = sp+420 + seat`, per
   component and in that order.
9. `3BBBE4…3BBC28`: `radius[0] = 3E4CCCCC`, `from[0] = (peg.x, peg.z)`, `to[0] = (head.x, head.z)`, and
   `338D78(sp+50, 1)`. That is one probe through the course query ([rider-walls.md](rider-walls.md#course-query-3adb98--34b6b8--385138)).
10. `3BBC2C`: no hit (`sp+234 == 0`) returns. Nothing in `J` or `B` is written.
11. On a hit, `2E5740(B)` (`3BBC64`). Its return value is ignored.
12. `3BBC6C…3BBCB0`: `v = J+6C…74`, `n = plane[0].normal` (`sp+270`, `n.y = +0`) and
    `dot = ((v.x·n.x) + (v.y·n.y)) + (v.z·n.z)`.
13. If `dot < +0`: `J+6C…74 = (v.x − n.x·dot, v.y − n.y·dot, v.z − n.z·dot)` (`3BBCC0…3BBD64`).
14. `3BBD70`: `J+1D34 = 1` on every hit, whether or not the velocity was clipped.

### 2E5740 (`start_fall`)

| Step | Instruction | Effect |
|---|---|---|
| 1 | `2E574C` | `2E72E0()` = word `582D1C`. Zero returns 0. This is the switch that also enables `2E57F0`'s fall check (`bike_body.cpp` `b.tuning.word(0x2d1c)`). |
| 2 | `2E5764` | `B+7A1 & 04` (`F+69D`) already set returns 0 |
| 3 | `2E5770` | signed byte `F+486 == 2` returns 0 |
| 4 | `2E5784…2E5790` | `B+7A1 |= 04`, `F+69E = (u16) 58333C` (72 ticks), return 1 |

Unlike `2E57F0`'s own trigger (`flags |= 0x24`), only mask `04` is set. `2E57F0` adds `20` on a later step when
`d < 0.15` ([physics.md](physics.md#fall-and-recovery)). `F+486 == 2` is the case in which `2E57F0` sets
`notify_player`, and here it blocks the fall.

## How the wall hit changes a fall

**`J+1D34` is the fall style.** The detached solver addresses its body
record at `D = J+C60`. The same word is `D+10D4`, read at `3B21D8`.
Searching only for the literal offset `1D34` misses this reader.

- **Descriptor and random sequence.** Placement (`3B0B64`) clears the word.
  A hit (`3BBD70`) sets it to 1, even if the bike's fall request is
  suppressed. A nonzero word skips the random choice among 2, 3 and 4.
  The next draw still supplies the delay. Style 1 skips the
  [limb limiter](rider-constraints.md) and fixes the head's travel direction
  to (0, −1, 0) in [writeback](rider-writeback.md).
- **Fall start (`2E5740`, TT only).** A hit sets mask `04` and the 72-tick `F+69E` timer. On the
  following steps, `2E5670` counts it down and `2E57F0` handles mask `20`. On the first positive `F+69E`
  tick the rider is [launched](rider-launch.md) ([fall.md](fall.md), step 2). So a seated torso
  sweep that reaches a wall crashes the motorcycle even if the motorcycle's own fall check would not.
- **Velocity clip.** `J+6C…74` is the seated velocity record ([rider-velocity.md](rider-velocity.md)). `3BB810` runs after
  the producer in the same tick, so the clipped value is what the next tick sees:
  - The launch block `3B1AF4` reads `J+6C` before the producer would run. On a launch tick the producer does not run,
    so a wall-triggered fall launches the rider with the clipped velocity.
  - `3B29B0` copies `J+6C` to `J+1A8` (`remember()`), and the producer then computes
    `J+84 = (J+6C − J+1A8)·60` from the clipped previous value.
  - `3D14B8`, called at `3B5F40` inside `3B0F80`, reads `J+6C` after that tick's producer has overwritten it, so it
    never sees the clip.

## Native scheduling and validation

[Session](../../src/tt/race_session.cpp) places each rider with the bike,
including on a timed rejoin. On each tick it calls
[RiderState](../../src/tt/rider_state.cpp) before judging the race.
Placement initializes the reach fields to `+0`, `3FC90FDA` and `1.0`.
The first riding tick solves reach from the previously fitted skeleton
and both grip positions. `3B2844` obtains a fresh triangle hint using
the current bike origin. The knee calculation still needs the previous
origin. The seated sweep follows the producer. Its fall request is
visible to the judge before the next tick launches the rider.
The game, replay, ghost, photo shutter and standalone reference test
use this same simulation path.

[ttfallcheck](../../tools/rider_step.cpp) checks the two endpoints,
radius, hint, hit word, post-call velocity, style and motorcycle flags
against the original `3BB810`. On hits it also checks collision time and
the four plane coefficients. `--wall 300` puts **only the two sweeps**
at the midpoint of a listed Fuji barrier for one call and supplies an
inward velocity on both sides. It restores the bike origin immediately.
No hit result, style, timer, launch or recovery is injected.

| Fuji input | Hits / clips | Riding / detached ticks | Recovery samples | Differences |
| --- | ---: | ---: | ---: | ---: |
| Original pre-fall state, `--through 300` | 0 / 0 | 228 / 72 | 12 | 0 |
| Same state, `--wall 300` | 1 / 1 | 229 / 71 | 16 | 0 in 113,613 comparisons |

A wall hit starts the timer **after** this tick's riding update. By the
first detached update one count has elapsed. The ordinary attitude
trigger precedes the rider update. This explains the one-tick difference.
The staged hit isolates the response. It does not measure how often
a rider contacts a wall in an unmodified race.
