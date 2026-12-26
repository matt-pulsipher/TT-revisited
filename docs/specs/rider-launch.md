# Detached rider launch

This page covers what the US 1.00 program does to the detached rider's 11 bodies and head sphere,
starting at the fall decision in the producer `3B0F80` and ending at the input of `335FC8`.
It does not cover any substep, contact, write-back or recovery. Those are in [fall.md](fall.md).
Offsets use `J = B+A10` for the seat, `R = J+310`, `D = J+C60`, as in
[the race layout](physics.md#3-live-records). The native code is
[rider_launch.h](../../src/tt/rider_launch.h) and the checks are in
[test_rider_launch.cpp](../../tests/test_rider_launch.cpp).

## Order on the launch frame

| Step | TT | Online Beta | Native |
|---|---|---|---|
| Planar offset, spin and push; the `J+40` record is updated in place | `3B1AF4…3B213C` | `24E6E0…` | `launch_motion` |
| Segment and head constants | `3C4A80` | `25D5C0` | `construct` |
| Common launch velocity and spin, cleared state | `32FBB8` → `3C5900` | `2608F8` → `25E440` | `reset` |
| `D+10D4` and `D+10F0` draws | `3B21D8…3B2320` | same block | `launch` |
| Per-region velocity increments | `3C5478` | `25DFB8` | `add_launch` |
| Substep count `D+10DC` | `3B2578…3B25A4` | same block | `launch` |
| Pose and head import | `3C7818 → 32F830 → 32FCA8` | `260570 → 2609E8` | `import_pose` |

The Online Beta functions `32FD80/260AC0`, `3C49D0/2C5F20`, `3C5478`, `3C5900`, `32FBB8`,
`32FCA8`, `32FD20` and `32F830` have the same instruction words apart from call targets.
`3C4F40/25DA80` differs only in its jump-table address, and the table is the same.
In the producer block the Beta differs only in register allocation. It also uses
the detector tables `6B6D58/6B6D28` where TT uses `5D7008/5D6FD8`.

`3BBE08` calls `3C7818(ctx, skeleton, D)` on **every** detached frame, and then calls
`3C7848 → 335FC8`. This means that the 11 origins and rotations and the head offset are
re-imported from the linked skeleton before each integration. Only velocities, spins and
the other doll words persist in `D`. `import_pose` is therefore a per-frame input in its own right.

## Pose import (32FCA8)

`32FD20` uses `3C4F40` to map segment `i` to a bone, and `3E4710` to find the bone record. Then
`3C4858` sets `position = bone.pos + rotate(bone.q, offset)` and `rotation = bone.q`.
The table is `0, 8, 9, 10, 12, 11, 13, 1, 4, 2, 5`, which is the same as `fall::nodes`.
This is checked by a `static_assert`. No scale is applied. When the third argument is nonzero,
`32FD80` takes bone 14 (cranium) and computes the following:

```text
world      = rotate(cranium.q, D+10A0) + cranium.pos       (3C49D0)
D+1080     = rotate(conjugate(segment2.q), world − segment2.pos)
```

Only x, y and z are differenced. The w word of `D+1080` is the stack word left by `454070`.
That routine writes only three words, so this w has no meaning. `3C53C0` rebuilds the centre as
`rotate(segment2.q, D+1080) + segment2.pos` with radius `D+1090`. The rotate routines
`454070`, `450CB8` and `3E6350` have the same operation order as `posture::rotate`.

## Constants (3C4A80, 32FBB8)

| Word | Value |
|---|---|
| `D+1090` head radius | `3DA3D70A` (0.08) |
| `D+10A0…10A8` head displacement in the cranium frame | `0, 3D999999, 0` |
| `D+10C0/10C4` | 0, written by both functions |
| segment `+90/+D0` | the launch velocity and spin, the same for all 11 segments |
| segment `+A0/+70/+B0/+E0` | 0 |
| segment `+110…+14C` | 0 (`3C5A40`, `3C5AB0`) |
| segment `+170 / +174` | −1 / 0 |
| `D+10D8` | −1 |
| `D+10E0, 10E4, 10E8, 10FC` | 0 |
| `D+10EC` | `BF800000` (−1.0) |

`3C4A80` does not write `D+10D4` or `D+1080`. `Body::segment` already reproduces the segment
parameters of `3C4A80`, as verified by `tools/tt_doll.cpp`. `Body` has no fields for the flags
or the `+170/+174` words, so `LaunchState` holds them.

## Inputs and provenance

The program reads every field of `LaunchInput`. None of them is inferred.

| Field | Source |
|---|---|
| `velocity` | `J+6C/70/74`, that is, words `+2C…+34` of the `J+40` record, read by `3ACE08/18/28`. [`3B2D90…3B31D0`](rider-velocity.md) maintains them. `3D14B8` reads them for the foot stride. `3AF120` zeroes them. |
| `spin` | `J+78/7C/80`, words `+38…+40`, read by `3ACE38/48/58` |
| `origin` | `R+14/18/1C` (`3AC860/870/880`). Only x and z are read. |
| `angles` | `R+20/24/28` (`3AC890/8A0/8B0`). Converted by `452918`, which is `from_euler`. |
| `bike_angles` | `(B+68C, B+694, −B+690)`. `3D7318` converts them with `44EE18` (`from_euler`) into `frame+10 = sp+20`. |
| `speed` | `frame+10C = sp+9A4`, which is `B+6E4`, negated when `dot(frame+30, frame+B0) < 0` |
| `gain` | `417EA8(4172F0())`, the option word at `+200`. It is read three times. |
| `seat_zero` | `sp+9B8 = (J+1D60 == 0)` |
| `field_count` | `sp+99C = *(*(B+4) + 23968)` |
| `base_seat_flag` | word `+3B28` of `32ECA0(J,B)` |
| `descriptor` | the value retained at `D+10D4` |
| `seed` | `sp+400` at `3B21E0`. It is loaded from `J+1C` (`3ACCB0`) and advanced once at `3B1A1C` on seat zero. |

The wall query is external. It is made only when the record is rolled beyond 60°,
its pitch is within ±30° and the rider is not already marked as thrown. The caller builds
a `GTWallDetector` (`338D18`) on `J+C4C` and the course pointer `sp+9AC`, then stores
`0.5` at detector `+180`, `from` at `+0/+4` and `to` at `+C0/+C4`, and calls `338D78`.
A nonzero word at detector `+1E4` counts as a hit. The native code calls the
`WallQuery`. With no callback it throws instead of guessing.

## Launch motion (3B1AF4…3B213C, 3B2324…3B256C)

Constants: `k10 = 4031C71C`, `k5 = 3FB1C71C`, and `ε = 3A83126E` (0.001).

1. Compute `n = rotate(from_euler(bike_angles), (0,1,0))` and set `n.y = 0`. Set `thrown` when
   `R+20 < BF860A90` (−60°). Set `rolled` when `|R+28| > 3F860A90`.
2. If `ε ≤ (n.x²+0)+n.z²`, normalize n with `rsqrt`. Otherwise the offset `d` is zero. Then:
   - If `(vz²+0)+vx² < ε`, set `d = n·k10`.
   - Otherwise normalize `w = (vz, 0, vx)`. With `n.x·w.z + n.z·w.x < 0.75`, `d = n·k10`.
     Otherwise set `thrown`, negate `w.x` when `R+28 < 0` or else negate `w.z`, and set `d = w·k5`.
3. Let `q = from_euler(R+20, R+24, R+28)`.
   - If thrown, the spin record becomes `rotate(q, (C116CBE3, 0, 0))`.
   - If not thrown, limit the spin length to `40A78D35` when its square exceeds `41DB5312`.
     If the record is `rolled` and `|R+20| < 3F060A90`, run the wall query with
     `to = from + rotate(q, (0, 8, 0)).xz`. Then compute
     `s = min(max(3DB851EB·speed + 3E7FFFFE, 0.5), 1)`. The local push is
     `(0, 0, s·40855555)` for other seats, `(0, 0, s·3E555555)` on a hit, and otherwise
     `(0, s·3F31C71C, s·3FB1C71C)`. Add `rotate(q, push)·gain` to the velocity record.
4. Write the records back to `J+6C…74` and `J+78…80`. Give `32FBB8` `velocity = record + d`
   and the spin record.
5. If thrown, take `b = rotate(q,(0,1,0))` and set `b.y = 0`. If `(b.x²+0)+b.z² > ε`, compute
   `a = normalize(b)·k10`. Then `3C5478` adds `a` to segments 0 and 7–10, `a·0.5` to segment 1,
   and `a·3D4CCCCC` to segments 2–6.

## Draws and substeps

Each draw sets `x = x·0900D309 + 1` (mod 2³²) and converts the unsigned word with `cvt.s.w`.
Words of 2³¹ and above are halved with their low bit kept, then doubled. The result is
multiplied by `2F800000`. If `D+10D4` is zero, the value `1·u + 0` chooses 2 below `3E999999`,
3 below `3F199999`, and 4 otherwise. The second draw always runs and sets `D+10F0 = 0.25·u + 0.5`.
`D+10DC` is 3 when `field_count < 3` and the base seat flag is clear. Otherwise it is 2.

## Caller responsibilities

The native functions do not perform these writes and checks:

- The detachment gate (`J+28C`, `3B1AD0`). The writes `J+28C = frame+100` (1/60) and `J+268 = 0` at `3B1AF4`.
- `3E3A60(J+590, skeleton)`. The seated path writes `sp+400` to `J+1C` at `3BAC18`. Separation skips that store. `J+1D68 = 2` at `3B27A8`.
- Storing `record_velocity/record_spin` into the `J+40` record.
- Which skeleton `3BBE08` passes to `3C7818`. [fall.md](fall.md) step 4 describes it.

## Validation

The [continuous Fuji check](fall.md#continuous-native-fall) follows
`3B1AF4` through `3BBE08` on the same tick. Native velocity, spin,
direction, random draws and segment initialization carry through the
remaining fall. The harness supplies the previous fitted skeleton.
Separate synthetic tests exercise unusual inputs. The Fuji sequence
alone cannot establish coverage of every launch direction or boost.
`D+10D4` retains the limb style, `10EC` the first contact time and
`10F0` the settling delay. `10C0/10C4` mark impact and resting head
contact. See [constraints](rider-constraints.md) and [contacts](rider-contacts.md).
