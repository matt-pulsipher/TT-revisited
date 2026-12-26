# Seated rider gaze point

This page covers the block `3BA280…3BAAE0` of the riding producer `3B0F80` in TT US 1.00. A
switch on the gesture word `J+0C` picks a look azimuth. The azimuth is scaled by the pitch, made
into a point 10 m ahead and 2 m down, turned by the roll and −10°, stored at `J+13C/140/144`, and
followed by the record words `R+C0/C4/C8` at 400/40. Offsets use `J = B+A10`, `R = J+310` and
`F = B+104`. The native code is [rider_gaze.h](../../src/tt/rider_gaze.h). The synthetic checks
are in [test_rider_gaze.cpp](../../tests/test_rider_gaze.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

## Boundaries

The block has one entry and one exit. `3BA280` is reached by falling through from `3BA27C` and by
seven branches from the preceding gesture switch (`3B9F04`, `3B9FE4`, `3BA04C`, `3BA0C8`,
`3BA12C`, `3BA1A0`, `3BA25C`). Every one of them has `addiu a2, sp, 8` in its delay slot. No
branch inside the range leaves it, apart from the jump table at `3BA2B8`, whose 15 targets are all
inside. The block falls through to `3BAAE4`, which tests `R+20` again.

The [rider.md](rider.md#producing-a-normal-seated-frame) row `3BA40C…3BB014` starts too late and
ends too late. `3BA40C` is the store of `J+264` inside gestures 0/1/5/7. The gaze arithmetic
needs everything from `3BA280`, including the timer at `3BA2C0…3BA40C`.

## Accessors and stack slots on entry

| Slot or register | Value | Set at |
|---|---|---|
| `s3` | `sp+C`, the handle `J+40` | `3B98D4` (`s0 = s7 = sp+C` at `3B97F0`) |
| `s6` | `sp+190` | `3B98F4` |
| `s7` | `J+0C` as it was at `3B9BF0`, before the gesture switch at `3B9F00` | `3B9BF0` |
| `a2` | `sp+8`, the handle `J` | each entry edge |
| `f29` | `frame+100 = 1/60` | `3B186C` |
| `sp+190 / 194 / 198` | `&R+20 / &R+24 / &R+28` | `3B1140…3B1170` (`3AC890`, `3AC8A0`, `3AC8B0`) |
| `sp+370 / 374 / 378` | `&J+13C / &J+140 / &J+144` | `3B16A4…3B16D8` (`3AD148/158/168`) |
| `sp+8D4 / 8E4 / 8F4` | `&J+254 / &J+258 / &J+25C` (velocities) | `3B9B70…3B9BC8` (`3AD5C8/5D8/5E8`) |
| `sp+8D8 / 8E8 / 8F8` | `&R+C0 / &R+C4 / &R+C8` (positions) | same (`3ACB10/20/30`) |
| `sp+8D0 / 8E0 / 8F0` | `+0`, the three accumulators | `f20 = 0` (`3B9B18`) stored at `3B9B8C…3B9BD0`. Nothing writes them again before `3BA834`. |
| `sp+30` | `frame+20`, the conjugate of the bike rotation | `3D7318`, see [rider-shift.md](rider-shift.md#accessors-and-stack-slots) |
| `sp+B0/B4/B8` | `frame+A0`, subtracted from points before `sp+30` turns them | `3D7318` |
| `sp+9A8` | `C`, the race context. `B_i = C+6920+4540·i` (`2F04D8`). | `3B1958` |

Accessors on the `J+40` handle: `3AD148/158/168 → J+13C/140/144`, `3AD178/188 → J+260/264`,
`3AD5C8/5D8/5E8 → J+254/258/25C`. On `J`: `3ACC70 → J+0C`, `3ACC90 → J+14`, `3ACCA0 → J+18`.
`4172F0` returns the option record `769600`. `4186E0`, `417D18`, `417D28` and `417D38` read its
`+324`, `+140`, `+144` and `+148`.

## Inputs

None of these is written inside the block.

| Native | Program | Producer |
|---|---|---|
| `gesture_seen` | `s7` | `J+0C` loaded at `3B9BF0` |
| `target_id` | `J+14` (word) | Compared with the byte `B_i+564` at `3BA680` |
| `side` | `J+18` (word) | Only 0 and 1 choose a direction |
| `steer` | `sp+85C` | `F+680` at `3B29A4` |
| `line_found` | `sp+A00 ≠ 0` | `2F54E8(F, sp+520)` at `3B2D10` |
| `line_point` | `sp+530/534/538` | `rotate(sp+30, sp+520… − sp+B0…)` at `3B2D24…3B2D78` (`3E6350`) |
| `line_azimuth` | `sp+9FC` | `4A5B78(x, −z)` of `line_point` at `3B2D8C`. It is 0 when there is no point (`3B2D20`). |
| `pitch` | `R+20` through `sp+190` | Earlier in this call |
| `roll` | `R+28` through `sp+198` | Earlier in this call |
| `position`, `to_bike` | `sp+B0…B8`, `sp+30` | The frame (`3D7318`) |
| `bikes` | `C+23968` slots, `B_i+564` byte, `B_i+8F4/8F8/8FC` | Gesture 6 only. The count is reloaded each pass, but nothing changes it. |
| `options` | `O+324` word, `O+140/144/148` floats | Captures hold 0, 5° (`3DB2B8C2`), 2.5° (`3D32B8C2`) and 2.0 |
| `step` | `f29` | `frame+100 = 3C888888` |

## State

| Native | Word | Role |
|---|---|---|
| `gesture` | `J+0C` | Read by the switch. Gestures 2, 10 and 11 set it to 1 (`3BA810`). |
| `settle` | `J+260` | Time the steering has stayed within `O+144`. It is cleared by a racing-line restart and by gestures 3, 4, 12, 13 and 14. |
| `last_line` | `J+264` | The racing-line azimuth of the last tick that had a point |
| `target` | `J+13C/140/144` | The gaze point in bike axes, rewritten every call |
| `velocity` | `J+254/258/25C` | Follower velocities |
| `point` | `R+C0/C4/C8` | The followed gaze point |

## Order of operations

1. `3BA280…3BA28C`: `sp+8C4 = 0` (the azimuth `a`), `f22 = 25°` (`3EDF66F1`).
2. `3BA290…3BA2B8`: jump through `5F8440` on `J+0C` when it is below 15 unsigned. Otherwise go to step 4.

   | `J+0C` | Target | Work |
   |---|---|---|
   | 0, 1, 5, 7 | `3BA2C0` | Steering or racing-line look (step 3) |
   | 2, 10, 11 | `3BA810` | `J+0C = 1`, `a = 0` |
   | 3, 12, 13 | `3BA528` | `J+260 = 0`. `J+18 = 0` gives +60° (`3F860A90`), 1 gives −60°, anything else leaves 0. |
   | 4, 14 | `3BA5A8` | `J+260 = 0`. ±90° (`3FC90FDA`) in the same way. |
   | 6 | `3BA628` | Look at another bike (step 3b) |
   | 8, 9, ≥ 15 | `3BA824`, `3BA828` | `a = 0` |

3. Gestures 0, 1, 5 and 7:
   - `3BA2C0…3BA2EC`: `s1 = (O+324 == 1)`, forced to 1 by `movz` when `J+0C == 0`. If `s1` is set, go to the loop.
   - `3BA2F4…3BA338`: if `|steer| < O+144`, `J+260 += dt`. Otherwise `J+260 = 0`.
   - `3BA33C…3BA348`: if `sp+A00 == 0`, set `s1 = 1` and go to the loop. `J+264` is kept.
   - `3BA350…3BA3C4`: let `t = O+140` and `a' = sp+9FC`. Restart when `|a'| < t`, or `t ≤ J+264 && a' ≤ −t`,
     or `J+264 ≤ −t && t ≤ a'`. A restart clears `J+260`. Otherwise (`3BA3D8…3BA3FC`) `s1 = 1` once `O+148 ≤ J+260`.
   - `3BA400…3BA40C`: `J+264 = a'`.
   - `3BA420…3BA51C`, the loop. `s0 = 0` at the top of each pass.
     - `s1 == 1` (`3BA4D4`): `a = min.s(max.s(steer, −f22), f22)`, then `a *= 0.1` (`3DCCCCCC`) when `J+0C == 0`.
     - `s1 == 0` (`3BA458`): if `sp+A00 == 0`, or `!(0 < |line_point|²)`, or `3AEEB8(line_point → sp+950)` refuses,
       set `s0 = s1 = 1` and pass again. Otherwise `a = 4A5B78(−sp+950, −sp+958)`, which is `atan2(−x, −z)`.
     - `s1 == 2` (`3BA4D0`): `f22 = 0`, then the `s1 == 1` code. Any other `s1` leaves the loop. `look_mode` only
       returns 0 or 1, so these arms cannot run. They are kept in `look_azimuth`.

   3b. Gesture 6, `3BA628…3BA808`: for each slot `i` below `C+23968` whose byte `B_i+564` equals `J+14`, stop at the first:
   - `l = rotate(sp+30, B_i+8F4… − sp+B0…)` through `3E6300 → 454070`. `m = (l.x² + l.y²) + l.z²`.
   - If `!(0.01 < m)` (`3C23D70A`), `a = 0` and stop.
   - Otherwise write `l` to `J+13C/140/144`, which step 8 overwrites. Then form `d = l · rsqrt(1, m)` and
     `a = signed_angle_about((0, 0, −1), d, (0, 1, 0))` through `3E7FC8` with constant vectors at `5853B0` and `585370`.
     The result is written to `sp+960`, not returned in `f0`. Then `a = min.s(max.s(a, −f22), f23)` with both at 25°.
   - No slot, or no match, leaves `a = 0`.
4. `3BA834…3BA86C`: if `J+0C ≠ s7`, clear the three accumulators and `J+254/258/25C`. `J+0C` is the
   current word, so gestures 2, 10 and 11 compare as 1.
5. `3BA870…3BA8B8`: `a *= 0.1` when `R+20 < −50°` (`BF5F66F1`). Otherwise `a *= 0.59999996` (`3F199999`).
6. `3BA8BC…3BA8F8`: `sp+950… = (sin a · −10, −2, cos a · −10)` with `4A5D18` and `4A5C50`.
7. `3BA8FC…3BA938`: `q = 4518E0(451AD8(−R+28), −10°)`. That is `turned_x(about_z(−R+28), BE32B8C1)`.
   Then `sp+980 = rotate(q, sp+950)` through `450CB8`.
8. `3BA93C…3BA990`: `sp+970 = sp+980`. `J+13C/140/144 = sp+970/974/978`.
9. `3BA994…3BAAE0`: for each axis, `acc = 0 + (J+13C − R+C0)·400` (`43C80000`). The three spring terms are
   formed first, then each axis does `acc −= v·40`, `v += acc·dt`, `x += v·dt`, `acc = 0`. This is the
   same follower as [rider-shift.md](rider-shift.md#order-of-operations).

### 3AEEB8, the front cone

`3AEEB8(in, out)` returns a word and writes `out` only when it returns 1.

```text
h = in.x² + in.z²;            if !(0 < h): return 0
(nx, nz) = (in.x, in.z) · rsqrt(1, h)
if nz < −0.5:                 out = in (whole quadword); return 1
if !(nz < 0.70710677):        return 0            (3F3504F3, within 45° of +Z)
e = nx > 0 ? 0.8660254 : −0.8660254               (3F5DB3D7 / BF5DB3D7)
φ = 3FC90FDA − asin(e·nx + nz·(−0.5))             (4EE530)
out = 3E9C18(φ or −φ, in)                          (+φ when nx > 0)
```

`3E9C18` uses the full angle with `4A6328`: `x' = x·c + z·s`, `y' = y`, `z' = (−x)·s + z·c`. The
turn keeps the length of `in` and moves the direction onto the 60° edge on its own side.

## Helpers

| TT | Native | Basis |
|---|---|---|
| `4A5B78` | `posture::atan2(y = f12, x = f13)` | [rider-shift.md](rider-shift.md#order-of-operations) |
| `4A5D18`, `4A5C50`, `4A6328` | `ee::sin`, `ee::cos`, `ee::sincos` | [physics.md](physics.md), [rider-clip.md](rider-clip.md), `rider_velocity.cpp` |
| `4EE530 → 4EFB20` | `posture::asin` | [rider-velocity.md](rider-velocity.md) |
| `3E6300`, `450CB8` | `posture::rotate` | `3E6300` packs `f12…f14` on its stack and calls `454070(out, a1, v)`. `450CB8` as in [rider-launch.md](rider-launch.md). |
| `3E7FC8` | `posture::signed_angle_about(a1, a2, a3)`, result at `*a0` | [rider-writeback.md](rider-writeback.md). Both projections are tested with `c.eq.s` against 0, as in the native code. |
| `451AD8` | `posture::about_z` | `(0, 0, s, c)` of `sincos(angle·½)` |
| `4518E0` | `posture::turned_x` | `(s·w + c·x, c·y − s·z, s·y + c·z, c·w − s·x)`, checked instruction by instruction |
| `3E9C18` | `turn_y` in `rider_gaze.cpp` | Decoded above |

## Exit

| Slot or register | Value after `3BAAE0` | Read later? |
|---|---|---|
| `sp+8C4`, `f9` | `a` after the pitch scale | No |
| `sp+950/954/958` | The unturned look vector | No |
| `sp+960…96C` | `q` | No |
| `sp+970…978`, `sp+980…98C` | The turned point | No |
| `sp+8D0/8E0/8F0` | `+0` | No |
| `f21` | `+0` (`3BA8D8`) | Yes, `3BAAEC`, `3BAB38` and `3BAB80` compare against it |
| `f20` | −10 | Redefined at `3BAB80` |
| `s4, s0, fp, s1` | `sp+950, sp+954, sp+958, sp+970` | No |
| `s2`, `s5`, `f23` | Gesture 6 only: `s3`, `0x580000`, 25° | No |
| `f22` | 25° (0 only on the unreachable `s1 == 2` arm) | No |

`s3`, `s6`, `s7` and `f29` are unchanged.

## Integration

[RiderPose](../../src/tt/rider_pose.cpp) supplies the [gesture](rider-gesture.md)
before and after the switch. The previous value determines whether to clear
the spring. `3D7554…3D7580` adds the motorcycle position to the rotated
local origin. For the primary rider this is `B+8F4`. `B+564` supplies the
entry identifier and `J+14` selects one of those identifiers in gesture 6.
`2F54E8` suppresses a line point for course type 2 or a negative `F+644`.
The 42 US courses use type 0.

## Limits

- The integrated runs do not cover every externally triggered gesture.
- `ee::max/min` follow the operand order of `max.s fd, fs, ft → max(fs, ft)`. With a zero limit,
  or with a zero `atan2` input, the sign of the zero follows `ee_float.h`.
- The EE product `1 × 3F199999` can lose its last bit, as `1 × 3D4CCCCC` does in [rider-shift.md](rider-shift.md#order-of-operations).
- The block reads `B_i` only through `bikes`. The caller must supply all `C+23968` slots in order,
  including the rider's own.
