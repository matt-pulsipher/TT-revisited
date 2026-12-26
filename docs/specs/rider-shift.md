# Seat shift and chest offsets

This page covers the block `3B4228…3B5008` of the riding producer `3B0F80` in TT US 1.00. It
writes the record words `R+CC/D0/D4` (pelvis offset in the solver frame), `R+D8` (chest lateral)
and `R+DC/E0` (chest Y/Z). Offsets use `J = B+A10` for the seat, `R = J+310` and `F = B+104`.
The native code is [rider_shift.h](../../src/tt/rider_shift.h). The synthetic checks are in
[test_rider_shift.cpp](../../tests/test_rider_shift.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

## Accessors and stack slots

`3B0F80` keeps four handles on its stack. Each accessor loads the handle and adds a constant.

| Handle | Value | Accessors used here |
|---|---|---|
| `sp+0` | `R` (`3AC3D8` at `3B0FF4`) | `3AC840` `+0C`, `3ACA30/40` `+88/8C`, `3ACB40…3ACB90` `+CC…E0` |
| `sp+8` | `J` (`3ACC30`) | `3ACC70` `+0C`, `3ACC80` `+10`, `3ACCF0` `+2C` |
| `s7 = sp+C` | `J+40` (`3ACD10`) | `3AD198/1A8/1B8/1C8` → `J+148/14C/150/154`, `3AD1F8…3AD248` → `J+160…174`, `3AD268/278` → `J+17C/180`, `3AD3A8/3B8` → `J+1CC/1D0`, `3AD658` → `J+298`, `3AD7C8…3AD7F8` → `J+270…27C` |
| `sp+10` | frame from `3D1290 → 3D7318` | `frame+10` bike rotation, `frame+20` its conjugate (`3D7400…3D7458`), `frame+100 = 1/60` |

`f29` holds `frame+100` (loaded at `3B186C`). The weight spring reads the same word directly
from `sp+110`. `f5 = 1` (`3B41DC`), `f24 = 1` (`3B4514`) and `f22 = ½` (`3B44FC`) are constants
inside the range. The range has a single entry and no exits.

## Inputs

None of these is written between `3B4228` and `3B5008`. Unless marked otherwise, each comes from this tick.

| Native | Program | Producer |
|---|---|---|
| `shift_source` | `F[808] = B+90C` | `2E55F0`, `clamp(½ − ½·F[678], 0, 1)` in this tick's physics |
| `mode_at_least_two` | `sp+9C8 = (sp+9A0 ≥ 2)` | `32F518` at `3B1824`, compared at `3B2618` |
| `seat_zero` | `sp+9B8 = (J+1D60 == 0)` | `3B1A18` |
| `weight_request` | `2FE558(B)` | `B+7A1` bit `08` → +1, else bit `10` → −1, else 0 |
| `hang_limit`, `vertical_scale` | `3825F8 / 382580(sp+410)` | Profile `10`/`1E` and `0C`/`1C` through `381890`, then × `3C23D70A`. `sp+410` is the profile copy from `382A88` at `3B19B0`. |
| `seat_z` | `sp+478` | Seat zero: `3405B8 + 382418` at `3B2AC4` (`seat_base().z` in [rider_velocity](rider-velocity.md)) |
| `grip_z[0/1]` | `sp+4A8 / sp+4B8` | The two grips that `3B0CB0` returns at `3B2988`. Only Z is read, and the sum is symmetric. |
| `reset` | `J+10` | Placement `3AF120` sets it. `3BB088…3BB0AC` clears it at the end of the call. |
| `acceleration` | `sp+3F0/3F4/3F8` | `3B18E0…3B1938`: `60 × ((B+668, B+670, −B+66C) − J+1B4/1B8/1BC)`. `J+1B4…1BC` are **previous tick** values. On a reset tick the vector is zero (`3B1870`). `3B3A34…3B3A7C` then adds `J+29C/2A0/2A4 × overshoot` as `J+298` runs out. |
| `impact` | `J+298` | Updated earlier in the same tick at `3B3974…3B3A20`. It is set from `|a|` above a threshold and decremented by 33.33 per tick. |
| `bike_rotation` | `frame+10 = 44EE18(B+68C, B+694, −B+690)` | `3D73E4`. The block uses its conjugate `frame+20`. |
| `tuck_requested` | `sp+9E0` | `3B26DC…3B26FC`: mode < 2, not detaching (`J+28C`), not in the `B+7A1` bit-0 low-speed latch, and `2FE528(B)` (`B+7A1` bit `02`) |
| `steep_previous_pitch` | `sp+9E8` | `3B2720…3B2744`: **previous tick** `R+20 < BF490FDA` (−45°). `R+20` is rewritten later, at `3B2F6C`. |
| `step` | `frame+100 = 3C888888` | `3D7318` |

## State and reset

| Native | Word | Role |
|---|---|---|
| `weight / weight_velocity` | `J+278 / J+27C` | Fore/aft weight shift, 400/40 |
| `lateral / lateral_velocity` | `J+148 / J+154` | Lateral seat offset, 400/40 |
| `vertical`, `fore_aft` | `J+14C`, `J+150` | Overwritten every tick |
| `bounce / bounce_velocity` | `J+160…168 / J+16C…174` | Impact bounce in world axes, k = 1 and d = 2 |
| `follow / follow_velocity` | `J+270 / J+274` | Delayed `R+CC`, 25/10 |
| `chest_y/z`, `chest_y/z_velocity` | `R+DC/E0`, `J+17C/180` | Chest springs, 400/40. The position is the record word itself. |

Placement (`3AF120`, `3B0604…3B07B8`, with `f20 = 0` from `3B0024` on both paths) zeroes all of
these, together with `R+CC/D0/D4`, `R+D8`, `J+158/15C/178` and `J+298/29C`. It then sets `J+10 = 1`.
On that first tick only the bounce spring is skipped. Every other spring integrates from zero
toward its goal, and nothing snaps. `SeatShift{}` is the placement state. Set `reset` for the
first call after it.

## Order of operations

The follower used four times is the following. `acc` starts at 0 in a stack slot.

```text
acc = 0 + (goal − x)·k ;  acc = acc − v·d ;  v = v + acc·dt ;  x = x + v·dt
```

1. `3B4228`: `u = (−F[808] + −F[808]) + 1`. In mode ≥ 2, `u *= 3D4CCCCC`. The EE product
   1 × `3D4CCCCC` is `3D4CCCCB`.
2. `3B424C…3B42D0`: stance flags `sp+A3C = J+2C ≥ 2 && 0.9 < R+0C` and
   `sp+A40 = J+C ∈ {4, 14}`. All three words come from the previous tick. `3B5E58…3B60E4` reads them (`stance_flags`).
3. `3B42D4…3B4394`: setup for later blocks only. Descriptors pair `(J+1CC, R+88)` and `(J+1D0, R+8C)`.
   The stack constants are (100, 100), (20, 20), (−0.1745, 0), zero, `A44 = A48 = 1` and `A4C = A50 = 4`.
   The boot and knee steps consume these rates separately.
4. `3B43B8…3B44B4`: if `seat_zero`, the goal is ±0.05 (`3D4CCCCC`) from `2FE558`, or 0. It is quartered
   in mode ≥ 2, and `J+278/27C` follow it at 400/40. Otherwise both words are set to 0.
5. `3B44B8…3B45B0`: `d = dead_band(u)`. Inside `[−0.05, 0.05]` it is 0, otherwise `u ∓ 0.05`.
   The goal is `min.s(hang, max.s(−hang, d·½))`, and `J+148/154` follow it at 400/40.
6. `3B45BC…3B45DC`: `J+14C = −((u·u)·vertical_scale)`.
7. `3B45E0…3B4640`: `reach = seat_z − (grip_z0 + grip_z1)·½`.
   `J+150 = (1 − cos(atan2(J+148, reach)))·reach + J+278`. Here `atan2` is `4A5B78` = `posture::atan2`
   (octant constants `3FC90FDA/40490FDA`, kernel `4A5A68` = GT3 `atanf`). `cos` is `4A5C50` = GT3 `cosf`.
8. `3B4644`: if `J+10 != 0`, go to step 11.
9. `3B46B0…3B4920`, the bounce spring:
   - `p = (¼a.x, ¼(−a.y), ¼a.z)`.
   - If `p.x² + p.z² < 30.864197` (`41F6E9DF`), zero x and z. Otherwise subtract `5.5555553 · p̂` from each, using `sqrt.s` (listed as `c1 0x44`) and then `1/n`.
   - If `|p.y| ≤ 19.6`, zero y. Otherwise move it 19.6 toward 0.
   - `acc = (0 + p) + (0 − x)`, then `acc −= v + v`, then integrate.
10. `3B491C…3B4C3C`: if `J+298 ≠ 0`, clamp each position to ±0.1 (`3DCCCCCC`) and keep the velocity.
    Otherwise, when `|x| > 0.025` and `x` is beyond ±0.1, set `x = ±0.1` and `v = 0`. The inner ±0.025
    arm at `3B4A68/4B28/4BE8` only runs when `|x| ≤ 0.025`, but then tests `x > 0.025` or `x < −0.025`, so it can never fire.
11. `3B4C40…3B4D18`: `b = rotate(frame+20, J+160…168)` through `3E6350 → 454070`. That is the same
    arithmetic as `posture::rotate`. Clamp x and z to ±0.05 and y to ±0.025, in `max.s` then `min.s` order.
12. `3B4D1C…3B4D84`: `R+CC = J+148 + b.x`, `R+D0 = J+14C + b.y`, `R+D4 = J+150 + b.z`.
13. `3B4D88…3B4E9C`: `J+270/274` follow `R+CC` at 25/10. Then, if `0.1 ≤ J+270 − R+CC`, set
    `J+270 = R+CC + 0.1`. Otherwise, if the difference `≤ −0.1`, set `J+270 = R+CC − 0.1`.
14. `3B4EA0…3B4ED0`: `R+D8 = J+270 − R+CC`.
15. `3B4ED4…3B5008`: `sp+A70 = |u|`. When `tuck_requested || steep_previous_pitch`, both goals are
    −0.0125 (`BC4CCCCC`). Otherwise the goals are `|u|·(−0.0125)` and 0. `R+DC` with `J+17C` and
    `R+E0` with `J+180` follow at 400/40.

The program's decimal constants are chopped: 0.1 is `3DCCCCCC`, 0.05 is `3D4CCCCC` and 0.025 is `3CCCCCCC`.
Host literals such as `-0.05f` land one ulp outside, which matters at the dead-band edges.

## Consumers

- `R+CC/D0/D4` is read in the same tick at `3B500C…3B5064`. There `sp+470… + R+CC…` goes to `450CB8`
  for the seat world point. It is read again at `3BB974…3BB9CC`. On the **next** tick `seated_motion`
  reads it at `3B2FAC` as `SeatedInput::seat_shift`, as described in [rider-velocity.md](rider-velocity.md).
- `J+270` is read at `3B7718` for the forward-pitch blend `w = saturate(|J[270]/profile[10]|)`.
- `u` stays in `f27` for later blocks. `3BAC34` saves it at `J+280`. `sp+A70` holds `|u|`.

## Integration

[RiderPose](../../src/tt/rider_pose.cpp) keeps `SeatShift` and `SeatImpact`
in the per-seat history. `SeatImpact::advance` supplies acceleration and
impact from the current and previous velocities. `J+2C` is the clutch
finger state, `J+C` is the gesture and `R+C` is the clutch movement.
Placement clears the springs. On the reset tick the bounce alone skips
its integration. The [velocity step](rider-velocity.md) has already read
the previous `R+CC` when the new shift is written.

## Limits

- `ee::max/min` keep the instruction operand order `max.s fd, fs, ft → max(fs, ft)`. Ties between
  `+0` and `−0` follow `ee_float.h`. Tie behavior has not been checked against hardware.
