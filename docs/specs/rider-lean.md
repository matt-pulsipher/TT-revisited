# Torso lean, pitch and head level

This page covers the block `3B953C…3B9B50` of the riding producer `3B0F80` in TT US 1.00. It
finishes the lean and twist springs, runs the head-level spring and the forward-pitch springs,
adds the pitch and roll transients, and writes the record angles `R+A4` (lean), `R+A8` (pitch),
`R+AC` (twist) and `R+BC` (head level). Offsets use `J = B+A10` for the seat and `R = J+310`.
The native code is [rider_lean.h](../../src/tt/rider_lean.h). The synthetic checks are in
[test_rider_lean.cpp](../../tests/test_rider_lean.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

## Boundaries

[rider.md](rider.md#producing-a-normal-seated-frame) lists the range as `3B9534…3B9B50`. The first two
instructions belong to the head-pitch spring before it (`R+A0` follows `J+1F8` at 16/8 with velocity `J+1F4`):

- `3B9534` stores that spring's position `R+A0`.
- `3B9538` clears its accumulator `sp+730`.
- On the `J+10 != 0` path, `3B9490…3B94B8` copies `J+1F8` into `R+A0` and branches to `3B953C`.

`3B953C` is therefore the join point and the first instruction ported here. The block has no other
entry, and no branch leaves it before the end. It ends at `3B9B50`, the delay slot of `jal 4172F0`,
which stores `R+A4`.

## Accessors and stack slots on entry

`3B0F80` keeps handles on its stack. Each accessor loads a handle and adds a constant.

| Handle | Value | Accessors used here |
|---|---|---|
| `sp+0` | `R` | `3ACAA0` `+A4`, `3ACAB0` `+A8`, `3ACB00` `+BC` |
| `s7 = sp+C`, later copied to `s3` and `s0` | `J+40` | `3AD2A8` → `J+18C`, `3AD2E8` → `J+19C`, `3AD308` → `J+1A4`, `3AD4D8` → `J+218`, `3AD4F8` → `J+220`, `3AD508` → `J+224`, `3AD558` → `J+238`, `3AD568` → `J+23C`, `3AD588` → `J+244` |
| `sp+990` | `J` (the first argument) | `J+1D68`, read directly at `3B9AA8` |
| `s1` | `sp+410`, the profile copy (`3B74E4`) | `382448` reads `lb +04`, `lbu +17` |
| `s2 = s6 = sp+190` | three pointers (`3B1140…3B1170`) | `sp+190` → `R+20`, `sp+194` → `R+24`, `sp+198` → `R+28` |
| `f29` | `frame+100 = 3C888888` (`3B186C`) | the step |

Spring descriptors are built at `3B3E9C…3B4008`. Each one is an accumulator at `+0`, a velocity
pointer at `+4` and a position pointer at `+8`. All accumulators start as `f25 = 0`. Within this
function, `f31` is set to 0 at `3B3C00`, copied to `f25` at `3B3C24`, and not written again before
`3B4008`. No branch enters `3B3C04…3B4008` from outside.

| Slot | Velocity | Position | Accumulator on entry |
|---|---|---|---|
| `sp+6D0` | `J+21C` | `J+218` | 0 |
| `sp+6E0` | `J+228` | `J+224` | 0 |
| `sp+6F0` | `J+234` | `J+230` | 0 |
| `sp+700` | `J+240` | `J+23C` | `0 + (sp+8C4 − J+23C)·400`, from `3B7668…3B7698` |
| `sp+710` | `J+248` | `J+244` | 0 |
| `sp+720` | `J+250` | `J+24C` | `0 + (sp+8C4 − J+24C)·400`, from `3B7684…3B76B4` |
| `sp+780` | `J+1FC` | `R+AC` | `0 + (f4 − R+AC)·400`, from `3B76B8…3B76D0` |

No branch skips `3B7668…3B76D0` on the way to `3B953C`. The positions `J+23C`, `J+24C` and
`R+AC`, and their velocities, are not written between `3B76D0` and `3B953C`. Their accessors are
called only in placement, in `3B3EF0…3B3FF0` and in this block, and the descriptor pointers are read
only at `3B7668…3B76D0` and here. So `drive_400(goal, x)` evaluated on the entry state gives the
same accumulator value.

`sp+A28`/`sp+A2C` are 25/10 from `3B3DAC/3B3DD8`. On the `3B7988` path with `sp+9D4 ≠ 0`,
`3B79CC/3B79D0` overwrite them with 400/20.

## Inputs

None of these is written between `3B953C` and `3B9B50`.

| Native | Program | Producer |
|---|---|---|
| `lean_drive`, `lean_alt_drive`, `twist_drive` | `sp+700`, `sp+720`, `sp+780` | See the table above. `sp+8C4` is the lean goal. `f4` is set at `3B7604…3B7664`. |
| `head_level_scale` | `382448(sp+410)` | Profile `04` through `381890` with exponent byte `17`, then × `3C23D70A`. Called at `3B9620`. |
| `pitch_angle`, `roll_angle` | `R+20`, `R+28` | This tick's bike angles, written at `3B2F6C` |
| `previous_pitch`, `previous_roll` | `J+19C`, `J+1A4` | `3B29E0…3B2A0C` copies `R+20/24/28` to `J+19C/1A0/1A4` before `3B2F6C` |
| `pitch_goal`, `pitch_alt_goal` | `J+220`, `J+238` | `3B7718…3B79FC` |
| `stiffness`, `damping` | `sp+A28`, `sp+A2C` | 25/10, or 400/20 (see above) |
| `near_bank_limit` | `sp+9D4` | Set to 1 at `3B2604` and cleared at `3B2668` unless `2E57A8(B) < 3E32B8C1` (10°). This is the same test as `FootReturn::steep`. |
| `mode` | `J+1D68` | Within `3B0F80` it is last written at `3B27B8` |
| `step` | `f29` | `1/60` |

## State and reset

| Native | Words | Role |
|---|---|---|
| `lean / lean_velocity` | `J+23C / J+240` | Lean before the roll transient |
| `lean_alt / lean_alt_velocity` | `J+24C / J+250` | Same goal as lean. It is also read at `3BBAAC`, outside `3B0F80`. |
| `twist / twist_velocity` | `R+AC / J+1FC` | The position is the record word |
| `head_level / head_level_velocity` | `R+BC / J+18C` | The position is the record word |
| `pitch / pitch_velocity` | `J+218 / J+21C` | Forward pitch before the transient |
| `pitch_transient`, velocity | `J+224 / J+228` | |
| `roll_transient`, velocity | `J+244 / J+248` | |
| `pitch_alt / pitch_alt_velocity` | `J+230 / J+234` | Follows `J+238`. It is also read at `3BBA48`. |

Placement writes `382538(sp+3C0)` to `J+218` (`3B087C…3B088C`) and to `J+230` (`3B08D4…3B08E4`).
That value is profile half-word `0A` with exponent byte `1B` through `381890`, then `/ 180 · 40490FDA` (degrees to radians). Placement zeroes the
other words in `3B0440…3B094C`, using `f20 = 0`. `TorsoLean{}` sets every word to zero, so a caller
that places a rider must set `pitch` and `pitch_alt` itself. This block has no `J+10` branch: every
spring runs on the first tick.

## Order of operations

The tail shared by every spring is `acc = acc − v·d`, then `v = v + acc·dt`, then `x = x + v·dt`. Stiffness
terms are written `0 + (goal − x)·k`. The 0 is the accumulator slot or a zero register, and the
addition is performed.

1. `3B953C…3B9624`: apply the tail with `d = 40` (`f20 = 42200000`) to `sp+700` (`J+240/23C`), then
   `sp+720` (`J+250/24C`), then `sp+780` (`J+1FC/R+AC`). Each accumulator is then set to 0 from `f21`.
2. `3B9620…3B9640`: `sp+8C4 = (−R+28)·382448(profile)`.
3. `3B963C…3B9724`: `g = min.s(max.s(sp+8C4, BF060A90), 3F060A90)` (±30°).
   `acc = 0 + (g − R+BC)·400`, then `acc −= J+18C·40` and `v = J+18C + acc·dt`. If `3F8C5E1E < v·v`,
   `v = 3F860A90` when `0 < v`, otherwise `BF860A90` (±60°/s). Store `J+18C = v`, then
   `R+BC = R+BC + J+18C·dt`. The descriptor `sp+8D0/8D4/8D8` is built here, and `sp+8D0` is set to 0 at `3B9724`.
4. `3B9720…3B97C0`: `g = J+220`. If `g < 0`, set `g = +0`. Otherwise, if `3F5F66F1 < g` (50°), set `g` to
   50°. `J+218/21C` follow `g` with `sp+A28/A2C`.
5. `3B97C4…3B97E4`: if `sp+9D4 ≠ 0` and `J+218 < 0`, set `J+21C = 0`. The position is left unchanged.
6. `3B97E8…3B9840`: `J+224 = J+224 + (R+20 − J+19C)`.
7. `3B9844…3B98C8`: `J+224/228` move toward 0 at 25/10. Then, if `3E32B8C1 < J+224`, set `J+224` to that value.
   Otherwise, if `J+224 < BE32B8C1`, set `J+224` to that value. The velocity is kept.
8. `3B98CC…3B9940`: `J+244 = J+244 + (R+28 − J+1A4)`.
9. `3B9940…3B9984`: `lim = min.s(max.s(3EAAAAAB·|R+28| + BDB2B8C0, 0), 3DB2B8C1)`. The −5° constant
   is one ulp smaller in magnitude than +5°. The block also stores `sp+8D0 = 1/3`, `sp+8C0 = 5°`,
   `sp+8D4 = −5°` and `sp+8C4 = 0`.
10. `3B9950…3B99CC`: `J+244/248` move toward 0 at 256/32.
11. `3B99D0…3B99F8`: if `lim < J+244`, set `J+244 = lim`. Otherwise, if `J+244 < −lim`, set `J+244 = −lim`.
    `−lim` is `neg.s` in a delay slot that always runs, so a bound of `+0` stores `−0`.
12. `3B99FC…3B9AA0`: `g = J+238`, limited to `[0, 50°]` as in step 4. `J+230/234` follow it with
    `sp+A28/A2C`. This spring has no velocity rule.
13. `3B9AA4…3B9AF8`: if `J+1D68 ≠ 3`, `R+A8 = min.s(max.s(0, 50°), J+218 + J+224)`. The `max.s` is a constant 50°.
14. `3B9B00…3B9B14`: if `J+1D68 == 3`, `R+A8 = 3DB2B8C1` (5°).
15. `3B9B18…3B9B50`: `R+A4 = J+23C + J+244`.

## State on exit

- Accumulators `sp+6D0/6E0/6F0/700/710/720/780` are 0.
- `sp+8C4 = 0`, `sp+8C0 = 5°`, `sp+8D0 = 1/3`, `sp+8D4 = BDB2B8C0`, and `sp+8D8` still holds the `R+BC` pointer.
- `f20 = 0`, `f21 = 0`, `s2 = 0` (`3B9B44`), `s1 = R+A4` pointer, `s0 = J+23C` pointer, `s3 = J+40` handle.
- Control continues at `jal 4172F0`, with `a0 = s3`. This document does not establish what `4172F0` uses.

## Branches observed

| Address | Condition | Native |
|---|---|---|
| `3B96DC/3B96E8` | `1.0966 < v²`, then the sign of `v` | `head_level_velocity` held at ±60°/s |
| `3B9730/3B9750`, `3B9A10/3B9A28` | goal `< 0`, goal `> 50°` | `pitch_goal_limit` |
| `3B97C8/3B97D8` | `sp+9D4`, `J+218 < 0` | velocity zeroed |
| `3B98B0/3B98C4` | ±10° | `pitch_transient` clamp |
| `3B99DC/3B99F4` | ±`lim` | `roll_transient` clamp |
| `3B9AAC` | `J+1D68 == 3` | `mode` |

Within `3B0F80` the gate at `3B2C40…3B2C80` returns early when `J+1D68 == 3` and `J+10 == 0`.
The 5° arm therefore runs only on a tick with `J+10 ≠ 0`, unless a callee writes `J+1D68` (callees have not been checked).

## Integration

The [torso controller](../../src/tt/rider_torso.cpp) computes the drives
and both pitch goals. It passes the record angles and previous frame into
`torso_lean`. The transients use `R+20 − J+19C` and `R+28 − J+1A4`.
The lean and twist drives are computed before damping and integration.

- The roll bound uses `BDB2B8C0` and can be `+0`, in which case a negative transient becomes `−0`.
- Near the bank limit (`sp+9D4`), a negative `J+218` loses its velocity. This is not a clamp.
- With `J+1D68 == 3`, `R+A8` is 5° and ignores both springs.

## Uncertain

- The names `lean_alt` and `pitch_alt` are placeholders. Their only other readers are `3BBAAC` and `3BBA48`.
- The meaning of `2E57A8` is taken from [rider_feet.cpp](../../src/tt/rider_feet.cpp) and has not been re-derived here.
- `ee::max/min` keep the instruction operand order. Ties between `+0` and `−0` follow `ee_float.h` and have not been checked on hardware.
