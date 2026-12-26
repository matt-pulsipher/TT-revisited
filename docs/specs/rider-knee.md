# Knee spread

This page covers the knee block `3B6970…3B6D5C` of the riding producer `3B0F80` in TT US 1.00,
and its spring step `3B91E0…3B92BC`. The block sits inside the per-leg loop `3B61B0…3B6DB8`
(`s4` = leg 0, then 1). It writes the record words `R+98 / R+9C` (knee spread of leg 0 / 1,
limited to `[0, 1]`) and the velocities `J+1DC / J+1E0`. Offsets use `J = B+A10` (producer
`a0`), `R = J+310`, `B` = producer `a1` and `S` = producer `a2`, the previous fitted skeleton.
The native code is [rider_knee.h](../../src/tt/rider_knee.h). The synthetic checks are in
[test_rider_knee.cpp](../../tests/test_rider_knee.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

The same loop also moves the feet, the heels (`R+90/94` with `J+1D4/1D8`, integrated at
`3B9318…3B9484`) and the boots. Those words are inputs here or are left out.

## Registers and stack slots

| Native | Program | Set at |
|---|---|---|
| leg | `s4` | `3B6194`, `+1` at `3B6D94` |
| acceleration | `sp+680 / 690` = `s0[0]` | `f25 = 0` at `3B3DE4 / 3B3E04` (`f25 = f31 = 0` from `3B3C00`). Reset to `f3 = 0` after the step. |
| velocity pointer | `s0[1]` = `sp+684 / 694` → `J+1DC / J+1E0` | `3AD3E8 / 3AD3F8` on `J+40`, `3B3DE0 / 3B3E00`. The block also loads it into `s1` at `3B6978 / 3B6988`. |
| position pointer | `s0[2]` = `sp+688 / 698` → `R+98 / R+9C` | `3ACA70 / 3ACA80`, `3B3DEC / 3B3E0C` |
| stiffness slot | `s5` = `sp+7B0 / 7B4` | `(100, 100)` copied from `5F83E0` at `3B4334…3B4340`; `s5 += 4` at `3B6DA4` |
| damping slot | `[sp+A74]` = `sp+7C0 / 7C4` | `(20, 20)` from `5F83E8` at `3B434C…3B4358`; the step reads these words |
| foot flags | `fp` = `sp+890 / 894` | `fp += 4` at `3B6DB8` |
| hold flags | `s2` = `sp+860 / 864`, `s3` = `sp+868 / 86C` | `movn` on `s4` at `3B69B8 / 3B69BC` |
| side sign | `f21` | `−1` for leg 0, `+1` for leg 1 (`3B6250…3B6264`) |
| zero | `f22` | `3B6184` |
| rate | `f30` = `sp+114` = frame+104 = 60 | `3B1844` |
| step | `f29` = frame+100 = `3C888888` | `3B186C` |

`5F83E0…5F83F7` holds `42C80000 42C80000 41A00000 41A00000 BE32B8C1 0`. Nothing between
`3B4358` and the loop writes `sp+7B0…7C7`, so both slots enter the block at 100/20.

## Inputs

None of these is written inside `3B6970…3B6D5C`.

| Native | Program | Producer |
|---|---|---|
| `knee` | `S+110` (leg 0) / `S+160` (leg 1) | `3AECE8` copies three words to `sp+8A0` at `3B69D4 / 3B69F4`. The previous fitted skeleton. |
| `peg_x` | `340690(sp+140, leg, 0)` | `3404E0` table `+CC + 12·(leg ^ 1)`, x only: `D+D8` for leg 0, `D+CC` for leg 1. This is `BikeRig::pegs[leg].x` before any unit change. |
| `ground_normal`, `ground_offset` | `J+C2C/C30/C34`, `J+C38` | Current plane from `3B2844 → 34B5B0`, read at `3B6A28` |
| `origin` | `*sp+1C0/1C4/1C8` = `J+190/194/198` | `3B29B0` copies `R+14` there before `R+14` is updated, so it is the **previous** tick's `R+14` ([rider-velocity](rider-velocity.md)) |
| `angles` | `*sp+190/194/198` = `R+20/24/28` | Read at `3B2DB0` before `3B2D90…3B31D0` rewrites them, so the **previous** tick's angles. `sp+550` = their `from_euler` conjugate. |
| `reach` | `3823B8(sp+410)` | Profile signed byte `+01`, exponent `+14` through `381890`, × `3C23D70A` |
| `opening` | `J+1E4` (`3AD408`) | Placement zeroes it. Only the reset tick (`J+10 ≠ 0`, `3B31D8`) writes it, at `3B3670`: `min(max(a − b, 0), π/2) / (π/2)` of two `3AD8E0` angles taken from the skeleton. Not ported. |
| `seated` | `sp+9DC` | `3B26D0…3B26E4`: `!detaching && !standing`, where `detaching = !J+10 && 0 < J+28C` |
| `standing` | `sp+9D8` | `3B26A8…3B26C8`: `seat_zero && !detaching && (B+7A1 & 1)` (`2FE518`) |
| `spread` | `sp+9CC` | `3AD848(3404D8(sp+140))` at `3B2634` (the same flag as [rider-stride](rider-stride.md)) |
| `foot_free` | `*fp` | `3B5DC8 / 3B5DE0`, and `3B62D8` earlier in this pass. The complement is rider-stride's support flag. |
| `other_foot_free` | `sp+890 + 4·(leg ^ 1)` | Leg 0 reads `sp+894` **before** leg 1's pass can set it at `3B62D8`. Leg 1 reads `sp+890` after leg 0's pass. |
| `lean_hold` | `*s2` | See below |
| `turn_hold` | `*s3` | See below |
| `held_stiffness`, `held_damping` | `sp+A4C`, `sp+A50` | Road: `40800000` at `3B4388`, copied to `A50` at `3B43C4`. Dirt: 100 at `3B5150`, 20 at `3B5170`. |

### Hold flags

On a road bike `3B3AF8…3B3B7C` writes them every tick. Nothing guards that range on the seated
path (the branches at `3B2C70 / 3B2C7C` leave the producer).

```text
sp+860 = 10° < R+28  && !tuck       3E32B8C1, tuck = sp+9E0
sp+864 = R+28 < −10° && !tuck       BE32B8C1
sp+868 = side < 0                   side = sp+9B4 = 2FE590(B) = (int8) B+7CF (3B19D0)
sp+86C = 0 < side
```

`R+28` here is this tick's value `−B+690`. `road_holds()` returns these four flags.

When the profile byte `+00` is 3 (`sp+9EC`, `3B2748…3B2764`), the Dirt block `3B50B0…` runs instead.
It sets `A4C/A50 = 100/20` and zeroes all four flags at `3B517C…3B518C`. It can then set `sp+860 = 1`
again at `3B5250` or `sp+864 = 1` at `3B5820`. The [incoming foot phase](#dirt-leg-movement)
determines which holds are active.

## State and reset

| Native | Word | Placement (`3AF120`) |
|---|---|---|
| `spread[0/1]` | `R+98 / R+9C` | `0.5` (`3B0028 / 3B0048`) |
| `velocity[0/1]` | `J+1DC / J+1E0` | `0` (`3B005C / 3B006C`) |
| — | `J+1E4` | `0` (`3B007C`) |

`KneeSpread{}` is the placement state. On the reset tick (`J+10 ≠ 0`), `3B3670…3B36B0` writes `J+1E4`
and copies it into `R+98` and `R+9C` (`snap_knees`), leaving the velocities unchanged. The knee block
then runs as usual in the same tick. Nothing else in `3B0F80` writes these words before the step.
When `J+1D60 ≠ 0` (not the primary seat), `3BB024…3BB068` overwrites `R+98/9C` with `0.35` after
the step. That path is out of scope.

## Order of operations (one leg)

1. `3B69C8…3B6A80`: copy the knee to `sp+8A0`. `height = ((k.x·n.x + k.y·n.y) + k.z·n.z) + d`.
2. `3B6A84…3B6AD0`: `sp+830 = origin`.
   `local = 3AEDA8(origin, sp+550, knee) = rotate(conjugate(from_euler(angles)), knee − origin)`.
   `3AEDA8` subtracts per component, then calls `450CB8` = `posture::rotate`. `local` replaces
   `sp+8A0…8A8`.
3. `3B6ACC…3B6AE8`: `inboard = f21 · (peg_x − local.x)`. It is positive when the knee is between
   its peg and the centre line.
4. If `seated` (`3B6AE4`):
   - **ground**, when `height < 0.08` (`3DA3D70A`): if `−0.5 < v`, set `v = −0.5`. Then
     `acc = acc + (−3)`.
   - Otherwise (`3B6BC8…3B6C10`): `open = J+1E4 < reach ? reach : J+1E4`, which calls `3823B8` a
     second time. On a tie the result is `J+1E4`.
     - **lean**, `*s2`: `k, d = A4C, A50` stored into the slots; `acc = acc + (open − x)·k`.
     - **turn**, else `*s3`: `k, d = 25, 10` stored; `acc = acc + (((open + J+1E4)·½) − x)·k`.
     - **push**, else `0.055 < inboard` (`3D6147AD`): if `v < 0`, `acc = acc + (−v)·60`. Then
       `acc = acc + 5`.
     - **hold**, else `0.03 < inboard` (`3CF5C28F`): `acc = 0`, `v = 0`.
     - **relax**, else: `k, d = 100, 20` stored; `acc = acc + (0 − x)·k`.
5. Else if `standing` (`3B6B30…3B6BC0`): the goal is `g`. The rate is the slot value, 100.
   - Without `spread`: `g = foot_free && !other_foot_free ? 0.25 : 0`.
   - With `spread`: `g = foot_free && !other_foot_free ? 0.3 (3E999999) : 0.25`.
   - `acc = acc + (g − x)·k`.
6. Else (**release**, `3B6BCC → 3B6D3C`): `acc = acc + (0 − x)·k` with the slot value.

The `c.lt` edges are strict, so `inboard = 3CF5C28F` relaxes and `inboard = 3D6147AD` holds.

## Spring step (3B91E0…3B92BC)

After the loop, a run of descriptor steps from `3B8E50` reaches the knees. Both knees step
first, leg 0 then leg 1. Then both are limited with `f4 = 1, f3 = 0` (`3B8E68 / 3B8E70`) and
`f2 = 1, f1 = 0` (`3B92C4 / 3B92D0`):

```text
acc = acc − v·d ;  v = v + acc·dt ;  x = x + v·dt ;  acc = 0
if 1 < x:  acc = 0, v = 0, x = 1
elif x < 0: acc = 0, v = 0, x = 0
```

`d` is the damping slot `sp+7C0 / 7C4`. The heel pair `sp+760 / 770` (`J+1D4 / J+1D8`, `R+90 / 94`,
damping 40, limits ±`3F860A90`) follows at `3B9318…3B9484` in the main rider update.

## Dirt leg movement

[DirtFeet](../../src/tt/rider_feet.cpp) runs inside
[the rider update](../../src/tt/rider_pose.cpp). This behavior belongs to the
form. It can run on pavement. The [model viewer](rider-editor.md) uses a
separate 20° to 25° blend for a static pose.

| Step | TT US, inclusive | GT4 Online US, inclusive | Same words | Mapped calls | Shifted stack slots |
|---|---|---|---:|---:|---:|
| Place a boot | `3B50B0…3B5D5C` | `251CD0…25297C` | 777 | 31 | 4 |
| Advance phase | `3B66AC…3B692C` | `2532CC…25354C` | 153 | 6 | 2 |
| Limit heel at the road | `3B8934…3B8AA4` | `25554C…2556BC` | 91 | 2 | 0 |

Each direct call resolves to its paired function. Each differing stack
address in these ranges is four bytes lower in TT. This accounts for
every instruction in these three ranges. Other parts of the producer
`3B0F80` differ from Online `24DBB0`.

**Phase and time.** `J+20/24` hold the two phase numbers.
`J+2B8/2BC` are the respective timers. Phases 0–3 are peg, support,
hold and swing, as on road forms. On a seated rider the order is
important. Place a boot using the phase **entering** the tick. Then
process left and right in order. Both read and write `J+2D4`.
Start from rider roll `R+28` and add the signed angle from world up
to the road normal about the bike’s forward axis (`3B3AA8…3B3B20`).
This bank is positive toward the left. Reverse its sign for the right.

- In phase 0, add a tick to the shared timer on the inside leg when
  bank exceeds 40° and pitch is strictly between −30° and +30°.
  Cap the timer at 10 seconds. The inside leg clears the timer when
  the conditions fail. The opposite leg does not clear it.
- Above 0.25 seconds without a tuck, enter phase 4 and clear both
  the timer and the phase time. Start testing the exit on that tick.
- In phase 4, go straight to 0 on tuck, below 35° bank or when the
  target differs from road height at the bike by more than 40 cm.
  Otherwise enter phase 5 near the bike bank limit, with an active
  right brake lever on the right side, above 60° bank or beyond ±30°
  pitch. Reset the individual phase time when leaving phase 4.
- Phase 5 uses 400/40 for one second, counting its first tick and
  keeping that rate on the tick it clears. Ground support can take
  over through the ordinary support path.

**Boot placement.** An incoming 4 sets the knee lean hold for that
side, shank target 0.2 and normal response 400/40. The lateral reach
uses the greater of half a thigh or 15 cm outside the peg, plus the
correction at `J+2CC/2D0`. The longitudinal offset is −35 cm minus
a clamped 0–30 cm ramp of bank. Apply yaw to these offsets and add
the world position of the shifted saddle. Project onto the road
plane, then raise the boot by up to 5 cm using the thigh angle.
Convert back relative to the current origin with the **previous**
rotation saved at `3B2D90`. Reusing the current rotation first
changed the right boot’s X at tick 886 even with the correct world target.

Compare the squared distance to the unshifted seat with
`thigh² + shank² + thigh × 0.03`. Decrease reach by one tick if
too far. Increase it if inside or, on equality, too close to the peg.
Limit each correction to ±5 cm. The planted target replaces the peg
in the subsequent stride, boot and knee solves.

**Heel.** For each tip, take the end of the last fitted foot bone
and compute its signed height on the current plane. Below 5 cm
discard that heel's spring force and velocity. Both sides use the
**left** tip against 1 cm (`3B8A2C` and `3B8A7C`) for the additional
negative drive `C18BA057`, then run the usual integration and limits.

[The race-form checks](../../tools/tt_editor.cpp) exercise 34,560
phase combinations and 98 tip comparisons at the branch boundaries.
In [the Tsukuba turn](physics.md#a-controlled-turn) the right heel
first stops at step 880. The right foot enters 4 at 885, uses the
planted target from 886 and clears to 0 on 908. The standalone
comparison checks the phase, time, reach, shank and heel velocities,
riding record and fitted joints against TT every tick. Extending
the same input to 12,101 steps matched all 48,408 four-bike states
including initial placement. The two sides each spent 23 ticks in
phase 4 and 78 in phase 5. The session included seven falls and
seven resets, one after a wall hit. Three rivals finished. The tape
was recorded for WITH and the DIRT player did not finish. This checks
support and recovery, with no claim about a DIRT finish or the best
line for that posture.

## Defaults on a road tick

For the primary rider seated on a road bike, the defaults are:

- `seated = 1` and `standing = 0`, so `spread` and the foot flags are not read.
- The holds follow roll and `B+7CF`. `held_stiffness = held_damping = 4`.
- `opening` is whatever the reset tick measured.
- Without a hold, the knee relaxes toward 0 at 100/20 unless it is within 3 cm inboard of its peg,
  or the knee was within 8 cm of the road on the previous fitted skeleton.
- A held leg (lean beyond 10° to its side, not tucking) opens toward `max(reach, J+1E4)` at 4/4.

## Integration and limits

[RiderPose](../../src/tt/rider_pose.cpp) reads the knee joints of the
previous native fit, the **current** bike origin’s ground plane, the support bits for both
legs and the [initial opening](rider-opening.md). The per-leg result and
spring velocity carry across ticks. The heel spring runs separately.
Using the previous bike position for this plane first changed `R+9C`
on the FTR opponent at step 3,377 of the brake-held Challenge. The
corrected setup matches all 9,490 steps including the active joint frames.
`3AD848` selects the wider stance for categories `46` and `47`.
Profile 3 is Dirt. Extra gestures and the full range of surface edges
remain outside the continuous comparison's coverage.
