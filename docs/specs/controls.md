# Motorcycle controls and driving assists

**Two control loops matter.** The rider asks for lean through the steering
axis. The bike calculates handlebar angle, bank and tire force over successive
steps. Separately, a brake axis can replace rear pressure and arm an override
while the rider is banked. Keep rider requests, applied forces and indicator
bits separate. For example, a bike can be accelerating at zero requested
throttle while its traction light is off.

Read [PS2 input](input.md) for the stick and pressure curves, default
bindings and viewer controls that produce a frame. For its transfer
through the race controller see [recording and playback](recording.md).
See [computer riders](drivers.md) for the non-player command path.
Use the [physics notation and scheduler](physics.md#2-race-step). Addresses,
offsets and masks are hexadecimal for the US 1.00 program. Quantities are
decimal, in SI units unless marked. Use [bike_controls.cpp](../../src/tt/bike_controls.cpp)
for the ordered EE single-precision operations and [bike_step.cpp](../../src/tt/bike_step.cpp)
for the write order. `unit(x)` clamps to [0, 1]. Angles marked in degrees
describe constants stored as radians.

## Differences from GT4

| GT4 US | GT4 Online | TT | What a port needs |
|---|---|---|---|
| `349FD0` | `20AE30` | `2EC158` | Controller dispatch and event bytes survive. TT interprets frame byte 7 as riding commands, clears axes on a fall and selects bike steering. |
| `349418` | `20A690` | `2EB7D8` | Keep Online's four throttle states. Give the fourth axis to the rear brake. Both stock gearbox kinds have bike-specific gates. |
| `349F48` | `20ADA8` | `2EC048` | The GT4 wrapper is 56 bytes in each reference. TT adds a pass over negative fore/aft tags after distributing the main brake. |
| `3F7EA8` | `20E2F0` | `2EFBD0` | The former car alignment path has a projection for centerline wheels. Reuse the [offset and compliance filters](../../engine/gt4r/src/gt4r/sim/rules_steer.cpp) with TT's own inputs. |
| — | `20D328`, `20DD30` | `2EEA58`, `2EF510` | Handling indicators and control selection have close Online counterparts. Hardware switches, tire and driver records still need TT bindings. |
| `3F9D00` | `2216E8` | `3046A0` → `304BC0` | Layout 1 dispatches to a rear-wheel law that can reduce power **or raise throttle toward neutral under engine braking**. |
| `3F9870` | `2211F8` | `303EA0` | This routine grows from 976 bytes in Online to 1,756 in TT. Bank, two rear-brake actions and friction-dependent limits precede the pressure feedback. |

These are correspondences by callers, layout and behavior. A dash means no
retail address claimed here. Consult [the build comparison](../ENGINE_CHANGES.md)
for the limits of straight address matching.

## From a controller frame to wheel requests

`B+0C` points to the controller. At `2EC158`, form a zeroed 32-byte request
with byte 3 equal to 4. If `C+2399C+4·slot` starts with a nonzero byte, move
its four bytes to request `+10` and clear all four. For sources 0 and 1 add
a two-byte message from `C+23984+4·slot` at `+14` the same way and use
length 6. Invoke the controller's virtual method at `*(controller+D0)+28`
with its signed adjustment, result frame and request. Apply `2F9510` on
a fallen bike. It clears `+2`, `+4…F`, leaving the flags, byte 1, message
length and messages intact. Process nonempty replies at `+10` via `301710`
and at `+14` via `2E40D0` for the first two sources. Slot kind `F+461=0`
passes the result to the conductor virtual method `+C8` before use.

| Byte(s) | Meaning when consumed | Analog bit in byte 0 |
|---|---|---|
| `02` | Signed shift request, zero on `F+4DA` hold | — |
| `04…05` | Signed steering, full left +4096, full right −4096 | `01` for gauge scaling |
| `07` | Riding commands | — |
| `08…09` | Throttle | `02` |
| `0A…0B` | Main brake | `04` |
| `0C…0D` | Back | `08` |
| `0E…0F` | Rear brake | `10` |

`F+486` is the control source, `F+487` the driver kind. For 0/0, refresh
the line through `4313B8`, apply `2EC048`, then `4367F8`. For source 0 with a
driver, use `3A0600` then `4367F8` and `2EC108`. Sources 1–2 use `3A0600`
and `2EC108`. Kind 8 forces `F+4B0=1` there. The separate gauge path
`2EA2D8` runs on sources 0–1. Signed `F+480` is steering × 100 / 4096
truncated toward zero, or just −100, 0, +100 on digital input. `F+481`
starts at 1 and is cleared unless throttle is exactly 4096 in analog mode,
or nonzero in digital mode. Neither value drives the handlebar.

### Shift delay at the start

TT `30BA58` calls `30AA90` during placement. As at a [return to the
track](recovery.md), `30AD28..30AD50` clears `F+546` and writes 12
for source 1, a nonzero driver or transmission 0 or 2. A manual
player at a standing start has zero delay. `30BE84..90` writes 12
when installing the rolling driver, including the approach to the
line without a release timer. Online `227140..68` and `227FF8`
have the same two writes. The [native initializer](../../src/tt/bike_session.cpp)
now shares the reset rule with recovery. Previously the initializer
assigned 12 to both players. The first divergent byte was `F+546`
on the manual rider before step one, on either port.

The [Battle checks](timing.md#battle-start-controls) compare the two
entries from their distinct controller settings. `--from-preview
--boundary manual-start` also checks the two sources of a manual
transmission. At Laguna Seca `10E1F8` reads the quick record's `+3C0`
while the global option is automatic. In the FTR Challenge `10B070`
inverts the system's `+1748` instead. Both apply `10AF68`. With the
staged controls, the first run hands over at 256 and changes gear
three times in 890 ticks. The second hands over at 59 and changes
four times before disqualification at step 584 (9,716 ms).
These are comparisons of the initial state and every subsequent step.

### Throttle and reverse

1. Copy the two halfwords at `F+474/476` to `478/47A`. Apply the
   [steering controller](physics.md#handlebar-dynamics) to the signed axis.
   Style is `F+462` except that source 1 or a nonzero driver kind uses 0.
   Promote digital throttle and back to 16 bits by shifting left 12.
   Suppress back on hold `4DA`, start `4DC` or speed strictly above
   20 km/h. Category `P+32=4` always suppresses back and suppresses
   throttle under a positive main brake. Stock bikes use category 0.
2. Styles 0–2 select the larger request, taking the back request's analog
   bit **even on a tie**. If throttle wins, clear back. Style 5 clears
   back. Set `F+482` from nonzero back. Keep `F+484` across frames.
3. Pressed digital throttle adds `582DD8`, capped at one. State becomes
   2 for forward, 3 for back. On release subtract `582DDC`. If strictly
   negative, clamp to zero and change 2→0, 3→1. States 1 and 3 keep the
   reverse request asserted on this decay path.
4. A nonzero analog request uses `x=raw/4096`, `target=x+582DD0·(1−x)`.
   If `5849B1` is set, step toward the target by at most `582DD8` on the
   way up and `582DDC` on the way down. Use state 0 or 1 according to back.
   An analog zero normally goes straight to zero. From a digital state it
   follows the release rule above, changing state on **≤0** this time.
   The captured rise and release are 1/6 per step and the initial boost
   is about 0.1. The result is the rider request `F+4A8`.

### Main brake, rear brake and clutch

Digital main brake `F+4AC` rises by `582DE0` (1/3) and falls by `582DE4`
(1/6) per step. Analog input uses the throttle boost only at nonzero input,
and the same brake limits if `5849B1`. Rear `F+6AC` uses signed input
divided by 4096 with **no boost**, or a digital 0/1 target. On a stepped
box set that target to zero at or below −0.5 km/h. Kind 7 keeps the input.
Slew digital input and limited analog input using the main rates unless
`F+6B8` selects `582DF0/2DF4`. Those pairs are equal in the sample. The
sweep uses unequal pairs to distinguish the selection.

- Stepped `2E9FB0` requests zero clutch on hold, start or driver kind 8.
  Style 3 consumes main brake as `1−brake`, clears main brake and, for
  nonzero clutch, clears back and shift. Style 6 requests zero for a raw
  shift or back. With stock `P+243=1`, `F+4B0>0.8` requests zero.
  Otherwise, when clutch state `542` is zero, request 1 iff the selected
  brake below is less than 0.25. In other states request 1 iff signed
  `F+51A` reaches unsigned idle `P+20E`.
- Scooter `306C50` requests 1 for state zero or rpm at least idle. The
  stepped hold, style and pressure tests do not run here.
- Copy requested throttle to `F+4B4`. Set both `W+64` to main brake.
  For the rear wheel use `F+6AC` if `F+6B8` is set **or** rear demand
  is positive. Even a smaller positive rear demand replaces main brake.
  With separate brakes, zero rear input gives zero rear pressure.

### Tuck and weight commands

At `2EC320`, sources 1–2 or any driver kind clear `58` from `F+69D`,
preserving the current tuck. Otherwise frame `+7` mask `01` forces bike
bit `02`. If unpressed and `F+69C` is clear, remove that bit. With
`69C` set, `2EB678` keeps the old bit if neither wheel has a nonzero
`W+E4`. Compute

`k = abs(F[580] / (rearTire[8 + 4·surface] · 9.8 · Wrear[50]))`.

Enter only on raw throttle 4096, speed >50 km/h, `k<58329C` (about 0.25)
and `F+648` clear. Leave on raw throttle ≤0, speed <40 km/h, `k>5832A0`
(about 0.75) or `648` set. Between thresholds the rider retains posture.
Unless `C+20A35` or `F+6B9`, copy button masks `02,04` to `08,10`.
TT License sets the first gate in `3A34D8` after the common reset.
Training calls through it and Challenge clears it again in `3A46B8`.
The corresponding Online License start lacks this extra store. The
gate preserves the previous fore/aft bits even when the strict setting
is off. Tuck and rear view still respond to input.
Copy `08` to `40` independently. The [riding record](rider.md) and
[roll calculation](physics.md#6-lean-and-roll) consume these bits.


## From requested steering to assisted output

Keep one pass per eligible slot for each of `2EFBD0`, `2F5F98`, `2EF510`,
`2F8158` in that order. `control_to_force` is a test of their combined
effects on one bike with external inputs held at the first boundary.

### Alignment

1. Set front `W+0=F[488]·projection`, rear `W+0=0`. Update the [visible
   bars](physics.md#handlebar-dynamics) before the wheel filters.
2. If `7672A8` is nonzero, use Online's `steer_offset` with `W+18/1C`
   as rate and angle, `F+848+4i` as previous angle and `582DF8+surface`
   for fixed aim. Limit, spring and damping pairs start at
   `7672B0/B8/C0`. Scale selector `7672AC` uses `W[4C]/P[108C+4i]`
   on the limit for 1, on the acceleration for 2, on both for 3.
   Integrate velocity first, then position. Bound around zero, or around
   the projected steering for mode 2. Hitting the bound resets the rate.
3. When `583680` is nonzero, take `P[109C+4i]` plus the age curve
   `5836B4(F[604])`, use it to look up the dead band at `5836D0` and
   gain at `5836E4`. Remove that dead band from
   `W[68]·P[10A4+4i]` toward zero, multiply by gain, clip to ±`583694`
   and negate on the rear. Spring `583698` and damping `58369C` follow
   the resulting aim at `W+CC/D0`. Sum the new compliance into `W+0`.
   Keep `W+1C` separate for tire calculations.
4. Compute [slip](physics.md#7-forces-and-drivetrain) from the newly
   steered wheels. Pressure feedback uses this step's slip, the current
   load and the previous tire angle and coefficient.

### Indicators, caps and order

`2EEA58` uses [the shared handling calculation](../../engine/gt4r/src/gt4r/sim/rules_aids.cpp).
Targets start at zero. For forward travel with steering and yaw of the
same sign, compare sign-normalized yaw to `rT=v·sin(abs(steer))/wheelbase`.
If `rT>0` and `abs(ay)/sum(tire grip)>0.2`, advance yaw by half the
normalized yaw acceleration when it is increasing in magnitude.
Understeer is the positive deficit `1−r/rT`. The player oversteer input
is absolute rear slip angle. Interpolate thresholds in degrees and
tenths-of-gain from `583945…48` using `min(1,0.018·speedMagnitude)`.
Below threshold keep the angle. At or above threshold normalize excess
by `π/2−threshold`, multiply by gain and cap at 1. Optional scale flags
are `B+55` and `58399C/D`. For alternate control above 25 km/h, opposite
signs of `speedMagnitude·yawRate` and `ay` give oversteer
`2·max(0,abs(speedMagnitude·yawRate)−abs(ay))/sum(grip)`.

A separate selector `5839C0` replaces player forward targets with
`1−F[694]` below 1 (software double subtraction) or `min(1,F[694]−1)`
above 1, zeroing the other. `58399E/F` independently enable second-order
followers at `F+490/494` and `498/49C`. Use stiffness 500, damping 20,
and update rate before value.

**Starting speed.** The end of `2F1118` jumps to `2EF258`.
Online `20DA78` has the same calculation, with a different offset for
the conductor's virtual table. [Machine::start_pace](../../src/tt/bike_session.cpp)
runs after placing the bike and setting its crossing count. A driver of
kind 1 behind the line with a positive target gets a speed byte. Compute
the distance for three seconds from the integer km/h times three,
then multiply by `3E8E38E3`. More than twice that distance left gives
pace 1. More than one interval gives 2. At or below one interval the
speed byte remains populated but the pace is off.

`2F1AEC` clears the course speed for an explicit start. `2EF300` uses
the course value when available, otherwise the entry speed, with a
player fallback in Free Run and School. Practice `3A2274` clears both
player bytes. [Photo Ride](recording.md#photo-ride) exercises the
per-entry path. The original and native calculations agree in 2,592
cases, including one float step either side of the cutoffs. The session
comparison also checks both bytes on each tick of every rider.

`2EF510` clears both status bytes and runs `2EF5E0`.

- Start pacing `C+20A6A+slot` and speed `C+20A64+slot` clear when
  `F+4CC>0` or driver kind differs from 1. Within three seconds of the
  line at the set speed, change pace to 2 and speed to zero. This occurs
  before a fall bypasses the rest.
- Start with km/h at `C+23922`, using `23923` for source 2. Zero means
  no limit. Lower it for alternate control with a nonzero signed
  `B+56` times ten, active `F+62A` countdown (`C+2392B`, decrement the
  halfword), or empty fuel (`4EC>0` and `4F0≤0`, cap `C+2392C`).
  `305AF8` sets the penalty to 50 km/h and `2F0FB4` clears the fuel
  limit. `3067D8` (Online `223308`) returns the old counter before
  decrementing it. An upright bike with one tick left still gets
  capped. `ttsession --boundary speed-penalty` reports a front hit
  immediately before tick 257 at Laguna Seca and repeats it at 557.
  At full throttle both schedulers enforce ticks 257 through 856
  inclusive. The second hit leaves the original expiry intact.
  Replace with 10 for `F+5DF`, then with pace speed if pacing. Gear zero
  overrides everything with 4.
- `2EEFB8` uses excess `e = directedSpeed − (cap+0.5)/3.6` in m/s.
  Let `T=F[508]+F[50C]`. For `T≤0` it returns full throttle, zero brake.
  With `k=P[2A8+4·gear]`, the throttle ceiling is
  `unit((F[5D8]+F[50C]·k)/(T·k)−e/(5/3.6))`. In reverse use
  `unit(F[5D8]/(−2.45·P[48])−e/(10/3.6))`. Cut throttle only when
  the request direction matches the gear. Raise wheel pressures and
  main brake to at least `unit((e−5/3.6)/(10/3.6))`. Raise the separate
  rear request for player control too.
- Last, `F+505` mask 2 for source 0 or 3 with no driver enables corner
  hold. Evaluate the throttle ceiling at the current forward speed and
  multiply by `unit(1.5·F[5AC]²−0.15)`. If greater than **requested**
  `F+4A8`, replace applied `F+4B4`.

### Aid selection

Each row uses the indicated record for traction followed by brake
control. The enable column gates stability correction. Both wheel
pressure feedback and the latches still run when that gate is false.

| `F+486` | Condition | Aid record | Stability enable | Final `F+614/615` |
|---|---|---|---|---|
| 0 | `487=0` or `4DA≠0` | `P+10E4` | `4B0<0.1` | Calculated stability and traction status |
| 0 | Other | `*(C+240FC+4·slot)+24` | `542≠2` | Replace each with whether the bike's **own** setting is enabled |
| 1, 2 | Any | Driver record as above | `542≠2` | Zero both after applying |
| Other | Any | None | — | Zero both |

`303AA0` reports stability enabled if either byte `30/31` is set, or
`5834C3` enables reporting and either `32` is set or `33` is set with
`5834C5` clear. `304670` tests the floating gain at `20` against zero.
The Aprilia, CB750F and Forza Z time trials all had own traction gain 3,
target scale 0.86 and all four stability enables off. Their driver
records had gain 3, scale 0.5 and all four enables on. These records
are different even when the same physical bike is used.


## Traction and brake response

### Rear traction at `304BC0`

Return status 0 immediately for zero aid gain `A[20]`. Otherwise start at
1. Let `b=abs(F[58C]−F[598])`, the bank relative to the road. With
`5833AC`, separate brakes and player control, arm `F+6CA` at closed
throttle if `b>P[113C]−5833D8` (7° margin). Clear latch 1 below
`5833DC` (30°). The armed state bypasses intervention at exactly full
requested throttle. Also bypass when `F[508]≤0` or rear `W[48]≤0`.

Use rear slip `s=W[38]`, multiplier `m=W[3C]`, applied throttle
`u=F[4B4]` and neutral `n=F[50C]/T`. `R` is the selected rear tire row.

- With `s<0` and `u>n`, start the target at `R[164]`. If `58397F=1`
  take the larger of that and the negative-side inverse of curve
  `R+170` at `W[5C]`. Multiply by `A[2C]`, then, for source 1 without
  a driver kind, `582D08[byte B+81]`. The optional `5839AC` ramp uses
  the next two bytes in tens of km/h and the third in percent. Here it
  grows from ×1 at 200 km/h to ×2.5 at 400 km/h.
  Compute `q=(W[4C]+F[5D8])·P[2D4]/P[280+4·gear]`, negating in gear
  zero. `k=unit((q+F[50C])/T + (s−target)·(A[20]·m))`.
  Set `u=n+(u−n)·k`, status 2 if `k<1`.
- With `s>0` and `u<n`, `k=unit((s−R[168])·(5833E4·m))`.
  Add `k·(n−u)` to throttle, reporting 2 when `k>0`. This is the
  engine-braking response even if the rider never pressed a brake.

The inverse helpers `2FD528/2FD5E0` walk the rising side from the first
sample or the falling side from the last, returning the endpoint outside
the range and stopping at zero slip. Use the exact [bracket
rules](../../engine/gt4r/src/gt4r/sim/rules_aids.cpp) at equal samples.

### Braking at `303EA0`

Latch `F+6C9` belongs to separate rear braking. Determine the action on
**every step**. The two actions are transient. A partial press can
maintain the latch without activating either action.

| Speed | Arm from zero, only at zero rear request | Disarm | When already armed and rear request exactly 1 |
|---|---|---|---|
| ≥ `5833C0` (about 30 km/h) | `b>P[113C]−5833C4` (10° margin) | `b<5833C8` (20°) | If still armed, multiply rear slip limit by `5833CC` (about 8) |
| Lower | `b>5833D0` (20°) | `b≤5833D0` | If still armed, preserve rear pressure through the final feedback step |

The thresholds are single-precision words, including the small difference
between strict and inclusive tests. Releasing the rear lever while still
banked can arm the next full press. Changing speed changes the applicable
row without inherently clearing the latch. When `6B8` is clear the latch
is left alone and neither action is performed.

1. Start each cap at tire `+168`, applying the fast action above. For
   speed-slip tires (`+1D8=1`), gates `58397D/E` select a bank correction.
   During an action take that correction on the front and skip the rear
   with positive demand. With `D=C+2412C`, the limit is the falling
   inverse at `W[5C]` times
   `cos(min(π, min(b,D[0])·D[4+4i]))`. Only when the limit is lower,
   blend `D[C+4i]·limit + (1−D[C+4i])·cap`. The coefficient can exceed 1.
2. With `5839C6`, attenuate front pressure by
   `1−min(1,abs(F[488])/D[1C])·D[14]`. Multiply the two slip limits by
   `P[1078+4i]` even if stability is disabled.
3. Use [Online's four stability channels](../../engine/gt4r/src/gt4r/sim/rules_aids.cpp)
   with the TT aid record. When off the brake, channels 0 and 2 can add
   outside or inside braking proportional to positive excess over
   `A[4]` and `A[14]` with gains `A[0]`, `A[10]`. When braking, channels
   1 and 3 can ease inside or outside braking above 0.1 with gains
   `A[8]` and `A[18]`. The layout's **side 2** bypasses all four side
   shares on both physical wheels. Axle factors, status changes and
   optional player throttle cut `max(0,1−under·582E10)` still matter.
   Category 2 records changes to four share slots at `W+88`.
4. Leave zero pressure alone. Skip the rear on the slow action at full
   request. Otherwise multiply pressure by
   `unit((W[4C]·P[1080+4i])·(1−(W[38]−cap)·(P[1070+4i]·W[3C])))`.
   If this zeroed a nonzero pressure, write `3A83126E` (about 0.001).
   Brake **torque** is calculated later, after the clutch pass.

## Verification

Use [the same captures and commands as the physics checks](physics.md#native-phase-comparisons).
The `tttrace --sweep` experiments vary raw axes, digital and analog
flags, hold, start, style, surface, speed, bank and old latch state in a
disposable copy. The original routines run to their dynamic returns.

- All 16,384 pedal cases matched twelve outputs each, including 13,547
  cases with distinct wheel pressures. The same sweep checked the gauge
  pair and automatic tuck, including 131 entries and 5,288 exits.
- In 10,650 calls each to traction and braking, the sweep observed
  1,390 throttle cuts, 1,149 increases, 680 fast brake actions, 310 slow
  actions and 2,541 active stability reports. Counts include calls
  inside the chained test.
- In each chained case, compare all 579 state words plus two external
  pace bytes after `2F8158`. All 4,096 constructed cases and 7,200
  sustained cases matched. These totals include unchanged words and
  overlapping phase checks. They measure agreement with the US program
  under the interpreter, not unique events or physical accuracy.
- [Disc-free tests](../../tests/test_bike_physics.cpp) cover signed
  truncation, zero crossings, brake selection, air and override flags.
  [Port validation](input.md#replay-controls-and-verification) covers
  mappings before the frame. A synthetic
  source, aid configuration or style does not establish a menu option.

