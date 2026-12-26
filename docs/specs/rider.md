# Tourist Trophy riding posture

**Two different inputs move the rider.** Shifting weight uses the body
follower after roll control. Moving the handlebars uses a separate second-order
filter on the steering command. The two can temporarily disagree. Turning
every upper-body bone with the front wheel loses the countersteering motion.

For TT US 1.00, the [native target builder](../../src/tt/rider_targets.cpp)
and [limb solver](../../src/tt/rider_solver.cpp) take one riding record and
the rider's fixed dimensions to 20 world-space transforms. They passed the
[comparisons below](#checks). Keep the [static equipment test](../RIDER_FIT.md)
for loading the models, identifying the 15 skeleton measurements and mapping
skinning weights. The [Riding Form editor](rider-editor.md) has its own
bank spring, boot targets and two-pass arm and leg fit.

## Changes from GT4

All addresses and byte offsets are hexadecimal. The two references are
GT4 US 1.01 and GT4 Online Public Test US 1.00. A pairing alone does not
mean identical code. See the [matching criteria](../ENGINE_CHANGES.md#what-matches).

| Work | TT | Retail | Online | Consequence |
|---|---|---|---|---|
| Author the riding record | `3B0F80` | `4013E8` weak candidate | `24DBB0` | 41,384 bytes in TT, 41,336 in Online, only 3,460 in the retail candidate. Use the bike producer. |
| Record to pose, reach, target setup | `380BE0 / 3D8018 / 3D8400 / 3D85B0` | See the car solver | `2907F0 / 322EE0 / 3232C8 / 323478` | All four match Online after relocating 74, 9, 5 and 17 direct transfers. |
| Dispatch, two-link joint | `3DD318 / 3E2810` | `41F560 / 420510` | `3281E0 / 32D6D8` | Both match Online with 4 and 9 transfers relocated. |
| Spine | `3DA5C8` | `41CB20` | `325490` | Corresponding routines have 1,568 bytes. Use the two equal bends, twist distribution and gaze correction. |
| Arms | `3DABE8` | `41D140` | `325AB0` | 5,800 vs 5,428 retail bytes. Change the reference axes and grip handling. |
| Legs | `3DC290` | `41E678` | `327158` | 2,680 vs 2,404 retail bytes. Account for individual boot tilt, knee and inward shank bias. |
| Head | `3DCD08` | `41EFE0` | `327BD0` | 1,548 vs 1,408 retail bytes. All 24 transferred targets match Online. Pitch, normalization order and the final local turn matter. |

Reuse [GT4's joint dimensions](../../engine/gt4r/src/gt4r/race/posture_solver.h)
and [vector math](../../engine/gt4r/src/gt4r/race/posture_math.h).
The public GT4 `solve` also handles steering-wheel grasps, shifting
gestures and reclined car seats. Calling it on a bike's cockpit skips
the riding-record stage and changes the elbow and head solution.

## Selecting the rider and fitting the body

The US Online and TT executables already share this path. The car helper
used in the GT4R host only reads the first 15 dimensions from a suit. A
race entry in TT normally supplies a height, which selects a different
source, a sixteenth dimension and seven sets of skin transforms.

| Online | TT | Behavior in the game |
|---|---|---|
| `10D988` | `10C6F8` | Select the complete outfit once the actual bike is known. The riding form is copied separately. |
| `2A1FD0` | `3CC950` | Build both skeleton buffers. The different fallback address accounts for the instruction change. |
| `31D728` | `418408` | Interpolate 16 body measurements. Identical instructions. |
| `32EBD8` | `3E3D10` | Build the joint chain. The direct calls moved. |
| `2A21B8 / 31D8C0` | `3CCB38 / 4185A0` | Compute 13 scale values once per skin model. |
| `2A1808 / 2A1730` | `3CC188 / 3CC0B0` | Apply a scale matrix to each populated inverse bind. |

**Outfit selection.** In US `SetupEnemyRiders` the project shuffles its
eligible sets and selects IN, WITH or OUT and 165–180 cm independently.
`MRider.getRiderSet` retains the set identifier when `MGame.setRider`
publishes the copy. `clearRiderSetID` makes an outfit custom. For each
slot, `10C6F8` starts with that copy, reads the actual bike and writes
to entry `+1180`. A custom outfit bypasses assignment. `412D60` counts
the leading nonzero, non-`−1` identifiers of `RIDER_SET_ASSIGN`.
`10C638` accepts an existing match. Otherwise `4B2AC8` supplies one
unsigned draw modulo the count and `412B20` loads the whole named set.
The [menu bridge](../../src/tt/menu_api.cpp) performs this on the
[race copy](../../src/game/route.cpp) only. Entry `+11D0` receives
the script's form and height. [License School](options.md#license-school-controls)
applies the WITH preset to the scored entry after this copy. The host supplies its own random
stream. The menu test checks branch and draw count, not seed equivalence.

**Fitting.** `3747E8` calls `3CC950` twice. For a nonzero height and
live options, clamp entry `+11F0` to 160–190 cm. In EE single precision
set `t = (height − 160) / 30`. Each of 16 measurements in metres is
`short × (1 − t) + tall × t` from the two rows at option `+04 / +44`.
`3E3DAC` reads the last value as the hip joint's vertical offset.
The [native implementation](../../src/tt/rider_dimensions.cpp) uses
the GT4R builder, places both hips at that offset and recomputes the
two leg segments from the resulting knee and ankle coordinates.
Rounding relative to the new hip matters even for nominally unchanged
lengths. The zero-height path can still use the authored model.

`4185A0` interpolates widths from `+84 / +B8`. `3E59B0` maps 20 nodes
to 13 groups. Scale Y/Z for the clavicles, arms and hands, X/Y for feet
and X/Z elsewhere. Apply this once to the inverse bind, including its
translation. Keeping scale out of the simulation's orientation leaves the
same world skeleton available to a fall, a ghost and a photograph.

## Scheduling and memory

Use `C`, `B`, `F` and `P` as defined in the [race layout](physics.md#3-live-records).
Let `J = B+A10` for seat 0. The next seat is `1D80` bytes later.
Read the entry selected by the byte `F+460`. Its model pointer at
`entry+4840` leads to `M`, a `RaceCarModel` with table `5CE738` at `M+8`.
These are runtime pointers. Do not bake the addresses of one capture into
a build. The main path works in this order.

1. After the vehicle phases, `32EF68(J,B)` selects the seat from `J+1D60`.
   The two pose buffers are at `pair = M+620` or `M+1DB0`. The previous
   skeleton starts at `pair + 6A0 × u32(pair+D40)`. The update retains the
   previous pelvis at `J+C10…C28` and passes the skeleton through `32F0D0`.
2. `3B0F80` sets up references to the current riding record `R = J+310`,
   its neighbor `Q = J+450`, the controller state at `J` and the spring
   history at `J+40`. Each riding record has 80 words. `3C4700` copies
   a complete record. Preserve untouched words across updates.
3. With either `J+1D74` or `J+1D78` set the model can run `345740`.
   `3700A8` switches the active skeleton. In a two-slot time trial the
   player buffer ran 1 → 0 → 1 → 0 in the right-turn sequence.
4. For [detachment and recovery](fall.md), `J+1D68 == 2` selects `3BBDC8 → 3BBE08`. Copy the previous body via
   `3E3A60` before the detached-body update, then copy the result to
   `J+590`. Do not run a fresh seated pose on a falling rider. A value
   of 1 can occur on the inactive second rider and near a stop.
5. For the normal update `380BE0(pair,context,B, t=0)` reads the riding
   record and calls `3D8400` at `381420`. The pose is available at
   `381428`. The [torso sweep](rider-clearance.md) at `3BB810` can start
   a fall, change the launch velocity and select style 1 on seat 0. For interpolation,
   `32EE00` picks `R` at 0, `Q` at 1 and calls `3C4730` between them.
   The intermediate path has further adjustments in `3BC6E8 / 3C1488`.
6. A full solve is not guaranteed on a busy grid. At `345840` a forced
   update bypasses staggering. Otherwise, a count below three with
   `J+3B28` clear on the base record takes the full path. For larger
   counts or an override, odd counts still update slot zero every time.
   Other candidates whose slot parity matches the active buffer take
   the full path, as do those with the `+3B24` override. The remaining
   path copies the parity-selected skeleton into its partner and runs
   `381670`. Check this gate before attributing a repeated pose to a missed input.

### Carrying the previous pose

At `3458B8`, call `381670(pair,B)`. Select seat `pair[D44]` and buffer
`pair[D40]` *after* the copy. The helper `381488` is shared with GT4
Online (`291098`). The former bike frame has origin `J+190` and angles
`J+19C`. The new frame has origin `R+14` and angles `R+20`.
Use `44EE18` Euler conversion for both. Let `i` be the conjugate of the
old rotation and `n` the new rotation. For every bone, including both
plates, evaluate in this order as in [carry_rider](../../src/tt/rider_targets.cpp).

```text
shift     = rotate(i, −old.origin)
local     = rotate(i, bone.position) + shift
position  = rotate(n, local) + new.origin
rotation  = n × (i × bone.rotation)
```

Here `×` denotes quaternion composition. Retain the joint dimensions
and offsets. Combining the translations before inversion changes the
rounding with large world coordinates. Freezing the world pose instead
of carrying it leaves hands and feet behind as the bike moves.

### Bones

Offsets within one `6A0`-byte buffer are in [node order](../../tools/tt_rider.h).
Positions are XYZ in metres at `+00`. Quaternions are XYZW at `+10`.
At `+20` look for `5D71E8` on pelvis and scapula, `5D7238` otherwise.
The local vector to the end, length and reciprocal are at `+30/40/44`.
Plate bones carry left and right joint vectors at `+50/60`.

| Nodes | Offsets |
|---|---|
| Pelvis | `000` |
| Left thigh, shank, foot | `070 / 110 / 1B0` |
| Right thigh, shank, foot | `0C0 / 160 / 200` |
| Lower and middle spine, scapula | `250 / 2A0 / 2F0` |
| Left upper arm and forearm, right upper arm and forearm | `360 / 400 / 3B0 / 450` |
| Cranium, left and right clavicle | `4A0 / 4F0 / 540` |
| Left and right hand, neck | `590 / 5E0 / 630` |

## From bike state to the riding record

The first-seat race path has three separate coordinate changes. `2E51D0`
produces a model origin in `F+7F0/7F4/7F8`, already converted from simulation
order. `3B2F48…3B2F94` copies this to `R+14` and stores pitch, heading
and **negative** roll from `F+588/590/58C` at `R+20/24/28`. Local model
coordinates still need the frame change below.

For motion use a semi-implicit spring. With current value `x`, velocity
`v`, target `g`, stiffness `k` and damping `d`, advance in this order.

```text
a = (g - x) * k - v * d
v += a * dt
x += v * dt
```

Apply any per-channel velocity clamps before changing `x`. Keep the
temporary impulses, time scale and filters distinct. For example,
`2EE658` uses the fixed `3C888888` seconds even though the riding
producer carries a time argument. The measured race steps used the
same interval in both places.

### Steering, lean and the form profile

- `2EE658` filters `F+488` in `F+680/684` with coefficients `583340/44`
  (250 and about 15). It saves acceleration at `+688`. If the velocity
  is positive and the angle is above the command, or negative and below
  it, snap to the command and zero velocity. With zero stiffness copy
  the command and clear both derivatives.
- `3B0CB0` gets the two grips and axes, then `3409A0` uses this filtered
  angle. From the [model rig](../RIDER_FIT.md#geometry-and-wheel-placement)
  use the inclination derived from `(D[18]−D[0C])/(D[14]−D[08])`.
  Respect the steering limits at `D+2C/30`. The X and Y matrix helpers
  `475730 / 475758` take angles in degrees. `453CD8` transforms the
  points with translation, `453E30` transforms the directions without it.
- `2E55F0` writes `F[808] = clamp(0.5 − 0.5 × F[678], 0, 1)`.
  `3B4228` recovers `u = 1 − 2 × F[808]`. The mode returned by `32F518`
  at least 2 reduces this value to 5%. `3BAC34` saves it at `J+280`.
  This path retains the separate [roll controller's](physics.md#rider-movement)
  delay. Swapping in the current stick or the front wheel angle changes it.
- `3B19B0 → 382A88` copies the form profile at `entry+11D0` through
  byte `20`. Byte `00` selects a style. Five signed bytes at `01…05`
  and seven signed halfwords at `06…12` have one unsigned decimal
  exponent each at `14…1F`. Byte `20` is copied separately. `381890`
  multiplies the signed value by 0.1 once per exponent. Then convert
  angles by dividing by 180 and multiplying by π, lengths and fractions
  by multiplying by 0.01.

| Profile value | Exponent | Effect on the primary riding path | Neutral example |
|---|---|---|---|
| `01 / 02` | `14 / 15` | Knee and elbow controls | 0.40 / 0.50 |
| `03` | `16` | Fore/aft seat adjustment | 0 m |
| `04` | `17` | Head leveling fraction | 0.63 |
| `05` | `18` | `RFEHeadYaw`. Getter `382478` has no direct caller in the primary US update. Preserve it when saving a form. | 0.50 |
| `06` | `19` | Head pitch | 3.8° |
| `08` | `1A` | Upper-body lean factor | 9° |
| `0A / 0E` | `1B / 1D` | Forward pitch at large and small shifts respectively | 10° / 9° |
| `0C` | `1C` | Vertical shift coefficient | 0 m |
| `10` | `1E` | Lateral hang-off limit | 0.13 m |
| `12` | `1F` | Upper-body twist factor | −6° |
| `20` | — | Height in cm. Used for support stance in `3B5F68`. | 175 |

### Producing a normal seated frame

These are checkpoints within `3B0F80`. Modes, the second seat, special
gestures, weight transfer and impact paths can override the defaults.
Offsets in the history column are relative to `J`. Position and velocity
are often stored in **different** arrays.

| Producer | Data and order |
|---|---|
| `3B25B0…3B2744` | Read the throttle copy and the selected brakes. Track a large relative bank (over 10°), brake over 0.25 and old pitch under −45° separately. The ordinary primary seat checks low-speed mode before accepting flag `02` as a tuck. |
| `3B29B0…3B2A3C` | Save the old origin and Euler angles at `190…1A4` and velocity history at `1A8…1B0`. Save the current model origin and angles to `R` later. |
| `3B2D90…3B31D0` | The old pose, new bike frame and previous seat shift determine [velocity, acceleration and spin](rider-velocity.md). |
| `3B31D4…3B36B4` | Only on placement, compute [knee opening](rider-opening.md) from the fitted skeleton and corrected peg and seat positions. Snap both knees to it before [spread](rider-knee.md). |
| `3B36B4…3B38B4` | On the same reset tick, solve [grip reach](rider-clearance.md) and store the two pitch limits and torso length. |
| `3B4218` | Integrate head turn `R[B8]` with velocity `288`, gains 100/20. |
| `3B43C8…3B4490` | `2FE558` gives +1 for flag `08`, else −1 for `10`, else 0. Drive `278/27C` toward this times 5 cm, quartered in mode ≥2, at 400/40. |
| `3B44B8…3B4640` | Remove a 0.05 dead band from `u`, retaining sign. Halve the remainder, cap by profile `10`, drive lateral seat offset `148/154` at 400/40. Vertical `14C` is `−u² × profile[0C]`. [Fore/aft](rider-shift.md) includes the change in reach from moving sideways as well as `278`. |
| `3B4D3C…3B5008` | Add bounded offsets (5 cm lateral and longitudinal, 2.5 cm vertical) to get `R[CC…D4]`. Follow the lateral result again at 25/10 (`270/274`). Keep the difference from the pelvis within 10 cm. This difference is the chest's `R[D8]`. Drive chest Y/Z at 400/40, toward −1.25 cm on both axes in the observed tuck, otherwise toward `−1.25 cm × abs(u)` and zero. |
| `3B6274…3B6EA0` | Store turned palm directions. Read the left peg from `D+D8` and the right from `D+CC`. Add 3 cm vertically in the normal path. In the measured tucked turn `3B660C/661C` added a further 8 cm Y and 15 cm Z on the left. Keep desired feet in `120…134`. |
| `3B70C4…3B733C` | Track elbow targets, 0.15 on the tucked path, profile `02` on the ordinary untucked path. Integrate at 25/10 using `1C4/1C8`, then limit to [0,1]. Gesture modes have asymmetric overrides. |
| `3B74B8…3B76D0` | The lean and twist scale falls from about 1.27324 to 0.05 as the tucked fraction `J[2B0]` rises from zero to one. Use `clamp(1.27324 − 1.22324 × fraction, 0.05, 1.27324)`. The bank and posture branches further limit these goals. |
| `3B7718…3B79FC` | For ordinary riding let `w = saturate(abs(J[270]/profile[10]))`. Blend forward pitch `0E→0A` by `w` and then toward 50° by the previous tucked fraction. Explicit tuck uses 50°. The large-bank override uses 5°. Store goals at `220/238`, preserving the extra offset on `220`. Seat coordinates use springs at 306.25/35 in the first branch and 25/10 in the second. Use `D+84`, raise Y by 5 cm, apply the profile Z correction, plus 5 cm Z in the tuck sequence. |
| `3B7B64…3B83B8` | Set head-pitch goal `1F8`. Update `2B0/2B4` toward the posture choice at 144/24 or 256/32 with braking. Follow `F[4B4]` with `R[00]/J[40]` at 400/40. Main and rear pressure affect `R[04/08]` through `44/48` at 30/5. |
| `3B848C…3B93C4` | Set the two desired grips at `108…11C`, using the steering matrix and gesture adjustments. Update hands, feet, knees and heels. Velocities are `0A8/0C0` (grips), `0D8/0F0` (feet), `1DC/1E0` (knees), `1D4/1D8` (tilt). Hip roll `R[B4]` follows `u × clamp(150 × profile[10] − 21, 0, 25)` degrees. |
| `3B9484…3B971C` | Head pitch follows `1F8` at 16/8 through `3B9538`. [Lean and twist](rider-lean.md) apply damping 40 after the drives at `3B7668…3B76D0`. Head level follows `clamp(−R[28] × profile[04], ±30°)` at up to 60°/s. |
| `3B97BC…3B9B50` | Drive `218/21C` toward bounded `220` at 25/10. Add the frame pitch delta to `224`, decay it at 25/10 and limit to ±10°. Limit the sum to 50° for ordinary riding. Add the roll delta to `244`, decay at 256/32 and cap its magnitude by `clamp(abs(R[28])/3 − 5°, 0°, 5°)`. Add `23C` to obtain lean. |
| `3B9BD4…3BA27C` | Update [gesture and approach timers](rider-gesture.md) using the nearest eligible bike, acceleration, controls and bank. Remember the previous gesture. |
| `3BA280…3BB014` | The [look path](rider-gaze.md) uses the point at `F+638`, gesture and motion. Follow the computed 3-vector `13C` into `R[C0]` at 400/40 (`254/258/25C`). Retain gear and velocity, and the signed shift `u` at `280`. Normal hand turns in both slots are 0.5. |

The `02` observation links the [speed-dependent control](physics.md#a-speed-dependent-mode)
to both aerodynamic changes and the tucked **posture**. Do not use the
interpolated tucked fraction as the simulation flag. The follower and the
record respond later.

### Stopping and backing up

The [native producer](../../src/tt/rider_pose.cpp) implements the primary
standing path. Keep one set of spring histories per bike across ticks.
Drawing a second view must consume the existing pose. During the countdown
the lap clock is stopped, but both riders update. Reset their histories
after a relocation.

- `3B26B8 → 2FE518` tests bit 0 of `F+69D`. The latch differs from a
  fresh comparison of absolute speed with a threshold. `3D76B4` signs
  `F+5E0` for reverse. At rest the torso pitches forward 5°, switching
  to 20° when backing up at 1 km/h or faster. Lower the raised seat by
  35 mm. The ordinary seat springs use 306.25/35. Tuck moves the seat
  back 5 cm with gains 25/10. Elbow targets are 0.1 at rest and 0.15 in
  the tuck.
- `3D14B8` advances `J+268` by speed capped at 5 km/h times `dt`.
  For the normal walking path set `a = clamp(3.6 × |F[564..56C]|, .5, 1)`.
  The stride length `L` is `.35 × a` m. Its lift coefficient `H` is
  `.1 × (2a − 1)` m. Wrap distance by `2L`. `3D13C0` computes the
  fractional phase `t` of distance divided by `2L` with a half-cycle
  offset for the left boot. Use the following offsets in local space.

| Phase | Y | Z |
|---|---|---|
| `0 ≤ t ≤ .25` | 0 | `−2Lt` |
| `.25 < t ≤ .75` | `H(t−.25)(.75−t)` | `L(2t−1)` |
| `.75 < t < 1` | 0 | `2L(1−t)` |

Start with the peg's X, peg Y plus 30 mm and the corrected seat Z. Add
the step, transform through the tilted bike and project vertically to
the runway (`34B590`). Transform the result back. Add 50 mm up and
50 mm out, then the step again. `3B5F68` adds a further 25 to 80 mm
outward, interpolated linearly between heights 160 and 190 cm. Filter
each coordinate independently at 400/40. When backing up without rear
brake, the second boot joins the first. Rotate the pelvis by half the
angle from the seat to the stepping left foot in plan view. Limit the
angle before halving to ±10° with one foot or ±25° with both.

`3B4010` uses the **previous** cranium and pelvis. Measure the direction
from pelvis to cranium about the skull's forward axis relative to
vertical. Negate the signed angle, multiply by profile `04` and clamp
to ±20°. A 100/20 follower supplies `R+B8`. The gaze vector itself
comes from `2F54E8`, `3BA40C` and `3BA8BC`. In a start hold use the
steering branch. In reverse the ordinary shoulder check uses 60°.
For the normal pitch range multiply the target azimuth by 0.6, form
`(−10 sin φ, −2, −10 cos φ)`, rotate by negative record roll about Z,
then −10° about X. Follow the vector at 400/40. The spring for `R+BC`
has a separate angular velocity limit of 60°/s.

[standing_pose](../../tests/test_ride.cpp) runs two TMAX RMs at Laguna
Seca from placement, with no input. It checks both boots, pelvis twist,
horizontal gaze and head correction independently per slot at 342 hold
updates (258 ticks remaining) and 85 free updates after the 600-tick hold.
These compare to sampled records, with tolerances of 0.6 mm at the boots,
0.0006 rad for the pelvis, 2 mm at the gaze target and 0.02 rad for head
correction. They do not assert a bit-exact producer. The separate solver
tests below start from an already authored record. Shift gestures, special
looks, other riding styles, extra motion under load, state transitions and
full detachment still require more coverage.

## From record to targets

The following is the contract of [rider_targets](../../src/tt/rider_targets.h).
The record vectors are packed triples, 12 bytes apart. Transform points
and directions separately. Define `flip(x,y,z) = (−x,y,−z)`,
`rot = from_euler(R[20],R[24],R[28])`, `q = rot × (0,1,0,0)` in
quaternion notation and `world(v) = rotate(q,v) + R[14:1C]`.

| `R` | Meaning and operation |
|---|---|
| `00` | Right grip side `saturate(0.5 + 0.5 × R[00])`. Left side stays at 0.5. |
| `2C` | Seat `s = flip(point)`. |
| `38 / 44` | Grips `g = (−x, y+0.015, −(z−0.020))`. Use `world(g)`. |
| `50 / 5C` | Foot locations `world(flip(point))`. |
| `68 / 74` | Palm directions `rotate(q,flip(axis))`. |
| `80 / 88 / 90 / 98` | Paired elbow, shank-in, heel tilt and knee controls. Clamp fractions to [0,1] and heel tilt to ±π/4. |
| `A0 / A4 / A8` | Head pitch, lean limited to ±π/4 and additional forward pitch. |
| `AC / B0 / B4` | Spine twist, pelvis twist and pelvis roll, each limited to about ±54°. |
| `B8 / BC / C0` | Additional head turn, head-up correction and local look target. Use `world(flip(look))`. |
| `CC / D8 / E4` | Pelvis and chest offsets in the solver frame and a separate world Y displacement. |
| `F0 / F4` | Left and right hand turns, each in [0,1]. |
| `100 / 104` | Spine extension and maximum stretch. In the right-turn sample these were 0.92 and 0.95. |

Let `T` sum pelvis, lower spine, middle spine and scapula lengths,
and `A` sum left upper arm, forearm and hand lengths. `3D8018` bounds
forward pitch using the hand midpoint in Y and the larger Z.

```text
y = (gL.y + gR.y) / 2 - s.y
z = max(gL.z,gR.z) - s.z
d = sqrt(y² + z²)
a = (d² + T² - A²) / (2 d T)
lo = asin(abs(z)/d * a - abs(y)/d * sqrt(1 - a²))
hi = atan2(z,y) - 20 degrees
pitch = min(lo + R[A8], hi)
```

Use the order and PS2 arithmetic in the native function for exact comparisons,
including the two subtractions of π/2 in `lo`. The forward axis is
`h = (0,−sin(pitch),cos(pitch))`. Rotate `(0,cos(pitch),sin(pitch))`
about `h` by the lean to get `dir`. Put `p = s + R[CC]`. The chest
starts at `world(dir × T × R[100] + R[D8] + p)` plus world Y displacement
and is capped at distance `T × R[104]` from `world(p)`. Its forward
reference is `rotate(q,−h)`. Head up is obtained from
`(sin(−R[BC]),cos(−R[BC]),0)` by an X turn of
`−π/4 − R[20] + R[A8]` then `rot`.

## From targets to bones

The [native solve](../../src/tt/rider_solver.cpp) spells out singularity
guards, branch order, side signs and exact constants. Keep every frame in
world space until the mesh binding stage.

- **Spine.** Rotate pelvis around the frame's Z by negative pelvis roll.
  Fit the three-link spine to the chest with two equal bends. Take the
  smaller valid cosine root, use the folded configuration when infeasible,
  then distribute the twist. Apply a quarter of the horizontal gaze change,
  limited to ±20°, to the scapula and half of that to the middle spine.
- **Arms.** Project the neutral clavicle endpoint through the scapula's
  matrix with the signed length directly in X. Multiplying a unit axis
  by the length can change a low bit on EE. Clavicle angle in degrees is
  `18 × saturate(max(0,2r−1) + 0.3(elbow−0.5) + 0.05(gripSide−0.5))`
  with `r` the clamped squared fraction of arm reach. Form the elbow
  bend in the clavicle frame. TT uses `(0,−√½,−√½)` as the second
  neutral arm axis. Use the actual word `BF3504F6` for each component.
  First solve to the grip with the hand extending the forearm. A positive
  turn blends the hand toward the palm, rolls it, then solves again to
  the corrected wrist. The second solve has a 2 cm soft zone. Limit
  joint bend to at least 5°. Share twist with the forearm and upper arm
  with different weights on each side.
- **Legs.** Resolve each hip independently. Rotate the local knee plane
  by the side-signed knee fraction times π/2. Solve the thigh and shank
  to the individual foot. Apply the shank bias around the leg, carry it
  through to the boot, then apply heel roll and tilt.
- **Neck and head.** Normalize the gaze ray in world space before the
  inverse neck transform. Limit the forward cone to 81°. Fade yaw between
  squared horizontal lengths 0.01 and 0.05 and cap its range by the
  factor 0.75. `3E1D00` limits pitch to about ±54°. Use `44EF28`'s
  quaternion product order, including the negative pitch sign, for
  head leveling and final orientation. Apply `R[B8]` around the solved
  neck direction last.

## Checks

### Continuous riding

[ttfallcheck](../../tools/rider_step.cpp) steps the TT conductor and
the same [rider controller](../../src/tt/rider_state.cpp) used in the
game. Both use the original bike and driver updates. After initialization
no pose, timer, random draw, joint or spring from TT corrects a native
result. A raw-word mismatch fails the check.

- `--alignment` compares `44F488` with the shared GT4R plane
  alignment. It sweeps 65 orientations at four tilts spanning
  underflow in the squared rotation axis. See the
  [arithmetic findings](floats.md#removing-compensation).
- `--dimensions` runs `3CC950` with the real options, an isolated model
  and test bind matrices. Heights 159 through 191 exercise the two clamps
  and every supported centimetre. All 14,256 comparisons passed, including
  both pelvis and scapula joint offsets.
- `--seated` on a running snapshot imports the initial rider and its
  measured dimensions once. This accommodates differences between the
  saved emulator's arithmetic and the interpreter. Four Tsukuba slots
  each passed 1,200 updates and at least 396,000 comparisons including the
  alternating full and transported poses. The two-player Laguna Seca
  countdown passed 280 updates on the first slot.
- When `J+10` is set, the check independently rebuilds the fit from
  height, bike, style and geometry on both sides. It runs `3AF120` and a
  forced `345740` before the first ordinary tick. In the FTR Challenge
  both riders were already moving. Each passed 45,440 comparisons over
  130 ticks. Their first update used the bike velocity, retained the
  placed angles and zeroed seat velocity.
- `--place` forces that path on a running grid. The optional last argument
  stages a form with `3826E0` on the reference and the native preset on
  the other side. With forms 3, 2, 0, 1 on slots 0 through 3, all
  Tsukuba slots passed 1,200 updates. Dirt passed through 1,500 on slot 0
  and through 1,600 on Laguna Seca. This tests selected states, not every
  transition or every user slider combination.
- The [Fuji check](fall.md#continuous-native-fall) continues through a
  detached rider and a timed return. [Session tests](../../tests/test_session.py)
  also check the standalone simulation separately.

```sh
build/ttfallcheck "$TTR_DISC" "$FTR_RAM" --dimensions
build/ttfallcheck "$TTR_DISC" "$FTR_RAM" --alignment
build/ttfallcheck "$TTR_DISC" "$FTR_RAM" --seated 130 1
build/ttfallcheck "$TTR_DISC" "$TSUKUBA_RAM" --seated 1200 3
build/ttfallcheck "$TTR_DISC" "$TSUKUBA_RAM" --place 1200 0 3
```

### Individual producers and fitted poses

Use the [private state series](physics.md#observations). For the three
steps of `right`, pass the extracted `eeMemory.bin` of each capture.

```sh
build/ttdiff --rider "$RIGHT0" "$RIGHT1"
build/ttdiff --series --rider "$RIGHT0" "$RIGHT1" "$RIGHT2" "$RIGHT3"
build/tttrace "$RIGHT0" 600
build/tttrace --csv "$RIGHT0" 600 > "$PRIVATE_DIR/turn.csv"
python3 tests/test_diff.py -v
python3 tests/test_trace.py -v
```

**Original execution.** [The rider harness](../../tools/tt_rider.cpp)
executes `32EF68`. It substitutes only the hardware clock at `504A80`.
The four VU rotation calls use the original microprogram in the supplied
image at `618580`. Its first `138` bytes match VU0 micro memory in the
capture (CRC32 `42F7C677`). This support is specific to those four calls,
including their lower instructions, delay pairs and immediates. Other VU
programs are outside this check. The default `ttdiff` still skips the
auxiliary call for comparison with the earlier measurements.

**Native arithmetic against TT instructions.** At `3D8400` read the
riding record and fixed bone dimensions, ignoring previous solved poses.
Compare 56 input and target words at `3D9E98`. Check 140 output words
(20 positions and 20 quaternions) at `381428`. For five series, two
slots and three steps, each of the isolated and uninterrupted tests gave
1,680/1,680 target words and 4,200/4,200 bone words equal bit for bit.
This isolates the solver from any errors in the motion that built `R`.

**Interpreted steps against PCSX2.** Compare the active skeleton in the
computed state with the same buffer and mode in the next observed state.
Use the maximum Euclidean position error and `2 acos(abs(dot(q1,q2)) /
(length(q1) × length(q2)))` for the angle. Each row covers 300 transforms,
2,100 scalar words. The second slot in this time trial is no substitute
for a racing opponent.

| Steps | Slot | Bit-exact words | Largest position error | Largest angle error |
|---|---|---:|---:|---:|
| Reload each | Player | 806 | 0.08164 mm | 0.000257 rad |
| Reload each | Second | 866 | 0.12901 mm | 0.000305 rad |
| Three in sequence | Player | 787 | 0.08164 mm | 0.000257 rad |
| Three in sequence | Second | 855 | 0.12901 mm | 0.000305 rad |

**Longer stress test.** [tttrace](../../tools/trace.cpp) runs 600 steps
without refreshing external input, starting separately at `right0`,
`left0`, `coast0`, `hbrake0`, `scoot0` and `fall1`. A turn can lead to
a fall during this test. The five falls and five recoveries produced 360
detached calls and 6,850 seated solves across both slots. Counts include
extra solves at transitions. All 383,600 target words and 959,000 bone
words agreed. A previous unit-axis multiply caused 59 faulty poses.
The direct length placement above eliminated those differences.
`--csv` sends samples to stdout and the summary to stderr. The
[regression](../../tests/test_trace.py) checks the call counts and both
comparisons. There are no intermediate PCSX2 observations in this test.

**Four-bike race.** At [Tsukuba](race-validation.md#independent-native-substitutions),
each bike ran the seated solver 4,900 times in 9,800 steps. All 2,744,000
seated transform words matched after correcting the multiplication order
of the neck nod at `3DCE7C`. Use the normalized gaze ray as the first
dot-product argument. All 2,744,000 transform words from the 19,600
reduced updates matched independently at `3458C0`.

**Boundaries.** The seated solver and pose transport are independently
implemented. TT still supplies the evolving riding record in those
comparisons. The [detached-body checks](fall.md#independent-implementation-checks)
cover the individual segments and contacts. A moving mesh also needs the
model-specific bind transforms,
equipment, helmet attachment, fork and suspension callbacks. Check the
finished skin against reference images once those draws exist.
