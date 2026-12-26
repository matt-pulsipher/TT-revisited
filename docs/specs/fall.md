# Falls, detached riders and recovery

**Keep two simulations.** The [bike](physics.md#8-contact-suspension-and-recovery) changes its road probe,
steering and recovery timer. The [motorcycle collision pass](opponents.md)
also sweeps model points across the course. The detached rider has a separate articulated
body. Putting the rider on the fallen bike's saddle every frame loses the
fall, slide and return to the riding pose. Conversely, feeding the sum
of the body masses into the motorcycle changes its handling.

Use the [US executable and conventions](physics.md#3-live-records).
Hexadecimal offsets below are relative to `J = B+A10` for the first
seat, `D = J+C60` for its dynamics and `R = J+310` for the riding record.
Add `1D80` per seat to `J`. All measurements use the US 1.00 release.

## GT4 comparison

The US GT4 image has no identified counterpart of this solver. GT4
Online already includes `DynamDoll::GroundDetector` and
`DynamDoll::WallDetector`, and the associated code. These comparisons
establish implementation lineage. They do not establish that a car
race calls the motorcycle path. See [the program comparison](../ENGINE_CHANGES.md).

| TT | Online | Function and code evidence |
|---|---|---|
| `3B0F80` | `24DBB0` | Riding-record producer, 41,384 vs 41,336 bytes. Do not replace it as a unit. |
| `3BBDC8 / 3BBE08` | `2589C8 / 258A08` | Dispatch and update, 60 and 2,064 bytes. The wrapper changes two transfers. The update also relocates the detector tables. |
| `3C4A80` | `25D5C0` | Eleven bodies and head geometry. Same 1,216 bytes apart from 22 direct transfers. |
| `32FBB8 / 32FCA8` | `2608F8 / 2609E8` | Reset and import. Same apart from one and two transfers respectively. |
| `335FC8 / 3375D8` | `266D08 / 268318` | Substep loop and force pass. Transfers and static vector addresses move. |
| `3C5B68 / 3C5D30` | `25E6A8 / 25E870` | Resolve and integrate. Only four and two transfers differ. |
| `3C6110 / 3C62C0 / 3C6828` | `25EC50 / 25EE00 / 25F368` | Joint, sustained contact and impact. Only two, seven and ten transfers differ. |
| `331240 / 332208` | `261F80 / 262F48` | Joint corrections and skeleton update. The latter also relocates a negative zero constant. |
| `338B38 / 338CA8` | `269878 / 2699E8` | Deepest corner and whole-skeleton translation. Only two and one transfers differ. |

## Dispatch

1. Use [the fall decision](physics.md#fall-and-recovery) at `2E57F0`.
   The 72-tick timer belongs to `F+69E`. Input clearing happens at
   `2F9510`. The model update runs later in the step. Observe the
   old bone buffer before flipping its parity.
2. On detachment the producer retains a `6A0`-byte skeleton in `J+590`.
   `3B2150` constructs `D`. At `3B21D0` give `32FBB8` the launch
   velocity and spin triples, identical for all 11 segments. Zero both
   accelerations, force, torque and contact flags. Start `D+10D8` at
   signed −1, `+10E0/10E4/10E8` at zero, `+10EC` at −1, `+10FC` at
   zero. A [seated wall hit](rider-clearance.md) sets `J+1D34`
   (the same address as `D+10D4`) to 1, skipping the style draw.
   A zero descriptor at `+10D4` chooses 2, 3 or 4 by a unit draw
   with cuts at 0.3 and 0.6. Another draw makes `+10F0 = 0.5 + 0.25·u`.
   `3B2578…3B25A4` writes the number of substeps at `+10DC`. It is **3**
   for a field smaller than three with the base seat's `+3B28` clear,
   **2** otherwise. The case with three was exercised at Fuji.
3. The selected falling path writes `J+1D68=2` at `3B27A8`. Mode 3
   is retained when already active and can suppress `+1D74`. Do not
   infer detachment from low speed or buffer parity alone. Preserve the
   previous road plane `J+C2C…C38` in `J+C3C…C48` and refresh the
   current plane and contact reference `J+C4C`. The actual detectors
   are `GTGroundDetector` and `GTWallDetector`, tables `5D6FF0 / 5D6FD8`.
4. At `345820` the detached work has returned. `3BBDC8` calls
   `3BBE08(J,B)` and copies the result from `J+590` to the supplied
   display skeleton. `3C7818` links the skeleton via `D+10D0`. Before
   integration, `32FCA8` imports 11 origins and rotations. The head is
   a separate sphere attached to segment 2. `32FD80` turns the cranium
   point with local displacement (0, 0.075, 0) into a shoulder-local
   offset at `D+1080`. `3C53C0` reconstructs the world center. Its
   radius at `D+1090` is 0.08.
5. At `3BC3C0` supply the simulation interval to `3C7848 → 335FC8`.
   The recorded settings, in order, are maximum linear speed 100 km/h
   converted to m/s, maximum spin 9.42478 rad/s, linear drag 0.35,
   spin drag 5, and two pairs of friction 0.2 and restitution 0.012.
   They come from the options returned by `4172F0`, at `+1F0, +1EC,
   +1D4, +1D8` and `+1CC, +1D0` twice. The call also receives the
   fallback plane, wall and ground records. Use the base seat's
   `+3B28` and grid count to select the detector detail flag.
6. Export segment zero's position and orientation through `32F710`
   and `32F7A0`. Velocity, acceleration, spin and angular acceleration
   use `32F740/770/7D0/800`. At `3BC444` a signed distance of **at
   least 5** from the stored plane clears `J+1D70`. The returning-pose
   path uses `3BB158`, the time at `J+294` and the saved orientation
   and origin at `J+2D8/2E8`. Where the blend is active, reduce
   `R+E8/EC` by `5·dt` with a lower bound of zero. `3E54B0` blends
   the solved and alternate skeletons for positive
   `J[294]·float(3EAA7EF9)` in the blend interval. Do not start this
   blend on the first falling frame.

## Body parameters and ordering

Each segment occupies `180` bytes at `D+180·i`. The body origin equals
the selected bone's world position plus its rotated center offset.
Keep the bone orientation. Table dimensions are in meters. In the
paired rows the positive X displacement belongs to the first member.

| i | Bone index and region | Mass | Contact half-size | Offset from bone | Inertia half-size |
|---|---|---:|---|---|---|
| 0 | 0 pelvis | 20 | .15, .15, .085 | 0, .05, −.05 | .175, .45, .125 |
| 1 | 8 middle spine | 15 | .10, .15, .085 | 0, .10, −.05 | .175, .45, .125 |
| 2 | 9 shoulder plate | 15 | .15, .125, .085 | 0, .10, −.05 | .175, .45, .125 |
| 3, 4 | 10, 12 upper arms | 5 | .15, .05, .085 | ±.15, 0, −.05 | .30, .075, .075 |
| 5, 6 | 11, 13 forearms | 5 | .20, .05, .085 | ±.20, 0, −.05 | .30, .075, .075 |
| 7, 8 | 1, 4 thighs | 8 | .075, .20, .085 | 0, −.20, −.05 | .15, .45, .15 |
| 9, 10 | 2, 5 shanks | 5 | .05, .25, .085 | 0, −.25, −.05 | .15, .45, .15 |

The total is 96. The bike setup's 70 kg addition is a different input.
`3C47D8` halves the three full contact dimensions. `3C4D90` onward
**replaces** the initial inertias. For the final half-sizes use
`Ix=m(y²+z²)/3` and permutations, then multiply the cofactors by
`1/((Ix·Iy)·Iz)`. Taking three reciprocals individually can change
the last bit. [Body::segment](../../src/tt/rider_fall.cpp) preserves
the actual stored constants.

| Relative to segment | Fields |
|---|---|
| `00 / 10 / 40` | Mass, local tensor and inverse tensor. The matrices have 9 consecutive floats each. |
| `70 / 80 / 90 / A0` | Accumulated force, center of mass, linear velocity, acceleration. |
| `B0 / C0 / D0 / E0` | Torque, quaternion XYZW, angular velocity and angular acceleration. |
| `F0 / 110 / 130` | Box half-sizes and two sets of eight contact flags. |
| `160 / 170 / 174` | Center offset, signed tag initialized to −1 and flag initialized to zero. |

## Substeps and contacts

`335FC8` returns early with a null skeleton or state `D[10D8] ≥ 2`.
It records the old relative pose through `330FE8`. The main contact
passes are `333E88 / 334158` for finding support on a segment or the
head and `3343D8 / 3347E8` for response. For each substep, include
gravity, resolve previous force accumulators, evaluate contacts,
run `3375D8`, resolve again, integrate, then clear accelerations and
corner flags. Keep the corrections from `334BD8` and `331240` in
order before the next pass. Increment `D+10E0/10E4` by the substep.
The body-to-skeleton stage uses `332208 → 3E56D8`, with final
reprojection and penetration checks. The associated [source](../../src/tt/rider_fall.cpp)
implements the following individual operations.

Let `r` be a local contact point and `n` a unit normal in that same
frame. `Q` turns local to world. Transform linear and angular velocity
and acceleration into local coordinates using the conjugate quaternion.
Use `×` for cross products here.

```text
vpoint = v + ω × r
apoint = a + ω × (ω × r) + α × r
t      = −(vpoint − n·dot(vpoint,n))
t      = zero if dot(t,t) < 1e−5, otherwise normalize(t)

support      = (−n·dot(n,apoint)) · load
contactForce = support + t · (length(support) · friction)
worldForce  += Q(contactForce)
worldTorque += Q(r × contactForce) · momentFactor

denominator = inverseMass + dot(n, (inverseInertia · (r × n)) × r)
impulse     = −(dot(vpoint,n) · (restitution+1)) / denominator
combined    = n · impulse + t · (friction · impulse)
worldV      = Q(v + combined · inverseMass)
worldSpin   = Q(ω + inverseInertia · (r × combined))
```

The support and impact blocks have separate gates. Skip an impact
when `abs(denominator) < 1e−5`. For a joint force `g` in world
coordinates (`3C6110`), use `arm=Q(r)` and add `arm × g` to torque.
When `dot(arm,arm) ≥ 0.0001` add only `unit(arm)·dot(unit(arm),g)`
to force. Resolve force by multiplying by reciprocal mass, and torque
by turning it into local coordinates, applying the inverse tensor
and turning back. Add both to accumulated acceleration and zero the
two force accumulators.

For interval `h = dt / D[10DC]` apply `a -= v·drag`, advance
`v += a·h`, limit the length if the cap is positive, then advance
position with the **new** velocity. Do the same for spin and its
drag. Left-compose the incremental axis-angle turn from updated
`ω·h`, using identity for lengths at most 0.0001. Do not renormalize
at this boundary. For a ground plane, `338B38` starts at zero,
tests all eight corners with index bits 1, 2 and 4 negating local
X, Y and Z, and keeps the most negative signed distance.
`338CA8` translates the whole skeleton along the plane normal.

The signed state starts at −1. The settling check at `336588` waits
until the state time exceeds 0.75 seconds, tests the first three
segments for support and speed, and tests a rotated axis against
world up. State 0 resets the state clock. It raises the damping to
at least 5 and reduces the spin multiplier toward 0.025. At 0.5 s in
state 0, the caller flag selects 1 or 2. On the `fall1` run state 0
started with timer 13. It had only reached 0.206 s by timer 1. The
separate motorcycle reset ended that sequence before state 2.

## Paused emulator check

The historical [Fuji run](physics.md#observations) used full left and
throttle, advancing one frame at a time and waiting at least 40 ms per
frame. Each observation read both pose buffers and used the selected
one. The conductor clock had to stay unchanged during the read. The
simulation received no further rider coordinates after the start.

For the offline comparison, use the raw `fall1.ram` start and the saved
`fsteps145.csv` observations.

```sh
build/tttrace --rider-csv "$FALL_RAM" 145 > standard.csv
python3 tools/race_compare.py fsteps145.csv standard.csv
```

The first continuous-speed recording captured an already-reset position
with the preceding clock, causing an apparent 17.37 m error at step 108.
The paused run recorded all 145 steps for both slots. A separate run
gave the same values over the first 139. The player entered mode 2 at
step 37, counted 72 down to 1 through step 108 and reset on step 109.
Both calculations matched every timer, mode and buffer selection.

| Maximum error, player | Standard PS2 model | [PCSX2 rounding control](race-validation.md#arithmetic-control) |
|---|---:|---:|
| Horizontal bike position | 0.14904 m | 0 |
| Bike roll | 0.25254 rad | 0 |
| Worst bone position, attached | 0.04871 m | 0.00000214 m |
| Worst bone angle, attached | 0.10862 rad | 0.00000360 rad |
| Worst bone position, detached | 0.51026 m | 0 |
| Worst bone angle, detached | 1.02713 rad | 0 |

All 8,990 recorded bike values matched in the rounding control. So did
all 10,080 detached transform words. 117 of 10,220 attached player
transform words differed in the first five frames. The second slot's
transforms all matched. The [regression](../../tests/test_race_compare.py) checks the standard model.
A pose here means the active world-space skeleton before skinning.

## Independent implementation checks

[tt_doll.cpp](../../tools/tt_doll.cpp) reads the inputs at each operation,
predicts the output and compares raw words on return. In the [six Fuji
runs](physics.md#native-phase-comparisons) there were five initializations,
360 detached updates and 11,880 segment integrations. These included
1,078 support calls, 2,053 impact calls and 627 negative corner results.
All 1,342,386 checked words matched. Reproduce the coverage with
[the trace test](../../tests/test_trace.py).

### Continuous native fall

The earlier operation checks read fresh input at each call.
[ttfallcheck](../../tools/rider_step.cpp) keeps its own state from the
first seated tick through recovery and the next 192 riding ticks. It runs the US conductor on
a disposable copy of a Fuji memory image. The [game rider](../../src/tt/rider_state.cpp)
receives the motorcycle's position, orientation, speed and timer. Original
forces, joint rotations, animation samples and post-launch velocities
never feed back into that rider.

1. Seed the existing seat history and random word once. On each seated
   tick check [velocity and spin](rider-velocity.md) and the foot and
   angle draws. Each subsequent seat shift, boot target, knee angle,
   gesture and spring comes from the native update. At `3B1AF4` check
   the native fitted skeleton against the original launch input.
2. On the first positive `F+69E` tick, [launch](rider-launch.md)
   with the previous pose. Query the ground below the old rider origin
   at `3B2844`. Starting with the next tick use the last pelvis body
   center. `3BC228` separately retains the motorcycle X and Z. There is
   no extra frame between launch and the first detached integration.
3. [Doll::advance](../../src/tt/rider_doll.cpp) imports the displayed
   skeleton, runs the [joint forces](rider-joints.md), [contacts](rider-contacts.md)
   and [constraints](rider-constraints.md), [reassembles 20 bones](rider-writeback.md),
   resolves [wall interference](rider-walls.md) and applies final ground
   clearance. The head is attached to the scapula. A deepest head contact
   sets `D+10FC` for the next tick. Detailed wall checks visit the head
   and individual segments. The reduced path starts at the pelvis.
4. Once the previous state permits rising, `3BB158` aligns the first
   resting pose with the support plane. The native [clip reader](rider-clip.md)
   evaluates `pit/getupTEST` at the incremented time. [GetUp](../../src/tt/rider_getup.cpp)
   uses the old time for the blend factor. A weight of zero therefore
   still samples a clip. The blended skeleton enters the next tick.
5. Compare raw words for all 11 bodies, the head offset, flags, clocks,
   road plane, triangle, rider origin, visibility, 20 world positions
   and rotations and the sampled 3×3 matrices. A mismatch fails the
   test even if the pose looks plausible.
6. At tick 108 the automatic return calls `3AF120` again. In the
   [standalone session](../../src/tt/race_session.cpp) rider placement
   runs immediately after relocation, before controls and
   physics. It produces a forced pose without consuming a spring step.
   `345630` calls `3458F0` twice. This preserves which pose buffer
   is active. Advance the new rider once before the race callbacks. The same order
   applies to the replay, ghost and photo look-ahead.

| Fuji `fall1` case | Riding ticks | Detached ticks | Substeps per tick | Recovery samples | Words | Differences |
|---|---:|---:|---:|---:|---:|---:|
| Original small field | 228 | 72 | 3 | 12 | 113,031 | 0 |
| Same field with `J+3B28=1` staged at separation | 228 | 72 | 2 | 20 | 114,479 | 0 |
| [Staged wall sweep](rider-clearance.md), style 1 | 229 | 71 | 3 | 16 | 113,613 | 0 |

The second row changes one option in both implementations. It tests
the other branch under controlled conditions. An actual four-bike
pileup, another track's walls and the full range of recovery clips
require separate observations. A single Fuji fall does not exercise
every collision branch.

```sh
build/ttfallcheck "$TTR_DISC" "$FUJI_RAM" --through 300
build/ttfallcheck "$TTR_DISC" "$FUJI_RAM" --wall 300
build/ttfallcheck "$TTR_DISC" "$FUJI_RAM" --reduced 300
python3 tests/test_session.py -v Session.test_falling_rider
build/tt_ride_test "$TTR_DISC" recovery
```

`FUJI_RAM` is the 32 MiB `eeMemory.bin` from a private pre-fall
`fall1.ram`. The Python check reads that file under `TTR_STATES`.
The last command needs only the disc. It stages the separation timer
on a fitted motorcycle at Tsukuba for fields of one and four. It checks
rejoining and restores a session checkpoint mid-slide to reproduce
the remaining poses without separately saving a display model.

### Game, playback and photos

[Session](../../src/tt/race_session.cpp) advances a seat once per simulation step.
[Replay checkpoints](../../src/game/playback.cpp) retain the rider, tuck
camera, brake lamp strength and instrument script state. The seek host
runs the same steps even without rendering. A [ghost](../../src/game/ghost.cpp)
keeps its own course, bike and seat at the lap boundary. A fallen rider
has an independent shadow anchor and visibility. A seated rider can
trigger a motorcycle fall via `3BB810`. Detached body contacts act on the
rider and do not apply a return impulse to the motorcycle.

[Film](../../src/game/photo.cpp) uses GT4R's figure writer with identity
axes for world-space poses. The local `TTF2` driver payload appends
visibility, separation and a 952-byte figure to the `TTF1` bike and
riding record. Existing `TTF1` shots still use the seated solver.
For [J-5](physics.md#the-second-fuji-slalom) the same flags and
figure for the second seat travel in GT4R's co-driver (`NAVI`) slot.
Both exposures are required when that slot is present. A legacy
negative without it still develops with the driver alone. These
extensions are specific to the port. The tandem film test takes a
picture from Theater, reopens the film in Photo Lab in a separate
process and checks that both seats survived development.

## End of recovery motion

`3BBE08` (Online `258A08`) saves the previous `J+294`. `3BB158`
advances the get-up motion through `3F1200 → 3F0FA0` (Online
`2D1D30` for the sequence step). The single held entry in the US
`pit/getupTEST` starts at zero. At its end `3F18E8` clamps the time.
`3F10D8` subtracts the tick length times the float with bits
`3A83126E`. This is separate from the [clip evaluator](rider-clip.md),
which wraps at the exact end.

`3BC0C0` compares the absolute change against the step times
`3C23D70A`. Below that threshold the function leaves the prior
skeleton and body in place. In the neutral [FTR foul](standalone.md#after-the-verdict)
the clip goes from 2.683331 to 2.6833167 at tick 711. The small
backward step passes this test. The detached rider holds its pose
while the motorcycle and opponent keep moving. The earlier automatic
reset fixture ends before this branch. [A focused test](../../tests/test_fall.cpp)
also checks the held sample, clock and hand position.

