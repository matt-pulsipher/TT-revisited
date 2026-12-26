# Tourist Trophy vehicle physics

**TT runs a GT4-family race step with an active motorcycle controller.** At
speed the rider requests a bank angle. A feedback loop changes the bike's
roll rate, another state follows the rider's movement, and the handlebar
responds to tire force, bank and wheel spin. The bank also changes tire force
and suspension contact. The resulting wheel loads and gyroscopic terms feed
the **next** roll calculation. A port that steers the front wheel straight
from the pad will miss this loop even with the right engine, tires and mass.

This is the counterpart to [GT4 vehicle physics](../../engine/gt4r/docs/specs/physics.md).
Use the [engine comparison](../ENGINE_CHANGES.md) for build identification,
function matching and changes outside the simulation. The [catalog](../PHYSICS.md)
covers the parts on disc. The [Fuji road tests](../REFERENCE.md) cover what
appears on screen.

- [1. Evidence and scope](#1-evidence-and-scope)
- [2. Race step](#2-race-step)
- [3. Live records](#3-live-records)
- [4. From parts and model to a bike](#4-from-parts-and-model-to-a-bike)
- [5. Controls and steering](#5-controls-and-steering)
- [6. Lean and roll](#6-lean-and-roll)
- [7. Forces and drivetrain](#7-forces-and-drivetrain)
- [8. Contact, suspension and recovery](#8-contact-suspension-and-recovery)
- [9. Checking the original step](#9-checking-the-original-step)
- [10. Porting and remaining checks](#10-porting-and-remaining-checks)

## 1. Evidence and scope

Addresses throughout are hexadecimal EE virtual addresses in **Tourist Trophy
US SCUS-97502 v1.00**, boot CRC `FF9C0E93`. Offsets and bit masks are hex.
Other numbers are decimal. Rates are per second, angles in radians unless
marked, speeds in m/s unless marked. Names for fields and functions are
descriptive unless supplied by runtime type information (RTTI).

**Code** means a read of the loaded R5900 instructions, including branch
delay slots, data accesses and callers. The underlying program was available
as an image of the owner's loaded game. The analysis starts at startup and
the conductor's virtual table, follows setup and the race call graph, then
checks the paths against GT4 US 1.01 and Online Public Test US 1.00. A
match in the mapper alone does not establish a rule. No original program
or listing is included.

**Observed** means a value in a PCSX2 race state. **Step check** means an
original routine ran in the pinned GT3 R5900 interpreter starting from
that state, with two substitutions described in section 9. **Equation
check** means an independent prediction from the previous state, without
using the interpreter's outputs. All other descriptions below are code
findings. Provisional interpretations and gaps are called out explicitly.

The measured path is Arcade Time Trial, Free Run conductor, slot 0. The
interpreter executes TT instructions. The existing native `ttphysics`
tool reads the catalog and estimates geometry and gearing. The separate
[native setup](setup.md) converts stock equipment, specs and race
parameters. For the native race implementation and its current coverage, see
[the game guide](../GAME.md#how-tt-differs-from-gt4r) and [implementation map](../ENGINE_COVERAGE.md).

## 2. Race step

`0x33C1C8` calls `0x2F2140(C, 0)` at `0x33C2B0`. A second caller
`0x3A2CC0` supplies 1 and can skip the player. The outer routine runs a
**phase across eligible slots** before moving to the next phase. In the
measured two-slot time trial the two input calls precede both steering
calls. Finishing one rider's entire frame before beginning the second
would change what collisions and opponents see.

### Time

- The constructor `0x2F0218` starts the time scale at 1. With the scheduling
  mode byte `C+20A24` set, subtract the scale from the accumulator `F+470`,
  check against `−0.5 × scale`, and use `1 − scale` for a due slot. The loop
  can return without a full step. The captured Free Run mode byte is zero
  and bypasses that gate.
- `0x30DBD0` stores a step factor at `F+464`, seconds at `F+468` and an
  inverse at `F+46C`. Seconds use the single-precision constant `3C888888`
  times the factor. The inverse uses 60 divided by the factor. Observed
  values were 1, 0.01666666567 and 60. A nominal 60 Hz simulation does
  not establish a one-to-one relation to arbitrary video frames.
- For comparisons, take adjacent paused states and verify advancement.
  The original code reads a clock. The game also has counters measured in
  steps. Neither wall-clock duration nor a rounded HUD speed is a step ID.

### Phase order

The reference numbers in the last column follow GT4's specification, section
2. An entry can contain several calls or conditional paths. These are useful
breakpoints, including the points where TT departs from the car code.

| Order | TT program | Work | GT4 phase |
|---|---|---|---|
| 1 | `301588`, `2E5670`, `2E5058` | Conditional early handling, recovery timer, then copy history | 1 |
| 2 | `2F9B08`, `3021A0` | Layout 7 and category-specific state | 2–3 |
| 3 | `2F0550`, `3052F0` | Start hold and slot countdowns | start |
| 4 | `2FB528` | Hold handling, dt, current masses, aero, engine torques, tire peaks, slope, slip angles | 4 |
| 5 | `2EC158`, `302920` | Controller, driver and brake inputs, category update | 5–6 |
| 6 | `2EFBD0` | Wheel steering, compliance and offsets | 7 |
| 7 | `2F5F98` → `2F5C18` | Rim speed versus projected road speed | 8 |
| 8 | `2EF510` | Indicators, caps, assisted or computer control | 9 |
| 9 | `2F8158` | Bike roll, forces, engine and wheel speeds, yaw and standstill handling | 10 |
| 10 | `3A0958`, `2F4A90` | Brake heat, clear hit state | 11–12 |
| 11 | virtual dispatch or `2F20B0` | Bodies, collision manager, results | 13 |
| 12 | `3A17F8`, `39F9C0` | Neighbors and draft, speed-dependent parts | 14–15 |
| 13 | `2E57F0` | Fall check, normal hubs or alternate contact | 16 |
| 14 | `2E5A18`, `311A40` | Road queries and ground responses | 17–18 |
| 15 | `2E5B50` | Suspension, attitude, next roll moment, presentation and derived state | 19 |
| 16 | `2F7C20`, `3001D0`, `2FFB48` | Wear and associated flags, late timed state | 20–22 region |
| 17 | `32F518`, `32EF68` | [Riding record and skeleton](rider.md#scheduling-and-memory) followed by race hooks | after vehicle phases |

The tail also reaches `30E838`, `30DC08`, `2FCE50`, `30E1D0`, `30D330`,
`2F86A8`, `3A0520`, `2F9560`, `2F0428` and `3D78A8` among virtual race
callbacks. See [race timing](timing.md) for the slot and place passes,
two clocks, sector and finish decisions and next-step pace settings.

### Two ordering dependencies

1. `2FB528` calls `3017E0` when the hold halfword `F+4DA` is active,
   decreases `F+6A0` if set, then calls `300170`, `30DBD0`, `2F86F0`,
   `3A0198`, `2F3030`, `2F3098` and `2FB178`. It computes the slope
   contributions **with the loads already present** and ends at `2FB458`.
   This precedes the new pad, brake and wheel angles.
2. `2F8158` calls `2FDF60` and rebuilds axes at `315058` on a bike
   **before** `2F59C0` and the tire forces. Much later, `3137C0` writes
   the moment for the following step. In a right-turn trace the updated
   follower and roll were visible at brake entry, with the previous loads
   still present. Only the later ground and suspension path replaced them.

## 3. Live records

### Conductor and slot

Use `C` for the conductor, `B` for one bike, `P` for its parameter block,
`F` for the state base, `W` for a wheel and `A` for an axle's spring and
damper parameters. These are views into overlapping records. For example,
`F+60` is the first wheel.

```text
P(i) = C + 0x00A8 + 0x1168 * i
B(i) = C + 0x6920 + 0x4540 * i
F    = B + 0x104
W(j) = B + 0x164 + 0x0F4 * j
A(k) = P + 0x314 + 0x074 * k
road(j) = B + 0x824 + 0x034 * j
```

`2F0218` provisions six slots, `2E4C20` clears and links the records and
`2F04D8` returns a slot. Six is a capacity. The captured time trials have
two active slots. The conductor address can change. In one series it was
`01987BF0` with player `0198E510`, parameters `01987C98`. Locate it by
the class table, count, layout and back-pointers as in
[ttdiff](../../tools/diff.cpp).

| Base | Offset | Meaning |
|---|---|---|
| C | `00`, `04` | Race information pointer, start of wear rules |
| C | `20A20`, `20A24`, `20A2D` | Course, scheduling mode byte, signed restriction byte |
| C | `20A48`, `20A4C + 4i` | Scale and slot start counter |
| C | `218D0`, `238E0` | Collision manager, rule block |
| C | `238F8 + P[31]` | Signed grip percentage for computer control |
| C | `23968`, `241CC` | Active count, virtual table pointer |
| B | `00/04/08/0C/10/14` | Info, conductor, course, controller, parameters, collision link |
| B | `6F8`, `824`, `928`, `A10` | Condition-related block, road answers, history region, auxiliary model region |

Virtual table anchors from RTTI include `5C9468` base, `5C92A0` SinglePlayer,
`5D5FF0` Battle2P, `5D61B8` FreePractice, `5D6380` FreeRun, `5D6548`
License, `5D6710` MachineTest, `5D68D8` Mission, `5D6AA0` TTChallenge and
`5D6C68` Training. The checked harness deliberately accepts FreeRun only.

### Wheel layout

`2FD378` and `2FD3A0` select a row at `582FF0 + 54h × u8(P+30)`.
`2E68E0` leads to `2E6A80`, which tests for the motorcycle kind. Row 1
has kind 1 and count 2 at bytes 0 and 1. Its two axle indices at `+14`
are 0,1. Mode bytes at `+1C` are 2,2. The signed fore/aft tags at `+3C`
are +8,−8 and the side codes at `+44` are 2,2. This is an in-line pair.
The **physics** records are 0 front and 1 rear. The **model** stores wheels
in slots 0 and 2. Applying the model indices to `W` reads an unused record.

### Fields needed to replay a step

Floats unless indicated. Read flags and short values at their actual widths.
A quantity can be refreshed several times within a step.

| F offset | State |
|---|---|
| `000/004/008` | World horizontal coordinates and height in simulation order |
| `00C…02C`, `054…05C` | Body axes including up at `024`, ground up at `054` |
| `450/454` | Front and rear camber force, separate from ordinary lateral slip |
| `464/468/46C/470` | Step factor, dt, reciprocal, scheduling accumulator |
| `486/487` | Control source and driver kind, bytes |
| `488/48C`, `4A0/4A4` | Steering command, steering feedback field, steering rates |
| `4A8/4AC/4B0/4B4` | Throttle, main brake, additional brake channel, throttle copy |
| `4F0/4F4/4F8` | Fuel quantity, current total and sprung mass |
| `508/50C`, `51A/51C` | Available torque, friction, integer rpm (halfword), engine rad/s |
| `538`, `540/542` | Ratio factor, gear and clutch state bytes |
| `55C/560`, `564/568/56C` | Forward and side speeds, world velocity |
| `580/584` | Acceleration-related inputs to mode selection and steering |
| `588/58C/590`, `598` | Pitch, roll, heading, road bank |
| `59C/5A4/5A8` | Yaw rate, roll rate, yaw acceleration |
| `5BC/5C0`, `5C4/5C8/5CC` | Draft input and follower, signed drag and two aero terms |
| `648` | Byte gating a change in roll feedback |
| `678/67C` | Rider movement follower and its speed |
| `69D/69E/6A0` | Bike flags byte, signed recovery halfword, second timer |
| `6A4/6A8/6AC` | Lean request, bank cosine factor, rear brake channel |
| `6B8`, `6BC/6C0/6C4` | Brake/control selection byte, stored roll moment, angle and rate gains |
| `6C9/6CA` | Rear grip modifier flags |

| W offset | State |
|---|---|
| `00/04/1C` | Wheel steer, camber-related angle, steering correction |
| `20/28/2C` | Rim speed, forward and side hub velocities |
| `30/34/38/3C/40` | Drift, steering-relative slip angle, signed slip ratio, multiplier, speed ramp |
| `44/45/46` | Slip branch, force direction, brake and zero-load flags (bytes) |
| `48/4C/50` | Normal load, peak tire force, grip factor |
| `54/58/5C/60` | Longitudinal curve, lateral allowance, side curve, fade |
| `64/68/6C` | Brake pressure, ordinary lateral force and secondary component |
| `70/74/78/7C/80` | Longitudinal force channels with brake torque at `78` |
| `89/8C/90` | Surface byte, ground height, bump term |
| `94/98` | Suspension travel and travel speed |
| `D4/DC/E4` | Resolved side term, slope coefficient, contact-state byte |

Two easy trace errors are using `F+5A8` for yaw rate and converting the
integer rpm directly back to `F+51C`. The speed sample can move between
updates of the rpm display field and the floating-point engine speed.

## 4. From parts and model to a bike

### Setup chain

Start with [the stock conversion and checks](setup.md) for equations,
settings, record lifetimes and the full independent comparison.

`2F1878` is the conductor's setup virtual (slot 28). For the bike path,
the race entry's `+4840` object receives virtual `+58`. The returned
object's `+60` points to the bike geometry. That pointer is passed to
`3A0BF8` for the spec and again at `2F1E34` to `2FE6E8`. The latter
populates a geometry work area at `583140` with stride `A8`. This caller
passes index zero. The work area is reused during setup. Do not copy
the last contents as all participants' geometry.

`30B0F0` calls the main converter `3089F8`. It writes the actual
parameters referenced by `B+10`. After conversion, `2F1EC4` calls
`2FEBE8(P, modelInfo)` to refine the lean limit. Reading the output of
the converter alone loses that last correction. The model and database
paths both matter. See [the rig map](../RIDER_FIT.md) and the
[shifted CHASSIS row](../FORMATS.md#specdb-specdbtt_us2630).

### Geometry

Let `G` be the geometry work area, `D` the bike rig and `S` the intermediate
spec. `2FE6E8` converts the dimensions as follows.

| Input | Work area | Purpose |
|---|---|---|
| `D+48/54` | `G+00/0C` | Front/rear wheel dimensions |
| `D+4C/58` | `G+04/10` | Front/rear outer radius **minus** `u8[5832D2] × 0.0001` m |
| `D+50/5C` | `G+08/14` | Width-like values copied without scaling |
| `D+38/3C` | `G+18/1C` | Rear arm point |
| `D+08/0C`, `D+14/18` | `G+20/24`, `G+28/2C` | Steering axis points |
| `D+1C/20` | `G+38/3C` | Fork offset and length |
| `D+2C` | `G+6C` | Negate this negative stop to get the positive limit at `P+58` |

The radius deduction was 20 units, **2 mm on each end**. The simulation
uses `P+2D0/2D4` for radii and `P+2E0/2E4` for the copied width values.
An Aprilia rear with 90 mm in the width field uses 45 mm for the section
term in contact. The two round-profile experiments in the catalog had
deliberately bracketed this choice.

`2FE978` / `2FEA08` derive the fork angle and axle positions, storing a
valid flag at `G+A4`. In the rig's two-coordinate plane use

```text
rake   = atan2(G[24] - G[2C], G[20] - G[28])
frontY = G[30] + G[38] sin(rake) - G[3C] cos(rake)
frontZ = G[34] - G[38] cos(rake) - G[3C] sin(rake)
base   = G[1C] - frontZ
```

The results are at `G+80/88/8C/90`. The converter starts with the
millimeter wheelbase from `S+1A` and substitutes `G+90` on this path.
When the bike's spec angle byte `S+29` is zero, it uses `G+80`. The
angle and its cosine and sine go to `P+1048/104C/1050`. The fork
factor at `P+368` becomes `1/cos²(rake)` in that case, with 1 at the
rear `P+3DC`. The trail calculation near `309AD8` is

```text
P[1134] = Rfront tan(rake) - G[38] / cos(rake)
```

The stored pose alone gives a slightly different answer because the
simulation has already reduced `Rfront`. Use the program's trigonometric
helpers for exact reproduction. `4A5B78` is the two-argument angle,
`4A5C50` cosine, `4A5D18` sine, `4A5DE0` tangent, `4A6328` paired sine
and cosine. The equations in this document use real arithmetic.

### Mass, inertia and springs

- `308AF0` starts with the signed kg halfword `S+20`. The floating mass
  falls back to 1,200 for zero. A nonzero percentage other than 100 at
  `S+08` scales it. Ballast `S+05` is added with a weighted balance
  adjustment using `S+06`. The integer copy `P+1094` is a **halfword**
  with integer scaling, including ballast, before the following addition.
- The second Junior slalom is the important nonzero case. See [the
  passenger calculation](#the-second-fuji-slalom) for the balance and
  inertia changes.
- `308D80–308E44` tests `u8(P+240)`. The usual branch adds bytes
  `58386B` and `58386C`, observed as 65 and 5 kg, to `P+48`. The branch
  for value 7 adds just the first. The two constants are consistent with
  rider and equipment. Their individual meanings have not been established
  by changing rider settings. **The switch is distinct from gearbox kind
  at `P+252`.** The Forza has `P[240]=0`, gearbox kind 7 and gains all 70 kg.
- `30A08C–30A0D4` subtracts unsprung mass according to the layout.
  For the in-line pair, `P[4C] = P[48] − P[354] − P[3C8]`. The measured
  contributions were 18 and 20 kg. `2F86F0` adds `0.74 × F[4F0]` to
  each mass at run time. In the Aprilia time trial the fuel term was zero.
- `309D60–309E08` derives a roll inertia term from `S+26`, with a
  category-dependent multiplier. For layout 1 the two integration gains
  `P+130/134` are each half the reciprocal of the working inertia. Both
  were 0.00714285718 on the Factory. Effective inertia here is 70 in
  simulation units. It has a separate derivation from the 70 kg above.
- `309E14–309E64` calls `3078B8` then `3079A0` for each end, using
  spec rows `S+58/70` and motion ratio bytes `S+8C/8D`. Set
  `m = ratioByte × 0.01`. For the bike front divide `m` by the cosine
  of the rake. The rear uses the unmodified ratio. Both calls enable
  the second multiplication. The spring rate at `A+14` is approximately
  `row[0] × 979.9999 × m²`. The two four-float damper fits start at
  `A+18` and `A+28`, with `307708` / `3077C0` on their construction
  paths. Aprilia rates read back as about 44,032 and 16,415 N/m.
  The [setting sweep](setup.md#checks-against-the-game) covers each
  level and the two settings bypassed by this path.

### The second Fuji slalom

Both Junior slaloms use the CB1300 Super Bol d'Or on the same course.
The database equipment and a fresh specification alone do not distinguish
the load. Online `307260` and TT `40F430` compare the event label after
the two-character region prefix against `lt20005`. Online calls this
predicate at `26B834` in `RaceBase::vf38`, corresponding to TT `33AAAC`.
TT adds a caller at `2F1D60`, after the ordinary spec builder `3A0BF8`.
On a match, `2F1D74` calls `3A1220`. That routine writes 85 to `S+05`,
20 to `S+06` and 35 to `S+09`. This affects the loaded bike only. The
[garage equipment](../../src/tt/bike_setup.cpp) remains unchanged.

Let `m` be the bike mass after percentage scaling and `s` its front
share. For the added load `w`, `308C10` uses the signed position byte
to obtain `q = (50 − S[6]) × 0.01`. The new share is
`t = (m × s + w × q) / (m + w)`. With wheelbase `L`, use arms
`a = L × (s − t)` and `b = L × (t − q)`. The yaw and pitch moments
each gain `(m × a) × a + (w × b) × b`. The vertical displacement is
`h = S[9] × 0.01`, and the change in height `z = (h × w) / (m + w)`.
Roll gains `(m × z) × z + (w × (h − z)) × (h − z)`.
`309F74` adds `z` to the suspension lift. The reciprocal at `P+124`,
axle divisions and roll factors use the original moments. Calculate all
of these before changing the mass for the rider. The [conversion](../../src/tt/bike_parameters.cpp)
keeps the order of the floating operations.

| Word in the race parameters | J-4 | J-5 |
| --- | ---: | ---: |
| Mass before rider, kg (`1094`) | 232 | 317 |
| Mass including rider, kg (`48`) | 302 | 387 |
| Front share (`24`) | `3EFFFFFF` | `3EE48AE5` |
| Yaw (`118`) | `44160000` | `44177057` |
| Pitch (`11C`) | `43700000` | `4375C15F` |
| Roll (`120`) | `428C0000` | `429B3DB2` |
| Inverse base yaw (`124`) | `3ADA740E` | `3ADA740E` |
| Lift (`10AC`) | `3D0F5C28` | `3E03F0E0` |

Before this change the original J-5 requests hit a cone at riding tick
273. The first differing word was already present at reset. With the
load, [recorded playback](recording.md#original-demonstrations) and
a separately judged run agree with TT on every compared state,
including **76,014** course object states per run. J-5 scores gold in
16,752 ms. J-4 still scores gold in 16,424 ms. The [School regression](../../tests/test_ride.cpp)
checks both bikes and the event selection even without original recordings.

#### Rider motion in J-5

`33AAAC` checks `40F430` before attaching the model. The two-seat
case binds `J+3B00 = 2` and the reduced-detail flag at `J+3B28`.
`36A790` selects the rear suit `pdi_0016` and a height of 175 cm.
The rear record is `J+1D80`. Its skeleton pair starts at model
`+1DB0`, while the driver's pair starts at `+620`. The race still
has one motorcycle, one set of timing gates and one collision body.

* `3B07E4` seeds each seat with one draw from
  `0x6D6 + seat × 8161`. Only the driver takes the draw at `3B1A1C`.
* `3B2624` uses the seat count to suppress tuck. `3B4248` scales
  the common shift input by 0.05, and `3B43F0` scales the driver's
  weight goal by 0.25. The rear seat skips the driver's weight request,
  lever inputs, boot-phase timer and wall sweep.
* `3B2B50` and `3407A8` place the rear saddle and footrests. The
  rear [grip axes](rider-grips.md) use fixed vectors in bar space.
  The passenger's hands at `3B8610` follow the driver's seat shift
  via the other record selected at `3B1084`. `3BB018` sets the
  rear arm and knee settings to 0.35 and heel angles to 30 degrees
  after advancing the springs.

Forcing one seat in the comparison hid an error in the driver's
`R+DC` on tick 2. Both [native riders](../../src/tt/rider_state.cpp)
now agree with the original on all 1,853 ticks plus placement.
Each tick compares two seeds, both modes, riding records and all
20 joint positions and rotations per seat. The same check with a
125-tick fall timer set on both sides at tick 45 or 760 exercises
detachment and rejoin. `2F232C` still calls `2E5670` during the
countdown. Those two probes alter the starting condition and are
separate from the unmodified recording.

### Lean clearance

`3089F8` seeds `P+113C` with about 45° and `P+1138` with 1.
`2FEBE8` replaces both using the count at `modelInfo+30` and a pointer
at `+34` to 16-byte records. It reads the first two floats of each point.
For these bikes the selected rear width is `P+2E4`. With the racing values
of `583309` and `58330A` the calculation is

```text
limit = 46 degrees
r = 0.5 * rearWidthField
for each point (x, y):
    if abs(x) < r: continue
    h = P[3C] + P[54] + y
    angle = pi/2
    repeat 3 times:
        angle = atan2(h - r, abs(x) - r/sin(angle))
    limit = min(limit, angle - 4.5 degrees)
P[113C] = limit
P[1138] = tan(limit)
```

This is a clearance estimate over model points. Identifying every point
as a particular peg, knee or fairing would require a separate model check.
The two globals use different units, whole degrees and tenths of a degree.
This result scales a **request**. The Aprilia at −47.36° with a 46° limit
directly rules out clipping the actual bank to that parameter.

### Observed stock parameters at Fuji

| Bike | Bike / total / sprung kg | Wheelbase m | Trail m | Front / rear radius m | Target |
|---|---:|---:|---:|---:|---:|
| Aprilia RSV1000R Factory '05 | 185 / 255 / 217 | 1.409146 | 0.118710 | 0.297900 / 0.312900 | 46.000° |
| Honda CB750F '81 | 227 / 297 / 259 | 1.494017 | 0.101013 | 0.327569 / 0.331805 | 46.000° |
| Honda Forza Z '05 | 174 / 244 / 206 | 1.579207 | 0.139935 | 0.262100 / 0.241400 | 38.392° |

With third-gear reductions of 6.288747 and 7.908984, the first two yield
112.54 and 94.90 km/h at 6,000 rpm without slip. The ratio 0.8432 is
close to the raw model estimate 0.8429 and the HUD observation 58/69.
Integer mph alone could not have resolved the 2 mm correction. These
reads check final parameters. The [disc-driven comparison](setup.md)
also checks the complete parameter block for all 132 bikes.

## 5. Controls and steering

### Input path

Use [controls and driving assists](controls.md) for the frame layout,
throttle states, per-wheel pressure, latch transitions and help from the
[computer driver](drivers.md). The following connects them to the bank controller.

`2EC158` uses the controller at `B+0C`, including a virtual call via
its table at `+D0` and slot `+28`, to obtain a 32-byte input frame.
Separate the instrument scaling around `2EA2D8` from the physical
inputs. `2EC048` calls `2EB7D8`, which takes the bike branch through
`2EAFE8`. The signed halfword at frame `+4` divided by 4096 gives the
request in this convention. In the traces full right gave −1 and full
left +1. Positive actual roll went with the right turn.

- At ordinary speed, if the magnitude of `roll − groundRoll` is below
  3°, slew `F+6A4` toward the request at most `3.33333 × dt` per step.
  Otherwise install the request directly. `583358/335C` supply the
  racing rate and threshold. The request feeds `2EB130`.
- With `F[69D] & 01` set, use the input times the lock `P+58` in
  `2EA3D8`, zero the lean request and copy the direct steering rate.
  The tail of `2F7870` enters that mode with forward speed strictly
  between −5 and +1 km/h and absolute side speed under 2 km/h. It
  releases above +2 km/h. Fall and hold paths have separate gates.
- `2EC048` copies throttle to `F+4B4`, applies the ordinary pressure
  through `2E4E70`, then overrides wheels with a negative fore/aft
  tag. `2E9F78` returns `F+6AC` when `F+6B8` is set. Otherwise it uses
  a **positive** `F+6AC` if present, falling back to `F+4AC`. It
  does not compare the sizes of two positive requests. Subsequent
  assists can still change individual pressures.
- `2EF510` dispatches `2EEA58`, `2EF5E0` and conditional control paths
  including `2EF190/2EF200`, `304670` and `303AA0`. The [dispatch
  table](controls.md#aid-selection) separates active aids from their
  indicators.

The pressure reaching the wheels can lag a button. At `2EBB30` the
main brake uses frame halfword `+0A`. With frame byte 0 mask `04`
clear, a press adds `582DE0` (one third in the capture) and release
subtracts `582DE4` (one sixth), bounded to [0,1] **per step**. With
that bit set the analog target starts at `raw/4096`. For nonzero
input add `(1 − target) × global[582DD0]` (0.1 here). The switch
`5849B1` can apply the same rise and release limits to that target.
On the bike branch the rear channel at `+0E` uses mask `10` for
analog selection. Its own rise and release choices also depend on
`F+6B8`. Check pressure after assists before inferring brake torque.

### A speed-dependent mode

`2EC158` checks the input flag at frame `+7` (mask `01`) and `F+69C`.
With the latter enabled as in the right-turn capture, the flag can
set bike mask `02` directly. Otherwise, at `2EC37C–2EC388` the automatic
path passes two tests of the throttle halfword at frame `+8` to `2EB678`.
This helper checks contact and a normalized magnitude formed from `F+580`
and the rear grip scale, gravity and surface coefficient. With full input
(4096), speed above 50 km/h, magnitude under 0.25 and `F+648`
clear, it can set mask `02`. Zero input, speed below 40 km/h,
magnitude above 0.75 or `F+648` can clear it. `2FE528` reads this bit.
Its effects include changes in drag, roll torque and follower demand.
It was set in the right-turn and scooter series and clear in the left,
braking and coast series. On the ordinary seated path `3B26F0` also connects this bit to the
[rider's tuck](rider.md#producing-a-normal-seated-frame).

### Handlebar dynamics

`2EB130` retains a steering angle `c = F[488]` and its rate `w = F[4A0]`.
They are distinct from rider request, rider follower, and the front wheel
angle. The following identifies the terms of the ordinary forward branch.
Let `K = cos(rake)`, `b = F[6A8]`, `g = cos(c) × K` and `L = Wfront[4C]`.

- The starting angular acceleration combines four negative terms, then
  multiplies their sum by `P[1144]`. They are
  `P[1140] × 0.04 × sin(roll) × g`,
  `Wfront[68] × k × b × g`,
  `clamp(F[584], −L, L) × sin(c) × 0.095 × K` and
  `w × K² × L × b × global[5831FC]`. The observed last coefficient
  was zero. `k` is 0.05 normally and 0.04 for drivetrain kind 7.
- Fold the front drift `Wfront[30]` by π if it lies beyond ±π/2.
  Set it to zero up through 10 km/h and ramp to full value by 20 km/h.
  Divide the result by the projection factor below. Subtract
  `global[583298] × (input − speed × yawRate / 9.8)`, whose coefficient
  was zero here. Clamp the resulting center within `±(lock − band)`.
  Normally the band is 7° from `583200`. When fallen the routine
  takes the full lock as its band.
- When `583317` is zero or the front load `W[48]` is exactly zero, add
  `(center−c) × gain`. If difference and rate have the same nonzero
  sign use `583284`, else `583280`. The alternate driver uses
  `5833BC/33B8`. Subtract `w × 58328C` or `w × 583288` with the same
  selection unless the second argument bypasses it. Both damping values
  were zero. The fallen branch skips these corrections and uses zero
  center. The gyro contribution subtracts
  `0.15 × rollRate × (frontRimSpeed / Rfront) × g × P[1144]`.
- Advance rate by acceleration times dt, limit to about ±125.664 rad/s.
  Use that result as `ref` when `583260` is nonzero, else the incoming
  rate. Subtract `ref × global[583290] × dt` from the limited rate.
  If this reverses sign relative to `ref`, multiply the result by
  `saturate(−ref/(result−ref))` for this angle advance, then clear rate.
  Clamp command to `center ± band` (`F+4B8/4BC`), clearing rate at
  an overshoot. This is the countersteering transient.
- Direct steering `2EA3D8` uses a different integrator. Seek
  `lock × raw/4096` with 100/20 spring and damping on `F+488/4A4`.
  When returning toward zero add a restoring term `−30 × c`. Limit to
  60°/s on the return and 30°/s otherwise in the observed low-speed
  range. Snap to the target and clear the rate on crossing or equality.
  Read the speed-dependent limits from `767210` for other cases.

`2EFB40` gets the steering projection from `2FEB48`. For the observed
selector `58327C = 1` and `c × (roll − groundRoll) > 0` the factor is
`K × b`. A nonpositive product forces mode zero, `K × (3 − 2b)`.
Other selector values with a positive product return 1. This corrects
the earlier short-sequence inference of `K` alone. The sustained test
exercised 1,086 positive and 6,114 nonpositive products. Positive fore/aft tags receive `c × factor`. The rear
gets zero. `2EFBD0` also handles offsets and compliance. Keep `W+1C`
separate since the tire phase can use it temporarily and restore `W+00`.
The measured `b` tracks the cosine of the preceding relative bank.

## 6. Lean and roll

### How Riding Form changes the bike

[The preset and editor](rider-editor.md) set both posture and two
feedback gains. The player gets the gains when a machine is built,
before the first tick. The race does not infer either gain from a
rendered joint. In the [initializer](../../src/tt/bike_session.cpp)
the conversion is shared with [the seated pose](../../src/tt/rider_torso.cpp).

| Task | TT US | GT4 Online US |
|---|---|---|
| Read the riding record from the entry | `382A88`, source `entry+11D0` | `292698` |
| Swing angle, lateral slide and downward slide | `3824F0`, `3825F8`, `382580` | `292100`, `292208`, `292190` |
| Scale by the decimal precision in the profile | `381890` | `2914A0` |
| Vehicle setup | `30B0F0` calls the above in the gain calculation at `30B284…30B40C` | `2274C0` does not make these calls |
| Roll feedback | `2FDF60`, with a separate choice of gains for computer and alternate control | No equivalent in the paired car path |

`RFESwing` uses degrees. `RFESlide` and `RFESlidedown` use centimetres
with one decimal place in Dirt and whole centimetres on the other
three forms. For each decimal place, TT multiplies by `3DCCCCCC`,
then multiplies the length by `3C23D70A` to convert to metres. The
angle conversion divides by 180 before multiplying by `40490FDA`.

```text
a = bits_to_float(0x3F490FD9) − swing_radians
x = slide + sin(a) × 0.5
y = cos(a) × 0.5 − slidedown
reach = sqrt(x × x + y × y)
```

Use the program's single-precision operations. The three knots, from
longest to shortest reach, are about 0.635, 0.585 and 0.555 m
(`3F228F5C`, `3F15C28F` and `3F0E147A`). Read angle gains at
`583360/64/68` and rate gains at `583370/74/78`. Clamp outside
the range. Within each interval compute `t = 1 − (reach − short)/span`
and balance the long and short values as `(1 − t) × long + t × short`.
The upper and lower spans are `3D4CCCD0` and `3CF5C2A0`. Store the
results in `F+6C0/6C4`. The alternate driver selection below matters
when testing the effect during a rolling start.

### A controlled turn

[The comparison tool](../../tools/tt_editor.cpp) runs the original
initializer over 17,703 combinations, all discrete values of the
three relevant sliders on each preset. Both gain words match at
every point. The [turn test](../../tests/test_session.py) starts
a four-bike Tsukuba grid at 175 cm, sets the reference form with
`3826E0` and builds the port's form independently. It reuses the
same 186 lead-in samples and the start of the `timed2end` recording.
The original and native games each advance their own bike, rider,
traffic and timing. Each row below is a separate run at tick 600.
The angle and speed units shown are for readability. The test
compares the underlying words before conversion.

| Form | Angle gain | Rate gain | Roll ° | Steer ° | Forward km/h | Yaw °/s | Front travel mm | Hip X mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| WITH | 0.990763 | 1.898143 | 24.455 | −1.034 | 80.561 | −13.735 | −32.795 | −129.943 |
| IN | 0.865803 | 1.800000 | 23.577 | −0.992 | 80.471 | −12.868 | −30.223 | −166.357 |
| OUT | 1.193777 | 1.958367 | 25.909 | −1.127 | 80.715 | −14.823 | −32.937 | −139.926 |
| DIRT | 1.336902 | 2.000000 | 26.715 | −1.217 | 80.797 | −15.121 | −31.989 | −50.000 |
| WITH, swing 9° → 19° | 1.175192 | 1.952960 | 25.793 | −1.119 | 80.705 | −14.741 | −32.950 | −129.946 |
| WITH, armpit 50 → 80 | 0.990763 | 1.898143 | 24.455 | −1.034 | 80.561 | −13.735 | −32.795 | −129.943 |

On the changed presets and the swing edit, the first differences
against WITH in roll, yaw rate and fork travel occur at step 157,
one tick after handover. Steering and speed follow at 158, lateral
seat movement at 221. The armpit edit changes `R+80` from the first
tick (0.4997 to 0.7994 at 600) and leaves all six motion columns
unchanged. A [12,101-step run with DIRT](rider-knee.md#dirt-leg-movement)
also exercises the longer inside-leg sequence and recovery on both
sides. These results concern the same input sequence on the
same bike. They do not rank the presets for lap time.

See [Dirt leg movement](rider-knee.md#dirt-leg-movement) for the
separate effect of the profile type on the fitted rider. Reproduce
with `Session.test_form_feedback` and `Session.test_riding_form_turn`
using the local reference images described in [the session guide](standalone.md).

### Request, feedback and actuator

`2FDF60` runs early inside `2F8158`. If fallen (mask `04`), it bypasses
the actuator and follower, but still integrates the stored moment with
the existing rate. Define `u = F[6A4]`, `φ = F[58C]`,
`β = F[598]`, `r = F[5A4]`, `M = F[6BC]` and `v = F[55C]`.
The stored moment **entering** the step matters. Use the old road bank.
For the ordinary player branch at speed the equations reduce to

```text
scale  = v / (10/3.6) if 0 < v < 10/3.6 else 1
target = -atan2(u * P[1138] * scale, 1)
if flags & 0x01: target = 0
target = clamp(target, -60 degrees - β, +60 degrees - β)
error  = target - (φ - β)
q      = clamp(M / 1225 - error * F[6C0] + r * F[6C4] / (2π), -1, 1)
drive  = q
if F[648]: drive = 0.6 * q + 0.2 * u
if flags & 0x02: drive *= 0.8
r1     = clamp(r + (P[130] + P[134]) * (M - 1225 * drive) * dt, -4π, 4π)
φ1     = φ + r1 * dt
```

The **positive** speed test matters. Do not apply the forward fade to
all reverse speeds. The gains in the player states were 0.990763 and
1.898143. The torque scale is `583230`. With no saturation or modifiers
the stored moment cancels algebraically in the idealized controller.
Keep it anyway. It influences saturation, special modes and rider movement,
and the program rounds intermediate values.

There are alternate branches before the clamp on `q`. Control source
1 or 2 or a nonzero driver kind selects `58337C/3380` for gains and
`583388` for the absolute target limit. The player limit is `583384`.
At low positive speeds a player with over 30° relative lean receives
special weighting. The sideslip test uses the magnitude of
`atan2(F[560], F[55C])`. In the observed standard configuration the
threshold `583240` is 23°. The alternate mode and computer thresholds
are at `583398` and `58338C`. For the large-slip branch multiply the normalized moment and angle
error separately by the two floats following the selected threshold,
and drop the rate term. All three observed pairs were (0,0.3).
The player also takes this branch at low positive speed beyond 30°
relative bank. Direct steering mode (`01`) bypasses both tests. Computer control
also changes the `F+648` blend coefficient to `5833A8`.

`3136C8` performs the rate clamp and angle update. With the global
`582D1C` enabled as observed, the separate absolute angle clamp is
bypassed. When disabled the routine bounds the bike at about ±60° and
other layouts at about ±45°, zeroing a rate that has run beyond the
stop. There are three different limits here, the model clearance,
the controller's target range, and this optional bound on actual angle.

### Rider movement

`2FDD60` and `2FDE48` implement a second state, `x = F[678]` and
`dx = F[67C]`. Start with the clamped `q` **before** the torque modifiers.

```text
goal = 0.7 * u + 0.3 * q
apply eligible collision bias to goal
if flags & 0x02: goal *= 0.5
a = 30 * (goal - x) - 5 * dx
if (goal - x) * x < 0 and abs(φ - β) < 40 degrees: a -= 10 * dx
dx1 = clamp(dx + a * dt, -50, 50)
x1 = x + dx1 * dt
if (x1 - goal) * (x - goal) < 0: x1 = goal, dx1 = 0
```

The collision helper resets `F+6CB`. Without mask `02` it can bias
the goal by ±0.4, bounded by ±1, for hit types 3/4, a side code of 1
or 2 and a sufficient speed difference (observed threshold 8.33333 m/s).
The threshold uses `forwardSpeed − hit[28]` without absolute value,
including equality. Side 1 adds 0.4 and reports −1 in `F+6CB`. Side 2
subtracts 0.4 and reports +1. Hit offsets are relative to `B+14`.
The immediate torque calculation uses its own drive. Replacing it by
`x1` inserts a delay absent in the original. `2E55F0` converts `x1` to `F[808]` for the
[rider's weight shift](rider.md#steering-lean-and-the-form-profile).

### What produces next step's moment

`3137C0` takes the normal motorcycle branch near `313B8C`. Let
`θ = φ1 − β` at the point of calculation. For each physical wheel,
with the appropriate axle's radius and suspension row, form

```text
h       = 0.5 * widthField
arm     = R - A[0C] + W[94] - h
lever   = -(arm * cos(θ) + h)
spin    = W[20] / R * cos(W[00])
rateEff = r1 - sin(rake) * steerRate   (front), r1 (rear)
Mwheel  = W[48] * arm * sin(θ) + W[D4] * lever
          + global[583234] * lever * W[4C] * rateEff
Mnext   = sum(Mwheel) + 2 * frontSpin * steerRate
          + 2 * (frontSpin + rearSpin) * yawRate * cos(φ1)
```

The damping constant `583234` was zero. The three gyro coefficients
`58324C/3250/3254` were 2. The load term needs the **sine** of relative
bank, while the side lever uses its cosine. The half-width multiplier
is a separate constant. The program gets sine and cosine into two
stack slots via `4A6328`. The late ground-frame update can invalidate
a reconstruction using only end-of-frame bank. In the alternate contact
path with mask `20` the program updates roll directly and clears `F+6BC`.
This distinction matters through a fall.

## 7. Forces and drivetrain

### Engine and resistance before input

`2F35C0` builds engine parameters starting at `P+140`. `2F3030`
evaluates the piecewise linear curve through `2FD3D0` at `F+51C` and
multiplies by the condition factor from `2F5050` using `B+6F8`. The
curve evaluator clamps at its ends. The same 344-byte evaluator occurs
in both GT4 builds. This makes the GT4
[curve conversion](../../engine/gt4r/src/gt4r/sim/convert.cpp) a good
starting point. The rating comparison on 127 engines tests another
layer, independent of how much torque reaches the wheel.

`2F3098` uses `P+210` and angular speed. With byte `5839A4` zero as
observed, friction is proportional to speed. The other branch uses
`coefficient × (ω² + ωlast²/9) / ωlast²`, taking the end speed from
the curve. `F+508/50C` receive the two results.

`3A0198` updates a bounded draft follower `F+5C0`. With a nonzero
`F+5BC` the step increment is input times `584BA4` times dt, otherwise
it decays by `584BA8 × dt`. Observed rates were 2 and 0.5. In the
ordinary case, drag magnitude uses

```text
draftScale = 1 - (1 - global[584B9C]) * F[5C0]
drag = P[10B4] * v² * draftScale
if layout == 1 and (flags & 0x02) == 0: drag *= 1.5
F[5C4] = -drag if v >= 0 else drag
```

The draft constant was 0.5. Byte `F+5DF` equal to 2 selects a separate
factor of 20 in place of the draft scale. The two aero terms use
`P+10B8/10BC`, another draft constant `584BA0` and a taper with the
absolute angle of velocity out of the body plane, full through 5° and
zero beyond 10°. `39FEC0` follows. The 1.5 factor on the bike path is
a reason to record mask `02` in a coast-down comparison.

### Event grip and wear

[Preparation and wear](../../src/tt/bike_forces.cpp) map the two
wheels into the shared [wear rules](../../engine/gt4r/src/gt4r/sim/rules_wear.cpp).
Use `C+4` for the 108-byte event record. The control predicate here
and in the handicap calculation is `F[486] in {1,2} or F[487] != 0`.

- On the ordinary path `2FABE8` reads tread `W+AC` and secondary
  condition `W+A8`. `W+50` holds the grip result and signed `B1` the
  tread band. Respect the disabled flags and bit `10` of `F+4D1`.
- Alternate control treats enabled tread as a multiplier of one, then
  combines the secondary result and applies the tire row's `+68` floor.
  Keep that explicit multiply for EE rounding. It takes the larger of
  `P[1014]` and `P[1018]` on **both** axles. The extra driver multiplier
  comes from `*(C+240FC+4*u8(F+460)) + A8 + 4*row`, where
  `row = u8(P+FDC+surfaceId)` even for the rear. Its value is also
  used to normalize lateral acceleration. Ordinary control uses one.
- `2F7C20` advances wear later in the step. Alternate drivers skip
  tread consumption but can consume secondary condition. `2F7EF0`
  skips the car skid multiplier. Include the motorcycle contribution
  `abs(0.5 * camberForce / peak)` in sliding wear where the shared
  rule tests peak force. `W+B0` is an unsigned instantaneous wear byte.
  The [tire masks](presentation.md#visible-instruments-and-racing-numbers)
  instead use the signed band `W+B1`. The sweep separately
  reaches tread and secondary updates. Normal Fuji Time Trial provides
  no evidence of the rate at which a championship consumes tires.

`2F4E60` lazily constructs the nine engine/oil condition thresholds
and factors from `583938` when `583934` is clear. Later reads use
`582E98` directly. For the condition calculation take `F+608`,
`F+5F8` and `F+5FC` before the distance update. Fuel mass is
`0.74 * F[4F0]` added independently to `P[48]` and `P[4C]`.

### Brakes and previous frame

See [bike_events.cpp](../../src/tt/bike_events.cpp) for the exact
calculations and [traffic and contact](opponents.md) for the effect
of a hit. There are three distinct times of interest.

- **Before input**, `2E5058` preserves 33 words, including the five
  angles at `F+588..598`, in the interpolation area `F+824..908`.
  Copy the wheel and road fields with their actual strides. Two active
  wheels still occupy columns of four-wide arrays. The final four words
  come from `680,618,61C,4C4`. Repeat when resetting after a fall.
- **After the force pass**, `3A0958` uses brake torque coefficient
  `P[105C+4i]`, unloaded radius `P[2D0+4i]`, pressure `W[64]`,
  `s=abs(W[20])` and previous heat `h=W[A4]`. Read four floats
  `k` at `768E20`. If the main brake `F[4AC]` is zero, input is
  zero even when rear pressure is nonzero. Otherwise input equals
  `coefficient × radius × pressure × s × k0`. Subtract
  `(s+k2)·k1·(h+k3)`, multiply by `F[468]`, add to h and clamp
  to [0,1]. `2F4A90` then clears the previous hit level except kind 2.
- **After tire wear**, `3001D0` updates service requests. `2FFB48`
  advances two wheel effects, consuming the global generator at `773E60`
  in wheel order. Use Online `ProgramRandom`, add the low clock word
  from `504A80` to each draw before converting it to a fraction `r`,
  and keep the seed separate. For `x=W[C0], v=W[C4]` set
  `a=min(2,abs(W[28]×0.1))−1` and `u=(a+1)·r`. Use the fixed
  `dt=3C888888`. Update `v += ((2u−1−x)·500−10v)·dt` then
  `x += v·dt`. Beyond ±1 clamp x and clear v. This phase is
  why a stubbed hardware clock can leave visible differences in a
  byte comparison after all measured trajectory fields agree.

### Service requests

`3001D0` extends Online `21D970`. Clear `F+5DE`. Require conductor
virtual `+198`, no mask 8 at `4D1`, zero `4D2` and no end condition
at `2E4D98`. When `4D0` is zero this last test considers the time
limit in minutes `C+23918` against unsigned `C[23960]/3` milliseconds,
then the nonzero lap limit from virtual `+130` against signed `F+4CC`.
Both end-condition return values 1 and 2 suppress the request.

1. Fuel can request service with positive `4EC` after more than 500 m
   at `4E8`. Take grid table 4 row **1**, float `+14`, as `entry`.
   When `4C4 < entry`, request if `4F0 < ((entry−4C4)+lapLength) /
   (4E8/4E4) × 1.05`. These are float reads.
2. TT skips tire checks for driver kinds 1 and 2 or an active override.
   Otherwise with wear enabled at `C+6C`, negative `W[AC]` only sets
   `F+5DE`. A nonnegative tread with `W[50] < C[24]` sets it and
   requests service. The fuel check precedes this exclusion.
3. A request sets `F+4D1` mask 4. Set mask 8 too for kind 2, or kind
   1 with `F+5DD` clear. These inherited tire-service paths can be
   invoked in a test image. Their existence does not establish a
   selectable pit menu in TT.

### Load and slip

1. `2FB178` calls `2FABE8` for wear-related grip, `308058` for the
   current wheel/surface record and `2FB108` for **normal load divided
   by the axle's width field**. The latter is the input to the curve
   at surface `+1AC`. Peak `W+4C` includes that response times `W+48`,
   conditional `W+50`, axle factors `P+1014/1018`, a surface coefficient
   at `+08 + 4 × surfaceId`, a curve based at `P+3FC + 0C × axle`
   and the result of `433BF0`. Layout 1 feeds zero angle to the latter
   axle curve. Bank enters the explicit lateral force calculation below.
2. `2FB528` forms `W+DC` from the road normal and body forward axis.
   With normal components `nx, ny, nz` at road `+1C/20/24`, its dot
   product with `F+0C/10/14` uses `(ny nx, −ny nz, ny² − 1)` in
   simulation order. `F+5D8` receives the negative of drag, `F+5D0`
   and the sum of these coefficients times prior loads.
3. `2FB458` passes **body** forward speed `F+55C` and **wheel** lateral
   speed `W+2C` to `2FB3A8` on a bike. Other layouts use `W+28` and
   `W+2C`. From the speed magnitude, `W+60` rises linearly from zero
   at 1 km/h to one at 10 km/h. `W+30` receives `atan2(−lateral, forward)`
   when the factor is nonzero, zero otherwise. The fade is a separate
   field. It is applied again in the force path where indicated.
4. After steering, `2F5F98` projects
   `p = cos(δ) W[28] − sin(δ) W[2C]`. The [native tire functions](../../src/tt/bike_tire.cpp)
   implement the following cases in `2F5C18`.

`308058` selects `row = u8(P + FDC + 24 decimal × axle + u8(W+89))`.
The surface record `S` starts at `P + 454 + 1EC × row`. For rim speed
`s` choose the rim branch when `s ≥ 0 and p ≤ s` or `s < 0 and p ≥ s`.
Write `W[44] = +1` on that branch and −1 otherwise. Direction `W[45]`
is the same for nonnegative rims, opposite for negative rims.

- With `S[1D8]` set, store multiplier 1. Form `d = p − s`, negate it if
  `s < 0`, then store `clamp(d × P[100C], −1, 1)`. This is the observed
  pavement case on the Aprilia. There is no second speed taper here.
- Otherwise use the rim for the reference speed on the rim branch and
  the projected speed on the other. Set `j` to 1 for rim and 0 for road.
  If `58391E+j` is nonzero, use the low multiplier `0.01 × u8(583920+j)`
  at zero hub speed and interpolate to 1 by `u8(583922+j)` km/h of
  `abs(W[28])`. Else use 1. Store that multiplier in `W[3C]` and divide
  `(p−s) × multiplier` by the reference speed before clamping to ±1.
- In the open interval `−0.017361… < s < 0.017361…` (threshold word
  `3C8E38E3`) override the ratio case with `j=0`, `W[44]=−1`,
  `W[45]=sign(s−p)` and coefficient 1 for unequal speeds, else 0.
- Taper the ratio result by `min(1, abs(reference)/threshold)` if
  `u8(58391C+j)` gives a nonzero threshold in km/h. Both were 10 in
  the capture. This factor and `W[60]` serve different purposes.

### Braking, combined grip and lateral force

`2F59C0` handles the clutch path and turns pressure into torque via
`W[64] × P[105C + 4 × axle]`. Rear tags can add `F[4B0] × P[1064]`.
`W+46` gets mask `02` for nonzero brake torque and `01` for zero
load. On the CB750F with `F[4AC]=1`, measured torques at the start
of the braking sequence were 515.566 and 245.875 N·m. This reading
includes the pressure distribution. A full button does not imply
a pressure of one on both wheels.

`2F8040` clears `F+584/570/5D0`. Multiply each prior wheel load
by the surface factor `583514 + 4*surfaceId`, add the pair and
multiply by the linear interpolation at `abs(v)` of `5834C8`.
Negate the curve value for positive speed. Store in `F+5D0`. In
the Fuji image the X knots in km/h are 0, 4, 20, 58, 116, 200, 308,
400. Y is 0, 0, .01, .015, .032, .072, .144, .255. Use the stored
m/s words and original order in a comparison.

`2F6070` evaluates the two surface curves at `+F8` and `+170` through
`2FD760` into `W+54/58`. Upright bike logic tests the player or CPU
selector at `5833B0/33B4`. Value 1 multiplies the longitudinal output
by `cos(φ1 − β)` on **negative slip**. Value 2 does it for both signs.
The fallen branch bypasses this. With `F+6B8` set, additional rear-only
cases reduce `W+58`. With `6C9` and full rear pressure, scale by
`max(0,1−global[5833D4] × slip)` for positive slip. With `6CA` and
full throttle, scale by `max(0,1+global[5833E0] × slip)` for negative slip.
Both require a positive coefficient, 0.5 and 0.8 respectively here.
Curves have a signed halfword count and pointers at +4 and +8. Clamp to
endpoints, otherwise interpolate as `y0 + (x−x0)(y1−y0)/(x1−x0)`.
The pair uses the first curve's X brackets for both results.

For control source 1/2 or nonzero driver kind, `2F8158` also multiplies
`W+60` and `W+58` by `1 + 0.01 × s8(C+238F8+u8(P+31))`. GT4 has a
related default bonus. A TT race's actual class bytes must be read from
that event. `2F62C0` uses `W[54] × W[4C]`, direction byte `45`, slip
branch `44` and multiplier `3C` to split the signed longitudinal forces
into `70/74/7C/80`. Negate the product for negative `45`. For a
positive `44` put the scaled force in `7C`, the original in `70`
unless `58391F` is 2 (then both scaled) and clear `74/80`. Else use
`80/74` for scaled/original, select both scaled with `58391E` equal
to 2 and clear `70/7C`. This precedes `2F6EF0`.

The TT lateral force routine `2F6EF0` is 1,332 bytes versus Online's
948. It accounts for reverse heading, steering-relative angle via
`3152A0`, the ordinary slip curve `2F6D00` / surface `+6C` and some
alternate surface modes. A zero fade clears `34/68/6C`, retaining
the prior `5C` and camber. Otherwise use temporary steering `δ` selected
by `7672A8` (1 adds `W[1C]`, 2 replaces steering with `W[1C]`).
Restore the original angle on exit. Store the wrapped difference between
`δ` and drift at `W+34`, adding π to `δ` first if `W[28]<0`.

- When `S[1D9]` is set, look up the magnitude of
  `(cos(δ) W[2C] + sin(δ) W[28]) × P[1010]`. Use its sign, reversed
  if `S[1DA]` is zero and the rim is turning backward. This path skips
  multiplication by the ordinary speed fade after the zero test.
- Otherwise fold the wrapped angle into ±π/2 by adding π below −π/2 and
  subtracting π at or above +π/2. Look up its magnitude, reversing the
  sign of the force if `S[1DA]` is 1 and the rim is turning backward.
  Use the fade on this branch. `W[5C]` receives the curve value before
  sign. With `5863AA` set the front lookup argument feeds `F[48C]`.

The separate **camber thrust** for the in-line wheel code 2 is

```text
θ = updatedRoll - previousRoadBank
αfront = θ - P[1050] * F[6A8] * F[488]
αrear  = θ
speedWeight = clamp((abs(rimSpeed) * 3.6 - 10) / 50, 0, 1)
camber = clamp(-0.025 * degrees(α), -1, 1) * 0.6 * speedWeight
```

These are the measured racing constants `58321C–58322C`. `2FEFB8`
uses **rim** speed and the 10 to 60 km/h ramp. If `W[2C] × camber > 0`,
`2FF020` applies a **discontinuous** gain by absolute lateral speed.
At or below 25 km/h it is 1. Below 30 km/h the code subtracts
`(abs(vSide)−7673E4) × global[7673F0]` from 1. The coefficient
is **negative** (−0.504), so the gain rises to nearly 1.7 and drops
to 0.3 at 30 km/h. Direct interpreted calls at 7.5, 8.3333 and
8.3334 m/s gave 1.2800003, 1.6999835 and 0.3000001. Treating it
as a smooth fade caused 455 failures in the sweep. `583350` controls
whether the ordinary side term also takes that gain.

Apply `W+60` only when `S[1D9]` is clear, then the `W+58` allowance. With `surface[1DA]=1`, `583274=0` permits
separate clamps. The alternate policy clamps the sum and retains the
difference as camber. Another surface path limits a pair by vector
length using the second curve at `+BC`. Multiply by `W+4C`. The
ordinary force goes to `W+68` and the camber component to
`F+450 + 4j`. The yaw/side-force code reads both. In the first right
step, the latter were −423.677 and −444.168 N. A model using only a
tire slip curve would omit both forces.

Continuing `2F8158`, when `|v| < 3` km/h, select braked wheels with
rim speed within ±1 km/h and nonzero peak. Divide total **peak force**
by the sum of selected peaks. For each selected wheel subtract
`W[DC] × ratio × W[4C]` from `W+74` and `W+80`. This low-speed
slope correction is distinct from the later standstill logic.

### Power reaches the road

| TT routine | Role in call order |
|---|---|
| `2F6A50` | Along-body force and speed |
| `315A70`, `315B38` | Wheel torques and torque distribution |
| `316058` | Axle and driveline solve, including the variable-ratio branch |
| `316E18` | Update rim speeds |
| `311648` or `2F6458` | Special one-speed path or normal engine speed |
| `2F6860` / `2F6948` | Gear/rpm handling selected by kind and category |
| `2F56D0` | Filter the rpm halfword into `F+650/654` |
| `2F7428`, `2F7870` | Side force, yaw and standstill state, using the zero-load test |

For ordinary kind 0 and normal category, `2F6458` precedes `2F6860`.
`39F048` accepts **1 or 7** and selects `2F6458` then `2F6948`.
`39F070` handles kind 2 separately. `310510` recognizes kind 3, going
through `311648` then `2F6948`. A category 2 check also affects the
fallback. These are code paths. Only the ordinary and scooter cases
were compared here. `2F56D0` uses a second-order follower, accelerating
by `1000 × (integerRpm − filteredRpm) − 50 × filterRate`, advancing
rate then value. `2F7428` stores yaw acceleration at `F+5A8` and
bounds rate at `F+59C` to about ±2π. The airborne flag comes from a
zero sum of wheel loads.

### Clutch, axle and gears

The [native drive adapter](../../src/tt/bike_drive.cpp) covers the
production catalog. All 132 stock setups use rear drive, front free,
rear locked to its axle. Both wheel partner tags are `7F`. There
are 124 kind 0 boxes and eight kind 7. The distinction between
vehicle layout `P+30` and drive layout `P+240` matters throughout.

1. `2F57B8` runs **inside the brake call**. Reset the previous
   coupling speeds `F+52C/530`. With an open clutch, require nonzero
   request `F+534`. Above 10 km/h in the chosen direction, enter
   slip only if `F+4B4 > 0.25`. Otherwise require integer rpm strictly
   above `u16(P+26C)`, scaled by the incoming factor and truncated
   for a scooter. If this rpm test fails clear the request. A locked
   clutch opens on zero request. A locked scooter records wheel-side
   speed. Slip and shift record both speeds. In shift, unless effective
   style 3 or 6, cut throttle when engine speed is greater than the
   wheel side, else blip to one.
2. `315A70` puts `−radius × (W[7C]+W[80])` in `W+84` then subtracts
   brake torque for positive rim speed or adds it for negative.
   `315B38` has no partners to redistribute it to. `2F9150` evaluates
   the [common torque and fuel path](../../engine/gt4r/src/gt4r/sim/rules_drive.cpp)
   with zero throttle in gear 0. Open clutch evaluates it later in
   `2F6458`. Account for fuel once.
3. In `316058` let `te` denote engine torque after any scooter scaling,
   `tc` the signed torque passed by the clutch, `r = P[280+4*gear]`
   and `I` the effective inertia. The state byte is `F+542`.

| State | Coupling before the gearbox |
|---|---|
| 0 open | `tc = 0` |
| 1 locked | `tc = te` |
| 2 slipping | Start at `0.05 × F[508]`. For positive `te` add `te × min(1.125, 1 + max(0, abs(F[52C]−F[530])−52.36)/837.76)` |
| 3 shifting | Start at `P[2F0]` |

For states 2 and 3 negate `tc` if `F[52C] < F[530]`, then integrate
`ω += ((te−tc)*P[308])*dt`. Store `abs(tc)` in `F+53C`. Update the
scooter factor here. The locked inertia contribution is `P[24C]*r`,
negated for gear 0 and multiplied by the new factor on a scooter.
All other states contribute zero. Then

```text
I = P[300] + contribution
F[554] = 0
F[558] = tc * r
rear = F[550] + ((F[558] + rearW[84]) / I) * dt    # no increment if I == 0
frontRim = frontW[20] + (frontW[84] * P[2F4]) * dt
rearRim = P[2D4] * rear
```

Nonzero brake torque stops the corresponding rotation at zero if it
would change sign or started at zero. Set rear `W+46` mask 8 for a
coupled clutch. The front axle and free rim are separate values.

`2F6458` integrates the open engine with an idle floor. Otherwise
the wheel-side speed is `max(0,rear*r)` and locked speed follows it
(with the new scooter multiplier). In states 2/3 crossing of the two
speeds locks the clutch and starts a 12-tick lockout. Styles 3/6
at exact request 1 have a separate immediate lock and rim rewrite.
State 3 can open below idle on the stored wheel side. For state 2
`2F63F0` tests the selected brake above .75, or a start/race hold.
If true it opens below idle + 500 rpm or inside ±10 km/h. **TT skips
the Online rear-drive handbrake test.** `2E9F78` already chose
`F[6AC]` when `F[6B8]` or positive secondary pressure, else `F[4AC]`.
Clamp connected engine speed to zero through rev limit + 10 rpm.
Preserve direction `F+6CC` only while shifting.

`314F38` vetoes ordinary shifts during a fall. Else use the Online
`gear_step` policy with mode and throttle/lift/brake bytes from
`5849A8..AB`. Effective style is 0 for control source 1 or nonzero
driver kind, else `F+462`. A start hold requests first. Style 0 is
automatic. Style 2 chooses a gear for speed. Style 1 is manual with
automatic exit from reverse. Styles 3/4/6 include reverse in the held
button lockout. Style 5 can step down to zero. Signed requests live
at `F+482/483`. A manual step latches `F+546` while held.

Automatic uses `P+26E` for upshift and `P+270+2*(gear−2)` to shift
down. For source 1 multiply down thresholds by `u8(B+83)/128`,
truncating. Scale up the same way only with driver kind zero.
Add 100 rpm per lift setting at pedal below .05 and per brake setting
above .8 brake. Subtract 100 per throttle setting above .25 pedal.
Ordinary upshifts require rear load and `slip >= tire[164]*W[3C]`.
The overspeed and manual overrides run first. With the clutch coupled,
a shift between positive gears selects state 3 and a signed direction.
A change to or from zero selects 2. The separate scooter selector
`2F6948` honors hold, reverse request, positive throttle and the
±1 km/h thresholds. Kind 7 leaves clutch state alone at this stage.

### Scooter transmission

The extra four `GEAR` bytes on eight scooters prompted a hypothesis in
the [catalog](../PHYSICS.md#engine-and-gearing). The Forza Z confirms
a variable-ratio branch. `316058` reaches `306CC8` once per player
step here and zero times in the conventional gearbox samples. For its
floating input `z`, angular speed `ω = F[51C]`, and ratio factor `f = F[538]`,

```text
extra = P[29C] * min(z * P[2A4], P[2A0]) if z > 0 else 0
df = P[2C4] + P[2C8] * (1 - f) - P[2CC] * ω + extra
lo = P[280 + 4 * u8(P+242)]
f1 = clamp(f + df * dt, lo, 1)
```

On this Forza the index was 2, `lo ≈ 0.319231`, with coefficients
0.12, 8.81356 and 0.0103547. `306CA0` converts the product of the
unsigned threshold `P+26C` and the factor back to an integer. Observed
`f` ran 0.450289 → 0.449853 → 0.449410 → 0.448961 under throttle.
The other two bikes stayed at 1. All 15 interpreted next factors
agreed bit for bit. The [setup equations](setup.md#reductions-shifts-and-scooters)
give the roller-to-coefficient mapping and the generated gearboxes.
`z` is signed `tc` **before** multiplication by `r`. `306D88`
multiplies engine torque by the **old** factor. `306CC8` uses engine
speed **after** the slip integration. Using the new factor throughout
creates an error even when the end-of-step ratio is correct.

### Translation, yaw and stopping

`2F6A50` adds `Σ cos(steer)*W[70]` then rolling to `F+584`. In
gear 0 only, subtract `P[48] × 2.45 × F[4B4]`. The effective mass
is `F[4F4]` plus `P[30C+4*i]` for each wheel with `W[46]==0`.
Integrate drive plus drag first. Then add projected braking and
tire force only if it will preserve speed sign. On crossing zero,
stop and correct acceleration by `−v * F[46C]`. See
[forward_step and lateral_yaw](../../engine/gt4r/src/gt4r/sim/rules_chassis.cpp)
for exact order.

For yaw use the same temporary steer selection as the lateral tire
routine. Resolve `W[68/6C]` in slip axes or use scalar `68` in
steering axes for `E5=1`. Include camber, low-speed hold and
`−sin(steer) × (W[70]+W[74])` to get `L = W[D4]`. There is no
half-track arm. `F[5A8] = (P[14]*Lrear − P[10]*Lfront)*P[124]`.
The `658/65C` follower uses gains 500 and 20 at the base tick.
Integrate yaw rate using `F[468]`, and set `574` to summed `L`
divided by current mass. If airborne, clear `D4` on both wheels
and `574/5AC`, retaining yaw state.

`2F7870` tests start hold first. It clears horizontal velocity, drive
and yaw rate and returns. Otherwise return immediately when airborne.
Race hold or driver 8 forces a stop. Ordinary drivers outside kinds
1/2/4 and sources 1/2 stop inside ±1 km/h when both fades are zero
and **any** of `4AC/4B0/6AC` is positive. Clear horizontal velocity,
both body speeds, both accelerations, lateral ratio, drive and yaw
rate. Otherwise add `dt*aX` along `F+0C` and `dt*aY` along `F+18`
in the horizontal plane. With `583268` set, update all three
components along `0C` and add the `48` contribution only if `58397C`.

Unless fallen, latch bit `01` of `F+69D` on
`−5 < forward < 1` and `abs(side) < 2` in km/h. Release only
above +2 km/h. Use **this** forward speed, before `303668` refreshes
both components. A stopped bike can enter the latch this tick.

## 8. Contact, suspension and recovery

### Collision and road

The normal step calls the conductor virtual at `+68`. FreeRun reaches
`2F2120 → 2F20B0 → 4261C0`. SinglePlayer's override is
`2E9558 → 2F2070 → 425DE0`. The explicit secondary pass can call
`2F20B0` with its second argument set. `2E72F0` prepares the bodies
and `2E7418` applies the answers. See [the collision specification](opponents.md)
for all three axes, two-bike contact, penalties and the second hull
pass. `tttrace --contacts` tests directed impacts between two moving
bikes independently of Free Run's ghost.

`2E57F0` normally calls `2E7888`, `2E7A08` and `311960` to prepare
hubs and queries. `2E5A18` can use `34B3E0` for a single query or
`34B470` for a group. Both reach `384380`, the counterpart of GT4
retail `3E5A30` and Online `293F90`. Road answer records in TT are
`34h` bytes apart. `311A40` supplies surface and ground state, including
the bump path. Use TT's own `RNW4` and line data even on familiar GT4
tracks. None of the 38 matched runways is byte-identical.
The [road comparison](../ENGINE_CHANGES.md#a-native-gt4-component-checked-against-tt)
found identical native GT4 and original TT hit decisions and 13 shared
outputs on 727,549 queries. TT's additional word at road `+2C` is the
fraction along the winning lookup-tree segment. The triangle and
cluster follow at `+30/+32`.

### Suspension and attitude

Inside `2E5B50` the order is significant.

1. `312918` builds terrain projections with a 0.5 lower bound on the
   relevant up/normal dot products. `312420` calculates the ground for
   the suspension, consulted again by the bump path. In the ordinary
   bike case the effective height term before travel projection is

   ```text
   h = 0.5 * P[2E0 + 4 * axle]
   ground = W[8C] + W[90] + h * F[5C]
            + (R - h) * cos(F[58C]) - R * F[2C]
   ```

   Here `F+5C` and `F+2C` are vertical components of ground and body
   up. The cosine uses body roll. Keep it distinct from the relative
   bank used by the tire controller. Online's simpler term corresponds
   to `h=0`. Retail's base calculation used ground and bump alone.
   [The contact solver](../../src/tt/bike_suspension.cpp) uses
   `A = P+314+74×i` for wheel `i`. Let `n` be the triplet at
   `F+73C+34×i` in file order, `up = F[24..2C]`. The common
   `F[5D4]` is `max(0.5, dot(F[54..5C],up))`. For each wheel

   ```text
   W[C8]  = max(0.5, dot((n.x,-n.z,n.y),up))
   offset = -A[10] - (R-P[2E8+4i]) + A[0C]
   centre = F[08] + W[14] + up.z*offset
   T      = (centre-ground)*F[5C]/W[C8] - R + A[0C] - offset
   ```

   Mask `20` substitutes 1 for both alignments and 3 for `T`.
   `F[430+4i]` receives `T`. Bit `i` of `F+4D5` reports `T < A[04]`.
2. `312C40` projects `velocity + up×pitchSpeed` onto that wheel's
   normal for `W[E0]`. Pitch speed is `P[10]×F[5A0]` up front and
   `−P[14]×F[5A0]` in back. `302998` supplies `k = A[14]`. In
   category `P.byte[32]=1`, form `order = (F.byte[460]+i) mod 4`,
   replacing it by `3−order` if slot bit 2 is set. When `F.byte[6E0]`
   exceeds `7×order` the rate goes to zero. For `312010` take
   `x=W[94]`, `v=W[98]`, `m=A[40]`, `g=9.8×up.z` and `dt=F[468]`.

   ```text
   a = (W[9C] + W[A0])/m + g
   y = x + (v + (a/2)*dt)*dt
   if y < T:
       u = v + a*dt
       a = (a + ((-y*k + D(v))/m + g))/2
       y = x + (u + (a/2)*dt)*dt
   upper = F.half[4DA] ? A[4C] : A[08]
   y = clamp(y,A[04],upper)
   if y < T:
       x1 = y
       v1 = (y == upper) ? 0 : clamp(v + (a + dt),-1,1)
       spring = -x1*k
       damper = D(v1)
       load = 0
   ```

   The clamp is unconditional. Moving it inside the first test missed
   112 synthetic field comparisons. The **addition** at `312190` is
   observable on the free path. The tests include an unloaded wheel
   with zero acceleration to isolate the effect of `dt`.
3. Otherwise contact uses `x1=max(T,A[04])` and
   `v1=F[46C]×(T−x)`, using the requested travel even at the stop.
   Start with `spring=−x1×k` and `damper=D(v1)`. For
   `d=x1−A[00]<0` add `d²×A[3C]` to spring and, during compression,
   subtract `A[48]×max(−1,v1)` from damper. A nonzero `P.byte[10C2]`
   selects the separate `39F758` term. It indexes a row of size `20`
   at `584AF8`. Mode 2 interpolates a speed-dependent offset, mode 3
   uses the surface byte through `582DF8`. The paired-wheel indexing
   here uses row zero for both wheels. This option was exercised by
   controlled edits.

   `311D70` selects `A[18,1C,20]` for compression or `A[28,2C,30]`
   for rebound. Call these `b,c,kd`. With `z=min(1,abs(v1))` evaluate
   `K(z)=c+kd×sqrt(abs(z−b))`, negating it for rebound. If `583840`
   and `z<cut`, use `(1−blend)×K(z)+blend×(K(cut)×z²/cut²)`.
   `cut,blend` are at `583848/50 + 4i`, plus hex `10` on rebound.
   `583969` instead selects the direct two-knee linear table in those
   same four-word groups. It joins zero to the first pair, then to
   the second and holds the end force. Use the corresponding parameter
   conversion in [setup](setup.md).

   With `583270` set, `58397C` selects division of both force terms by
   `F[6A8]`, otherwise multiply their sum by `F[6A8]`. With `583270`
   clear, leave both alone. Add `A[44]` to get load. If negative, set
   load and damper to zero and spring to `−A[44]`. Store
   `x1,v1,spring,damper,load` at `W[94,98,9C,A0,48]` respectively.
4. `W+E4` distinguishes 0 free, 1 supported, 2 touchdown, 3 loss of
   support by comparing old and new load (`312E5C–312E98`).
   `312B78` writes zero to `W[08]` on layout 1. The opposite wheel
   index is `7F`, so there is no pair for `312380`. For support at
   `F[440+4i]` use spring while loaded, otherwise `−A[44]`, then
   subtract `F[5C8+4i]`. Add `2×P[38]×F[584]` up front and subtract
   it at the rear. Before forming this product, negative acceleration
   with flag `08` gains `583334` and positive acceleration with flag
   `10` gains `583338`. This is distinct from the later redistribution
   in `313440`.
5. `3137C0` updates attitude and produces the next moment (section 6).
   `3141D8` applies the bump correction, `315548` handles rumble,
   then `30F2C0`, `2F4808` and `30E9D8` cover late effects including
   engine sound. There is no separate call here in TT at the position
   of retail GT4's `353EE8` steering feedback call.
6. `2E7068` updates the view follower, `2E79D8` the hubs, `315058`
   the axes, `302AA0` the ground frame, `303668` speeds and `2E51D0`
   spin. `30EBB8`, `2EC880` and `2ECA48` finish the list. Camera
   roll is downstream of physics and unsuitable as its sole proxy.

### Second bump check

`3141D8` runs after attitude and exits immediately if `F[4D5]==0`
or `F[69D]&20`. Refresh each hub's vertical offset from the new
pitch and its fore/aft lever. Repeat `312420` with **the previously
stored `W[C8]`** and updated body basis. Shift `4D5` left four bits,
then set the new low two bits on the repeat comparison with `A[04]`.
Let `p[i] = max(0, A[04] − F[430+4*i])`. On continuing overlap the
layout 1 correction adds `atan2(p[0]−p[1],P[18])` to pitch for
unequal penetrations, and `0.5 × min(p[0],p[1])` to height. Rebuild
the body basis. Retain the original ground basis. For velocity `v` and
ground forward and side `g,h`, even if overlap cleared, raise vertical
velocity to at least `min(0, dot(g,v)*g.z + dot(h,v)*h.z)`. The
[native recheck](../../src/tt/bike_step.cpp) precedes vibration and
the [camera and sound outputs](presentation.md).

### Load transfer, pitch and vertical force

[The native calculation](../../src/tt/bike_body.cpp) starts from
`F[440,444]` and the two suspension loads. `313440` skips unloaded
wheels. For each loaded wheel let `l=P[10+4i]` and
`q=cos(W[00])×(W[70]+W[74])×R/l×R`, in that order. Accumulate
`q×P[138+4i]` into a pitch term. Separately, subtract `q/l` at
the front and add `q/l` at the rear, both to a running total and to
that wheel's load. Floor each load at zero. **Use the adjusted load**
to decide whether to include its damper. The total retains the
requested change even when a load clips.

`313330` checks the start hold **after** that adjustment. For a
nonzero unsigned `F[4DA]`, call the following height test at the timer
and at timer+15 for front and rear. The minimum is `F[38]` plus
`0.46 − (P[320]−P[360])`, scaled by zero below 60, one at 60…659,
`(720−t)/60` at 660…719, zero thereafter. Compare against
`F[08]+F[14]×P[10]` and `F[08]−F[14]×P[14]`. If either is below
its minimum, raise each to at least its minimum. For corrected
heights `f,r`, set height to `f×P[24]+r×P[20]`, pitch to
`atan2(f−r,P[18])`, `F[578]` to the height jump times `F[46C]`,
and vertical speed, roll and both pitch and roll rates to zero.
Turn toward grid entry `F.byte[4D7]` by at most `π/6 × dt` on the
short arc. `2F0B18` looks in course table 4, entry offset `24`,
with header/stride `40/40` for `4E4C4441` and `04/28` otherwise.
Rebuild the axes and **return**, retaining the previous moment. This
early return explains why a bike on the start hold can resist an
otherwise large pitch impulse.

For a normal update let `Si=F[440+4i]+(load_i ? W[A0] : 0)`.

```text
pitchAccel = S0 * P[128] - S1 * P[12C] + accumulatedPitch
error      = F[588] - F[594]
returning  = error * F[5A0] < 0
frontUp    = error > 0 AND loadFront == 0 AND loadRear > 0
rearUp     = error < 0 AND loadRear == 0 AND loadFront > 0
if returning AND (frontUp OR rearUp) AND !(flags & 4):
    pitchAccel -= F[5A0] * global[583354]
pitchRate = clamp(F[5A0] + pitchAccel * dt, -π, π)
pitch     = F[588] + pitchRate * dt
```

If `582D1C` is clear, clip pitch at ±45° and zero its rate on a clip.
Compute [the next moment](#what-produces-next-steps-moment) now. Both
side tags are 2, so the fallback at `3136C8` with flag `20` adds zero
side torque, integrates roll with rate bounded to ±4π, and, when
`582D1C` is clear, limits it to ±60° and stops the rate at the limit.
`315058` writes three rows using six scalar trigonometric calls. With
`s,c` denoting sine and cosine and `p,r,y` pitch, roll and yaw,

```text
forward = (-sy*cp,            cy*cp,            sp)
side    = ( cy*cr-sy*sp*sr,   sy*cr+cy*sp*sr,  -cp*sr)
up      = ( cy*sr+sy*sp*cr,   sy*sr-cy*sp*cr,   cp*cr)
```

For the normal `58397C=2` case, each `ni=(nx,−nz,ny)` contributes
`ni × dot(ni,up) × max(0,load_i−A[44])` to force. Other nonzero
modes substitute the common `F[54..5C]`. Add
`up × (runningTotal−F[5C8]−F[5CC])`. If `P.byte[10C3]=7`,
reduce the bracket by `P[10D0]` fading linearly from full to zero
over `F[08]−F[38]−P[3C]` of 0.1…0.2 m. Divide by `F[4F8]`,
subtract 9.8 vertically, integrate velocity, and save acceleration
projected onto up at `F[578]`. For mode zero project
`(S0+S1+runningTotal)/F[4F8]` along up, subtract gravity from
vertical velocity separately, and save the scalar less `9.8×up.z`.
Preserve the addition order in `lift` for bit comparisons.

### Ground frame and speed

`2E79D8` sets hub offsets to `forward×P[10]` and `−forward×P[14]`.
The earlier query preparation at `2E57F0` refreshes only their two
horizontal components, with the old vertical component still in
place. Its search points are `position+hub+up×offset` using the
offset above, in road order `(x,z,−y)`. `W[40]` is the hub speed
magnitude times 0.02, capped at 1. For the single-point case the
second record and these blends stay untouched.

For `302AA0`, take front and rear road heights `f,r` from `W[8C]`.
Road pitch `F[594]=atan2(f−r,P[18])` and vertical position
`F[38]=f+(r−f)×P[20]`. Use the axes formula above at road pitch,
zero roll and current yaw. Remove the forward projection from each
wheel normal, normalize, take `atan2(dot(result,side),1)` and
interpolate these two angles with `P[20]`. Unless the second argument
requests a snap, average this value with the previous `F[598]`.
With `582D1C` and flag `20`, use `F[730]` for height and leave both
angles alone. On both paths update `F[6A8]=cos(F[58C]−F[598])` and
rebuild the ground axes. The sustained runs included five snap calls
during recoveries.

`303110` projects velocity onto road forward and side, scaling side
by `F[6A8]` if `583264`. `302EC0` adds `−P[10]×yawRate` at the
front or `P[14]×yawRate` at the rear to the lateral component. If
`58325C`, add `steerRate×P[1134]×cos(roll)` in front. If `583258`,
subtract `rollRate×P[40+4i]×F[2C]` at each hub. `58326C` changes
forward hub speed to `speed×(R−h×(1−F[6A8]))/R`. These are the
`W[28,2C]` inputs to the next step.

`303548` advances `F[5EC]` and `F[5F0,5F4]` only when moving forward.
The latter pair splits a fractional remainder and integer metres at
`2E4680`. The integer saturates at `5F5E1000` hex. Mode 1 also
advances `F[68C]`. The separate counters at `5F8,5FC,604` can
advance using absolute distance when `608` is clear. `F[5E0]`
becomes absolute speed. `5E4` tracks the peak unless `4D2` is set.
`303450` moves `5E8` toward `5E0` by at most about `111.111×dt`
and filters `574` into `580` with gains 200/20, velocity `57C`
and fixed tick `3C888888` hex.

**A second rim-speed write matters.** `316E18` first writes the wheel
speeds during the force phase. Later `303668` ends at `3031D8`
(retail `35D990`, Online `220620`). Its loop at `3032C0` tests
`W+46`. For zero it can replace `W+20` at `3032F4` with
`W[28] cos(steer) − W[2C] sin(steer)`. In the last interpreted
left step the front speed went from 21.363523 m/s at moment
calculation to 21.425287 m/s at return. The rear stayed at
24.301395 m/s. The saved front speed belongs to the next frame's
initial conditions. Using it to reconstruct the earlier gyro term
creates a measurable error.

The rewrite is suppressed for `P.byte[240]=3` with `F[4B0]`
nonzero and absolute forward speed below 1 km/h. Per axle, update
`F[54C+4i]` if the rim changed or `P.byte[250+i]` is clear. Use
the inverse radius at `P[2D8+4i]`, overridden by the common axle
`P.byte[243]` when `P.byte[241]` is set.

`2E51D0` corrects angular history before output. With `582D1C`
and pitch outside ±90°, replace pitch by π minus pitch, add π to
roll and yaw, negate pitch rate and mirror these angle changes at
`F[824..82C]`. Shift yaw and its history once by a turn on reaching
±2π. With the same switch, wrap pitch and roll once at ±π. Each
`W[24]` advances by `W[20]×P[2D8+4i]×dt` unless `F.byte[4DC]`.
Every complete turn removed is removed from `F[878+4i]` too.
Move the old body and road anchors from `F[7F0..804]` to `80C..820`,
and old weight from `808` to `8F8`. New body anchor is
`position−P[50]×forward+P[54]×up` in road order. The road anchor
omits the up term and uses road axes and position. The tail `2EE5B8`
blends `4B4,4AC` into `6D8,6DC` with `582E8C/90`.

In the later wear phase `2F7C20` reads the camber array separately.
The arithmetic around `2F7F5C` adds the magnitude of half the camber
force divided by the peak to a sliding measure, then applies a cap and
surface/wear factors. A short time trial does not establish endurance
rates or the event settings that enable them.

### Fall and recovery

When `2E72E0` enables this path, `2E57F0` takes the dot product of the
body and ground up axes. If the ground up vertical component is below
0.5, it uses the body up vertical component directly. Call this `d`.

| Test | State change |
|---|---|
| Not fallen, `d < 0.10`, or `d < 0.15` with zero summed load | Set masks `04` and `20`, load signed timer `F+69E` from `58333C` (72 ticks) |
| Fallen with mask `20`, `d > 0.5` | Clear only `20` |
| Fallen without mask `20`, `d < 0.15` | Re-enter `20` |
| Mask `20` active | `311920` uses one query at `(F[0], F[8]+0.5, −F[4])` in road coordinates |
| Positive timer at next step | `2E5670` decrements it except sentinel `7FFF` |
| Timer expires | Clear both masks and call `3050F0`. If conductor virtual `+30` returns zero with at least two slots, install −180. Negative values approach zero and suppress pair contact. |

`3050F0` takes a return point via `4389E0 / 437788` or preserves
position for the local reset. `30A5D0` rebuilds placement, axes, hubs
and ground frame. `2E6FE0 / 30AA90` reset state, leaving `69D=1`.
A nonzero byte at `5839CB` (30 in the Fuji capture) calls `30AE38`
with that many km/h and clears bit 0. Export that slot's pose again
and run `425BB0 / 2E5058 / 2E51D0 / 315990`. This additional copy
explains the extra history record per fall in the sustained tests.

This gives hysteresis when the bike starts coming back up. The timer
starts at about 1.2 seconds at 60 full steps/s. It does not impose
a universal angle at which a rider falls. Four **time-separated**
samples taken while continuing the left turn show the sequence.

| Sample | Roll | Forward m/s | Flags (hex) | Timer |
|---|---:|---:|---:|---:|
| fall1 | −56.14° | 1.179 | 00 | 0 |
| fall2 | −89.34° | −0.082 | 25 | 71 |
| fall3 | −49.47° | −0.021 | 05 | 35 |
| fall4 | −1.36° | 8.579 | 00 | 0 |

The first fallen observation has the low-speed bit too. The next still
has the fall bit after the single-contact bit cleared. These snapshots
establish the order. A separate [145-step paused recording](fall.md#paused-emulator-check)
captures every intermediate timer and the world-space skeleton before,
during and after detachment. Its comparison starts at `fall1` once.

## 9. Checking the original step

### Procedure

1. Use the owner's unmodified US release. Locate the program, endpoints,
   setup chain and conductor in [the code comparison](../ENGINE_CHANGES.md).
   Check constants in race memory too. In the sampled startup image the
   steering band, follower stiffness and camber coefficient were about
   10°, 40 and 0.033333. In the race they were 7°, 30 and 0.025. Copying
   initial data over a live state would change the experiment.
2. The original Arcade → Time Trial samples used Fuji Speedway 2005,
   the US release and the bikes in section 4. Each maneuver has four
   consecutive frames with fixed controls. Use one uncompressed 32 MiB
   EE RAM fixture for each frame.
3. After [building the tools](../TESTING.md#build-the-test-tools), set
   `TTR_STATES` to the private fixture directory and run

   ```sh
   build/ttdiff "$TTR_STATES/right0.ram" "$TTR_STATES/right1.ram"
   build/ttdiff --series "$TTR_STATES/right0.ram" "$TTR_STATES/right1.ram" "$TTR_STATES/right2.ram" "$TTR_STATES/right3.ram"
   python3 tests/test_diff.py -v
   ```

4. [ttdiff](../../tools/diff.cpp) checks the program CRC, finds a
   unique live FreeRun instance using the class and back-pointers,
   copies EE RAM and calls `2F2140(C, 0)` once with `gp=6235F0`.
   It preserves live data and BSS. It does not resume the full machine,
   repoll the host controller, run the renderer or require the game
   to be open. The GT3 interpreter sets up its own call frame. The
   second state is used only for inspection and comparison. Omit the
   second path to inspect one step alone.
5. Read the header, then `field,before,step,observed,abs_error,same_bits`.
   A successful exit confirms the harness ran a qualifying step.
   It does **not** assert equality or prove the files are adjacent.
   The guard catches common mix-ups by address, info, mass and rear
   radius. Two unrelated saves on the same bike could pass that guard.
   A duplicate frame, an input edge, an extra frame or an unsupported
   path can all make a comparison fail.

There are exactly two stand-ins. `504A80` returns zero for hardware
timing. By default `32EF68` returns zero for an auxiliary model update.
[Add `--rider`](rider.md#checks) to execute its VU0 work and compare poses. The recorded series have four timer calls
and two skipped model updates per step. `32F518` still runs. No steering,
roll, tire, spring, road, engine or axle routine is substituted.
Entry probes require one player force call at `2F8158`, one roll call
at `2FDF60` and two wheel calls at `312010`. A probe at `306CC8` counts
the variable transmission. This validates selected physics fields only.
It cannot establish parity for the rider mesh, all memory or a whole race.

### Observations

Each row below is four PCSX2 states, compared **0→1, 1→2, 2→3**
with a fresh interpreter each time. The first three series use the
Aprilia Factory. Counts are 34 compared floats × 3 steps per row.
The labels are also the file prefixes for
[the optional regression](../../tests/test_diff.py), e.g. `right0.ram`.
These are checks on specific captures. Use the command above for other
runs. The recovery regression additionally uses `fall1.ram` through
`fall4.ram` from the spaced observations in section 8.

| Series | Input held | Forward speed start → end, m/s | Equal bits / 102 | Max load error N |
|---|---|---:|---:|---:|
| right | Throttle, full right | 19.2696 → 19.4341 | 74 | 0.068848 |
| left | Throttle, full left | 21.9353 → 22.1650 | 65 | 0.251587 |
| coast | Released | 15.4692 → 15.3111 | 79 | 0.270996 |
| hbrake | CB750F, main brake | 19.8221 → 19.4256 | 73 | 0.003296 |
| scoot | Forza Z, throttle | 16.2610 → 16.3542 | 83 | 0.001831 |

The interpreted call lengths spanned 127,320 to 147,315 instructions.
**374 of 510 comparisons matched bit for bit.** The 136 differing values
include the following. Load and stored moment deserve particular attention
because they are feedback inputs on the following step.

| Compared quantity | Largest absolute difference | Equal bits / 15 |
|---|---:|---:|
| X, Z, height and heading | 0 each | 15 each |
| Forward speed | 2.87 × 10⁻⁶ m/s | 6 |
| Side speed | 7.46 × 10⁻⁷ m/s | 5 |
| Roll | 5.97 × 10⁻⁸ rad | 14 |
| Roll rate | 2.99 × 10⁻⁸ rad/s | 14 |
| Yaw rate | 1.50 × 10⁻⁸ rad/s | 10 |
| Front wheel steer | 1.87 × 10⁻⁹ rad | 14 |
| Lean request, follower, gas, brake, ratio | 0 each | 15 each |
| Engine angular speed | 6.11 × 10⁻⁵ rad/s | 13 |
| Rear slip | 1.42 × 10⁻⁷ | 1 |
| Front / rear travel | 1.38 / 1.08 × 10⁻⁶ m | 11 / 8 |
| Front / rear load | 0.270997 / 0.068848 N | 10 / 4 |
| Front / rear camber | 0.000123 N each | 11 / 11 |
| Stored roll moment | 0.074158 N·m | 2 |

Nonzero maxima are rounded up. The interpreter and PCSX2 can differ
in arithmetic and machine context. The [arithmetic control](race-validation.md#arithmetic-control)
matched **510 of 510** in the historical one-step and continuous runs.
The tables above use the standard PS2 model.
Counting correlated fields is useful
for regression. It does not measure the percentage of physics implemented.

### Consecutive steps without resetting

`--series` loads the first RAM image once, calls the conductor repeatedly
and compares each result to a separate observation. Each `step_index`
starts a new header and CSV block. The next call keeps the computed
RAM including the previous prediction errors. The harness supplies no
new pad samples or external tasks. It uses the same two stand-ins. The
test deliberately replaces an intermediate observation to check that
the later predictions remain unchanged.

| Step after initial capture | Identical fields across five runs | Outside the one-step tolerances |
|---|---:|---:|
| 1 | 121 / 170 | 0 |
| 2 | 101 / 170 | 5 |
| 3 | 84 / 170 | 4 |

All 45 position components matched bit for bit. Maximum forward speed
error was 0.00000382 m/s and maximum roll error was 9.32 × 10⁻¹⁰ rad.
Nine comparisons exceeded the single-step test limits. Seven were
camber forces (up to 0.170472 N), one a front load (0.504517 N) and
one a roll moment (0.146271 N·m). The original one-step thresholds
for those fields are 0.001 N, 0.5 N and 0.1 N·m respectively. The
series regression has separate bounds to retain those observed errors.
Three steps are about 50 ms. The exact positions over this interval
cannot establish that drift will remain small over a corner or a lap.

### Independent equation checks

The Python test uses previous PCSX2 values to evaluate the reduced
player equations in double precision, then compares against the next
PCSX2 state. The request is stable across each pair and the special
roll and collision branches are inactive. Both values of mask `02`
occur. Maximum roll error was below `3 × 10⁻⁸` rad, roll-rate error
below `4 × 10⁻⁸` rad/s and follower error below `2 × 10⁻⁸`. The test
allows `2 × 10⁻⁷` for each. This checks the equations separately from
executing the binary.

Two further **local** checks use the recorded steering command and
recorded peak/fade as inputs. Projection reproduces the front angle
within `10⁻⁷` rad with a zero rear. Both camber forces agree to 0.001 N
using **new body roll and old road bank**, previous rim speeds, and the
ordinary unclipped surface path with no additional lateral attenuation.
These checks do not predict the command or peak from scratch. A direct
reconstruction of the next moment using frame-boundary wheel fields
missed by up to about 0.0931 N·m even with the old road bank.

A separate diagnostic placed interpreter probes at `313B8C` and
`313DDC` and watched writes to the front `W+20`. It found the late
update described in section 8. With the wheel fields, bank and rates
at moment calculation, the section 6 equation evaluated in double
precision reproduced the **interpreter's** stored moment within
0.000150 N·m in all 15 cases. This isolates the timing error in the
formula check. The distinct 0.074158 N·m peak disagreement between
standard PS2 arithmetic and PCSX2 disappears with emulator rounding.
Those extra probes were for
diagnosis and are outside the regular 34-field report.

### Native phase comparisons

[tttrace](../../tools/trace.cpp) also tests native predictions at
subroutine boundaries. The [probe](../../tools/tt_motion.cpp) reads
inputs on entry, runs an independent calculation, then compares each
output at the return address with the original EE result. The caller
and stack pointer identify the matching return. This avoids accidentally
testing a later rewrite of the same field.

```sh
build/tttrace "$RIGHT0" 600
build/tttrace --sweep "$RIGHT0"
python3 tests/test_trace.py -v
```

Use the six [rider stress starts](rider.md#checks) for the sustained
column. The [sweep](../../tools/tt_cases.cpp) starts at `right0` and
modifies **only the disposable copy**. It includes isolated switch tests,
4,096 complete force passes, 2,048 late passes and a sweep of every
byte of the tire and sound settings. See [the test contract](../../tests/test_trace.py)
for exact call counts and the field count per call. These counts include
nested comparisons. A full pass checks even the words expected to stay
unchanged. Totals therefore measure regression coverage, not independent
equations. Every cell had zero bit mismatches within the interpreter's
arithmetic model.

| Routine and function | Sustained | Synthetic |
|---|---:|---:|
| `30EEE0` [sound and tire settings](../../src/tt/bike_cues.cpp) | 0 | 242,721 |
| `2E5670` [recovery flags and clock](../../src/tt/bike_events.cpp) | 14,400 | 4,096 |
| `2E5058` history | 237,765 | 67,584 |
| `2FB528` [mass, aero, engine and peak](../../src/tt/bike_forces.cpp) | 165,600 | 94,208 |
| `2FB458` [drift and fade](../../src/tt/bike_tire.cpp) | 28,800 | 34,816 |
| `2EAFE8` [steering](../../src/tt/bike_motion.cpp) | 21,600 | 115,584 |
| `2EFB40` projection | 14,400 | 22,144 |
| `2EE658` visual steering | 21,600 | 33,216 |
| `2F5F98` slip and direction | 57,600 | 69,632 |
| `2FDF60` balance, follower and hit response | 36,000 | 61,440 |
| `2F57B8` [clutch request and pre-shift](../../src/tt/bike_drive.cpp) | 36,000 | 64,000 |
| `2F59C0` brake torque and flags | 28,800 | 51,200 |
| `2F8040` rolling resistance | 21,600 | 24,576 |
| `2F6070` grip and allowance | 28,800 | 51,200 |
| `2F62C0` longitudinal channels | 57,600 | 102,400 |
| `2F6EF0` lateral force, camber and feedback | 93,600 | 166,400 |
| `2F6A50` forward force, acceleration and speed | 21,600 | 36,864 |
| `315A70` reaction torque | 14,400 | 32,768 |
| `315B38` no partners | 14,400 | 32,768 |
| `316058` axle speed, engine and variable ratio | 151,200 | 344,064 |
| `316E18` rim speed | 14,400 | 32,768 |
| `2F6458` engine speed and clutch transitions | 158,400 | 360,448 |
| `2F6860` stepped shifts | 24,000 | 90,112 |
| `2F6948` scooter gear selection | 2,400 | 12,288 |
| `2F56D0` tachometer | 14,400 | 32,768 |
| `2F7428` yaw and lateral acceleration | 57,600 | 98,304 |
| `2F7870` velocity and standstill | 79,200 | 135,168 |
| `3A0958` heat | 14,400 | 4,096 |
| `2F4A90` clear previous impact | 7,200 | 2,048 |
| `2E72F0` [send poses to collision manager](../../src/tt/bike_contact.cpp) | 93,730 | 106,496 |
| `2F4AB0` strongest impact | 22,929 | 12,288 |
| `2E7418` receive poses and camera impulse | 93,600 | 106,496 |
| `3A17F8` [traffic and draft](../../src/tt/bike_traffic.cpp) | 151,200 | 172,032 |
| `39F9C0` speed-dependent part | 28,800 | 16,384 |
| `2E57F0` [contact origins and fall check](../../src/tt/bike_body.cpp) | 122,400 | 69,632 |
| `312918` [terrain and stops](../../src/tt/bike_suspension.cpp) | 43,200 | 36,864 |
| `312C40` suspension and load transfer | 129,600 | 110,592 |
| `3137C0` pitch, roll moment, velocity and axes | 158,400 | 135,168 |
| `3141D8` bump recheck | 144,000 | 40,960 |
| `315548` rumble | 14,400 | 12,288 |
| `30F2C0` tire sound, smoke and dirt | 64,800 | 55,296 |
| `30E928` output mode | 14,400 | 12,288 |
| `2F4808` engine cues | 28,800 | 24,576 |
| `2E7068` view lag | 50,400 | 43,008 |
| `2E79D8` hubs | 43,260 | 36,864 |
| `302AA0` ground frame | 108,075 | 92,160 |
| `303668` speeds and distance | 158,400 | 135,168 |
| `2E51D0` model pose, spin and history | 194,535 | 165,888 |
| `2ECA48` camera roll | 14,400 | 12,288 |
| `2F7C20` wear | 43,200 | 24,576 |
| `3001D0` service requests | 14,400 | 4,096 |
| `2FFB48` wheel effects and random state | 36,000 | 10,240 |
| `2EFBD0` [wheel steering and compliance](../../src/tt/bike_controls.cpp) | 72,000 | 81,920 |
| `2EEA58` understeer and oversteer | 28,800 | 49,152 |
| `2EF5E0` start pace, speed limits and corner hold | 57,600 | 98,304 |
| `304BC0` traction and engine braking | 21,600 | 31,950 |
| `303EA0` individual brake pressure and override | 64,800 | 95,850 |
| `2EC048` throttle, reverse, shift, clutch and wheel requests | 43,200 | 196,608 |
| `2EA2D8` gauge inputs | 14,400 | 32,768 |
| `2EB678` automatic tuck | 3,600 | 16,384 |
| `2EFBD0…2F8158` **steering through force return** | 4,183,200 | 2,379,776 |
| `2F8158` **force pass as a whole** | 4,168,800 | 4,743,168 |
| `2E5B50` **late pass as a whole** | 4,233,600 | 1,204,224 |
| **63 comparisons** | **16,102,294** | **12,785,433** |

[The chained tests](../../src/tt/bike_step.cpp) each start from
one input copy. There is **no intervening correction from the EE**.
The longest takes wheel steering through slip, assists and force return.
It checks all state words plus both pace bytes for the slot.
For `2F8158` compare all 579 words from `F` through `F+90B`,
including analog controls, both wheels and the powertrain. For
`2E5B50` also compare two pad bytes, five view follower floats and
two camera roll floats. The sustained runs covered 7,200 calls to
each pass. The compression sweep forced 517 suspension rechecks,
507 with remaining overlap. The first experiment that used fresh
normal cosines at the second check failed. Reusing `W+C8` fixed it.

The original step remained in control of the evolving race state.
Inputs between these passes still include the original pad, collision
manager, road search and race callbacks. Passing these checks does not imply an
independent native lap. For example, the sustained runs reached 1,162
direct steering calls and 520 ratio-slip evaluations but no hit bias.
The same runs reached 635 free-wheel updates, 72 negative-load
clips, 56 losses of support, 48 touchdowns and 66 bump-stop cases.
The separate sweep reached 920 start-height corrections, 544 changes
to the one-probe flag, 32 fall notifications to slot zero and 312 hit biases.
It toggled direct/alternate
control, zero front load, full braking, rear modifiers, slip modes,
both cap policies and forward/reverse speed including the stall threshold.
It demonstrates the branch math, not which menu choice or track selects
each combination. The [synthetic unit cases](../../tests/test_bike_physics.cpp)
exercise direction, clamps, low speed and bad table pointers without the disc.

### Continuous substitution and PCSX2 laps

[Two separate machines](race-validation.md) now compare the complete
conductor every step, one running native motorcycle phases. They agreed
through the six Fuji cases and all 9,800 steps of a four-bike Tsukuba
race. The separate live PCSX2 samples include a full lap for each of the
three computer riders. Peak drift is 4.35 m under the PS2 arithmetic
model and zero in the captured fields under PCSX2 rounding. See the linked procedure
for timings, control assumptions and the original routines still in use.

## 10. Porting and remaining checks

1. **Setup.** Keep the [9,997 configuration tests](setup.md#checks-against-the-game)
   passing. Use `ttsetup --rebuild` to separate errors already present
   at the start from those introduced during motion.
2. **One frame in phases.** Use GT4's
   [input](../../engine/gt4r/src/gt4r/sim/rules_input.cpp),
   [steering](../../engine/gt4r/src/gt4r/sim/rules_steer.cpp),
   [body](../../engine/gt4r/src/gt4r/sim/rules_body.cpp) and
   [drive](../../engine/gt4r/src/gt4r/sim/rules_drive.cpp)
   implementations as controls. Add TT's own layout, steering,
   feedback, camber and recovery branches. Compare before and after
   each phase, especially old versus new road bank and load. Preserve
   EE rounding and operation order when diagnosing the first mismatch.
3. **Separate input and animation.** Verify controller modes, a
   rapid reversal, throttle cut, front versus rear brake, an unloaded
   wheel, rider form and head camera. Keep the [seated rider checks](rider.md#checks)
   and [detached rider checks](fall.md) passing. Check hands, knees
   and boots on the rendered mesh.
4. **Then run continuously.** Reproduce the 438 aligned speed samples
   in the [coast test](../REFERENCE.md#coast-down). Repeat the [Tsukuba
   laps](race-validation.md) and [Fuji fall and reset](fall.md#paused-emulator-check)
   without reseeding. Compare a license demonstration
   and a multi-rider race with wall and rider contact. Check AI grip,
   wear, drafting, timer modes, tire compounds and different courses.
   The isolated and three-step checks do not establish those full-run outcomes.
