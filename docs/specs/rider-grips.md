# Seated rider grips and grip axes

The riding producer `3B0F80` calls `3B0CB0` once per update at `3B2988`.
It gets both handlebar grips and both grip axes in the bike frame. Then
it starts the spring and gesture work described in
[the riding posture](rider.md#producing-a-normal-seated-frame). The call is
unconditional once the producer reaches `3B28F4`. `3B0CB0` keeps no state.
[`rider_grips.cpp`](../../src/tt/rider_grips.cpp) implements it in EE
arithmetic (`gt3r::ee::F`). All addresses and offsets are hexadecimal.

## Inputs

`B`, `F = B+104` and `J` are as in the [race layout](physics.md#3-live-records).
`D` is the bike rig block that [`BikeRig::block`](../../src/tt/bike_rig.cpp)
returns (CAR4 info `+60`).

| Input | Source | Use |
|---|---|---|
| `t0` | Producer argument `a1`, which is `B` | `3409A0` reads `B+784`, which is `F+680` |
| `F+680` | The second-order steering filter `2EE658` | Steering angle in radians, before the limits |
| `t1` | `BikeGeometry` at producer `sp+140` (`340408`) | Finds the entry whose `+18` is `B`, takes its model at `+4840`, calls virtual slot `+58`, and reads `D` at `+60` of the result (`3404E0`) |
| `t2` | `J+1D60 == 0`, saved at producer `sp+9B8` | 1 on the primary seat. Selects the rig's grip axes |
| `D+04/08/0C` | Head point | Bar-frame translation. `D+04` is used even though `BikeRig::head` assumes zero X |
| `D+14/18` | Lower steering-axis point, Y and Z | Rake only. `D+10` is not read |
| `D+2C/30` | Steering limits | Radians. Lower limit first |
| `D+B4`, `D+C0` | Negative-X grip and axis | Getter side 0 (`340820…340960` index `9C + 18 × (side xor 1)`) |
| `D+9C`, `D+A8` | Positive-X grip and axis | Getter side 1 |

`BikeRig::local_grips[0]`, `local_axes[0]` and `pegs[0]` use the same
negative-X index, which the rig calls left. Parse `Geometry` from the
raw block. `BikeRig` normalizes the axis and drops `D+04/14/18`.

## Order of operations

1. `3B0CB0` reads the two grips and stores side 0 at `a0` and side 1 at
   `a1`. It writes X, Y and Z only. The fourth word of each grip buffer is
   left unchanged.
2. With `t2` set, it stores the axes `(D+C0…C8, 0)` at `a2` and
   `(D+A8…B0, 0)` at `a3`. Otherwise it stores `(3F34FDF3, BF34FDF3, 0, 0)`
   and `(BF34FDF3, BF34FDF3, 0, 0)`, which is ±0.707 rather than √½.
3. `3409A0(D wrapper, sp+20, f12 = B+784)` builds a matrix on the VU0
   stack. The matrix is a set of rows: turned X, Y and Z and a translation.
   1. `473050` pushes the stack. `4751FC` loads the identity.
   2. `4755EC(D+04, D+08, D+0C)` sets `row3 = row0·x + row1·y + row2·z + row3·1`
      on the accumulator, one multiply-add per term.
   3. Rake `θx = atanf((D18 − D0C) / (D14 − D08)) × 42652EE1`, which is
      57.29578. `4A5A68` matches `gt3r::ee::atan` in constants, reductions and
      multiply-add order. `475730(θx)` turns rows 1 and 2:
      `row1 = row1·c + row2·s`, then `row2 = row2·c − old row1·s`.
   4. Clamp `F+680`: if below `D+2C` use it, else if `D+30` is below use that.
   5. `θy = (angle × 43340000) / 40490FDA`, which is 180 divided by π
      rounded down to a float, one word below `40490FDB`. `475758(θy)` turns rows 0 and 2: `row2 = row0·s + row2·c`, then
      `row0 = row0·c − old row2·s`.
   6. `4752F8` stores the four rows at `sp+20`, and `4730A8` pops the stack.
4. `453CD8` transforms `a0`, then `a1`, as points:
   `((m00·x + m10·y) + m20·z) + m30` per lane, with matrix × vector products.
   `453E30` transforms `a2`, then `a3`, as four-word directions with
   `+ m30·w`. It writes a fourth word, which is zero for these inputs.

Each turn acts in the frame left by the previous one. A local point is
turned about Y by steering, then about X by rake, then moved to the head.
Swapping the two turns moves a grip by centimetres.

### Degrees to sine and cosine

`475730` and `475758` call `4750F8`, then `vcallms 78` or `B8`. These are
two of the four rotation programs mentioned in [rider checks](rider.md#checks).
For each lane `4750F8` takes `a` (cosine) or `a − 90°` (sine) and computes
the following with FPU rounding.

```text
k = trunc(a × 3BB60B61)               1/180
r = (90 − a) × 3C8EFA35               π/180
r = r − (π if the sign bit of a is set, else +0)
r = r + float(k) × 40490FDB
r = r × (−1 if (k + sign mask of a) is odd, else +1)
```

`vf1.x` holds the sine argument and `vf1.y` the cosine argument. The shared
micro routine at `10…50` evaluates an odd polynomial on both lanes with
VU multiply-adds. The I register takes effect in the pair after the one
that loads it, so the coefficients pair with these powers.

```text
acc = x³ × BE2AAAA4
acc = acc + x⁵ × 3C08873E
acc = acc + x⁷ × B94FB21F
acc = acc + x  × 1
sin = acc + x⁹ × 362E9C14
```

Powers are `x² = x·x`, `x⁴ = x²·x²`, `x³ = x²·x`, `x⁵ = x⁴·x`,
`x⁷ = x⁴·x³` and `x⁹ = x⁴·x⁵`. Like the [rider harness](../../tools/tt_rider.cpp),
the port runs the pairs in sequence and rounds each product before the add,
as `ps2f::madd` and `gt3r::ee::madd` do. The results include cos 0° = 1
exactly, sin 0° = 2⁻²² (from `180 × (π/180) − π`) and cos 90° = +0.

## Outputs

[`grips::targets`](../../src/tt/rider_grips.h) returns the four buffers in
the order of `3B0CB0`'s pointer arguments. The producer passes these
locations.

| Index | Grip | Axis |
|---|---|---|
| 0, negative X, D+B4/C0 | `a0 = sp+4A0` | `a2 = sp+4C0` |
| 1, positive X, D+9C/A8 | `a1 = sp+4B0` | `a3 = sp+4D0` |

The first reads after the call are as follows.

- `3B36C8` takes the grip midpoint in X and Y and the larger Z.
- `3B45E0` reads both grip Z values.
- `3B6220` reads both axes for the turned palm directions.
- `3B706C` reads grip 0.

The springs and gesture adjustments that produce the desired grips at
`J+108…11C` and record `R+38/44/68/74` come after this point and are not part
of this function. `bar_matrix` exposes the 16 words at `3B0CB0`'s `sp+20`
for comparison at `3B0F14`.

`3409A0` is also called from `382E98` and `3AF120` (VehicleGeometry). Those
paths are not covered.

## Checks

[`test_rider_grips`](../../tests/test_rider_grips.cpp) uses a synthetic rig
with a nonzero head X and different left and right grips. It checks:

- the getter index mapping and raw-word parsing
- hand-derived sine and cosine words at 0°, 90° and 180°
- sine accuracy within 2·10⁻⁶ over ±720°
- grips and axes within 2·10⁻⁶ of a double-precision model, across and
  beyond both steering limits
- detection of a swapped turn order
- bit-identical results at and past each limit
- the fixed second-seat axes

On a supplied bike, the outputs agree with the earlier host-float expression
in `rider_pose.cpp` to within about 10⁻⁶ m. No TT execution was compared.

To build outside the tree, compile `tests/test_rider_grips.cpp` and
`src/tt/rider_grips.cpp` with C++20 and these include directories:

- `src`
- `engine/gt4r/src`
- `engine/gt3r/src`

Link `libgt3r_engine.a`.

## Open points

- [RiderCheck](../../tools/tt_rider.cpp) now reads the four returned
  vectors at `3B2990`. The 1,200-step Tsukuba run matched all 57,600
  XYZ words on four bikes, including updates that reuse the previous
  skeleton. The caller reads three components per vector. The temporary
  4×4 matrix and fourth components are outside that comparison.
- The VU0 rounding of multiply-add follows the interpreter model. Console
  rounding is unverified.
- In [J-5](physics.md#the-second-fuji-slalom), the active rear rider
  uses the fixed axes transformed by the steering matrix. Both the
  output vectors and the resulting arm joints agree with TT at each
  step through the last recorded packet.
