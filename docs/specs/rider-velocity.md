# Seated rider velocity and spin

This page covers how the US 1.00 program produces the seat record words `J+6C/70/74` (velocity)
and `J+78/7C/80` (spin) on each tick while the rider is seated. When the rider separates, the
launch block `3B1AF4` reads them as `LaunchInput::velocity` and `LaunchInput::spin`, as described in
[rider-launch.md](rider-launch.md). Offsets use `J = B+A10` for the seat and `R = J+310`.
The native code is [rider_velocity.h](../../src/tt/rider_velocity.h) and the checks are in
[test_rider_velocity.cpp](../../tests/test_rider_velocity.cpp).

## Which function produces the words

The producer is the block `3B2D90…3B31D0` inside `3B0F80`. It is not `3D14B8`.

| Function | What it does with `J+6C…74` / `J+78…80` |
|---|---|
| `3B0F80` `3B2D90…3B31D0` | Writes both every seated tick (this page) |
| `3B0F80` `3B1AF4…3B213C` | Launch: reads both and writes back `record_velocity/record_spin` |
| `3D14B8` (from `3B5F40` and `3AF120@3B0290`) | Reads `J+6C…74` only (`3D1550…3D16B0`). It compares `|v|²` with `3E8E38E3` to scale the stride. It never touches `J+78` |
| `3BB810` (from `32EF68`) | Reads `J+6C…74` (`3BBC38…3BBCB0`, a dot product after the wall query) |
| `3BBE08` | Detached frames (see [fall.md](fall.md)) |
| `3AF120` | Placement: seeds the record and sets `J+10 = 1` (`3B0054`, `3B0840`) |

No other function calls the accessors `3ACE38/48/58` (spin) or `3ACDA8…3ACDF8` (seat point).
The provenance row in [rider-launch.md](rider-launch.md#inputs-and-provenance) that says
"During riding `3D14B8` maintains them" is therefore inaccurate. This page does not edit that file.

### Callers

`32EF68` calls `32F0D0(J, B, a2)` twice, at `32F01C` and `32F084`. `32F0D0` copies the words
`a2+0/4/8/10/14/18/1C` into `J+C10…C28`. When `2FED98(B) == 1` it tail-jumps to `3B0F80(J, B, a2)`.
For any other result it tail-jumps to `3C0A98`. `3B0F80` runs once per tick per seat. `f30` holds `frame+104`,
loaded at `3B1844`. `3D7318` stores the constant `42700000` (60) there, and `3C888888` (1/60) at `frame+100`.

## Order inside one call of 3B0F80

| Step | Address | Native |
|---|---|---|
| Frame `sp+10`: `frame+10 = 44EE18(B+68C, B+694, −B+690)`, `+100 = 1/60`, `+104 = 60` | `3B1054 → 3D1290 → 3D7318` | `from_euler(bike_angles)` |
| Launch: reads `J+6C/J+78` from the **previous** tick and writes them back | `3B1AF4…3B256C` | `launch_motion` |
| Shared tail. `J+1D68` update | `3B25A8…3B27BC` | caller |
| `J+190 = R+14`, `J+19C = R+20`, `J+1A8 = J+6C` (every call) | `3B29B0…3B2A3C` | `remember` |
| Seat base `sp+470…478` | `3B2A40…3B2C3C` | `seat_base` |
| Gate | `3B2C40…3B2C80` | `seated_runs` |
| Producer | `3B2D90…3B31D0` | `seated_motion` |
| `R+CC/D0/D4` seat shift for the **next** tick | `3B4D14…3B4DE8` | `RiderPose` (R `0xCC`) |
| `3D14B8` reads `J+6C` | `3B5F40` | — |
| `J+10 = 0` when it was 1 | `3BB088…3BB0AC` | caller |

### Gate (3B2C40…3B2C80)

`s0` is set at `3B2670…3B26A0`. It is 1 when `J+10 == 0` and `0 < J+28C`, where `J+28C` is the
detach timer **after** the launch block (`3AD628`). Then:

```text
if J+10 != 0:             run          (J+1D74 = 1)
elif J+1D68 == 3:         return       (J+1D74 = 0, branch to 3BB0B4)
elif s0:                  return       (J+1D74 = 1, branch to 3BB0B0)
else:                     run
```

On the launch frame `3B1AF4` writes `J+28C = 1/60`, so the producer does **not** run after a launch.
`LaunchInput::velocity/spin` are the values from the last seated tick.

## Arithmetic (3B2D90…3B31D0)

Every operation is a single EE float operation, in this order:

```text
q_old = 452918(R+20, R+24, R+28)                    from_euler, the previous tick's bike angles
c     = (−q_old.x, −q_old.y, −q_old.z, q_old.w)
q_new = frame+10                                     3AED60 copy
d     = 4509C0(q_new, c)                             q_new · c
(axis, angle) = 453928(d)
rate  = angle · 60
J+78  = (axis.x·rate, axis.y·rate, axis.z·rate)
R+14  = B+8F4/8F8/8FC
R+20  = (B+68C, B+694, −B+690)
local = (R+CC + sp+470, R+D0 + sp+474, R+D4 + sp+478)
P     = R+14 + 450CB8(q_new, local)                  rotate
J+60  = J+10 ? 0 : (P − J+54)·60                     per component
J+54  = P
J+6C  = J+60
J+84  = (J+6C − J+1A8)·60
```

`4509C0` is the scalar Hamilton product. It copies `a` to the stack and overwrites it:

```text
x = ((b.w·a.x + a.w·b.x) − b.y·a.z) + a.y·b.z
y = ((b.w·a.y + a.w·b.y) + b.x·a.z) − a.x·b.z
z = ((a.x·b.y − b.x·a.y) + b.w·a.z) + a.w·b.z
w = ((a.w·b.w − a.x·b.x) − a.y·b.y) − a.z·b.z
```

This is not `posture::mul`, which is GT4's VU0 version and uses `madd`. `453928` computes:

```text
c = min(max(q.w, −1), 1)
h = 3FC90FDA − asinf(c)            4EE530 → 4EFB20
s = sinf(h)                        4A5D18
angle = h + h
axis  = s == 0 ? (0,0,0) : q.xyz · (1/s)
```

There is no shortest-path flip, so `w < 0` gives an angle above π. `asinf(1)` comes out one place
below π/2 because the EE's `1 · π/2` drops a bit. For that reason the identity has
`angle = 2⁻²² (34800000)`. Its `xyz` is exactly zero, so the spin is exactly zero. With unchanged
angles, `d.xyz` is exactly zero because `p + (−p) − q + q` cancels. A parked bike therefore has
exactly zero spin and velocity.

### Seat base (3B2A40…3B2C3C)

`sp+140` is `340408(sp+140, B)` (the `BikeGeometry` view). Let `gx`, `gy` and `gz` be the returns of
`3404F8`, `340558` and `3405B8`. When `4172F0()` (the option record) is non-null, each of these
adds `417200/417218/417230` of that record to the geometry word `+84/+88/+8C`. Let `fit` be `382418(sp+410)`,
which is `381890(lb +3, lbu +16) · 0.01`. Then:

| Seat (`sp+9B8`, `J+1D60 == 0`) | `sp+470` | `sp+474` | `sp+478` |
|---|---|---|---|
| seat zero | `gx` | `gy + 3D4CCCCC` | `gz + fit` |
| other | `gx` (`340618 = j 3404F8`) | `(gy + 3D4CCCCC) + 3D4CCCCC` (`340630`, then the caller) | `gz + 3EB33333` (`340660`) |

`seat_base()` performs only these additions. The caller reads the bike rig and the riding form.

## Helper equivalence

| TT | Online Beta | Native | Evidence |
|---|---|---|---|
| `452918` | `58EAC0` | `posture::from_euler` | as in rider-launch.md |
| `44EE18` | `58AFC0` | `posture::from_euler` | the instruction words equal `452918` apart from the call targets (diffed) |
| `4509C0` | `58CB68` | `quat_product` | identical in the Beta. The order above was read from the code |
| `453928` | `58FAD0` | `axis_angle_of` | same as the Beta apart from 2 jumps |
| `4EE530 → 4EFB20` | `5CE4D8` | `posture::asin` | all 15 constants match, including `pio2_lo` `33A22168` |
| `4A5D18` | `50E9F0` | `gt3r::ee::sin` | same reduction (`x+π/2`, `×1/π`, `adda`, sign bit) and `BE2AAAA4/3C08873E/B94FB21F/362E9C14` |
| `450CB8` | `58CE60` | `posture::rotate` | operand order checked. `a0`=q, `a2`=v, `a1`=out |
| `3AED60` | `24B990` | copy | identical |

In the Online Beta `3B0F80` is `24DBB0`. Its seated block `24F9xx…24FDFC` differs from TT only in
register allocation. Between the gate and the producer, the look block at `3B2D08…3B2D20` differs: the Beta calls
`26F768 → 24A480` there. That block writes only `sp+9FC/A00`, which the producer does not read.

## Native interface and call order

```cpp
SeatedMotion s;                       // persistent per seat
// placement: seed s, set J+10 = 1
// every tick, in 3B0F80 order:
//   1. if launching: LaunchInput{.velocity = s.velocity, .spin = s.spin,
//                                 .origin = s.origin, .angles = s.angles, …}
//      then s.velocity = m.record_velocity; s.spin = m.record_spin;
//   2. remember(s);
//   3. if (seated_runs(J10 != 0, J1D68, J28C)) seated_motion(s, {
//          .bike_angles = {B+68C, B+694, -B+690}, .bike_origin = B+8F4..,
//          .seat_shift  = R+CC.. from the previous tick's RiderPose,
//          .seat_base   = seat_base(seat_zero, gx, gy, gz, fit),
//          .reset       = J10 != 0 });
//   4. RiderPose writes the new R+CC; 3D14B8 may read s.velocity
//   5. if (J10 == 1) J10 = 0;
```

[RiderState](../../src/tt/rider_state.cpp) owns the frame history.
`RiderPose` copies the resulting origin and angles into the riding record.
`3AF120` places the rider at the new bike transform before the first
ordinary step following a timed return.

## Validation and limits

The [Fuji comparison](fall.md#continuous-native-fall) checks the first 36
riding ticks, feeds their native motion into the launch and resumes the
comparison on return. [Seat shift](rider-shift.md) and [placement](rider.md#continuous-riding)
run in EE single precision. The game uses typed seat state in place of
writing the original display scheduling words. Inactive passenger slots
and all mode-3 branches have not been checked in a running field.
