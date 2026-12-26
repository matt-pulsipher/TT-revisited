# Fitted knee opening

This page covers the reset-only block `3B31D4…3B36B4` of the riding producer `3B0F80` in TT US 1.00.
It fits a two-bone left leg from the hip to the left peg. It then measures how far the knee sits
outboard of the peg line in the horizontal plane and stores the result, scaled to `[0, 1]`, in `J+1E4`.
It copies `J+1E4` into the knee spreads `R+98/9C`. Offsets use `J = B+A10` (producer `a0`), `R = J+310`
and `S` = producer `a2` (`sp+998`), the previous fitted skeleton.
The native code is [rider_opening.h](../../src/tt/rider_opening.h). The synthetic checks are in
[test_rider_opening.cpp](../../tests/test_rider_opening.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

## Gate and outputs

`3B31CC` calls `3ACC80` (`J+10`). If the word is zero, `3B31D8` branches to `3B36B4` and the block does nothing.
`J+10` is set by placement (`3AF120`) and cleared at `3BB088…3BB0AC` at the end of the call, so the block
runs on the first tick after placement.

| Word | Written at | Value |
|---|---|---|
| `J+1E4` | `3B3680` (delay slot of `jal 3ACA70`, through `3AD408` on `J+40`) | `opening` |
| `R+98` | `3B369C` (`3ACA70`) | `J+1E4` reloaded |
| `R+9C` | `3B36B0` (`3ACA80`) | `J+1E4` reloaded |

[rider_knee](rider-knee.md) already models the two copies as `snap_knees`. The caller stores
`knee_opening(...).opening` into `J+1E4` and then calls `snap_knees(spread, opening)`.

Every other value the block writes is a stack slot (`sp+580…628`) or a scratch register. After `3B36B4`, the
program writes each of these slots before it reads it: `580…588` at `3B36E4…370C`, `590…598` by `sq` at `3B3938`,
`5A0` through `3E7FC8` at `3B3AF0`, and the rest at `3C14…3CFC` and `5810/5818`. `5A8`, `5AC` and `5B8` are not
referenced again. `f20` and `f22` are rewritten at `37BC` and `375C` before any read. `s0` is rewritten at `3850`,
`s1/s2/s3/s4/s5` before their next use (`400C`, `46AC`, `4C8C`, `452C`, `5534`), and `fp` still points at `sp+590`.
Nothing else from the slice therefore survives it. In particular, `f22 = 0` (`3B31E0`) is local to this path.

## Inputs

On entry, the registers are `s0 = sp+5C4`, `s1 = sp+5C8`, `s2 = sp+5D8`, `s3 = sp+5D4`, `s4 = sp+5B4`, `s5 = sp+5B8`,
`fp = sp+590` and `s7 = J+40`. They are set at `3B2E74` and `3B30AC…3B30D0`.

| Native | Program | Source |
|---|---|---|
| `hip_joint` | `S+50…58`, `lq` at `3B3234` | Pelvis plate `+50`. `3E4648` puts node 0 at `S+0`. `3E47D8` places the left thigh at `rotate(S+10, S+50) + S+0`. This word is `Skeleton[kPelvis].left`. |
| `thigh` | `S+70` vf5 at `3B31F8` | The object's vptr is at `+20`, and slot `+28` is vf5 = `3D9358`, which returns `lwc1 +40`. This is the same entry for `StickBone` (`5D7238`) and `PlateBone` (`5D71E8`). Node 1 is `S+70`, so the value is `Skeleton[kLThigh].len`. |
| `shank` | `S+110` vf5 at `3B321C` | Node 2, `Skeleton[kLShank].len` |
| `seat` | `sp+470…478` | `3B2A40…3B2C3C`, [`seat_base()`](rider-velocity.md#seat-base-3b2a403b2c3c) |
| `peg` | `sp+480…488` | `3B2AC0…3B2B10` (seat zero) or `3B2BB4…3B2C04` (other seats). See `peg_point()` below. |

`opening_input()` reads the first three from a `posture::Skeleton`. Only the left leg is read.

### Peg point (`peg_point`)

The geometry view `sp+140` holds `D` at `+60` of the model (`3404E0`). For leg 0 the accessors read
`D+D8/DC/E0` (`+CC/D0/D4 + 12·(leg ^ 1)`). These are `BikeRig::pegs[0]`, which parses the same words.

| | x | y | z |
|---|---|---|---|
| Seat zero (`sp+9B8`) | `340690` | `3406D0 + 3CF5C28F` (0.03, `3B2AE0`) | `340768` |
| Other seats | `3407A8 = j 340690` | `(3406D0 + 3E0F5C28) + 3CF5C28F` (`3407C0`, then `3B2BD4`) | `340768 + 3E75C28F` (`3407F0`) |

When `4172F0()` returns a record, `3406D0` computes `y = 4171B8(record) + y`. `4171B8` is
`mtc1 zero, f0; jr ra`, so the added term is `+0`. The only effect is that a `−0` word becomes `+0`.

## Order of operations

`(+)` and `(−)` are EE single operations in the order the instructions use. Each product is `fs·ft`.

1. `3B3240…3B3300`: `hip = (−hip_joint) + seat`, written to `sp+580…588`.
2. `3B3304…3B33BC`: `d = peg − hip`, `distance = sqrt.s(((dx·dx) + (dy·dy)) + (dz·dz))`, and
   `direction = (dx/distance, dy/distance, dz/distance)` with three `div.s` operations (not `rsqrt`). The direction is written to
   `sp+590…598` and `sp+5A0…5A8`.
3. `3B33EC`: `3E7410(sp+5A0, thigh, shank, distance)` (see below). `3B33F4` reads `f12 = sp+5A8`.
   - If the triangle forms, this is `out[2]`, the angle between the thigh and the hip→peg line.
   - Otherwise, `3E7410` writes nothing and `sp+5A8` still holds `direction.z`. The program then uses
     `direction.z` as the hip angle. This happens whenever the peg is beyond `thigh + shank`.
4. `3B33FC…3B34C0`: `w = (+0, +0, −1)` (`f22`, `BF800000`) and
   `c = ((u.y·w.z) − (u.z·w.y), (u.z·w.x) − (u.x·w.z), (u.x·w.y) − (u.y·w.x))`. Each component is a separate
   `mul.s/sub.s`, not the VU0 `posture::cross`. Then `axis = c · rsqrt.s(1, ((cx²) + (cy²)) + cz²)`, which is the same as `posture::normalized`.
5. `3B34BC`: `turn = 4514F0(axis, hip_angle)`. Its 35 instruction words are identical to `44E020`, which is
   `posture::axis_angle` (half angle, `4A6328` sincos, `(axis·s, c)`).
6. `3B34D4`: `thigh_direction = 450CB8(turn, direction)` = `posture::rotate` (`a0 = q`, `a1 = out`, `a2 = v`).
7. `3B34E8…3B35B4`: `knee = thigh_direction·thigh + hip`, with each component computed as `(r·thigh) + hip`.
8. `3B35B8…3B362C`: `reach = sqrt.s(((hip.x − knee.x)²) + ((hip.z − knee.z)²))`, the horizontal hip–knee distance.
9. `3B3618…3B3644`:
   `peg_angle = 3AD8E0(hip.x, reach, peg.x − (−0.05))`, with the constant `BD4CCCCC` and the operation `sub.s`.
   `knee_angle = 3AD8E0(hip.x, reach, knee.x)`.
10. `3B364C…3B366C`: `opening = min.s(max.s(peg_angle − knee_angle, +0), 3FC90FDA) / 3FC90FDA`.
11. `3B3670…3B36B0`: store `J+1E4`, `R+98` and `R+9C` as described in the table above.

As a picture: the knee turns from the hip→peg line toward `−z`, because the axis is `u × (0, 0, −1)`. Both
angles are measured from `+x` around the hip in the x–z plane, using the knee's horizontal radius for both. The opening is
positive when the knee lies farther toward `+x` than the point 5 cm outboard of the peg (`peg.x + 0.05`).
This geometric reading follows from the arithmetic. It has not been checked against how the game looks.

### 3E7410: triangle angles

`3E7410(out, a = f12, b = f13, c = f14)` returns `v0 = 0` without writing anything in these cases:

- any side `< 0` (`c.lt`, so `−0` passes);
- `a + b < c`, `b + c < a` or `c + a < b`.

Otherwise it computes `aa = a·a`, `bb = b·b`, `cc = c·c` and calls `3E73A0` twice through its own `sp+0`:

- `3E73A0(x, y, xx, yy, zz)`: if `0 < x·y`, it writes `3FC90FDA − asin(((xx + yy) − zz) / ((x + x)·y))`
  (`4EE530 → 4EFB20` = `posture::asin`). Otherwise it **writes nothing**.
- `out[0] = 3E73A0(a, b, aa, bb, cc)`: the angle between `a` and `b`, which is the knee.
- `out[1] = 3E73A0(b, c, bb, cc, aa)`: the angle between `b` and `c`. If this call does not write, `out[1]` repeats `out[0]`.
- `out[2] = (40490FDA − out[0]) − out[1]`: the angle between `a` and `c`, which is the hip. `out[3…5] = a, b, c`.

If `a·b ≤ 0`, the first call leaves `sp+0` uninitialised, so all three angles are undefined in the program.
The native code uses `+0` for that word and sets `LegTriangle::undefined`. Real skeletons have positive
thigh and shank lengths, so this case needs a zero-length bone. `posture::triangle_angle` (`4233C0`) differs from `3E7410`
in its checks and does not stand in for it.

### 3AD8E0: bounded arccosine

`3AD8E0(a = f12, b = f13, c = f14)`: `t = (c − a) / b`. If `1 < t` it returns `+0`. If `t < −1` it returns
`40490FDA`. Otherwise it returns `3FC90FDA − asin(t)`. At `t = 1` the result is a hair above zero, because `asin(1)`
loses a bit (see [rider-velocity.md](rider-velocity.md#seat-base-3b2a403b2c3c)). Division by zero gives ±max (the EE
divider), so a knee directly above or below the hip (`reach = 0`) produces `+0` or `π` depending on signs.

## Helper equivalence

| TT | Native | Evidence |
|---|---|---|
| `3D9358` (bone vf5) | `Bone::len` | `jr ra; lwc1 f0, 40(a0)` |
| `3E4648` | `posture::Node` order | Jump table at `5F8CA0`: node 0 → `+0`, 1 → `+70`, 2 → `+110` |
| `3E7410`, `3E73A0` | `leg_triangle` | Read instruction by instruction, including the unwritten-output paths |
| `3AD8E0` | `bounded_acos` | Read instruction by instruction |
| `4514F0` | `posture::axis_angle` | Words identical to `44E020` ([rider-constraints.md](rider-constraints.md)) |
| `450CB8` | `posture::rotate` | [rider-velocity.md](rider-velocity.md#helper-equivalence) |
| `4EE530 → 4EFB20` | `posture::asin` | [rider-velocity.md](rider-velocity.md#helper-equivalence) |
| `340690 / 3406D0 / 340768 / 3407A8 / 3407C0 / 3407F0 / 4171B8` | `peg_point` | Read instruction by instruction |

## Consumers

Placement (`3AF120`) zeroes `J+1E4` at `3B007C` (`f20 = 0`). Otherwise only this block writes it
(the other `3AD408` calls are reads at `3B6BE0`, `3B6C08` and `3B6C6C`). [rider_knee](rider-knee.md) reads it as `KneeInput::opening` in the knee block
(`3B6BD4…3B6C10` and the turn arm). `R+98/9C` are the knee spreads, which that block then integrates.

## Validation and limits

The unit test uses an independent double-precision model.
The [placement test](rider.md#continuous-riding) also checks the actual
`J+1E4` result, both knees and each spring velocity. Height supplies
the pelvis plate and limb lengths. The [bike rig](../../src/tt/bike_rig.cpp)
supplies the peg and saddle dimensions. `382418` supplies the signed
seat correction via the current style.

- The uninitialised `sp+0` case of `3E7410` (`a·b ≤ 0`) cannot be reproduced. The native code uses `+0`.
- `ee::max/min` follow the instruction operand order (`max.s fd, fs, ft → max(fs, ft)`). Tie behaviour between ±0 has not been checked on
  hardware.
