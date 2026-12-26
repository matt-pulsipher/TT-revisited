# Seated rider stride

This page covers how the US 1.00 program places the seated rider's boots on the ground while the
bike stands or walks. The function is `3D14B8`, with its phase helper `3D13C0`. The primary seat
producer `3B0F80` calls it once, at `3B5F40`, and then applies a height-dependent spread at
`3B5F68…3B5FB8`. Offsets use `J = B+A10` for the seat and `R = J+310`, as in
[rider-velocity.md](rider-velocity.md). The native code is
[rider_stride.h](../../src/tt/rider_stride.h) and the checks are in
[test_rider_stride.cpp](../../tests/test_rider_stride.cpp).

The boot phase logic from `3B61B0` on is out of scope. It reads and rewrites the same boot words.

## Call site (3B5F00…3B5FB8)

```text
if sp+9D8 == 0: skip to 3B5FBC          (the stand flag, 3B26C8 from 2FE518)
f0 = 3D14B8(a0 = sp+10 frame, a1 = [sp+9AC] ground, a2 = sp+470 seat,
            a3 = sp+480 peg 0, t0 = sp+490 peg 1,
            t1 = [sp+890] ^ 1, t2 = [sp+894] ^ 1, t3 = J+C4C)
sp+A20 = 0
sp+A24 = f0 · 0.5                        (pelvis turn target)
if sp+9CC != 0:                          (3AD848 of the bike geometry, 3B2634)
    s = (1 − h) · 0.025 + h · 0.08       h = sp+9F4, s summed in that order
    J+120 −= s                           ([sp+2E0], boot 0 x)
    J+12C += s                           ([sp+320], boot 1 x)
```

The spread runs whether or not `3D14B8` wrote the boots. When neither support flag is set, the
stored boots therefore move outward by `s` on every call until something rewrites them. The
program's constants are `3CCCCCCC` and `3DA3D70A`. The EE's `1 · x` drops the last place, so at
`h = 0` and `h = 1` the spread is `3CCCCCCB` and `3DA3D709`.

The frame at `sp+10` comes from `3D1290`. Word `+0` is `B`, `+100` is `1/60`, `+120` is a handle
to `R`, and `+128` is a handle to `J+40`. The `3AD…` accessors therefore add their offset to `J+40`.

Related writes outside the range:

- `3B5E18` sets `J+268 = 0` when `sp+9DC != 0`.
- `3B1B04` writes `J+268` during launch.
- `sp+480/484/488` is last written at `3B560C…3B5634`.
- `sp+490/494/498` is last written at `3B5BD8…3B5BF8`.
- `sp+470…478` is the seat base from [rider-velocity.md](rider-velocity.md#seat-base-3b2a403b2c3c).
- `sp+890` and `sp+894` are set at `3B5DC8` and `3B5DE0`.

## 3D14B8

| Input | Source |
|---|---|
| `speed` | `B+6E4` (`F+5E0`, signed) through `frame+0` |
| `dt` | `frame+100` (`3C888888`) |
| `velocity` | `J+6C/70/74` (`3ACE08/18/28`) |
| `origin` | `R+14/18/1C` (`3AC860/870/880`) |
| `angles` | `R+20/24/28` (`3AC890/8A0/8B0`) |
| `seat` | `a2`. x and y feed the turn, z feeds both boots |
| `pegs` | `a3`, `t0`. All three words of each |
| `support` | `t1`, `t2` |
| `distance` | `J+268` (`3AD5F8`), read and written |
| ground | `a1`, used through `34B590 → 34B5B0` |

`t3` (`J+C4C`) is stored in `sp+F0` as the hint word for `34B5B0`. That function only writes the
word, and `3D14B8` never reads it again.

The outputs are the return value `f0` and `J+120/124/128` and `J+12C/130/134` (`3AD0D8…3AD128`).

Each step below is one EE operation, in the order given:

```text
if !support0 && !support1: return 0                       (nothing written)
v = clamp speed: if 5/3.6 <= v: v = 5/3.6 elif v <= −5/3.6: v = −5/3.6   (3FB1C71C)
J+268 = J+268 + v·dt
L, H = 0.35, 0.1
s = sqrt((vx·vx + vy·vy) + vz·vz)                         (sqrt.s)
if s < 1/3.6:                                             (3E8E38E3)
    r = s / (1/3.6)
    if r < 0.5: L, H = 0.175, 0
    else:       L, H = r·0.35, ((r − 0.5) + (r − 0.5))·0.1
step0 = 3D13C0(J+268, L, H, side 0); step1 = 3D13C0(J+268, L, H, side 1)
J+268 = d − float(trunc(d / (L + L)))·(L + L)             (after both steps)
q = from_euler(R+20, R+24, R+28) (452918); q* = (−x, −y, −z, w)
boot_i = (peg_i.x, peg_i.y, seat.z) + step_i
a = atan2(boot0.z − seat.z, −(boot0.x − seat.x))          (4A5B78 = posture::atan2)
lim = support0 && support1 ? 25° (3EDF66F1) : 10° (3E32B8C1)
turn = min(lim, max(−lim, a))
boot_i = rotate(q, boot_i) + origin                       (450CB8)
plane_i = 34B590(ground, boot_i)                          (boot 0 first, both before use)
boot_i.y = −((n.x·x + n.z·z) + d) / n.y
boot_i = rotate(q*, boot_i − origin)
boot0 += (−0.05, +0.05, +0); boot1 += (+0.05, +0.05, +0)
boot_i += step_i
J+120.. = boot0; J+12C.. = boot1                          (both, always)
if support_i && 6.25 <= |boot_i − peg_i|²: boot_i words = peg_i
return turn
```

The squared distance is `((dx·dx) + (dy·dy)) + dz·dz`. The step is added twice: once before the
ground query, and again after the return to the bike frame. In z the boot is therefore
`seat.z + 2·step.z` on flat ground. The turn uses boot 0 before the ground query. It is computed
whenever either boot is supported.

`34B590` calls `34B5B0` with the point lifted by 1 m. A hit returns the triangle's normal and
offset. A miss returns `{(0, 1, 0), 0}`, which puts the boot at world y = 0. This is the same
contract as the floor query in `fall::Scene::lookup` and `cast_down` in
[rider_doll.cpp](../../src/tt/rider_doll.cpp). The y division does not check for `n.y = 0`.

### 3D13C0 (phase)

The arguments are `a0` (out), `a1` (side), `f12` (distance), `f13` (L) and `f14` (H):

```text
t = d · (0.5 / L); if side == 0: t = t − 0.5
u = t − float(trunc t); if t < 0: u = u + 1
u <= .25: (0, 0, (−u·L) + (−u·L))
u <= .75: (0, (−(u − .25)·(u − .75))·H, (−L·0.5) + ((u − .25)·L + (u − .25)·L))
else:     (0, 0, L·0.5 − ((u − .75)·L + (u − .75)·L))
returns (L + L)·u                                          (unused by 3D14B8)
```

## Native interface

`stride::advance(distance, Input, Ground)` is `3D14B8`. The only history it needs is
`distance` (`J+268`). `stride::seat_stride(Seat&, Call, Ground)` is the call site. `Seat` holds
`J+268` and the two boot vectors. The boots are stored because the spread updates them in place.
`stride::road_ground(road)` adapts a `RoadGround` in the same way as the detached rider does.

| Native | Address |
|---|---|
| `shape` | `3D1668…3D16F8` |
| `step_offset` | `3D13C0` |
| `wrap` | `3D1748…3D179C` |
| `spread` | `3B5F68…3B5FA0` |
| `cast_down` | `34B590 → 34B5B0` |

## Differences from the earlier approximation in rider_pose.cpp

- The distance is wrapped after the steps, using a truncation. It is not wrapped first with
  `fmod`.
- `L` and `H` follow the piecewise rule above. Below 0.5 km/h of `|J+6C|` the stride is 0.175 m
  with no lift.
- The turn is computed whenever either boot is supported. Its limit is 25° only when both are.
- Both boots are always written. The reset to the peg is a 2.5 m distance test on supported boots
  only. There is no "target below seat" test.
- The spread is `(1 − h)·0.025 + h·0.08` on x, applied in place to the stored boots. The extra
  5 cm is part of `3D14B8`.
- The query point keeps the peg's y plus the step. The seat's y is not used.

## Open points

- The callers' flags (`sp+890/894`, `sp+9D8`, `sp+9DC`, `sp+9CC`) and `h = sp+9F4` are inputs here.
  Their derivations are not ported on this page.
- `3AF120` also calls `3D14B8`, at `3B0290`, during placement. That call's arguments were not
  examined.
- The `RoadGround` adapter converts the host-float normal and offset with `F(float)`, as the doll
  does. Bit exactness depends on `RoadGround` holding the program's values.
