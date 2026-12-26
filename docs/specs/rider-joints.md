# Detached rider joint pass

`335FC8` calls `3375D8(D, planes, h)` once per substep: after the
contact passes, before the second resolve and the integration. See
[falls](fall.md#substeps-and-contacts). `planes` is the caller's array of
per-segment ground planes at `sp+370`, at 0x20 bytes each. The pass reads
only segment 0's normal. `h` is the substep interval `dt / D[10DC]`.
The GT4 Online counterpart is `268318`. Ignoring jump targets, the
two differ only in the addresses of the two static vectors
(`585390 = (−1,0,0)` and `585360 = (1,0,0)`). `3303E8` matches
Online's `261128` under the same comparison.

The pass writes the angular acceleration (`+E0`) of the eleven segments,
the roll-over timer `D+10E8` and, conditionally, the corner flags of
segments 0–2. It adds no linear force. It does not call `3C6110`.
Constants are listed with the raw bits that the source uses.

[`rider_joints.cpp`](../../src/tt/rider_joints.cpp) implements this pass.
The helper routines it calls have the same operations as the existing
posture math. `3E6258/3E6290/3E62C8` are the `x/y/z_axis` functions
(`44DA00/44DAC0/44DB80`). `3E6350` is `rotate` (`454070`).
`3E7EB0` is `signed_angle` (asinf `4EFB20`, π/2 as `3FC90FDA`,
negated when `dot(b, axis×a) < 0`). `44F728` is `slerp` (sinf `4A5D18`).
`453F60` is the VU0 cross product.

## Order

1. **Forearm pushes** (`3303E8`), gated by the `+130` corner flags.
   Segment 5 extends along +X, so its far-end corners are 0, 2, 4 and 6.
   Segment 6 extends along −X, so its far-end corners are 1, 3, 5 and 7.
   Corner bit 4 selects the −Z face.

   | Flags set | Call |
   |---|---|
   | seg 5: 4 or 6 | `push(3, 5, (−1,0,0), +k)` |
   | seg 5: 0 or 2 | `push(3, 5, (−1,0,0), −k)` |
   | seg 6: 5 or 7 | `push(4, 6, (1,0,0), +k)` |
   | seg 6: 1 or 3 | `push(4, 6, (1,0,0), −k)` |

   `k = 429D1462` (78.54). `push(a,b,v,k)` takes
   `c = rotate(qa,v) × rotate(qb,v)`. It returns unless `0.001 (3A83126E)
   < ((cx²+cy²)+cz²)`. Then `n = c·rsqrt(1,|c|²)`; `αa += n·k`, `αb += n·(−k)`.
2. **Elbows and knees.** For each (upper, lower) pair (3, 5), (4, 6),
   (7, 9) and (8, 10), let `m = slerp(qu, ql, 0.5)`. The axis is
   `rotate(m,(−1,0,0))`, `rotate(m,(1,0,0))`, `y_axis(m)` and `y_axis(m)`
   respectively. Then `θ = signed_angle(z_axis(qu), z_axis(ql), axis)`
   and `αl += (axis·θ)·100 − ωl·20`. The upper segment gets no reaction.
   The damping uses the lower segment's full spin. The spring term is
   **not** negated. A turn of the lower segment about the long axis
   produces acceleration in the same direction.
3. **Spine.** Compute every axis of `q0, q1, q2` first. Then
   `a = ∠(z0,z1 about y0)`, `b = ∠(z1,z2 about y1)`,
   `c = ∠(z0,z1 about x0)`, `d = ∠(z1,z2 about x1)`. These are
   whole angles between the Z axes, not projections. Then apply, in
   order:

   ```text
   α1 += ((−y1)·a)·144 − (y1·dot(ω1,y1))·24
   α2 += ((−y2)·b)·144 − (y2·dot(ω2,y2))·24
   α1 += ((−x1)·c)·100 − (x1·dot(ω1,x1))·20
   α2 += ((−x2)·d)·100 − (x2·dot(ω2,x2))·20
   ```

   Here ω1 and ω2 are copied before this step. The stiffnesses are
   `43100000`, `41C00000`, `42C80000` and `41A00000`.
4. **Twist flag.** If `D[10FC] ≠ 0` and `0 ≤ dot(ω0, x0)`, add
   `rotate(qi, (2π,0,0))` to `αi` for i = 0, 1, 2. 2π is `40C90FDA`.
5. **Roll-over.** Let `down = −n0`, where `n0` is segment 0's plane
   normal. If `!(0.866025 (3F5DB3D7) < dot(z0, down))`, set
   `D[10E8] = 0` and return. Otherwise `D[10E8] += h`. If
   `3375B0` (`0.125 < D[10E8]`) fails, return. If it passes, clear
   both corner sets of segments 0–2 (`3C5AB0`, `3C5A40`). If
   `0 < dot(ω0, y0)`, add `rotate(qi, (0,K_i,0))`. Otherwise add
   `rotate(qi, (−0,−K_i,−0))`. The values are `K = 20π, 10π, 5π`
   (`427B53D0`, `41FB53D0`, `417B53D0`). The timer is not reset after a
   kick. The kick is repeated in every substep until the face lifts.

## Corner flags

Each segment stores two sets of eight words: `+110` and `+130`.
`333E88` (segment against its plane) sets `+130[i]` for every flagged
corner and `+110[deepest]` for the deepest one. This pass reads only
`+130`. `335FC8` clears both sets of every segment after integration,
and the reset clears them too. In [`rider_joints.h`](../../src/tt/rider_joints.h)
they are `CornerFlags::touching` and `deepest`.

## Notes

- In EE arithmetic `π/2 − asinf(1)` evaluates to 2⁻²³. Aligned
  segments therefore receive small terms (100·2⁻²³ and 144·2⁻²³).
- `rotate(identity, (2π,0,0))` is one unit low in EE multiplication.
- `D+10FC` is written by `335FC8` itself at `33750C/337520`: it is 1
  when a plane-distance comparison (dot plus offset, minus a stored
  value, `< f20`) succeeds and 0 otherwise. That code sits after the
  substep loop, so the pass sees the previous frame's value. The
  final comparison tests whether the head sphere penetrates deeper
  than every segment (`separate` in [rider_doll.cpp](../../src/tt/rider_doll.cpp)).
  The reset (`32FC78`) and `32F6A8/32F6F0` clear it.
