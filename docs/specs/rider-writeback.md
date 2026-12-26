# Detached rider skeleton write-back

After the substep loop, `335FC8` turns the 11 segments back into the 20
display bones. At `336AA0…336ABC` it calls `332208(D, D[10D0], sp, f12, f13)`
and then `3E56D8(D[10D0])`. See [falls](fall.md#substeps-and-contacts),
the [corrections](rider-constraints.md) and the [contact passes](rider-contacts.md).
[`rider_writeback.cpp`](../../src/tt/rider_writeback.cpp) implements both calls
and every helper they use. The [synthetic test](../../tests/test_rider_writeback.cpp)
checks the geometry. [ttfallcheck](fall.md#continuous-native-fall) compares the displayed result.

The GT4 Online Beta counterparts are `262F48` and `3305A0`. `OFF=1 delta`
finds both identical to the Beta apart from call targets. `332208` also
relocates the −0 constant at `5F3748`, which is loaded twice. Each helper
below also matches its Beta counterpart, again apart from call targets.

| TT | Beta | Work | Native |
|---|---|---|---|
| `330FE8` | `261D28` | Parent-relative snapshot | `relative_pose` |
| `3E19B0 / 3E17E0 / 3E1720` | `32C878 / 32C6A8 / 32C5E8` | Inverse, left and right composition | `inverse`, `compose` |
| `3C4910` | `2C5E60` | Bone frame of a segment | `bone_frame` |
| `32FE80` | `260BC0` | Aim a bone at a point | `aim` |
| `330908 / 330C78` | `261648 / 2619B8` | Euler joint limit, spine/leg and arm | `limit` |
| `3305C8 / 3306F8` | `261308 / 261438` | Euler decompositions | `spine_angles`, `arm_angles` |
| `330818 / 330890` | `261558 / 2615D0` | Conjugate of `44EE18` / `44ED08` | `from_euler`, `arm_rotation` |
| `3C77C0`, `3E6678` | `260300`, `331540` | Rotation vector of a quaternion | `rotation_vector` |
| `3C76E8` | `260228` | Quaternion from a rotation vector | `from_rotation_vector` |
| `3E68A8 / 3E69D8` | `331770 / 3318A0` | Turn about the local x / y | `posture::post_x`, `post_y` |
| `3E7FC8`, `3E8668` | `332E90`, `333530` | Signed angle of projections | `posture::signed_angle_about` |
| `3E47D8` | `32F6A0` | Positions from the pelvis | `place_skeleton` |
| `3E4648` | `32F510` | Bone by node index | `posture::Node` order |

The other helpers are already shared. These are `3E6350` (`rotate`),
`3E6258/3E6290/3E62C8` (axes), `3E7EB0` (`signed_angle`), `453FD0` (`mul`),
`453F60` (cross), `44E020` (`axis_angle`), `44E0B0` (`turned`),
`44E240/44E348/44E450` (`about_x/y/z`) and `4A5B78`. `4A5B78` is
`posture::atan2`, which returns zero only at the origin. Do not use
`ee::atan2` here. The bone virtuals `vf1` (`3D92B0`) and `vf4` (`3D9360`) are
`bone_end` and `bone_direction` for both `StickBone` and `PlateBone`.

## Inputs

| Argument | Source | Native |
|---|---|---|
| `a0 = D` | Segments `D+180·i`. Position `+80`, velocity `+90`, rotation `+C0` and offset `+160` are read. | `body` |
| `a1` | The linked skeleton `D[10D0]` | `skeleton` |
| `a2 = 335FC8 sp` | 20 × `0x20` (position, rotation), in node order. It is the skeleton snapshot at `336140` made relative by `330FE8` at `336178`, before the substeps. | `previous`, from `relative_pose` |
| `f12` | Settings `+4`, maximum spin 9.42478 | `max_spin` |
| `f13` | `1/dt`. `3360C8` divides once and `332208` takes `1/f13` again at `3322F0`. | `step = dt` |
| `D+10E0` | Clock after this frame's substeps | `LimbClock::time` |
| `D+10EC` | First contact time, −1 before any contact | `LimbClock::first_contact` |
| `D+10D4` | Style word | `LimbClock::style` |

`330FE8` keeps the pelvis in world space. Every other entry becomes
`inverse(parent) ∘ bone`. The parents are thigh←pelvis, shank←thigh,
foot←shank, lower spine←pelvis, middle←lower, scapula←middle,
clavicles and neck←scapula, upper arm←clavicle, forearm←upper arm,
hand←forearm, and cranium←neck.

## Order in 332208

Let `a = clamp(1.2·|v0| − 1.6666666, 0, 1)` (`3F99999A`, `BFD55555`). The
speed is that of segment 0. Let `b = clamp(−10·t + 0.99999994, 0, 1)`, where
`t = D[10E0]`. Angles in degrees stand for the raw constants in the source.
"Follow" means `parent ∘ previous[node]` (`3E1720`). "Seed" means the
segment's `3C4910` frame. "Aim" means `32FE80` with gain 0.95 (`3F733333`)
at the child segment's origin `rotate(q, −offset) + position`.

1. Pelvis: seed from segment 0.
2. Lower spine: follow, aim at segment 1, then `330908` against the pelvis.
   Middle spine: seed from segment 1 at the end of the lower spine. Aim at
   segment 2, then `330908`. Scapula: seed from segment 2 at the end of the
   middle spine, then `330908`. All three use the limits
   x ∈ [−35°, −b·10°], y ∈ ±(a·20° + (1−a)·5°) and z ∈ ±(a·20° + (1−a)·10°).
3. Neck and cranium follow. When `0 ≤ D[10EC]`, find a direction `d`. The
   style 1 gives (0, −1, 0). Otherwise take segment 2's local velocity in
   its own frame, then segment 0's. Zero its z, and normalize it if its
   squared length exceeds 0.01. If neither qualifies, use (0, −1, 0).
   Compute the neck goal `A = post_y(post_x(scapula, 10° − d.y·5°), d.x·20°)`
   and the cranium goal `B = post_y(post_x(A, same), d.x·25°)`. Each bone
   turns by `exp(log(goal·q*)·8·dt')·q`. The cranium is first moved to the
   neck's end.
4. Both clavicles follow. For each arm, seed the upper arm at the
   clavicle's end. Aim it at the forearm segment and apply `330C78`
   against the clavicle. The left arm uses x ∈ ±(a·20° + (1−a)·5°),
   y ∈ [−0, 80°] and z ∈ [`BF060A90`, 75°]. The right arm uses the same x,
   y ∈ [−80°, 0] and z ∈ [−75°, `3F060A90`].
5. Clavicle: the target is `−0.75·z` from that call, clamped to
   [−5°, 20°] on the left and [−20°, 5°] on the right. Compare it with
   `signed_angle(±x_axis(scapula), direction(clavicle), z_axis(clavicle))`,
   where the right side uses −x. Move toward it by at most π·dt' with
   `turned` about the clavicle's z. Then move the upper arm to the
   clavicle's end.
6. Elbow: seed the forearm at the upper arm's end. The hinge is
   `rotate(upper, (0, r, −r))`, `r = 3F3504F3`. Clamp the signed angle
   between the bone directions about it. The left range is
   [−80°, −(a·8° + (1−a)·5°)] and the right range is
   [a·8° + (1−a)·5°, 80°]. Set the forearm to the `settle` of
   `axis_angle(hinge, angle)·upper`.
7. The hands follow.
8. Legs, left then right. Seed the thigh at
   `rotate(pelvis, pelvis.left/right) + pelvis`, aim it at the shank
   segment and apply `330908` against the pelvis. Seed the shank at the
   thigh's end and apply `330908` against the thigh. The foot follows.
   Let `s = a·35° + (1−a)·5°`, `k = a·20° + (1−a)·5°`,
   `r = a·20° + (1−a)·0.1°` and `w = a·10° + (1−a)·0.1°`.

| Joint | x | y | z |
|---|---|---|---|
| Left hip | [−0, 75°] | [−s, 0] | [−45°, −10°] |
| Right hip | [−0, 75°] | [−0, s] | [10°, 45°] |
| Left knee | [−125°, −k] | [−r, 0] | ±w |
| Right knee | [−125°, −k] | [−0, r] | ±w |

`dt' = 1/(1/dt)`. Between steps the positions are intermediate. `3E56D8`
normalizes all 20 rotations and then rebuilds every position with `3E47D8`
from the unchanged pelvis position. The rebuild uses the joint vectors,
`bone_end` and the plate `left/right` vectors.

## Helper details

- `32FE80`: `d = target − pos`. Stop unless `0.0001 < |d|²`. Let
  `c = direction × unit(d)`. Stop unless `0.0001 < |c|²`. Otherwise
  `q ← axis_angle(unit(c), gain·signed_angle(direction, unit(d), unit(c)))·q`.
  Return that rotation vector, or zero.
- `330908 / 330C78`: `local = parent*·q`. Decompose it with
  `3305C8 / 3306F8` and clamp with two compares per angle, lower bound
  first. Rebuild with `conj(44EE18 / 44ED08)` and premultiply by the parent.
  Then apply `settle` and return the clamped angles. `f19 = 1/dt` is passed
  but unused.
- `settle`: `v = log(before*·desired)`. If `max_spin² < |v|²`, use
  `before·exp(v/|v|)`, which turns by one radian. Otherwise use `desired`.
  Normalize the result by rsqrt of `((x²+y²)+z²)+w²`. With 9.42478 this
  branch cannot run, because `|log| ≤ 2π`.
- `3E6678`: `w` is clamped to [−1, 1]. The half angle is
  `3FC90FDA − asinf(w)`. The axis is `xyz/sinf(half)`, or (1, 0, 0) when
  the sine is 0.
- `3C76E8`: use `axis_angle(v·(1/|v|), |v|)` if `0.0001 < |v|`, otherwise
  the identity.
- `3E69D8` equals `post_x` with the term
  `((−z·k)·s, w·s, (x·k)·s, (−y)·s)`, where `k = 2|q|² − 1`.
- `44ED08`: with `a = sx·cy`, `b = cx·cy`, `c = sx·sy` and `d = cx·sy`, it
  returns `(a·cz − d·sz, d·cz − a·sz, c·cz + b·sz, b·cz + c·sz)`.

## Integration and checks

`Doll::advance` reimports the segments at `336AC8` after writing the
skeleton. The wall and clearance passes may move it again. The caller
performs the recovery blend. The [continuous comparison](fall.md#continuous-native-fall)
checks each final position and rotation before it can affect the next
tick. Synthetic checks cover inverses, decomposition round trips,
clamps, chain consistency, unit rotations and determinism.
