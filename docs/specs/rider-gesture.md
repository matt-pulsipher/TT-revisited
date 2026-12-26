# Rider gesture transitions

This page covers the block `3B9BD4…3BA27C` of the riding producer `3B0F80` in TT US 1.00. The
block runs just before the [gaze block](rider-gaze.md) at `3BA280`. It saves the gesture word
`J+0C` in `s7`, computes two flags, and runs a timer for the nearest bike behind. It then moves
`J+0C` through the jump table at `5F8400`. The gaze block reads `J+0C`, `J+14` and `J+18`
afterwards, and compares `J+0C` with `s7`. Offsets use `J = B+A10`, `R = J+310` and `F = B+104`.

The native code is in [rider_gesture.h](../../src/tt/rider_gesture.h). The synthetic checks are in
[test_rider_gesture.cpp](../../tests/test_rider_gesture.cpp). The [continuous comparison](rider.md#continuous-riding) checks the integrated output against the US executable.

## Boundaries

The block starts at `jal 3ACC70` (`3B9BD4`). The delay slot of that call stores `sp+8F8`, which
belongs to the preceding follower setup. The block has a single entry. Every path leaves through
`3BA27C` (`addiu a2, sp, 8`) or branches straight to `3BA280`, from `3B9F04`, `3B9FE4`,
`3BA04C`, `3BA0C8`, `3BA12C`, `3BA1A0` and `3BA25C`. All 57 branch targets inside the range were
recomputed from the instruction words. Each one lies in `3B9C34…3BA280`.

The jump table at `5F8400` was read from the image:

| `J+0C` | Target | Arm |
|---|---|---|
| 0, 1 | `3B9F28` | Choose between 0, 1, 3 and 14 |
| 2, 8, 9, 10, 11 | `3BA27C` | None |
| 3 | `3B9FD8` | End of rolling back |
| 4 | `3B9FF8` | Look-back timer, then gesture 5 |
| 5 | `3BA080` | Look-back return, then gesture 1 |
| 6 | `3BA0E8` | Bike-glance timer, then gesture 7 |
| 7 | `3BA158` | Bike-glance return, then gesture 1 |
| 12, 13, 14 | `3BA1C0` | End on roll, strain or flags |
| ≥ 15 unsigned | `3BA280` (`3B9F04`) | None |

## Handles and registers on entry

| Slot or register | Value | Set at |
|---|---|---|
| `sp+0` | Handle `R` | `3AC3D8` at `3B0FF4`. `3AC820 → R+4`, `3AC830 → R+8` |
| `sp+8` | Handle `J` | `3ACC70 → J+0C`, `3ACC90 → J+14`, `3ACCA0 → J+18` |
| `s3 = sp+C` | Handle `J+40` | `3ACD10` at `3B1030`. `s3 = s0 = s7 = sp+C` at `3B97F0/3B98D4`. `3AD828 → J+2F4`, `3AD838 → J+2F8` |
| `s6 = sp+190` | Three pointers | `3B98F4`. `*(s6+8) = *sp+198` |
| `sp+190/194/198` | `&R+20 / &R+24 / &R+28` | `3B1138…3B1170`. The calls and stores are pipelined. `3AC890 (+20)` is stored at `3B1164`, `3AC8A0 (+24)` at `3B1168`, and `3AC8B0 (+28)` at `3B1170`. `3ACE38` on the `J+40` handle (`J+78`) is stored at `sp+1A0` (`3B119C`), not at `sp+198`. |
| `s2` | 0 | `3B9B44`. It is not written again before `3B9C34`. |
| `f21` | `O+130` | `417CD8` at `3B9B64`, moved at `3B9B74` |
| `f22` | `O+128` | `417CB8` at `3B9B54`, moved at `3B9B60` |
| `f29` | `frame+100 = 1/60` | `3B186C` |
| `sp+994`, `sp+9A8` | `B`, `C` | The second argument of `3B0F80`, and the race context |

`O = 4172F0() = 769600`. Its getters `417CB8/CD8/CF8/D08/E18/E28/E38` read `+128/130/138/13C/1DC/1E0/1E4`.

## Inputs

None of these is written inside the block. Each has a single writer in `3B0F80`, apart from
`sp+9D4` (two) and `sp+9FC` (two, see the gaze page).

| Native | Program | Producer |
|---|---|---|
| `seat_zero` | `sp+9B8` | `(J+1D60 == 0)` at `3B1A18` |
| `countdown` | `sp+120 = frame+110` | `3D76AC`: `2E4C98(B) != 0`. `2E4C98` loads `C = B+4` and tail-calls `2F0550 → 2F0508(C, −1)`, which returns the word at `(*C)+BC`. The test is signed `> 0`. |
| `near_bank_limit` | `sp+9D4` | `1` at `3B2604`, cleared at `3B2668` unless `2E57A8(B) < 3E32B8C1`. See [rider-lean.md](rider-lean.md). |
| `riding` | `sp+9DC` | `3B26D0…3B26E4`: `!(J+10 == 0 && 0 < J+28C) && !sp+9D8`, where `sp+9D8 = seat_zero && (B+7A1 & 1)` (only when the first clause is false) |
| `solo` | `sp+9C4` | `2FE3E8(B)` at `3B2600`: signed byte `B+58A == 0` |
| `flag_40` | `s4` | `2FE580(B)` at `3B9BF8`: `(B+7A1 & 40) != 0`. It is set in the delay slot at `3B9C08`. |
| `roll` | `*sp+198 = R+28` | See the handle table |
| `longitudinal` | `sp+A10 = B+674 = F+570` | `2E6870` at `3B38B8`, stored at `3B38C8` |
| `lateral` | `sp+A14 = B+678 = F+574` | `2E6868` at `3B38CC`, stored at `3B38EC`. The `2E6878 (F+578)` call between them is discarded. |
| `record_4`, `record_8` | `R+4`, `R+8` | Read through `3AC820/3AC830` at `3B9CA8/3B9CC0`. Written by the followers at `3B7F50…3B8218` earlier in the call. |
| `line_azimuth` | `sp+9FC` | `3B2D20/3B2D8C`, as in [rider-gaze.md](rider-gaze.md#inputs) |
| `speed` | `sp+9A4 = frame+10C` | `3B185C/3B1868`. `3D76B0…3D76F8`: `B+6E4`, negated when `dot(frame+30, frame+B0) < 0` |
| `local_z` | `sp+F8 = frame+E8` | `3D7664…3D7678`: `frame+E0 = 3E6350(frame+20, frame+B0)`, the velocity turned into bike axes by the conjugate. `frame+B0` is `(B+668, B+670, −B+66C)` when `3D7318` is called with a nonzero `a2`, and otherwise `frame+A0` minus the previous position passed in `f15…f17`, times `frame+104`. |
| `nearest_found` | `s0` | `3BDD78(sp+900, B, C) != 0` at `3B9BEC`, moved at `3B9BFC` |
| `nearest` | `sp+900/904/908` | Written by `3BDBF8` only when `3BDD78` finds a bike. Otherwise the slots hold stale values, which the block does not use. |
| `options` | `O+128…1E4` | 245 of the 248 full-memory captures hold `BED55555, 3D4CCCCC, 3FC00000, 3F000000, 3E800000, 3E800000, 3E32B8C2`. The other 3 hold zeros. |
| `step` | `f29` | `frame+100 = 3C888888` |

### 3BDD78, the nearest other bike

`3BDD78(out, B, C)` returns 0 when `C == 0` or `2FE3E8(B)` (`B+58A == 0`). Otherwise it loops over
the slots `i < C+23968`, with `B_i = 2F04D8(C, i) = C+6920+4540·i`. It skips slots whose byte
`B_i+564` equals `B+564`, and slots whose byte `B_i+565` is nonzero. It keeps the first slot that
has the strictly smallest `(dx² + dy²) + dz²`, where `d = (B+8F4…8FC) − (B_i+8F4…8FC)`, in world
axes. When it finds one, `3BDBF8(out, B, B_i)` writes these values:

- `out+18…24 = conj(452918(B+68C, B+694, −B+690))`
- `out+C = rotate(out+18, v_i − v_B)`, where `v = (+668, +670, −+66C)`
- `out+0 = rotate(out+18, B_i+8F4 − B+8F4)`, through `450CB8`

The function returns `B_i`. The block reads only `out+0…8` and the return value. The port takes
both as inputs.

## State

| Native | Word | Role |
|---|---|---|
| `gesture` | `J+0C` | The switch word. The gaze block reads it next. |
| `target_id` | `J+14` | Set to −1 when gesture 6 ends |
| `side` | `J+18` | Set to 0 by the entries into gestures 3, 4 and 14. Gaze reads it for 3/4/12/13/14. |
| `approach` | `J+2F4` | Nearest-bike timer, and the gesture 4/5 countdown |
| `bike_glance` | `J+2F8` | Gesture 6/7 countdown. Its starting value is written outside this block. |

## Order of operations

1. `3B9BD4…3B9BF0`: `s7 = J+0C`. The value is returned as `seen` and is `gesture_seen` in
   [rider_gaze.h](../../src/tt/rider_gaze.h). Then call `3BDD78` and `2FE580`.
2. `3B9C00…3B9C34`, `strained` (`s2`): `!seat_zero || 3F060A90 ≤ |−R+28|`. The threshold is 30°.
3. `3B9C38…3B9D18`, `calm` (`s5 = 0` in the delay slot). When `s2` is clear, `s5 = 1` only if
   all of the following hold, tested in this order:
   - `|F+574| ≤ O+1DC · 9.8` (`411CCCCC`)
   - `(−O+1E0) · 9.8 ≤ F+570`
   - `R+4 ≤ 0.1` and `R+8 ≤ 0.1` (`3DCCCCCC`)
   - `|−R+28| ≤ 20°` (`3EB2B8C1`)
   - `|sp+9FC| ≤ 5°` (`3DB2B8C1`, set by `bc1tl` at `3B9D14`)
4. `3B9D1C…3B9EF0`, the approach timer. When `s0 == 0` it skips to step 5. Otherwise it sets
   `m = ((x·x) + (y·y)) + (z·z)` from `sp+900`. The timer runs only when all of the following hold:
   `J+0C ∉ {4, 5}`, `sp+9C4 == 0`, `0 < z`, and `41055555 < sp+9A4`. Those are a bike behind,
   above 30 km/h.
   - `m < 225` (`43610000`, 15 m): `J+2F4 = J+2F4 + O+130·dt`.
   - Else `m < 2500` (`451C4000`): `J+2F4 = J+2F4 + (O+130·0.5)·dt`.
   - Else `m < 10000` (`461C4000`): `J+2F4 = J+2F4 − (O+130·0.5)·dt`.
   - Then, if `1 < J+2F4`: when `s5` is set, `J+18 = 0` and `J+0C = 4`. `J+2F4` is left above 1.
     Otherwise `J+2F4 = 0.95` (`3F733333`). If `J+2F4` is not above 1 and `J+2F4 < 0`,
     set `J+2F4 = +0`.
5. `3B9EF4…3B9F1C`: reload `J+0C` and dispatch. A gesture 4 set in step 4 therefore runs the
   gesture 4 arm in the same call.
   - **0, 1**:
     1. If `sp+120 ≠ 0` or `sp+9D4 ≠ 0`, set `J+0C = 0`.
     2. Else if `−sp+F8 < O+128`, set `J+0C = 3` and `J+18 = 0`.
     3. Else if `sp+9DC == 0`, `sp+9C4 == 0`, `s2`, or `s4 == 0`, set `J+0C = 1`.
     4. Else set `J+0C = 14` and `J+18 = 0`.
   - **3**: when `O+128 ≤ −sp+F8`, set `J+0C = 1`.
   - **4**: `J+2F4 = J+2F4 − (O+138·dt)·0.5`. If `J+2F4 < 0.5`, `s2`, or `sp+9DC == 0`, set
     `J+2F4 = 0.5` and `J+0C = 5`.
   - **5**: the same decay. If `J+2F4 < 0`, set `J+2F4 = +0` and `J+0C = 1`.
   - **6**: `J+2F8 = J+2F8 − (O+13C·dt)·0.5`. If `J+2F8 < 0.5`, set `J+0C = 7` and `J+14 = −1`.
   - **7**: the same decay. If `J+2F8 < 0`, set `J+2F8 = +0` and `J+0C = 1`.
   - **12, 13, 14**: let `lim = O+1E4 + 3D32B8C1`, which is 12.5° with the captured option.
     Set `J+0C = 1` if any of the following hold:
     - `J+0C == 13 && lim < R+28`
     - `J+0C == 12 && lim < −R+28`
     - `s2`
     - `sp+9DC == 0`
     - `s4 == 0`

     The code tests `lim < R+28` first, and tests `−R+28` only when gesture 13 did not match.
     The two orders give the same result.

`−sp+F8` is the speed along −Z in bike axes. With the captured `O+128`, gesture 3 starts when the
bike rolls backwards faster than 0.4167 m/s, and ends when it stops doing so.

## Helpers

None. The block calls only the accessors and getters listed above, and `3BDD78`, which is an input.
All arithmetic is `add.s/sub.s/mul.s/neg.s/abs.s` with `c.lt/c.le`. The port uses `gt3r::ee::F`
operators in program order.

## Uncertain

- The meanings of these values are not established. The names are placeholders: gestures 3, 4,
  5, 6, 7, 12, 13 and 14, `B+58A` (`solo`), `B+7A1` bit `40` (`flag_40`), `R+4`, `R+8`, `F+570`
  and `F+574`. `F+574` is the summed lateral tire force over mass in [physics.md](physics.md).
  `F+570` is assumed to be longitudinal because only its negative side is limited.
- `countdown` is named from captures. The word `(*C)+BC` held 232, 142 and 138 in `count1…3` and
  was 0 in `count4/5`. Its writer has not been traced.
- In `count4`, `count5`, `split9` and `split10`, `J+0C` was 3 with `(*C)+BC = 0`. Step 5 would end
  gesture 3 when the bike is at rest. These captures may have been taken before this block ran on
  that tick, or gesture 3 may also be set outside the block. This has not been checked.
- Gestures 6, 12 and 13, and the starting value of `J+2F8`, are written outside this range.
  They are not covered here.
- The inputs assume that their writers run on every path that reaches `3B9BD4`. The paths from
  the start of `3B0F80` to `3B9BD4` have not been enumerated.
- `nearest` follows `3BDBF8` as decoded above. `452918` is `from_euler` (see
  [rider-velocity.md](rider-velocity.md)). `450CB8` is the rotation used in
  [rider-launch.md](rider-launch.md).
- EE comparisons have no NaN, and `±0` ordering follows `ee_float.h`.
