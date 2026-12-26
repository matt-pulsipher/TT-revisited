# Other bikes, drafting and collisions

TT uses the Online branch's planar collision solver, then gives a fallen
motorcycle a second chance to meet the road. The second pass is important
even with no riders nearby. It sweeps points from the **bike model**. The
[detached rider](fall.md) has its own collision bodies and joint solver.

Use the [US 1.00 offsets](physics.md#3-live-records). Here `H=B+14` is
the [driver object](drivers.md) embedded in a bike, `V=C+20900+30h·i` is its camera
state, `M=C+218D0` is the collision manager. Hexadecimal offsets below
are in bytes. Speeds are m/s and times are seconds unless marked.

## Changes from the car programs

| Purpose | US retail | US Online Test | TT | Implication |
|---|---|---|---|---|
| Exclude from pairs | `343BF0` | `204728` | `2E4D58` | TT also excludes a negative recovery timer. |
| Body export | `3F4B20` | `2B3BF0` | `2E72F0` | Carries three angles and three rates. One direct transfer changes from Online. |
| Multi-bike pass | `45BB60` | `2E5238` | `425DE0` | 992 bytes, only 23 direct transfers change from Online. |
| Solo pass | `45BF20` | `2E5618` | `4261C0` | 408 bytes, only 19 direct transfers change from Online. |
| 3D transform and road sweep | No verified pair | `2E4268 / 2E4388` | `42A420 / 42A540` | Online already contains the sweep. TT's `2E72E0` reads a live switch. |
| Body import | `3F4C18` | `2B3D18` | `2E7418` | Grows to 800 bytes. Check the fallen height, rates and view impulse. |
| Hit sound | `350328` | `212F80` | `2F4AB0` | Uses 7,500 on a motorcycle wall hit. Cars use 50,000. |
| Hit dispatch | `350530` | `213188` | `2F4CF0` | Part, incident state, mode callback and sound have distinct consumers. |
| Neighborhood | `3F4638` | `2B36D8` | `3A17F8` | Same pair processing as Online up to end padding. Check callees. |
| Zone cells | `4694F8` | `2DC448` | `435DE0` | The TT routine returns early for motorcycles. |
| Moving part | `3F28B8` | `2B1AE0` | `39F9C0` | Same branch structure as Online. All 132 stock bikes have kind zero. |

## Call order and coordinates

After `2F8158`, run the [heat and hit reset](physics.md#brakes-and-previous-frame)
before the conductor's virtual `+68`. The normal SinglePlayer path runs
`2E9558 → 2F2070 → 425DE0`, FreeRun runs `2F2120 → 2F20B0 → 4261C0`
one slot at a time. The separate update using `2F20B0(C,1)` starts at
slot 1. Never resolve all pairs once per bike.

1. `2E72F0(C,index)` exports only the selected slot if in range, otherwise
   all of them. At `A=M+464+4F4h·i` write 13 words from `F` in order
   `0,4,8,564,568,56C,588,58C,590,5A0,5A4,59C,4C8`. These are position,
   velocity, pitch, roll, heading, rates and the packed road hint.
2. Work horizontally in the first two position components. Convert to
   course coordinates by `(x,y,z) → (x,z,−y)` for position and velocity.
   Use the same permutation on angular components for the 3D calculation.
3. Commit the planar result. Run `42A420` when word `582D1C` is nonzero.
   The multi-bike pass does the impact feedback at `426FB0` before the
   3D update. The solo path does it after.
4. Import with `2E7418`, compute [traffic](#traffic-and-draft) across
   slots, then update any speed-dependent parts. Run the [fall test and
   suspension](physics.md#8-contact-suspension-and-recovery) afterward.
   This ordering gives the impact the preceding step's fall state.

## Planar body

Use the pinned [GT4 collision code](../../engine/gt4r/src/gt4r/sim/collide.cpp)
with [TT's field adapter and independent check](../../tools/tt_collision.cpp).
At `Q=M+0x0C+0x4F4·i` add **four bytes** to the offsets in [GT4's Body layout](../../engine/gt4r/src/gt4r/sim/collide.h).
The following offsets already include the correction and use `Q`.

| Relative to Q | Content |
|---|---|
| `04/08` | Reciprocal mass and reciprocal scaled yaw inertia |
| `0C+44h·k` | Eight points with starts, ends, flags and holds |
| `22C+2Ch·k` | Eight directed edges with outward normals |
| `38C/390/3A4` | Radius and sweep start/end times |
| `3C8/3CC/3D0/3D4` | World velocity and yaw rate |
| `3F0/434` | Previous endpoints available, enabled for pairs |
| `440/444/448/44C` | Wall, vehicle and sensor indicators, strength |
| `450/454/458` | Slot, owner pointer, exported pose `A` |
| `48C/490/494/498/49C/4A0` | World pointer, front, rear, half width, mass and scaled inertia |
| `4AC/4B0/4C8` | Body array pointer, pair radii, radii squared |
| `4E0/4E4/4E8/4EC/4F0` | Time step, rumble count and level, sound count and level |

`425B28` calls `426400(0)` giving restitution 0.5 bike to bike and
0.05 against walls, inertia multiplier 10 and wall friction 0.5.
`425BE0 → 426478` uses `P[0]/[4]/[8]` for front/rear/full width,
`P[48]` for mass and **`P[118]`** for yaw inertia. Retail GT4 uses
`P[114]`. The chamfer at either end is `P[8] × 0.2`. Build points
starting at `(+halfWidth, front−chamfer)`, then
`(+halfWidth−chamfer, front)`, and continue around the other three
corners. Normalize each point and each edge's `(dy,−dx)`. `425D60`
includes self in the pair-radius tables.

The manager gives `426798` each body's `F[468]`. Use the preceding
endpoints as starts when `Q+3F0` is set. Otherwise rotate and translate
the local points into place. Reset time to 0, end time to 1 and all
per-step hits to zero. Solo disables pairs. In a race, disable them for
`F+461 != 0`, `H+1C == 4` or signed `F+69E < 0`. Dropping pair
participation clears bit 1 of all eight hold flags. Wall tests remain.

Run at most **two impact rounds** with one shared time for all bodies.

1. `429DE0` separates overlaps, testing both orders using squared radii
   and the 4 m vertical separation cutoff. Move both bodies by half
   the deepest exit along their line of centers. `426888` and `4268B8`
   update previous holds. These persist while the point projects onto
   a valid segment. A pair hold shares displacement and closing velocity
   between bikes. A wall hold can walk to a neighbor in the wall chain.
2. `426958` predicts ends. `427C30` searches the road triangle's wall list,
   testing a moving point crossing a wall and a wall corner crossing a
   moving edge. Use RNW4 wall positions `(X,−Z)`. A negative triangle hint
   calls down from 10,000 m at the box center. A wall vertex's signed link
   closes the chain. Its flag 1 identifies a corner and 2 a sensor.
3. `428FF0` tests each other body's vertices against the subject's
   moving edges. Check sensors at `427EC8` against the best time.
   The first strictly earlier impact wins. Break if none. Otherwise
   `426978` advances **all** bodies to that fraction.
4. Resolve point vs wall at `428378`, corner vs edge at `4288C0` or
   bike vs bike at `429678`. Use contact speed `v + ω·(−ry,rx)` at arm
   `r`. For unit normal `n` the inverse mass at the point is
   `1/m + cross(r,n)²/(10·Iz)`. Sum both inverse masses for a pair.
   Apply `j = −(1+e)·dot(relativeVelocity,n)/sum`, zero if the divisor
   is zero. Apply equal and opposite impulses to two bodies, including
   each arm's torque. `429C48` splits the remaining positive separation
   error. Mark the vertex held on the impacted edge. The wall friction
   calculation also affects vertical speed. Preserve operation order in
   [point, corner and pair response](../../engine/gt4r/src/gt4r/sim/collide.cpp#L669).
5. After the loop, `426DB0` nudges a nearly stationary player touching a
   wall after an early hit. `4282D0` pushes the hull clear and `426D08`
   commits position, velocity, heading and yaw rate, wrapping heading
   only after rounding to at least eight turns. It advances *both*
   pitch and roll by rate times dt with the 3D switch set.

## Motorcycle contact in three dimensions

`42A420` takes `G=M+1DD0+60h·i`, the world pointer and `A`. See the
[native calculation](../../src/tt/bike_hull.cpp). A null world, bike
`G[4]` or model `G[0]` bypasses this call. The model byte 0 holds the
signed point count. The ten observed points each occupy `18h` bytes from
`model+4`. Read their first three floats. Add `P[54]` to local Y and
`P[50]` to local Z. Retain the actual model offsets for each bike.

`42A1C8` forms `R = matrix(from_euler(pitch,heading,−roll))` with
[GT4 posture math](../../engine/gt4r/src/gt4r/race/posture_math.cpp).
Let `sx,cx` be sine and cosine of negative pitch and `sz,cz` those of
roll. The local angular velocity for pitch, yaw and roll rates `p,y,r` is

```text
w = (cz·p − (cx·sz)·y, sz·p + (cx·cz)·y, sx·y − r)
```

On the first update (`G[54]==0`) or signed recovery timer below 2,
set `G[50]` to 1 and skip the sweep. Still pass angular velocity through
the inverse transform. Otherwise `42A540` does the following.

- Sweep the model point from `G.rotation·point + G.position` to
  `R·point + position` via `384490`. `3858D8` clips a copy to the
  road bounds, Z before Y before X. `384518` checks the near half of a
  split first. `3848F8` picks the first nearest intersected triangle
  in the leaf. Keep its normal, plane D and **leaf-local** fraction
  at answer `+2C`. For a miss, query down from end Y plus one and
  accumulate the largest positive rise `(roadY − (endY+1))+1`.
- For a hit use `d=−(dot(n,end)+D)`. Keep the largest depth, starting
  at −1. Also consider `endY + (d−n.y·endY)/n.y` for maximum rise
  when `n.y` is nonzero. Resolve one deepest nonnegative hit. Use
  the point's local coordinates as the arm, with local inertia
  `I=(P[11C],P[118],P[120])` and mass `P[48]`.
- `42A9C0` computes this response, using the VU outer product for cross
  and EE scalar operations for the matrix transforms. Division by `I`
  is componentwise. Skip impulse changes for `j<0`.

```text
L = arm × (transpose(R)·n)
K = 1/m + dot(n, R·((L/I) × arm))
v = R·(w × arm) + linearVelocity
vn = dot(n,v)
j = −1.1·vn/K
vt = v − n·vn
q = min(1, rsqrt(0.5·(j/m), dot(vt,vt)))
linearVelocity += n·(j/m) − vt·q
w += (L·j − (arm × (transpose(R)·vt))·(q·m))/I
```

For overlap correction add `n·(−dot(end−start,n)·(1−fraction)·1.01)`
to position. Top up Y if the accumulated rise is greater. Set `G[50]=1`.
With only positive rise add that height and retain the flag. With neither
clear it. `42A2C0` writes the converted vectors back. With
`t=(w.x·sz−w.y·cz)/cx` the rates are `(w.x·cz+w.y·sz, −(t·sx+w.z), −t)`
in pitch, roll, yaw order. Save position at `G+10` and the nine rotation
words at `G+20`. Set `G[54]` and `G[58]` to 1. No rider limb enters
this calculation.

## Returning the result

`2E7418` projects the velocity change on the old forward and lateral
axes into `u,v`. With byte `582E2B` set and `V[24]` clear, take
`s=sqrt(u²+v²)`. If `s>582E5C`, let `t=min(s,582E60)` and write
`(u,v) × (t/s) × ((582E64+582E6C·(t−582E5C))/t)` to `V+1C/20`.
These addresses denote floats. Set `V[24]=1` on that step. In every
other case clear the word and leave the previous components in place.

Write the new position and velocity, heading and yaw rate. With the
3D switch on, copy the roll and pitch **rates** too. When `F+69D` mask
`04` is active and height is below `F[38]`, set it to `F[38]+0.0001`
and clear vertical speed. Limit all three rates to ±`41490FD9`
(about 4π radians/s). Leave pitch and roll angles for the later
[attitude calculation](physics.md#suspension-and-attitude).

## Feedback and penalties

The [TT contact functions](../../src/tt/bike_contact.cpp) separate
collision impulse, presentation and event rules.

| Signal | Wall | Another bike |
|---|---|---|
| `2F4CF0` callback | Kind 0, corner or edge, absolute normal impulse | Kind 1 to each bike, edge index plus 8 and vertex index respectively, `abs(j)/15000` |
| Sum for `426FB0` | `abs(j)/100000` | `abs(j)/15000` |
| Independent hit level `2F4AB0` | `abs(j)/7500` | Twice callback strength |
| Race threshold input | Callback strength divided by `P[48]` | Callback strength times 100 |

Clamp the independent hit level to 1. Discard levels below 0.2. The
strongest strictly greater one writes `F[624]`, kind at `628`, and the
callback's **part** at `629`. This last byte is not always the index
of the opposing bike. For type 2 with `C+23926` nonzero use
`clamp(abs(strength/50),0.2,1)`. Kind −1 is a no-op. The normal
`2F4A90` clear preserves the level when the preceding kind was 2.

`426FB0` holds a stronger positive sound for 60 steps, otherwise counts
down to zero and scales the level by 0.98. Clamp accumulated strength to
one for rumble. A new or stronger rumble restarts a 23-step hold, raising
`F[62C]` on a stronger hit. At expiry clear that field. See the
[pad mixer](presentation.md).

When `F+487` is zero, `2F4CF0` increments `F+64B` up to 100 only on
the first contact while `F+64C & 2` is clear. It sets the bit and
loads `64D` with 60. Under rule `C+238E2=8` a bike hit also sets
`F+6A0` to 300. The independent driver-event dispatch at `302690 /
3026D8 / 302810` requires `P+32=1`. The conductor's virtual
`+1A8` decides penalties **before** `2F4AB0`.

- Both `306838` and `306A10` require driver kind 0, override 0,
  `F+4D2=0` and a nonfallen rider. `306738` classifies point/edge
  indices 0–3 and 8–10 as front contact. Other indices fail the
  front test. `306780` accepts threshold 0, rejects 255, otherwise
  requires truncated input at least the unsigned threshold. Use
  `C+23928` for pairs and `23929` for walls. `F+6B9` bypasses the
  threshold, after eligibility.
- `306838` handles SinglePlayer, Battle2P, FreePractice, FreeRun,
  MachineTest and Mission. Both kinds require the front test.
  `C+2392A=0` disables a penalty. Values 1–254 load `F+62A` with
  seconds times 60 unless already active. 255 instead latches
  `F+64A=1` once. `3067F0` returns rounded-up seconds except when
  `F+4D2` is set. [`2EF5E0`](controls.md) consumes one tick.
- `306A10` handles License, Training and TTChallenge. A wall hit
  skips the front test. A bike hit keeps it. A qualifying hit raises
  `F+4D3` bit 0. Object kind 2 with a positive limit `C+23926`
  increments the signed halfword `C+24114` up to that limit and exits.
  A zero limit raises bit 0 directly. This is a flag producer. The
  event code still has to choose when to stop the attempt.

## Traffic and draft

Use [bike_traffic.cpp](../../src/tt/bike_traffic.cpp) and the pinned
[Online pair rules](../../engine/gt4r/src/gt4r/sim/rules_near.cpp).
The six-column matrices live at `C+20A70` (floats) and `C+20B00`
(bytes). Row i, column j means what i sees of j. Keep the original
diagonal and unused cells. Reset chains `H+6A`, contact `H[44]` and
eight zones `H+48`. Reset threat `H+53` to FF, gaps `H[58/5C/60]` to
1,000 and closing rate `H[64]` to −1,000. **Retain** follow `H+51`.

Process each unordered pair in slot order, both views.

1. `3A12B8` excludes the same slots as body contact, and pairs on
   opposite sides of the pit-lane flag `F+4D1 & 10h`. Reject distances
   over 100 m. Reject B higher than A's height plus 5 m above A, or
   A higher than B's height plus 5 m above B. Use `P[C]` for height.
   On rejection clear both directional matrix entries and release
   either rider following the other (`4361F0`).
2. Project the position difference on each bike's own forward and
   lateral unit axes, with the sign reversed for the other bike.
   Use front distance of A plus rear distance of B as the ahead extent,
   and the converse as the behind extent. Use mean width w.
   `435DE0` leaves all zone cells zero and side gaps at 1,000 for
   layout 1. `3A16E0` still writes a position code within 50 m.
   Its low nibble 1 to 6 uses cuts at −4 behind, −behind, 0, ahead
   and 4 ahead. The high nibble 1 to 7 uses ±4w, ±w and ±w/2.
   See `position_code` for exact endpoint inclusion.
3. Rule byte `C+238E2=6` releases follow. Otherwise `3A1490` finds
   gap along the course, wrapping when A is beyond ¾ lap and B before
   ¼ lap. Subtract B's rear then A's front. Require gap positive.
   Below 20 m also require lateral distance ≤w. Closing rate is
   `−(B.F[66C]−A.F[66C])`. An ineligible pair releases follow.
4. `4362A0` prefers positive closing rate and the shortest time to
   impact. Otherwise take the smaller gap. Let go beyond 6 m. A new
   leader within 5 m with positive closing rate offers priority 2,
   stored as follow index and contact 1 if it wins. Otherwise offer
   1 above 20 km/h closing rate or 0.5 above 0.1 km/h when time to
   impact is under 5 seconds. If still zero, offer 0.05 below 0.5 m,
   else 0.1 below 4 m. Keep strictly greater offers.
5. `3A1660` uses A's position `(x,y)` **in B's frame**. Require
   `vB > 100 km/h`, `−1.5·vB < x < 0`, `abs(y) < B.P[8]`.
   With `r = vB + vB·0.5`, write `(r+x)/r`, otherwise zero. Sum
   each row, cap at one and write `F[5BC]` for the **next** preparation.
   No successful follow decision is required for draft. Count links
   from each bike up to the slot count, stopping at FF. This bounds
   cycles without changing the links.
6. `39F9C0` reads `P+10C3`. Zero returns unchanged. The [native
   adapter](../../src/tt/bike_traffic.cpp) maps the other six inherited
   kinds to `speed_part` with thresholds and rate at `10C4/8/C` and
   result bytes at `F+5B2/3` and floats at `5B4/8`. These paths were
   exercised by changing the disposable test image.

## Reproducing the contact tests

The [trace tests](../../tests/test_trace.py) take the private snapshots
described in [vehicle physics](physics.md#procedure). Use raw 32 MiB
EE memory from a state. All counts below use the standard PS2 arithmetic.

```sh
build/tttrace --sweep "$RIGHT0"
build/tttrace --contacts "$RIGHT0"
build/tttrace --contacts "$TS1"
build/tttrace --csv "$TS1" 9800 > "$PRIVATE/tsukuba.csv"
```

- `--sweep` compared 4,096 complete two-bike neighborhoods, 42 fields
  each, and 4,096 inherited part controls. It also exercises body
  exchange, sound levels, bank limits and the view latch.
- `--contacts` moves the first two entries into 2,048 controlled
  encounters over open road with the secondary hull pass off. Each
  encounter runs twice consecutively, including retained holds.
  Fuji `right0` produced 2,402 pair callbacks, 158 held points and
  386,566 body checks. Tsukuba `ts1` produced 2,466, 147 and 386,822.
  Each impact has **two** callbacks. Direct tests of the two event
  callbacks compared another 65,536 fields per fixture, including
  627 timed, 312 latched, 3,561 invalid and 575 object-count changes.
- Across six 600-step Fuji runs, 7,200 body updates produced 443 wall
  callbacks and 145 held points. There were 506,528 checks including
  constructors and transforms. The five falls caused 3,500 model point
  sweeps, 330 crossings, 3,170 fallback queries and 219 positive
  impulses. The four-bike [Tsukuba run](race-validation.md) added
  39,200 body updates, 7,752 wall callbacks, 1,797 held points and
  2,775,276 checks. It produced **zero** pair callbacks and zero falls.
  No mismatch occurred. Callbacks on successive ticks can be from
  the same incident.
- [Four-bike stress runs](#four-bike-contact-and-recovery) exercise the
  independent session with actual pair callbacks and rider recovery.
- Test `425BE0` and `425D60` in a fresh interpreter before comparing
  motion. This isolates construction from the PCSX2 arithmetic already
  present in the snapshot. For motion read both solvers' initial
  geometry, point holds and previous endpoints from that snapshot at
  each manager entry. Compare the planar outputs at `426108 / 4262EC`,
  after feedback at `426128 / 426330` and after the 3D result at
  `426174 / 426318`. `--paired` additionally replaces the 3D pass,
  penalties, impact levels, body exchange and traffic in an independent
  machine. The planar manager itself remains original in that mode.
  The forced encounter results are interpreter comparisons. A live
  player overtaking another bike has different evidentiary value.

### Four-bike contact and recovery

[ttsession](../../tools/standalone.cpp) compares the sequence of `2F4CF0`
calls in `2F2140` with [the native field](../../src/tt/bike_session.cpp).
On every tick it checks count, order, motorcycle, kind, part and the
raw strength word for wall and bike hits. The comparison also covers
the post-contact bikes, drivers, feedback, rider joints and timed
returns. [Course objects](standalone.md#course-objects) use a separate pass
after the conductor. That comparison includes placement identity and
signed callback strength in addition to motion against the road and
walls.

Use the US four-bike Tsukuba scene `ts1` and the [session tests](../../tests/test_session.py).
The first two cases change the driver set spacing byte `+25`. The
others set four starting distances and speeds in a temporary copy of
the RACE row. `305B24`, `40F378` and `40F320` transfer them to the
conductor. `2E92B0` (Online `208680`) chooses the explicit starts.
No body, impulse, fall flag or collision timer is moved after setup.

| `--boundary` | Ticks | First hit | Ticks with pair hits | Pair callbacks | Most bikes hit in one tick | Falls / returns |
|---|---:|---:|---:|---:|---:|---:|
| `packed-grid`, 1 m | 640 | 2 | 2 | 4 | 2 | 0 / 0 |
| `tight-grid`, 2 m | 640 | 6 | 12 | 26 | 2 | 0 / 0 |
| `braking-grid` | 530 | 12 | 6 | 14 | 4 | 0 / 0 |
| `pileup` | 10,600 | 7 | 4 | 12 | 4 | 3 / 3 |

In entry order the braking case starts 46/29/35/41 metres behind the
line at 171/12/65/118 km/h. The pileup starts 74/62/66/70 metres back
at 244/52/116/180 km/h. Both schedules agreed throughout. The latter
agreed through three computer finishes from `ts1` and the first 900
ticks from a second `tsB` capture. At tick 4,705 the third opponent
[earns a lap record](timing.md) despite the earlier fall. These are deliberately
staged impacts. They say nothing about their frequency in a stock race.

