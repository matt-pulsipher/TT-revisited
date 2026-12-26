# Riding Form in the model viewer

GT4 Online already has the banked showroom and the two-pass riding
solver. TT exposes them through the Garage scripts. The player changes
the form currently shown, the game profile records that change, and
the race uses a separate copy when preparing an entry. Each operation
matters even when both games contain the same solver.

## Code comparison

US addresses are hexadecimal. Each row names the TT entry first.

| TT | GT4 Online | Behavior |
|---|---|---|
| `18E9F0 → 1AF248` | `196598 → 2EDCA8` | `MModelViewFace.setRidingForm` stores the 33-byte form on the specified model group. |
| `18E920 → 1AF190` | `1964C8 → 2EDBF0` | `setupRider` collects up to eight model parts and uses the copied height at `+20`. |
| `1AC530` | `2EB010` | Advance each group. The apparent instruction difference loads a different table address. |
| `424CA8 → 4248E8` | `2FC808 → 2FC448` | Resolve wheel contacts at a requested bank. Both functions relocate. |
| `424FF0` | `2FCB50` | For bikes, reconstruct the front axle from the steering head, lower point, fork length and offset. Read the rear axle directly. |
| `382D00`, `382E98` | `292910`, `292AA8` | Advance lean and calculate an editor pose. Both bodies relocate. |
| `3D8400`, `3DABE8` | `3232C8`, `325AB0` | Build targets and fit the arms. The arm diff points to static axes. Initializers at `3E6088` and `330F50` build the same positive and negative X directions. |

The model-view script selects group 1 and loads the current bike from
`car/open`. The [showroom rig check](../RIDER_FIT.md#geometry-and-wheel-placement)
also covers `car/menu`. [The native member](../../src/tt/menu_studio.h)
uses the [same copy operation](../../src/tt/menu_style.h) as the game object.
The script calls `setRidingForm` before `setupRider`. Later slider edits
replace the form while the fitted skeleton and bank spring remain live.
`SetupPlayerClosetRider` selects the profile again for a TT World ride.

## Placement and pose

[EditorMount](../../src/tt/rider_editor.cpp) takes the requested roll in
degrees. The car unit negates it. Let `r` be that angle in radians, `p`
the provisional pitch, `h` half the tire section and `q` the loaded
radius minus `h`. The loaded radius uses the same 2 mm compression as
[bike setup](../../src/tt/bike_parameters.cpp). For each axle the contact
in the showroom frame is

```text
x = sin(r) h
y = axle.y − cos(p) q − cos(r) h
z = axle.z − sin(p) q
```

Begin at zero pitch. Three times, take `d = rear − front` and replace
`p` with `atan((d.x sin(r) + d.y cos(r)) / d.z)`. Recompute the contacts.
The viewer centers the two Z coordinates, uses the rear contact to find
the lateral and vertical offsets, and places the floor at −0.01 m. The
sponsor returns angles in degrees. Preserve the conversion back to radians.

`18B0EC` supplies `3C888888` seconds per update. The model group uses
a damped spring with target bank clamped to ±1 at ±30°. Velocity advances
first. The [studio renderer](../../src/game/studio.cpp) advances once per
menu motion tick, even when a frame is drawn twice. It uses the last
available bank if a draw spans several ticks.

1. Choose the middle seat point and the signed seat adjustment. Transform
   the grip targets using the fork and steering geometry. In DIRT, move
   the inside boot off the peg between 20° and 25° and project it onto the
   floor. Reduce shank rotation as that foot extends.
2. Apply the editor's hang, torso and head settings. Use the common
   [reach calculation](../../src/tt/rider_targets.cpp) and
   [posture solver](../../src/tt/rider_solver.cpp) with zero knee and
   elbow opening. The control at `+C0` is clear. `3DBA14` aligns each
   hand with its forearm, preserves fingertip position and solves the
   arm again. The seated racing record sets this control to one.
3. Transform each hip and knee back to the bike frame. Derive the
   minimum opening from the projected reach and a 5 cm margin outside
   each peg. Combine it with the requested opening and bank, apply
   the elbow setting, then solve the full skeleton again.

## Verification

Use the four-rider Tsukuba snapshot and the user's US disc.

```sh
build/ttsession "$TTR_DISC" "$TTR_LAPS/ts1.ram" 0 --boundary rider-editor
python3 tests/test_session.py Session.test_rider_editor
TTR_GAME_UI=1 python3 tests/test_game.py GameTest.test_riding_form_replay
```

[The comparison](../../tools/tt_editor.cpp) stages the original sponsor,
rig, form and skeleton in an isolated copy of the captured program. It
checks 15 banks per bike from −35° to +35°, then each of the four presets
at 175 cm and the slider minima and maxima at 160 and 190 cm. All 132 bikes
passed. The 1,584 pose cases include 3,168 full solves. Across placement,
spring state, targets, controls and the 20 bone positions and quaternions,
572,616 single-precision words matched exactly.

[The menu test](../../tests/test_menu.cpp) edits Form A at 181 cm, switches
to B and returns to the edited value. [The desktop test](../../tests/test_game.py)
changes torso roll from 9° to 19°, reopens the saved rider, rides at Laguna
Seca and saves a replay. Theater uses the recorded 19° when the original
9° profile is active. The tests do not establish pixel parity, physical
stick behavior or every possible combination of slider indices.
