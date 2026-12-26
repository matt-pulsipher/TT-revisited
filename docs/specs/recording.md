# Playback and recording at the race boundary

**Record the controller request including its race messages.** A line of
world positions cannot reproduce this replay. The game resets the field,
replays inputs, calculates the other riders and keeps the camera controls
live. This specification starts with the in-memory race stream. No
on-card wrapper is needed for these tests. The connected topics are
[physical input](input.md), [requests and assists](controls.md),
[race timing](timing.md) and [continuous checks](race-validation.md).

## Changes relative to GT4

The predictor, command mask, variable-length differences and termination
rule survived. For this layer reuse
[GT4R's control encoder](../../engine/gt4r/src/gt4r/formats/replay/demonstration.cpp)
with the separate TT frame semantics. The API needs **one closing
sample** in addition to the steps that will play. Vehicle posture bits
share byte 7 with the car frame's special field, so comparisons that
coerce it to a Boolean lose information. All addresses below are for the
[identified builds](../ENGINE_CHANGES.md#programs-and-method).

| GT4 US | Online | TT | Function |
|---|---|---|---|
| `426D50` | `30B390` | `3EB278` | RaceInput virtual frame callback |
| `345B90`¹ | `206A10` | `2E7B48` | Bind a recorder and buffer |
| `345BE0` | `206AA8` | `2E7BE0` | Reset cursors and frame |
| `345C38` | `206B08` | `2E7C40` | Predict steering, identical 84 bytes in all three |
| `345C90` | `206B60` | `2E7C98` | Read a positive code |
| `345CF0` | `206BC0` | `2E7CF8` | Read a signed difference |
| `345D70` | `206C40` | `2E7D78` | Play one frame |
| `345FD0` | `206EA0` | `2E7FD8` | Emit a positive code |
| `346080` | `206F50` | `2E8088` | Emit a signed difference |
| `346138` | `207008` | `2E8140` | Record one frame |
| `346498` | `207368` | `2E84A0` | Close |

¹ The retail candidate at binding is only 36 bytes. Do not transplant
the constructor by address. TT and Online agree there after changing
one call. The 516-byte playback and 864-byte record routines each differ
from the corresponding routine in **each** reference by fifteen control
transfer targets. The 116-byte close has two such changes.

## Controller and storage

Use `D=*(B+C)`, with `B` the [bike](physics.md#2-race-step). In the
player run `*(D+D0)=5D7378`. Virtual `+28` reaches `3EB278`, clears
the caller result and returns immediately if `D+1CC` is zero.

- In live mode (`D+1C8=0`) take the frame from `D+150`. If a request
  is supplied, replace its length byte at `+3` and copy precisely that
  many bytes from request `+10` to frame `+10`. Virtual `+40` leads to
  `3EB3A8` and records it. This happens before the bike clears commands
  for a fall.
- In playback mode virtual `+38` reaches `3EB380` and invokes the player
  unless `D+1D0` inhibits it. The offline comparison requires
  an enabled, uninhibited controller for each player. On the Tsukuba and
  Laguna recorders, setting just `+1D0` left the cursor at zero and the
  output untouched. Clearing it read packet one. Finish either path by copying all 32 bytes
  to the caller. Rendering can poll the controls again. During replay
  measure the recorder's held frame, since `D+150` is then also cleared
  for [viewer input](input.md#replay-controls-and-verification).
- The embedded recorder `A=D+DC` has buffer data pointer and byte
  cursor at `+0/+4`, bit staging byte and count at `+8/+C`, previous
  steering at `+14`, 32-byte retained frame at `+18`, ended and written
  flags at `+38/+3C`, frame and run counters at `+40/+44`, header
  pointer at `+48` and capacity at `+4C`. In the Tsukuba run the
  capacity was `2FFF8`. Reset clears the stage, counts, previous steering
  and retained frame, rewinds to data and marks ended if no buffer.
- A closed stream begins with little-endian `u32 T, u32 L` followed
  by `L−8` bytes. Count the header in `L` and exclude alignment padding.
  A live run need not have filled these two words. Keep the recorder
  counters and staged byte until close. An already closed or unwritten
  recorder does not emit another run on close.

## Bit and frame rules

Read high bit first within each byte. These rules are implemented in
[race_recording.cpp](../../src/tt/race_recording.cpp).

1. Encode a positive integer `v` with `k=floor(log2(v))` ones, a zero,
   and the low `k` bits of `v`. For instance 1 gives `0`, 2 gives `100`,
   3 gives `101` and 4 gives `11000`. There is no separate byte alignment
   between fields.
2. For a signed difference write a three-bit class `c`, one bit for
   negative, and `2c+1` magnitude bits above base `[0,2,10,42,170,682,
   2730,10922][c]` (decimal, table `582D20`). Reconstruct by adding the
   base, applying sign and adding the difference to the predicted field.
   Store in that field's original width. The shift input is a signed
   byte. Treat steering and the pedal words as signed halfwords when
   forming the subtraction. Use unsigned bytes for flags and messages.
3. Increment the frame number. **On reaching T, output a cleared frame
   and mark ended.** Play only numbers 1 through `T−1`. On each playable
   step read the retained signed steering `x`. Compute `2x−previous`
   and update `previous=x`, even if `abs(x)<16`. Only for `abs(x)≥16`,
   overwrite the retained steering with the prediction clamped to
   ±4096. Do this on quiet steps as well as changes.
4. If no run remains, read positive code minus one as the change mask.
   Apply differences in the following order. The last field has its
   own positive code minus one for the new message length and then
   one byte difference per active message byte. Reject lengths over 16.
   A shorter message leaves any bytes beyond its length outside the
   comparison when encoding.
5. Read the next positive code as the run length, including this step.
   Emit the retained record and decrement the run. For subsequent steps
   with a run outstanding, predict and emit without reading differences.

| Mask, hex | Frame offset, hex | Value |
|---|---|---|
| `100` | `0` | Analog flags |
| `080` | `1` | Axis kind |
| `010` | `2` | Shift |
| `002` | `4` | Steering |
| `001` | `7` | Riding commands |
| `004` | `8` | Throttle |
| `008` | `A` | Main brake |
| `040` | `C` | Back |
| `020` | `E` | Rear brake |
| `200` | `3` and `10…1F` | Message length and data |

Byte 6 has no mask. To record, compare with the predicted frame on every
step. On the first frame or a change emit any outstanding run, then the
new mask plus one and its differences. Count this step toward the new
run. Close with the last run and a positive 1. `2E84A0` stores only the
completed bytes. The low bits of the last code can be absent. For example
an idle take of two through seven total samples may consist entirely of
the eight-byte header. If only the run's suffix is missing, the native
reader checks that its surviving prefix agrees with the remaining frame
count. It accepts at most six missing run bits plus the one-bit terminator.
A missing payload difference is ambiguous. Reject it in the strict reader.
For an exact recording of an arbitrary input list, append a closing sample
that changes byte 7. This forces the actual last change and run out before
the partial byte.

## Original demonstrations

For current playback, see [native replays](../GAME.md#native-replays-and-ghosts)
and [local demonstrations](../GAME.md#original-demonstrations). The US
recordings in the following comparisons came from a retired test harness.
The race comparisons now reconstruct the setup and controller requests
in memory from private, uncompressed RAM fixtures. They produce no files
for the launcher.

The port simulates the other riders, road contacts, obstacles, falls
and clock. This is separate from PS2 memory card interchange.

The [offline comparison](../../tools/tt_demo.cpp) checks playback mode at conductor
`+20A24`, event and course at manager `+68/+78`, player slot and
race type. For each rider it resolves the machine, paint, race number,
gear, form and height. A solo lesson must have the correct bike and
start position. Title selection must match one of the 15 US slots.
The School caller and [Quick work](#personal-school-replays)
distinguish a demonstration from a personal ride.
The 40 US captures include 37 Quick previews and three full-screen
demonstrations. The player keeps their transmission, steering, brake
controls and sign pattern. Both routes encode and read back the setup
and compare every reconstructed packet. The original verification
required each ride to reach the end and each foreground lesson to earn
a medal. The [packet comparison](../../tools/tt_recording.cpp) checks
each decoded packet against TT's original reader.

`2E84F8` counts the full bytes written by the recorder. The last
packet read by `2E7D78` can need a few more bytes in the still active
buffer. The title rides numbered 000, 003 and 005 need 1, 2 and 5
additional bytes respectively. Read only inside the validated active
allocation and stop at the recorded frame count. A standalone file with
missing bytes still fails validation.

The [comparison](../../tools/standalone.cpp) runs TT's initialization
and step instructions in a separate field. The native player starts
from the serialized ride. Compare through the last packet, including
the approach and motion after the finish. The two programs share
arithmetic. [External checks](floats.md#checking-a-running-race) test
that assumption separately.

| Boundary | What runs | US 1.00 results |
| --- | --- | --- |
| `title` | Original player input, live computer riders, rider motion and track objects. | All 15 slots. 117,388 frames, 342,928 rider states and 1,011,355 object states. Zero differences. |
| `demonstration` | Full-screen School movie. The native player predicts a time even though the result clock is suppressed. | All 40 finished without a fall or wall strike. |
| `demonstration-live` | The same packets through the live port with TT's judge active. | All 40 scored gold. Every time agreed to the millisecond with the foreground ride. |
| `demonstration-quick` | Quick runs the recording behind the buttons. End-of-ride control changes still run. The result stays unset. | All 40 finished. No lesson awarded a score behind the menu. |

Each School pass covers 139,186 steps, 139,226 motorcycle states,
141,080 rider states and 2,281,547 object states with zero differences.
[The second Fuji slalom](physics.md#the-second-fuji-slalom) adds a
passenger. The 1,854 extra rider states include the initial pose.
The [external control](floats.md#checking-a-running-race) separately
matched all 17,478,832 observed words for the 15 title recordings
and 40 Quick backgrounds, including every held controller tick.

### Times in the title recordings

The title player at `109F50` prepares the recording and calls `37BDA8`.
In the live `2CE458` frame, saved `s1` is the project, `s2` is the loaded
record, `s3` is the manager and `ra` is `10A12C`. Verify the manager's
project link and the `RaceReplayInformation` object on the caller's
stack. Its table at `+134` is `5D41F0` and `+138` is the same record.
The reader checks the lap limit at `+50` and both 64-bit event and
course identifiers at `+B0/+B8` against the running race.

The values at `+C0/+C4` are present before replaying the first input.
Compare the sum of completed lap durations and the best lap, in
milliseconds. Neither value is supplied to the simulation. The following
eight pairs match the times recomputed from the original inputs.

| Title slot | Completed laps in ms | Best in ms |
| --- | ---: | ---: |
| 000 | 62,818 | 62,818 |
| 002 | 119,511 | 119,511 |
| 004 | 76,795 | 76,795 |
| 009 | 95,085 | 95,085 |
| 010 | 152,566 | 73,885 |
| 012 | 104,744 | 104,744 |
| 013 | 107,070 | 107,070 |
| 014 | 94,863 | 94,863 |

Slots 001, 003, 005, 006, 007, 008 and 011 carry `0/FFFFFFFF`. No
timed lap was earned on those rides. A zero pair cannot establish a
matching path around the circuit. Use the [tick comparison](floats.md#checking-a-running-race)
as well. On slot 009 the last crossing was at 112,038 ms. Practice
includes a 16,953 ms approach before the first timed lap. Comparing
the stored time directly to `F+630` would report a false difference.

### License School times

These are the times from replaying the inputs through the live judge.
They are useful regression values. The recordings do not supply an
independent hardware measurement of the time.

| Lesson | Novice | Junior | Expert | Super |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0'27.732 | 0'13.535 | 0'22.482 | 1'03.093 |
| 2 | 0'19.116 | 0'22.678 | 0'16.720 | 1'54.479 |
| 3 | 0'38.813 | 0'18.082 | 0'25.883 | 2'09.917 |
| 4 | 0'35.683 | 0'16.424 | 0'24.597 | 1'35.097 |
| 5 | 0'18.984 | 0'16.752 | 0'22.229 | 1'43.224 |
| 6 | 0'15.079 | 0'20.914 | 0'21.753 | 1'17.910 |
| 7 | 0'32.504 | 0'11.044 | 0'47.672 | 1'38.899 |
| 8 | 0'24.314 | 0'26.828 | 0'34.026 | 1'33.719 |
| 9 | 0'34.477 | 0'20.571 | 0'26.723 | 1'37.264 |
| 10 | 0'46.128 | 1'22.847 | 1'29.161 | 2'12.107 |

### What a change means

Changes in the total frame count, a single time or a fall should be
investigated even if both implementations still agree. On Trial Mountain
(`Rdemo008`) the player hits a wall at tick 3,914, falls at 4,039 and
falls five times in total. One computer rider also falls. A separate
[execution with a scalar root control](floats.md#checking-a-running-race)
reproduced the motion, including the falls. Unmodified interpreter runs
drift. The correct outcome on a PS2 remains unconfirmed.

For the [desktop tests](../../tests/test_game.py), set `TTR_DEMOS` to
a directory of compatible native demonstration files. To exercise
personal recordings, set `TTR_REPLAYS` to a directory containing the
individual `.ttrp` examples named below. Each test makes its own copy.

## Personal Arcade replays

The [comparison reader](../../tools/tt_demo.cpp) checks `5C92A0`,
the Arcade event for the selected bike, the starting places and each
bike's tires. `M+DC` excludes the Quick background and `M+F0` excludes
title rides. The `10D398` player sheet supplies the power, weight and
gear slider changes.

**Instant replay.** The Arcade call at `10CC4C` follows the result.
The same manager and entries [retain their previous bests](timing.md#instant-replay-and-replay-theater).
Check each valid record against the newly computed `F+634`, including
the other riders. The historical check
also captured the cumulative split whenever `2FC418` advances a rider's
sector. It keeps the splits from the lap that improved that rider's
time. The fastest lap in a race has to match one whole rider record,
including when two riders tie. A timed visit can retain a benchmark
from a previous ride, so only the individual lap tables apply there.
The historical regression changed one time by 1 ms in each of four
copies of the Tsukuba instant replay. It caught changes to the player's
second split, a rival's first split, the race's fastest first split and
the lap total.

**Replay Theater.** The call at `10ACF8` returns to `10AD00`. Here `s2`
is the manager. The `37BDA8` object starts at caller `sp+50` and points
to the same record as caller `sp+0` and `7641DC` (`199FD8` and
`10A9E4`). The fresh manager has no prior bests. Check the loaded
player result and best lap as in the [title path](#times-in-the-title-recordings).
Changing either field by one millisecond independently was sufficient
to reject a test copy.

### A race from the results screen to a cold boot

The private test used the US two-lap Single Race at Tsukuba, automatic
transmission and a Suzuki GSX-R 400 RM '84 behind three computer riders.
A test driver sent ordinary controller inputs. The [external control](floats.md#checking-a-running-race)
used the interpreter executable and a copy of the guest with the scalar
square-root experiment. It never corrected positions or commands during
playback. The emulator recorded a race, then **Save Replay** wrote it to
a disposable card. After a cold boot with the original program, **Replay
Theater** loaded that card recording. Both an instant replay and a state
taken during the cold-boot playback gave the same native file.

| Check | Result |
| --- | --- |
| Live player | Finished on tick 12,812 in 210,946 ms. Laps of 111,965 and 98,981 ms. |
| Computer riders | Best laps of 68,925, 71,350 and 72,709 ms. All four entrants finished. |
| Live observation | Every tick through the finish. The observer missed 12,813–12,816 during input release. All 1,806,896 observed words agreed in the 13,290-tick recording. |
| Cold-boot recording | All 425,280 decoded input bytes agreed with the US reader. A separate uninterrupted playback with the external control matched 1,807,440 words. |
| Original instructions vs native | 13,290 steps including the run after the finish, 53,164 bike states, 53,164 rider states and 239,238 object states. Zero differences. |

The diagnostic instant snapshot had the test instructions removed in a
private copy before checking it. Both affected regions matched the
instrumented starting copy before restoration. The cold-boot recording
required no edits. The instruction checks use the original US program.
For the external check the last live recorder cursor reached 13,291.
The last sample closes the stream. There are 13,290 playable inputs.

**Negative control.** A different Tsukuba race recorded on PCSX2
2.8.2 finished in 199,088 ms with a 99,498 ms best lap. The historical
emulator-rounding control reproduced those times and the three rival
bests. With the native PS2 arithmetic both the instruction comparison
and the port instead reproduced a fall, a reset and no player finish.
A native-versus-instruction match alone would have accepted the wrong
outcome. Comparing the retained times exposed the difference.

Set `TTR_PLAYER_REPLAY` to the native two-lap Tsukuba file for the
[desktop test](../../tests/test_game.py). It plays the race to completion
and checks that the recording stays unchanged.

## Personal Race Events replays

The conductor alone cannot separate Arcade, a single TT Mode event and
a round in progress. All three can use `5C92A0`. On playback the
[comparison reader](../../tools/tt_demo.cpp) follows `M+84` back to
the race project. It checks that `project+6C` points to the same manager
and reads the table at `project+64`. Title playback still requires the
active title request.

| GT4 Online Beta | TT US | Caller or result |
| --- | --- | --- |
| `10F718` | `10E488` | Single event. `10E8B0` enters full playback with RaceGTmode (`5D2098`). |
| `112C80` | `111458` | Championship. `111B88` enters full playback with RaceChampionship (`5CF078`). |
| `10C288` | `10B128` | Copy the entered machine's active sheet into entry zero. Both event loops call this before starting. |
| `26C698` | `33B908` | First rider's result at entry `+30` or, if zero, the elapsed time from project `+DE0` becomes replay list time `+110`. |
| `26D1E8` | `33C458` | Retain the elapsed time from `2FC298` (Online `21B1A0`). The race clock counts thirds of a millisecond. |

A championship can change grid order through qualifying. Read the
zero-based place at `entry+117C` for each entrant. The places must be
a permutation. Slot zero still supplies the controls and the garage
sheet. Reconstruct the setup changes and compare the entire resulting
bike specification before accepting the ride. Each rival has to be in
the scheduled event's pool. The saved profile can now be on a different
round or a different motorcycle.

### A retired round

Resume the TMAX Cup in round two at Apricot Hill. The player has paint 1,
number 5 and rear rebound 6, changed from 4. The four places by entry
are `3 0 1 2`. Retire before scoring a lap, view the replay, save it
in the US game, restart and play that file from the card. The two
captures produce the same portable file. The [instruction comparison](../../tools/standalone.cpp)
matches all 406 ticks, 1,628 motorcycle states and 1,628 rider states
including setup. Changing the project or duplicating a place fails
the check. The [desktop test](../../tests/test_game.py) checks playback
and return to the list without creating a rider.

The source list displayed 2,683 ms on the unmodified software-float
build. During Theater playback the loaded header contains zero timed
milliseconds and `FFFFFFFF` as the best. The list fallback has already
been cleared. The native simulation crosses the line at tick 250 and
reconstructs 2,616 ms at tick 406. The source and native positions
already differ at tick 3. The elapsed time is only for the list.
Both race results are zero. The desktop test uses `cup-retired.ttrp`.

### Completing a TMAX Cup round

With the same tune, the player finished fourth in round two. The
[external comparison](floats.md#checking-a-running-race) matched all
four motorcycles through tick 21,655. Lap one took 120,337 ms, lap
two took 118,237 ms and the final lap took 118,186 ms. The original
results showed 337,377 ms for the winner and a gap of 19,383 ms.
The recorded 356,760 ms finish agrees with both calculations.

The US game retained 22,133 playable controller samples, including
478 after the finish. The instant replay still held these cumulative
best-lap splits in milliseconds. The race-wide copy belonged to the
second entry. Each of those 15 splits was recomputed from the ride.

| Entry | Split 1 | Split 2 | Split 3 | Best lap |
| --- | ---: | ---: | ---: | ---: |
| Player | 17,336 | 39,196 | 80,743 | 118,186 |
| 2 | 9,540 | 29,624 | 68,745 | 105,361 |
| 3 | 13,126 | 33,258 | 72,913 | 109,739 |
| 4 | 16,600 | 36,856 | 76,631 | 113,544 |

**Save Replay** wrote a 52 KB entry to the isolated card. After a
cold boot without instrumentation, **Replay Theater** loaded the same
29,510 recorded bytes. Its header had 356,760 at `+C0` and 118,186
at `+C4`. The instant capture used a private copy with the diagnostic
instructions restored to the original program bytes. Both imports
produced the same 5,507-byte file. Each instruction check compared
88,536 motorcycle and 88,536 rider states with zero differences.
The [desktop test](../../tests/test_game.py) plays `cup-finish.ttrp`
to the end with no rider in the save directory.

## More personal recording types

These modes use the same [input stream](#controller-and-storage) with
different race state. The original program sets the controller and
entry tables before `2F1878`. Copying just the table pointer after setup
can leave the previous race's automatic-grip values in `C+238E4`.
Repeat `2F17E8` when staging a different race type.

| GT4 Online Beta | TT US | Source for the replay |
| --- | --- | --- |
| `10E840` | `10D5B0` | Time Trial. The row is `sample_entry_1`. `10E1D0` reads Quick Tune and the two tire choices. |
| `1117B8` | `10FF90` | Free Run. The row is `freerun`. `110198` and `110340` copy the active garage sheet. |
| `112578` | `110D50` | Free Race. `110E2C` constructs RaceFreePractice. A script can replace the rival selected by `tt_arc_sample_2`. |
| `112C80` | `111458` | Qualifying. `111904` installs RaceFreePractice on the championship row. Keep that row as the opponent pool and competition rules. |
| `1144D0` | `112CE0` | [Photo Ride](#photo-ride). A one-entry RaceGTmode row selects the special approach. |
| `107680` | `10A458` | 2P Battle. `10A69C` starts both riders. `10A6CC` runs their replay. |

Both solo controllers use project `5D1AB0` and conductor `5D6380`.
An allocated ghost consumes wheel draws even when empty. In Free Run
and Time Trial a recording can remain in memory with playback disabled.
TT checks `RaceInput+1D0` at `3A2CFC` before restoring the ghost and
at `3EB388` before reading its next input. Online makes those checks
in `2B4C88` and `30B498`. Preserve the slot for the draws and omit the
dormant recording. For an active slot, first check whether the game
just promoted the player's own best. The [active replay check](#a-promoted-best-in-a-full-replay)
covers that case. A separate opponent still requires another stream
and a different setup. A timed ride uses the live recorder's
[start and end crossings](#free-run-and-time-trial-ghosts) to identify
the fastest valid lap.

Battle uses project `5CCFE0`, conductor `5D5FF0` and one RaceInput per
rider. The two buffers must be separate and their decoded durations
equal. Each controller must be enabled (`+1CC` at `3EB278`) and
allowed to read its buffer (`+1D0` clear). Preserve each rider's gear,
transmission, control mode, steering, tires and paint along with the
handicap, boost and tire wear. Read the 599 held inputs on both ports
before advancing the clock. The historical trace contained two groups
of eight controller words followed by 32 words per motorcycle. Both
recorder counters had to agree at the start and end of each sample.

### Comparison cases

Three short rides were recorded in the US release on PCSX2 2.8.2.
Free Run and Time Trial used the replay after exiting to Quick.
Battle played automatically on exit. None of the three rides completed
a timed lap. The table counts states per [instruction check](../../tools/standalone.cpp)
including setup.

| Fixture | Course and mode | Input ticks | Bike states | Rider states | Object states |
| --- | --- | ---: | ---: | ---: | ---: |
| `free.ram` | Laguna Seca, Free Run | 302 | 303 | 303 | 10,302 |
| `trial.ram` | Fuji 2005, Time Trial | 311 | 312 | 312 | 0 |
| `battle.ram` | Laguna Seca, 2P Battle | 716 | 1,434 | 1,434 | 24,378 |

Both solo controllers used the normal start. Battle held 599 inputs
before 117 moving ticks. Player one accelerated on frames 404–715
and player two on 446–615. All 45,824 controller bytes agreed with
TT's own reader. The [desktop test](../../tests/test_game.py) checks
both views and the return to Theater. All three recorded visits matched
the original instructions on playback. These checks do not compare
against the stock emulator's live trajectory.

Further cases exercise controlled inputs on private copies.

- Controlled inputs on the Laguna
  Seca Battle grid exercise both ports through the countdown and 651
  riding ticks. The instruction check covers 2,502 bike states, 2,502
  rider states, a wall fall and recovery. Reusing one recorder for both
  riders fails. The desktop game shows both views and returns to Theater.
- The same test stages 1,250 ticks on each of the Fuji Time Trial and
  Laguna Seca Free Run starts. Both have the empty ghost slot. The
  desktop test uses `battle.ttrp` to exercise the two-player case.
- A separate check covered a full Laguna Seca lap. A private Free Run
  capture was advanced through the original instructions, closed and
  reset for playback with the same controls. All 356,032 recorded input
  bytes matched. The timed interval was ticks 1,688 to 11,125. The
  [three cumulative splits](timing.md#instant-replay-and-replay-theater)
  and 157,287 ms lap matched. Playback with an empty ghost and with its
  9,437-tick recording disabled produced identical files. Both matched
  11,126 motorcycle and rider states each, including setup. This is a
  controlled playback check, separate from a card round trip.
  The full visit (185,416 ms) and best lap (157,287 ms) produce separate
  native files. The second file
  has its own `-best.ttrp` name and the `TTG1` marker read by the
  GT4R best-lap picker. Its `TTP1` input data are identical, including
  the 1,688 approach ticks needed to reconstruct the starting pose.
  The desktop test uses `laguna.ttrp` and `laguna-best.ttrp` together.
- Separate 406-tick cases checked Free Race at Akasaka, Photo Ride at
  Tsukuba and both qualifying and single-event setup at Apricot Hill.
  These are deliberately staged checks on private copies. They do not
  establish a saved full lap for those modes.

### A promoted best in a full replay

`376390` can leave the rider's best attached when the player selects
**Replay** in Practice. A US run at Laguna Seca started timing at
tick 1,580. It reached the line again at 10,279 with cumulative
splits of 37,477, 72,448 and 108,429 ms and a 144,978 ms lap. The
full visit includes 11 further ticks through the pause and exit.
The active replay has two enabled controllers and one rider.

1. [Identify the copy](../../tools/tt_race.cpp). The player at
   project `+E54C` has a best at `RaceInput+144`. Its rolling start
   and the second slot's start are independent 64 KiB allocations.
   Both type-2 records must agree. Compare their start and stream
   pointers and lengths before reading them. A ghost from another
   visit must not silently become the player's own.
2. [Locate the controls](../../tools/tt_demo.cpp). The 8,698
   decoded ghost frames match the full visit exactly starting at input
   index 1,580. The header counts 8,699 ticks because the last input
   is held. The search requires a single, unambiguous match.
3. Verify the crossing. The
   independently reconstructed line fraction, bike and lap must agree.
   TT zeroes the saved clock. The only six motion words carried over
   are the two [clock-dependent wheel springs](physics.md#brakes-and-previous-frame) at
   `F+120/+124/+8E8` and `F+214/+218/+8EC`. Check each spring's
   displacement, previous displacement and integrated velocity,
   including both saturation cases. The optional `TTB1` section holds
   those six little-endian words in this order. The input interval
   and time come from the checked lap. Neither EE pointers nor a RAM
   dump go into the portable replay.
4. [Run both slots](../../src/tt/ghost_lap.cpp). At the finish,
   `3A2D6C` takes a ghost-only turn. Without it the player stays
   first and the wheel draw stream is two draws behind. With it the
   ghost leads for 12 ticks, including the crossing itself. The
   [Theater](../../src/game/playback.cpp) keeps the two sessions
   together across keyframe seeks. Replaying just the main controller
   uses `TTW1`. Replaying both lets the ghost take that turn exactly once.
   The full 10,290 ticks matched the original instructions, including
   8,711 active ghost samples and the change of order at the finish.

A separate external check drove the same 10,279 inputs through the
[diagnostic build](floats.md) from the course start. The simulator's
40 sampled words per tick agree with all 411,160 observations through
the finish. The final tick came from the paused state at the same
counter and was also checked against its live read. This count excludes
the 11 exit ticks. The desktop test uses `promoted.ttrp` to check
rewinding the full replay with its ghost active.

## Personal School replays

The [US School menu](../../src/game/route.cpp) maintains two independent
records. `11434C..11435C` preserves a best run before the retry branch.
`114378` calls `2FC298`, which truncates `C+23960 / 3` to milliseconds.
Through 2,000 ms the program reloads the demonstration. Beginning at
2,001 ms, it leaves the attempt in the player recorder and sets
`canReplay` at Quick work `+470`. This gate uses the elapsed clock,
including motion after the result. A best time is a different value.

| User action | US path | Record to play |
| --- | --- | --- |
| Return to Quick | `1141B0 → 114738`, `M+DC=1` | The last recording selected by the time gate. |
| Replay | `1143C8`, return `1143D0` | Current attempt, full screen. |
| Demonstration | `1143DC → 10B6D0`, return `11440C` | The guide replaces the attempt. `114410` clears `canReplay` on return, leaving the best run available. |
| Replay Theater | `10A930`, return `10AD00` | A recording loaded by the US game. The N-1 best run kept its time in both `+C0` and `+C4`. |

`115270` publishes the School work pointer at `579774`. In Quick,
verify the saved project and manager, the `1141B8` and `1147A8` returns
and the work pointer saved by `10B458`. Only then use `canReplay`.
During a foreground demonstration that flag can still be one. The
caller identifies the recording. The [comparison reader](../../tools/tt_demo.cpp)
makes the same distinction. A personal run keeps the lesson name and
ghost lap interval. Playback grants no School award or rank.

**Why the field size matters.** `114370 → 376390` can allocate a
second School entry. The US instant replay had `F+461=1` there and
an empty RaceInput header. The [field](../../src/tt/bike_session.cpp)
must still consume two random draws for its wheels. Without them
the first seed was `253` instead of `2A0E5` and `F+218` differed on
tick two. Both versions finished in 28,265 ms. `2F22B0..2F22E4`
reduces the loop bound from two to one in Quick. Applying the extra
draws there reproduced the opposite error. The same ride started in
Theater after a cold boot has just one entry. The file remembers an
allocated second slot as `field = school-ghost` for personal playback.
A guide takes its slot count from the current visit. The controlled comparison covered an empty
second controller. A populated second controller needs separate evidence.

**N-1 check.** From a private copy of the US game card, compare the
instant replay, the post-result Quick background and the saved best
run reloaded after a cold boot. For each, `player-replay` and
`player-quick` both agreed with TT through all 2,654 inputs, 2,655
bike and rider states and 31,860 object states. The 479 held inputs
precede 1,696 moving ticks to the stop. The final 479 inputs play the
result interval. The foreground predicts 28,265 ms. Quick awards
nothing. The guide after this attempt has **2,622 inputs** and its
own **27,732 ms** result. It passes all three demonstration checks.

The [desktop test](../../tests/test_game.py) plays `school.ttrp` in
Theater and checks the same file as a lesson ghost.

## Personal Challenge replays

The Challenge event loop is Online `1161F0` and TT `114A00`.
TT explicitly clears the player's plate at `114AE8`. The command
dispatch and the 2,001 ms threshold survive the port.

| TT path | Effect |
| --- | --- |
| `114B70–114BFC` | Select player settings and start. After returning from the live ride, a positive result can earn the motorcycle. |
| `114BFC–114C1C` | `2FC298` divides the race clock by three. Write `canReplay` at Quick work `+470` if the elapsed time exceeds 2,000 whole milliseconds. School uses the same test at `114378`. |
| `114C20–114C40` | Replay uses mode 2, with no call to the award routine. |
| `114C48–114C84` | Register the full recording for `MODE_SAVE_FULL_REPLAY` and open `labomode`. |
| `114E10` | The Quick background uses mode 4. It contains no personal playback. |

The [reader](../../tools/tt_demo.cpp) checks the `5D6AA0`
conductor, the Challenge ID, course and fixed entry order. `388088`
uses the selected bike, then the authored rivals, repeating the last
row as needed. Restore each entrant's equipment from its own row.
A three-rider Challenge can have different front and rear tire choices
across the field. The Arcade opponent slider does not apply.

### TMAX RM at Tsukuba

The [input test](../../tests/test_ride.cpp) holds a stick position
and Cross, Square or neither for three ticks per letter. The test
driver chose these inputs on a native simulation. The regression uses
the fixed presses and the ordinary pad calibration. It supplies no
position, grip, steering correction, lead or result to the running bikes.

To compare the live race, put `TTR_TMAX_START` on the US TMAX RM
Challenge menu at Tsukuba with Start selected. Use a path to a private
state and run the following commands from the repository root.

```sh
build/tt_ride_test "$TTR_DISC" tmax_challenge "$TMPDIR/tmax.pad"
build/ttsession "$TTR_DISC" "$TTR_TMAX_START" 5352 --from-preview --inputs "$TMPDIR/tmax.pad"
```

The two bikes first touched on tick 3,994. The judge reported 120
contact ticks, zero falls and a win after 600 consecutive ticks in
the lead. The reference and native game agreed on 87,943 ms after
5,352 ticks. The run compared 10,706 bike states, 10,706 rider states,
96,354 object states and 15 board sounds. The desktop game and the
instruction comparison both use press and release inputs throughout.

The same sequence won in the US game with the [external square-root
control](floats.md#checking-a-running-race). The original **Replay**
played 5,831 ticks, including 479 after the verdict. The immediate
playback check used a disposable copy of EE memory with the diagnostic
instruction ranges restored to the original US bytes. **Save Replay**
wrote the recording to a private card. After a cold boot without the
diagnostic changes, **Replay Theater → Replay** loaded the same ride
with the stored total and best time both equal to 87,943 ms. The two
imports produced byte-identical `ps2-8bbcad1e.ttrp` files.

For the full playback, the instruction test compared 11,664 bike
states, 11,664 rider states and 104,976 object states with zero
differences. The desktop test plays `tmax.ttrp` in Replay Theater and
checks that playback grants no career award.

## Test recordings

The original [License and Challenge board](timing.md#license-and-challenge-results)
starts a separate recording countdown on opening. `37ED18` arms
480 ticks. `37EC70` closes through `2E84A0`. A solo Challenge
timed miss has already used one tick on the opening step. A pursuit
lost at the line has no result movie and never arms this counter.

[RideLog](../../src/tt/ride_log.cpp) appends the controls during
the remaining recorded interval. Keep the verdict time, best time,
lap start and last scored sample fixed. An N-1 replay shows the
bike coming to rest after the verdict. The ghost still ends at the
score. Retry can leave before the hold expires. Waiting at the
result can keep the field moving after recording has closed.
The [comparison](standalone.md#after-the-verdict) covers both
situations at the scheduler and recording boundaries.

## Replay Theater and playlists

| Online | TT | Behavior |
|---|---|---|
| `1088B0` | `10A930` | The theater selects a recording or a playlist. |
| `1073E0` | `10A1B8` | Title demonstration loop, including the card list and opening movie. |

The TT theater calls `3FAEC0` at `10AA70`. A missing file increments
the sequence's miss count (`10AAC8`) and tries again while fewer than
the list length have been missed. A successful play does not erase
that count. TT `1A1930 → 1A19E8` and Online `1AF9B8 → 1AFA70`
distinguish a missing entry from a failed load. `10AAB8` exits on a
negative return. Only a positive one can advance the miss counter.
The [playlist test](../../tests/test_game.py) removes the first file,
then repeats with a truncated file at the same path. Only the first
case proceeds to the second replay. `10AD00–14` checks the exit reason.
Code 2 leaves the list.
Otherwise `10AD68` repeats while playing a list. This includes wrapping
from the last entry to the first.

[The launcher](../../src/game/title.cpp) enters the same `load_replay`
sequence as the disc title. The folder's Play action writes `list` as
the menu result. The runtime obtains the first selection. After the
[ride](../../src/game/race.cpp) returns, [the parent](../../src/game/route.cpp)
calls [GT4R's playlist reader](../../engine/gt4r/src/gt4r/menu/game_replays.cpp)
with the actual exit reason. It retains the position and shuffle seed.
A single replay returns directly to the browser. The title can play a
card entry too. Its shorter list rule (`10A2BC`) and user skip apply
to the title sequence alone.

The title follows `109F50` (Online `107178`). It discards the second
argument before the replay starts. The configuration's 150 seconds
belongs to the separate demonstration race path via `109DC0`. It does
not truncate a title replay. TT `33D870` (Online `26E5F0`) tests bit 6
in the [newly pressed menu word](input.md) from `3EAF30`. Start sets
`R+DA4` to 2 through `33D1C8 → 33C5A8`. Cross and Circle do not.
The host follows this rule for title replays. The opening movie still
accepts Activate.

`ttsession --boundary replay-exit` exercises modes 2 and 3 with
`R+DA0` set and clear. It supplies all combinations of four directions,
four face buttons, Start and Select, with everything previously pressed
or released. All 8,192 cases agree. The 2,048 Start edges request one
half-second [fade](#exit-fade). The test omits the pause dialog and
closing notification.

The [desktop test](../../tests/test_game.py) creates and reloads a
playlist through the disc menus, finishes its first N-1 recording
and leaves the second by Start. Two files contain the same ride under
different names. The test then plays the list from the title, exits by
Start after checking Cross, moves the first file and checks the surviving
entry from the launcher. Restoring the moved file and adding a third
reaches the title's default repeat count. Labo's `addPlayList` appends
the selection and rotates by the old size. The new file plays first,
then the former first entry, then the opening movie. The active rider
file must remain unchanged.

### Title selection and camera

TT `19AB38` (Online `1A8B50`) asks for `DemoDirectory` before appending
the separator. The default is `replay`. TT's US configuration selects
`replayTT`. Its `setNextDemo` names `Rdemo000` to `Rdemo014` in order.
Ten other bundles exist outside the list. The [menu adapter](../../tools/menu.patch)
checks the card list first and resolves a disc request through GT4R's
virtual filesystem. The [player](../../src/game/replays.cpp) can read
a native replacement in a disc slot. For a standard title path it
also checks for a [captured recording](#original-demonstrations).
Slots without a supported recording are skipped. An empty playlist
and missing files can therefore bring the opening forward.

The first camera choice comes from `10A204`. Divide the low four timer
draw bits by five, discarding the remainder, and cap the result at two.
Advance that position modulo three **before** each attempt, including
movies and missing recordings. At position two the replay starts in
Dive. At zero or one it starts in Plain. `109F50 → 109D60` sets
`CameraManager+CE8` and writes the choice at `+CE9` (`31CED8` or
`31CF08`, matching Online `238938` and `238968`). `31B4E8` gives
this choice priority over both saved replay preferences. The title's
`M+F0` also suppresses Display when cycling from Dive (`31D128`).
An ordinary Replay Theater visit keeps the saved preferences.

`33B0F0` runs the first camera update, then attaches the port. Even
during a held start `33C3A0` reaches `31B7F0`. The counter at `+CF0`
advances after each update, separately from the race timer. In the
trackside branch `31DD44` (Online `2396E8` function), multiples of 900
advance `+CEC` modulo the entry count. This is a slot index. Passing
another bike does not move the slot. On update zero `31DDC8` applies
the pending request for rider zero *after* advancing the counter.
On a four-bike field with uninterrupted trackside view the first five
subjects are 0, 2, 3, 0, 1. Onboard and Dive keep the clock running
but skip the slot increment. See [the implementation](../../src/tt/title_replay.h).

The [title-playback check](../../tools/tt_unit_checks.cpp) runs
`10A1B8` with a supplied timer, the US list's type and result and an
empty card list. It observes the replay and movie calls before either
opens a file. The menu runtime executes the US script. All 576 choices
across 16 timer values, six movie intervals and two restart settings
agree. The camera check covers 896 selections around the boundaries
through update 3,601 for one to four riders, both recorded modes,
both initial styles and four combinations of saved settings. It stops
before projecting the shot. The desktop test plays a native N-1
recording from the first volume slot through update 900, then checks
the separate card list.

### Exit fade

The two time arguments are a countdown and its denominator. Start
requests 0.5 seconds for each. For natural completion, RaceBase slot 75
(TT `33C1C8`, Online `26CF58`) compares `R+DF0` with the recorded cursor
at `+11C`. In modes 2 and 3, with both inhibit flags clear and at most
60 steps to go, it requests the remaining time over one second.
`376C18` (Online `2874A8`) ignores another request while `RO+D4` is
nonnegative. Start can still change the exit code to 2. Zero time
selects the literal frame duration `3C888888`. The US EE multiply
for one remaining step produces `3C888887`.

The shared [timer](../../src/tt/race_timing.cpp) follows `375FB8`,
which subtracts the interval, clamps at zero and posts event 1 once.
`376C88` caps the ratio at one. For a fully visible race,
`2D2914..2D295C` squares the missing fraction and sends its complement
to `2D5DC8`. `4702D8` multiplies by 128 and truncates the fixed blend
factor. The port converts the complementary black weight to 8-bit
alpha. [Arcade time expiry](timing.md#arcade-time-limit) uses the same
countdown. Host seeking recomputes the closing interval at the new cursor.

The boundary test compares 7,938 samples in both modes. It stages
a manual exit and 0 through 61 steps remaining, including repeated
requests, and checks the countdown, duration, light, graphics blend
byte and exit event. It runs the original fade draw through the
register write and skips geometry submission. The desktop test
captures two intermediate frames between Start and the return.

### Preview controls

The [live event Preview](standalone.md#event-preview) takes mode 4.
`33B1A0` skips the saved riding camera. `33AF10 → 31B360` takes
replay preferences. `31CF60` (Online `2389C0`) cycles the style and
then maps Display to Plain in this mode. The [shared view
controller](../../src/tt/replay_camera.cpp) keeps trackside and onboard
shots, subject changes and Dive. It has no recording to seek through.

`33D870` tests Start first. The mode-4 branch at `33DF28` selects
reason **1**. Recorded playback uses **2**. Both request the half-second
fade. An active fade inhibits Select. Otherwise Select opens the simple
pause object at `R+E4C4` through `33DBC8`. Its slot 4 (`378000`) checks
the menu edge word for Select or Cancel. On the US pad, Triangle and
Square both contribute Cancel. It returns 3 to resume. Start alone
leaves this dialog open.

The `replay-exit` test compares 2,048 button cases in each state. The
moving race produced 512 exits and 256 pauses. The paused dialog
produced 896 resumes. A further 304 cases execute `3A5F88 → 3A64D8`
and `31CF60` for modes 2, 3 and 4, including 96 with the title flag.
They compare the style and selected
shot for previous and current Cross and Square combinations. On a style
change the test checks the camera kind on the following tick. It excludes
forced cuts, introductory and pit cameras, split layout, blending and
pixel output.

### Camera state when seeking

[Playback](../../src/game/playback.cpp) captures the shared camera
stream, per-screen filters, director shot, zoom spring and selected
subject with the physics and rider state. A new ride draws its own seed.
A rewind reuses the seed from that run. The recording's countdown is
outside the timeline. On a seek, the host reconstructs the final second
of the [replay introduction](presentation.md#countdown-and-camera-handoff)
from the original starting position. After release, frame 60 is the
last path sample. Frame 61 shows the next shot. A recording with no
countdown starts immediately.

The two-rider Laguna Seca test runs a single-screen replay, goes from
frame 1,806 back to 1,206 and compares the camera stream and particles.
It also seeks back to the line and checks the last clip and handoff.
Changing the selected rider invalidates the cached course shot.
The test does not require matching a prior choice of subject or Dive
shot after manual changes.

## Photo Ride

The US menu calls this Photo Ride. TT World sends sequence
`photo_drive` with race name `freerun`. TT `113348` (Online `114B38`)
loads the course-independent **photo_drive** row and sets the course
separately. `36EAC8` builds RaceGTmode with a single-player conductor.
There is no ghost slot. `305B24` copies 30 km/h and −30 m from RACE
`+42` and `+14`. The start routine `2E92B0` (Online `208680`) selects
kind 2, with [temporary speed control](controls.md#indicators-caps-and-order)
and handover at the line. The clock runs on the approach because
`2F1AEC` dropped the course speed. Zero laps leaves the session open.
The [recording](../../src/tt/ride_log.cpp) marks this start as `photo`.
Earlier desktop logs with `course` still use their Free Run start.

Both TT `112CE0` and Online `1144D0` implement the following sequence.

| Quick command | TT path | Result |
|---|---|---|
| Start | `112EF4` → `112F30` → `112F40` → `112F68` | Run mode 0, read the trip, install PhotoPause, watch mode 2. Select changes the riding view during the ride and opens the finder during playback. |
| Replay | `113090` | Install PhotoPause and choose mode 2 for a player run. The original has a mode 3 branch for spectator recordings. The US quick page has no Spectator button. |
| Best Shot | `1131BC` | Open `1A4CC8` with index −1 on the existing recording. The player can return to the same mark after developing. |
| Exit | `11329C` | Post one [course day and trip](awards.md#calendar-and-mileage). |

`ttsession … ts1.bin 4000 --boundary photo-ride` uses the loaded
Tsukuba Single models and course. It installs a one-bike entry list,
loads the selected Garage sheet with `10B128`, then runs `2F17E8`,
`2F1878` and `2F2140` in the reference. All 4,001 state comparisons
match, including handover on tick 151. This stages the event in
memory. It does not compare pixels or run the console's front end.

The [desktop test](../../tests/test_game.py) rides Laguna Seca,
exits to automatic replay, opens and closes the finder, selects Replay
again, and develops one of three Best Shot marks. It checks a single
266 m trip on the saved card. See [output options](options.md#photos-and-slideshows)
for the independent card and USB settings.

## Free Run and Time Trial ghosts

TT and Online share the start record and restore functions. The end of
a lap has two important differences. All addresses below are for the US
games.

| Operation | Online Beta | TT | Behavior |
|---|---|---|---|
| Start a new lap | `2B4B18` | `3A2B48` | Online clears incident bit 3. TT clears `F+4D6` and `F+4D3`, then sets the latter to 1 if the bike is still down (`F+69D & 4`). A fall can invalidate two laps. Free Practice and Battle call `30AA58` directly and skip that last check. |
| Save a crossing | `2B4BF8` | `3A2C30` | Store the rider's starting state and the substep fraction. Capture the next lap even if the previous one was invalid. |
| Finish a lap | `2B4F58` | `3A2F90` | Online gates the ghost comparison on swapping the best recording. TT compares a valid lap against the active ghost even when no swap took place. The visit's best recording and the ghost being followed have separate flags at `M+98` and `M+94`. |
| Copy to the ghost slot | `286C20` | `376390` | With a nonzero third argument the function checks Automatic Ghost and race state. Manual loads supply zero. |
| Restore a lap | `2B4C88` | `3A2CC0` | Restore the recorded slot, keep the live controller tags, reset lap numbering and align to the live crossing. |

### Starting at the line

A complete visit and a best run start in different places. Online
`207910` and TT `2E8A48` read the type at `RaceInput+D8`. Zero
means a recording from the course start. For a nonzero type the
function returns a pointer from `+134`. In the US timed best this is
the beginning of the rolling start record `S`. The controller stream
begins at `S+4994`. The bike is at `S+54`, with its motion record
at `S+158`. `3A4A30` (Online `2B6970`) saves the crossing.
In the Laguna case the 2,316 bytes of that motion record match the
crossing except for `F+630`, which is zeroed in the saved copy.

| Operation | GT4 Online | Tourist Trophy |
| --- | --- | --- |
| Choose the timed replay | `2810C8` | `36D7E0` |
| Restore each enabled slot | `281440` | `36DB28` |
| Copy the best recording | `281490 → 207978` | `36DB78 → 2E8AB0` |
| Load the selected recording | `281500 → 207AA0` | `36DBE8 → 2E8BD8` |
| Reset clock and restore the bike | `21CD70` | `2FDBA8` |

`2FDBA8` first checks `RaceInput+1D0`. The normal timed path starts
the accumulated clock at 100 thirds of a millisecond. For slot zero
TT sets the initial lap offset to `s8(S[3]) − 1` and the motorcycle
clock to the integer quotient `(100 − S[2] + s8(S[3]) − 1) / 3`.
The call to `3A2CC0` supplies the saved fraction `S+C` on both sides
of the subtraction. The result is zero. Online also has an `M+E4`
branch at `21CE18` that initializes `C+23964` to 30,000. TT omits it.

To isolate this path, a private instruction run copied the game's
157,287 ms recording to the player controller, ran `2F1878`, attached
both collision hulls through `3445D0` and called `2FDBA8`. The clock
started at 21 ms for bytes 36 and 1. After 9,436 distinct input
frames and the held final frame it read 157,308 ms. The difference
is exactly the timed lap. The [native best-lap file](../../src/tt/ride_log.cpp)
keeps the approach inputs so that it can reconstruct this crossing
without saving EE objects or pointers. The comparison rejects a rolling
player in a timed ride. Starting these inputs at the course start can
produce an incorrect replay even when no scored times exist to flag it.
This restriction applies to the player, not an attached ghost.

### Order and wheel motion

[GhostLap](../../src/tt/ghost_lap.cpp) drives one independent session.
[The race screen](../../src/game/race.cpp) takes a snapshot at the line
and gives it to a newly promoted ghost. The TT caller at `3A2C30` saves
the crossing through `2FFFD8 → 3A4A30`. On restore `3A2CC0` calls
`300070 → 3A4AE0`, which copies the bike record and preserves the
destination's controller tags. The three transfer functions `2FFFD8`,
`300070` and `3A4AE0` correspond to Online `21D778`, `21D810` and
`2B6A20`. Alignment happens on the crossing tick itself.

Restoring a bike also restarts its camera. TT `3000D4` calls
`2E6FE0` (Online `206350`) before alignment. This keeps the previous
errors at `F+900/+904`, clears `F+618/+61C` and initializes the two
camera angles from the bike at `F+590/+588`. The spring rates start
at zero. The [recovery code](../../src/tt/bike_recovery.cpp) uses
the same routine. Reusing the ride-in camera would give the ghost a
different heading and lag even at an identical position.

A native best-lap file contains the controller history. Loading a file
now prepares the countdown and approach in the ghost session while
the quick page is open. If Start arrives before that completes, the
port finishes preparation under GT4R's loading page before advancing
the live clock. The cost of opening an unusually late lap still scales
with its recorded approach. The ready state includes a separate
[visual snapshot](../../src/game/ghost.cpp) for rider animation. Retry
can restore that state if the same recording and lap are still selected.
A newer best on a growing recording invalidates the previous snapshot.
No dummy opponent enters the collision pass.

The [trial check](../../tests/test_ride.cpp) also delays preparation
until just 40 of 1,311 approach ticks have run. It forces an earlier
live crossing, compares the next ghost state and wheel seed with a
fully prepared run and checks the recording flag on that same tick.
The [desktop tests](../../tests/test_game.py) load the 124,817 ms lap
at Laguna Seca and a saved N-1 run with Automatic Ghost off. Starting
and retrying N-1 uses the same prepared 480-step countdown.

Subtract the recorded fraction from the live fraction. If negative,
`3A2D6C` calls `2F2140` on just slot one in a live ride, then adds one
to the difference. `3A2D80` writes the result to `F+470` after the
extra update. In a live ride it stays there until the next crossing.

In **playback**, TT `2F2208..2F2298` (Online `2107C0..210850`)
updates that field before stepping. Subtract the time scale. If the
result is strictly below minus half the scale, use one minus the
scale. When any rider is due the field advances. At the default scale
of one, the Laguna crossing leaves `3F306FD3` in the ghost. The next
step makes it `BE9F205A`, then the following step returns it to zero.
Holding the live value here changes the camera roll rate at `V+28`.

The roll filter and display samples use this same field. `30DEF0`
ranks that slot using its previous and
current stations weighted by the resulting fraction and its complement.
This changes the player's place and the map order. Turning off the
drawing of the ghost leaves the recording and timing intact.

Even an invisible slot consumes two wheel draws per tick. An extra slot
update at the line consumes another pair. The [field](../../src/tt/bike_session.cpp)
reserves the first pair after the live rider's wheels. The ghost uses
that state for its suspension noise. [Native recordings](../../src/tt/ride_log.cpp)
can carry an optional `TTW1` chunk with strictly increasing zero-based
input indices of extra updates as little-endian 32-bit integers. Replay
and seek consume the extra pair there without requiring the old ghost.
Existing files without that chunk keep their original behavior.

The [standalone comparison](standalone.md#repeatable-checks) includes
all 256 bike flag combinations with four prior incident values in both
reset paths. The 2,048 cases give 512 invalid new laps. The Laguna
comparison runs 42,000 ticks, with two promotions, 30,861 visible
samples and 36 changes of order. Three ticks need an additional
wheel update. The [standalone runner](../../tools/standalone.cpp)
compares all 48 bytes of the second camera as well as both current
and both previous lag values on each visible sample. Before the
restore fix, the first difference was on tick 11,125. The ghost
kept the ride-in heading `C02D42BB` and error `3BA06C00` instead of
the restored `40652D2F` and zero. All 30,861 samples now agree.

The reference retains the collision hull for slot one
through `33AB34` even before it appears. Omitting that setup changes
the angular response from the first step. These checks cover the
simulation, filtered camera and ordering. Map artwork and the on-card file format
are outside this comparison.

### Visibility and coverage

1. TT `30E928` changes Online `22AB18` by testing a negative rejoin
   timer at `F+69E` before the ghost flag. Mode 3 draws a recovering
   rider even when bikes overlap. For mode 2, `324DC8 → 3A91E8`
   (Online `240818 → 2BB4D0`) tests the onboard camera eye against
   six planes in world coordinates. The distance check beyond five
   metres only skips the plane tests. Both programs share the math.
2. TT `2D39C8` (Online `1ED3B8`) calls `388E48 → 41EC48 → 41E7F0`
   (Online `298A30 → 2F9878 → 2F9420`). The overlap test rejects the
   mode 2 ghost when **all three** sampled body coordinates are equal.
   [The view](../../src/tt/bike_view.cpp) and [bike joints](../../src/tt/bike_joints.cpp)
   both use [the bike sample](../../src/tt/bike_sample.h) at display
   offset zero. It already adds the fraction stored by the
   [lap controller](../../src/tt/ghost_lap.cpp).

`37BCA0` (Online `28BA48`) returns 0.5 for modes 2 and 3. `473DF0`
selects a mask according to field mode and picture parity. The desktop
uses GT4R's alternate half-sample coverage and ordered dither fallback.
A seated ghost follows the interpolated bike by a rigid transform after
skinning. The detached rider keeps its own world pose. This last
placement is a desktop approximation.

[`--boundary ghost-display`](../../tools/tt_camera_checks.cpp) compares
**20,122** draw decisions on two real sponsor objects. All matched,
including 948 eye exclusions, 66 position matches and 640 recovery
cases. It checks all three axes, values on either side of the clipping
planes, switch combinations and fractional placement. It stops at
the mask selector. GS sample patterns, shadows and final blended pixels
are outside this check.

## Checks and use

The [tttrace checks](../../tools/trace.cpp) take a private 32 MiB raw EE
RAM file containing the matching US executable.

```sh
build/tttrace --replay "$START_RAM"
build/tttrace --playback "$WATCHING_RAM"
```

- `--replay` invokes the writer and reader in a disposable copy.
  A 16,384-frame input with both steering signs, changes at ±15/16,
  quiet runs, all axes and 16 message bytes reproduced the 216,091-byte
  encoding and all 524,288 playable bytes. A further **1,548** short
  recordings vary 12 patterns and counts 2…130, including streams whose
  last byte is not written. The reference buffer beyond the end starts
  at zero for these tests. This specifically catches treating an absent
  final run suffix as a corrupt input.
- `--playback` reads a completed stream during actual playback. It
  compares all frames with the original reader and tests whether
  repeating the last sample as the closing sample reproduces the bytes.
  On the replay shown automatically after the four-bike race, `T=12491`,
  `L=9982`. All **399,680** playable bytes matched and repeating the
  last frame regenerated the exact encoding. `repeat_last=0` alone
  would be inconclusive, since that unplayed closing input can differ.
