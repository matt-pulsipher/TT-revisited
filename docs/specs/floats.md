# Floating-point verification

## What is being checked

A saved ride is a sequence of controller requests. A slightly different
launch, shift, fork load or wall strike changes every subsequent step.
The recording is useful precisely because the rider cannot correct a
mistake by looking at the screen.

There are four checks with different failure modes.

1. `tttrace --playback` checks the controller decoder against TT's
   recorder at `2E7BE0` and `2E7D78`. It compares the entire held
   32-byte packet on each tick for both ports in Battle and for the
   rider in other modes.
2. `ttsession` starts a fresh native field using the recording after
   [serialization](recording.md). A second field runs TT's own
   initialization, input and update instructions. Compare from reset
   through the last recorded packet, including the approach and the
   tail after the verdict. Both sides share GT3R's arithmetic. A clean
   comparison can still leave a shared arithmetic error.
3. The historical external probe sent operand bits to a standalone
   test program on PCSX2 and to [ttfloat](../../tools/float.cpp).
   The [offline tests](../../tests/test_floats.py) retain the instruction
   samples, expected layouts and comparison logic.
4. [Live observation](#checking-a-running-race) compared motion with
   an independently executing copy of the game, including the places
   where the external probe found a difference.

GT4 Online Beta is the engine reference. The arithmetic comes from the
existing [GT3R implementation](../../engine/gt3r/src/base/ee_float.cpp).
See [GT4R's demonstration tests](../../engine/gt4r/docs/specs/physics.md)
for the distinction between a recording that agrees with a program run
and one that ends at an independently recorded time.

## Checking the native operators

The native test suite uses [a scratch program](../../tests/float_probe.py)
and the host tool. It checks the probe layout, conversion results,
operand aliases and reporting on synthetic data. The original external
measurements below are historical. The emulator launcher has been retired.

```sh
cmake --build build --target ttfloat
python3 tests/test_floats.py -v
```

The original sample combined 13,824 signed boundary cases with 32,768
seeded random triples. The external probe processed up to 262,144 rows
per batch.

Each input triple exercises scalar EE and VU0 addition, subtraction,
multiplication, division, square root, reciprocal square root, multiply-add
and multiply-subtract. Five controls repeat the scalar root, quotient and
product with an overlapping destination, then the negative-magnitude
root with both a distinct destination and an overlapping one. A known asymmetric EE product and
a root of 2 are included in every run.

- `ttfloat` checks the value operators used by the port against the
  scalar functions used by the instruction runner. A disagreement stops
  that batch and reports the row and input bits.
- `checks` counts all 21 output words per triple. Most are extra probes.
  `logged` counts just the operation whose operands occurred in the
  original program trace. GT3R's log preserves the two multiplicands
  of accumulated operations. The third input for the additional tests
  is synthetic because the log omits ACC. Additions and subtractions are
  supplementary tests on those operands.
- `mismatches` and `logged_mismatches` preserve all observed differences.
  `register_dependency` compares the emulator with itself. Diagnostics
  require agreement by both independent controls for that row. An
  unclassified logged difference requires investigation.
- Exit status 1 includes any numerical disagreement, even one with a
  known explanation. Never treat a missing report, truncated log, emulator
  timeout or nonzero process status as evidence of equivalence.

## Findings on the software interpreter

The tested macOS artifact of [PCSX2 pull request 12001](https://github.com/PCSX2/pcsx2/pull/12001)
was built for revision `81fe6c9a8d3327f0a551d5040bda4eb5c3e24266`
([workflow run](https://github.com/PCSX2/pcsx2/actions/runs/50508607556)).
Its archive SHA-256 was `e40dfdd58789fe6144fe88da0697f8288a20d733183fa28410547d99deb2715a`.
These findings apply to that executable and configuration. The general
release and other development snapshots can differ. Confirm the scalar
and VU0 recompilers are off and that each unit has all three software
arithmetic switches enabled.

On an input of 2, a distinct-destination `sqrt.s` returned `3FB504F3`.
Writing it back to its own source register returned `3F9837F0`,
the value of a fourth root. TT actually uses this form at `30789C`
and `3A4D48`. In a captured fork setup the first instruction changes
the intercept at `P+330` from `C45C6890` to `C4F35C0D`.
Disabling the software divider and square root restores the starting
position on Trial Mountain, but the resulting ride drifts later.
Neither configuration supplies an unqualified ground truth for a lap.

A 100-tick Tsukuba log contained 2,897,654 operations. The 2,431,503 EE
products, 360,720 VU0 products and 10,503 reciprocal roots agreed. Of
83,959 divisions one disagreed on the saturated result of division by
zero. Of 10,969 scalar roots, 3,209 differed. For the latter the VU0
result and scalar result on the negative magnitude agreed with GT3R.
Both use the same magnitude as the positive scalar input. Keep all
three raw results when trying a newer executable.

The first nine Novice demonstrations supplied **180,911,163** operations.
The complete 5,654-tick four-bike Trial Mountain recording (`Rdemo008`)
supplied another **151,215,819**. Each logged product, quotient or root
counts once. The counts exclude synthetic probe rows and the other
diagnostic outputs on each pair. These two earlier runs used 20 outputs
before the in-place negative-magnitude control was added.

| Operation | Novice | Different bits | Trial Mountain | Different bits |
| --- | ---: | ---: | ---: | ---: |
| EE multiply, including the product in multiply-add | 152,907,670 | 0 | 126,138,549 | 0 |
| VU0 multiply, including the product in multiply-add | 22,113,437 | 0 | 19,772,646 | 0 |
| EE divide | 4,456,543 | 9 | 4,186,462 | 1 |
| EE square root | 599,615 | 163,094 | 589,967 | 161,011 |
| EE reciprocal square root | 833,898 | 0 | 528,195 | 0 |

All ten exceptional quotients were zero-divisor saturation cases.
For every differing root both the negative-magnitude scalar probe
and the VU0 probe agreed with the port on the same input magnitude.
There were no unclassified differences in the logged operations.
This log does not retain the accumulator, instruction address or
register allocation. These totals alone cannot establish that a full
ride is bit-exact on hardware.

### Retaining the instruction and accumulator

Use the optional [instruction observer](../../tools/tt_float_sites.h)
to check actual addends and identify the instructions behind differences.
Choose a new path. The observer never changes the register file and is
only attached by the standalone comparison tool.

```sh
TTR_FLOAT_SITES="$PRIVATE/j5.sites" \
  build/ttsession "$TTR_DISC" "$J5_RAM" 1853 --boundary demonstration
```

The observer takes the first eight visits and later powers of two per
address, before execution. It stores the PC, operation and lane tag,
visit number, both source operands and the accumulator as six little-endian
words. It samples scalar arithmetic and vector macro instructions, including
broadcasts, Q, I and the cross products. For a multiply-add it tests the
accumulator at that instruction. The program sets ACC by multiplying the
supplied addend by 1.0 with that operand order on both sides. It tests
in-place scalar square roots and left-overlapping scalar division and
multiplication with the matching probes. The default probe uses distinct
destinations for the other operations. The report lists raw mismatches by address and the first
example of each kind.

The original study sampled all 55 US recordings. Each title produced
one file and each School lesson produced three for full-screen playback,
live scoring and Quick, giving 135 files in total.

The complete sample yielded **9,195,237 operations from 7,944 instruction
addresses**. With the four fixed rows this is 193,100,061 output words.
The following counts use only the operation observed at the logged address.

| Operation | Scalar EE | VU0 | Different words |
| --- | ---: | ---: | ---: |
| Add | 2,432,256 | 25,874 | 0 |
| Subtract | 1,743,626 | 18,456 | 0 |
| Multiply | 4,104,152 | 92,833 | 0 |
| Multiply-add | 65,705 | 168,688 | 0 |
| Multiply-subtract | 12,413 | 17,925 | 0 |
| Reciprocal square root | 58,750 | — | 0 |
| Divide | 381,680 | — | 334 |
| Square root to a different register | 24,877 | — | 7,318 |
| Square root in place | 48,002 | — | 44,018 |

The report retained **51,670 differing words**. For 43,951 of them the
in-place root differed from the executable's other positive scalar root.
For 7,385 the positive scalar evaluation itself differed. In both groups
the VU0 result and **both** negative-magnitude scalar evaluations agreed
with GT3R. At `302D00`, for example, input `3F800002` produced `3F800000`
both positive ways. The controls and the port gave `3F800001`.
The 334 remaining differences were all divisions by zero. There were
zero unclassified differences in the sampled operations. This is a
diagnostic result and the raw comparison still exits with status 1.

### Conversions and destination registers

At `437068` TT adds 3 to a track height with `add.s f0,f21,f0`.
The next instructions truncate to a signed word, add 2 and convert
back with `cvt.s.w f21,f21`. Both the add and the last conversion
overwrite an operand. Another case is `4A5B04`, where `madd.s` reads
ACC but writes back to its left operand. The observer distinguishes
this from `madda.s`, which updates ACC.

Collect both streams from the same instruction run, using new file names.
Run the probes individually so that a nonzero exit leaves its report
available.

```sh
TTR_FLOAT_SITES="$work/ride.ops" TTR_CONVERSION_SITES="$work/ride.cvt" \
  build/ttsession "$TTR_DISC" "$REPLAY" "$steps" --boundary player-replay
```

The conversion stream uses the same six words with bit 9 of the tag set.
It records a single input and zeros the last two words. The low nibble
selects `cvt.w.s`, `cvt.s.w`, then VU0 conversions to float and to integer
at 0, 4, 12 and 15 fractional bits. Bit 6 marks an in-place conversion.
The seeded conversion test checked 35,379 inputs and both register arrangements. All 707,580 results
matched the software interpreter. The host also checks the native
operators against the existing integer reference functions.

For a separate sample we used the Championship setup over 21,655 ticks,
Battle over 1,250, Fuji over 406, License School with a ghost over 2,200
and a saved Challenge over 5,831. The first three used staged playback
inputs. The last two used original recordings. Each completed the
instruction comparison with zero motion differences. The sample adds
78 arithmetic addresses to the 7,944 above.

| Probe | What the logged instruction does | Addresses | Samples | Differences |
| --- | --- | ---: | ---: | ---: |
| `conversions` | Scalar conversions in either direction | 615 | 13,344 | 0 |
| `overlap` | Write to just the left or right source | 5,935 | 283,011 | 0 |
| `same` | Use the same register for both sources and the destination | 305 | 14,106 | 0 |
| `arithmetic` | Full arithmetic sample, including both overlap subsets | 7,631 | 378,311 | 2,023 |

`same` compares one register against distinct registers holding identical
bits. Both overlap probes include independent controls for all seven binary
operations. Their `register_dependency` reports were empty. The logged
`same` cases were 11,290 multiplies, 2,794 adds and 22 subtracts. All
observed conversions here were scalar. Only the separate synthetic checks
exercise all eight VU0 fixed-point forms.

The 2,023 differences comprise 1,750 in-place positive roots, 261 other
positive roots and 12 divisions by zero at `2DDE9C` and `4A5A8C`.
The JSON retains every difference. `mismatches` includes other operations
run on each row, such as dividing a pair logged for an addition, so a
probe can exit 1 with an empty `logged_mismatches`. The table uses only
`logged_mismatches`.

### Which differences reach the simulation

For a zero divisor, PCSX2's software scalar divide saturates the
magnitude at `7F7FFFFF`. The port and the vector control return
`7FFFFFFF`. Follow the result to its use before changing the port.

| TT address | Observations | Effect of this difference in the sampled path |
| --- | ---: | --- |
| `2DDE9C` | 87 | A zero magnitude takes the identity path. The inverse is unused. |
| `2E1908` | 17 | A particle's ground height at `+2C` can differ. The retirement test compares height against that extreme value. It does not drive a tire or apply a force. |
| `2F7F7C` | 1 | Wear takes the magnitude and clamps it at `2F7F94`. The clamped value agrees. |
| `4A5A8C` | 229 | Arctangent computes `1 / abs(x)` even at zero. `4A5AB4` selects it only above `401A827A`. At zero `4A5AAC` skips the move and `4A5B08` overwrites the register. |

### Checking a running race

The historical external comparison sampled a separately running copy
of the game. Each observation bracketed eight words per input port
and 32 words per bike
with the race clock (`C+23964`) and each recorder cursor (`D+11C`).
Reject a changed marker, a different race or unequal Battle cursors.
The cursor advances before motion.
Choose the first completed step at 50 time units per moving tick. The
clock stays at zero during the countdown, so use the last sample of
each held packet. A later relocation before the next packet can change
the position. Never choose a sample according to whether its values
agree. Missing ticks and bit differences both fail the comparison.

Two unmodified configurations diverged on Trial Mountain. To isolate
the scalar root effect, a separate control used a private copy of a
pre-race guest state. For 196 EE `sqrt.s` sites in TT, the control
evaluated `sqrt.s(-abs(x))` in the destination register. This requests
the same root magnitude through the executable's negative-operand path.
The test preserved the surrounding instructions and branch delay slots.
Exception flags and instruction timing may differ. This experiment
changes the guest in memory. No such modification is used by the native
game or the comparison tool. The emulator executable and
disc were unchanged.

In this control the input and all four bikes agreed for **5,654 of
5,654 ticks** of `Rdemo008`. That is **768,944 words, zero missing ticks
and zero differing words**. The computer rider's fall at tick 3,705
and the player's five falls still occur. This separates the drift caused
by this build's root behavior from the outcome reproduced under the
control. A stock hardware comparison is still needed.

The same control ran **all 55 US recordings**. The observer compared
the eight input words and 32 words per bike on every controller tick,
including the hold where present. No tick is missing in any accepted
run. No word differs. The first passes of `Rdemo002`, `Rdemo011` and
`Rdemo012` missed ticks 2,028, 6,585 and 9,776 respectively. Each
recording ran again in full, with no merging of samples across runs.

| Playback | Rides | Ticks | Input and bike words |
| --- | ---: | ---: | ---: |
| Novice | 10 | 24,921 | 996,840 |
| Junior | 10 | 22,065 | 882,600 |
| Expert | 10 | 26,404 | 1,056,160 |
| Super | 10 | 65,796 | 2,631,840 |
| School Quick subtotal | 40 | 139,186 | 5,567,440 |
| Title | 15 | 117,388 | 11,911,392 |
| Total | 55 | 256,574 | 17,478,832 |

A [two-lap Tsukuba recording](recording.md#personal-arcade-replays)
also passed after saving it in the game and loading it from its card
after a cold boot. The live observer matched through the finish but
missed four subsequent ticks. A separate replay of the saved ride
matched all 13,290 ticks and all 1,807,440 observed words. The guest change was confined
to the external comparison. The native arithmetic is unchanged.

A [TMAX Challenge](recording.md#tmax-rm-at-tsukuba) tests machine
contact and the 600-tick lead timer. The unmodified PR interpreter
diverged on the first tick in the earlier control run. With the same
isolated square-root diagnostic used above, the live win matched
42,816 input words and 342,528 bike words up to tick 5,352. The
separate full replay in that diagnostic session matched 419,832
input and bike words over 5,831 ticks. No samples were missing.
The winning ride was recorded under this control. It is additional
test material, separate from the 55 original recordings.

A [TMAX Cup round](recording.md#personal-race-events-replays) at
Apricot Hill adds a three-lap championship check. The native prediction
was recorded before driving the original game. It includes tuned
suspension and a reshuffled four-rider grid. Under the same root
diagnostic, the player crossed at tick 21,655 with a result of 356,760
ms. All 2,945,080 words matched, with no missing ticks. This run used
checkpoints. Frame advance resumed on the same paused tick, with each
overlap checked against the prediction. A dropped key on one restart
required returning to an earlier checkpoint. The comparison includes
one contiguous sequence of accepted inputs and observations through
the finish. The instant replay has 478 additional ticks.

The [personal N-1 replay](recording.md#personal-school-replays) provides
a separate regression. Ignoring an empty second entry gave the correct
28,265 ms finish with an incorrect random seed on tick one and wheel
motion on tick two. The instruction comparison caught it before the
external control was needed.

## Removing compensation

- Removed an extra branch in the seated joint solver. For nearly
  parallel planes it substituted an in-plane `atan2` rotation when
  the squared tilt flushed to zero. `44F198` still executes `rsqrt`
  there. In a [260-case comparison](rider.md#continuous-riding) against `44F488`,
  the substitution changed 195 quaternions. GT4R's shared `align`
  agrees in all 1,040 words. This checks raw arithmetic, including
  non-unit quaternions on synthetic edge cases. On a separate N-1 run
  with 1,400 throttle ticks and 8,600 braking ticks, the motorcycle,
  pose and displayed joints matched for all 10,000 ticks.
- The tire sound and smoke tables now start with the authored data
  at `584CF0`. TT runs `30EEE0` to convert them in the reference
  machine. The port constructs its own tables once per race. Importing
  an already converted table from a state made the original capture's
  rounding part of the expected answer.
- The race setup keeps integer km/h up to `30BEE0`. It converts the
  selected integer once, then multiplies by `3E8E38E3`. The old host
  division, multiplication and rounding back to km/h are gone from
  course starts. Old local files without course placement retain their
  original launch convention.
- The reference countdown now runs `375CB8` before `2F2140`. Supplying
  the port's own counter to the reference hid the release tick.
- Keep the tire initializer, the suspension clamps and the TT controller's
  limits where the instructions call for them. The instruction tests
  use the same PS2 arithmetic as the game. No checks depend on tuning
  tire grip or steering for a particular
  recording.

