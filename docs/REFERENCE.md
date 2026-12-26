# First riding measurements at Fuji

**The HUD favors the model dimensions.** In third gear,
the Honda and Aprilia indicated 58 and 69 mph at the same tachometer transition.
The ratio agrees with the model dimensions to 0.3%. The GT4 tire-size calculation
predicts about 49 mph for the Honda at that point. Two independent starts on the
Aprilia also produced identical sequences of 438 integer speed readings while coasting.

These video measurements give a first target for longitudinal motion and a visual
check on steering. The [original TT routines](specs/physics.md#geometry) resolve
a correction too small for the display. The simulation takes **2 mm off each
model radius**. The separate [state comparisons](specs/physics.md#9-checking-the-original-step)
measure the time step, speed, wheel forces and roll directly.

## Source and controls

- Tourist Trophy US SCUS-97502 v1.00, PCSX2 v2.8.2, US BIOS v2.00. The boot ELF CRC
  reported by PCSX2 was `FF9C0E93`. The temporary profile used default game fixes,
  1× rendering, no cheats or widescreen patches, no memory cards and no PINE.
- Arcade → Time Trial → Fuji Speedway 2005, chase view, manual transmission,
  Street (ST) tires, Neutral form and equipment combination 1. With a fresh profile
  the available bikes included the red RSV1000R Factory '05 (`ttap0002`, 185 kg)
  and CB750F '81 (`ttho0012`, 227 kg). Use these model codes for the comparisons.
- The local GT4 reference toolkit's `mkini.py`, `launch.sh`, `keys`, `snap.sh`,
  `vid.sh`, `vframe.sh` and `vsheet.sh` provided the setup, inputs and captures.
  The launch used a separate PCSX2 data directory with a temporary BIOS copy and
  fresh settings. The helper scripts used paths inside the temporary directory.
  Each trial starts from the pre-race Start icon.

## Third-gear speed

The two bikes have the same 0–12 dashboard scale. Tick 20 at the printed 6 is
always drawn. Compare the first lit **minor** tick just beyond it, numbered 21.
Require the final lit minor tick to be 19 for three frames then 21 for three frames,
all in third gear. Read speed on the first frame of 21. The transition avoids
assigning a guessed exact rpm to a segmented display.

| Stock bike | Run 1 / run 2, zero-based frame | Display, both runs | Model radius | GT4 radius | Total reduction |
|---|---:|---:|---:|---:|---:|
| Aprilia Factory | 511 / 511 | 69 mph | 314.90 mm | 314.90 mm | 6.28875 |
| Honda CB750F | 494 / 494 | 58 mph | 333.80 mm | 281.10 mm | 7.90899 |

At a common engine speed the predicted Honda/Aprilia speed ratio is
`(Honda rear radius / Aprilia rear radius) × (Aprilia reduction / Honda reduction)`.
Using [ttphysics](PHYSICS.md#the-first-road-test) with these two model codes gives
**0.8429** from the models and **0.7098** from the GT4 tire sizes. The display
gives **0.8406**. At the next tick, 22, both runs of each bike also agreed at
61 and 72 mph respectively. These are rolling starts under throttle. Integer mph,
tire slip, clutch state and dashboard filtering limit precision. The result supports
the model radius as a starting value. Using TT's actual 312.900 and 331.805 mm
rear radii yields **0.8432**. An independent distance measurement would test
how the HUD maps simulated motion to displayed speed.

For the four comparison clips (`aprilia`, `aprilia2`, `honda3`, `honda4`), start the
GT4 video helper, then use the following input tokens with its process-specific
keyboard helper. The timings are host milliseconds. End video after pausing.

```text
gap:120 cross:110 wait:3400 +cross wait:920 r1:110 wait:390 r1:110 +d wait:520 -d wait:2750 -cross wait:1550 start:110
```

## Coast-down

For `coast` and `coast2`, select Start with Cross and give no further riding input.
TT brings the bike up to speed before giving control to the player. Align at the
first 38 mph sample in first gear (capture frames 287 and 294). Every displayed
speed matched through the first 8 mph sample, inclusive. The video timestamps give
approximately 59.94 frames/s. This measures repeatability at the display resolution.

| First reading on deceleration | Frames after alignment | Elapsed seconds |
|---:|---:|---:|
| 37 mph | 20 | 0.334 |
| 30 mph | 82 | 1.368 |
| 20 mph | 198 | 3.303 |
| 10 mph | 382 | 6.373 |
| 8 mph | 437 | 7.291 |

The bike took 1.94 s to lose 10 mph starting at 30 mph and 3.07 s starting at
20 mph. A constant deceleration would miss this. The capture alone cannot separate
engine braking, grade, clutch and rolling resistance.

## Steering response

The first three-gear Aprilia runs used this common prefix. D maps to full
right on the left stick. After the second shift, the straight control omitted
the steering command. The other runs added `+d wait:250 -d` or `+d wait:380 -d`
and held the throttle through the measurement window. The helper inserts a
20 ms pause after key-down, so the wait token alone understates hold time.
The operating system and emulator determine which game frame samples each edge.

```text
gap:120 cross:110 wait:3400 +cross wait:1030 r1:110 wait:390 r1:110
```

In the red Factory chase view the probe subtracts the median horizontal pixel
of the dark rear tire from that of the red tail. It uses the median of frames
360–380 as a baseline and the maximum five-frame median centered in frames
380–449. These windows apply to the original clips with the GT4 video helper's
lead-in. Use the same event alignment before comparing new recordings.

| Right input wait | Clips | Peak change from baseline |
|---|---|---:|
| None | `straight` | 0 px |
| 250 ms | `turn` | 23 px |
| 380 ms | `turn2`, `turn3` | 42 px in each |

These are image displacements. Camera motion, rider animation and perspective
can affect them. Do not convert them directly to lean angles. Some runs left
the track later. The steering checks end before that happens.

## Recheck a recording

[ride_trace.py](../tools/ride_trace.py) uses Python 3, FFmpeg and ffprobe on
local 640×480 MP4 captures. Use the US mph HUD and the same chase view. The CSV
uses original presentation timestamps and zero-based decoded frame numbers.
Blank cells mean unreadable or unavailable. There is no interpolation. The
`--aprilia` marker is specific to the red Factory at Fuji. Check frames visually
before using another camera, bike, HUD scale or background.

```sh
python3 tools/ride_trace.py --aprilia "$TTR_RUNS/aprilia.mp4" > "$TTR_RUNS/aprilia.csv"
python3 tools/ride_trace.py "$TTR_RUNS/honda3.mp4" > "$TTR_RUNS/honda3.csv"
python3 tests/test_ride_trace.py -v
```

Set `TTR_RUNS` to the directory with the ten named private video clips. Without
them the synthetic HUD tests still run. Keep the recordings and CSVs outside Git.
