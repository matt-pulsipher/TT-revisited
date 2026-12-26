# From TT parts to race parameters

**The stock motorcycle setup can be built from each supported disc alone.**
[The native code](../../src/tt/bike_setup.cpp) produces the equipment and
specification. [The converter](../../src/tt/bike_parameters.cpp) produces
all 4,456 bytes of the road bike's parameter block, including relocated
tables. On US 1.00 it agrees byte for byte with the original setup routines
in the EE interpreter on 132 bikes and 9,865 single-control trials. The
[Arcade check](#arcade-setup-and-quick-tune) adds 1,980 tire selections
and 528 combinations of changes. [Separate
comparisons with PCSX2](#checks-against-the-game) have small differences.

Use this page with [vehicle physics](physics.md), which covers the order
of updates after setup, and [the comparison to GT4](../ENGINE_CHANGES.md).
Hexadecimal addresses and offsets refer to TT US SCUS-97502 1.00. Scalars
are little-endian. Values and counts outside addresses are decimal.

## What to reuse

1. Mount `TT.VOL` and read the release's database in `specdb` (`TT_US2630`,
   `TT_EU2630` or `TT_JP2630`). Look up the bike's label,
   integer ID and model code separately. Use the stock parts corresponding
   to the label. Match `car/open/<model>` by model code.
2. Keep GT4's [equipment](../../engine/gt4r/src/gt4r/sim/equipment.h)
   (`X`, `178` bytes) and [spec](../../engine/gt4r/src/gt4r/sim/car_spec.h)
   (`S`, `600` bytes). Use `tt::stock_bike` and `tt::bike_spec`. These call
   the pinned common builders with TT corrections. For a design-speed edit,
   call `generate_gear_ratios` before rebuilding the spec.
3. Feed the final spec and entire CAR4 to `tt::bike_parameters`. The result
   `P` stores relative offsets for tables. Use `relocated(base)` when
   comparing to a live EE record. The 72 pointers are the two arrays of
   each of 36 curves. Never copy those 32-bit guest pointers into host
   pointers. Zero the record before assigning fields.
4. Start a new live slot using the [race layout](physics.md#3-live-records).
   Preserve per-slot parameters. The geometry work area is shared scratch.

Scope here is a fresh, uncapped, human-controlled stock bike on pavement
with the Free Run switches. TT's equipment, spec, static parameters and
live state have **four different lifetimes**. This test does not exercise
all combinations of settings, event overrides, wear or computer modifiers.

### Original call sequence

| EE entry | Role and output |
|---|---|
| `40BED0` | Look up bike ID, install parts and stock settings into `X` |
| `40C828`, `40AC98` | Initial settings and optional computed ratios via `2F8C40` |
| `2F1878` | Conductor setup. Find the entry via `*(*(*(C)+60)+8)`, then index the pointer array. `X` is at entry`+FD8`. Get the model info through entry`+4840` and virtual `+58` |
| `3A0BF8` | Build `S` from `X`, flags, a defaults object and the rig. Calls `408D48`, then fixes up values |
| `30B440`, `39EED0` | Apply entry aid switches. Layout 1 clears ASM on this route. Keep the TCS setting and gain tables |
| `2FE6E8` | Convert the model rig into work area `583140`, index zero in this caller |
| `30B0F0` → `3089F8` | Convert `S` to `P` at `C+A8+1168*i`. `B+10` points here |
| `2FEBE8` | Compute model point clearance. At `2F1ECC` the player record is ready to compare |

### Part rows and settings

`GENERIC_CAR` grows to 27 bytes. Read `+13/15/16` where the car path
uses `+11/13/14`. `CHASSIS` gains an 80-byte geometric prefix. The bytes
in its shifted tail include the following distinctions.

| Source | Destination | Interpretation |
|---|---|---|
| `CHASSIS+48` | `S+134` | Raw rear outer radius, float, used in generated gearing |
| `+50/54` | `S+10/1A` | Length and nominal wheelbase, halfwords. Five nominal wheelbases are zero |
| `+56` | **both** `S+20` and `S+3A` | Bike kg. `+5C` disagrees on seven models. Use 146 kg on `ttsu0016` and 210 on `ttya0013` |
| `+6C` | `S+22` | Front load share in percent |
| `+6D` | `S+24/25/26` | Multiply by 10, then take 40% and 13% of that byte with integer truncation. Stock gives 60, 24, 7 |
| `+6E/6F` | `S+27/02` | Height increment and layout. Require layout 1 |
| `+72/73` | `S+38/39` | Add `X+168` before narrowing to bytes |

The five zero-wheelbase rows (`ttho0026`, `ttka0012`, `ttmo0002`,
`ttya0020`, `ttyo0001`) still have valid geometry. The model determines
wheelbase on **every** stock motorcycle. In `3A1020` the layout-1 brake
default at `S+1AA` is 120. The shared car builder defaults to 140.

The settings binding at `139228` leads to a dispatch at `136920` with
table `5E1180`. The active sheet begins at `object+8+190*index` with the
index at `object+4D8`. Keep the indices separate from interpolated
physical values. `40CDE8` applies
`low + trunc((high − low) × (index − 1) / (levels − 1))` for multiple
levels and uses the lower endpoint for fixed parts.

| Setting | Setters | `X` | Row and use |
|---|---|---|---|
| Spring front / rear | `405E28 / 405E50` | `16D / 16E` | `SUSPENSION+34/37` byte triplets. Divide third byte by 10 for default index. Counts at `6F/70`. Output `S+58/70` |
| Preload front / rear | `405E78 / 405EA0` | `16B / 16C` | Signed halfword bounds at `00,02 / 06,08`, default low byte at `04/0A`. Counts at `71/72`. Output `S+9A/9C` |
| Front compression | `405A80 / 405AA8` | `146/147` | Two points. Also selects the front rebound points |
| Front rebound | `405B18 / 405B40` | `148/149` | Stored, bypassed by `409A78/409A94` |
| Rear compression | `405BB0 / 405BD8` | `14A/14B` | Two points |
| Rear rebound | `405C48 / 405C70` | `14C/14D` | Two points |
| Roller | `405858` | `16A` | `GEAR+2D` count, `2E/2F` endpoints, `30` default. Interpolate into `S+159` |

Two surprises matter when reproducing the sliders.

- **Front rebound** follows the compression indices even with its own
  stored setting. This peculiarity is shared with GT4's spec builder.
- **Preload** survives in the spec. `309E6C/309E94` read both settings.
  `309EF4–309F0C` replaces the two heights on the bike path with rear
  radius minus rear arm Y. The later lift affects both ends. Applying
  the preload again as an extra force would change the game.

As a second check, the Aprilia player entry was edited one byte at a
time. After setup to `2F1F94` and five original `2F2140(C,0)` steps with
the two [step substitutions](physics.md#procedure), the entire `241D0`
bytes starting at `C` were unchanged for levels 1 and 10 of each of
`16B/16C/148/149`. The positive controls `146` and `14C` changed 23/24
and 11/12 parameter bytes respectively. This says nothing about a
viewer reading the equipment directly.

## Garage parts and exhaust

[The installed equipment](../../src/tt/bike_setup.cpp) feeds the simulation
and the mixer. TT `40DDA0` reads the kind byte at `GENERIC_CAR+13`
(Online `305BD0` reads `+11`). Values 1 and 2 write 3 and 2 to `S+120`.
For 0 or 3, `40E3C8` returns the fitted `MUFFLER+6` or −1 if absent.
A positive value writes 1, otherwise 0. This changes the scalar at
`P+1128` in `3A03D8`, consumed by `2FE5A0` and `3CB5E0`. A stock-only
specification had lost that change even when the menu showed the part.

The [garage check](../../tests/test_setup.py) runs `ttsetup --garage`.
For 132 stock setups, 129 exhaust choices and 320 tire choices per
axle, all 901 specs, 6,000 gear words and 4,014,856 parameter bytes
matched. Relative to stock, 70 exhausts, 187 fronts and 188 rears
changed the parameter block. The sound check stops the original
`36ACA8` at the file request, after `40D038`, `40D068`, `40D170` and
`3473C8` select the engine number, muffler and boost variant. Both paths
matched on the 261 stock and exhaust cases (522 file requests). The
70 changed exhausts selected a different bank. See
[the race mix](presentation.md#the-motorcycle-mix).

## Free Race and Garage sheets

The second button under Practice launches a two-entry session. The
`FreeBattleRoot` script supplies a rival and paint. Its `tt_arc_sample_2`
template does not dictate the opponent. Qualifying uses the same
practice class with a different grid.

The active row in `M+68` matters even when the course comes from
another menu. Free Race uses `tt_arc_sample_2` (4176), Free Run uses
`freerun` (3301), and Arcade Time Trial uses `sample_entry_1` (2562).
The two solo templates have no course, so keep them outside the
scheduled-event list. [Qualifying](standalone.md#championship-qualifying)
keeps the round instead. In all four cases, `3058E8` copies the six
tables at `C+238E4` and the timed controller returns `FF` for pace.
Only the solo controller fills zero entries of the last table with 20.
The [comparison](../../tools/standalone.cpp) selects Time Trial by the
row ID. Entry `+1214` is ambiguous because an owned RC162 also sets it.
[New recordings](../../src/tt/ride_log.cpp) retain the row selection
with `event_limits`. Older recordings keep their original defaults.

| TT US | GT4 Online | Role |
|---|---|---|
| `110D50` | `112578` | Practice setup, quick page, command loop and return |
| `10C100` | `10D448` | Apply scripted opponent overrides, starting at slot 1 |
| `111340` | `112B68` | Resolve the short display name and paint chip by grid position. The player starts last. |
| `10B128` | `10C288` | On Start, copy the active Garage equipment sheet into the player entry |
| `40CE20` | `304C50` | Copy the 400-byte sheet |

`10C4E8` clears the opponents' condition guard and equipment byte `166`
after replacement. The [ride setup](../../src/tt/ride_log.cpp) preserves
the distinction between a stock Free Race rival, an event entry and an
edited Garage bike. Keep the [number](awards.md#series-and-numbers)
and paint in the entry. On Set B, a rear preload change writes the
index at `16C`. The old height at `13E` remains until the spec builder
resolves the levels. No additional suspension force is applied.

`Session.test_free_race_entries` runs `ttsession --boundary free-race`
with the two-bike `pref4` capture. TT builds fresh equipment and the
selected sheet, then accepts the rival override. The check compares both
entries across the US catalog, all three active sheet choices, stock and
edited preload, and the quick grid. All 132 bikes, 251 paint selections,
396 sheet choices and 289,272 checked equipment bytes agreed. The test
starts with `405020 → 408750` and follows [the condition record](awards.md#distance-and-condition)
through the odometer setter and `10B128` for each sheet. The original
test used `40BED0` directly, missing the owned bike's guard and the
category 101 exception. It omits unused gear words after
the last valid gear, as in `ttsetup`. It checks the grid name and order
separately from the equipment paint index.

The [save editor](../SAVE_EDITOR.md#editing-a-motorcycle) uses the same
`apply` and `changes` conversions. [Sheet tests](../../tests/test_tour.cpp)
start with each model's stock CARS parts. The 12,445 selections across
132 bikes include 842 part choices, each discrete setting and the two
ends of each adjustable ratio. Every selection survives conversion to
equipment and back. A separate sequence reproduces the five-lap
[Supersport setup](../../tests/supersport.h) on the CBR600RR RM,
including Final 2.560, Auto 280 km/h, Final 2.680 and fourth gear 1.800,
in that order. [Desktop tests](../../tests/test_game.py) set rear preload
to 7 on a Forza Z, copy B to C and restart. The Free Race grid and ride
both use B with preload 6/7.

`GameTest.test_free_race_sheets` opens the actual Practice settings page,
switches to Set B, changes rear preload from 6 to 7, rides at Laguna Seca
and plays back the ride. It checks that the opponent stayed stock and
that both bikes kept their setup and paint on replay.

## Event equipment

Look up the bike and its event entry separately. TT `40F058` and Online
`306E88` read the selected entrant. TT `40BE90` sends table 38
(`ENEMY_CARS`) to `40C0E0`, paired with Online `303FE8`. The entry can
replace parts before `40C2B0` applies `DEFAULT_PARAM`. The TT-specific
work in [entered_bike](../../src/tt/bike_setup.cpp) comes after the
[shared part lookup](../../engine/gt4r/src/gt4r/sim/ai/entrant.cpp).
Leave GT4R's car ratio generator disabled here. Apply TT's transmission
rules with the selected settings, and resolve the suspension levels when
building the spec. The input to the motion code is the resulting spec.

[RidePlan](../../src/tt/ride_log.cpp) owns the choice for the race,
quick page, recordings and ghosts. License and Challenge take the
assigned bike, and [Preview](standalone.md#event-preview) takes all
entries from the event. For a scored race, keep the rider's selected
garage sheet in slot zero. Rivals use the entry equipment. Qualifying
keeps the original opponent pool even when its race rules switch to
practice. New recordings mark `equipment = entered`. Without the flag,
old recordings keep the stock rival setup and the earlier starting
procedure, so loading them does not silently change the inputs' meaning.

The US event files contain 1,735 pool rows and 208 distinct equipment
IDs. Within one pool the same model always resolves to the same equipment
ID. A model alone is insufficient across pools. Relative to stock, 98
IDs change tires and two change the brake controller. One changes both.
Five reference explicit settings. An equipment ID change need not change
the numeric spec.

Run `ttsetup DISC --compare right0.bin --entrants`. It compares 132
stock choices and all 208 entries through the original setup routines.
All 340 specs, 2,243 gear words and 1,515,040 parameter bytes matched.
37 entries produced a different spec and parameter block from stock.
The [regression](../../tests/test_setup.py) checks those counts. The
special cases include the TMAX Cup tires and `uslt40001`, which
replaces the brake controller and both tires.

## Arcade setup and Quick Tune

The Quick Tune popup changes a run. It leaves the garage sheets alone.
The game reads two different sets of choices. Initial tire selection
belongs to the field. Subsequent tune changes belong to the player.

| Online | TT | Action |
|---|---|---|
| `10E398`, `10F1D8` | `10D108`, `10DF48` | Populate Single and Time Trial grids. Read `tire_idx` from the menu. Give each entry that tire on both axles. Copy it into the popup. |
| `10E628`, `10F460` | `10D398`, `10E1D0` | Copy transmission and the riding form into the player. Consume a confirmed tune and clear the pending flag. |
| `26A310`, `2818A8`, `1B7E88` | `339588`, `36DF90`, `33FF28` | On reset, select available tires in the parts list. In Battle the two entries started with separate selectors at `+1C8` and `+2B8`. |

The player is the last displayed Single grid row. The base figures
come from `30C0C0`. `30C7F0` truncates metric horsepower before the
script converts units. `410930` tests bit 3 of `GENERIC_CAR+14` and
hides power on five bikes. This affects the menu only. `30C960` gives
whole kilograms. The script applies the level to these original integers
when it refreshes the grid. Do not repeatedly scale the previous output.

The [page adapter](../../src/game/route.cpp) sets dry course `+490`,
the two levels `+3AC/+3B0`, speed and bounds `+3B4..6`, tire types
`+3B8/+3BC`, transmission `+3C0` and riding preset `+3C8`. The disc
project limits power to ±20% and weight to ±10%. A fixed gearbox
exposes zero for all three speed fields. A generated one uses
`GEAR+26/27` and the current equipment slider in units of 10 km/h.
Cancel leaves the last confirmation in place. On Start, `3818D0`
rebuilds the preset at 175 cm even without `IsQuickTuned`.

When `+48C` is set, add 100 to the weight and power levels and write
equipment `+162/+163`. Write the two selectors at `+160/+161`. A nonzero
speed goes to `+12A` before `40AC98` generates six ratios. Set `+165`.
The reset callback consumes that flag. `411ED0` opens the bike's
`CARS` list. `412108` finds the first matching front and rear parts in
tables 25 and 26. `40E4A0` fits them. An unavailable category leaves
that axle's part in place. [The port](../../src/tt/bike_setup.cpp)
uses GT4R's lookup and TT's ratio generator. Street/Performance are
indices 0/1, Hard/Medium/Soft are 2/3/4. The street selector changes
both ends together. A racing bike can mix compounds.

At `308B24` scale the motorcycle by `S[8]` percent. Zero and 100
keep the original mass. Store the whole kg result at `P+1094`,
truncating after integer multiplication and division. Separately
compute `float(kg) * (float(percent) / 100)` with EE rounding, then
add 70 kg at `308E40` into `P+48`. The FTR at −1% displays 117 kg and
runs at 187.81 kg. Using 187 kg for physics changes the starting state.

`ttsetup DISC --compare EE_RAM --arcade` exercises both original menu
initializers for each of the 132 bikes. The 264 rows matched, including
ten withheld power entries. The isolated interpreter supplies the raw
requested parts file, temporary storage and thread identity. TT's
original selectors, fitting callbacks and parameter converter run on
that side. Five categories times three resets plus four mixed tunes and
the stock case give 2,640 equipment/spec comparisons and 11,763,840
parameter bytes. For each reset, 188 of 660 choices change the parameters.
All 528 mixed trials change them. This samples combinations, not every
possible slider product.

[Desktop tests](../../tests/test_game.py) exercise FTR confirmation and
cancellation, a TZ125 at 230 km/h with hard front and soft rear, and
two TMAX entries on different compounds. [Saved runs](../../src/tt/ride_log.cpp)
record both player tires, the grid choice, power, weight and speed.
Earlier runs without `quick_tune` keep the stock parts they used to run.

## Engine, ratios and speed

### Torque and losses

In `2F35C0` the `S+BF` samples start at `S+C0` (hundreds of rpm)
and `S+D8` (halfwords). Build the descriptor at `P+140` with angular
speeds at `14C` and torques at `1AC`. Multiply rpm by the EE single
`3DD6774E`. A zero final torque repeats the preceding word. Treat
negative values below −1 as unsigned. For a fresh stock engine use

```text
lo = S.h[10C] / 100            # default 1 when zero
hi = S.h[10A] / 1000           # same default
scale = (S.h[108] / 1000 or 1) * 0.01
if S.b[07] outside {0,100}: scale *= S.b[07] / 100
factor = lo + (hi - lo) * (omega - first) / (last - first)
torque = (word * 9.8) * (scale * factor)
P[210] = S.h[BA] * 0.1 * 9.8 / last
```

Use the program's 9.8 constant (`411CCCCC`). The metric catalog probe
uses a different physical conversion. `P+20C` holds the greater of
the rev limit (`S+BD`, default final sample) and upshift plus 200 rpm.
Idle `P+20E` is `10*S[BC]`. Find peak torque and power from the first
sample to the limit at 100 rpm intervals, clamping outside the curve.
Take the earliest strictly greater power, using torque divided by 9.8,
times rpm, divided by `44330CCC` as a float. The CVT and pace calculation
use these results.

### The 55 generated six-speeds

The count and formula below describe the US release. Japan has 52
generated transmissions. Europe's 57 include two adjustable five-speeds,
the Kawasaki Z1000 S1 (`ttka0020`) and Yoshimura GS1000R (`ttyo0004`).
These use the five-speed row in the [shared gearbox table](../../engine/gt4r/src/gt4r/sim/program_tables_values.inc).
Use `step(155,165)` for the gap, `step(188,190)` for growth and start
the loop at 5. The first-gear multiplier, radius and reverse calculation
stay the same. The [disc setup test](../../tests/test_setup.py) checks
the stock forward ratios and that neither bike has a sixth gear.
The original-program comparisons below cover US 1.00 only.

`GEAR+25` selects this path. Use the **unscaled** gear word slots
`X+110` through `11C` including reverse. Design speed `v = 10*X[12A]`
in km/h. `GEAR+26/27` bound the slider. Derive the effective final
drive from `S+150` in thousandths, also multiplying by `S+152` in
thousandths if `S+154` is 1. Generate the highest gear first.

```text
t = (v - 150) / 250
step(a,b) = 200/b + t * (200/a - 200/b)
gap = step(165,175)
growth = step(190,192)
first = step(190,200)
radius = S.float[134] - 20 * 0.0001
g = ((100*S[BD]*rpmToRadians * radius) / (v * kmhToMps)) / final
for i = 6 down to 1:
    if i == 1: g *= first
    word[i] = trunc(g * 1000)
    g *= gap
    gap *= growth
word[0] = trunc((3*word[1] + word[2]) / 4)
```

Keep the floating value for the next iteration. On `ttap0003` the
stock slider 31 produces 3238, 2182, 1593, 1220, 980, 825. The stored
reverse is still part of the record. `40AC98` copies more stack words
than the generator defines. `408D48` sets inactive spec ratios to −1.
Ignore only the inactive equipment words when comparing. Compare **all**
of `S` and `P`.

### Gearbox editor and chart

The garage distinguishes the final drive in use (`X+128`) from the
one used for the last Auto adjustment (`X+12C`). The second value
matters after moving Final by hand and opening the editor again.

| Online | TT US | Operation |
|---|---|---|
| `135E58` | `134408` | Auto saves the current final, computes at ten times the slider value and copies gears 1 through N. Leave reverse as installed. |
| `1350C0` | `133670` | Report the final and speed ranges, gear count, overall limits and the individual ratio limits. Fixed transmissions return zero bounds for the ratios. |
| `217F40` | `2F9050` | Temporarily replace the final with the last Auto final, generate the base gears and restore the current final. |
| `217E18` | `2F8F28` | Set the inner limits a third of the way to each neighbor, the first upper limit at 9/8 and the last lower limit at 7/8. Truncate before returning the integer. |
| `134420` | `1329D0` | Draw the active gear pairs, or a temporary Auto set, against the **current** final. `40D220` permits transmission types 0 and 2. |

`updateCurrentStatus` calls `132288 → 30C0C0 → 3A0BF8` without a
race model. `2FE840` loads the chassis into the wheel work area and
subtracts the tire deflection. TT `2EDE60` adds a motorcycle path to
Online `20C898`. The [gear graph](../../src/tt/bike_engine.cpp) reads
that working rear radius at `583150`. Calling the chart in isolation
can draw the graph with the last motorcycle from a captured race.
The [live race](../../src/tt/bike_parameters.cpp) uses each model's
own wheel data.

[The combined check](../../tools/tt_garage_checks.cpp) runs with
`ttsession DISC ts1.bin 0 --boundary garage-tuning`. It stages the
script value wrappers, memory allocation and part choices. TT runs its
gear callbacks, part and level setters, status refresh and race entry
copy. Sheet A stays stock. B and C combine different tires and exhausts
with opposite slider positions, then edit Final and individual ratios.
Across 132 models this checks 668 part changes, 2,158 slider edits,
110 Auto changes, 770 installed gear words, 616 range lists and 5,676
plotted points. After switching sheets in C, A, B order, all 144,636
active equipment bytes matched. The [menu test](../../tests/test_menu.cpp)
also checks cancellation and confirms a CBR1000RR setup through the
US Settings script, saves, reopens it and compares all six slider ranges.

### Power and torque curves

`MCarGarage.buildEngineCurveData` (Online `134640`, TT `132BF0`)
checks bit 3 of `GENERIC_CAR+14` first. For five works bikes TT returns
an array of six nil values. The Settings script leaves the curves empty
and hides both rpm labels. This display flag has no effect on race torque.

The other bikes return two lists of points, peak PS and kgf·m, the
first rpm and the rev limit. The points use the rpm interval between
those two ends and scale to the bike's own peaks unless a larger scale
is requested. TT `2EDD90 → 2F3A88` applies the record's condition.
[The combined check](../../tools/tt_garage_checks.cpp) completes the
usual new-bike handoff before plotting. Omitting `408888` after
`408750` leaves an interim −300 km and can lower peak power by 3%.
The [native reader](../../src/tt/bike_engine.cpp) matched 14,574 power
and torque points and 15 withheld results across the three sheets.
The menu test calls the script method on all 132 bikes separately.

### Reductions, shifts and scooters

`2ED0B0` sets `P+280+4*i` to the ratio times primary and optional
secondary reduction in that order. Reverse has a negative sign.
`P+2A8+4*i` is that value divided by the corrected rear radius.
`P+24C` is `S.h[B8] × 0.001`. For end `a`, wheel and shaft inertias
are `0.01*S.sh[174+2a]` and `0.01*S.sh[164+2a]`. Store radius/wheel,
shaft times primary plus twice wheel, and wheel/radius² in paired
fields `2F4`, `2FC` and `30C` respectively.

`P.h[26C]` is the greater of idle plus 100 and `S[160]` times 10
(50 for a scooter). `P.h[26E]` is `100*S[BE]`. For each following
ratio, transform upshift angular speed by next/current, truncate to
rpm, average the first result with the clutch threshold, then subtract
the truncated rpm corresponding to 10 km/h in the next gear. Floor
each result at clutch plus 500. The first result occupies `P+270`.

For the eight kind-7 scooters, `306B60` and `307588` preserve the
absolute second reduction per meter at `2B0` **before** replacing `288`
with second/first. `P+270` becomes the lower of upshift minus 500 and
peak-power rpm. For the [running variator](physics.md#scooter-transmission)
use `P[29C/2A0/2A4] = 2, 0.5, 1/peakTorque` and
`P[2C4/2C8/2CC] = 0.12, 6/(1-P[288]), 0.1*S[159]/upshiftOmega`.
The roller changes the last coefficient. The special fallback to 80
tests the halfword at `S+158` against 7, so it applies only to a
kind-7 record with zero in the roller byte.

### Resistance and speed estimate

The initial `P+101C` is rev-limit angular speed divided by the top
absolute reduction per meter, capped at about 333.33 m/s. On the stock
path, test whole km/h from zero up to, excluding, the truncated limit.
Use the current gear for the test, then shift on rpm strictly above
upshift. The CVT holds the target speed by scaling its first reduction
by `clamp(targetOmega/omega, P[288], 1)`. Interpolate the resistance
coefficient between the following knots.

| Speed km/h | 0 | 4 | 20 | 58 | 116 | 200 | 308 | 400 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Coefficient × 1000 | 0 | 0 | 10 | 15 | 32 | 72 | 144 | 255 |

Multiply `S.sh[40]/10000` by half the air density, then by `S[42..44]`
in hundredths for `P[10B4/10B8/10BC]`. At each speed in m/s, update
`P[101C]` when torque times effective reduction per meter exceeds
`0.3*rolling(v)*(P[1088]+(P[10B8]+P[10BC])*v²)+P[10B4]*v²`.
This is a setup estimate. The 132 results ranged from 123 to 359 km/h.
The live [draft and body terms](physics.md#engine-and-resistance-before-input)
are separate. `3A4C70` stores a pace estimate at `P+1024` using
the eighth root of a grip, aero, mass, power and torque product.
[The native finish pass](../../src/tt/bike_parameters.cpp) gives its
order of operations.

## Chassis, suspension and grip

Use the [axis, center, mass and clearance equations](physics.md#4-from-parts-and-model-to-a-bike).
Radii lose 2 mm. Negate the negative steering stop at `D+2C`.
Total mass includes 70 kg on this path. For in-line wheels the three
inertias are ten times `S[24..26]`. With end number `a=0,1` set
`A=P+314+74*a` and `R=S+58+18*a`. Use the fork cosine at the front and
1 at the rear. `3079A0` builds the spring and two damper curves.

```text
m = (S[8C+a] * 0.01) / cosine
k = (R[0] * 979.99988 * m) * m
unsprung = R[3] * 0.25
for each four-byte sequence at R+4 and R+8:
    v,w = byte[0,2] * 0.01 * ((100 / S[8C+a]) * cosine)
    f,g = byte[1,3] * 5 * 9.8 * m
    d = f*w - g*v
    e = f*f*w - g*g*v
    if v != 0 and f != 0 and w > v and g > f and d > 0 and e <= 0:
        q = e / (2*d)
        r = f*g*(g-f) / d
        gain = sqrt(r)
        offset = -q*q / r
        intercept = -gain * sqrt(-offset)
    else:
        offset = intercept = gain = 0
```

Write `offset, intercept, gain` at `A+18` and `A+28`. The fourth
float in each group starts at zero. Store `k` at `A+14`, unsprung
mass and weight at `A+40/44`, and `R[1]*98`, `R[2]*98000`,
`R[13]*98` at `A+38/3C/48`. The last row index here is decimal 13.
Once both ends are built, set `reference = rearRadius − D[38]`,
`lift = 0.005*S[27]`, `height = reference + lift`. Both `P+40/44` use
height. `P+3C` takes the front and rear weighted sum of the reference
before adding lift. `P[54] = -lift`. Preserve that order for rounding.

```text
load = sprungMass * 9.8 * endShare
sag = -load / k
bound = min(height, reference - P[54] - S[92+a] * 0.001)
gap = S.sh[66+18*a] * 0.001
A[10] = sag
A[0C] = radius - height + sag
A[04] = sag - height + bound
A[00] = A[04] if bound + gap > height else A[04] + gap
A[08] = min(sag + S[94+a] * 0.001, unsprungWeight / k)
```

At `307C90` compare `A[0C]-A[08]` for the two ends. For the end with
the smaller distance subtract the difference from its `A[08]`. Use
the unchanged value on the other end. The outputs are `P+360/3D4`.

### Tires and brakes

TT still builds three tire records per end. Reuse
[GT4's curve construction](../../engine/gt4r/src/gt4r/sim/convert.cpp)
with the destination moved by `44`. The records at `P+454` have
stride `1EC` and five descriptors at `6C, BC, F8, 170, 1AC`.
Move the two surface maps with the records. Rebase all pointers.
`308648` dispatches the curve helpers. `308870` applies a separate
correction using `(0.5*P[108C+4a] + A[44]) / P[2E0+4a]` in the
last curve. Multiply the record's first coefficient by the interpolated
result. The floor at record`+68` is `min(1, 0.8 / grip)`, where grip
is the selected tire percentage expressed as a fraction. Select
the front block for the rear too when `S[1E0]` is zero.

The two four-point angle tables at `P+3FC/408` reverse the byte order
of each row at `S+1D0+4a`. Inputs are `(128-byte) × 0.125°` in
radians and outputs come from eight bytes later divided by 200.
For stock zero camber the third knot supplies `P[1038+4a]`.
`P[105C+4a]` is `S[178+a] × 10 × 9.8` and `P[1080+4a]` is
wheel radius divided by that torque. Keep the controller fields
`P[1070+4a]` and `P[1078+4a]` in tenths and hundredths respectively.

### Numerical details

Use [EE float operations](../../engine/gt3r/src/base/ee_float.h)
and GT4's [two-argument angle](../../engine/gt4r/src/gt4r/sim/ai/ee_math.h).
The GT3 angle alone missed 17 stock clearance results. Use separate
sine and cosine calls for rake. Observed native wheelbases ranged from
1.23748 to 1.63497 m and trail from 0.02974 to 0.16923 m. Of 132
clearance results, 108 reached the 46° ceiling. The smallest was
0.665119 rad on `ttho0017`. Do not clamp the actual bank to this target.

## Checks against the game

Build `ttsetup` with the [research tools](../TESTING.md#build-the-test-tools).
`BEFORE_RAM` below is the owner's private 32 MiB `eeMemory.bin` from
a running [Fuji Free Run](physics.md#procedure). No game files are
written. The image-free invocation needs the RAM file alone.

```sh
build/ttsetup "$TTR_DISC"
build/ttsetup "$TTR_DISC" --model ttap0003
build/ttsetup "$TTR_DISC" --compare "$BEFORE_RAM" --sweep
build/ttsetup "$TTR_DISC" --compare "$BEFORE_RAM" --arcade
build/ttsetup --rebuild "$BEFORE_RAM"
python3 tests/test_setup.py -v
```

**Disc vs original program.** `--compare` gives each side the same
bike identity and original model. The native side reads TT.VOL.
The other side runs the TT program against its own loaded SpecDB in
a disposable EE. It initializes global tables at `3061F8`, builds stock
equipment, applies edits, checks equipment, builds the spec, checks
every byte, clears ASM, runs geometry, conversion and point clearance,
and checks every byte again. No calls in those routines are replaced.
The air-density initialization yields `3F999998` from `12*0.1` in
this interpreter. Captured PCSX2 uses `3F999999`.

`--sweep` adds each setting at every level supported by that bike,
including its default. Each row starts from a fresh copy of stock.
Damper edits set both points as the menu does. A change is relative
to the same bike's baseline.

| Control | Trials | Changed spec | Changed final parameters |
|---|---:|---:|---:|
| Front spring | 636 | 504 | 504 |
| Rear spring | 636 | 504 | 504 |
| Front preload | 1,320 | 1,188 | 0 |
| Rear preload | 1,320 | 1,188 | 0 |
| Front compression | 1,320 | 1,188 | 1,188 |
| Front rebound | 1,320 | 0 | 0 |
| Rear compression | 1,320 | 1,188 | 1,188 |
| Rear rebound | 1,320 | 1,188 | 1,188 |
| Computed speed | 593 | 538 | 538 |
| Roller | 80 | 72 | 72 |

Stock alone covers 69 fixed, 55 generated and 8 CVT gearboxes, 874
active gear words including reverse, and 588,192 parameter bytes.
Together the **9,997** configurations matched **66,437** gear words,
**15,355,392** spec bytes and **44,546,632** parameter bytes. Of the
latter, 41,331,154 were assigned by the converter and the rest were
zero-initialized. An assigned byte can itself contain zero.

**Original program vs PCSX2.** `--rebuild` reruns the real conductor
setup with the player's entry and the game's original globals. Stop
just after clearance and require identical results from two distinct
fills of `P` (zero and `A5`). This comparison includes live model lookup
and race switches. All three pairs of fills agreed. The resulting
1,114 words per bike differed from the saved PCSX2 parameters as follows.
All observed differences were in floats. The distance is the absolute
difference of the two unsigned bit patterns at a word.

| Capture | Bike ID | Differing words | Largest distance | Offset |
|---|---:|---:|---:|---|
| `right0` | 1158 | 52 | 5 | `33C` |
| `hbrake0` | 1152 | 51 | 11 | `33C` |
| `scoot0` | 1226 | 79 | 16 | `36C` |

Repeating this rebuild with the historical [emulator rounding control](race-validation.md#arithmetic-control)
removed every discrepancy. All 3,342 words matched across the three
bikes and both fills. The sweep checks native conversion under the
standard PS2 model. Keep these two checks separate.
