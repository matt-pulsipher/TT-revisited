# GT4 Online Public Test US → Tourist Trophy US

[Implementation by subsystem](../ENGINE_COVERAGE.md) is the starting point for
development. This appendix counts every recovered function in both programs,
including the parts with no proposed counterpart. It uses the existing Online
pair list. No intermediate game or separate version of GT4 enters the calculation.

## What the numbers cover

- The matcher proposes **27,044** unique pairs. That's 4,543,044 of
  4,632,216 bytes inside recovered TT functions. It leaves **912** TT
  starts (89,172 bytes) and **5,447** Online starts (1,026,388 bytes)
  without partners. The address ranges between functions are outside the
  denominator. A missing partner can also mean reordering, folding, a bad
  boundary or an ambiguous match.
- **6,089 exact** pairs agree byte for byte. Another **11,378 relocated**
  pairs change only the operands of J or JAL to the corresponding mapped
  targets. All delay slots must agree. Together they cover 2,176,396 bytes.
  The other **9,577 changed** pairs include altered offsets, references to
  different data and false matches as well as real changes in behavior.
- **Exposed** is a subset of exact plus relocated. Starting at those bodies,
  4,946 reach a changed body or an unmatched edge in one direct step.
  Another 3,128 do so in two to nine steps. The fixed point handles cycles.
  The remaining 9,393 are called **closed** here. This says nothing about
  indirect dispatch, branches across recovered ranges, external inputs,
  global state or data accessed via a common offset. It says even less
  about the correctness of a native port.
- Example — Online `26CF58` / TT `33C1C8` (`RaceBase` slot 75) is a
  544-byte relocated match. It dispatches Online `2106E0` / TT `2F2140`,
  where the conductor code changes. Treating the caller as evidence for
  race-loop parity would miss the actual work.

The region names below identify where the linker put groups of routines.
They serve as search hints. A driver, menu or race may use several regions.
A start belongs to the interval from its row to the next row on **its own**
side. The two programs have different link orders. Rows are disjoint within
a program. Exposed overlaps the two strict columns.

### TT ranges

| Start | Region | Starts | Exact | Relocated | Changed | Unpaired | Exposed |
|---|---|---:|---:|---:|---:|---:|---:|
| 100000 | Application, loading and sequences | 478 | 59 | 162 | 221 | 36 | 102 |
| 1151C0 | Quick menu, model, game and garage bindings | 1,117 | 77 | 567 | 445 | 28 | 546 |
| 151BC0 | Card, options, records and rider bindings | 572 | 18 | 331 | 208 | 15 | 327 |
| 171DB8 | System, vehicle, photo and race bindings | 905 | 132 | 389 | 355 | 29 | 366 |
| 197D80 | Card devices and file types | 349 | 87 | 113 | 149 | 0 | 94 |
| 1A4E30 | Photo, studio and model units | 272 | 55 | 155 | 61 | 1 | 101 |
| 1B16C0 | Menu runtime and widgets | 5,503 | 699 | 2,498 | 2,118 | 188 | 2,141 |
| 290430 | Adhoc virtual machine | 1,674 | 199 | 837 | 634 | 4 | 784 |
| 2C5FF0 | Race photo, PS2 scene and recording | 414 | 78 | 182 | 152 | 2 | 132 |
| 2E0838 | Rigid bodies and collisions | 78 | 17 | 25 | 36 | 0 | 12 |
| 2E4C20 | Dynamics and conductor | 843 | 257 | 271 | 267 | 48 | 158 |
| 3172B0 | Cameras and related controls | 546 | 249 | 220 | 77 | 0 | 104 |
| 330000 | Race control, scene, course and sound | 833 | 290 | 314 | 213 | 16 | 191 |
| 34F6E8 | Race display and instruments | 547 | 198 | 143 | 206 | 0 | 92 |
| 3690B0 | Entries, modes, replay and results | 907 | 196 | 408 | 288 | 15 | 227 |
| 389420 | Race overlays, effects and models | 357 | 93 | 150 | 111 | 3 | 103 |
| 3A1CF8 | Mode conductors and judging | 263 | 84 | 125 | 54 | 0 | 75 |
| 3AAD98 | Shot, ground and rider routines | 720 | 601 | 96 | 23 | 0 | 36 |
| 3C7AF8 | Concourse, skin and rider solvers | 535 | 123 | 302 | 69 | 41 | 152 |
| 3EAD28 | Race input, slideshow and graphics | 334 | 98 | 149 | 83 | 4 | 79 |
| 3F61A8 | Records, profile, controls and options | 835 | 300 | 270 | 249 | 16 | 131 |
| 40AD60 | Database and vehicle models | 1,163 | 370 | 414 | 361 | 18 | 220 |
| 42C4D8 | Audio banks and adjacent libraries | 148 | 17 | 60 | 69 | 2 | 51 |
| 430000 | Drivers and racing lines | 311 | 60 | 171 | 78 | 2 | 111 |
| 43FFB8 | Movies, pictures, fonts and drawing | 1,244 | 384 | 617 | 235 | 8 | 273 |
| 47A0D8 | File devices and storage | 714 | 159 | 278 | 254 | 23 | 169 |
| 4A0000 | Utilities, devices, libraries and SDK | 2,648 | 587 | 889 | 1,104 | 68 | 573 |
| 50E8D8 | Type information and compiler helpers | 3,646 | 602 | 1,242 | 1,457 | 345 | 724 |
|  | Total | 27,956 | 6,089 | 11,378 | 9,577 | 912 | 8,074 |

### Online ranges

| Start | Region | Starts | Exact | Relocated | Changed | Unpaired | Exposed |
|---|---|---:|---:|---:|---:|---:|---:|
| 100000 | Application and menu bindings | 2,151 | 136 | 1,006 | 904 | 105 | 953 |
| 1766B0 | Statistics and network files | 164 | 0 | 0 | 0 | 164 | 0 |
| 17C478 | Models, photo and data bindings | 848 | 125 | 382 | 308 | 33 | 358 |
| 19FAA0 | EyeToy, GT Shirt and network file backends | 190 | 0 | 0 | 1 | 189 | 0 |
| 1A58A8 | Storage and card devices | 425 | 100 | 144 | 180 | 1 | 119 |
| 1B6710 | Split battle, display and scene | 1,327 | 340 | 508 | 459 | 20 | 357 |
| 1FE7F0 | LAN and network races | 188 | 9 | 10 | 27 | 142 | 6 |
| 2048B0 | Dynamics, cameras and road | 1,759 | 763 | 576 | 381 | 39 | 299 |
| 26AB68 | Race, results and graphics | 2,966 | 1,132 | 1,107 | 653 | 74 | 626 |
| 2D9A90 | Drivers, sound, studio, data and controls | 2,417 | 760 | 897 | 741 | 19 | 484 |
| 320000 | Riders, images and related devices | 1,377 | 244 | 741 | 305 | 87 | 463 |
| 35DCA0 | Menu runtime and widgets | 612 | 70 | 281 | 236 | 25 | 263 |
| 37D5F8 | DNAS, HTTP, configuration and network | 558 | 19 | 11 | 4 | 524 | 4 |
| 39C818 | More widgets, storage and file devices | 5,160 | 695 | 2,303 | 1,888 | 274 | 1,903 |
| 46DA50 | PDIRTIME and adjacent libraries | 2,243 | 0 | 4 | 7 | 2,232 | 4 |
| 4DB518 | Adhoc virtual machine | 1,679 | 201 | 825 | 642 | 11 | 774 |
| 50F6B8 | Platform, network, graphics and SDK | 4,607 | 927 | 1,341 | 1,385 | 954 | 737 |
| 5EE3E0 | Type information and compiler helpers | 3,820 | 568 | 1,242 | 1,456 | 554 | 724 |
|  | Total | 32,491 | 6,089 | 11,378 | 9,577 | 5,447 | 8,074 |

## Virtual dispatch

The two type indexes share 837 names. Of those, 772 have the same immediate
base names and table lengths. Another 59 differ in table counts or lengths,
and six have changed bases alone. There are 28 TT-only and 88 Online-only
names. A switch from `PDIEXT::GameObjectPS2` to `GranTurismo4::GameObjectPS2`
changes the base of `RaceBase` even though both tables have 105 positions.
By contrast, `mComponent` goes from 120+5 to 118+5. Do not transfer a slot
by index past an insertion or deletion.

Across the 772 same-shape classes, the 19,292 method positions include
8,358 closed, 2,995 exposed, 7,445 changed and 494 unresolved. Position zero
in each table holds the type. The counts below exclude it. Inherited code
occurs in multiple tables, so these are **positions**, not unique functions.
An unresolved position lacks a matching pair at that index.

| Same shape in both games | Closed | Exposed | Changed | Unresolved |
|---|---:|---:|---:|---:|
| DynamicsConductor | 36 | 6 | 13 | 0 |
| DynamicsConductorBattle2P | 32 | 12 | 11 | 0 |
| DynamicsConductorTTChallenge | 29 | 14 | 12 | 0 |
| DynamicsConductorLicense | 31 | 10 | 14 | 0 |
| RaceBattleT<2> | 95 | 36 | 28 | 0 |
| RaceChallenge | 95 | 36 | 29 | 0 |
| RaceLicense | 89 | 40 | 36 | 0 |
| ResultChallenge | 9 | 8 | 7 | 0 |
| ResultLicense | 9 | 7 | 8 | 0 |
| mCarModel | 24 | 26 | 36 | 0 |

## Script callbacks supply an independent check

[The registration reader](../../tools/adhoc_bindings.py) examines the direct
call sites for the six used literal-name overloads in the group beginning
at Online `4F0470` and TT `2A5388`. It follows argument loads through the
delay slot and checks the number found against aligned calls in the full
text. A key is **scope, name and registration form**. Project and menu
globals, array and object have explicit scope labels. Other names come
from the initializer or its single parent. There are 143 scopes in TT and
152 in Online. Pre-interned symbol hooks, indirect calls, project-defined
methods and dynamically created properties are outside this count.

Online makes 2,147 registrations for 2,145 distinct keys. TT makes 1,841
for 1,839. Both set `MPlayList.shuffle` twice with the same targets and
register `MMusic.play` twice with different targets. The raw report keeps
the two occurrences in order, without assuming which one wins. Of the
**1,837 shared keys**, eight bind data, 14 have closed callbacks, 1,218
are exposed, 424 have changed code and 173 have an unresolved callback.
For multiple targets the first applicable category is unresolved, changed,
exposed, then closed. Repeated keys have the same category in both occurrences.

- **308 Online-only keys** include 203 for `MNetwork` alone. Among the
  losses on surviving objects are `MGame.online_mycar`, the two UDP port
  options and UPnP, the two course enumeration methods, `MCarFace.model_rotate`,
  `MRootWindow.DefaultFreeCursorMode` and the global screen dimensions.
- **Two TT-only keys** in these families. `MSystem.IsManagerMode` at
  `1737D8` constructs integer zero. Both sides of `MRenderContext.follow_mode`
  point at `1E0B80`, an immediate return. Neither name occurs in the 111
  parsed version 5/7 TT scripts. This does not exclude indirect use.
- Pairing both sides by the **same key and callback position** gives 2,047
  distinct address pairs. 1,799 agree with the matcher. **239 more** have
  recovered starts free on both sides (23,104 TT bytes). Seven are exact,
  seven relocate and 225 have other differences under the original map.
  Eight roles conflict with four proposed matches. `SetDebugLevel` falls
  inside a recovered range rather than at a start. Keep the independent
  evidence separate from the original pairing and dependency counts.

| Role with a conflicting match | Online | TT by role | TT proposed by matcher |
|---|---|---|---|
| MCarGarage.getDate | 131290 | 12F888 | 12F7F0, getCurrentWeight |
| MCarGarage.rideHistory | 131450 | 12FA48 | 12F920, getGarageIndex |
| MGame.labo_folder, first target | 14BCF0 | 14A4A8 | 14A5B0, labo_list_index |
| MGame.labo_folder, second target | 14BD90 | 14A548 | 14A650, labo_list_index |

Reading the fields behind those conflicting pairs resolves all four
identities. For `MCarGarage` the TT object grew by eight bytes
before these values. Weight, date, garage index and ride rank are
`+17C/184/188/190`. Online reads `+174/17C/180/188`. A matcher
looking for identical offsets can therefore pair two different
members. The [garage history](awards.md#ride-history-and-garage-order)
check loads two paints of one model and reads these fields from
the native script objects.

For `MGame`, TT moves the folder and list index **back** one word.
`14A4A8 / 14A548` read and write status `+28C0`. `14A5B0 / 14A650`
use `+28C4`. Online uses `+28C4` and `+28C8` respectively.
`saveCurrentFolder` in the US Photo Lab script stores the current
folder and the focused index separately. `setPreviousFolder` consumes
only the first. `requestAutoSetPreviousListIndex` consumes only the
second. GT4R's separate runtime cells already support both. These
role checks leave the original matcher counts above reproducible.

These counts describe callback code in the two PS2 programs. Many
wrappers reach the same changed VM helpers. An exposed result alone does
not tell us that a player-facing rule changed. Conversely, identical code
may read a different record layout. Check the record writer, script caller
and downstream consumer before implementing a rule.

### Which shared menu calls affect TT

The US build answers `current` for `MSystem.GetVersionBranch`
(`171F70`, Online `16F0F0` answers `beta`), 124 for `GetBuildNumber`
(`172940`) and zero for `IsManagerMode` (`1737D8`).
Three of the eight direct branch reads are in the Arcade and Options
projects. These test for exhibition builds. The other five are in
alternate configuration files. The [Bike Details](awards.md#bike-details)
reader needs a different value, `TT_US`, from `GetContainmentVersion`.
The two strings must stay independent.

The [text widget adapter](../../tools/menu.patch) follows Online
when a script copies a template onto a new page. TT `1F2D88` and
Online `3BA140` call the key lookup again (`1F2580` and `3B9938`).
TT `2104E8` uses the face's explicit page if present, otherwise its
current owner. On a miss `1F26B8` applies the original key.
The [menu test](../../tests/test_menu.cpp) transfers the key `KW`
from `UnitRoot` to `CourseRoot`. It checks `kW` in the source,
`KW` in the destination, `kW` with an explicit source-page path
and a return to `KW` after clearing that path.

The US projects reference some methods only in alternate boot
configurations. The calls to `MSystem.SetLocale`,
`MGame.checkExistValidGameData` and `MRunViewer.setRaceDebugFlag`
come from `config-mtr3d`, `config-prologue` and `config-runviewer`
respectively. All five references to `MGame.loadStatusFromFile`
(Online `14BF08`, TT `14A6C0`) are in the alternate `dim`, `lemans`,
`mazda`, `nissan` and `vdim` configurations. None is evidence of a
missing step in `config-tt`.

## Reproduce locally

Use the flat loaded programs at `100000` from the
[revision table](../ENGINE_CHANGES.md#programs-and-method). The code CRCs
are `2F0B145A` (Online) and `ED1AF58F` (TT). Use early loaded images for
reliable data references. If the indexes and pair list already exist,
reuse them and run only the last command. The report verifies bounds,
one-to-one membership, sizes, summary counts and the strict body comparison
again. It keeps the original matching decisions. Keep the inputs and
generated indexes and TSVs outside the repository.

```sh
work=$(mktemp -d)
re=engine/gt3r/tools/re
python3 -I "$re/analyze.py" "$GT4_ONLINE_IMAGE" "$work/online" --text-end 0x65FBBC --no-disasm
python3 -I "$re/analyze.py" "$TT_IMAGE" "$work/tt" --text-end 0x57866C --no-disasm
python3 -I tools/compare_programs.py beta "$GT4_ONLINE_IMAGE" "$TT_IMAGE" --pairs > "$work/beta.map"
python3 -I tools/engine_map.py "$GT4_ONLINE_IMAGE" "$TT_IMAGE" \
  "$work/online/db.json" "$work/tt/db.json" "$work/beta.map" --out "$work/coverage"
```

| Local output | Rows | How to use it |
|---|---:|---|
| `functions.tsv` | 33,403 | Search either address, then check the body and shortest dependency distance. A blank distance can mean a closed pair or a missing partner. |
| `types.tsv` | 953 | Compare base and table shape before interpreting slot counts. |
| `slots.tsv` | 29,654 | Locate targets for each virtual position. Different shapes require manual alignment. |
| `bindings.tsv` | 2,149 | Start from a script method or property. Follow each callback at the listed call site. |
| `callbacks.tsv` | 2,047 | Check the independent role against both proposed partners. `#1.0` means first occurrence and first target. |

[Regression tests](../../tests/test_engine_map.py) exercise the graph,
registration delay slots, aliases, inconsistent maps and conflicting
callbacks without any original files.
