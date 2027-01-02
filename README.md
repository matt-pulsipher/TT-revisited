<img src="packaging/icon.png" align="right" width="96" alt="">

# TT Revisited

[**Downloads**](https://github.com/matt-pulsipher/TT-revisited/releases) ·
[Supported discs](#discs) · [Player guide](docs/GAME.md) · [Publish your mod](docs/MODDING.md#publish-your-mod) · [Online battle](docs/ONLINE.md) ·
[How it works](#how-it-works) · [Build from source](#building) · [Discord announcements](https://discord.gg/BaxPA5DRA7)

**Project and support** · This is the official TT Revisited repository, maintained by
[Matthew Pulsipher](https://github.com/matt-pulsipher) with help from contributors.
Revisited is free. I don’t accept donations. Fundraisers for third-party builds are independent of Revisited.

I maintain this project in my spare time. Reports help me decide what to work on.
I may fix a problem without replying, and I can’t promise a response or a timeline.
I don’t provide individual technical support. Please search [existing issues](https://github.com/matt-pulsipher/TT-revisited/issues?q=is%3Aissue) before filing.

- [Report a bug](https://github.com/matt-pulsipher/TT-revisited/issues/new?template=bug_report.yml) in an official build. Attach `ttr.log` from
  **Settings → Disc & saves → Data folder**. After restarting, include `ttr.prev.log` for the previous session.
  If your build offers **Export diagnostics**, you can attach the reviewed ZIP instead.
- [Propose a change](https://github.com/matt-pulsipher/TT-revisited/issues/new?template=feature_request.yml) for one specific problem. Explain who it affects
  and what you’ve tried. A proposal doesn’t commit the project to implementing it.
- [Community server feedback](https://github.com/matt-pulsipher/TT-revisited/issues/new?template=community_server.yml) is for setup, configuration and gaps in the
  [server guide](https://github.com/matt-pulsipher/TT-revisited/blob/master/docs/ONLINE.md). Send player reports and membership requests to the server operator.

[Pull requests](https://github.com/matt-pulsipher/TT-revisited/pulls) are welcome. Thanks to everyone who has tested the game,
reported bugs or contributed fixes. You can follow [releases](https://github.com/matt-pulsipher/TT-revisited/releases) for updates.

**Mods on GameBanana** · [TT Revisited](https://gamebanana.com/games/26838) ·
[GT3 Revisited](https://gamebanana.com/games/26834) · [GT4 Revisited](https://gamebanana.com/games/26837)

**Made a mod?** [Package it for TT Revisited](docs/MODDING.md#publish-your-mod) and
[upload it to GameBanana](https://gamebanana.com/mods/add?gameid=26838) so players can find it in **Browse Mods**.

TT Revisited is an open-source, native reimplementation of *Tourist Trophy*.
Pick a bike for a quick race, work through License School or race online with up to five other riders.

**You'll need an ISO or CHD of your own [supported disc](#discs).** TT Revisited reads the bikes,
circuits, menus, movies and sound directly from your image. No disc assets are included.
You don't need an emulator or a PS2 BIOS.

## Getting started

1. [Choose a package for your device](https://github.com/matt-pulsipher/TT-revisited/releases)
   and open **TT Revisited**.
2. Select your ISO or CHD. Extract the disc image first if it's in a ZIP. Create a rider
   and set your height. The European disc asks for a language on first launch.
3. For a first lap, press **Select** or tap **TTR menu** on the title screen, then choose
   **Quick race**. Pick a bike and circuit, set your laps and opponents, and choose **Ride**.
   For a career, go to **Tourist Trophy Mode → License School → Novice**.

**Have a PS2 save?** Open the matching disc release and choose **Riders → Import rider or PS2 card**.
TT creates a new rider and leaves your original card image untouched.
The [save editor](docs/SAVE_EDITOR.md#edit-a-ps2-memory-card) can also export an edited copy.

<details>
<summary>Which package do I need?</summary>

Check the [release page](https://github.com/matt-pulsipher/TT-revisited/releases) for available files.
The Mac package may arrive separately.

| Platform | Package | First launch |
| --- | --- | --- |
| Windows x64 | `ttr-windows-x64.zip` | Extract and run `ttr.exe`. |
| macOS 12+ on Apple Silicon | `ttr-macos-arm64.zip` | Extract and open `TT Revisited.app`. The app is ad hoc signed and has no notarization. |
| Linux x86-64 | `ttr-linux-x86_64.AppImage` or `ttr-linux-x86_64.tar.gz` | Make the AppImage executable or extract the archive and run `bin/ttr`. |
| Android phone or tablet | `ttr-android.apk` | Open the APK on your device to install it. |
| Meta Quest | `ttr-quest.apk` | Sideload the headset build in developer mode. |
| Windows PC VR | `ttr-windows-x64-vr.zip` | Start your OpenXR runtime and run `ttr.exe`. |
| Linux ARM64 with OpenXR | `ttr-linux-arm64-vr.AppImage` or `ttr-linux-arm64-vr.tar.gz` | Make the AppImage executable or extract the archive and run `bin/ttr`. |
| iPhone and iPad | [Build with Xcode](docs/BUILDING.md#ios) | Sign the app with your Apple development team on a Mac. |

</details>

## What Revisited adds

- **[Built-in GameBanana browser](docs/GAME.md#gamebanana-mods)** — Find, install and update mods in TT.
- **[RetroAchievements](docs/GAME.md#retroachievements)** — Earn Casual Mode achievements on the US and European discs.
- **[Offline events](docs/GAME.md#offline-events)** — Ride a custom sprint or a six-bike championship
  with its own grid, opponents and points table.
- **[Race display mods](docs/GAME.md#race-display-mods)** — Add lap timing, a radar or a shift gauge.
  Offline camera mods can follow riders in replays or adjust your view as you ride.
- **[Bike database](docs/GAME.md#revisited-menu)** — Browse by maker, inspect a bike, choose a paint
  finish and take that combination straight into a race.
- **[Controls](docs/GAME.md#controls)** — Choose a riding mode and set up steering, braking,
  rider weight shifts and camera views.
- **[Online battle](docs/ONLINE.md)** — Race with two to six riders over LAN, by direct address
  or with a session code. Add CPU riders, tune bikes and [download a mod course](docs/ONLINE.md#racing-on-a-mod-course)
  from the host. [Discord invitations](docs/ONLINE.md#discord-rich-presence) are optional.
- **[Saves](docs/GAME.md#progress-and-recordings)** — Keep multiple riders, edit a practice copy or
  [suspend an offline race](docs/GAME.md#suspending-a-race) and resume it later.
- **[Replays](docs/GAME.md#native-replays-and-ghosts)** — Watch a ride in Replay Theater, race a ghost,
  record video or [compare frame times](docs/GAME.md#replay-benchmarks) on the same lap.

[Release notes](RELEASE.md) · [Graphics benchmark](docs/GAME.md#performance-benchmark)

## Discs

| Release | Disc ID | Video | Menu languages | Bikes | Challenges | Series |
| --- | --- | --- | --- | ---: | ---: | ---: |
| US 1.00 | `SCUS-97502` | NTSC | English | 132 | 92 | 23 |
| Europe 1.00 | `SCES-53372` | PAL | English, French, German, Spanish, Italian | 135 | 93 | 23 |
| Japan 1.02 | `SCPS-15105` | NTSC | Japanese | 125 | 86 | 22 |

All three releases have 40 License School tests. The counts above follow the playable menus.

**Online riders need the same disc release.** European players can choose different languages.
Everyone in a 0.2 lobby needs TT 0.2.x. For LAN or direct joins, use the same full version.

## How it works

TT Revisited shares a C++ engine with [GT4 Revisited](https://github.com/matt-pulsipher/GT4-revisited)
and [GT3 Revisited](https://github.com/matt-pulsipher/GT3-revisited). It uses the shared road and
rendering systems alongside TT's own [motorcycle physics](docs/specs/physics.md), rider movement
and race rules. The simulation advances 60 times a second on all three disc releases.

We compare individual calculations against the original program and check complete rides
against recordings. The [research guide](docs/RESEARCH.md) explains how to reproduce the
measurements and [what the tests establish](docs/GAME.md#what-the-checks-establish).

## Building

Use a Git clone or the `ttr-source.tar.gz` release asset, which includes both engines.
You'll need Git, CMake 3.21+ and a C++20 compiler. On macOS or Linux, run these commands
from the project root. The setup script initializes the pinned engines in a clone.

```sh
./tools/configure.sh
cmake --build build --target ttr -j 8
build/ttr
```

[Platform build instructions](docs/BUILDING.md) · [Android and Quest](android/README.md) ·
[Running tests](docs/TESTING.md)

## Contributing

For a fix, include your build version, device, disc ID, steps to reproduce the problem and
how you tested the change in your pull request. For riding differences, include the bike, circuit
and event. You can find the build revisions with `ttr --version`.

Keep original game code, disc images, extracted assets, memory dumps and save files out of
issues and pull requests.

## License

[MIT License](LICENSE) · [GT4 third-party notices](https://github.com/matt-pulsipher/GT4-revisited/blob/master/THIRD-PARTY-NOTICES.md) ·
[GT3 third-party notices](https://github.com/matt-pulsipher/GT3-revisited/blob/master/THIRD-PARTY-NOTICES.md)
