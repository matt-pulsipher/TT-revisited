# TT Revisited 0.2.0

Use TT’s built-in [GameBanana](https://gamebanana.com/games/26838) browser to preview, install and update mods. Earn RetroAchievements in Casual Mode on US and European discs. You can also ride custom championships and add live timing to your races.

License School finish scenes are back. The European disc remembers your language. Everyone in an online lobby needs TT 0.2.x.

## Built-in GameBanana mod browser

- Open [Settings → Mods → Browse Mods](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#gamebanana-mods) to browse the TT catalog. Filter by category, search by title or author and preview screenshots. **Download & review** shows what will be installed. Use **Check for updates** to review new versions (#29).
- Open [Mod settings](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#installed-mod-settings) from an installed mod or press **L2** (**Z** on a keyboard). Adjust priority, options and shader controls, reset individual values or restore defaults. Compatible single-mod updates keep your choices. Local ZIPs, copied folders and RecompLauncher installs work offline too.

## RetroAchievements in Casual Mode

Sign in from **RetroAchievements** on the home menu or **Settings → Disc & saves → RetroAchievements → Casual Mode**. Wait for the unlocked count before starting a challenge. Filter by **All**, **Locked** or **Unlocked** and check progress on the same page (#30).

[Casual Mode](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#retroachievements) supports US 1.00 and Europe 1.00. The Japanese disc remains playable without achievements. Unlocks come from live play. Loading a save, watching a demonstration or playing a replay cannot award previous wins. Hardcore and leaderboard submissions are disabled.

## License School, menus and results

- Failed tests now use the disc's animated results window. Lessons with a stopping area show the regional staff and finish camera. The display bike parks for the scene while your recorded ride keeps its original path (#12).
- Races and tests with rolling starts play the start signal when you take control. Retrying plays it once for the new attempt.
- The touch menu pad works on the original game pages and returns as soon as you can control the results screen. Each finisher's row now shows the correct bike.
- Choose a language once on the European disc. Subsequent launches skip the prompt. You can still switch languages in Options (#20).

## Custom races and championships

- Install a TT event pack in **Settings → Mods**, then open [Event creator → Event](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#offline-events) and select **Ride**. Choose **Custom** to return to the normal editor. Your regular Tourist Trophy Mode career, Quick races and online rides keep their own rules (#23).
- Event authors can list or draw up to five opponents, choose bikes and paints, set the starting place and create lap or timed races. Adjust tire wear, ballast, time penalties and individual computer riders' corner speed, braking and use of the road.
- Keep your bike and opponents across rounds with **Next round**. The standings set the next grid, with the last finishing order breaking ties. Authors can supply a points table or use TT's 10, 6, 4, 3, 2, 1.
- Complete a championship in one Event creator session. Leaving clears its standings. Standalone rides can be suspended. A replay shows one round without affecting points. The [event guide](https://github.com/matt-pulsipher/GT3-revisited/blob/4826f36a8026f345b2fd946c49d22677f57f292f/docs/EVENT_RULES.md#tourist-trophy) links to the *Tsukuba Sprint* and two-round *Club Trophy* examples.

## Race displays, cameras, sound and online play

- Enable [display mods](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#race-display-mods) for shift lights, lap deltas, radar or running order. **Engine Curve Peaks** labels power and torque peaks on bike spec sheets with published figures. Approve each script in **Mod settings** and choose **Save changes**. Installing a pack leaves scripts off.
- Offline, let **Race Director** follow riders in replays, widen the riding view with speed, adjust replay framing or export the last race result. Take over with the normal camera controls. Camera mods can resume after you scrub through a replay (#26).
- **Settings → Mods → Sound bank editor** lets you build and preview engine and exhaust sound banks from recordings.
- In [Online battle](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/ONLINE.md#set-up-the-race), the host chooses **Race display mods** before guests ready up. **Off** is the default. **Player only** allows instruments and lap timing. **Full** adds opponent data for radar and standings. Riders still need to install and approve their own scripts.
- [Downloading a mod course](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/ONLINE.md#racing-on-a-mod-course) now keeps the host's menu details and artwork. Custom descriptions, maps and logos no longer prevent riders from joining.
- **Joining friends** requires the same disc release. Session codes work across 0.2.x patch releases. For LAN or direct joins, use the same full version. Riders on 0.1.x need to update before joining a 0.2 room.

## Performance

- Drawing riders takes less CPU time. The game reads the bike catalog once, reuses converted models and keeps the course and bikes when you return to the same ride setup (#15, #16, #21).
- The launcher and online garage load only the active rider. When a guest corrects a prediction online, TT only recalculates the bikes whose movements changed (#17, #22).
- Course downloads adapt to the connection. On steady connections the race countdown can start sooner.

## Before you ride

**Upgrading from 0.1.1?** Keep your existing data folder. Rider saves and native replays carry over. To [resume a suspended race](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md#suspending-a-race), use the same disc release and gameplay mods.

Bring your own *Tourist Trophy* ISO or CHD. US 1.00, Europe 1.00 and Japan 1.02 are supported. No game data or BIOS is included.

The macOS download is for Apple Silicon. It is ad hoc signed and has not been notarized.

[Player guide](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/GAME.md) · [Online battle](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/ONLINE.md) · [Save editor](https://github.com/matt-pulsipher/TT-revisited/blob/v0.2.0/docs/SAVE_EDITOR.md) · [All changes since 0.1.1](https://github.com/matt-pulsipher/TT-revisited/compare/v0.1.1...v0.2.0)
