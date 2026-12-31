# Modding TT Revisited

## Publish your mod

Publish a **Mod** on GameBanana for TT Revisited and players can find it
in **Browse Mods**. Players who install it there can use **Check for updates**
to get new versions from the same submission. The browser excludes rated content.

### 1. Zip your mod folder

**Test your mod locally.** Place your mod folder inside `mods/`, enable it
in-game, and verify that everything works. If your mod is already working,
you're ready to package it.

Zip your mod folder, then open the ZIP to check that it contains one
top-level folder with `mod.ini` directly inside.
Include any assets and readme in that folder. Give each variant its own ZIP.

| Example ZIP | Paths inside the ZIP |
| --- | --- |
| Bike logo | `my_logos/mod.ini`<br>`my_logos/files/piece/bike_logo/<model>.img` |
| Course | `club_ring/mod.ini`<br>`club_ring/courses/club_ring.ini` |
| Shader | `my_effect/mod.ini`<br>`my_effect/shaders/effect.glsl` |

Replace `<model>` with the original bike logo filename without its extension.
See [ZIP limits and installer details](GAME.md#publishing-a-compatible-zip) before uploading.

### 2. Choose a category

[Submit a mod for TT Revisited](https://gamebanana.com/mods/add?gameid=26838) on GameBanana.
Choose the category that best describes what players get.

| Your mod | GameBanana category |
| --- | --- |
| Shaders | **Shaders** |
| Bike logos, courses and other non-shader mods | **Other/Misc** |

### 3. Publish and update

Add screenshots, credits, a version, tested discs and any requirements.
Describe each download so players can pick the right variant. Wait for
GameBanana to finish analyzing and scanning the ZIP before trying the in-game
download. Test each game separately if you publish for multiple titles.

For updates, add the new ZIP and release notes to the **same submission**.
Keep the ZIP filename and the folder inside it stable across releases.

[Bike logo format](GAME.md#bike-name-logos) · [Course recipes](ONLINE.md#racing-on-a-mod-course) · [Mod settings](GAME.md#installed-mod-settings)

See [GameBanana mods](GAME.md#gamebanana-mods) for in-game downloads and updates.
