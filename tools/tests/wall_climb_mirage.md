# Wallclimb on stock Mirage

This Windows lab uses SteamCMD app 740, the supplied `labkit` folder, Python 3.10+ and an x86 Visual Studio developer shell. The setup script copies MetaMod, SourceMod and the bot plugin. The BSP and navigation mesh come from the CS:GO server depot. No custom map is installed.

From the repository root, put SteamCMD in `build\mirage-lab\steamcmd` and run the following in Developer PowerShell.

```powershell
.\tools\tests\setup_mirage_lab.ps1
cl /nologo /std:c++20 /EHsc /O2 /Fo:build\mirage-lab\wall_climb_mirage.obj /Fe:build\mirage-lab\wall_climb_mirage.exe tools\tests\wall_climb_mirage.cpp
python -u tools/tests/wall_climb_mirage.py --dense
python -u tools/tests/wall_climb_mirage.py --dense --finder
python -u tools/tests/wall_climb_mirage.py --stops
python -u tools/tests/wall_climb_mirage.py --free
```

Use `-Update` on setup to validate the SteamCMD installation. The setup creates hard links to three SteamCMD runtime DLLs next to srcds.exe for Windows launcher compatibility. Recompile the adapter after changing the movement headers. Keep port 27039 free and leave `SWEET_LAB_SERVER` unset for the default installation. The test starts a loopback server and shuts it down on exit. The kit leaves job files in `build/mirage-lab/server/csgo/addons/sourcemod/data/sweet_lab`.

The runner checks the loaded map and reports its SHA256. These tests use 12 bots at 64 ticks/s with gravity 800 and air acceleration 12. The bot plugin applies the command sequence and returns each tick's position, velocity, stance and ground state.

| Site | Reference origin |
|---|---|
| A | 1456.03, -2034.31, -191.68 |
| A- | -1456.03, -2034.31, -191.68 |
| B | -181.86, -539.75, -166.95 |
| C | -910.97, -244.58, -103.91 |
| D | 620.25, -1719.00, -194.26 |

Use `--sites B` to focus on the angled wall. A- is a separate control from the recorded climbs. Site B uses the logged brush plane at full precision because the trace plugin rounds normals to six decimal places.

- The default test calls the production Advanced search. Each requested prediction replays the command prefix on a bot. A selected move gets a fresh replay through landing and jump. The default budget is 12 probes. Use `--budget 64` for the larger search.
- `--finder` exercises the sparse airborne schedule, press calculation and contact validation from the finder. It runs each candidate independently, including alternatives that would stop after the first success in the client.
- `--dense` samples up to 32 units along the wall in both directions and 36 units above and below the origin. `--neutral` tests a neutral launch in place of the small outward press.
- `--stops` tries a rising contact followed by crouch and jump. A vertical stop can also be a wall pin. The count alone cannot identify a ceiling impact.
- `--free` tests six WASD directions from rest in both stances. The adapter rejects any search probe that replaces the keys with a wall press. The server reports actual sideways and outward movement.

The report counts successful **trials**. Several approaches can reach the same point. A jump requires ground contact, then an airborne walking state with increasing height and vertical speed above 100. A hull trace one unit off the wall filters ordinary floors. The runner skips solid starts. A miss means the sampled sequence failed.

The server supplies movement physics. The adapter supplies the selected wall, starting states and launch command. Client input hooks, saved database alignment, the full rectangular sweep, network correction and continuous chains of climbs still require in-game testing.

## Local results

Tested with SteamCMD build 12426148, version 1.38.8.1. The server and local client Mirage files had SHA256 `1b5ba30d9757cbab1b9f49a04dac7dd59d995f27959bea28c64854ac8ad07aac`.

| Site | Advanced selections / airborne trials | Successful jumps from those selections | Finder jumps | Jumps after stopped rise in separate sweep |
|---|---:|---:|---:|---:|
| A- | 57 / 3330 | 53 | 8 | 8 |
| B | 80 / 2700 | 80 | 13 | 2 |
| C | 0 / 3330 | 0 | 0 | 0 |
| D | 0 / 3330 | 0 | 0 | 0 |

Site A returned solid contents and no wall trace. At B, replaying the same 80 selected landings with neutral takeoff produced 56 jumps. A one-unit outward wish produced 80. The four failed replays at A- and the empty results at C and D remain open. The stopped-rise sweep includes stationary pins and doesn't prove a ceiling bounce. One of the eight finder jumps at A- followed a stopped rise at `(-1456.001464, -2042.310058, -163.875305)`.

Free Mode preserved the input pair in all 228 trials. All 152 sideways requests and 114 outward requests moved in the requested direction. Diagonal requests count toward both totals.
