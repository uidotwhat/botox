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
python -u tools/tests/wall_climb_mirage.py --passes --steer
python -u tools/tests/wall_climb_mirage.py --ticket --steer
python -u tools/tests/wall_climb_mirage.py --ground-profile
python -u tools/tests/wall_climb_mirage.py --runup 0 --budget 10 --steer
python -u tools/tests/wall_climb_mirage.py --runup 1 --budget 10 --steer --count 100
python -u tools/tests/wall_climb_mirage.py --runup 2 --budget 10 --steer --count 100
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

The report counts successful **trials**. Several approaches can reach the same point. A jump requires ground contact, then an airborne walking state with increasing height and vertical speed above 100. The lab rejects blocked hull traces or walkable support between 3.5 units below and 2 units above the feet at offsets of 1 and 3 units away from the face. The client uses a short foot hull at those offsets so overhead trim does not count as a floor.

The server supplies movement physics. The adapter supplies the selected plane and, for the aligned Ticket tests, the saved landing. Advanced asks the search for the launch command after the server replays the landing. The client still needs in-game testing for wall selection, database lookup, command order, network correction, the full rectangular sweep and continuous chains of climbs.

## December regression tests

The three site indices correspond to Ticket at `(-1456.03, -2039.48, -190.67)` and the two angled walls near `(-155.44, -539.00, -160.85)` and `(-550.22, -540.24, -204.44)`. The seam heights come from recorded landings. The reference origins locate each area.

- `--passes` samples 500 deterministic airborne starts per site. It varies the location along the wall by up to 8 units at Ticket or 28 units on the angled walls. Ticket is rising near Z −213.5 without a saved target. The two running passes descend near Z −175.5 at speeds of 250 to 280 units/s in both directions. Each running success must retain at least 99% of the requested along-wall speed at landing and takeoff. Use `--steps` to allow extra approach ticks.
- `--steer` holds forward into the face during search. The normal mode has neutral keys. The separate `--free` test exercises sideways and outward key input.
- `--ticket` gives the approach seven airborne ticks, starting within 0.35 units of the reported Y. It supplies the recorded landing at X −1456.001953125 and Y −2040.73877. Both normal and forward-held runs completed 500/500 during alignment testing. The live client needs the database enabled and a usable point on that face.
- `--ground-profile` measures 500 natural jump arcs per site. The bots came off the ground at up to 240 units/s along the angled walls. All 500 jumps at Ticket and the first angled wall reached the recorded height. At the second angled wall the highest apex was −202.87, below the −175.5 catch. Reaching that catch from the sampled ground requires more height.
- `--runup` starts with a ground tick, a jump with 40 units of inward input and a coast. The controller starts on the last part of the approach, after 32 coast ticks at Ticket or 8 ticks on the angled walls. It uses a fixed initial duck speed so repeated trials do not inherit another bot's crouch transition. The running speed check uses 240 units/s for this test.

The 500-start running tests used the same deterministic seeds before and after the change. The earlier search completed 66 jumps at the first angled wall and 94 at the second. The new search reached 221 and 296, including the speed check. Increasing the search to 64 probes produced the same totals. Larger changes to sideways speed and wider starting gaps did not close the gap to 500. The earlier 80/80 result below measured launches after selection.

The 100-start ground approaches completed 7 jumps at the first angled wall with at least 99% of the 240-unit takeoff speed. Ten additional jumps lost too much speed. The second wall had no successful ground approach. These short approaches test a fixed launch and coast. The player can move dozens of units along the face before reaching a catch height.

The local floor audit checked 312 stored positions with stock server hull traces. It flagged 49 scanner entries and 11 live entries. The saved Ticket landing passed. The client hides flagged entries on map load and only adds new live entries after confirmed landing and takeoff. The audit left the original file intact.

The final Ticket ground run with forward held and a 10-probe budget completed **500/500**. The first run completed 494. A stronger outward release alone reached 495. Rejecting early stops during alignment kept the hull moving toward the saved landing. The result covers the 0.7-unit starting strip and recorded target in the runup test. The untargeted rising sweep scored 0/500 at 12 probes and 32/500 at 64.

The dense finder sweep verified 13 jumps each at A- and B. Free Mode preserved all 108 key pairs retested at these two sites, with 72 sideways and 54 outward responses including diagonals.

## Mid and headbounce checks

```powershell
python -B -u tools/tests/wall_climb_mirage.py --head-jump
python -B -u tools/tests/wall_climb_mirage.py --angled
python -B -u tools/tests/wall_climb_mirage.py --repeat-grid
```

The headbounce test starts crouched with the top of the player hull .02 units below a candidate edge. It checks for a downward-facing collision during a rise and runs both jump timings on the game server. Each timing produced 2,322 stopped rises from 2,334 trials, including 36 at Y −244.18. Neither pressing jump immediately nor waiting one tick produced ground contact or a new jump. The same contacts were reused across timings. The Gecko footage around 0:29–0:33 shows the route, but the camera alone cannot establish the ground flag.

The saved running catch was at (−911.254028, −269.596161, −56.814636), roughly 25 units along the wall from the reported Y. Replaying a 250-unit/s approach, a landing and a jump succeeded there. The catch is sensitive to the path. With diagonal input and 12 probes, a sweep varying lateral position by ±16 and height by ±.85 completed 1/500. Restricting the two offsets to ±.02 and ±.012 respectively completed 463/500. The latter is a precision test around a known foothold.

At (−493.11, −541.42, −205.36), diagonal Free Mode passes near Z −175 improved from 146/500 to 296/500. The replay starts airborne at 236–266 units/s along the wall, with a 420-unit inward and 160-unit sideways wish. It counts only landings and jumps retaining at least 99% of the starting speed along the wall. Neither wide test establishes first-try reliability.

The extra Mid grid replays the reported rectangle with 12,288 standing approaches in each run. Both runs yielded 57 successful jumps at the same 30 distinct landing coordinates. Some bot starts differed in airborne eligibility. The comparison checks the final landing sets. It omits client frame scheduling, database deduplication and the original vertical scan.

A line trace six units above each candidate rejects caps and unrelated faces for display and learning. Checking the saved Mid section rejected all nine cap entries and kept all 16 lower entries. The dense finder replay kept 13 trials at A- and four at B after excluding nine B cap contacts. The coarse sweep at C still missed the recorded precise approach. No local points were erased.

## Free Mode crossings, Mid alignment and Ticket scans

```powershell
python -B -u tools/tests/wall_climb_mirage.py --crossings
python -B -u tools/tests/wall_climb_mirage.py --angled --budget 24
python -B -u tools/tests/wall_climb_mirage.py --mid-approach --budget 10
python -B -u tools/tests/wall_climb_mirage.py --ticket-2058 --budget 10 --steer
python -B -u tools/tests/wall_climb_mirage.py --ticket-scan
```

The two angled walls share a catch near Z −175. The reported Z coordinates locate the areas. These tests start in the air with one command before the attempted catch. The server must register a landing and then an upward jump. Both must retain at least 99% of the starting velocity along the wall in the original direction.

| Center X | Tight crossings at 250–280 units/s | Wide passes at 236–266 units/s |
|---|---:|---:|
| −493.11 | 500/500 | 297/500 |
| −109.29 | 0/500 | 240/500 |
| −111.11 | 500/500 | untested |

The tight test varies the crossing position along the wall by ±0.2 units, height by ±0.85 and wall clearance from .002 to .032 units. Both travel directions use diagonal Free Mode input. The wider test varies position by ±16 with a .0308–.032 clearance. These use 12 and 24 probes respectively. The −111.11 crossing is a separate test centered 1.82 units toward decreasing X from −109.29. The controller does not move the start or redirect the player across this gap. At 280 units/s a 1% trim for one 64 Hz tick changes travel by only .044 units.

For automatic alignment, enable Advanced, Free Mode and the wallclimb database. Approach Mid from above, moving toward decreasing Y while holding forward into the wall. The controller uses a saved point when available. On stock de_mirage it can also guide toward (−911.254, −269.596, −56.815) if lookup fails. It still checks for a predicted landing. The hint does not create a marker. Deliberate strafe or outward input takes priority over alignment.

The Mid test used an empty test database, starting near Y −244.18 ±1.5 with 119–129 units/s along the wall. It varied initial clearance and velocity while controlling the vertical arrival within .01 units. All 500 runs landed and jumped. This checks an approach from above. It does not establish a jump from Z −103.91, the ground or the nearby headbounce.

At Ticket near Y −2058.09 the adapter supplied a lower target at (−1456.003051, −2058). Of 500 starts, seven bots were pinned before the first controlled command. All 493 remaining approaches landed and jumped. This exercises a single foothold.

The Ticket scanner test replays the extra standing hull samples for two recorded rectangles. It tries four small offsets at each height and retries a failed takeoff with a stronger release. The first rectangle had 26,344 initial trials and 126 accepted landings. The second had 21,756 and 123. Both found heights near −213, −164 and −113 at Y −2058 on the first scan. Repeating the first rectangle added zero coordinates and lost zero. The test compares server landing sets before client database merging. It cannot certify complete coverage on other walls. The extra probes can increase scan time.

## Earlier baseline

Tested with SteamCMD build 12426148, version 1.38.8.1. The server and local client Mirage files had SHA256 `1b5ba30d9757cbab1b9f49a04dac7dd59d995f27959bea28c64854ac8ad07aac`.

| Site | Advanced selections / airborne trials | Successful jumps from those selections | Finder jumps | Jumps after stopped rise in separate sweep |
|---|---:|---:|---:|---:|
| A- | 57 / 3330 | 53 | 8 | 8 |
| B | 80 / 2700 | 80 | 13 | 2 |
| C | 0 / 3330 | 0 | 0 | 0 |
| D | 0 / 3330 | 0 | 0 | 0 |

Site A returned solid contents and no wall trace. At B, replaying the same 80 selected landings with neutral takeoff produced 56 jumps. A one-unit outward wish produced 80. The four failed replays at A- and the empty results at C and D remain open. The stopped-rise sweep includes stationary pins and doesn't prove a ceiling bounce. One of the eight finder jumps at A- followed a stopped rise at `(-1456.001464, -2042.310058, -163.875305)`.

Free Mode preserved the input pair in all 228 trials. All 152 sideways requests and 114 outward requests moved in the requested direction. Diagonal requests count toward both totals.
