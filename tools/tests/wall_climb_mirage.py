"""Run from the repo root after setup_mirage_lab.ps1. See wall_climb_mirage.md."""
import argparse
from collections import Counter
from dataclasses import dataclass, field
import hashlib
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
LAB = ROOT / "build" / "mirage-lab"
sys.path.insert(0, str(ROOT / "labkit" / "lab"))
os.environ.setdefault("SWEET_LAB_SERVER", str(LAB / "server"))
from lab import Cmd, Job, Lab, GAME, FL_DUCKING, IN_DUCK, IN_JUMP

# Reference origins, approximate outward direction and displacement flag.
# Check the positive coordinate separately. The user's recorded climbs use -1456.
SITES = {
    "A": ((1456.03, -2034.31, -191.68), None, True),
    "A-": ((-1456.03, -2034.31, -191.68), (-1, 0), True),
    "B": ((-181.86, -539.75, -166.95), (1 / 36, -1), False),
    "C": ((-910.97, -244.58, -103.91), (1, 0), True),
    "D": ((620.25, -1719.00, -194.26), (0, 1), True),
}


def shift(p, n, distance, dz=0):
    return (p[0] + distance * n[0], p[1] + distance * n[1], p[2] + dz)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def surface(lab, origin):
    rays = [(origin, shift(origin, (math.cos(a), math.sin(a)), 48), 0)
            for a in (i * math.pi / 4 for i in range(8))]
    hits = lab.trace(rays + [(origin, origin, 3), (origin, shift(origin, (0, 0), 0, -160), 0)])
    print("  contents", int(hits[-2][0]), "ground trace", hits[-1], flush=True)
    walls = [h for h in hits[:-2] if not h[3] and h[0] < 1 and abs(h[2][2]) <= .35]
    return min(walls, default=None)


@dataclass
class Case:
    job: Job
    plane: tuple
    yaw: float
    speed: float
    history: list = field(default_factory=list)
    duck: int = 0
    flip: int = 0
    target: float = 0
    stop: bool = False


def cases(lab, site, direction, dense, samples=None):
    origin, _, disp = SITES[site]
    n = tuple(x / math.hypot(*direction) for x in direction)
    tangent = (-n[1], n[0])
    # Each entry starts one tick before the potential catch. The server
    # establishes friction, stance, position and velocity on this first tick.
    targets = [shift(origin, tangent, along, dz)
               for along in (range(-32, 33, 8) if dense else [0])
               for dz in (range(-36, 37, 2) if dense else [0, -8, 8, 28, -22])]
    hits = lab.trace([(shift(p, n, 5), shift(p, n, -6), False) for p in targets])
    for i, (frac, end, normal, solid) in enumerate(hits):
        if solid or frac >= 1 or dot(normal, n) < .95:
            continue
        nx, ny, nz = normal
        # Brush distance from the logged plane preserves the exact last float.
        if site == "B" and abs(nx - .027767) < .00001 and abs(nz) < .00001:
            nx, ny, nz, plane = .0277670678, -.999614418, 0., 518.0224
        else:
            plane = dot(end, normal) - 16 * (abs(nx) + abs(ny)) + min(0., nz * 72) - .03125
        scale = math.hypot(nx, ny)
        axis = (nx / scale, ny / scale)
        along = (-axis[1], axis[0])
        yaw = math.degrees(math.atan2(-ny, -nx))
        if samples:
            column, row = divmod(i, 37 if dense else 5)
            for duck, flip, speed, fall, stop in samples[int(disp), (column + row) % 4]:
                initial = duck ^ flip
                lift = (duck - initial) * 9
                # The finder uses the opposite tangent to the live search.
                seed = end if stop else shift(end, along, 2 * speed / 64, .35 + 2 * fall / 64 - lift)
                gap = dot(seed, (nx, ny, nz)) - plane - 16 * (abs(nx) + abs(ny)) + min(0., nz * (54 if initial else 72))
                grid = max(2 ** -19, *(abs(a) * 2 ** (math.frexp(x)[1] - 24) for x, a in zip(end, axis)))
                seed = shift(seed, axis, ((grid if stop else .002) - gap) / scale)
                vel = (-speed * along[0], -speed * along[1], 12.5 - fall)
                cmd = Cmd(30 if stop else 0, 0, initial * IN_DUCK, yaw)
                yield Case(Job("", seed, vel, [cmd], duck=initial), (nx, ny, nz, plane, 12, int(disp)),
                           yaw, speed, duck=duck, flip=flip, target=end[2], stop=stop)
            continue
        for speed in [0, -250, 250, -270, 270]:
            for vz in [-148, 64]:
                start = shift(end, along, -speed / 64, -(vz + 6.25) / 64)
                gap = dot(start, (nx, ny, nz)) - plane - 16 * (abs(nx) + abs(ny)) + min(0., nz * 72)
                seed = shift(start, axis, (.002 - gap) / scale)
                vel = (speed * along[0], speed * along[1], vz + 12.5)
                yield Case(Job("", seed, vel, [Cmd(yaw=yaw)]), (nx, ny, nz, plane, 12, int(disp)), yaw, speed)


def play(lab, jobs):
    for i, job in enumerate(jobs):
        job.id = str(i)
    results = lab.run(jobs, quiet=True, timeout=240)
    for j in jobs:
        if len(results[j.id]) != j.ticks:
            raise RuntimeError(f"Incomplete server replay {j.id}")
        yield results[j.id]


def clear_starts(lab, inputs):
    if not inputs:
        return []
    traces = lab.trace([(c.job.origin, c.job.origin, c.job.duck) for c in inputs])
    return [c for c, hit in zip(inputs, traces, strict=True) if not hit[3]]


def stopped_rises(lab, site, direction, relief):
    origin, _, _ = SITES[site]
    n = tuple(x / math.hypot(*direction) for x in direction)
    tangent = (-n[1], n[0])
    points = [shift(origin, tangent, x, z) for x in range(-32, 33, 4) for z in range(-36, 37)]
    walls = lab.trace([(shift(o, n, 5), shift(o, n, -6), False) for o in points])
    inputs = []
    for frac, end, normal, solid in walls:
        if solid or frac >= 1 or dot(normal, n) < .95:
            continue
        yaw = math.degrees(math.atan2(-normal[1], -normal[0]))
        for gap in (0, .000061035, .00012207, .00048828, .002, .03125):
            seed = shift(end, normal, gap - .03125)
            for speed, vz in ((0, 80), (244, 64), (-244, 180)):
                vel = (tangent[0] * speed, tangent[1] * speed, vz)
                cmds = [Cmd(30, yaw=yaw), Cmd(buttons=IN_DUCK, yaw=yaw),
                        Cmd(relief, buttons=IN_DUCK | IN_JUMP, yaw=yaw)]
                inputs.append(Case(Job("", seed, vel, cmds, ticks=3), normal, yaw, speed))
    clear = clear_starts(lab, inputs)
    counts = Counter(seeds=len(inputs), clear=len(clear))
    verified = []
    if clear:
        for c, (s, land, launch) in zip(clear, play(lab, [c.job for c in clear]), strict=True):
            if s.stuck or s.on_ground or s.movetype != 2 or abs(s.vz + 6.25) >= .1:
                continue
            counts["stopped"] += 1
            if not land.on_ground or land.movetype != 2:
                continue
            counts["land"] += 1
            if not launch.on_ground and launch.movetype == 2 and launch.vz > 100 and launch.o[2] > land.o[2]:
                verified.append((c, land, True))
    score(lab, verified, counts, origin)


def score(lab, verified, counts, origin):
    examples = []
    rays = []
    for case, land, _ in verified:
        # Match the finder's broad floor rejection, one unit off the wall.
        outside = shift(land.o, case.plane, 1)
        rays.append((shift(outside, (0, 0), 0, .75), shift(outside, (0, 0), 0, -1.5),
                     bool(land.flags & FL_DUCKING)))
    if rays:
        for (case, land, head), hit in zip(verified, lab.trace(rays), strict=True):
            frac, end, normal, solid = hit
            if solid or (frac < 1 and normal[2] >= .7 and abs(end[2] - land.o[2]) < .5):
                counts["floor_or_blocked"] += 1
                continue
            counts["jump"] += 1
            if head:
                counts["after_stopped_rise"] += 1
            counts[f"speed{abs(case.speed)}"] += 1
            examples.append(land.o)
    examples.sort(key=lambda p: math.dist(p, origin))
    print(dict(counts), "nearest landings", examples[:3], flush=True)


def drive(driver, mode, lines):
    return subprocess.run([driver, mode], input="\n".join(lines) + "\n", text=True,
                          capture_output=True, check=True).stdout.splitlines()


def free_mode(lab, inputs, driver):
    # Give both stances the exact same forward/side pair. The adapter checks
    # that the controller preserves it even with a conflicting saved press.
    commands = [(450, 0), (-450, 0), (0, 450), (0, -450), (-450, 450), (-450, -450)]
    passes, jobs = [], []
    for c in inputs:
        if c.speed:
            continue
        for fwd, side in commands:
            passes.append((c, fwd, side))
            for duck in (0, IN_DUCK):
                jobs.append(Job("", c.job.origin, c.job.velocity,
                                [*c.job.cmds, Cmd(fwd, side, duck, c.yaw)], ticks=2))
    if not jobs:
        return
    results = list(play(lab, jobs))
    lines = []
    for i, (c, _, _) in enumerate(passes):
        start, standing = results[2 * i]
        fields = [*c.plane, 2, 0]
        for s in (start, standing, results[2 * i + 1][-1]):
            walk = int(s.movetype == 2 and not (s.xy == 0 and s.vz == -6.25 and not s.on_ground))
            fields.extend((*s.o, *s.v, s.flags, walk))
        lines.append(" ".join(map(str, fields)))
    counts = Counter()
    for i, (probe, reply) in enumerate(zip(passes, drive(driver, "--free", lines), strict=True)):
        c, fwd, side = probe
        s = results[2 * i + int(reply)][-1]
        counts["preserved"] += 1
        if side and side * dot(s.v, (-c.plane[1], c.plane[0])) > 0:
            counts["strafe"] += 1
        if fwd < 0 and dot(s.v[:2], c.plane) > 0:
            counts["away"] += 1
    print(dict(counts), flush=True)


def finder(lab, inputs, driver, origin, relief):
    active, lines, verified = [], [], []
    counts = Counter(seeds=len(inputs))

    def fields(s):
        return [*s.o, *s.v, s.flags, int(s.movetype == 2)]

    for c, (s,) in zip(inputs, play(lab, [c.job for c in inputs]), strict=True):
        head = c.job.velocity[2] > 18.75 and abs(s.vz + 6.25) < .1
        if (s.stuck or s.on_ground or s.movetype != 2 or
                (not head if c.stop else abs(s.vz - c.job.velocity[2] + 12.5) > 5) or
                (c.speed and dot(c.job.velocity[:2], s.v) <= 0)):
            continue
        active.append(c)
        lines.append(" ".join(map(str, [*c.plane, c.duck, c.flip, *fields(s)])))
    counts["airborne"] = len(active)
    jobs = []
    for c, wish in zip(active, drive(driver, "--finder", lines), strict=True):
        buttons = c.duck * IN_DUCK
        cmds = [*c.job.cmds, Cmd(0 if c.stop else float(wish), 0, buttons, c.yaw), Cmd(relief, 0, buttons | IN_JUMP, c.yaw)]
        jobs.append(Job("", c.job.origin, c.job.velocity, cmds, ticks=3, duck=c.job.duck))
    lines, landed = [], []
    if jobs:
        for c, (s, land, launch) in zip(active, play(lab, jobs), strict=True):
            if not land.on_ground or s.on_ground or abs(land.o[2] - c.target) > 2:
                continue
            lines.append(" ".join(map(str, [*c.plane, c.duck, c.flip, *fields(s), *fields(land)])))
            landed.append((c, s, land, launch))
    for (c, s, land, launch), valid in zip(landed, drive(driver, "--validate", lines), strict=True):
        if valid != "1":
            continue
        counts["contact"] += 1
        if launch.on_ground or launch.movetype != 2 or launch.vz <= 100 or launch.o[2] <= land.o[2]:
            counts["failed_launch"] += 1
            continue
        verified.append((c, land, s.vz == -6.25))
    score(lab, verified, counts, origin)


def report(lab, inputs, budget, driver, origin, relief):
    counts = Counter(seeds=len(inputs))
    active = []
    for case, (s,) in zip(inputs, play(lab, [c.job for c in inputs])):
        if s.stuck or s.on_ground or s.movetype != 2 or abs(s.vz - case.job.velocity[2] + 12.5) > 5:
            continue
        case.history.append(s)
        active.append(case)
    counts["airborne"] = len(active)
    verified = []
    while active:
        lines = []
        for c in active:
            line = [*c.plane, budget, len(c.history) - 1]
            for s in c.history:
                walk = int(s.movetype == 2)
                if walk and s.xy == 0 and s.vz == -6.25 and not s.on_ground:
                    walk = 2
                line.extend((*s.o, *s.v, s.flags, int(walk)))
            lines.append(" ".join(map(str, line)))
        replies = subprocess.run([driver], input="\n".join(lines) + "\n", text=True,
                                 capture_output=True, check=True).stdout.splitlines()
        jobs, requests = [], []
        for case, reply in zip(active, replies, strict=True):
            op, fwd, duck, chain, fwd2, duck2 = reply.split()
            if op == "miss":
                counts["miss"] += 1
                continue
            cmds = [*case.job.cmds, Cmd(float(fwd), 0, int(duck) * IN_DUCK, case.yaw)]
            if int(chain):
                cmds.append(Cmd(float(fwd2), 0, int(duck2) * IN_DUCK, case.yaw))
            if op == "verify":
                cmds.append(Cmd(relief, buttons=cmds[-1].buttons | IN_JUMP, yaw=case.yaw))
            jobs.append(Job("", case.job.origin, case.job.velocity, cmds, ticks=len(cmds)))
            requests.append((case, op))
        active = []
        if not jobs:
            break
        for (case, op), states in zip(requests, play(lab, jobs)):
            if op == "probe":
                case.history.append(states[-1])
                active.append(case)
                continue
            land, launch = states[-2:]
            counts["selected"] += 1
            if (not land.on_ground or land.movetype != 2 or launch.on_ground or
                    launch.movetype != 2 or launch.vz <= 100 or launch.o[2] <= land.o[2]):
                counts["failed_replay"] += 1
                continue
            head = len(states) == 4 and states[0].vz > 18.75 and abs(states[1].vz + 6.25) < .1
            verified.append((case, land, head))
    score(lab, verified, counts, origin)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dense", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--finder", action="store_true")
    mode.add_argument("--stops", action="store_true")
    mode.add_argument("--free", action="store_true")
    parser.add_argument("--neutral", action="store_true")
    parser.add_argument("--sites", nargs="+", choices=list(SITES), default=list(SITES))
    parser.add_argument("--budget", type=int, choices=[10, 12, 64], default=12)
    parser.add_argument("--driver", type=Path, default=LAB / "wall_climb_mirage.exe")
    args = parser.parse_args()
    relief = 0 if args.neutral else float(drive(args.driver, "--relief", [])[0])
    samples = {}
    if args.finder:
        for line in drive(args.driver, "--samples", []):
            disp, phase, duck, flip, speed, fall, stop = line.split()
            samples.setdefault((int(disp), int(phase)), []).append(
                (int(duck), int(flip), int(speed), float(fall), int(stop)))
    bsp = Path(GAME) / "maps/de_mirage.bsp"
    print("de_mirage SHA256", hashlib.sha256(bsp.read_bytes()).hexdigest())
    with Lab(map_name="de_mirage", tickrate=64, bots=12, port=27039) as lab:
        if "de_mirage" not in lab.cvar("host_map"):
            raise RuntimeError("Unexpected map")
        # A fresh server loads the kit's practice settings after startup.
        lab.cvar(f"host_timescale {lab.timescale:g}")
        lab.cvar("sv_airaccelerate 12")
        lab.cvar("sv_gravity 800")
        for site in args.sites:
            origin, direction, _ = SITES[site]
            print(site, origin, flush=True)
            hit = surface(lab, origin)
            print("  nearest", hit, flush=True)
            if not direction and not hit:
                continue
            direction = direction or hit[2][:2]
            if args.stops:
                stopped_rises(lab, site, direction, relief)
                continue
            inputs = clear_starts(lab, list(cases(lab, site, direction, args.dense, samples)))
            if inputs:
                if args.free:
                    free_mode(lab, inputs, args.driver)
                elif args.finder:
                    finder(lab, inputs, args.driver, origin, relief)
                else:
                    report(lab, inputs, args.budget, args.driver, origin, relief)


if __name__ == "__main__":
    main()
