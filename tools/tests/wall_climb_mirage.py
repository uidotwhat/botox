"""Run from the repo root after setup_mirage_lab.ps1. See wall_climb_mirage.md."""
import argparse
from collections import Counter
from dataclasses import dataclass, field, replace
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


def score(lab, verified, counts, origin, markers=False):
    examples = []
    rays = []
    for case, land, _ in verified:
        for distance in (1, 3):
            outside = shift(land.o, case.plane, distance)
            rays.append((shift(outside, (0, 0), 0, 3), shift(outside, (0, 0), 0, -4),
                         bool(land.flags & FL_DUCKING)))
    if rays:
        hits = lab.trace(rays)
        if markers:
            faces = []
            for case, land, _ in verified:
                nx, ny = case.plane[:2]
                length = math.hypot(nx, ny)
                axis = (nx / length, ny / length)
                face = shift(land.o, axis, -16 * (abs(axis[0]) + abs(axis[1])), 6)
                faces.append((shift(face, axis, 7), shift(face, axis, -7), 2))
            walls = lab.trace(faces)
        for i, (case, land, head) in enumerate(verified):
            if any(solid or (frac < 1 and normal[2] >= .7 and -3.5 <= end[2] - land.o[2] <= 2)
                   for frac, end, normal, solid in hits[2*i:2*i+2]):
                counts["floor_or_blocked"] += 1
                continue
            if markers:
                frac, _, normal, solid = walls[i]
                if solid or not 0 < frac < 1 or dot(normal, case.plane[:3]) < .95:
                    counts["cap_or_wrong_face"] += 1
                    continue
            counts["jump"] += 1
            if head:
                counts["after_stopped_rise"] += 1
            counts["running" if abs(case.speed) >= 200 else "slow"] += 1
            examples.append(land.o)
    examples.sort(key=lambda p: math.dist(p, origin))
    print(dict(counts), "nearest landings", examples[:3], flush=True)
    return set(examples)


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
        jobs.append(replace(c.job, cmds=cmds, ticks=3))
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
    return score(lab, verified, counts, origin, markers=True)


# Live planes and seam heights from the three December reports.
POINTS = [(-1456.03, -2039.48, -190.67), (-155.44, -539, -160.85), (-550.22, -540.24, -204.44)]
PLANES = [(-1., 0., 1440.00146), (.0277670678, -.999614418, 518.0224), (-.020824166, -.999783158, 535.213806)]


def window(lab, site, count=500):
    import random
    rng = random.Random(4763)
    nx, ny, plane = PLANES[site]
    tangent = (-ny, nx)
    span = 28 if site else 8
    targets = [shift(POINTS[site], tangent, rng.uniform(-span, span)) for _ in range(count)]
    hits = lab.trace([(shift(p, (nx, ny), 5), shift(p, (nx, ny), -6), False) for p in targets])
    for i, (p, (frac, end, n, solid)) in enumerate(zip(targets, hits, strict=True)):
        if solid or frac >= 1 or dot(n, (nx, ny)) < .95:
            raise ValueError((p, end))
        speed = (-1 if i % 2 else 1) * (250 + i % 31) if site else 0
        vz = rng.uniform(-290, -85) if site else rng.uniform(45, 140)
        z = (-175.5 if site else -213.5) + rng.uniform(-.45, .45)
        o = shift(p, tangent, -2 * speed / 64, z - p[2] - 2 * vz / 64)
        if not site:
            plane = -end[0] - 16 - .03125
        gap = rng.uniform(.0015, .0035) if i % 4 < 2 else rng.uniform(.028, .036)
        seed = shift(o, (nx, ny), plane + 16 * (abs(nx) + abs(ny)) + gap - dot(o, (nx, ny)))
        yaw = math.degrees(math.atan2(-ny, -nx))
        vel = (speed * tangent[0], speed * tangent[1], vz + 12.5)
        yield Case(Job("", seed, vel, [Cmd(yaw=yaw)]), (nx, ny, 0., plane, 12, int(not site)), yaw, speed)


def ground_profile(lab, site, count=500):
    """Measure natural jump arcs, including the bot's own speed limit."""
    nx, ny, _ = PLANES[site]
    n, tangent = (nx, ny), (-ny, nx)
    span = 8 if not site else 28
    bases = [shift(shift(POINTS[site], n, 2), tangent, span * (2 * i / (count - 1) - 1))
             for i in range(count)]
    floors = lab.trace([(p, shift(p, n, 0, -160), False) for p in bases])
    jobs = []
    yaw = math.degrees(math.atan2(-ny, -nx))
    for i, (frac, end, normal, solid) in enumerate(floors):
        if solid or frac >= 1 or normal[2] < .7:
            continue
        speed = (-1 if i % 2 else 1) * (250 + i % 31) if site else 0
        vel = (tangent[0] * speed, tangent[1] * speed, 0)
        cmds = [Cmd(yaw=yaw), Cmd(40, buttons=IN_JUMP, yaw=yaw), Cmd(yaw=yaw)]
        jobs.append(Job("", shift(end, n, 0, .2), vel, cmds, ticks=52))
    heights, speeds = [], []
    for states in play(lab, jobs):
        if states[0].on_ground and states[1].vz > 100:
            heights.append(max(s.o[2] for s in states))
            speeds.append(abs(dot(states[1].v, tangent)))
    seam = -175.5 if site else -213.5
    print(POINTS[site], "starts", count, "jumped", len(heights),
          "reached seam height", sum(z >= seam for z in heights),
          "max takeoff along", max(speeds, default=None), "max apex", max(heights, default=None), flush=True)


def runup(lab, site, count=500):
    nx, ny, plane = PLANES[site]
    n, tangent = (nx, ny), (-ny, nx)
    span = 8 if site else .35
    bases = [shift(shift(POINTS[site], n, 1), tangent, span * (2 * i / (count - 1) - 1))
             for i in range(count)]
    floors = lab.trace([(p, shift(p, n, 0, -160), False) for p in bases])
    yaw = math.degrees(math.atan2(-ny, -nx))
    for i, (frac, end, normal, solid) in enumerate(floors):
        if solid or frac >= 1 or normal[2] < .7:
            raise ValueError((bases[i], end))
        speed = (-1 if i % 2 else 1) * (250 + i % 31) if site else 0
        cmds = [Cmd(yaw=yaw), Cmd(40, buttons=IN_JUMP, yaw=yaw)] + [Cmd(yaw=yaw)] * (8 if site else 32)
        # Reset duck speed on every prefix replay to avoid inheriting another bot's transition.
        vel = (tangent[0] * speed, tangent[1] * speed, 0)
        job = Job("", shift(end, n, 0, .2), vel, cmds, ticks=len(cmds), duck_speed=8)
        yield Case(job, (nx, ny, 0., plane if site else 1439.99866, 12, int(not site)), yaw, 240 if site else 0)


def ticket(count=500, center_y=POINTS[0][1]):
    # Seven air ticks to line up from the reported Y with the logged landing.
    import random
    rng = random.Random(4763)
    for i in range(count):
        vz = rng.uniform(-180, -105)
        z = -213.5 + rng.uniform(-.45, .45)
        ticks = 8
        start = z - (vz + 12.5 * (ticks - 2) / 2) * ticks / 64
        seed = (-1456 - rng.uniform(.0025, .033), center_y + rng.uniform(-.35, .35), start)
        job = Job("", seed, (0, 0, vz + 12.5 * (ticks - 1)), [Cmd()])
        yield Case(job, (-1, 0, 0, 1439.99866, 12, 1), 0, 0)


def report(lab, inputs, budget, driver, origin, relief, steer=False, target=None, steps=1, oblique=False, mid=False):
    counts = Counter(seeds=len(inputs))
    active = []
    for case, states in zip(inputs, play(lab, [c.job for c in inputs]), strict=True):
        s = states[-1]
        if s.stuck or s.on_ground or s.movetype != 2:
            continue
        if len(states) == 1 and abs(s.vz - case.job.velocity[2] + 12.5) > 5:
            continue
        if len(states) > 1 and (not states[0].on_ground or states[1].vz <= 100):
            continue
        case.history.append(s)
        active.append(case)
    counts["airborne"] = len(active)
    verified = []
    mode = "--align-steer" if target and steer else "--align" if target else "--steer" if steer else ""
    if oblique:
        mode = "--oblique"
    if mid:
        mode = "--mid"
    while active:
        lines = []
        for c in active:
            line = [*c.plane, budget, len(c.history) - 1]
            for i, s in enumerate(c.history):
                walk = int(s.movetype == 2)
                if walk and s.xy == 0 and s.vz == -6.25 and not s.on_ground:
                    walk = 2
                line.extend((*s.o, *s.v, s.flags, int(walk)))
                if target and not i and not s.on_ground:
                    line.extend(target)
            lines.append(" ".join(map(str, line)))
        replies = drive(driver, mode, lines)
        jobs, requests = [], []
        for case, reply in zip(active, replies, strict=True):
            op, fwd, duck, chain, fwd2, duck2, side, side2 = reply.split()
            if op == "miss" or (op == "advance" and len(case.job.cmds) >= steps):
                counts["miss"] += 1
                continue
            launching = case.history[0].on_ground
            buttons = int(duck) * IN_DUCK | (IN_JUMP if launching else 0)
            cmds = [*case.job.cmds, Cmd(float(fwd), float(side), buttons, case.yaw)]
            if int(chain):
                cmds.append(Cmd(float(fwd2), float(side2), int(duck2) * IN_DUCK, case.yaw))
            if op == "verify" and relief == 0:
                cmds.append(Cmd(buttons=cmds[-1].buttons | IN_JUMP, yaw=case.yaw))
            jobs.append(replace(case.job, cmds=cmds, ticks=len(cmds)))
            requests.append((case, op))
        active = []
        if not jobs:
            break
        for (case, op), job, states in zip(requests, jobs, play(lab, jobs), strict=True):
            if op == "probe":
                case.history.append(states[-1])
                active.append(case)
                continue
            if op == "advance":
                case.history = [states[-1]]
                case.job = job
                active.append(case)
                continue
            if op == "verify":
                counts["selected"] += 1
                if relief != 0:
                    if states[-1].on_ground and states[-1].movetype == 2:
                        case.history = [states[-1]]
                        case.job = job
                        active.append(case)
                    else:
                        counts["failed_replay"] += 1
                    continue
            land, launch = states[-2:]
            if (not land.on_ground or land.movetype != 2 or launch.on_ground or
                    launch.movetype != 2 or launch.vz <= 100 or launch.o[2] <= land.o[2]):
                counts["failed_replay"] += 1
                continue
            tangent = (-case.plane[1], case.plane[0])
            if abs(case.speed) >= 200 and any(dot(s.v, tangent) / case.speed < .99 for s in (land, launch)):
                counts["lost_speed"] += 1
                continue
            head = len(states) == 4 and states[0].vz > 18.75 and abs(states[1].vz + 6.25) < .1
            verified.append((case, land, head))
    score(lab, verified, counts, origin)
    return counts


# Collision planes from the Free Mode reports. Site 1 uses the
# recorded wall catch, about 25 units along the face from the headbounce.
FACES = [
    ((-493.11, -541.42, -205.36), (-.020824166, -.999783158, 0., 535.213806, 12, 0), -175., 246),
    ((-911.254028, -269.596161, -56.8146362), (.999950051, -.00999950059, 0., -924.673889, 12, 1), -56.8146362, 110),
    ((-109.29, -537.73, -150.62), (.0277670678, -.999614418, 0., 518.0224, 12, 0), -175., 246),
]


def approaches(site, narrow=False, count=500, crossing_offset=None):
    import random
    rng = random.Random(2112)
    point, plane, height, speed = FACES[site]
    nx, ny, _, offset, *_ = plane
    tangent = (-ny, nx)
    yaw = math.degrees(math.atan2(-ny, -nx))
    dz, span = (.012, .02) if narrow else (.85, 16.)
    min_gap = .0308
    if crossing_offset is not None:
        point = shift(point, tangent, crossing_offset)
        speed, span, min_gap = 260, .2, .002
    for i in range(count):
        along = (speed + i % 31 - 10) * (-1 if i % 2 else 1)
        vz = rng.uniform(-420, -275)
        z = height + rng.uniform(-dz, dz)
        p = shift(point, tangent, rng.uniform(-span, span) - 2*along/64, z - point[2] - 2*vz/64)
        gap = rng.uniform(min_gap, .032)
        seed = shift(p, (nx, ny), offset + 16*(abs(nx)+abs(ny)) + gap - dot(p, (nx, ny)))
        v = (along * tangent[0], along * tangent[1], vz + 12.5)
        yield Case(Job("", seed, v, [Cmd(yaw=yaw)], duck_speed=8), plane, yaw, along)


def head_jumps(lab):
    # Pixel Finder uses a 54-unit hull with its head .02 below the edge,
    # 10 units/s inward and 200 units/s up after the first half of gravity.
    samples = [(y, z-54.02) for y in [-244.18, *range(-302, -171, 2)] for z in range(-113, 25)]
    walls = lab.trace([((-902, y, z), (-920, y, z), True) for y, z in samples])
    starts, rays = [], []
    for (y, z), (frac, end, normal, solid) in zip(samples, walls, strict=True):
        if solid or frac >= 1 or normal[0] < .95:
            continue
        for gap in (.001, .00928):
            a = (end[0] - .03125 / normal[0] + gap, y, z)
            for vx in (-10, 0):
                starts.append(a)
                rays.append((a, (a[0] + vx/64, y, z + 200/64), True))
    points = dict.fromkeys(a for a, (f, _, n, solid) in zip(starts, lab.trace(rays), strict=True)
                           if not solid and f < 1 and n[2] < -.1)
    for immediate in (True, False):
        jobs = []
        for a in points:
            for hold in (0, IN_DUCK):
                for fwd in (0, -1, 10):
                    buttons = hold | (IN_JUMP if immediate else 0)
                    cmds = [Cmd(10, 0, IN_DUCK, 180), Cmd(fwd, 0, buttons, 180), Cmd(-8, 0, hold | IN_JUMP, 180)]
                    jobs.append(Job("", a, (-10, 0, 206.25), cmds, ticks=3, duck=True, duck_speed=8))
        counts = Counter(trials=len(jobs))
        for job, (h, s, j) in zip(jobs, play(lab, jobs), strict=True):
            if h.stuck or h.on_ground or h.movetype != 2 or abs(h.vz + 6.25) > .02:
                continue
            counts["stops"] += 1
            counts["at_reported_y"] += int(job.origin[1] == -244.18)
            counts["ground"] += int(s.on_ground)
            counts["immediate_jump"] += int(s.vz > 100 and not s.on_ground and s.o[2] > h.o[2])
            counts["after_ground"] += int(s.on_ground and not j.on_ground and j.vz > 100 and j.o[2] > s.o[2])
        print("immediate" if immediate else "delayed", dict(counts), flush=True)


def repeat_grid(lab, driver, relief):
    # Replay the additional standing probes for the reported Mid rectangle.
    # This isolates sampling and server movement from client scheduling.
    origin, plane, _, _ = FACES[0]
    nx, ny, nz, offset, *_ = plane
    tangent = (-ny, nx)
    yaw = math.degrees(math.atan2(-ny, -nx))
    corners = [-634.884705, -522.106079, -260.320892, -382.260101, -527.367920, -166.886078]
    line = " ".join(map(str, [*corners, nx, ny, nz]))
    previous = None
    for _ in range(2):
        inputs = []
        for row in drive(driver, "--grid", [line]):
            target = tuple(map(float, row.split()))
            for speed in (250, -250):
                seed = shift(target, tangent, 2 * speed / 64, .35 + 2 * 148 / 64)
                gap = dot(seed, (nx, ny)) - offset - 16 * (abs(nx) + abs(ny))
                seed = shift(seed, (nx, ny), .002 - gap)
                vel = (-speed * tangent[0], -speed * tangent[1], 12.5 - 148)
                job = Job("", seed, vel, [Cmd(yaw=yaw)], duck_speed=8)
                inputs.append(Case(job, plane, yaw, speed, target=target[2]))
        points = finder(lab, inputs, driver, origin, relief)
        print("unique landing coordinates", len(points), flush=True)
        if not points:
            raise RuntimeError("No landings in the Mid replay")
        if previous is not None:
            print("new on repeat", len(points - previous), "missing on repeat", len(previous - points), flush=True)
            if points != previous:
                raise RuntimeError("The same grid produced different server landings")
        previous = points


def ticket_scan(lab, driver):
    # Both original rectangles, plus a repeat of the first one.
    a = (-1439.96875, -2015.573, -73.8885956, -1439.96875, -2086.809082, -250.653595)
    b = (-1439.96875, -2018.81677, -98.9721222, -1439.96875, -2089.646484, -244.804230)
    first = None
    for corners in (a, b, a):
        line = " ".join(map(str, [*corners, -1, 0, 0]))
        targets = [tuple(map(float, s.split())) for s in drive(driver, "--standing", [line])]
        walls = lab.trace([((x-21, y, z), (x-11, y, z), False) for x, y, z in targets])
        jobs, ids = [], []
        for i, ((x, y, z), (f, e, n, solid)) in enumerate(zip(targets, walls, strict=True)):
            if solid or f >= 1 or n[0] > -.95:
                continue
            for g in (0, 1, 2, -1):
                seed = (e[0] - .03125/n[0] - g/8192 - .002, y, z + 296/64)
                cmds = [Cmd(), Cmd(.002*4096/12), Cmd(-8, 0, IN_JUMP)]
                jobs.append(Job("", seed, (0, 0, -135.5), cmds, ticks=3, duck_speed=8))
                ids.append(i)
        hits = {}
        pending = list(zip(ids, jobs, strict=True))
        for release in (-8, -18, -32):
            if not pending:
                break
            batch = [replace(j, cmds=j.cmds[:2] + [Cmd(release, 0, IN_JUMP)]) for i, j in pending]
            retry = []
            for (i, job), (s, land, launch) in zip(pending, play(lab, batch), strict=True):
                if (s.on_ground or s.stuck or abs(s.vz+148) > 5 or not land.on_ground or
                        abs(land.o[2]-targets[i][2]) > 2):
                    continue
                if launch.on_ground or launch.vz <= 100 or launch.o[2] <= land.o[2]:
                    retry.append((i, job))
                    continue
                hits.setdefault(i, land)
            pending = retry
        template = Case(None, (-1, 0, 0, 1440, 12, 1), 0, 0)
        points = score(lab, [(template, l, False) for l in hits.values()], Counter(seeds=len(jobs)),
                       (-1456.03, -2058.09, -188.36), markers=True)
        heights = sorted({round(z) for x, y, z in points if abs(y+2058.09) < .5})
        print("Ticket near Y -2058", heights, flush=True)
        if not all(any(abs(z-rung) <= 1 for z in heights) for rung in (-213, -164, -113)):
            raise RuntimeError("Missing Ticket height")
        if first is None:
            first = points
        elif corners == a:
            print("new on repeat", len(points-first), "missing on repeat", len(first-points), flush=True)
            if points != first:
                raise RuntimeError("The repeated Ticket scan produced different landings")


def catwalk_routes(lab, driver, relief, count):
    # Distinguish the approach coordinate from the actual landing.
    for site, origin in [(2, (-202.65, -540.33, -171.76)), (0, (-505.30, -541.17, -205.07))]:
        p, plane, _, _ = FACES[site]
        tangent = (-plane[1], plane[0])
        cases = list(approaches(site, count=count, crossing_offset=(origin[0]-p[0])/tangent[0]))
        if site == 0:
            # Run toward negative X. Cross the reference on the control tick.
            for case in cases:
                old = case.speed
                case.speed = -abs(old)
                case.job.origin = shift(case.job.origin, tangent, (2*old-case.speed)/64)
                case.job.velocity = (*[case.speed*v for v in tangent], case.job.velocity[2])
        print("Catwalk", origin, flush=True)
        result = report(lab, cases, 24, driver, origin, relief, oblique=True)
        if result["running"] != count:
            raise RuntimeError(f"Missed running catch near {origin}")


def catwalk_exact(lab, driver, relief, count):
    p, plane, _, _ = FACES[2]
    tangent = (-plane[1], plane[0])
    cases = list(approaches(2, count=count, crossing_offset=(-115.94-p[0])/tangent[0]))
    for i, case in enumerate(cases):
        speed = (200 + i % 81) * (-1 if i % 2 else 1)
        delta = (-115.94-case.job.origin[0])/tangent[0] - 2*speed/64
        case.job.origin = shift(case.job.origin, tangent, delta)
        case.job.velocity = (*(v*speed for v in tangent), case.job.velocity[2])
        case.speed = speed
    result = report(lab, cases, 40, driver, p, relief, oblique=True)
    if result["running"] != count:
        raise RuntimeError(f"Exact crossing missed {count-result['running']} of {count}")


def catwalk_crossings(lab, driver, relief, count):
    # Target the reported X at the crossing, in both directions.
    for site, x in [(2, -115.94), (0, -499.07)]:
        p, plane, _, _ = FACES[site]
        cases = list(approaches(site, count=count, crossing_offset=(x-p[0])/-plane[1]))
        print("Catwalk crossing", x, flush=True)
        report(lab, cases, 40, driver, p, relief, oblique=True)


def mid_approach(count, ticks=16):
    # Begin above the contact at the reported Y. Vary lateral offset,
    # approach velocity and gap, holding the vertical arrival phase fixed.
    import random
    rng = random.Random(243)
    point, plane, height, _ = FACES[1]
    nx, ny, _, offset, *_ = plane
    yaw = math.degrees(math.atan2(-ny, -nx))
    for _ in range(count):
        vz = rng.uniform(-210, -185)
        z = height + rng.uniform(-.01, .01)
        start = z - (vz + 12.5*(ticks-2)/2)*ticks/64
        p = (point[0], -244.18 + rng.uniform(-1.5, 1.5), start)
        gap = rng.uniform(.005, .032)
        seed = shift(p, (nx, ny), offset + 16*(abs(nx)+abs(ny)) + gap - dot(p, (nx, ny)))
        sp = rng.uniform(-129, -119)
        job = Job("", seed, (-ny*sp, nx*sp, vz+12.5*(ticks-1)), [Cmd(yaw=yaw)], duck_speed=8)
        yield Case(job, plane, yaw, sp)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dense", action="store_true")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--finder", action="store_true")
    mode.add_argument("--stops", action="store_true")
    mode.add_argument("--free", action="store_true")
    mode.add_argument("--passes", action="store_true")
    mode.add_argument("--ticket", action="store_true")
    mode.add_argument("--ticket-2058", action="store_true")
    mode.add_argument("--crossings", action="store_true")
    mode.add_argument("--exact-crossing", action="store_true")
    mode.add_argument("--angled", action="store_true")
    mode.add_argument("--head-jump", action="store_true")
    mode.add_argument("--repeat-grid", action="store_true")
    mode.add_argument("--ticket-scan", action="store_true")
    mode.add_argument("--mid-approach", action="store_true")
    mode.add_argument("--catwalk", action="store_true")
    mode.add_argument("--crossings", action="store_true")
    mode.add_argument("--ground-profile", action="store_true")
    mode.add_argument("--runup", type=int, choices=[0, 1, 2])
    parser.add_argument("--count", type=int, default=500, help="starts per runup, crossing, Ticket or Mid approach")
    parser.add_argument("--steps", type=int, choices=range(1, 13), default=1)
    parser.add_argument("--steer", action="store_true")
    parser.add_argument("--neutral", action="store_true")
    parser.add_argument("--sites", nargs="+", choices=list(SITES), default=list(SITES))
    parser.add_argument("--budget", type=int, choices=[10, 12, 24, 64], default=12)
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
        if args.exact_crossing:
            catwalk_exact(lab, args.driver, relief, args.count)
            return
        if args.crossings:
            catwalk_crossings(lab, args.driver, relief, args.count)
            return
        if args.catwalk:
            catwalk_routes(lab, args.driver, relief, args.count)
            return
        if args.ticket_scan:
            ticket_scan(lab, args.driver)
            return
        if args.ticket_2058:
            origin = (-1456.03, -2058.09, -188.36)
            report(lab, list(ticket(args.count, origin[1])), args.budget, args.driver, origin, relief,
                   args.steer, (-1456.003051, -2058.), 8)
            return
        if args.crossings:
            for site, offset in ((0, 0.), (2, 0.), (2, -1.82)):
                point = FACES[site][0]
                print(point, "along offset", offset, flush=True)
                counts = report(lab, list(approaches(site, count=args.count, crossing_offset=offset)),
                                args.budget, args.driver, point, relief, oblique=True)
                if (site == 0 or offset != 0.) and counts["running"] != args.count:
                    raise RuntimeError("Missed a previously verified running catch")
            return
        if args.mid_approach:
            report(lab, list(mid_approach(args.count)), args.budget, args.driver, FACES[1][0], relief,
                   steps=17, mid=True)
            return
        if args.repeat_grid:
            repeat_grid(lab, args.driver, relief)
            return
        if args.head_jump:
            head_jumps(lab)
            return
        if args.angled:
            for site, narrow in ((0, False), (2, False), (1, False), (1, True)):
                point = FACES[site][0]
                print(point, "narrow" if narrow else "wide", flush=True)
                report(lab, list(approaches(site, narrow)), args.budget, args.driver, point, relief, oblique=True)
            return
        if args.runup is not None:
            i = args.runup
            if args.count < 2:
                parser.error("--runup requires at least two starts")
            report(lab, list(runup(lab, i, args.count)), args.budget, args.driver, POINTS[i], relief, args.steer,
                   None if i else (-1456.001953125, -2040.73877), 15 if i else 42)
            return
        if args.ground_profile:
            for site in range(len(POINTS)):
                ground_profile(lab, site)
            return
        if args.ticket:
            report(lab, list(ticket(args.count)), args.budget, args.driver, POINTS[0], relief, args.steer,
                   (-1456.001953125, -2040.73877), 8)
            return
        if args.passes:
            for i, origin in enumerate(POINTS):
                print(origin, flush=True)
                report(lab, list(window(lab, i)), args.budget, args.driver, origin, relief, args.steer, steps=args.steps)
            return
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
                    report(lab, inputs, args.budget, args.driver, origin, relief, args.steer)


if __name__ == "__main__":
    main()
