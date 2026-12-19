"""Build edge_rail.cpp as build/rail.exe. Run on stock 64-tick server maps.

Generate one command sequence per takeoff, then replay each sequence with
small shifts along the run-up. The replay count measures command tolerance.
"""
import math
import subprocess
import sys
from wall_climb_mirage import Lab, Cmd, Job, IN_JUMP, ROOT


def jump(lab, origin, velocity, count, width):
    commands = [Cmd(buttons=IN_JUMP)]
    def replay(extra):
        inputs = commands + extra
        job = Job("jump", origin, velocity, inputs, len(inputs), duck_speed=8)
        return lab.run([job], quiet=True)["jump"]

    last = replay([])[-1]
    assert last.vz > 200
    with subprocess.Popen([ROOT / 'build/rail.exe', 'jump'], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE, text=True) as driver:
        def send(*values):
            print(*values, file=driver.stdin, flush=True)

        for tick in range(75):
            friction = .25 if 0 < last.vz < 140 else 1.
            send(*last.o, *last.v, int(bool(last.flags & 2)), friction*12/64)
            cache = {}
            for line in driver.stdout:
                op, *args = line.split()
                v = list(map(float, args))
                if op == 'trace':
                    frac, end, normal, solid = lab.trace([(v[:3], v[3:], 0)])[0]
                    send(frac, *end, *normal, int(solid))
                elif op == 'sim':
                    step, wish, yaw = v
                    if not step:
                        trial = []
                    trial.append(Cmd(wish, yaw=yaw))
                    s = replay(trial)[-1]
                    cache[tuple((c.fwd, c.yaw) for c in trial)] = s
                    send(*s.o, *s.v, int(s.on_ground))
                else:
                    assert op == 'choice'
                    own, wish, yaw = v
                    break
            if not own:
                wish = 0.
            chosen = Cmd(wish, yaw=yaw)
            last = cache.get(((wish, yaw),)) or replay([chosen])[-1]
            commands.append(chosen)
            if last.xy >= 400 or last.on_ground:
                break
        driver.stdin.close()
    print("contact", origin, velocity, last.xy, last.on_ground, flush=True)
    if last.xy < 400 or last.on_ground:
        return 0

    jobs = []
    for i in range(count):
        start = list(origin)
        start[int(velocity[1] != 0)] += width * ((i + .5) / count - .5)
        jobs.append(Job(str(i), tuple(start), velocity, commands+[Cmd()], len(commands)+1, duck_speed=8))
    runs = lab.run(jobs, quiet=True)
    speeds = [min(s.xy for s in path[-2:]) for path in runs.values()
              if path[0].vz > 200 and not any(s.on_ground for s in path)]
    hits = sum(speed >= 400 for speed in speeds)
    print("replays", hits, count, "lowest airborne speed", min(speeds, default=0), flush=True)
    return hits


if __name__ == '__main__':
    # The reported coordinates are eye positions. Aim across the trim
    # toward the ramp rather than starting directly over its boundary.
    yaw = math.atan2(-1141.10 + 937.38, 1638.26 - 1625.04)
    cases = {
        "de_nuke": [
            ([(1625.04, -937.38, -301.91)], (250*math.cos(yaw), 250*math.sin(yaw), 0), 1.),
            ([(1634.04, -859.46, -301.96875)], (0, -250, 0), 1.),
        ],
        "de_mirage": [
            ([(1195.4, -39.65 + i*.05, -163.96875) for i in range(4)], (0, 286, 0), .05),
            ([(1196.2, 15.6 + i*.1, -163.96875) for i in range(5)], (0, 280, 0), .1),
            ([(1197.03, 84.47, -163.96875)], (0, 280, 0), .5),
            ([(533.64, 554.57, -123.96875)], (250, 0, 0), .5),
        ],
    }
    results = []
    for name in sys.argv[1:] or cases:
        with Lab(map_name=name, tickrate=64, bots=40, port=27039) as lab:
            for starts, velocity, width in cases[name]:
                hits = sum(jump(lab, p, velocity, 500 // len(starts), width) for p in starts)
                print(name, starts[0], hits, "of 500", flush=True)
                results.append(hits)
    assert results and min(results) == 500
