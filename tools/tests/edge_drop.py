"""Run the C++ Advanced EdgeSurf crossing decision against stock 64 tick physics."""
from wall_climb_mirage import Lab, Cmd, Job, ROOT
import math
import subprocess


def crossing(lab, x, y, dx, dy, ticks):
    top = -100 if dy >= 0 else -306
    _, hit, normal, solid = lab.trace([((x, y, top), (x, y, -460), 0)])[0]
    assert not solid and .70 < normal[2] < .99
    t = ticks / 64
    start = (x - dx*250*t, y - dy*250*t, hit[2] + 2.2 + 400*t*t)
    coast = [Cmd() for _ in range(ticks)]

    def run(extra):
        cmds = coast + extra
        job = Job("fall", start, (250*dx, 250*dy, 0), cmds, len(cmds))
        return lab.run([job], quiet=True)["fall"]

    states = run([])
    last = states[-1]
    assert not any(s.on_ground for s in states)
    assert abs(last.vz + ticks*12.5) < .05 and math.dist(last.o[:2], (x, y)) < .05
    with subprocess.Popen([ROOT / 'build/rail.exe'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as driver:
        def send(*values):
            print(*values, file=driver.stdin, flush=True)

        send(*last.o, *last.v)
        for line in driver.stdout:
            op, *args = line.split()
            values = list(map(float, args))
            if op == 'trace':
                frac, end, n, solid = lab.trace([(values[:3], values[3:], 0)])[0]
                send(frac, *end, *n, int(solid))
            elif op == 'sim':
                step, wish, yaw = values
                if not step:
                    trial = []
                trial.append(Cmd(wish, yaw=yaw))
                s = run(trial)[-1]
                send(*s.o, *s.v, int(s.on_ground))
            else:
                assert op == 'choice'
                own, wish, yaw = values
                a, b = run([Cmd(wish, yaw=yaw), Cmd()])[-2:]
                print(x, y, last.vz, own, a.xy, b.xy, flush=True)
                return own and not a.on_ground and not b.on_ground and min(a.xy, b.xy) >= 400


if __name__ == '__main__':
    with Lab(map_name='de_mirage', tickrate=64, bots=12, port=27039) as lab:
        results = [crossing(lab, 1184.18, y, 0, 1, 40) for y in (190.91, 279.02, 370.37)]
        results.append(crossing(lab, 776.14, 552.18, 1, 0, 40))
    with Lab(map_name='de_nuke', tickrate=64, bots=12, port=27039) as lab:
        results.append(crossing(lab, 1620.18, -1145.22, 0, -1, 56))
    assert all(results)
