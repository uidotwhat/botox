"""Replay the shared Mid lip guide on stock Mirage. Build mirage_lip.cpp into build/lip_driver.exe."""
from wall_climb_mirage import Lab, Cmd, Job, IN_JUMP, ROOT
import subprocess
import sys


def run(lab, driver, count, rising=False):
    jobs = {}
    for i in range(count):
        pos = (-911.37, -288.11+(i%9-4)*.18, 11.99)
        jobs[str(i)] = Job(str(i), pos, (0, (i%7-3)*2., -(i%31)*.4), [], 1)
    jobs['0'] = Job('0', (-911.37, -288.11, 11.99), (0, 0, 0), [], 1)
    if rising:
        y = -293.83 if '--near' in sys.argv else -296.01
        for i in range(count):
            pos = (-910.97, y + (i % 9 - 4) * .18, -103.91)
            v = (0, (i % 41 - 20) * 2., 278 + i % 23)
            jobs[str(i)] = Job(str(i), pos, v, [], 1)
        jobs['0'] = Job('0', (-910.97, y, -103.91), (0, 0, 290), [], 1)
    hits = 0
    data = {}
    for tick in range(48):
        for key, job in list(jobs.items()):
            last = data[key][-1] if tick else None
            p, v = (last.o, last.v) if tick else (job.origin, job.velocity)
            if tick >= 2 and data[key][-2].on_ground:
                land = data[key][-2].o
                hits += int(not last.on_ground and last.vz > 100 and -66 < land[2] < -57 and p[2] > land[2])
                if key == '0':
                    print("exact start landed at", data[key][-2].o, "launch velocity", v, flush=True)
                del jobs[key]
                continue
            if p[2] < -66 and v[2] < 0:
                print("miss", key, [s.o for s in data[key] if -65 < s.o[2] < -57.5], flush=True)
                del jobs[key]
                continue
            if last and last.on_ground:
                c = Cmd(buttons=IN_JUMP)
            else:
                print(*p, *v, file=driver.stdin, flush=True)
                f, side, yaw = map(float, driver.stdout.readline().split())
                c = Cmd(f, side, yaw=yaw)
            job.cmds.append(c)
            job.ticks = tick + 1
        if not jobs:
            break
        data = lab.run(list(jobs.values()), quiet=True)
    print("Mid lip", hits, "of", count, flush=True)
    assert hits == count


if __name__ == '__main__':
    with Lab(map_name='de_mirage', tickrate=64, bots=24, port=27039) as lab:
        with subprocess.Popen([ROOT / 'build/lip_driver.exe'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as driver:
            try:
                run(lab, driver, int(sys.argv[1]) if len(sys.argv) > 1 else 500, "--rising" in sys.argv)
            finally:
                driver.stdin.close()
