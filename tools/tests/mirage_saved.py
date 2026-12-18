from wall_climb_mirage import Lab, Cmd, Job, IN_JUMP, IN_DUCK
from pathlib import Path
import math
import sys


def replay(lab, path):
    jobs = []
    points = []
    for line in path.read_text().splitlines():
        if not line.startswith("-91"):
            continue
        a = list(map(float, line.split()))
        if len(a) < 14 or not (-300 < a[4] < -240 and -912 < a[3] < -910):
            continue
        points.append(a)
        yaw = math.degrees(math.atan2(-a[7], -a[6]))
        side = a[14] if len(a) > 14 else 0
        duck = IN_DUCK if a[10] else 0
        for step in (range(-50, 51) if duck else range(-20, 21)):
            offset = step * (.04 if duck else .01)
            v = [(a[i+3]-a[i])*64 for i in range(3)]
            v[0] += a[9]*.1875*(.34 if duck else 1)
            v[1] -= side*.1875
            v[2] += 6.25 - (576 if duck else 0) + offset
            if a[13] == 1:
                v[0] = 0 if a[7] == 0 else -2.499875
                v[2] = -146 if a[5] == -65.96875 else -148
            cmds = [Cmd(a[9], side, duck, yaw), Cmd(buttons=IN_JUMP|duck)]
            for vx in ([v[0], 0, 2.7, 5., 5.5, 6., 7., 8., 9., 10., 11., 18., 24., 30., 34., 36., 37., 38.] if duck or abs(side)>1 else [v[0]]):
                jobs.append(Job(f"{len(points)-1}_{len(jobs)}", tuple(a[:3]), (vx,*v[1:]), cmds, 2))
    hits = set()
    for key, (land, jump) in lab.run(jobs, quiet=True).items():
        i = int(key.split('_')[0])
        if land.on_ground and not jump.on_ground and jump.vz > 100 and math.dist(land.o, points[i][3:6]) < .1:
            hits.add(i)
    print("verified saved approaches", len(hits), "of", len(points))
    for i, point in enumerate(points):
        if i not in hits:
            print("miss", i, point[3:6])


if __name__ == "__main__":
    with Lab(map_name="de_mirage", tickrate=64, bots=12, port=27039) as lab:
        replay(lab, Path(sys.argv[1]))
