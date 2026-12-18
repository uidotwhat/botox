"""Check airborne deflections at the Nuke yard clipbrush."""
from wall_climb_mirage import Lab, Cmd, Job

with Lab(map_name="de_nuke", tickrate=64, bots=12, port=27039) as lab:
    x, y = 1620., -1113.75
    _, hit, n, solid = lab.trace([((x,y,-306.59), (x,y,-395), 0)])[0]
    assert not solid and .96 < n[2] < .97
    jobs = []
    for gap in (.002, .05, .18, .25):
        for outside in (.001, .01, .03, .08, .15, .25, .4):
            wish = (gap + outside) * 64 * 64 / 12
            jobs.append(Job(str(len(jobs)), (x+gap,y,hit[2]+2.2), (0,-331,-575),
                            [Cmd(wish, yaw=180), Cmd()], 2))
    hits = {}
    for key, (a,b) in lab.run(jobs, quiet=True).items():
        if not a.on_ground and not b.on_ground and -a.v[1] > 440:
            hits.setdefault(jobs[int(key)].origin[0], round(a.xy, 2))
    print("Airborne deflections", hits)
    assert x+.18 in hits
