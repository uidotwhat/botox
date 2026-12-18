from wall_climb_mirage import Lab, Cmd, Job, ROOT
import math
import subprocess

spots = [(1195.40,190.91,-107.17), (1196.20,279.02,-139.25), (1197.03,370.37,-173.48), (776.14,554.57,-107.33)]


def downhill(lab, driver):
    jobs = []
    for i, (x,y,z) in enumerate(spots):
        # Supplied coordinates are eye positions. Hull origins are 64 units lower.
        for speed in (190, 250):
            jobs.append(Job(str(len(jobs)), (x,y,z-63.99), (0,speed,0) if i<3 else (speed,0,0), [], 1))
    data = {}
    for tick in range(32):
        for j in jobs:
            x_axis = int(j.id) >= 6
            f = 0 if x_axis else 1
            prev = data[j.id][-1] if tick else None
            p,v = (prev.o,prev.v) if tick else (j.origin,j.velocity)
            ground = int(not tick or prev.on_ground)
            gap = p[1-f] - (552 if x_axis else 1184)
            print(v[f],-v[1-f],gap,ground,64,file=driver.stdin,flush=True)
            a,b = map(float,driver.stdout.readline().split())
            yaw = math.degrees(math.atan2(b,a))
            j.cmds.append(Cmd(math.hypot(a,b),yaw=-yaw if x_axis else 90+yaw))
            j.ticks = tick+1
        data = lab.run(jobs,quiet=True)
    for j in jobs:
        ss = data[j.id]
        print(j.id,[(round(s.xy),round(s.o[int(j.id)>=6],1),round(s.o[2],1),int(s.on_ground)) for s in ss[::4]],flush=True)


if __name__ == '__main__':
    with Lab(map_name='de_mirage',tickrate=64,bots=12,port=27039) as lab:
        with subprocess.Popen([ROOT/'build/downhill.exe'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True) as driver:
            try:
                downhill(lab,driver)
            finally:
                driver.stdin.close()
