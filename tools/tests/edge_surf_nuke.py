"""Compare sustained edge travel with a single catch on stock de_nuke."""
from pathlib import Path
import os
import math
import sys
import subprocess
import time
from contextlib import ExitStack
from itertools import takewhile

ROOT = Path(__file__).resolve().parents[2]
os.environ["SWEET_LAB_SERVER"] = str(ROOT / "build/mirage-lab/server")
sys.path.insert(0, str(ROOT / "labkit/lab"))
from lab import Lab, Cmd, Job, IN_DUCK, IN_JUMP


def run(lab, rate):
    # Nuke rail. Trace its top before measuring instead of trusting a hardcoded Z.
    face = 1368
    start = -510
    frac, hit, normal, solid = lab.trace([((face-1, start, -70), (face-1, start, -110), 2)])[0]
    print('top', hit, normal, solid)
    assert not solid and frac < 1 and normal[2] > .99
    top = hit[2] - .03125  # The trace already stops DIST_EPSILON above the brush.
    ticks = rate // 4
    pin = -400/rate
    jobs = []
    for duck in (False, True):
        for speed in (180, 260):
            for gap in (0, 1/8192, 4/8192, .01):
                for press in (0, .05, 2, 30, 450):
                    name = f'{int(duck)}_{speed}_{gap}_{press}'
                    cmd = Cmd(-press, 0, IN_DUCK if duck else 0)
                    jobs.append(Job(name, (face+16+gap, start, top+.03125), (0,-speed,pin),
                                    [cmd]*ticks, ticks, duck))
    results = lab.run(jobs, quiet=True)
    def streak(j):
        return len(list(takewhile(lambda s: not s.stuck and not s.on_ground and
            abs(s.o[2]-top-.03125)<.05 and abs(s.vz-pin)<.01 and s.v[1]<-100, results[j.id])))
    assert all(len(results[j.id]) == ticks for j in jobs)
    best = max(jobs,key=streak)
    print(rate, 'fixed stance',len(jobs),'completed',sum(streak(j)==ticks for j in jobs),
          'longest',streak(best),'of',ticks,'best',best.id)
    assert any(results[j.id][0].on_ground for j in jobs)
    assert any(results[j.id][-1].o[2] < top - 1 for j in jobs)
    roof(lab,rate)


def roof(lab, rate):
    # Replay the glide's normal press and its two-degree braking variant.
    # Allow two approach ticks and two more for the final prediction.
    o = (768.,168.,506.8)
    frac,_,n,solid = lab.trace([(o,(*o[:2],o[2]-2),0)])[0]
    assert not solid and frac<1 and .18 <= n[2] < .7
    yaw = math.atan2(n[1], n[0])
    axis = (-math.sin(yaw), math.cos(yaw))
    ticks = rate//2
    jobs = []
    for sign in (-1,1):
        vel = (sign*250*axis[0], sign*250*axis[1], -10.)
        for brake in (0,2):
            cmd = Cmd(450,yaw=math.degrees(yaw)+180+sign*brake)
            jobs.append(Job(f'{sign}_{brake}',o,vel,[cmd]*(ticks+4),ticks+4))
    results = lab.run(jobs, quiet=True)
    for job in jobs:
        states = results[job.id]
        assert len(states)==ticks+4
        first = next(i for i in range(3) if states[i].vz > (states[i-1].vz if i else -10.)-800/rate+.5)
        supported = 0
        for i in range(first, first+ticks):
            s = states[i]
            at = states[i-1].o if i else o
            vz = states[i-1].vz if i else -10.
            if any(q.on_ground or q.stuck or abs(q.o[2]-at[2])>1 or
                   q.vz <= prev-800/rate+.5 or abs(q.v[0]*axis[0]+q.v[1]*axis[1])<30
                   for q,prev in zip(states[i:i+3], (vz,s.vz,states[i+1].vz))):
                break
            supported += 1
        print(rate,'roof',job.id,'approach',first,'supported',supported,'of',ticks,'end speed',round(states[first+ticks-1].xy,2))
        assert supported == ticks


def mirage(lab, rate):
    # es_ride_after.py's measured arrival. Continue the same uninterrupted run.
    m, j = (14, -14) if rate == 64 else (7, -12)
    u = 2**-14
    c = (m+j/32)*u*rate
    first = Cmd(c*rate/12 + 2**-23)
    ticks = rate//4
    jobs = []
    for speed in (180, 262.5):
        for move in (0, -c*rate/12, 30, -30, 450):
            for side in (-450, 0, 450):
                jobs.append(Job(str(len(jobs)), (744-m*u, -1450, -107.5049),
                                (0, speed, -291.757), [first]+[Cmd(move,side)]*ticks, ticks+1))
    data = lab.run(jobs, quiet=True)
    def riding(s):
        return (not s.on_ground and not s.stuck and abs(s.vz+400/rate)<.001 and
                abs(s.o[2]+108.96875)<.06 and abs(s.v[1])>1)
    lengths = [len(list(takewhile(riding, data[j.id]))) for j in jobs]
    assert all(len(data[j.id]) == ticks+1 for j in jobs)
    print(rate,'Mirage first catches',sum(n>0 for n in lengths),'of',len(jobs),
          'longest uninterrupted run',max(lengths),'of',ticks+1)
    assert max(lengths)>0, data['0'][0]
    jump_exit(lab, rate, jobs[0], data['0'][0])


def jump_exit(lab, rate, approach, first):
    """Replay the whole catch, lift, second catch, landing and jump without teleports."""
    pin = -400/rate
    def press(vx, target):
        delta = target-vx
        wish = max(abs(delta)*rate/12, math.copysign(1,delta)*target)
        return Cmd(min(450., (wish+2**-23)/.34), buttons=IN_DUCK, yaw=180 if delta < 0 else 0)
    def replay(sequences):
        # A previous bot job may still be on the server's crouch cooldown.
        time.sleep(.65)
        return lab.run([Job(key,approach.origin,approach.velocity,cmds,len(cmds),duck_speed=8)
                        for key,cmds in sequences.items()],quiet=True)
    def caught(s):
        return not s.on_ground and not s.stuck and abs(s.vz-pin)<.001 and abs(s.o[2]+108.96875)<.06
    assert caught(first)
    prefix = [approach.cmds[0],press(first.v[0],0)]+[Cmd(buttons=IN_DUCK)]*36
    lift = replay({'lift':prefix})['lift']
    k = next(i for i,s in enumerate(lift) if i>1 and (s.on_ground or s.o[2]<-108.97 or caught(s)))
    # Match the controller's 32-ULP standoff before crossing the edge.
    unit = 2**-14 * rate
    away = -31*unit
    tries = {str(j):prefix[:k-1]+[press(0,away),press(away,(32+j/32)*unit)] for j in range(-16,-4)}
    pins = {key:ss[-1] for key,ss in replay(tries).items() if caught(ss[-1])}
    successes = set()
    for inset in (.25,.05,.01):
        exits = {}
        for key in pins.keys()-successes:
            s = pins[key]
            land = press(s.v[0],(744-s.o[0]+inset)*rate)
            exits[key] = tries[key]+[land,Cmd(buttons=IN_DUCK|IN_JUMP)]
        if not exits:
            break
        successes.update(key for key,ss in replay(exits).items() if caught(ss[0]) and caught(ss[-3])
                         and ss[-2].on_ground and not ss[-1].on_ground and ss[-1].vz>100
                         and min(s.xy for s in ss[-2:])+.001 >= ss[-3].xy)
    print(rate,'second catches',len(pins),'speed-preserving jump exits',len(successes))
    assert pins and len(successes)==len(pins)


def steer(lab, rate):
    # Replay from the original fall each tick so engine state carries over.
    steps = rate//16
    vz = -291.757 + steps*800/rate
    z = -107.5049 - sum((vz-(i+.5)*800/rate)/rate for i in range(steps))
    origin = (744-14*2**-14, -1465, z)
    velocity = (0, 262.5, vz)
    with ExitStack() as stack:
        cases = {}
        # Basic, advanced steering, advanced without steering, steering + Space.
        for mode in (0,1,2,3):
            for yaw in (90,-90,-45):
                proc = stack.enter_context(subprocess.Popen(
                    [ROOT/'build/edge_surf_repeat.exe','--mirage'], stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE, text=True))
                cases[f'{mode}_{yaw}'] = (proc, [], [])
        data = {}
        for t in range(1,steps+2):
            jobs = []
            for name,(proc,cmds,actions) in cases.items():
                state = data[name][-1] if data else None
                o,v = (state.o,state.v) if state else (origin,velocity)
                mode,yaw = name.split('_')
                print(rate,t,mode,yaw,*o,*v,file=proc.stdin,flush=True)
                act,wish,angle = proc.stdout.readline().split()
                actions.append(act)
                cmds.append(Cmd(float(wish),yaw=float(angle)))
                jobs.append(Job(name,origin,velocity,cmds,t))
            data = lab.run(jobs, quiet=True)
        for name,(proc,cmds,actions) in cases.items():
            end = data[name][-1]
            caught = not end.on_ground and abs(end.vz+400/rate)<.001 and abs(end.o[2]+108.96875)<.06
            print(rate,name,''.join(actions), 'catch', caught, 'end',end.o,end.v)
            assert caught
            if not name.startswith('1_'):
                assert end.xy + .001 >= velocity[1]
        assert data['1_-90'][-1].v[1] < data['1_-45'][-1].v[1] < data['1_90'][-1].v[1]


if __name__ == '__main__':
    for rate in (64,128):
        if '--steer' not in sys.argv:
            with Lab(map_name='de_nuke', tickrate=rate, bots=12, port=27039) as lab:
                run(lab,rate)
        with Lab(map_name='de_mirage', tickrate=rate, bots=12, port=27039) as lab:
            if '--steer' not in sys.argv:
                mirage(lab,rate)
            steer(lab,rate)
