"""Sequential, reproducible ROS tests. All outputs stay in a new results folder."""
import csv
import argparse
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile


def summarize(trace,log,expected,limit,dynamic):
    with trace.open(encoding='utf-8') as stream:
        rows=list(csv.DictReader(stream))
    assert rows[-1]['state']=='ARRIVED' and float(rows[-1]['speed_mps'])==0
    assert all(float(b['time_s'])>float(a['time_s']) for a,b in zip(rows,rows[1:]))
    speed=max(float(r['speed_mps']) for r in rows)
    assert speed<=limit+.00001
    x,y=expected
    length=math.hypot(x,y)
    lateral=max(abs(x*float(r['left_m'])-y*float(r['forward_m']))/length for r in rows)
    err=math.hypot(x-float(rows[-1]['forward_m']),y-float(rows[-1]['left_m']))
    assert err<.045
    stopped=''
    zeros=''
    if dynamic:
        first_wall=next(i for i,r in enumerate(rows) if r['wall_active']=='1')
        zeros=sum(float(r['speed_mps'])==0 for r in rows[:first_wall])
        print('  封路前零速采样数',zeros)
        # Find the first confirmed stop in the closed interval, then verify
        # all samples up to departure and the new route ID independently.
        i=next(i for i,r in enumerate(rows) if r['wall_active']=='1' and
               r['state']=='STOP / WAIT PATH' and float(r['speed_mps'])==0.)
        j=next(j for j in range(i+1,len(rows)) if float(rows[j]['speed_mps'])>0)
        assert rows[j]['state']=='TRACK' and rows[j]['wall_active']=='0'
        assert int(rows[j]['route'])>int(rows[i]['route']) and lateral>.65
        stopped=round(float(rows[j]['time_s'])-float(rows[i]['time_s']),3)
        reported=float(re.search(r'stopped=([0-9.]+)s',log).group(1))
        assert abs(reported-stopped)<=.06
    else:
        assert lateral<=.08
    print(f'  终点误差 {100*err:.2f} cm，峰值 {speed:.3f} m/s，轨迹 {rows[-1]["route"]} 条')
    return [x,y,round(100*err,2),round(lateral,3),round(speed,3),
            stopped,rows[-1]['time_s'],rows[-1]['route'],zeros]


def summarize_left(trace,opts,log):
    with trace.open(encoding='utf-8') as stream:
        rows=list(csv.DictReader(stream))
    scene='clear' if '--clear' in opts else (
        opts[opts.index('--scene')+1] if '--scene' in opts else 'cross')
    limit=.12 if '--slow' in opts else .48
    times=[float(r['time_s']) for r in rows]
    speed=[float(r['speed_mps']) for r in rows]
    xy=[(float(r['forward_m']),float(r['left_m'])) for r in rows]
    assert all(a<b for a,b in zip(times,times[1:]))
    assert all(v==0 or r['state']=='TRACK' for r,v in zip(rows,speed))
    assert max(speed)<=limit+.00001 and min(speed)>=0.
    assert rows[-1]['state']=='ARRIVED' and speed[-1]==0.
    error=math.dist(xy[-1],(0.,2.))
    assert error<.045
    side=max(abs(x) for x,y in xy)
    distance=sum(math.dist(a,b) for a,b in zip([(0.,0.)]+xy,xy))
    gap=stop=''
    if scene=='clear':
        assert side<.08
    else:
        assert 'PASS forward5 left '+scene in log
        gap=min(float(r['center_m']) for r in rows if r['center_m'])
        assert gap>=.50
        if scene in ('standing','cross'):
            assert side>=.80
            if scene=='standing' or '--slow' in opts:
                assert any(r['goal_unknown']=='1' for r in rows)
                assert sum(r['state']=='TRACK' and r['goal_unknown']=='1' and v>0
                           for r,v in zip(rows,speed))>0
        if scene in ('blocked','release'):
            first=next(i for i,r in enumerate(rows) if r['obstacle']=='1'
                       and r['state']=='STOP / WAIT PATH' and speed[i]==0)
            resumed=next(i for i in range(first+1,len(rows)) if speed[i]>0)
            assert rows[resumed]['obstacle']=='0' and int(rows[resumed]['route'])>int(rows[first]['route'])
            stop=round(times[resumed]-times[first],3)
    print(f'  {scene} 用时 {times[-1]:.2f} s，里程 {distance:.3f} m，'
          f'终点误差 {100*error:.2f} cm，末速 {speed[-1]:.3f} m/s')
    return [scene,limit,round(100*error,2),round(distance,3),round(side,3),gap,
            max(speed),stop,times[-1],rows[-1]['route'],speed[-1]]


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--left',action='store_true')
    left=parser.parse_args().left
    os.environ.update(ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='95')
    out=Path(tempfile.mkdtemp(prefix='left-check-' if left else 'verify-',dir=Path.home()/'rmul_dynamic_build'))
    print('本次记录',out)
    entries=[]
    failed=[]
    cases=[('dynamic_1',[]),('dynamic_2',[]),('dynamic_3',[]),
           ('slow_1',['--slow']),('slow_2',['--slow']),
           ('left',['--clear','--goal','0','2']),
           ('short_sight',['--clear','--sight','1.6']),
           ('first_drive_sim',['--slow','--clear','--goal','0.5','0']),
           ('bench',[]),('bench_edge',['--edge'])]
    if left:
        cases=[('clear',['--slow','--clear']),
               ('cross_fast',[]),
               ('cross_1',['--slow']),('cross_2',['--slow']),('cross_3',['--slow']),
               ('stationary',['--slow','--scene','standing']),
               ('pass',['--slow','--scene','pass']),
               ('pass_fast',['--scene','pass']),
               ('blocked',['--slow','--scene','blocked']),
               ('release',['--slow','--scene','release']),
               ('bench_left',['--left']),('bench_noise',['--left','--noise'])]
    for name,opts in cases:
        print(f'[{name}]')
        bench=name.startswith('bench')
        if name.startswith(('dynamic_','slow_')) or name=='short_sight':
            opts=[*opts,'--goal','5','0']  # Preserve the earlier regression scenes.
        trace=out/(name+'.csv')
        cmd=['test_loopback.py'] if bench else ['forward5.py','--sim','--headless','--trace',str(trace)]
        proc=subprocess.run([sys.executable,'-u',*cmd,*opts],stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT,text=True)
        log=proc.stdout
        (out/(name+'.log')).write_text(log,encoding='utf-8')
        try:
            if proc.returncode or ('PASS BENCH' if bench else 'PASS forward5') not in log:
                raise RuntimeError(f'进程返回 {proc.returncode}')
            if bench:
                print(next(line for line in log.splitlines() if line.startswith('PASS BENCH')))
                continue
            if left:
                entries.append([name,*summarize_left(trace,opts,log)])
                continue
            goal=(5.,0.)
            if '--goal' in opts:
                k=opts.index('--goal')
                goal=tuple(map(float,opts[k+1:k+3]))
            entries.append([name,*summarize(trace,log,goal,.12 if '--slow' in opts else .48,
                                             '--clear' not in opts)])
        except Exception as exc:
            failed.append(name)
            print('FAIL',repr(exc),'\n',log[-1100:])
    with (out/'summary.csv').open('w',encoding='utf-8',newline='') as f:
        writer=csv.writer(f,lineterminator='\n')
        if left:
            writer.writerow(['case','scene','limit_mps','error_cm','path_m','max_abs_forward_m',
                             'min_center_to_box_m','peak_mps','blocked_stop_s','elapsed_s',
                             'trajectory_count','final_mps'])
        else:
            writer.writerow(['case','goal_x_m','goal_y_m','error_cm','max_lateral_m','peak_speed_mps',
                             'blocked_stop_s','elapsed_s','trajectory_count','zero_samples_before_wall'])
        writer.writerows(entries)
    if failed: raise SystemExit('未通过 '+', '.join(failed))
    print('PASS verify',len(cases),'组。汇总',out/'summary.csv')


if __name__=='__main__':
    main()
