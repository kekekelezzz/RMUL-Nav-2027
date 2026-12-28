"""Sequential, reproducible ROS tests. All outputs stay in a new results folder."""
import csv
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


def main():
    os.environ.update(ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='95')
    out=Path(tempfile.mkdtemp(prefix='verify-',dir=Path.home()/'rmul_dynamic_build'))
    print('本次记录',out)
    entries=[]
    failed=[]
    cases=[('dynamic_1',[]),('dynamic_2',[]),('dynamic_3',[]),
           ('slow_1',['--slow']),('slow_2',['--slow']),
           ('left',['--clear','--goal','0','2']),
           ('short_sight',['--clear','--sight','1.6']),
           ('first_drive_sim',['--slow','--clear','--goal','0.5','0']),
           ('bench',[]),('bench_edge',['--edge'])]
    for name,opts in cases:
        print(f'[{name}]')
        bench=name.startswith('bench')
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
        writer.writerow(['case','goal_x_m','goal_y_m','error_cm','max_lateral_m','peak_speed_mps',
                         'blocked_stop_s','elapsed_s','trajectory_count','zero_samples_before_wall'])
        writer.writerows(entries)
    if failed: raise SystemExit('未通过 '+', '.join(failed))
    print('PASS verify',len(cases),'组。汇总',out/'summary.csv')


if __name__=='__main__':
    main()
