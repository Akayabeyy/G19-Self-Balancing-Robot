"""Causal 100 ms forecast with a known constant LQR control law."""
from robot import Run, K, predict, dot, clip, dt
from pathlib import Path
import csv, math, statistics
def forecast(z, b, goal):
    q=z[:]
    for _ in range(20):
        u=clip(-dot(K,[q[0]-goal,*q[1:]]),1.2)
        q=predict(q,u,b)
    return q[1]
def experiment(seed):
    run=Run('LQR',seed)
    pending=None
    rows=[]
    for i in range(2000):
        if i==400:run.drag=3;run.goal=.25;pending=None
        if i==1200:run.goal=-.25;pending=None
        if pending and i==pending[0]:
            _,fixed,updated=pending
            if i>=800:rows.append((seed,i*dt,run.s[1],fixed,updated))
            pending=None
        run.tick()
        # tick samples state at i*dt before integrating to (i+1)*dt.
        # Forecast from that exact timestamp and compare to i+20.
        if i%20==0 and i+20<=2000:
            pending=(i+20,forecast(run.z,.3,run.goal),forecast(run.z,run.b,run.goal))
    if pending and pending[0]==2000:
        _,fixed,updated=pending
        rows.append((seed,2000*dt,run.s[1],fixed,updated))
    return rows
if __name__=='__main__':
    rows=[row for seed in range(19,24) for row in experiment(seed)]
    path=Path(__file__).resolve().parents[1]/'results'/'IleriTahmin.csv'
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f);w.writerow(['seed','time_s','observed_v','fixed_forecast','updated_forecast']);w.writerows(rows)
    for j in (3,4):
        print(j,math.sqrt(statistics.mean((r[j]-r[2])**2 for r in rows)))
    print('Forecast samples:',len(rows))
    assert sum((r[4]-r[2])**2 for r in rows)<sum((r[3]-r[2])**2 for r in rows)
