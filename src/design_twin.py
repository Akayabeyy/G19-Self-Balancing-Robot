"""Prospective twin design experiment and sensor-delay sweep.
Predictions use only the state estimate, identified drag, and planned target.
The nonlinear plant is used exclusively for independent validation.
"""
import csv
import copy
import math
from pathlib import Path
from statistics import mean
from robot import Run, K, lqr, dt, r, clip, dot, predict, trial

ROOT=Path(__file__).resolve().parents[1]/'results'
SEEDS=range(19,24)
MODES=('PID','LQR','ADAPT')
HORIZON=800 # four seconds, 5 ms steps
DESIGN_FIELDS=['case','seed','choice','estimated_drag','design_drag','target_m',
    'fixed_end_error_cm','updated_end_error_cm','actual_end_error_cm',
    'fixed_peak_deg','updated_peak_deg','actual_peak_deg',
    'fixed_work_J','updated_work_J','actual_work_J',
    'fixed_fell','updated_fell','actual_fell']
DELAY_FIELDS=['mode','seed','delay_ms','seconds','fell','peak_deg','final_angle_deg','abs_work_J','step_us']

def prospective(z,k,b,target):
    """Roll out an independent linear twin under a proposed controller."""
    s=z[:]
    peak=abs(math.degrees(s[2]))
    work=0.0
    for _ in range(HORIZON):
        u=clip(-dot(k,[s[0]-target,*s[1:]]),1.2)
        q=predict(s,u,b)
        work+=abs(u*((s[1]+q[1])/(2*r)-(s[3]+q[3])/2))*dt
        s=q
        peak=max(peak,abs(math.degrees(s[2])))
        if peak>=45:break
    return abs(s[0]-target)*100,peak,work,int(peak>=45)

def observed(snapshot,k,target):
    """Same initial plant and sensor RNG for each proposed design."""
    run=copy.deepcopy(snapshot)
    run.mode='LQR'
    run.k=k
    run.goal=target
    run.speed=0.
    peak=abs(math.degrees(run.s[2]))
    before=run.energy
    for _ in range(HORIZON):
        run.tick()
        peak=max(peak,abs(math.degrees(run.s[2])))
        if run.failed():break
    return abs(run.s[0]-target)*100,peak,run.energy-before,int(run.failed())

def design_trial(seed,case='drag'):
    if case not in ('drag','combined'):raise ValueError(case)
    # Calibration is finished before planning; never read the real plant
    # coefficient from the snapshot to set either model or its gain.
    run=Run('LQR',seed)
    for i in range(1200):
        if i==400:
            run.drag=3.
            if case=='combined':run.load=.6
            run.goal=.25
        run.tick()
    if run.failed():raise RuntimeError('Calibration lost balance')
    b=max(.3,min(4.,run.b))
    target=-.25
    # The latest estimate is from the previous integration instant.
    # Propagate one step using the already applied command.
    z=predict(run.z,run.u,b)
    results=[]
    for name,design_b,k in [('LQR nominal',.3,K),('LQR identified',b,lqr(b))]:
        fixed=prospective(z,k,.3,target)
        updated=prospective(z,k,b,target)
        actual=observed(run,k,target)
        vals=[case,seed,name,run.b,design_b,target]
        vals.extend(x for trio in zip(fixed,updated,actual) for x in trio)
        results.append(dict(zip(DESIGN_FIELDS,vals)))
    return results

def design_compare(case='drag',seeds=SEEDS):
    return [row for seed in seeds for row in design_trial(seed,case)]

def design_summary(rows):
    fields=DESIGN_FIELDS[6:]
    return [dict(choice=choice,**{k:mean(x[k] for x in rows if x['choice']==choice) for k in fields})
            for choice in ('LQR nominal','LQR identified')]

def delay_sweep(seeds=SEEDS):
    rows=[]
    for delay in (0,20,40,60,80,100):
        for mode in MODES:
            for seed in seeds:
                t=trial(mode,'delay',seed,delay_override=delay)
                rows.append(dict(zip(DELAY_FIELDS,[mode,seed,delay,t[3],t[4],t[6],t[16],t[9],t[17]])))
    return rows

def save_csv(rows,fields,path):
    path=Path(path);path.parent.mkdir(exist_ok=True,parents=True)
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)

def main():
    rows=[row for case in ('drag','combined') for row in design_compare(case)]
    save_csv(rows,DESIGN_FIELDS,ROOT/'IkizTasarim.csv')
    for case in ('drag','combined'):
        group=[x for x in rows if x['case']==case]
        print(case)
        for x in design_summary(group):print(x)
    sweep=delay_sweep()
    save_csv(sweep,DELAY_FIELDS,ROOT/'GecikmeTarama.csv')
    for delay in (0,20,40,60,80,100):
        print('Delay',delay,[(mode,sum(not x['fell'] for x in sweep if x['mode']==mode and x['delay_ms']==delay)) for mode in MODES])
    assert len(rows)==20 and len(sweep)==90
    assert all(not x['actual_fell'] for x in rows)
    assert all(not x['fell'] for x in sweep if x['delay_ms']==0)
    assert all(x['fell'] for x in sweep if x['delay_ms']==100)
    unloaded=[x for x in rows if x['case']=='drag']
    assert all(abs(x['estimated_drag']-3)<.1 for x in unloaded)
    # Compare predictions against observed nonlinear simulations, not each other.
    def mae(key):return mean(abs(x[key]-x['actual_end_error_cm']) for x in unloaded)
    print('End error MAE [cm] fixed/updated:',mae('fixed_end_error_cm'),mae('updated_end_error_cm'))
    assert mae('updated_end_error_cm')<mae('fixed_end_error_cm')
    print('OK 20 twin design + 90 delay runs')
if __name__=='__main__':main()
