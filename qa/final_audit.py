"""Checks physics, linearized feedback, state estimation and saved results.
Standard library only; run after the three experiment commands.
"""
from pathlib import Path
import sys, csv, math, statistics
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from robot import plant, derivative, advance, dot, dt, mass, length, M, J, r, GAINS, K
ROOT=Path(__file__).resolve().parents[1]/'results'
def norm(a):return max(map(abs,a))
def mul(a,b):return [[sum(x*y for x,y in zip(row,col)) for col in zip(*b)] for row in a]
def inf_norm(a):return max(sum(map(abs,row)) for row in a)

def feedback_matrix(drag,k):
    # Independently linearize the actual RK2 nonlinear plant including feedback.
    eps=1e-5
    cols=[]
    for j in range(4):
        s=[eps*(i==j) for i in range(4)]
        negative=[-x for x in s]
        p=advance(s,-dot(k,s),0.,drag)
        q=advance(negative,-dot(k,negative),0.,drag)
        cols.append([(x-y)/(2*eps) for x,y in zip(p,q)])
    return list(map(list,zip(*cols)))

def main():
    # Verify mass matrix and mechanical energy balance independently of simulation trajectories.
    count=0
    for load in (0,.6,1.2):
        for height in (.12,.24,.36):
            total=M+load; h=mass*length+load*height; j=J+load*height**2
            assert total*j-h*h>0
            for drag in (.3,3.,4.):
                for angle in (-.5,0,.5):
                    s=[.1,.22,angle,-.34];u=.18
                    x,v,a,w=s
                    _,dv,_,dw=plant(load,drag,height)(s,u)
                    dE=total*v*dv+j*w*dw+h*(math.cos(a)*(dv*w+v*dw)-math.sin(a)*v*w*w)-9.81*h*math.sin(a)*w
                    expected=u*(v/r-w)-drag*v*v
                    assert abs(dE-expected)<1e-10
                    if not load:assert norm([a-b for a,b in zip(plant(0,drag,height)(s,u),derivative(s,u,drag))])<1e-10
                    count+=1
    print('OK mass matrix and mechanical energy identity',count,'conditions')
    # If ||Acl^n||_infinity < 1, the local discrete-time linear system is Schur stable.
    # This proves local linearized stability for tested matched (no-delay) gains,
    # not global nonlinear stability or stability under arbitrary adaptation.
    for b,k in GAINS:
        a=feedback_matrix(b,k)
        power=[[float(i==j) for j in range(4)] for i in range(4)]
        for n in range(1,4001):
            power=mul(power,a)
            if inf_norm(power)<.9:break
        assert inf_norm(power)<.9,(b,n)
        print(f'OK local feedback stability b={b:.2f}: ||Acl^{n}||inf={inf_norm(power):.4f}')
    with (ROOT/'Deneyler.csv').open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    assert len(rows)==136
    assert len({(x['mode'],x['case'],x['seed']) for x in rows})==136
    healthy=[x for x in rows if x['mode']!='OFF' and x['case']!='delay']
    assert len(healthy)==120 and all(x['fell']=='0' and float(x['seconds'])==10. for x in healthy)
    for mode in ('PID','LQR','ADAPT'):
        subset=[x for x in healthy if x['mode']==mode]
        raw=statistics.mean(float(x['raw_angle_error_rms_deg']) for x in subset)
        est=statistics.mean(float(x['estimated_angle_error_rms_deg']) for x in subset)
        assert est<raw,(mode,raw,est)
        print(f'{mode}: mean per-run angle error RMS: raw={raw:.5f}, estimate={est:.5f} deg')
    with (ROOT/'IleriTahmin.csv').open(encoding='utf-8-sig') as f:fore=list(csv.DictReader(f))
    assert len(fore)==300
    for seed in range(19,24):
        t=[float(x['time_s']) for x in fore if int(x['seed'])==seed]
        assert len(t)==60 and t==sorted(set(t))
    rms=[math.sqrt(statistics.mean((float(x[k])-float(x['observed_v']))**2 for x in fore)) for k in ('fixed_forecast','updated_forecast')]
    print('Forecast RMSE',*rms)
    assert rms[1]<rms[0]
    print('OK final audit')
if __name__=='__main__':main()
