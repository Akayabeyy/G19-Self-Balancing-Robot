"""G19 | python main.py or python main.py --test"""
import math as m
import sys

# SI birimleri. Gövde 2 kg, tekerlekler 2 x 0.15 kg, yarıçap 6 cm.
# x ileri, theta öne eğim. u iki motorun toplam torku.
dt = .005
r, mass, length = .06, 2., .16
# Illustrative motor constants (not measured hardware): two identical motors.
MOTOR_KT, MOTOR_R = .12, .6
M = mass + 1.5*.30  # dolu disklerin dönme ataleti dahil
J = mass*(.30**2+.10**2)/12 + mass*length**2
def derivative(s,u,drag=0.):
    x,v,a,w = s
    b = mass*length*m.cos(a)
    f = u/r + mass*length*w*w*m.sin(a)-drag*v
    g = mass*9.81*length*m.sin(a)-u
    det = M*J-b*b
    return [v,(J*f-b*g)/det,w,(M*g-b*f)/det]

def step(s,u,drag=0.):
    # Sabit motor komutuyla dördüncü dereceden Runge-Kutta
    def shifted(k,h):
        return [x+h*y for x,y in zip(s,k)]
    k1=derivative(s,u,drag)
    k2=derivative(shifted(k1,dt/2),u,drag)
    k3=derivative(shifted(k2,dt/2),u,drag)
    k4=derivative(shifted(k3,dt),u,drag)
    return [x+dt*(a+2*b+2*c+d)/6 for x,a,b,c,d in zip(s,k1,k2,k3,k4)]

def dot(x,y):
    return sum(a*b for a,b in zip(x,y))

def lqr(drag=0.):
    # Dik denge etrafında ayrık A sütunları ve B. Riccati yinelemesi.
    e=1e-6
    I=range(4)
    A=[[z/e for z in step([e*(i==j) for i in I],0,drag)] for j in I]
    B=[z/e for z in step([0]*4,e,drag)]
    Q=[6,2,80,3]
    P=[[0.]*4 for i in I]
    for _ in range(4000):
        PA=[[dot(row,col) for row in P] for col in A]
        den=1+dot(B,[dot(row,B) for row in P])
        K=[dot(B,col)/den for col in PA]
        new=[[Q[i]*(i==j)+dot(A[i],PA[j])-den*K[i]*K[j] for j in I] for i in I]
        new=[[(new[i][j]+new[j][i])/2 for j in I] for i in I]
        if max(abs(new[i][j]-P[i][j]) for i in I for j in I)<1e-8:
            return K
        P=new
    raise ArithmeticError('Riccati yakınsamadı')

K=lqr(.3)
# Precomputed gain schedule; no Riccati solve during a control step.
GAINS=[(b,lqr(b)) for b in (.3,1.,2.,3.,4.)]

import random, csv, pathlib, statistics
from collections import deque
from functools import lru_cache

@lru_cache(None)
def plant(load,drag,height=.24):
    # Point payload at configurable height above the wheel axis.
    h=mass*length+load*height
    j=J+load*height**2
    total=M+load
    def rhs(s,u):
        x,v,a,w=s
        b=h*m.cos(a)
        f=u/r+h*w*w*m.sin(a)-drag*v
        g=h*9.81*m.sin(a)-u
        D=total*j-b*b
        return [v,(j*f-b*g)/D,w,(total*g-b*f)/D]
    return rhs

def advance(s,u,load,drag,height=.24):
    rhs=plant(load,drag,height)
    k=rhs(s,u)
    return [x+dt*y for x,y in zip(s,rhs([x+dt*y/2 for x,y in zip(s,k)],u))]

def predict(s,u,b):
    # Ayrı, küçük açılı doğrusal ikiz. Yük hakkında bilgi almaz.
    x,v,a,w=s
    h=mass*length
    D=M*J-h*h
    f=u/r-b*v
    g=9.81*h*a-u
    dv=(J*f-h*g)/D
    dw=(M*g-h*f)/D
    return [x+dt*(v+dt*dv/2),v+dt*dv,a+dt*(w+dt*dw/2),w+dt*dw]

def clip(x,b): return max(-b,min(b,x))
class Run:
    def __init__(self,mode='LQR',seed=19,delay=0):
        self.mode=mode
        self.rng=random.Random(seed)
        self.s=[0.,0.,m.radians(5),0.]
        self.z=self.s[:]
        self.queue=deque([self.z]*(delay//5+1),maxlen=delay//5+1)
        self.commands=deque([0.]*(delay//5))
        self.load=0
        self.load_height=.24
        self.drag=.3
        self.b=.3
        self.b_control=.3
        self.k=GAINS[0][1]
        self.updates=0
        self.P=1000
        self.i=self.goal=self.speed=self.integral=self.energy=0
        self.electric_energy=0.
        self.angle_raw_sq=self.angle_est_sq=0.
        self.angle_samples=0
        self.last=None
        self.hist=deque(maxlen=21)
        self.err=None
        self.trace=deque(maxlen=300)
        self.telemetry=deque(maxlen=300)
        self.twin_snapshot=None
        self.u=0
    def failed(self): return abs(self.s[2])>=m.pi/4
    def tick(self):
        if self.failed(): return
        x,v,a,w=self.s
        gyro=w+self.rng.gauss(0,.001)
        tilt=a+self.rng.gauss(0,.0015)
        angle=.98*(self.z[2]+dt*(gyro+self.z[3])/2)+.02*tilt
        # Compare the synchronous raw sensor and estimate to simulation truth.
        # Truth is used only for metrics, not as an estimator/controller input.
        self.angle_raw_sq+=(tilt-a)**2
        self.angle_est_sq+=(angle-a)**2
        self.angle_samples+=1
        self.z=[x,v,angle,gyro] # ideal encoder and noisy tilt/gyro
        self.queue.append(self.z)
        z=self.queue[0]
        if self.last:
            old,u=self.last
            # Horiz. momentum difference / dt = torque/r - b*v
            phi=(z[1]+old[1])/2
            y=u/r-(M*(z[1]-old[1])+mass*length*(m.cos(z[2])*z[3]-m.cos(old[2])*old[3]))/dt
            if abs(phi)>.035:
                gain=self.P*phi/(.985+phi*phi*self.P)
                self.b=max(0,min(8,self.b+gain*(y-phi*self.b)))
                self.P=(1-gain*phi)*self.P/.985
        self.goal+=self.speed*dt
        pos=z[0]-self.goal
        vel=z[1]-self.speed
        if self.mode=='LQR':
            raw=-dot(self.k,[pos,vel,z[2],z[3]])
        elif self.mode=='ADAPT':
            # Rate limit and bound model updates. No access to plant parameters.
            if abs(z[2])<.15 and abs(z[1])>.035 and self.P<20:
                desired=max(.3,min(4.,self.b))
                previous=self.b_control
                self.b_control+=clip(desired-self.b_control,.01)
                self.updates+=int(abs(previous-self.b_control)>1e-9)
            for (b0,k0),(b1,k1) in zip(GAINS,GAINS[1:]):
                if self.b_control<=b1:
                    t=(self.b_control-b0)/(b1-b0)
                    self.k=[(1-t)*a+t*b for a,b in zip(k0,k1)]
                    break
            raw=-dot(self.k,[pos,vel,z[2],z[3]])
        elif self.mode=='PID':
            # Outer PD position loop, inner PID tilt loop
            e=z[2]+clip(.12*pos+.19*vel,.12)
            self.integral=clip(self.integral+dt*e,.04)
            raw=8*e+1.35*z[3]+.8*self.integral
        else: raw=0
        self.u=clip(raw,1.2)
        self.commands.append(self.u)
        aligned=self.commands.popleft()
        self.hist.append((z,aligned,self.b))
        self.err=None
        if len(self.hist)==21 and self.i%20==0:
            seq=list(self.hist)
            p=q=seq[0][0]
            for _,u,_ in seq[:-1]:
                p=predict(p,u,.3)
                q=predict(q,u,seq[0][2])
            self.err=(p[1]-z[1],q[1]-z[1])
            self.latest=self.err
            self.twin_snapshot=(self.i*dt,tuple(p),tuple(q),tuple(z))
        self.last=z,aligned
        self.s=advance(self.s,self.u,self.load,self.drag,self.load_height)
        power=self.u*((v+self.s[1])/(2*r)-(w+self.s[3])/2)
        self.energy+=abs(power)*dt
        # Non-regenerative input estimate: positive shaft power + copper loss.
        current=self.u/(2*MOTOR_KT)
        self.electric_energy+=(max(0.,power)+2*MOTOR_R*current**2)*dt
        self.i+=1
        if self.i%5==0:
            self.trace.append(m.degrees(self.s[2]))
            self.telemetry.append((m.degrees(self.s[2]),100*self.s[0],100*self.goal,self.s[1],self.speed,self.b,self.drag,self.b_control))

def trial(mode,case,seed,delay_override=None):
    delay=(100 if case=='delay' else 0) if delay_override is None else delay_override
    run=Run(mode,seed,delay)
    angles=[]; errors=[]; speeds=[]; twins=[]; speed_plateaus=[]
    recovery=None;stable_steps=0
    from time import perf_counter
    t0=perf_counter()
    for i in range(2000):
        if i==400:
            if case=='push':run.s[3]+=.8
            if case in ('load','combined','distribution'):run.load=.6
            if case=='distribution':run.load_height=.12
            if case in ('drag','combined'):run.drag=3.
        if case=='distribution' and i==1200:run.load_height=.32
        if case=='speed':
            if i==400:run.speed=.18
            if i==1000:run.speed=-.18
            if i==1600:run.speed=0
        elif case in ('position','drag','load','combined','distribution'):
            if i in (400,1200):run.goal=.25 if i==400 else -.25
        run.tick()
        angles.append(m.degrees(run.s[2]))
        errors.append(100*(run.s[0]-run.goal))
        speeds.append(run.s[1]-run.speed)
        if case=='speed' and i in (999,1599,1999):speed_plateaus.append(abs(speeds[-1]))
        if run.err and i>=800:twins.append(run.err)
        if case=='push' and i>=400:
            stable=abs(run.s[2])<m.radians(1) and abs(run.s[3])<.1 and abs(run.s[0]-run.goal)<.02
            stable_steps=stable_steps+1 if stable else 0
            if stable_steps>=50 and recovery is None:recovery=(i-400-49+1)*dt
        if run.failed():break
    def rms(xs):return m.sqrt(statistics.mean(x*x for x in xs))
    return [mode,case,seed,run.i*dt,int(run.failed()),rms(angles),max(map(abs,angles)),rms(errors),rms(speeds),run.energy,run.b,*([rms(t) for t in zip(*twins)] if twins else ['','']),run.b_control,run.updates,abs(run.s[0]-run.goal)*100,abs(m.degrees(run.s[2])),(perf_counter()-t0)*1e6/max(1,run.i),max(speed_plateaus) if speed_plateaus else '',run.electric_energy,recovery if recovery is not None else '',m.degrees(m.sqrt(run.angle_raw_sq/max(1,run.angle_samples))),m.degrees(m.sqrt(run.angle_est_sq/max(1,run.angle_samples)))]
cases=['balance','position','speed','push','load','drag','combined','distribution','delay']

names=['Denge','Konum','Hız','Darbe','Ek yük','Zemin','Yük + zemin','Kütle dağılımı','Gecikme']
CSV_FIELDS='mode case seed seconds fell angle_rms_deg peak_deg x_rms_cm v_rms_m_s abs_work_J b_hat_Ns_m fixed_v_rms updated_v_rms b_control gain_updates final_position_err_cm final_angle_deg step_us speed_plateau_max_err_m_s estimated_electric_J push_recovery_s raw_angle_error_rms_deg estimated_angle_error_rms_deg'.split()

def tests():
    rows=[trial(mode,c,seed) for mode in ('PID','LQR','ADAPT') for c in cases for seed in range(19,24)]
    rows.append(trial('OFF','balance',19))
    (pathlib.Path(__file__).resolve().parents[1]/'results').mkdir(exist_ok=True)
    with open(pathlib.Path(__file__).resolve().parents[1]/'results'/'Deneyler.csv','w',encoding='utf-8-sig',newline='') as f:
        out=csv.writer(f)
        out.writerow(CSV_FIELDS)
        out.writerows(rows)
    for m0 in ('PID','LQR','ADAPT'):
        for c in cases:
            group=[row for row in rows if row[:2]==[m0,c]]
            print(m0,c,*[round(statistics.mean(col),5) for col in list(zip(*group))[3:] if '' not in col])
            assert all(row[4]==int(c=='delay') for row in group)
            if c!='delay':
                assert all(row[16]<1.0 for row in group), (m0,c,'final angle')
            if c in ('balance','position','push','load','drag','combined','distribution'):
                assert all(row[15]<4.0 for row in group), (m0,c,'final position')
            if c=='speed':
                assert all(row[18]<.06 for row in group), (m0,c,'speed tracking')
            if c=='push': assert all(row[20]!='' for row in group)
            if c=='drag':
                assert all(abs(row[10]-3)<.1 and row[12]<row[11] for row in group)
                if m0=='ADAPT': assert all(abs(row[13]-3)<.1 and row[14]>0 for row in group)
    assert rows[-1][4]
    print('OK',len(rows))

