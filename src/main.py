"""G19 simulation entry point."""
from robot import Run, tests, clip, dt, r, m, sys
from collections import deque

def motion_status(run, paused):
    x,v,a,w=run.s
    if run.failed(): return 'DENGE KAYBEDİLDİ'
    if paused: return 'DURAKLATILDI'
    if run.mode=='OFF': return 'KONTROL KAPALI'
    if abs(a)>=m.radians(1) or abs(w)>=.1: return 'DENGELENİYOR'
    if run.speed: return 'HIZ TAKİBİ'
    if abs(x-run.goal)>=.02:
        return 'HEDEFE YAKLAŞIYOR' if (run.goal-x)*v>0 else 'KONUM TAKİBİ'
    return 'HEDEFTE' if abs(v)<.02 else 'HEDEF YAKININDA'

def demo():
    import tkinter as tk
    from tkinter import font as tkfont
    bg, panel, field = '#0b1321', '#142235', '#0e1a2b'
    line, ink, muted = '#293d58', '#ebf1fa', '#9aadc4'
    blue, mint, orange = '#509cfa', '#52d8ba', '#ffbd72'
    root=tk.Tk()
    root.title('G19 | İki tekerlekli denge robotu')
    root.configure(bg=bg)
    root.geometry('1260x810')
    root.minsize(970,690)
    root.columnconfigure(0,weight=1)
    root.rowconfigure(2,weight=1)
    run=Run()
    paused=False
    delay_ms=tk.IntVar(value=0)
    show_twin=tk.BooleanVar(value=False)
    plot_kind=tk.StringVar(value="angle")
    # UI state only. All model and controller methods above are unchanged.
    def reset(mode):
        nonlocal run,paused
        load,drag,height=run.load,run.drag,run.load_height
        run=Run(mode,delay=delay_ms.get())
        run.load,run.drag,run.load_height=load,drag,height
        paused=False

    def move(goal,speed):
        run.speed=speed
        if speed==0: run.goal=goal
    def push():
        if not run.failed(): run.s[3]+=.8
    def toggle_load():run.load=0. if run.load>0 else .6
    def toggle_drag():run.drag=.3 if run.drag>.31 else 3.
    def toggle_pause():
        nonlocal paused
        paused=not paused
    def label(parent, text='', size=10, color=ink, bold=False, **kw):
        return tk.Label(parent,text=text,font=('Segoe UI',size,'bold' if bold else 'normal'),
                        bg=parent.cget('bg'),fg=color,anchor='w',**kw)
    def btn(parent, text, command, primary=False):
        return tk.Button(parent,text=text,command=command,font=('Segoe UI',9,'bold'),
                         bg='#224365' if primary else '#263b55',fg=ink,
                         activeforeground=ink,activebackground='#33577e',
                         relief='flat',bd=0,padx=6,pady=8,cursor='hand2')
    top=tk.Frame(root,bg=bg);top.grid(row=0,column=0,sticky='ew',padx=22,pady=(15,10))
    top.columnconfigure(0,weight=1)
    label(top,'G19  |  İki tekerlekli denge robotu',20,ink,True).grid(row=0,column=0,sticky='w')
    label(top,'Robot Tasarımı ve Uygulamaları  ·  Sistem tanımlama ve dijital ikiz',10,muted).grid(row=1,column=0,sticky='w',pady=(3,0))
    status=label(top,'',11,mint,True);status.grid(row=0,column=1,sticky='e')
    clock=label(top,'',10,muted);clock.grid(row=1,column=1,sticky='e')
    metrics=tk.Frame(root,bg=bg);metrics.grid(row=1,column=0,sticky='ew',padx=22,pady=(0,10))
    tiles=[]
    for i,title in enumerate(('Gövde eğimi (°)','Konum / hedef (cm)','Hız / hedef (m/s)','Toplam motor torku','Mutlak mekanik iş')):
        metrics.columnconfigure(i,weight=1,uniform='metric')
        tile=tk.Frame(metrics,bg=panel,highlightbackground=line,highlightthickness=1)
        tile.grid(row=0,column=i,sticky='nsew',padx=(0 if i==0 else 6,0))
        label(tile,title,10,muted).pack(fill='x',padx=12,pady=(10,0))
        val=label(tile,'',17,ink,True);val.pack(fill='x',padx=12,pady=(3,10))
        tiles.append(val)
    main=tk.Frame(root,bg=bg);main.grid(row=2,column=0,sticky='nsew',padx=22)
    main.columnconfigure(0,weight=5,uniform='body')
    main.columnconfigure(1,weight=3,uniform='body')
    main.rowconfigure(0,weight=1)
    scene_panel=tk.Frame(main,bg=panel,highlightbackground=line,highlightthickness=1)
    scene_panel.grid(row=0,column=0,sticky='nsew',padx=(0,8))
    scene_panel.columnconfigure(0,weight=1);scene_panel.rowconfigure(1,weight=1)
    scene_top=tk.Frame(scene_panel,bg=panel);scene_top.grid(row=0,column=0,sticky='ew',padx=15,pady=(8,4))
    label(scene_top,'Robotun hareketi',13,ink,True).pack(side='left')
    tk.Checkbutton(scene_top,text='İkiz görünümü',variable=show_twin,bg=panel,fg=mint,selectcolor=field,activebackground=panel,activeforeground=mint,font=('Segoe UI',9)).pack(side='right')
    scene=tk.Canvas(scene_panel,bg=field,highlightthickness=0,width=10,height=10)
    scene.grid(row=1,column=0,sticky='nsew',padx=10,pady=(0,10))
    scene_caption=label(scene_panel,'Yeşil çizgi hedef konumu gösterir.',10,muted)
    scene_caption.grid(row=2,column=0,sticky='ew',padx=15,pady=(0,10))
    side=tk.Frame(main,bg=panel,highlightbackground=line,highlightthickness=1)
    side.grid(row=0,column=1,sticky='nsew')
    side.columnconfigure(0,weight=1);side.rowconfigure(3,weight=1);side.rowconfigure(5,weight=1)
    label(side,'Dijital ikiz ve sistem tanımlama',13,ink,True).grid(row=0,column=0,sticky='ew',padx=15,pady=(12,7))
    info=tk.Frame(side,bg=panel);info.grid(row=1,column=0,sticky='ew',padx=15)
    info.columnconfigure(1,weight=1)
    readings=[]
    for i,title in enumerate(('Yük / merkez yüksekliği','Gerçek zemin direnci','RLS direnç kestirimi','Kontrol modeli direnci')):
        label(info,title,10,muted).grid(row=i,column=0,sticky='w',pady=3)
        val=label(info,'',11,mint if i==2 else ink,True)
        val.grid(row=i,column=1,sticky='e',pady=3);readings.append(val)
    plot_bar=tk.Frame(side,bg=panel);plot_bar.grid(row=2,column=0,sticky='ew',padx=12,pady=(7,2))
    plot_buttons=[]
    for k,caption in [('angle','Açı'),('pos','Konum'),('speed','Hız'),('drag','Direnç')]:
        b=btn(plot_bar,caption,lambda key=k:plot_kind.set(key))
        b.config(pady=3);b.pack(side='left',fill='x',expand=True,padx=2)
        plot_buttons.append((k,b))
    angle_chart=tk.Canvas(side,bg=field,highlightthickness=0,width=10,height=10)
    angle_chart.grid(row=3,column=0,sticky='nsew',padx=15)
    label(side,'Mutlak hız hatası (mm/s) · Son 100 ms',10,ink,True).grid(row=4,column=0,sticky='ew',padx=15,pady=(10,2))
    errors=tk.Canvas(side,bg=field,highlightthickness=0,width=10,height=10)
    errors.grid(row=5,column=0,sticky='nsew',padx=15)
    tip=label(side,'Direnç kestirimi yeterli hareket olduğunda güncellenir.',9,muted)
    tip.grid(row=6,column=0,sticky='ew',padx=15,pady=(7,10))
    controls=tk.Frame(root,bg=bg);controls.grid(row=3,column=0,sticky='ew',padx=22,pady=(11,7))
    for i,weight in enumerate((3,4,4)):controls.columnconfigure(i,weight=weight,uniform='control')
    groups=[]
    for i,title in enumerate(('KONTROL YÖNTEMİ','HEDEF VE HAREKET','DENEY KOŞULLARI')):
        grp=tk.Frame(controls,bg=panel,highlightbackground=line,highlightthickness=1)
        grp.grid(row=0,column=i,sticky='nsew',padx=(0 if i==0 else 8,0))
        label(grp,title,9,muted,True).pack(fill='x',padx=11,pady=(8,5))
        inside=tk.Frame(grp,bg=panel);inside.pack(fill='both',expand=True,padx=8,pady=(0,8))
        groups.append(inside)
    def put(parent,items,cols):
        result=[]
        for j in range(cols):parent.columnconfigure(j,weight=1,uniform='buttons')
        for n,(name,fn) in enumerate(items):
            b=btn(parent,name,fn);b.grid(row=n//cols,column=n%cols,sticky='ew',padx=3,pady=3)
            result.append(b)
        return result
    mode_buttons=put(groups[0],[('LQR',lambda:reset('LQR')),('PID',lambda:reset('PID')),('Adaptif',lambda:reset('ADAPT')),('Kontrolsüz',lambda:reset('OFF')),('Duraklat',toggle_pause),('Sıfırla',lambda:reset(run.mode))],3)
    move_buttons=put(groups[1],[('−25 cm',lambda:move(-.25,0)),('Merkez',lambda:move(0,0)),('+25 cm',lambda:move(.25,0)),('Geri',lambda:move(0,-.18)),('Dur',lambda:move(run.s[0],0)),('İleri',lambda:move(0,.18))],3)
    exp_buttons=put(groups[2],[('Darbe uygula',push),('Yük +600 g',toggle_load),('Zemin: normal',toggle_drag)],3)
    def settings():
        win=tk.Toplevel(root);win.title('G19 | Deney ayarları');win.configure(bg=panel)
        win.resizable(False,False);win.transient(root)
        label(win,'Deney koşullarını ayarla',15,ink,True).pack(fill='x',padx=18,pady=(15,4))
        vals=[]
        for title,lo,hi,step,value in [('Ek yük (kg)',0,1.2,.1,run.load),('Zemin direnci (Ns/m)',.3,4.,.1,run.drag),('Yük merkezi yüksekliği (cm)',12,36,2,run.load_height*100),('Sensör gecikmesi (ms)',0,150,5,delay_ms.get())]:
            label(win,title,11,muted,True).pack(fill='x',padx=18,pady=(12,0))
            sv=tk.DoubleVar(value=value);vals.append(sv)
            tk.Scale(win,from_=lo,to=hi,resolution=step,orient='horizontal',variable=sv,length=350,bg=panel,fg=ink,
                     troughcolor=field,highlightthickness=0,activebackground='#246f85').pack(fill='x',padx=18)
        label(win,'Gecikme değişikliği deneyi yeniden başlatır.',9,orange).pack(fill='x',padx=18,pady=8)
        def apply():
            load,drag,height,delay=(v.get() for v in vals)
            if int(delay)!=delay_ms.get():
                delay_ms.set(int(delay));reset(run.mode)
            run.load=round(load,2);run.drag=round(drag,2);run.load_height=round(height/100,2)
            win.destroy()
        btn(win,'Uygula',apply,True).pack(fill='x',padx=18,pady=(3,16))
        win.grab_set()
    def toggle_delay():
        load,drag,height=run.load,run.drag,run.load_height
        delay_ms.set(0 if delay_ms.get() else 100)
        reset(run.mode);run.load=load;run.drag=drag;run.load_height=height
    def comparison():
        from panels import open_comparison
        open_comparison(root,(bg,panel,field,line,ink,muted,blue,mint,orange))
    delay_btn=btn(groups[2], 'Gecikme: 0 ms',toggle_delay);delay_btn.grid(row=1,column=0,sticky='ew',padx=3,pady=3)
    btn(groups[2],'Ayarlar',settings).grid(row=1,column=1,sticky='ew',padx=3,pady=3)
    btn(groups[2],'Karşılaştır',comparison).grid(row=1,column=2,sticky='ew',padx=3,pady=3)
    footer=label(root,'Düzlemsel dinamik model  ·  3B görünüm  ·  5 ms hesap adımı  ·  Deney koşulları yeniden başlatmada korunur',9,muted)
    footer.grid(row=4,column=0,sticky='ew',padx=22,pady=(0,7))
    def draw_scene():
        c=scene;c.delete('all')
        W,H=max(c.winfo_width(),1),max(c.winfo_height(),1)
        if W<50 or H<50:return
        x,v,a,w=run.s
        scale=min(W/1.36,H/(.60 + (max(0,run.load_height-.24) if run.load else 0)))
        center=x-clip(x,.28)
        cx,cy=W*.50,H*.80
        def pt(X,Y,Z):
            return (cx+scale*(X-center-.50*Y),
                    cy+scale*(.15*(X-center)+.38*Y-Z))
        def poly(points,fill,outline=''):
            c.create_polygon(*[pt(*p) for p in points],fill=fill,outline=outline)
        lo,hi=center-.60,center+.60
        poly([(lo,-.36,0),(hi,-.36,0),(hi,.36,0),(lo,.36,0)],'#13253a')
        for j in range(m.floor(lo*10),m.ceil(hi*10)+1):
            c.create_line(*pt(j/10,-.36,0),*pt(j/10,.36,0),fill='#29415a')
        for j in range(-3,4):c.create_line(*pt(lo,j/10,0),*pt(hi,j/10,0),fill='#29415a')
        if lo<=run.goal<=hi:
            c.create_line(*pt(run.goal,-.33,0),*pt(run.goal,.33,0),fill=mint,width=3)
        else:
            left_side=run.goal<lo
            c.create_text(12 if left_side else W-12,H*.45,anchor='w' if left_side else 'e',
                          text='← Hedef' if left_side else 'Hedef →',fill=mint,font=('Segoe UI',10,'bold'))
        c.create_oval(*[coord for p in (pt(x-.095,0,.005),pt(x+.095,0,-.012)) for coord in p],fill='#0a1726',outline='')
        def wheel(y):
            def ring(rad,y0):
                return [pt(x+rad*m.sin(t*m.tau/48),y0,.06+rad*m.cos(t*m.tau/48)) for t in range(48)]
            for yy in (y-.017,y+.017):
                c.create_polygon(*ring(.061,yy),fill='#0a101c',outline='#445a73',width=2)
            c.create_polygon(*ring(.046,y+.019),fill='#334b63',outline='#9aacc2',width=2)
            for i in range(5):
                angle=x/r+i*m.tau/5
                c.create_line(*pt(x+.013*m.sin(angle),y+.020,.06+.013*m.cos(angle)),
                              *pt(x+.040*m.sin(angle),y+.020,.06+.040*m.cos(angle)),fill='#8a9bb2',width=3)
            c.create_polygon(*ring(.012,y+.021),fill='#c7d4e4',outline='')
            c.create_line(*pt(x+.048*m.sin(x/r),y+.022,.06+.048*m.cos(x/r)),
                          *pt(x+.059*m.sin(x/r),y+.022,.06+.059*m.cos(x/r)),fill=mint,width=3)
        def corner(l,y,h):return pt(x+l*m.cos(a)+h*m.sin(a),y,.06+h*m.cos(a)-l*m.sin(a))
        def box(z1,z2,d,halfwidth,colors):
            for face,col in zip([[(d,-halfwidth,z1),(d,halfwidth,z1),(d,halfwidth,z2),(d,-halfwidth,z2)],
                                  [(-d,halfwidth,z1),(d,halfwidth,z1),(d,halfwidth,z2),(-d,halfwidth,z2)],
                                  [(-d,-halfwidth,z2),(d,-halfwidth,z2),(d,halfwidth,z2),(-d,halfwidth,z2)]],colors):
                c.create_polygon(*[corner(*p) for p in face],fill=col,outline='#14283e',width=1)
        wheel(-.11)
        box(.0,.075,.053,.088,['#253c55','#38526f','#7188a1'])
        box(.075,.31,.047,.081,['#245188','#377ed0','#88baff'])
        # Robot front detail and status LEDs.
        c.create_polygon(*[corner(.048,y,h) for y,h in [(-.065,.235),(.065,.235),(.065,.295),(-.065,.295)]],
                         fill='#12253a',outline='#526e8d')
        for y in (-.038,.0,.038):
            p=corner(.049,y,.267)
            rr=max(2,scale*.004)
            c.create_oval(p[0]-rr,p[1]-rr,p[0]+rr,p[1]+rr,fill=mint if not run.failed() else orange,outline='')
        if run.load:
            h=run.load_height
            box(h-.03,h+.03,.055,.095,['#aa661d','#dd9239','#ffd28c'])
        wheel(.11)
        if show_twin.get() and run.twin_snapshot is not None:
            _,_,q,z=run.twin_snapshot
            tx,_,ta,_=q
            pts=[pt(tx+.06*m.sin(t*m.tau/36),.135,.06+.06*m.cos(t*m.tau/36)) for t in range(37)]
            c.create_line(*pts,fill=mint,width=2,dash=(5,3))
            def tc(l,h):return pt(tx+l*m.cos(ta)+h*m.sin(ta),.135,.06+h*m.cos(ta)-l*m.sin(ta))
            c.create_line(*[tc(l,h) for l,h in [(-.05,.0),(-.05,.31),(.05,.31),(.05,0),(-.05,0)]],fill=mint,width=2,dash=(5,3))
            c.create_text(W/2,14,text='Kesikli çizgi: güncel ikiz',anchor='n',fill=mint,font=('Segoe UI',9))
        # The footer identifies the type of visualization.
        # Payload is reported in the adjacent data panel.
        c.create_text(14,H-12,text=f'Hedef: {metric(100*run.goal,0)} cm  /  Konum: {metric(100*x,1)} cm',anchor='sw',fill=ink,font=('Segoe UI',10))
    def draw_angle():
        c=angle_chart;c.delete('all')
        W,H=c.winfo_width(),c.winfo_height()
        if W<80 or H<42:return
        kind=plot_kind.get()
        values=list(run.telemetry)
        configs={'angle':([(0,mint,'Açı')],10,'°'), 'pos':([(1,mint,'Konum'),(2,blue,'Hedef')],30,' cm'),
                 'speed':([(3,mint,'Hız'),(4,blue,'Hedef')],.2,' m/s'),
                 'drag':([(5,mint,'RLS'),(6,blue,'Gerçek'),(7,orange,'Kontrol')],4,' N·s/m')}
        series,minimum,unit=configs[kind]
        if kind=='drag' and run.mode!='ADAPT':series=series[:2]
        for key,b in plot_buttons:b.config(bg='#246f85' if key==kind else '#263b55')
        left,right,top,bottom=(64 if kind=='drag' else 52),W-10,23,H-20
        if bottom<=top:return
        for j,(_,color,name) in enumerate(series):
            xx=10+j*(W-15)/len(series)
            c.create_line(xx,10,xx+12,10,fill=color,width=2)
            c.create_text(xx+16,10,text=name,anchor='w',fill=color,font=('Segoe UI',8))
        peak=max([abs(row[k]) for row in values for k,_,_ in series],default=0)
        limit=max(minimum,peak*1.10)
        low=0 if kind=='drag' else -limit
        def py(val):return top+(limit-val)/(limit-low)*(bottom-top)
        for val in (low,(limit+low)/2,limit):
            y=py(val)
            c.create_line(left,y,right,y,fill=line,dash=(3,4))
            c.create_text(left-4,y,text=(f'{val:.2f}' if kind=='speed' else f'{val:.1f}')+unit,anchor='e',fill=muted,font=('Segoe UI',8))
        c.create_text(left,H-3,text='-7,5 s',anchor='sw',fill=muted,font=('Segoe UI',8))
        c.create_text(right,H-3,text='şimdi',anchor='se',fill=muted,font=('Segoe UI',8))
        if len(values)>1:
            for j,(idx,col,name) in enumerate(series):
                pts=[(right-(len(values)-1-i)*(right-left)/299,py(row[idx])) for i,row in enumerate(values)]
                c.create_line(*pts,fill=col,width=2,dash=(4,3) if j else ())
    def draw_errors():
        c=errors;c.delete('all')
        W,H=c.winfo_width(),c.winfo_height()
        if W<80 or H<20:return
        latest=getattr(run,'latest',None)
        if latest is None:
            c.create_text(W/2,H/2,text='İlk ölçümler bekleniyor…',fill=muted,font=('Segoe UI',9))
            return
        values=[abs(e)*1000 for e in latest]
        if H<40 or W<250:
            c.create_text(W/2,H/2,text=f'Sabit {values[0]:.1f}   ·   Güncel {values[1]:.1f}',fill=ink,font=('Segoe UI',9))
            return
        # Both bars use the same instantaneous scale, with a 1 mm/s floor.
        limit=max(1.,*values)
        for j,(title,col,value) in enumerate(zip(('Sabit','Güncel'),(blue,mint),values)):
            y=(j+.5)*H/2
            c.create_text(9,y,text=title,anchor='w',fill=col,font=('Segoe UI',9,'bold'))
            c.create_text(W-9,y,text=f'{value:.1f}',anchor='e',fill=ink,font=('Segoe UI',9))
            left,right=85,W-85
            c.create_rectangle(left,y-4,right,y+4,fill=line,outline='')
            if value>=.05:
                c.create_rectangle(left,y-4,left+(right-left)*value/limit,y+4,fill=col,outline='')
    def metric(value,digits):
        if round(value,digits)==0:
            return f'{0:.{digits}f}'
        return f'{value:+.{digits}f}'
    def frame():
        if not paused:
            for _ in range(4):run.tick()
        x,v,a,w=run.s
        status_text=motion_status(run,paused)
        status.config(text=status_text,fg=mint if status_text=='HEDEFTE' else orange if run.failed() or paused or run.mode=='OFF' else blue)
        clock.config(text=f'{ {"ADAPT":"Adaptif LQR","OFF":"Kontrolsüz"}.get(run.mode,run.mode)}   ·   {run.i*dt:.1f} s   ·   {(len(run.queue)-1)*5} ms gecikme')
        for val,msg in zip(tiles,(f'{metric(m.degrees(a),2)}°',f'{metric(100*x,1)} / {metric(100*run.goal,0)} cm',f'{metric(v,2)} / {metric(run.speed,2)}',f'{metric(run.u,2)} N·m',f'{run.energy:.3f} J')):
            val.config(text=msg)
        for val,msg in zip(readings,(f'{run.load:.1f} kg / {run.load_height*100:.0f} cm' if run.load else '0.0 kg',f'{run.drag:.2f} N·s/m',f'{run.b:.2f} N·s/m',f'{run.b_control:.2f} N·s/m' if run.mode=='ADAPT' else '0.30 N·s/m' if run.mode=='LQR' else 'Sabit PID' if run.mode=='PID' else 'Kapalı')):
            val.config(text=msg)
        tip.config(text='Ek yük, RLS direnç kestiriminde sapmaya yol açabilir.' if run.load else 'Direnç kestirimi yeterli hareket olduğunda güncellenir.',fg=orange if run.load else muted)
        scene_caption.config(text='Denge sınırı (45°) aşıldı. Deneyi yeniden başlatın.' if run.failed() else ('Yeşil: hedef konum · Kesikli: güncel ikiz' if show_twin.get() else f'Hedefe uzaklık: {100*abs(run.goal-x):.1f} cm   ·   Yeşil işaret hedefi gösterir.'),fg=orange if run.failed() else muted)
        for b,mode in zip(mode_buttons,('LQR','PID','ADAPT','OFF')):
            b.config(bg='#246f85' if run.mode==mode else '#263b55')
        mode_buttons[4].config(text='Devam et' if paused else 'Duraklat')
        exp_buttons[1].config(text='Yükü kaldır' if run.load else 'Yük +600 g',bg='#6a4b32' if run.load else '#263b55')
        exp_buttons[2].config(text='Zemin: dirençli' if run.drag>.31 else 'Zemin: normal',bg='#246f85' if run.drag>.31 else '#263b55')
        delay_btn.config(text=f'Gecikme: {delay_ms.get()} ms',bg='#6a4b32' if delay_ms.get() else '#263b55')
        draw_scene();draw_angle();draw_errors()
        root.after(20,frame)
    root.after(0,frame)
    root.mainloop()

if __name__=='__main__':
    if '--test' in sys.argv:tests()
    else:demo()




