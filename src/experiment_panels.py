"""Additional reproducible experiments, displayed using the existing dark palette."""
def open_experiment(root, colors, kind):
    import tkinter as tk
    from tkinter import ttk, filedialog
    from pathlib import Path
    import threading, queue
    from design_twin import (design_compare, design_summary, delay_sweep, save_csv,
                             DESIGN_FIELDS, DELAY_FIELDS, MODES)
    bg,panel,field,line,ink,muted,blue,mint,orange=colors
    design=kind=='design'
    win=tk.Toplevel(root)
    win.title('G19 | '+('İkiz ile tasarım sınama' if design else 'Sensör gecikmesi taraması'))
    win.geometry('990x510');win.minsize(850,450);win.configure(bg=bg)
    win.columnconfigure(0,weight=1);win.rowconfigure(3,weight=1)
    def label(text,size=10,color=ink,bold=False):
        return tk.Label(win,text=text,bg=bg,fg=color,font=('Segoe UI',size,'bold' if bold else 'normal'),anchor='w',justify='left',wraplength=820)
    label('Dijital ikiz ile kontrol tasarımı' if design else 'Sensör gecikmesine duyarlılık',18,ink,True).grid(row=0,column=0,sticky='ew',padx=20,pady=(14,4))
    label('4 saniyelik ileri tahmin · Aynı başlangıç ve hedef · İki LQR kazancı · 5 tekrar' if design else 'Başlangıç eğimi 5° · Her hücre: 10 saniye dengede kalan deney sayısı / 5',10,muted).grid(row=1,column=0,sticky='ew',padx=20)
    actions=tk.Frame(win,bg=bg);actions.grid(row=2,column=0,sticky='ew',padx=20,pady=12)
    scenario=tk.StringVar(value='Dirençli zemin')
    if design:
        combo=ttk.Combobox(actions,textvariable=scenario,values=['Dirençli zemin','Yük + dirençli zemin'],state='readonly',width=24)
        combo.pack(side='left',padx=(0,8))
    def button(caption,cmd):
        return tk.Button(actions,text=caption,command=cmd,bg='#224365',fg=ink,relief='flat',padx=14,pady=7,font=('Segoe UI',10,'bold'))
    columns=('choice','model','error','peak','work','balance') if design else ('mode','0','20','40','60','80','100')
    heads=('Kontrol tasarımı','Tahmin / ölçüm','Son hata (cm)','Tepe açı (°)','İş (J)','Dengede') if design else ('Kontrolcü','0 ms','20 ms','40 ms','60 ms','80 ms','100 ms')
    widths=(155,170,115,110,100,80) if design else (145,100,100,100,100,100,100)
    style=ttk.Style(win);style.theme_use('clam');style.configure('G19Exp.Treeview',rowheight=34,font=('Segoe UI',10),background=panel,fieldbackground=panel,foreground=ink)
    style.configure('G19Exp.Treeview.Heading',font=('Segoe UI',9,'bold'),background='#263b55',foreground=ink,relief='flat')
    table=ttk.Treeview(win,columns=columns,show='headings',height=6,style='G19Exp.Treeview')
    for col,h,w in zip(columns,heads,widths):table.heading(col,text=h);table.column(col,width=w,minwidth=65,anchor='center')
    table.tag_configure('actual',foreground=mint)
    table.grid(row=3,column=0,sticky='nsew',padx=20)
    message=label('Deneyi başlatın.',10,muted);message.grid(row=4,column=0,sticky='ew',padx=20,pady=(12,4))
    label('Tahmin gelecekteki ölçümleri kullanmaz. Ek yük, tek parametreli direnç kestirimini yanıltabilir.' if design else 'Sonuçlar yalnızca denenen gecikme değerleri ve başlangıç koşulu için geçerlidir.',9,orange).grid(row=5,column=0,sticky='ew',padx=20,pady=(0,12))
    result=[];pending=queue.Queue()
    def finish():
        try:status,data=pending.get_nowait()
        except queue.Empty:
            if win.winfo_exists():win.after(80,finish)
            return
        start.config(state='normal')
        if design:combo.config(state='readonly')
        if status=='error':message.config(text=str(data),fg=orange);return
        result[:]=data
        if design:
            for row in design_summary(data):
                choice='Nominal LQR' if row['choice']=='LQR nominal' else 'Tanımlanan LQR'
                for key,name in [('fixed','Sabit ikiz'),('updated','Güncel ikiz'),('actual','Simülasyon ölçümü')]:
                    vals=(choice,name,f"{row[key+'_end_error_cm']:.3f}",f"{row[key+'_peak_deg']:.2f}",f"{row[key+'_work_J']:.3f}",f"{round(5*(1-row[key+'_fell']))}/5")
                    table.insert('','end',values=vals,tags=('actual',) if key=='actual' else ())
            message.config(text='10 deney tamamlandı. Konum hatası, tepe açısı ve mekanik iş birlikte değerlendirilir.',fg=mint)
        else:
            for mode in MODES:
                vals=['Adaptif LQR' if mode=='ADAPT' else mode]+[f"{sum(not r['fell'] for r in data if r['mode']==mode and r['delay_ms']==ms)}/5" for ms in (0,20,40,60,80,100)]
                table.insert('','end',values=vals)
            message.config(text=f'{len(data)} koşu tamamlandı. Denge kaybı sınırı: 45°.',fg=mint)
        save.config(state='normal')
    def begin():
        case='drag' if scenario.get()=='Dirençli zemin' else 'combined'
        start.config(state='disabled');save.config(state='disabled')
        if design:combo.config(state='disabled')
        for item in table.get_children():table.delete(item)
        message.config(text='Deneyler çalışıyor...',fg=muted)
        def work():
            try:pending.put(('ok',design_compare(case) if design else delay_sweep()))
            except Exception as exc:pending.put(('error',exc))
        threading.Thread(target=work,daemon=True).start();win.after(80,finish)
    def export():
        if not result:return
        path=filedialog.asksaveasfilename(parent=win,defaultextension='.csv',filetypes=[('CSV','*.csv')],initialdir=Path(__file__).resolve().parents[1]/'results',initialfile='IkizTasarim.csv' if design else 'GecikmeTarama.csv')
        if path:
            save_csv(result,DESIGN_FIELDS if design else DELAY_FIELDS,path)
            message.config(text='CSV kaydedildi: '+Path(path).name,fg=mint)
    start=button('Deneyi başlat',begin);start.pack(side='left',padx=5)
    save=button('CSV kaydet',export);save.pack(side='left',padx=5);save.config(state='disabled')
    return win
