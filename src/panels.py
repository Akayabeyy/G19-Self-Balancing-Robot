"""Tk comparison panel; computation runs outside the GUI thread."""
def open_comparison(root, colors):
    import tkinter as tk
    from tkinter import ttk, filedialog
    import queue, threading
    from pathlib import Path
    from comparison import compare, summarize, export, SCENARIOS
    bg,panel,field,line,ink,muted,blue,mint,orange=colors
    win=tk.Toplevel(root)
    win.title('G19 | Kontrolcü karşılaştırması')
    win.configure(bg=bg);win.geometry('980x470');win.minsize(820,410)
    win.columnconfigure(0,weight=1);win.rowconfigure(3,weight=1)
    def label(text,size=10,color=ink,bold=False):
        return tk.Label(win,text=text,bg=bg,fg=color,anchor='w',font=('Segoe UI',size,'bold' if bold else 'normal'))
    label('Kontrol yöntemlerinin karşılaştırması',18,ink,True).grid(row=0,column=0,sticky='ew',padx=20,pady=(15,4))
    label('Her yöntem için 5 tekrar · Aynı senaryo, başlangıç durumu ve tork sınırı',10,muted).grid(row=1,column=0,sticky='ew',padx=20)
    tools=tk.Frame(win,bg=bg);tools.grid(row=2,column=0,sticky='ew',padx=20,pady=12)
    scenario=tk.StringVar(value=SCENARIOS['drag'])
    combo=ttk.Combobox(tools,textvariable=scenario,values=list(SCENARIOS.values()),state='readonly',width=20)
    combo.pack(side='left',padx=(0,8))
    def button(text,cmd):
        return tk.Button(tools,text=text,command=cmd,bg='#224365',fg=ink,relief='flat',padx=12,pady=7,font=('Segoe UI',10,'bold'),activebackground='#33577e',activeforeground=ink)
    cols=('mode','result','angle','xrmse','vend','xend','work','electric','step')
    style=ttk.Style(win);style.theme_use('clam');style.configure('G19.Treeview',rowheight=35,font=('Segoe UI',10),background=panel,fieldbackground=panel,foreground=ink)
    style.configure('G19.Treeview.Heading',font=('Segoe UI',9,'bold'),background='#263b55',foreground=ink,relief='flat')
    table=ttk.Treeview(win,columns=cols,show='headings',height=4,style='G19.Treeview')
    for key,title,width in zip(cols,('Kontrolcü','Dengede','Açı RMS (°)','Konum RMS (cm)','Hız RMS (m/s)','Son hata (cm)','İş (J)','Enerji (J)*','Adım (µs)'),(100,70,95,115,115,100,70,95,90)):
        table.heading(key,text=title);table.column(key,width=width,minwidth=60,anchor='center')
    table.grid(row=3,column=0,sticky='nsew',padx=20)
    message=label('Bir deney senaryosu seçin ve karşılaştırmayı başlatın.',10,muted);message.grid(row=4,column=0,sticky='ew',padx=20,pady=(10,4))
    note=label('Denge sınırı: 45°. *Elektrik enerjisi model tahminidir. Adım süresi tüm simülasyon hesabını kapsar.',9,orange)
    note.grid(row=5,column=0,sticky='ew',padx=20,pady=(0,12))
    result=[];pending=queue.Queue()
    def done():
        try:kind,value=pending.get_nowait()
        except queue.Empty:
            if win.winfo_exists():win.after(80,done)
            return
        start.config(state='normal');combo.config(state='readonly')
        if kind=='error':
            message.config(text=str(value),fg=orange);return
        result[:]=value
        for item in table.get_children():table.delete(item)
        for row in summarize(result):
            values=(('Adaptif LQR' if row['mode']=='ADAPT' else row['mode']),f"{row['success']}/{row['n']}",f"{row['angle']:.2f}",f"{row['position']:.2f}",f"{row['speed']:.3f}",f"{row['end_position']:.2f}",f"{row['work']:.3f}",f"{row['electric']:.3f}",f"{row['step']:.1f}")
            table.insert('', 'end',values=values)
        message.config(text=f"{len(result)} deney tamamlandı. Sayısal değerler beş tekrarın ortalamasıdır.",fg=mint)
        save.config(state='normal')
    def begin():
        selected=next(k for k,v in SCENARIOS.items() if v==scenario.get())
        start.config(state='disabled');save.config(state='disabled');combo.config(state='disabled')
        message.config(text='Deneyler çalışıyor…',fg=muted)
        for item in table.get_children():table.delete(item)
        def work():
            try:pending.put(('ok',compare(selected)))
            except Exception as exc:pending.put(('error',exc))
        threading.Thread(target=work,daemon=True).start()
        win.after(80,done)
    def save_csv():
        if not result:return
        path=filedialog.asksaveasfilename(parent=win,title='Deney sonuçlarını kaydet',defaultextension='.csv',filetypes=[('CSV','*.csv')],initialdir=Path(__file__).resolve().parents[1]/'results',initialfile=f"Karsilastirma_{result[0]['case']}.csv")
        if path:
            export(result,path)
            message.config(text=f'CSV kaydedildi: {Path(path).name}',fg=mint)
    start=button('Deneyi başlat',begin);start.pack(side='left',padx=5)
    save=button('CSV kaydet',save_csv);save.pack(side='left',padx=5);save.config(state='disabled')
    from experiment_panels import open_experiment
    button('İkiz tasarım',lambda:open_experiment(win,colors,'design')).pack(side='left',padx=5)
    button('Gecikme tarama',lambda:open_experiment(win,colors,'delay')).pack(side='left',padx=5)
    return win
