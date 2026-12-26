"""UI smoke test; exercises controls without requiring manual clicking."""
import tkinter as tk
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from main import demo

def all_widgets(root):
    for w in root.winfo_children():
        yield w
        yield from all_widgets(w)

def by_text(root,cls,query):
    return next(w for w in all_widgets(root) if isinstance(w,cls) and query in str(w.cget('text')))

def wait_until(root,predicate,seconds=15):
    import time
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        root.update()
        if predicate():return
        time.sleep(.02)
    raise AssertionError('GUI operation timed out')

def mainloop(self,*args,**kwargs):
    try:
        self.update()
        by_text(self,tk.Button,'Ayarlar').invoke()
        self.update()
        settings=next(w for w in all_widgets(self) if isinstance(w,tk.Toplevel))
        scales=[w for w in all_widgets(settings) if isinstance(w,tk.Scale)]
        assert len(scales)==4
        for scale,value in zip(scales,[.6,3.,32,0]):scale.set(value)
        by_text(settings,tk.Button,'Uygula').invoke();self.update()
        wait_until(self,lambda:any(isinstance(w,tk.Label) and '0.6 kg / 32 cm' in w.cget('text') for w in all_widgets(self)))
        by_text(self,tk.Button,'Adaptif').invoke()
        wait_until(self,lambda:any(isinstance(w,tk.Label) and '0.6 kg / 32 cm' in w.cget('text') for w in all_widgets(self)))
        assert any(isinstance(w,tk.Label) and '3.00 N·s/m' in w.cget('text') for w in all_widgets(self))
        by_text(self,tk.Button,'Karşılaştır').invoke();self.update()
        comparison=next(w for w in all_widgets(self) if isinstance(w,tk.Toplevel))
        from tkinter import ttk
        combo=next(w for w in all_widgets(comparison) if isinstance(w,ttk.Combobox))
        assert len(combo.cget('values'))==9
        by_text(comparison,tk.Button,'Deneyi ba').invoke()
        compare_table=next(w for w in all_widgets(comparison) if isinstance(w,ttk.Treeview))
        wait_until(self,lambda:len(compare_table.get_children())==3)
        assert all(len(compare_table.item(i,'values'))==9 for i in compare_table.get_children())
        by_text(comparison,tk.Button,'tasar').invoke();self.update()
        design=next(w for w in all_widgets(comparison) if isinstance(w,tk.Toplevel))
        by_text(design,tk.Button,'Deneyi ba').invoke()
        table=next(w for w in all_widgets(design) if isinstance(w,ttk.Treeview))
        wait_until(self,lambda:len(table.get_children())==6)
        assert all(table.item(i,'values')[-1]=='5/5' for i in table.get_children())
        design.destroy()
        by_text(comparison,tk.Button,'Gecikme tarama').invoke();self.update()
        delay=next(w for w in all_widgets(comparison) if isinstance(w,tk.Toplevel))
        by_text(delay,tk.Button,'Deneyi ba').invoke()
        tbl=next(w for w in all_widgets(delay) if isinstance(w,ttk.Treeview))
        wait_until(self,lambda:len(tbl.get_children())==3)
        for i in tbl.get_children():
            row=tbl.item(i,'values');assert row[1:4]==('5/5','5/5','5/5') and row[4:]==('0/5','0/5','0/5'),row
        print('OK: four sliders, load height, 9 scenarios, design table, delay table')
    finally:self.destroy()

if __name__=='__main__':
    tk.Tk.mainloop=mainloop
    demo()

