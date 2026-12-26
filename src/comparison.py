"""Independent, repeatable controller comparison and CSV output."""
from robot import trial, CSV_FIELDS, cases, names
import csv
from pathlib import Path
from statistics import mean

MODES=('PID','LQR','ADAPT')
SCENARIOS=dict(zip(cases,names))
def compare(case, seeds=range(19,24)):
    if case not in SCENARIOS:
        raise ValueError(case)
    seeds=tuple(seeds)
    return [dict(zip(CSV_FIELDS,trial(mode,case,seed))) for mode in MODES for seed in seeds]

def summarize(rows):
    result=[]
    for mode in MODES:
        group=[r for r in rows if r['mode']==mode]
        if not group: continue
        avg=lambda name:mean(r[name] for r in group)
        result.append(dict(mode=mode,success=sum(not r['fell'] for r in group),n=len(group),
            angle=avg('angle_rms_deg'), position=avg('x_rms_cm'), speed=avg('v_rms_m_s'),
            end_position=avg('final_position_err_cm'), work=avg('abs_work_J'), electric=avg('estimated_electric_J'), step=avg('step_us'),
            estimate=avg('b_hat_Ns_m'), speed_end=avg('speed_plateau_max_err_m_s') if group[0]['case']=='speed' else None))
    return result

def export(rows,path):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=CSV_FIELDS)
        writer.writeheader();writer.writerows(rows)
    return path
