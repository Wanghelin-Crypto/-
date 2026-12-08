"""Fixed-length linear sensitivity using the INS filter settings from source."""
import importlib.util
import json
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('rebuild_lqr', ROOT/'chassis_001/simulation/rebuild_lqr.py')
model = importlib.util.module_from_spec(spec)
spec.loader.exec_module(model)
src = (ROOT/'chassis_001/User/APP/chassisR_task.c').read_text(encoding='utf-8-sig')
block = src.split('float Poly_Coefficient[12][4]={',1)[1].split('};',1)[0]
coeff = np.array([float(x) for x in re.findall(r'[-+]?\d+\.\d+',block)]).reshape(12,4)
ins = (ROOT/'chassis_001/User/APP/INS_task.c').read_text(encoding='utf-8-sig')


def settings(name):
    return tuple(float(x) for x in re.search(r'First_Kalman_Init\(&'+name+r',\s*([\d.]+),\s*([\d.]+)',ins).groups())


def alpha(q,r):
    p = (-q+np.sqrt(q*q+4*q*r))/2
    k = (p+q)/(p+q+r)
    return 1-(1-k)**3


def check(qg,rg):
    ap = alpha(*settings('FKfilter_Pitch'))
    ag = alpha(qg,rg)
    av = .003/(.020+.003)
    worst = 0
    count = 0
    for length in np.linspace(.1,.46,37):
        a,b = model.model(length,16.85)
        ad,bd = model.discrete(a,b)
        conversion = np.eye(6)
        conversion[2,0] = conversion[3,1] = length
        feedback = np.zeros((6,9))
        feedback[:3,:6] = conversion[:3]
        for row, ai in zip((3,4,5),(av,ap,ag)):
            feedback[row,:6] = ai*conversion[row]
            feedback[row,row+3] = 1-ai
        for power in (.6,.8,1.):
            scaled = model.firmware_gain(coeff,length) @ np.diag([1,1,power,2.5*power,1,1]) @ feedback
            closed = np.zeros((9,9))
            closed[:6,:6] = ad
            closed[:6] -= bd @ scaled
            closed[6:] = feedback[3:]
            radius = float(max(abs(np.linalg.eigvals(closed))))
            assert radius<1,(length,power,radius)
            worst = max(worst,radius)
            count += 1
    return dict(q=qg,r=rg,cases=count,worst_radius=worst)


if __name__=='__main__':
    report = dict(limitation='Fixed-length linear model; nominal 1 kHz INS and 3 ms control. Excludes recovery, contact, friction, noise, saturation and scheduling jitter. Does not establish hardware improvement.',
                  baseline=check(.0001,.1), candidate=check(*settings('FKfilter_PitchGyro')))
    (ROOT/'diagnostics/standing_20261014/gyro_candidate_model.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
