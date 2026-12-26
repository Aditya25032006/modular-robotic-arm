# SPDX-License-Identifier: GPL-3.0-or-later
from pathlib import Path
import sys,json
P=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(P/'upstream/so101-toolchanger/sim'))
import tcsim as tc
tc.MJCF=P/'upstream/SO-ARM100/Simulation/SO101/so101_new_calib.xml'
# Match the documented build without optional magnets or the obsolete skirt.
import inspect
src=inspect.getsource(tc.G.master)
assert src.count("for i in range(60):")==1
exec(src.replace("for i in range(60):","for i in range(0):"),vars(tc.G))
tc.V4["MAGNET_N"]=0.0
S=tc.make('v4')
frames=[]
def record(c):
    frames.append([c.d.time,*c.q(),*c.d.body('tool').xpos,*c.d.body('tool').xquat])
r=tc.cycle(S,record=record)
r.pop('roll_trace',None)
assert r["ok"],r
print(json.dumps(r,default=float,indent=1))
(P/'evidence/cycle.json').write_text(json.dumps(r,default=float,indent=1))
tc.np.savetxt(P/'evidence/poses.csv',frames,delimiter=',',header='s,pan,lift,elbow,flex,roll,x,y,z,qw,qx,qy,qz')
