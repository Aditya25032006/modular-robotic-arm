"""Record the first frame of each inspection camera on each lock event."""
from pathlib import Path
import time
import sys
import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image

log=Path(sys.argv[1])
folder=Path(sys.argv[2])
folder.mkdir(exist_ok=True,parents=True)
node=Node()
seen=set()
started={}

def capture(key):
    def frame(msg):
        commands=[line.split('command=')[1].split()[0] for line in log.read_text().splitlines()
                  if 'CellLock command=' in line and 'accepted=1' in line]
        event=commands[-1] if commands else 'initial'
        age=time.monotonic()-started.setdefault(len(commands),time.monotonic())
        label=f'{len(commands):02d}-{event}-{key}'
        if event in ('tool_flat','tool_round','block_1','cylinder_1'):
            label+=f'-{int(age/3):02d}'
        if label in seen:return
        pixels=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)
        rgb=pixels[:,:msg.width*3].reshape(msg.height,msg.width,3)
        if cv2.imwrite(str(folder/(label+'.png')),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)):
            seen.add(label)
    return frame

for key in ['tool_flat','tool_round','station','workspace']:
    node.subscribe(Image,'/inspection/'+key,capture(key))
while not any(s in log.read_text() for s in ['Simulation sequence complete','Sequence stopped']):
    time.sleep(1)
