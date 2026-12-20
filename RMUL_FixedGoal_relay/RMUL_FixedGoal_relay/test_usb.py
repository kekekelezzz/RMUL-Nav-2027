"""Pseudo-terminal only. No real device is opened."""
import os,pty,time,struct
from chassis import Chassis,packet
assert len(packet())==21 and packet()==bytes([170,187])+bytes(18)+bytes([187])
assert struct.unpack('>hh',packet(.05,.08)[10:14])==(50,-80)
master,slave=pty.openpty()
c=Chassis(os.ttyname(slave))
try:
    c.update((.1,0.),0.)
    time.sleep(.34)
finally:
    c.close()
b=os.read(master,4096)
assert len(b)%21==0
frames=[b[i:i+21] for i in range(0,len(b),21)]
assert packet(.1,0.) in frames and frames[-9:]==[packet()]*9
print('PASS USB mock',len(frames),'frames, stale timeout + exit zeros')
