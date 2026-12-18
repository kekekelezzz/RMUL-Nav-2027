"""Exclusive USB CDC writer for the supplied H7 receiver, navigation only."""
import fcntl
import math
import os
import struct
import termios
import threading
import time
import tty

def packet(x=0.,y=0.,yaw=0.):
    if not all(map(math.isfinite,(x,y,yaw))) or math.hypot(x,y)>.120001:
        raise ValueError('速度越界')
    c,s=math.cos(yaw),math.sin(yaw)
    vx,vy=int(1000*(c*x+s*y)),int(1000*(s*x-c*y))
    # Only bytes 10..13 carry navigation. All other payload bytes remain zero.
    return struct.pack('>BB8xhh6xB',170,187,vx,vy,187)

class Chassis:
    def __init__(self,device):
        self.fd=os.open(device,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
            fcntl.ioctl(self.fd,termios.TIOCEXCL)
            tty.setraw(self.fd)
            self.command=(0.,packet())
            self.stop=threading.Event()
            self.error=None
            self.worker=threading.Thread(target=self.write_loop,daemon=True)
            self.worker.start()
        except BaseException:
            os.close(self.fd)
            raise

    def update(self,v,yaw):
        if self.error: raise self.error
        self.command=(time.monotonic()+.14,packet(*v,yaw))

    def send(self,b):
        if os.write(self.fd,b)!=len(b): raise IOError('USB 短写')

    def write_loop(self):
        try:
            while not self.stop.is_set():
                until,b=self.command
                self.send(b if time.monotonic()<until else packet())
                self.stop.wait(.025)
        except Exception as e:
            self.error=e
        finally:
            try:
                for _ in range(6):
                    self.send(packet())
                    time.sleep(.025)
            finally:
                os.close(self.fd)

    def close(self):
        self.stop.set()
        self.worker.join()
