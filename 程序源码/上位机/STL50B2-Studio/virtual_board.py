"""Local-only virtual A/B + MCU adapter for UART and control-panel tests."""
import binascii
import socket
import struct
import threading
import time

from autonomy import laser
from duplex import packet, odom_packet, MAX_V, MAX_W
from radar import crc8
from slam import advance


def sweep(pose, tick):
    rays={a:d for a,d,_ in laser(pose,False)}
    for start in range(0,360,12):
        data=bytearray(struct.pack('<2sHH',b'T,',2520,start*100))
        for a in range(start,start+12):
            data+=struct.pack('<HB',rays.get(a,0),160)
        data+=struct.pack('<HH',(start+11)*100,(tick+round(start*.397))%65536)
        data.append(crc8(data))
        yield bytes(data)


class VirtualBoard:
    def __init__(self,board):
        self.board=board
        self.pose=(0.,0.,0.)
        self.velocity=(0.,0.)
        self.mcu=True
        self.scanning=True
        self.thread=threading.Thread(target=self.worker,daemon=True)
        self.thread.start()

    def worker(self):
        try:
            with socket.create_connection(('127.0.0.1',self.board.port),timeout=2) as conn:
                conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
                conn.settimeout(.01)
                pending=bytearray()
                scan=bytearray()
                previous=deadline=time.monotonic()
                command=0.
                while not self.board.stop.is_set():
                    now=time.monotonic()
                    if now-command>.25:
                        self.velocity=(0.,0.)
                    self.pose=advance(self.pose,*self.velocity,now-previous)
                    previous=now
                    if now>=deadline:
                        if self.scanning:
                            scan.extend(b''.join(sweep(self.pose,round(1000*now))))
                            while len(scan)>=423:
                                conn.sendall(scan[:423])
                                del scan[:423]
                        deadline=now+1/7
                    try:
                        chunk=conn.recv(2048)
                    except socket.timeout:
                        continue
                    if not chunk:
                        break
                    pending.extend(chunk)
                    while len(pending)>=12:
                        buf=bytes(pending[:12])
                        del pending[:12]
                        if (buf[:3]!=b'LC\x01' or binascii.crc_hqx(buf[:10],65535)!=int.from_bytes(buf[10:],'little')):
                            continue
                        seq,v,w=struct.unpack_from('<Ibb',buf,3)
                        conn.sendall(packet(seq,v,w,2))
                        if self.mcu:
                            self.velocity=v*MAX_V/100,-w*MAX_W/100
                            command=time.monotonic()
                            conn.sendall(packet(seq,v,w,3)+odom_packet(seq,*self.velocity,0.))
        except OSError:
            return
